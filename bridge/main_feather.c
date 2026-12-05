/*
 * KMBox Feather Bridge — Minimal Latency Firmware
 *
 * Clean reimplementation for Adafruit Feather RP2350.
 * No TFT, no tracker, no Makcu. Just CDC -> Wire Protocol -> KMBox.
 *
 * Architecture:
 *   PC (Ferrum KM API text) -> USB CDC -> Feather RP2350 -> UART0 -> KMBox
 *   The feather owns the echo and prompt; Board 1 runs the commands and
 *   returns results and callbacks as FAST_RSP_HOST_TEXT frames.
 *
 * Wiring:
 *   Feather GPIO 0 (UART0 TX) -> KMBox GPIO 9 (UART1 RX)
 *   Feather GPIO 1 (UART0 RX) <- KMBox GPIO 8 (UART1 TX)
 *   GND <-> GND
 */

#include <stdio.h>
#include <string.h>
#include "pico/stdlib.h"
#include "pico/binary_info.h"
#include "hardware/clocks.h"
#include "hardware/vreg.h"
#include "hardware/adc.h"
#include "tusb.h"

#include "config.h"
#include "hw_uart.h"
#include "latency_tracker.h"
#include "ferrum_session.h"
#include "ferrum_parse.h"
#include "host_link.h"
#include "pico/stdio_usb.h"
#include "neopixel_dma.h"
#include "fast_commands.h"
#include "kmbox_commands.h"
#include "input_classifier.h"

#include "hardware/pio.h"
#include "ws2812.pio.h"

// ============================================================================
// Connection State
// ============================================================================

typedef enum {
    BRIDGE_DISCONNECTED,
    BRIDGE_CONNECTED
} bridge_conn_state_t;

static bridge_conn_state_t bridge_conn_state = BRIDGE_DISCONNECTED;
static uint32_t kmbox_last_rx_time = 0;
static uint32_t kmbox_last_ping_time = 0;

#define KMBOX_PING_INTERVAL_MS   2000
#define KMBOX_TIMEOUT_MS         5000
#define KMBOX_INITIAL_DELAY_MS   500

// ============================================================================
// UART Helpers
// ============================================================================

static inline bool send_fast_packet(const uint8_t *data, size_t len) {
    return hw_uart_send(data, len);
}

// ============================================================================
// PC side — Ferrum KM API session (ferrum_session.c)
// ============================================================================

static void pc_write(const void *data, size_t len) {
    if (!tud_cdc_connected()) return;
    const uint8_t *p = data;
    while (len) {
        uint32_t n = tud_cdc_write(p, len);
        if (n == 0) {
            // CDC TX FIFO full: let TinyUSB drain it.
            tud_task();
            if (!tud_cdc_connected()) return;
            continue;
        }
        p += n;
        len -= n;
    }
}

static bool board1_line(const char *line, size_t len) {
    // One DMA transfer per line, queued behind any transfer in flight.
    uint8_t buf[FERRUM_LINE_MAX + 1];
    if (len > FERRUM_LINE_MAX) return false;
    memcpy(buf, line, len);
    buf[len] = '\n';
    hw_uart_tx_wait();
    return hw_uart_send(buf, len + 1);
}

static void on_move(int32_t x, int32_t y) {
    if (x < INT16_MIN) x = INT16_MIN;
    if (x > INT16_MAX) x = INT16_MAX;
    if (y < INT16_MIN) y = INT16_MIN;
    if (y > INT16_MAX) y = INT16_MAX;
    input_classifier_record_move((int16_t)x, (int16_t)y);
}

// Native KMBox text ("M x,y", "W n", "B mask") is not Ferrum syntax, so the
// session hands it over as JUNK; Board 1 parses it. No PC output either way.
static void junk_line(const char *line, size_t len) {
    if (len && (line[0] == 'M' || line[0] == 'W' || line[0] == 'B')) board1_line(line, len);
}

static const ferrum_session_io_t ferrum_io = {
    .pc_write = pc_write,
    .board1_line = board1_line,
    .on_move = on_move,
    .junk_line = junk_line,
};

static void send_host_session(bool reset) {
    uint8_t pkt[FAST_CMD_PACKET_SIZE];
    fast_build_host_session(pkt, HOST_DIALECT_FERRUM, reset ? HOST_SESSION_RESET : 0);
    hw_uart_tx_wait();
    send_fast_packet(pkt, sizeof(pkt));
}

static void cdc_rx_task(void) {
    static bool was_connected;
    bool connected = tud_cdc_connected();
    if (connected && !was_connected) {
        // The PC opened the port: echo back to its default, ferrum.output off.
        ferrum_session_port_open();
        send_host_session(true);
    }
    was_connected = connected;

    uint32_t now = to_ms_since_boot(get_absolute_time());
    if (connected && tud_cdc_available()) {
        uint8_t buf[256];
        size_t space = ferrum_session_space();
        if (space > sizeof(buf)) space = sizeof(buf);
        if (space) {
            uint32_t count = tud_cdc_read(buf, (uint32_t)space);
            ferrum_session_input(buf, count);
        }
    }
    ferrum_session_task(now);
    tud_cdc_write_flush();
}

// ============================================================================
// UART RX Task — Board 1 responses and PC text frames
// ============================================================================

static void uart_rx_task(void) {
    // Keep parser state across DMA reads; a UART packet need not arrive in one batch.
    static uint8_t packet[FAST_CMD_PACKET_SIZE];
    static uint8_t packet_idx;
    static uint32_t packet_started_ms;
    static host_link_rx_t frame;
    uint8_t batch[128];
    size_t n = hw_uart_read(batch, sizeof(batch));
    if (hw_uart_rx_take_loss()) {
        packet_idx = 0;
        host_link_rx_reset(&frame);
    }
    if (n == 0) return;
    uint32_t now = to_ms_since_boot(get_absolute_time());
    if (packet_idx && now - packet_started_ms > 100) packet_idx = 0;
    for (size_t i = 0; i < n; i++) {
        uint8_t c = batch[i];
        int f = host_link_rx(&frame, c);
        if (f != HOST_LINK_NONE) {
            if (f == HOST_LINK_FRAME) {
                kmbox_last_rx_time = now;
                bridge_conn_state = BRIDGE_CONNECTED;
                if (frame.kind == HOST_TEXT_RESULT) ferrum_session_result(frame.buf, frame.len);
                else pc_write(frame.buf, frame.len);
            }
            continue;
        }
        if (packet_idx) {
            packet[packet_idx++] = c;
            if (packet_idx == sizeof(packet)) {
                packet_idx = 0;
                kmbox_last_rx_time = now;
                bridge_conn_state = BRIDGE_CONNECTED;
            }
            continue;
        }
        // Feather only requests ping replies. Board 1's status text lines
        // (KMBOX_*) are link chatter, not PC output.
        if (c == FAST_CMD_RESPONSE || c == FAST_CMD_PING) {
            packet_idx = 1;
            packet[0] = c;
            packet_started_ms = now;
        } else if (c == '\n') {
            kmbox_last_rx_time = now;
            bridge_conn_state = BRIDGE_CONNECTED;
        }
    }
}

// ============================================================================
// Connection Management
// ============================================================================

static void connection_task(void) {
    uint32_t now = to_ms_since_boot(get_absolute_time());

    // Timeout: disconnect if no RX for too long
    if (bridge_conn_state == BRIDGE_CONNECTED &&
        (now - kmbox_last_rx_time > KMBOX_TIMEOUT_MS)) {
        bridge_conn_state = BRIDGE_DISCONNECTED;
    }

    // Periodic ping
    if (now - kmbox_last_ping_time >= KMBOX_PING_INTERVAL_MS) {
        kmbox_last_ping_time = now;
        uint8_t pkt[FAST_CMD_PACKET_SIZE];
        fast_build_ping(pkt);
        send_fast_packet(pkt, sizeof(pkt));
        // Restate the dialect: Board 1 may have rebooted since the last one.
        send_host_session(false);
    }

    // Evaluate input classification (~1Hz)
    {
        static uint32_t last_classify_ms = 0;
        if (now - last_classify_ms >= 1000) {
            last_classify_ms = now;
            input_class_t cls = input_classifier_evaluate();
            static input_class_t last_sent_class = INPUT_UNKNOWN;
            if (cls != INPUT_UNKNOWN && cls != last_sent_class &&
                bridge_conn_state == BRIDGE_CONNECTED) {
                uint8_t hmode = (cls == INPUT_PRE_HUMANIZED) ? 1 : 2;
                uint8_t cfg[FAST_CMD_PACKET_SIZE];
                fast_build_set_human(cfg, hmode);
                if (send_fast_packet(cfg, sizeof(cfg))) last_sent_class = cls;
                printf("[Bridge] Auto-detected input: %s -> humanization %s\n",
                       cls == INPUT_PRE_HUMANIZED ? "pre-humanized" : "raw",
                       hmode == 1 ? "MICRO" : "FULL");
            }
        }
    }
}

// ============================================================================
// Status LED
// ============================================================================

static void heartbeat_task(void) {
    static uint32_t last_toggle = 0;
    uint32_t now = time_us_32();
    if (now - last_toggle > 500000) {
        gpio_xor_mask(1u << LED_PIN);
        last_toggle = now;
    }
}

static void neopixel_status_task(void) {
    if (bridge_conn_state == BRIDGE_CONNECTED) {
        neopixel_dma_set_status(NEO_STATUS_TRACKING);  // Green = connected
    } else if (tud_cdc_connected()) {
        neopixel_dma_set_status(NEO_STATUS_CDC_CONNECTED);
    } else {
        neopixel_dma_set_status(NEO_STATUS_IDLE);
    }
}

// ============================================================================
// Main
// ============================================================================

int main(void) {
    // Overclock to 240MHz
    vreg_set_voltage(VREG_VOLTAGE_1_25);
    sleep_ms(10);
    set_sys_clock_khz(240000, true);

    stdio_init_all();
    // The CDC port is the PC's Ferrum channel: debug printf must not reach
    // it. The USB stdio driver stays linked for the 1200-baud reset.
    stdio_set_driver_enabled(&stdio_usb, false);
    sleep_ms(100);

    // GPIO init
    gpio_init(LED_PIN);
    gpio_set_dir(LED_PIN, GPIO_OUT);
    gpio_put(LED_PIN, 0);

    // ADC for temperature
    adc_init();
    adc_set_temp_sensor_enabled(true);

    // Peripherals
    neopixel_dma_init(pio0, WS2812_PIN);
    neopixel_dma_set_status(NEO_STATUS_BOOTING);

    // Hardware UART to KMBox
    hw_uart_init(UART_TX_PIN, UART_RX_PIN, UART_BAUD);

    // Latency tracking
    latency_tracker_init();

    // Ferrum session (PC side)
    ferrum_session_init(&ferrum_io);

    // TinyUSB
    tusb_init();

    // Wait for KMBox to boot
    uint32_t boot_time = to_ms_since_boot(get_absolute_time());
    kmbox_last_rx_time = boot_time;
    kmbox_last_ping_time = boot_time;
    sleep_ms(KMBOX_INITIAL_DELAY_MS);

    // Main loop — minimal, latency-focused
    while (1) {
        tud_task();
        cdc_rx_task();
        uart_rx_task();
        connection_task();
        heartbeat_task();
        neopixel_status_task();

        tight_loop_contents();
    }

    return 0;
}
