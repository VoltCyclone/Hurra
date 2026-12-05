"""End to end MAKCU path: PC bytes -> bridge makcu_session -> UART text ->
Board 1 makcu_engine -> FAST_RSP_HOST_TEXT frames -> exact PC output, for the
V4 text API, V4 MAK_API frames and the legacy V2 0x50 binary."""
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]

SYNC_H = r'''
#pragma once
#include <stdbool.h>
#include <stdint.h>
typedef int spin_lock_t;
static spin_lock_t fake_lock;
static inline int spin_lock_claim_unused(bool required) {(void)required; return 0;}
static inline spin_lock_t *spin_lock_init(unsigned n) {(void)n; return &fake_lock;}
static inline uint32_t spin_lock_blocking(spin_lock_t *p) {(void)p; return 0;}
static inline void spin_unlock(spin_lock_t *p, uint32_t s) {(void)p; (void)s;}
'''

TEST = r'''
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "kmbox_commands.c"
#include "makcu_engine.h"
#include "makcu_session.h"
#include "host_link.h"

static uint8_t pc_out[4096];
static size_t pc_len;
static uint8_t wire[4096];
static size_t wire_len;
static uint32_t now = 1000;
static int32_t moved_x, moved_y;
static char last_line[128];
static bool board1_online = true;

static void pc_write(const void *d, size_t n) {memcpy(pc_out + pc_len, d, n); pc_len += n;}
static bool board1_line(const char *line, size_t len) {
    memcpy(last_line, line, len); last_line[len] = 0;
    if (board1_online) makcu_engine_line(line, len, now);
    return true;
}
static bool b1_send(uint8_t kind, const char *s, size_t n) {
    uint8_t hdr[4];
    host_text_header(hdr, kind, (uint16_t)n);
    memcpy(wire + wire_len, hdr, 4); wire_len += 4;
    memcpy(wire + wire_len, s, n); wire_len += n;
    return true;
}
static void b1_move(int32_t x, int32_t y) {moved_x += x; moved_y += y; makcu_engine_output_frame(x, y);}
static void b1_wheel(int8_t a) {(void)a;}
static const makcu_platform_t plat = {.send = b1_send, .move = b1_move, .wheel = b1_wheel};
static const makcu_session_io_t io = {.pc_write = pc_write, .board1_line = board1_line};

static void uart_rx(void) {
    static host_link_rx_t r;
    for (size_t i = 0; i < wire_len; i++) {
        if (host_link_rx(&r, wire[i]) == HOST_LINK_FRAME) {
            if (r.kind == HOST_TEXT_RESULT) makcu_session_result(r.buf, r.len);
            else pc_write(r.buf, r.len);
        }
    }
    wire_len = 0;
}
static void pump(void) {for (int i = 0; i < 64; i++) {makcu_session_task(now); uart_rx();}}
static void send_bytes(const void *p, size_t n) {
    const uint8_t *b = p;
    size_t off = 0;
    makcu_session_task(now);
    while (off < n) {off += makcu_session_input(b + off, n - off); pump();}
    pump();
}
static void sends(const char *s) {send_bytes(s, strlen(s));}
static void expect(const void *s, size_t n) {
    if (pc_len != n || memcmp(pc_out, s, n) != 0) {
        fprintf(stderr, "expected %zu [", n);
        for (size_t i = 0; i < n; i++) fprintf(stderr, "%02X ", ((const uint8_t *)s)[i]);
        fprintf(stderr, "] got %zu [", pc_len);
        for (size_t i = 0; i < pc_len; i++) fprintf(stderr, "%02X ", pc_out[i]);
        fprintf(stderr, "] %.*s\n", (int)pc_len, (const char *)pc_out);
        assert(0);
    }
    pc_len = 0;
}
#define EXPECT(lit) expect(lit, sizeof(lit) - 1)
#define EXPECTB(...) do { const uint8_t e_[] = {__VA_ARGS__}; expect(e_, sizeof e_); } while (0)

int main(void) {
    kmbox_commands_init();
    makcu_engine_init(&plat);
    makcu_engine_set_active(true);
    makcu_session_init(&io);
    kmbox_set_physical_observer(makcu_engine_physical);

    // Text API, echo off (default): version, queries, silent mutations, ERR.
    sends("km.version()\r\n"); EXPECT("km.MAKCU\r\n>>> ");
    sends("km.move(3,-4)\r\n"); EXPECT(""); assert(moved_x == 3 && moved_y == -4);
    sends("km.move(1,1,10,2,3)\n"); EXPECT("");                      // legacy path args ignored
    sends("km.move(40000,0)\n"); EXPECT("ERR\r\n>>> ");
    sends("km.bogus()\n"); EXPECT("ERR\r\n>>> ");
    sends("hello\n"); EXPECT("ERR\r\n>>> ");
    sends("\r\n"); EXPECT("");
    // km.left(): 0 none, 1 physical, 2 injected, 3 both.
    sends("km.left()\n"); EXPECT("0\r\n>>> ");
    kmbox_update_physical_buttons(1); kmbox_update_states(now);
    sends("km.left()\n"); EXPECT("1\r\n>>> ");
    sends("km.left(1)\n"); EXPECT(""); kmbox_update_states(now);
    sends("km.left()\n"); EXPECT("3\r\n>>> ");
    kmbox_update_physical_buttons(0); kmbox_update_states(now);
    sends("km.ms1()\n"); EXPECT("0\r\n>>> ");
    sends("km.left()\n"); EXPECT("2\r\n>>> ");
    sends("km.left(0)\n"); EXPECT(""); kmbox_update_states(now);
    sends("km.left()\n"); EXPECT("0\r\n>>> ");
    sends("km.left(3)\n"); EXPECT("ERR\r\n>>> ");
    // Echo on: the line, then the prompt; version is never echoed.
    sends("km.echo(1)\n"); EXPECT("km.echo(1)\r\n>>> ");
    sends("km.move(0,1)\n"); EXPECT("km.move(0,1)\r\n>>> ");
    sends("km.echo()\n"); EXPECT("km.echo()\r\n1\r\n>>> ");
    sends("km.version()\n"); EXPECT("km.MAKCU\r\n>>> ");
    sends("km.echo(0)\n"); EXPECT("");
    // Baud: 115200 / 4000000 / 0 (= 115200) only.
    sends("km.baud()\n"); EXPECT("115200\r\n>>> ");
    sends("km.baud(4000000)\n"); EXPECT("");
    sends("km.baud()\n"); EXPECT("4000000\r\n>>> ");
    sends("km.baud(9600)\n"); EXPECT("ERR\r\n>>> ");
    sends("km.baud(0)\n"); sends("km.baud()\n"); EXPECT("115200\r\n>>> ");
    // Locks and masks share state.
    sends("km.lock_mx+(1)\n"); sends("km.move_mask()\n"); EXPECT("0,1,0,0\r\n>>> ");
    sends("km.lock_mx-(1)\n"); sends("km.lock_mx()\n"); EXPECT("1\r\n>>> ");
    sends("km.move_mask(0,0,0,0)\n"); sends("km.lock_mx()\n"); EXPECT("0\r\n>>> ");
    sends("km.right_mask(1)\n"); sends("km.lock_mr()\n"); EXPECT("1\r\n>>> ");
    sends("km.lock_mr(0)\n");
    // Screen, getpos, moveto.
    sends("km.screen()\n"); EXPECT("km.screen(1920,1080)\r\n>>> ");
    sends("km.screen(800,600)\n"); sends("km.getpos()\n"); EXPECT("km.getpos(400,300)\r\n>>> ");
    sends("km.moveto(10,20)\n"); sends("km.getpos()\n"); EXPECT("km.getpos(10,20)\r\n>>> ");
    sends("km.api_version()\n"); EXPECT("1\r\n>>> ");
    // Button streams: mode 1/2 "km." + mask + CRLF, mode 3 the bare byte.
    sends("km.buttons(1)\n"); EXPECT("");
    kmbox_update_physical_buttons(0x0D); makcu_engine_task(now); uart_rx();
    EXPECTB('k', 'm', '.', 0x0D, '\r', '\n');
    sends("km.buttons(3,10)\n"); sends("km.buttons()\n"); EXPECT("3\r\n>>> ");
    kmbox_update_physical_buttons(0x02); makcu_engine_task(now); uart_rx();
    EXPECTB(0x02);
    sends("km.buttons(0)\n"); kmbox_update_physical_buttons(0); makcu_engine_task(now); uart_rx(); EXPECT("");

    // A 'P' never hijacks text: mid-line, or a line start without a valid V2 header.
    sends("km.move(1,1) P\n"); EXPECT("ERR\r\n>>> ");
    sends("Print me\n"); EXPECT("ERR\r\n>>> ");
    sends("P\n"); now += 60; pump(); EXPECT("ERR\r\n>>> ");
    // Legacy V2 binary: getters return their payload, setters a status.
    send_bytes("\x50\xBF\x00\x00", 4); EXPECTB(0x50, 0xBF, 8, 0, 'k', 'm', '.', 'M', 'A', 'K', 'C', 'U');
    send_bytes("\x50\x05\x00\x00", 4); EXPECTB(0x50, 0x05, 4, 0, 10, 0, 20, 0);
    send_bytes("\x50\x0D\x04\x00\x05\x00\xFB\xFF", 8); EXPECTB(0x50, 0x0D, 1, 0, 0);
    send_bytes("\x50\x08\x00\x00", 4); EXPECTB(0x50, 0x08, 1, 0, 0);
    send_bytes("\x50\x08\x01\x00\x01", 5); EXPECTB(0x50, 0x08, 1, 0, 0);
    kmbox_update_states(now);
    send_bytes("\x50\x08\x00\x00", 4); EXPECTB(0x50, 0x08, 1, 0, 2);
    send_bytes("\x50\x08\x01\x00\x00", 5); EXPECTB(0x50, 0x08, 1, 0, 0);
    send_bytes("\x50\xB1\x00\x00", 4); EXPECTB(0x50, 0xB1, 4, 0, 0x00, 0xC2, 0x01, 0x00);
    send_bytes("\x50\xBD\x00\x00", 4); EXPECTB(0x50, 0xBD, 4, 0, 0x20, 0x03, 0x58, 0x02);
    send_bytes("\x50\x09\x00\x00", 4); EXPECTB(0x50, 0x09, 1, 0, 1);           // not supported: ERR
    // A frame and a text line back to back keep their order.
    // (the V2 move above moved the pointer by (5,-5))
    send_bytes("\x50\x05\x00\x00km.api_version()\n", 21);
    EXPECTB(0x50, 0x05, 4, 0, 15, 0, 15, 0, '1', '\r', '\n', '>', '>', '>', ' ');

    // V4 MAK_API: LEN excludes CMD; SET silent; GET replies; errors FF.
    send_bytes("\xDE\xAD\x00\x00\x70", 5); EXPECTB(0xDE, 0xAD, 4, 0, 0x70, 1, 0, 0, 0);
    send_bytes("\xDE\xAD\x05\x00\xA5\x00\x09\x3D\x00", 9); EXPECT("");          // baud 4000000
    sends("km.baud()\n"); EXPECT("4000000\r\n>>> ");
    send_bytes("\xDE\xAD\x05\x00\xA5\x80\x25\x00\x00", 9); EXPECTB(0xDE, 0xAD, 1, 0, 0xA5, 0xFF); // 9600
    send_bytes("\xDE\xAD\x00\x00\x63", 5); EXPECTB(0xDE, 0xAD, 4, 0, 0x63, 15, 0, 15, 0);
    send_bytes("\xDE\xAD\x04\x00\x18\x02\x00\x03\x00", 9); EXPECT("");
    send_bytes("\xDE\xAD\x01\x00\x11\x01", 6); EXPECT(""); kmbox_update_states(now);
    send_bytes("\xDE\xAD\x00\x00\x11", 5); EXPECTB(0xDE, 0xAD, 1, 0, 0x11, 1);   // injected shadow
    send_bytes("\xDE\xAD\x01\x00\x11\x00", 6); EXPECT("");
    send_bytes("\xDE\xAD\x02\x00\x60\x06\x01", 7); EXPECT("");
    send_bytes("\xDE\xAD\x01\x00\x60\x06", 6); EXPECTB(0xDE, 0xAD, 1, 0, 0x60, 1);
    send_bytes("\xDE\xAD\x04\x00\x6E\x64\x00\x00\x00", 9); EXPECT("");
    send_bytes("\xDE\xAD\x00\x00\x6E", 5); EXPECTB(0xDE, 0xAD, 4, 0, 0x6E, 100, 0, 0, 0);
    send_bytes("\xDE\xAD\x00\x00\x42", 5); EXPECTB(0xDE, 0xAD, 1, 0, 0x42, 0xFF);
    // A frame that stops arriving is dropped after 50 ms; text follows.
    send_bytes("\xDE\xAD\x04\x00\x18\x01", 6); now += 60; pump(); EXPECT("");
    sends("km.api_version()\n"); EXPECT("1\r\n>>> ");

    // autorelease: no command for that long releases injected buttons.
    sends("km.left(1)\n"); kmbox_update_states(now);
    assert(kmbox_get_injected_buttons() & 1);
    now += 50; makcu_engine_task(now); kmbox_update_states(now);
    sends("km.heartbeat()\n"); EXPECT("");
    now += 80; makcu_engine_task(now); kmbox_update_states(now);
    assert(kmbox_get_injected_buttons() & 1);
    now += 30; makcu_engine_task(now); kmbox_update_states(now);
    assert(!(kmbox_get_injected_buttons() & 1));

    // click(button, count, hold): hold and gap equal.
    sends("km.click(2,2,10)\n"); EXPECT("");
    makcu_engine_task(now); kmbox_update_states(now); assert(kmbox_get_current_buttons() & 2);
    now += 10; makcu_engine_task(now); kmbox_update_states(now); assert(!(kmbox_get_current_buttons() & 2));
    now += 10; makcu_engine_task(now); kmbox_update_states(now); assert(kmbox_get_current_buttons() & 2);
    now += 10; makcu_engine_task(now); kmbox_update_states(now); assert(!(kmbox_get_current_buttons() & 2));

    // A lost Board 1 answer times out: binary callers get an error.
    board1_online = false;
    send_bytes("\xDE\xAD\x00\x00\x70", 5); EXPECT("");
    now += MAKCU_SESSION_RESULT_TIMEOUT_MS; pump(); EXPECTB(0xDE, 0xAD, 1, 0, 0x70, 0xFF);
    board1_online = true;
    // Reopening the port resets the session; the engine resets echo on HOST_SESSION.
    sends("km.echo(1)\n"); EXPECT("km.echo(1)\r\n>>> ");
    makcu_session_port_open(); makcu_engine_session_reset();
    sends("km.move(1,0)\n"); EXPECT("");
    puts("ok");
    return 0;
}
'''

with tempfile.TemporaryDirectory() as temp:
    temp = Path(temp)
    (temp / 'hardware').mkdir()
    (temp / 'hardware/sync.h').write_text(SYNC_H)
    (temp / 'test.c').write_text(TEST)
    binary = temp / 'test'
    includes = [temp, ROOT / 'lib/kmbox-commands', ROOT / 'lib/hid-defs/include',
                ROOT / 'lib/fast-protocol/include', ROOT / 'bridge']
    subprocess.run(['cc', '-std=c11', '-Wall', '-Wno-unused-function', '-fsanitize=address,undefined',
                    *[f'-I{p}' for p in includes], str(temp / 'test.c'),
                    str(ROOT / 'lib/kmbox-commands/makcu_engine.c'), str(ROOT / 'bridge/makcu_session.c'),
                    '-o', str(binary)], check=True)
    result = subprocess.run([str(binary)], capture_output=True, text=True)
    assert result.returncode == 0 and 'ok' in result.stdout, result.stdout + result.stderr
    print('MAKCU end to end: text API, P gating, V2 replies, V4 MAK_API, baud, streams, autorelease: passed')
