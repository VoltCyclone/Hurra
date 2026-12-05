"""End to end Ferrum path: PC bytes -> bridge session -> UART text -> Board 1
engine -> FAST_RSP_HOST_TEXT frames -> host_link parser -> exact PC output."""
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
#include "ferrum_engine.h"
#include "ferrum_session.h"
#include "host_link.h"

static char pc_out[8192];
static size_t pc_len;
static char uart_lines[4096];
static size_t uart_len;
static bool board1_online = true;
static uint32_t now = 1000;

// The UART from Board 1, as bytes.
static uint8_t wire[8192];
static size_t wire_len;

static void pc_write(const void *d, size_t n) {
    assert(pc_len + n < sizeof pc_out);
    memcpy(pc_out + pc_len, d, n); pc_len += n;
}
static bool board1_line(const char *line, size_t len) {
    memcpy(uart_lines + uart_len, line, len); uart_len += len;
    uart_lines[uart_len++] = '\n';
    // Board 1 must see text that starts with a letter (not a packet leader).
    assert((line[0] >= 'a' && line[0] <= 'z') || (line[0] >= 'A' && line[0] <= 'Z'));
    if (board1_online) ferrum_engine_line(line, len, now);
    return true;
}
static bool b1_send(uint8_t kind, const char *s, size_t n) {
    uint8_t hdr[4];
    host_text_header(hdr, kind, (uint16_t)n);
    memcpy(wire + wire_len, hdr, 4); wire_len += 4;
    memcpy(wire + wire_len, s, n); wire_len += n;
    return true;
}
static bool b1_has(ferrum_dev_t d) {return d == FERRUM_DEV_MOUSE;}
static int32_t moved;
static void b1_move(int32_t x, int32_t y, bool r) {(void)r; moved += x + y;}
static const ferrum_platform_t plat = {.send = b1_send, .has_device = b1_has, .move = b1_move};
static const ferrum_session_io_t io = {.pc_write = pc_write, .board1_line = board1_line};

// Deliver Board 1's bytes through the bridge's frame parser, with junk text
// in between (status lines the bridge must not relay).
static void uart_rx(void) {
    static host_link_rx_t r;
    for (size_t i = 0; i < wire_len; i++) {
        int f = host_link_rx(&r, wire[i]);
        if (f == HOST_LINK_FRAME) {
            if (r.kind == HOST_TEXT_RESULT) ferrum_session_result(r.buf, r.len);
            else pc_write(r.buf, r.len);
        }
    }
    wire_len = 0;
}
static void pc_send(const char *s) {
    size_t n = strlen(s), off = 0;
    while (off < n) {
        off += ferrum_session_input((const uint8_t *)s + off, n - off);
        ferrum_session_task(now);
        uart_rx();
        ferrum_session_task(now);
    }
    for (int i = 0; i < 4; i++) {ferrum_session_task(now); uart_rx();}
}
static void expect(const char *s, size_t n) {
    if (pc_len != n || memcmp(pc_out, s, n) != 0) {
        fprintf(stderr, "expected [%.*s] got [%.*s]\n", (int)n, s, (int)pc_len, pc_out);
        assert(0);
    }
    pc_len = 0;
}
#define EXPECT(lit) expect(lit, sizeof(lit) - 1)

int main(void) {
    kmbox_commands_init();
    ferrum_engine_init(&plat);
    ferrum_engine_set_active(true);
    ferrum_session_init(&io);

    // Echo is off by default: results only, no echo, no prompt.
    pc_send("km.version()\r\n"); EXPECT("kmbox: Ferrum\r\n");
    pc_send("km.move(1, 2)\n"); EXPECT("");
    pc_send("km.left()\n"); EXPECT("0\r\n");
    pc_send("km.echo()\n"); EXPECT("0\r\n");
    // JUNK and empty lines: nothing at all, and nothing reaches Board 1.
    uart_len = 0;
    pc_send("hello\n\r\n\n"); EXPECT(""); assert(uart_len == 0);
    // Echo on: the raw line, \r\n, result, then ">>> " with no newline.
    pc_send("km.echo(1)\n"); EXPECT("km.echo(1)\r\n>>> ");
    pc_send("km.version()\n"); EXPECT("km.version()\r\nkmbox: Ferrum\r\n>>> ");
    pc_send("  km.move( 3 ,4 ) \"\n"); EXPECT("  km.move( 3 ,4 ) \"\r\n>>> ");
    pc_send("km.move(3,4) # trailing text is JUNK\n"); EXPECT("");
    pc_send("km.bogus()\n"); EXPECT("km.bogus()\r\n>>> ");          // UNKNOWN: echoed, no effect
    pc_send("km.left(7)\n"); EXPECT("km.left(7)\r\n>>> ");          // BAD_ARGS
    pc_send("km.echo()\n"); EXPECT("km.echo()\r\n1\r\n>>> ");
    // Multiple commands: one echo, last result only; ';' lines are not split.
    uart_len = 0;
    pc_send("km.move(1,1);km.version();km.left()\n"); EXPECT("km.move(1,1);km.version();km.left()\r\n0\r\n>>> ");
    assert(uart_len == strlen("km.move(1,1);km.version();km.left()\n"));
    pc_send("km.left();km.echo()\n"); EXPECT("km.left();km.echo()\r\n1\r\n>>> ");
    // km.echo(0) takes effect for its own line.
    pc_send("km.echo(0)\n"); EXPECT("");
    pc_send("km.echo(0);km.left()\n"); EXPECT("0\r\n");

    // Order holds while a result is outstanding: later lines wait.
    pc_send("km.echo(1)\n"); EXPECT("km.echo(1)\r\n>>> ");
    ferrum_session_input((const uint8_t *)"km.left()\nkm.move(1,0)\nkm.version()\n", 36);
    ferrum_session_task(now);
    assert(ferrum_session_waiting());
    EXPECT("km.left()\r\n");                                           // echo now, result later
    uart_rx(); ferrum_session_task(now); uart_rx(); ferrum_session_task(now); uart_rx();
    EXPECT("0\r\n>>> km.move(1,0)\r\n>>> km.version()\r\nkmbox: Ferrum\r\n>>> ");

    // Callbacks always carry the prompt, even with echo off; the raw button
    // byte survives the UART framing even when it is CR or LF.
    pc_send("km.echo(0)\n");
    pc_send("km.buttons(1)\n"); EXPECT("");
    kmbox_update_physical_buttons(0x0A); ferrum_engine_task(now); uart_rx();
    EXPECT("km.\n\r\n>>> ");
    kmbox_update_physical_buttons(0x0D); ferrum_engine_task(now); uart_rx();
    EXPECT("km.\r\r\n>>> ");
    pc_send("km.buttons(0)\n");

    // A lost result times out instead of wedging the session.
    pc_send("km.echo(1)\n"); EXPECT("km.echo(1)\r\n>>> ");
    board1_online = false;
    pc_send("km.left()\n"); EXPECT("km.left()\r\n");
    assert(ferrum_session_waiting());
    now += FERRUM_SESSION_RESULT_TIMEOUT_MS; ferrum_session_task(now);
    assert(!ferrum_session_waiting()); EXPECT(">>> ");
    board1_online = true;

    // Reopening the port resets echo to off.
    ferrum_session_port_open();
    pc_send("km.version()\n"); EXPECT("kmbox: Ferrum\r\n");

    // Quoted serial lines go raw (minus leading ignored characters).
    uart_len = 0;
    pc_send("  ferrum.serial_mouse(\"AB C\")\n"); EXPECT("");
    assert(memcmp(uart_lines, "ferrum.serial_mouse(\"AB C\")\n", uart_len) == 0);

    // A frame split across reads, and an oversized one skipped whole.
    host_link_rx_t r = {0};
    const uint8_t a[] = {0xFB, 1, 3, 0, 'x', '\r'};
    for (size_t i = 0; i < sizeof a; i++) assert(host_link_rx(&r, a[i]) == HOST_LINK_CONSUMED);
    assert(host_link_rx(&r, '\n') == HOST_LINK_FRAME && r.len == 3 && r.buf[1] == '\r');
    assert(host_link_rx(&r, 'k') == HOST_LINK_NONE);
    const uint8_t big[] = {0xFB, 1, 0xFF, 0xFF};
    for (size_t i = 0; i < sizeof big; i++) host_link_rx(&r, big[i]);
    for (unsigned i = 0; i < 0xFFFF; i++) assert(host_link_rx(&r, 'z') == HOST_LINK_CONSUMED);
    assert(host_link_rx(&r, 'k') == HOST_LINK_NONE);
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
                ROOT / 'lib/fast-protocol/include', ROOT / 'lib/ferrum-parser', ROOT / 'bridge']
    subprocess.run(['cc', '-std=c11', '-Wall', '-Wno-unused-function', '-fsanitize=address,undefined',
                    *[f'-I{p}' for p in includes], str(temp / 'test.c'),
                    str(ROOT / 'lib/kmbox-commands/ferrum_engine.c'), str(ROOT / 'bridge/ferrum_session.c'),
                    str(ROOT / 'lib/ferrum-parser/ferrum_parse.c'), '-o', str(binary)], check=True)
    result = subprocess.run([str(binary)], capture_output=True, text=True)
    assert result.returncode == 0 and 'ok' in result.stdout, result.stdout + result.stderr
    print('Ferrum end to end: echo/prompt, last result, JUNK, ordering, callbacks, timeout, framing: passed')
