"""Board 1 Ferrum engine: run forwarded lines against the real kmbox state and
check the result frames and callbacks the bridge would relay to the PC."""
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
#include "fast_protocol.h"

static char out[8192];
static size_t out_len;
static int results, asyncs;
static uint8_t last_kind;
static bool mouse_on = true, kb_on = true;
static int32_t moved_x, moved_y, wheeled;
static bool last_rendered;
static uint8_t kb[8];
static int kb_reports;

static bool p_send(uint8_t kind, const char *s, size_t n) {
    assert(out_len + n < sizeof out);
    memcpy(out + out_len, s, n); out_len += n;
    if (kind == HOST_TEXT_RESULT) results++; else asyncs++;
    last_kind = kind;
    return true;
}
static bool p_has(ferrum_dev_t d) {return d == FERRUM_DEV_MOUSE ? mouse_on : d == FERRUM_DEV_KEYBOARD ? kb_on : false;}
static void p_move(int32_t x, int32_t y, bool r) {moved_x += x; moved_y += y; last_rendered = r;}
static void p_wheel(int8_t a) {wheeled += a;}
static void p_kb(const uint8_t r[8]) {memcpy(kb, r, 8); kb_reports++;}
static const ferrum_platform_t plat = {
    .send = p_send, .has_device = p_has, .move = p_move, .wheel = p_wheel, .kb_report = p_kb,
};

static uint32_t now = 1000;
static void reset(void) {out_len = 0; results = asyncs = 0; memset(out, 0, sizeof out);}
static void line(const char *s) {reset(); ferrum_engine_line(s, strlen(s), now);}
static void expect(const char *s) {
    if (out_len != strlen(s) || memcmp(out, s, out_len) != 0) {
        fprintf(stderr, "expected [%s] got [%.*s]\n", s, (int)out_len, out);
        assert(0);
    }
}
static void tick(uint32_t ms) {
    for (uint32_t i = 0; i < ms; i++) {now++; kmbox_update_states(now); ferrum_engine_task(now);}
}

int main(void) {
    kmbox_commands_init();
    ferrum_engine_init(&plat);
    ferrum_engine_set_active(true);

    // Results: only the line's last result, as one RESULT frame.
    line("km.version()"); expect("kmbox: Ferrum\r\n"); assert(results == 1 && last_kind == HOST_TEXT_RESULT);
    line("ferrum.version()"); expect("v2.0.5\r\n");
    line("km.version();km.has_mouse();km.has_controller()"); expect("0\r\n"); assert(results == 1);
    line("km.move(1, 2)"); assert(out_len == 0 && results == 0);           // no result, no frame
    line("km.version(); km.echo()"); assert(results == 0);                 // bridge answers echo()
    line("km.echo(0)"); assert(results == 0);
    line("hello there"); assert(results == 0);                            // JUNK
    line("km.bogus()"); assert(results == 0);                             // UNKNOWN: bridge echoes only
    line("device.VID()"); expect("VID=046d\r\n");
    line("device.PID()"); expect("PID=c53f\r\n");
    line("ferrum.serial_mouse()"); assert(results == 1 && out_len == 0); // no serial support: no response
    line("ferrum.settings_locked()"); expect("0\r\n");
    line("mouse_proxy.start(10)"); assert(results == 0);
    line("mouse_proxy.fetch()"); expect("[  ]\r\n");

    // Software input waits for the mouse's first report (no_baseline_frame 0).
    line("km.move(5, 6)"); assert(moved_x == 0 && moved_y == 0);
    line("ferrum.no_baseline_frame()"); expect("0\r\n");
    kmbox_update_physical_buttons(0); kmbox_accumulate_mouse(1, 0, 0, 0);  // first device input
    kmbox_get_mouse_report_16(&(uint8_t){0}, &(int16_t){0}, &(int16_t){0}, &(int8_t){0}, &(int8_t){0});
    line("ferrum.mouse_rendering()"); expect("1\r\n");                  // spec default
    line("km.move(5, 6)"); assert(moved_x == 5 && moved_y == 6 && last_rendered);
    line("km.wheel(300)"); assert(wheeled == 127);
    line("km.wheel(-300)"); assert(wheeled == -1);

    // Multiple commands run in order; the last result wins.
    moved_x = moved_y = 0;
    line("km.move(1,1);km.move(2,2);km.left()"); assert(moved_x == 3 && moved_y == 3); expect("0\r\n");

    // move_multiplier carries the fraction.
    moved_x = 0;
    line("ferrum.move_multiplier(0.5)"); assert(results == 0);
    line("ferrum.move_multiplier()"); expect("0.5\r\n");
    line("km.move(3, 0)"); line("km.move(3, 0)"); assert(moved_x == 3);
    line("ferrum.move_multiplier(1)");
    line("ferrum.mouse_rendering(0)"); line("km.move(1, 0)"); assert(!last_rendered);
    line("ferrum.mouse_rendering()"); expect("0\r\n");
    line("ferrum.mouse_rendering(1)");

    // Buttons: forced press, timed release, physical getter.
    line("km.left(1)"); tick(1); assert(kmbox_get_current_buttons() & 1);
    line("km.left()"); expect("0\r\n");                                    // physical state
    line("km.left(0)"); tick(1); assert(!(kmbox_get_current_buttons() & 1));
    kmbox_update_physical_buttons(1); tick(100); assert(!(kmbox_get_current_buttons() & 1)); // still forced up
    tick(80); assert(kmbox_get_current_buttons() & 1);                     // back to physical
    line("km.left()"); expect("1\r\n");
    // Button lock masks the physical press, not software.
    line("km.lock_ml(1)"); tick(1); assert(!(kmbox_get_current_buttons() & 1));
    line("km.lock_ml()"); expect("1\r\n");
    line("km.left(1)"); tick(1); assert(kmbox_get_current_buttons() & 1);
    line("ferrum.no_button_release(1)"); line("km.left(0)"); tick(1); assert(!(kmbox_get_current_buttons() & 1));
    line("ferrum.no_button_release(0)"); line("km.lock_ml(0)"); kmbox_update_physical_buttons(0); tick(1);

    // Directional axis locks and scales act on physical input only.
    int16_t x, y; int8_t w, p; uint8_t b;
    kmbox_get_mouse_report_16(&b, &x, &y, &w, &p);
    line("km.lock_mx+(1)"); line("km.lock_mx-(1)"); line("km.lock_mx()"); expect("1\r\n");
    line("km.lock_mx+(0)"); line("km.lock_mx+()"); expect("0\r\n");
    line("km.lock_mx-()"); expect("1\r\n");
    line("km.lock_mx()"); expect("0\r\n");
    kmbox_accumulate_mouse(-4, 0, 0, 0); kmbox_accumulate_mouse(4, 0, 0, 0);
    kmbox_get_mouse_report_16(&b, &x, &y, &w, &p); assert(x == 4);
    kmbox_add_mouse_movement(-7, 0);                                       // software passes
    kmbox_get_mouse_report_16(&b, &x, &y, &w, &p); assert(x == -7);
    line("km.lock_mx-(0)");
    line("km.scale_my(0.5)"); line("km.scale_my()"); expect("(0.5, 0.5)\r\n");
    line("km.scale_my+(2)"); line("km.scale_my+()"); expect("2.0\r\n");
    kmbox_accumulate_mouse(0, 1, 0, 0); kmbox_accumulate_mouse(0, 1, 0, 0);
    kmbox_accumulate_mouse(0, -1, 0, 0); kmbox_accumulate_mouse(0, -1, 0, 0);
    kmbox_get_mouse_report_16(&b, &x, &y, &w, &p); assert(y == 4 - 1);
    line("km.scale_my(1)");
    line("km.lock_mw(1)"); kmbox_accumulate_mouse(0, 0, 1, 0);
    kmbox_get_mouse_report_16(&b, &x, &y, &w, &p); assert(w == 0);
    line("km.lock_mw(0)");

    // catch_xy: physical input by default, software too on request.
    now += 2000; tick(1);
    kmbox_accumulate_mouse(10, -20, 0, 0); kmbox_add_mouse_movement(100, 100);
    line("km.catch_xy()"); expect("(10, -20)\r\n");
    line("km.catch_xy(500, true)"); expect("(110, 80)\r\n");
    now += 600; tick(1);
    line("km.catch_xy(500)"); expect("(0, 0)\r\n");

    // Callbacks: raw button byte (13 is CR), axes before scaling.
    kmbox_get_mouse_report_16(&b, &x, &y, &w, &p);
    line("km.buttons(1)"); line("km.buttons()"); expect("1\r\n");
    reset(); kmbox_update_physical_buttons(0x0D); tick(1);
    assert(asyncs == 1 && out_len == 10 && memcmp(out, "km.\r\r\n>>> ", 10) == 0);
    line("km.buttons(0)"); kmbox_update_physical_buttons(0); tick(1);
    line("km.axes(1)"); line("km.scale_mx(0)");
    reset(); kmbox_accumulate_mouse(3, -2, 1, 0); tick(1); expect("Axes(3, -2, 1)\r\n>>> ");
    line("km.axes(0)"); line("km.scale_mx(1)");

    // Keyboard: needs a keyboard and its first report.
    uint8_t rep[8] = {0};
    line("km.down(a)"); tick(1); assert(kb_reports == 0);
    assert(ferrum_engine_kb_physical(rep)); tick(1);
    line("km.down(a)"); tick(1); assert(kb[2] == 4);
    line("km.isdown(a)"); expect("0\r\n");                                 // physical state
    line("km.up(a)"); tick(1); assert(kb[2] == 0);
    rep[2] = 4; ferrum_engine_kb_physical(rep); tick(100); assert(kb[2] == 0);   // forced up
    tick(80); assert(kb[2] == 4);                                          // back to physical
    line("km.isdown(a)"); expect("1\r\n");
    line("km.mask(a, 1)"); tick(1); assert(kb[2] == 0);
    line("km.mask(a)"); expect("1\r\n");
    line("km.init()"); tick(1); assert(kb[2] == 4);
    line("km.keys(1)");
    reset(); rep[0] = 0x02; rep[3] = 5; ferrum_engine_kb_physical(rep); tick(1);
    expect("Keys(4, 5, 225)\r\n>>> ");
    line("km.keys(0)");
    memset(rep, 0, 8); ferrum_engine_kb_physical(rep); tick(1);
    line("km.press(b)"); tick(1); assert(kb[2] == 5);
    tick(130); assert(kb[2] == 0);
    tick(200); assert(kb[2] == 0);
    line("km.multidown(a, b, 224)"); tick(1); assert(kb[0] == 1 && kb[2] == 4 && kb[3] == 5);
    line("km.multiup(a, b, 224)"); tick(1); assert(kb[0] == 0 && kb[2] == 0);
    kb_on = false; tick(1); kb_on = true;                                  // unplug: wait for input again
    line("km.down(c)"); tick(1); assert(kb[2] == 0);

    // ferrum.output: frames the Output PC received, once per ms, seq wraps.
    line("ferrum.output(1)"); line("ferrum.output()"); expect("1\r\n");
    reset(); ferrum_engine_output_frame(77, 1, -2, 0, 1); ferrum_engine_output_frame(78, 0, 0, 0, 1); tick(1);
    expect("MouseOutput(0, [(77, 1, -2, 0, 1), (78, 0, 0, 0, 1)])\r\n>>> ");
    reset(); ferrum_engine_output_frame(79, 0, 0, 0, 0); tick(1);
    expect("MouseOutput(1, [(79, 0, 0, 0, 0)])\r\n>>> ");
    ferrum_engine_session_reset();                                         // port closed
    reset(); ferrum_engine_output_frame(80, 0, 0, 0, 0); tick(1); assert(out_len == 0);

    // Inactive (other dialect): nothing queued, keyboard passes through.
    ferrum_engine_set_active(false);
    assert(!ferrum_engine_kb_physical(rep));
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
    subprocess.run(['cc', '-std=c11', '-Wall', '-Wno-unused-function', '-fsanitize=address,undefined',
                    f'-I{temp}', f'-I{ROOT / "lib/kmbox-commands"}', f'-I{ROOT / "lib/hid-defs/include"}',
                    f'-I{ROOT / "lib/fast-protocol/include"}', f'-I{ROOT / "lib/ferrum-parser"}',
                    str(temp / 'test.c'), str(ROOT / 'lib/kmbox-commands/ferrum_engine.c'),
                    str(ROOT / 'lib/ferrum-parser/ferrum_parse.c'), '-o', str(binary)], check=True)
    result = subprocess.run([str(binary)], capture_output=True, text=True)
    assert result.returncode == 0 and 'ok' in result.stdout, result.stdout + result.stderr
    print('Ferrum engine: results, last-result rule, locks, scales, catch_xy, callbacks, keyboard, output: passed')
