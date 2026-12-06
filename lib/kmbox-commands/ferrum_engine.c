/**
 * ferrum_engine.c - Ferrum KM API command engine (Board 1).
 *
 * See ferrum_engine.h. The behavior follows the Ferrum KM API (Software API
 * and Legacy API pages); where this hardware cannot do what a command asks,
 * the command takes the spec's "not available" path, as noted inline.
 */

#include "ferrum_engine.h"
#include "ferrum_link.h"
#include "fast_protocol.h"
#include "kmbox_commands.h"

#include <string.h>

//--------------------------------------------------------------------+
// State
//--------------------------------------------------------------------+

static const ferrum_platform_t *g_plat;
static volatile bool g_active;

// Callbacks and ferrum.output
static volatile bool g_cb_buttons, g_cb_axes, g_cb_keys;
static bool g_cb_ctrl_axes, g_cb_ctrl_buttons;
static bool g_output_enabled;
static uint8_t g_output_seq;

// API tweaks (RAM only: there is no Ferrum app here to save them)
static uint32_t g_move_multiplier = FERRUM_DEC_ONE;
static bool g_mouse_rendering = true;   // spec default: enabled
static bool g_no_baseline_frame;
static bool g_no_button_release;
static int64_t g_move_rem_x, g_move_rem_y;

// A device must send input once before software input reaches it, unless
// ferrum.no_baseline_frame is set (Device Presence).
static volatile bool g_seen_mouse, g_seen_kb;

// Keyboard: per-key forced state, physical state and masks.
enum { KEY_NONE = 0, KEY_DOWN, KEY_UP, KEY_CLICK_PRESS, KEY_CLICK_RELEASE };
static uint8_t g_key_state[256];
static uint32_t g_key_deadline[256];
static uint16_t g_key_timers;          // keys in a timed state
static uint8_t g_key_phys[32];
static uint8_t g_key_mask[32];
static uint8_t g_kb_last[8];
static bool g_kb_dirty;

// Physical input queue: one producer (the USB host path), one consumer
// (ferrum_engine_task).
#define EV_AXES    0
#define EV_BUTTONS 1
#define EV_KEYS    2
typedef struct {
	uint8_t kind;
	uint8_t kb[8];
	int32_t a, b, c;
} phys_event_t;
#define EV_RING 64
static phys_event_t g_ev[EV_RING];
static volatile uint32_t g_ev_head, g_ev_tail;

// ferrum.output frames waiting for the next line
#define OUT_MAX 16
typedef struct { uint32_t frame; int32_t x, y, s; uint8_t b; } out_frame_t;
static out_frame_t g_out[OUT_MAX];
static uint8_t g_out_n;
static uint32_t g_out_last_ms;

static uint32_t g_rand = 0x9E3779B9u;

static uint32_t rand_range(uint32_t lo, uint32_t hi)
{
	g_rand = g_rand * 1664525u + 1013904223u;
	return lo + (g_rand >> 8) % (hi - lo + 1);
}

static inline bool bit_get(const uint8_t *m, uint8_t k) { return (m[k >> 3] >> (k & 7)) & 1; }
static inline void bit_put(uint8_t *m, uint8_t k, bool v)
{
	if (v) m[k >> 3] |= (uint8_t)(1u << (k & 7));
	else   m[k >> 3] &= (uint8_t)~(1u << (k & 7));
}

static bool send(uint8_t kind, const char *s, size_t n)
{
	return g_plat && g_plat->send ? g_plat->send(kind, s, n) : false;
}

static bool has_device(ferrum_dev_t dev)
{
	return g_plat && g_plat->has_device ? g_plat->has_device(dev) : false;
}

//--------------------------------------------------------------------+
// Keyboard
//--------------------------------------------------------------------+

static void key_set(uint8_t key, uint8_t state, uint32_t deadline)
{
	bool was_timed = g_key_state[key] >= KEY_UP;
	bool timed = state >= KEY_UP;
	g_key_state[key] = state;
	g_key_deadline[key] = deadline;
	if (was_timed && !timed) g_key_timers--;
	if (!was_timed && timed) g_key_timers++;
	g_kb_dirty = true;
}

static bool key_output(uint8_t key)
{
	switch (g_key_state[key]) {
	case KEY_DOWN:
	case KEY_CLICK_PRESS:
		return true;
	case KEY_UP:
	case KEY_CLICK_RELEASE:
		return false;
	default:
		return bit_get(g_key_phys, key) && !bit_get(g_key_mask, key);
	}
}

static void kb_compose(uint8_t r[8])
{
	memset(r, 0, 8);
	for (int k = 0xE0; k <= 0xE7; k++)
		if (key_output((uint8_t)k)) r[0] |= (uint8_t)(1u << (k - 0xE0));
	int n = 2;
	for (int k = 1; k < 0xE0 && n < 8; k++)
		if (key_output((uint8_t)k)) r[n++] = (uint8_t)k;
}

static void kb_flush(void)
{
	if (!g_kb_dirty) return;
	g_kb_dirty = false;
	uint8_t r[8];
	kb_compose(r);
	if (memcmp(r, g_kb_last, 8) == 0) return;
	memcpy(g_kb_last, r, 8);
	if (g_plat && g_plat->kb_report) g_plat->kb_report(r);
}

static void kb_timers(uint32_t now)
{
	if (g_key_timers == 0) return;
	for (int k = 0; k < 256; k++) {
		uint8_t s = g_key_state[k];
		if (s < KEY_UP || (int32_t)(now - g_key_deadline[k]) < 0) continue;
		if (s == KEY_CLICK_PRESS)
			key_set((uint8_t)k, KEY_CLICK_RELEASE, now + rand_range(125, 175));
		else
			key_set((uint8_t)k, KEY_NONE, 0);
	}
}

static bool kb_usable(void)
{
	return has_device(FERRUM_DEV_KEYBOARD) && (g_seen_kb || g_no_baseline_frame);
}

static void kb_down(uint8_t key, uint32_t now)  { (void)now; if (key) key_set(key, KEY_DOWN, 0); }
static void kb_up(uint8_t key, uint32_t now)    { if (key) key_set(key, KEY_UP, now + rand_range(125, 175)); }
static void kb_press(uint8_t key, uint32_t now) { if (key) key_set(key, KEY_CLICK_PRESS, now + rand_range(75, 125)); }

//--------------------------------------------------------------------+
// Mouse
//--------------------------------------------------------------------+

static bool mouse_usable(void)
{
	return has_device(FERRUM_DEV_MOUSE) && (g_seen_mouse || g_no_baseline_frame);
}

static int32_t apply_multiplier(int32_t v, int64_t *rem)
{
	if (g_move_multiplier == FERRUM_DEC_ONE) return v;
	int64_t total = (int64_t)v * g_move_multiplier + *rem;
	int64_t out = total / FERRUM_DEC_ONE;
	*rem = total - out * FERRUM_DEC_ONE;
	return (int32_t)out;
}

static void do_move(int32_t x, int32_t y)
{
	x = apply_multiplier(x, &g_move_rem_x);
	y = apply_multiplier(y, &g_move_rem_y);
	if ((x || y) && g_plat && g_plat->move) g_plat->move(x, y, g_mouse_rendering);
}

static kmbox_axis_t lock_axis(ferrum_lock_t w)
{
	return w == FERRUM_LOCK_MX ? KMBOX_AXIS_X : w == FERRUM_LOCK_MY ? KMBOX_AXIS_Y : KMBOX_AXIS_W;
}

static uint8_t dir_bits(ferrum_dir_t d)
{
	return d == FERRUM_DIR_POS ? KMBOX_DIR_POS : d == FERRUM_DIR_NEG ? KMBOX_DIR_NEG : KMBOX_DIR_BOTH;
}

//--------------------------------------------------------------------+
// Commands
//--------------------------------------------------------------------+

// Runs one command. When out is not NULL, the command's result is written
// there (it is the line's last result) and its length returned.
static size_t run(const ferrum_cmd_t *c, uint32_t now, char *out)
{
	char scratch[FERRUM_FMT_MAX];
	char *o = out ? out : scratch;
	size_t n = 0;

	switch (c->kind) {
	case FERRUM_CMD_VERSION:
		n = ferrum_fmt_version(o);
		break;
	case FERRUM_CMD_FERRUM_VERSION:
		n = ferrum_fmt_ferrum_version(o);
		break;
	case FERRUM_CMD_MOVE:
		if (mouse_usable()) do_move(c->u.move.x, c->u.move.y);
		break;
	case FERRUM_CMD_WHEEL: {
		int32_t a = c->u.wheel.amount;
		if (a > 127) a = 127;
		if (a < -128) a = -128;
		if (a && mouse_usable() && g_plat && g_plat->wheel) g_plat->wheel((int8_t)a);
		break;
	}
	case FERRUM_CMD_BUTTON: {
		uint8_t phys = kmbox_get_physical_buttons();
		if (c->query) {
			n = ferrum_fmt_bool(o, (phys & c->u.button.mask) != 0);
			break;
		}
		if (!mouse_usable()) break;
		for (int b = 0; b < 5; b++)
			if (c->u.button.mask & (1u << b))
				kmbox_set_button((kmbox_button_t)b, c->u.button.state != 0, !g_no_button_release, now);
		break;
	}
	case FERRUM_CMD_CLICK:
		if (mouse_usable()) kmbox_start_button_click((kmbox_button_t)c->u.click.button, now);
		break;
	case FERRUM_CMD_LOCK: {
		ferrum_lock_t w = c->u.lock.which;
		if (w <= FERRUM_LOCK_MS2) {
			if (c->query) n = ferrum_fmt_bool(o, kmbox_get_button_lock((kmbox_button_t)w));
			else kmbox_set_button_lock((kmbox_button_t)w, c->u.lock.state != 0);
			break;
		}
		kmbox_axis_t ax = lock_axis(w);
		uint8_t bits = dir_bits(c->u.lock.dir);
		uint8_t cur = kmbox_get_axis_lock_dir(ax);
		if (c->query) {
			n = ferrum_fmt_bool(o, (cur & bits) == bits);
		} else {
			kmbox_set_axis_lock_dir(ax, c->u.lock.state ? (cur | bits) : (cur & (uint8_t)~bits));
		}
		break;
	}
	case FERRUM_CMD_SCALE: {
		kmbox_axis_t ax = (kmbox_axis_t)c->u.scale.axis;
		if (!c->query) {
			kmbox_set_axis_scale(ax, dir_bits(c->u.scale.dir), c->u.scale.value);
		} else if (c->u.scale.dir == FERRUM_DIR_BOTH) {
			n = ferrum_fmt_scale_pair(o, kmbox_get_axis_scale(ax, false), kmbox_get_axis_scale(ax, true));
		} else {
			n = ferrum_fmt_decimal(o, kmbox_get_axis_scale(ax, c->u.scale.dir == FERRUM_DIR_NEG));
		}
		break;
	}
	case FERRUM_CMD_CATCH_XY: {
		int32_t x = 0, y = 0;
		kmbox_catch_xy(c->u.catch_xy.dur_ms, c->u.catch_xy.include_sw, now, &x, &y);
		n = ferrum_fmt_pair(o, x, y);
		break;
	}
	case FERRUM_CMD_KB_DOWN:
		if (kb_usable()) kb_down(c->u.key.key, now);
		break;
	case FERRUM_CMD_KB_UP:
		if (kb_usable()) kb_up(c->u.key.key, now);
		break;
	case FERRUM_CMD_KB_PRESS:
		if (kb_usable()) kb_press(c->u.key.key, now);
		break;
	case FERRUM_CMD_KB_MULTIDOWN:
	case FERRUM_CMD_KB_MULTIUP:
	case FERRUM_CMD_KB_MULTIPRESS:
		if (!kb_usable()) break;
		for (int i = 0; i < c->u.multi.count; i++) {
			uint8_t k = c->u.multi.keys[i];
			if (c->kind == FERRUM_CMD_KB_MULTIDOWN) kb_down(k, now);
			else if (c->kind == FERRUM_CMD_KB_MULTIUP) kb_up(k, now);
			else kb_press(k, now);   // a different random duration per key
		}
		break;
	case FERRUM_CMD_KB_ISDOWN:
		// The physical state: masks only hide keys from the Output PC.
		n = ferrum_fmt_bool(o, c->u.key.valid && c->u.key.key && bit_get(g_key_phys, c->u.key.key));
		break;
	case FERRUM_CMD_KB_MASK:
		if (c->query) {
			n = ferrum_fmt_bool(o, bit_get(g_key_mask, c->u.mask.key));
		} else {
			bit_put(g_key_mask, c->u.mask.key, c->u.mask.state != 0);
			g_kb_dirty = true;
		}
		break;
	case FERRUM_CMD_INIT:
		memset(g_key_mask, 0, sizeof g_key_mask);
		g_kb_dirty = true;
		break;
	case FERRUM_CMD_CB_BUTTONS:
		if (c->query) n = ferrum_fmt_bool(o, g_cb_buttons);
		else g_cb_buttons = c->u.cb.enable != 0;
		break;
	case FERRUM_CMD_CB_AXES:
		if (c->query) n = ferrum_fmt_bool(o, g_cb_axes);
		else g_cb_axes = c->u.cb.enable != 0;
		break;
	case FERRUM_CMD_CB_KEYS:
		if (c->query) n = ferrum_fmt_bool(o, g_cb_keys);
		else g_cb_keys = c->u.cb.enable != 0;
		break;
	case FERRUM_CMD_CB_CTRL_AXES:
		// No controller can be designated on this board, so these
		// callbacks never fire; the setting is still kept and reported.
		if (c->query) n = ferrum_fmt_bool(o, g_cb_ctrl_axes);
		else g_cb_ctrl_axes = c->u.cb.enable != 0;
		break;
	case FERRUM_CMD_CB_CTRL_BUTTONS:
		if (c->query) n = ferrum_fmt_bool(o, g_cb_ctrl_buttons);
		else g_cb_ctrl_buttons = c->u.cb.enable != 0;
		break;
	case FERRUM_CMD_HAS_DEVICE:
		n = ferrum_fmt_bool(o, has_device(c->u.has.dev));
		break;
	case FERRUM_CMD_DEVICE_ID: {
		uint16_t vid = 0x046d, pid = 0xc53f;   // spec defaults with no peripheral
		uint16_t v, p;
		if (g_plat && g_plat->device_ids && g_plat->device_ids(&v, &p)) {
			vid = v;
			pid = p;
		}
		n = ferrum_fmt_device_id(o, c->u.device_id.pid, c->u.device_id.pid ? pid : vid);
		break;
	}
	case FERRUM_CMD_CONTROLLER:
		// Commands to a device type that isn't connected are discarded,
		// and a controller query has nothing to report.
		break;
	case FERRUM_CMD_BAUD:
		// Legacy API: no response. The PC link is USB CDC, so the rate the
		// host opens the port at does not matter.
		break;
	case FERRUM_CMD_HUMAN:
		break;
	case FERRUM_CMD_OUTPUT:
		if (c->query) {
			n = ferrum_fmt_bool(o, g_output_enabled);
		} else {
			g_output_enabled = c->u.cb.enable != 0;
			g_out_n = 0;
		}
		break;
	case FERRUM_CMD_TWEAK:
		switch (c->u.tweak.which) {
		case FERRUM_TWEAK_MOVE_MULTIPLIER:
			if (c->query) n = ferrum_fmt_decimal(o, g_move_multiplier);
			else { g_move_multiplier = c->u.tweak.value; g_move_rem_x = g_move_rem_y = 0; }
			break;
		case FERRUM_TWEAK_MOUSE_RENDERING:
			if (c->query) n = ferrum_fmt_bool(o, g_mouse_rendering);
			else g_mouse_rendering = c->u.tweak.value != 0;
			break;
		case FERRUM_TWEAK_NO_BASELINE_FRAME:
			if (c->query) n = ferrum_fmt_bool(o, g_no_baseline_frame);
			else g_no_baseline_frame = c->u.tweak.value != 0;
			break;
		case FERRUM_TWEAK_NO_BUTTON_RELEASE:
			if (c->query) n = ferrum_fmt_bool(o, g_no_button_release);
			else g_no_button_release = c->u.tweak.value != 0;
			break;
		}
		break;
	case FERRUM_CMD_SETTINGS_LOCKED:
		n = ferrum_fmt_bool(o, false);
		break;
	case FERRUM_CMD_SERIAL:
		if (!g_plat) break;
		if (c->u.serial.op == FERRUM_SERIAL_QUERY) {
			char s[FERRUM_SERIAL_MAX];
			uint8_t len = 0;
			// No device of that type: no response.
			if (g_plat->serial_get && g_plat->serial_get(c->u.serial.dev, s, &len))
				n = ferrum_fmt_serial(o, s, len);
		} else if (c->u.serial.op == FERRUM_SERIAL_SET) {
			if (g_plat->serial_set) g_plat->serial_set(c->u.serial.dev, c->u.serial.str, c->u.serial.len);
		} else if (g_plat->serial_reset) {
			g_plat->serial_reset(c->u.serial.dev);
		}
		break;
	case FERRUM_CMD_PROXY_START:
	case FERRUM_CMD_PROXY_MODIFY:
	case FERRUM_CMD_PROXY_STOP:
		// The Mouse Proxy API is not available here (see README): start is
		// ignored as when no mouse input has arrived, so the proxy never runs.
		break;
	case FERRUM_CMD_PROXY_FETCH:
		// A proxy that isn't running fetches an empty list.
		n = ferrum_fmt_fetch_begin(o);
		n += ferrum_fmt_fetch_end(o + n);
		break;
	case FERRUM_CMD_ECHO:      // the bridge owns the echo
	default:
		break;
	}
	return out ? n : 0;
}

void ferrum_engine_line(const char *line, size_t len, uint32_t now_ms)
{
	static ferrum_parser_t ps;
	ferrum_parse_status_t st = ferrum_parse_begin(&ps, line, len);
	if (st == FERRUM_PARSE_EMPTY || st == FERRUM_PARSE_JUNK) return;

	int owner = ferrum_link_result_owner(&ps);
	int last = -1, i = 0;
	ferrum_cmd_t c;
	while (ferrum_parse_next(&ps, &c, &st)) {
		if (st == FERRUM_PARSE_OK && ferrum_cmd_has_result(&c)) last = i;
		i++;
	}
	ferrum_parse_rewind(&ps);

	char res[FERRUM_FMT_MAX];
	size_t rn = 0;
	i = 0;
	while (ferrum_parse_next(&ps, &c, &st)) {
		if (st == FERRUM_PARSE_OK) {
			size_t n = run(&c, now_ms, i == last ? res : NULL);
			if (i == last) rn = n;
		}
		i++;
	}
	kb_flush();
	if (owner == FERRUM_LINK_RESULT_BOARD1) send(HOST_TEXT_RESULT, res, rn);
}

//--------------------------------------------------------------------+
// Physical input, callbacks, output
//--------------------------------------------------------------------+

static void ev_push(const phys_event_t *e)
{
	uint32_t h = g_ev_head;
	if (h - __atomic_load_n(&g_ev_tail, __ATOMIC_ACQUIRE) >= EV_RING) return;  // full: drop
	g_ev[h % EV_RING] = *e;
	__atomic_store_n(&g_ev_head, h + 1, __ATOMIC_RELEASE);
}

void ferrum_engine_physical(uint8_t kind, int32_t a, int32_t b, int32_t c)
{
	if (!g_active) return;
	g_seen_mouse = true;
	if (kind == KMBOX_PHYS_AXES && !g_cb_axes) return;
	if (kind == KMBOX_PHYS_BUTTONS && !g_cb_buttons) return;
	phys_event_t e = { .kind = kind == KMBOX_PHYS_AXES ? EV_AXES : EV_BUTTONS, .a = a, .b = b, .c = c };
	ev_push(&e);
}

bool ferrum_engine_kb_physical(const uint8_t report[8])
{
	if (!g_active) return false;
	g_seen_kb = true;
	phys_event_t e = { .kind = EV_KEYS };
	memcpy(e.kb, report, 8);
	ev_push(&e);
	return true;
}

static void kb_physical_apply(const uint8_t r[8])
{
	uint8_t prev[32];
	memcpy(prev, g_key_phys, sizeof prev);
	memset(g_key_phys, 0, sizeof g_key_phys);
	for (int m = 0; m < 8; m++)
		if (r[0] & (1u << m)) bit_put(g_key_phys, (uint8_t)(0xE0 + m), true);
	for (int i = 2; i < 8; i++)
		if (r[i] > 3) bit_put(g_key_phys, r[i], true);   // 1..3 are error codes
	if (memcmp(prev, g_key_phys, sizeof prev) == 0) return;
	g_kb_dirty = true;
	if (!g_cb_keys) return;
	uint8_t keys[6] = {0};
	int n = 0;
	for (int k = 1; k < 256 && n < 6; k++)
		if (bit_get(g_key_phys, (uint8_t)k)) keys[n++] = (uint8_t)k;
	char buf[FERRUM_FMT_MAX];
	send(HOST_TEXT_ASYNC, buf, ferrum_fmt_keys_cb(buf, keys));
}

void ferrum_engine_output_frame(uint32_t frame, int32_t x, int32_t y, int32_t scroll, uint8_t buttons)
{
	if (!g_active || !g_output_enabled) return;
	if (g_out_n == OUT_MAX) return;   // the next line is full; the gap shows
	g_out[g_out_n++] = (out_frame_t){ frame, x, y, scroll, buttons };
}

static void output_flush(uint32_t now)
{
	if (!g_output_enabled || g_out_n == 0) return;
	if (g_out_n < OUT_MAX && (now - g_out_last_ms) < 1) return;   // at most once per ms
	g_out_last_ms = now;
	char buf[OUT_MAX * 48 + 64];
	size_t n = ferrum_fmt_output_begin(buf, g_output_seq);
	for (uint8_t i = 0; i < g_out_n; i++) {
		out_frame_t *f = &g_out[i];
		n += ferrum_fmt_output_frame(buf + n, i == 0, f->frame, f->x, f->y, f->s, f->b);
	}
	n += ferrum_fmt_output_end(buf + n);
	g_out_n = 0;
	// The sequence advances even if the link drops the line, so the PC sees the gap.
	g_output_seq++;
	send(HOST_TEXT_ASYNC, buf, n);
}

void ferrum_engine_task(uint32_t now_ms)
{
	if (!g_active) return;
	while (g_ev_tail != __atomic_load_n(&g_ev_head, __ATOMIC_ACQUIRE)) {
		phys_event_t e = g_ev[g_ev_tail % EV_RING];
		__atomic_store_n(&g_ev_tail, g_ev_tail + 1, __ATOMIC_RELEASE);
		char buf[FERRUM_FMT_MAX];
		if (e.kind == EV_AXES && g_cb_axes)
			send(HOST_TEXT_ASYNC, buf, ferrum_fmt_axes_cb(buf, e.a, e.b, e.c));
		else if (e.kind == EV_BUTTONS && g_cb_buttons)
			send(HOST_TEXT_ASYNC, buf, ferrum_fmt_buttons_cb(buf, (uint8_t)e.a));
		else if (e.kind == EV_KEYS)
			kb_physical_apply(e.kb);
	}
	if (!has_device(FERRUM_DEV_MOUSE)) g_seen_mouse = false;
	if (!has_device(FERRUM_DEV_KEYBOARD)) g_seen_kb = false;
	kb_timers(now_ms);
	kb_flush();
	output_flush(now_ms);
}

//--------------------------------------------------------------------+
// Lifecycle
//--------------------------------------------------------------------+

void ferrum_engine_init(const ferrum_platform_t *platform)
{
	g_plat = platform;
	kmbox_set_physical_observer(ferrum_engine_physical);
}

void ferrum_engine_session_reset(void)
{
	// Closing the port disables ferrum.output (Hardware Output: Using the
	// Serial Port). The echo is reset by the bridge, which owns it.
	g_output_enabled = false;
	g_out_n = 0;
}

void ferrum_engine_set_active(bool active)
{
	if (g_active == active) return;
	g_active = active;
	if (!active) {
		// Drop keyboard overrides so the passthrough starts clean.
		memset(g_key_state, 0, sizeof g_key_state);
		g_key_timers = 0;
		g_output_enabled = false;
	}
}

bool ferrum_engine_active(void)
{
	return g_active;
}
