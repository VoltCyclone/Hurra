/**
 * makcu_engine.c - MAKCU V4 text API engine (Board 1). See makcu_engine.h.
 *
 * Covered: version, echo, left/right/middle/side1/side2/ms1/ms2, click,
 * move, move_now, wheel, *_mask, move_mask, wheel_mask, lock_*, buttons
 * (streams), baud, getpos, screen, moveto, silent, moving, autorelease,
 * heartbeat, api_version. Everything else in the V4 table answers ERR (see README).
 */

#include "makcu_engine.h"
#include "fast_protocol.h"
#include "kmbox_commands.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static const makcu_platform_t *g_plat;
static volatile bool g_active;
static bool g_echo;                    // off by default: Legacy-API compatible
static volatile uint8_t g_stream_mode; // km.buttons(mode)
static uint32_t g_baud = MAKCU_BAUD_DEFAULT;
static uint32_t g_autorelease_ms;
static uint32_t g_last_cmd_ms;          // last accepted command (autorelease)
static bool g_raw;                      // the line came from a binary frame
static int32_t g_screen_w = 1920, g_screen_h = 1080;
static int32_t g_pos_x = 960, g_pos_y = 540;

// Scheduled clicks (km.click / km.silent) per button
typedef struct {
	uint16_t remaining;
	uint16_t hold;      // 0: random 35-75 ms per click
	bool down;
	uint32_t next_ms;
} click_t;
static click_t g_click[KMBOX_BUTTON_COUNT];

// km.silent: the move back after the click
static bool g_back_pending;
static int32_t g_back_x, g_back_y;

// Physical button changes for the stream: producer = host input path.
#define EV_RING 64
static uint8_t g_ev[EV_RING];
static volatile uint32_t g_ev_head, g_ev_tail;

static uint32_t g_rand = 0x2545F491u;
static uint32_t rand_range(uint32_t lo, uint32_t hi)
{
	g_rand = g_rand * 1664525u + 1013904223u;
	return lo + (g_rand >> 8) % (hi - lo + 1);
}

static bool send(uint8_t kind, const char *s, size_t n)
{
	return g_plat && g_plat->send ? g_plat->send(kind, s, n) : false;
}

//--------------------------------------------------------------------+
// Parsing: km.name(arg, ...) with integer arguments
//--------------------------------------------------------------------+

#define MAX_ARGS 8
typedef struct {
	char name[24];
	int nargs;
	long args[MAX_ARGS];
} mcmd_t;

static bool parse(const char *s, size_t n, mcmd_t *c)
{
	while (n && (s[n - 1] == ' ' || s[n - 1] == '\t')) n--;
	while (n && (*s == ' ' || *s == '\t')) { s++; n--; }
	if (n < 6 || strncmp(s, "km.", 3) != 0 || s[n - 1] != ')') return false;
	s += 3;
	n -= 3;
	size_t i = 0;
	while (i < n && s[i] != '(') i++;
	if (i == 0 || i >= sizeof c->name || i == n) return false;
	memcpy(c->name, s, i);
	c->name[i] = '\0';
	const char *p = s + i + 1, *end = s + n - 1;   // inside the parentheses
	c->nargs = 0;
	while (p < end && *p == ' ') p++;
	if (p == end) return true;
	for (;;) {
		if (c->nargs == MAX_ARGS) return false;
		char tmp[16];
		size_t k = 0;
		while (p < end && *p == ' ') p++;
		while (p < end && *p != ',' && *p != ' ' && k < sizeof tmp - 1) tmp[k++] = *p++;
		tmp[k] = '\0';
		while (p < end && *p == ' ') p++;
		char *e;
		long v = strtol(tmp, &e, 10);
		if (k == 0 || *e != '\0') return false;
		c->args[c->nargs++] = v;
		if (p == end) return true;
		if (*p != ',') return false;
		p++;
	}
}

//--------------------------------------------------------------------+
// Commands
//--------------------------------------------------------------------+

enum { R_OK, R_VALUE, R_ERR, R_VERSION };

static int button_index(const char *name)
{
	static const char *const names[] = {"left", "right", "middle", "side1", "side2", "ms1", "ms2"};
	for (int i = 0; i < 7; i++)
		if (strcmp(name, names[i]) == 0) return i < 5 ? i : i - 2;
	return -1;
}

static bool in16(long v) { return v >= -32768 && v <= 32767; }

static void soft_move(int32_t x, int32_t y)
{
	if ((x || y) && g_plat && g_plat->move) g_plat->move(x, y);
}

static void moveto(int32_t x, int32_t y)
{
	if (x < 0) x = 0;
	if (y < 0) y = 0;
	if (x > g_screen_w - 1) x = g_screen_w - 1;
	if (y > g_screen_h - 1) y = g_screen_h - 1;
	soft_move(x - g_pos_x, y - g_pos_y);
}

static void start_clicks(int b, uint16_t count, uint16_t hold, uint32_t now)
{
	g_click[b] = (click_t){ .remaining = count, .hold = hold, .down = false, .next_ms = now };
}

// Axis mask helpers: KMBOX_DIR_POS is right/down/scroll up.
static void set_dir(kmbox_axis_t ax, uint8_t bit, bool on)
{
	uint8_t cur = kmbox_get_axis_lock_dir(ax);
	kmbox_set_axis_lock_dir(ax, on ? (cur | bit) : (cur & (uint8_t)~bit));
}

static bool lock_target(const char *t, kmbox_axis_t *ax, uint8_t *bits, int *button)
{
	static const struct { const char *n; int8_t button; int8_t ax; uint8_t bits; } map[] = {
		{"ml", 0, -1, 0}, {"mr", 1, -1, 0}, {"mm", 2, -1, 0}, {"ms1", 3, -1, 0}, {"ms2", 4, -1, 0},
		{"mx", -1, KMBOX_AXIS_X, KMBOX_DIR_BOTH}, {"mx+", -1, KMBOX_AXIS_X, KMBOX_DIR_POS},
		{"mx-", -1, KMBOX_AXIS_X, KMBOX_DIR_NEG}, {"my", -1, KMBOX_AXIS_Y, KMBOX_DIR_BOTH},
		{"my+", -1, KMBOX_AXIS_Y, KMBOX_DIR_POS}, {"my-", -1, KMBOX_AXIS_Y, KMBOX_DIR_NEG},
		{"mw", -1, KMBOX_AXIS_W, KMBOX_DIR_BOTH}, {"mw+", -1, KMBOX_AXIS_W, KMBOX_DIR_POS},
		{"mw-", -1, KMBOX_AXIS_W, KMBOX_DIR_NEG},
	};
	for (size_t i = 0; i < sizeof map / sizeof map[0]; i++) {
		if (strcmp(t, map[i].n) != 0) continue;
		*button = map[i].button;
		*ax = (kmbox_axis_t)(map[i].ax < 0 ? 0 : map[i].ax);
		*bits = map[i].bits;
		return true;
	}
	return false;
}

static int run(const mcmd_t *c, uint32_t now, char *val, size_t cap)
{
	const char *n = c->name;
	int na = c->nargs;
	const long *a = c->args;

	if (strcmp(n, "version") == 0) return na == 0 ? R_VERSION : R_ERR;
	if (strcmp(n, "echo") == 0) {
		if (na == 0) { snprintf(val, cap, "%d", g_echo); return R_VALUE; }
		if (na != 1 || (a[0] != 0 && a[0] != 1)) return R_ERR;
		g_echo = a[0];
		return R_OK;
	}
	if (strcmp(n, "api_version") == 0) {
		if (na) return R_ERR;
		snprintf(val, cap, "%d", MAKCU_API_VERSION);
		return R_VALUE;
	}
	int b = button_index(n);
	if (b >= 0) {
		if (na == 0) {
			uint8_t bit = (uint8_t)(1u << b);
			int v = ((kmbox_get_physical_buttons() & bit) ? 1 : 0) | ((kmbox_get_injected_buttons() & bit) ? 2 : 0);
			snprintf(val, cap, "%d", v);
			return R_VALUE;
		}
		if (na != 1 || a[0] < 0 || a[0] > 2) return R_ERR;
		g_click[b].remaining = 0;
		// 0 and the legacy silent release (2) both hand the button back to the mouse.
		kmbox_set_button((kmbox_button_t)b, a[0] == 1, false, now);
		return R_OK;
	}
	if (strcmp(n, "click") == 0) {
		if (na < 1 || na > 3 || a[0] < 1 || a[0] > 5) return R_ERR;
		long count = na >= 2 ? a[1] : 1, hold = na >= 3 ? a[2] : 0;
		if (count < 1 || count > 255 || (na >= 3 && (hold < 1 || hold > 5000))) return R_ERR;
		start_clicks((int)a[0] - 1, (uint16_t)count, (uint16_t)hold, now);
		return R_OK;
	}
	if (strcmp(n, "move") == 0 || strcmp(n, "move_now") == 0) {
		// move accepts and ignores the legacy path parameters.
		if (na < 2 || (strcmp(n, "move_now") == 0 && na != 2) || !in16(a[0]) || !in16(a[1])) return R_ERR;
		soft_move(a[0], a[1]);
		return R_OK;
	}
	if (strcmp(n, "wheel") == 0) {
		if (na != 1 || !in16(a[0])) return R_ERR;
		long d = a[0];
		while (d && g_plat && g_plat->wheel) {
			long step = d > 127 ? 127 : d < -128 ? -128 : d;
			g_plat->wheel((int8_t)step);
			d -= step;
		}
		return R_OK;
	}
	size_t ln = strlen(n);
	if (ln > 5 && strcmp(n + ln - 5, "_mask") == 0 && ln - 5 < 8) {
		char base[8];
		memcpy(base, n, ln - 5);
		base[ln - 5] = '\0';
		int mb = button_index(base);
		if (mb >= 0 && mb < 5 && strcmp(base, "ms1") != 0 && strcmp(base, "ms2") != 0) {
			if (na == 0) { snprintf(val, cap, "%d", kmbox_get_button_lock((kmbox_button_t)mb)); return R_VALUE; }
			if (na != 1 || (a[0] != 0 && a[0] != 1)) return R_ERR;
			kmbox_set_button_lock((kmbox_button_t)mb, a[0]);
			return R_OK;
		}
		if (strcmp(base, "move") == 0) {   // (left, right, down, up)
			uint8_t x = kmbox_get_axis_lock_dir(KMBOX_AXIS_X), y = kmbox_get_axis_lock_dir(KMBOX_AXIS_Y);
			if (na == 0) {
				snprintf(val, cap, "%d,%d,%d,%d", !!(x & KMBOX_DIR_NEG), !!(x & KMBOX_DIR_POS),
				         !!(y & KMBOX_DIR_POS), !!(y & KMBOX_DIR_NEG));
				return R_VALUE;
			}
			if (na != 4) return R_ERR;
			for (int i = 0; i < 4; i++) if (a[i] != 0 && a[i] != 1) return R_ERR;
			set_dir(KMBOX_AXIS_X, KMBOX_DIR_NEG, a[0]);
			set_dir(KMBOX_AXIS_X, KMBOX_DIR_POS, a[1]);
			set_dir(KMBOX_AXIS_Y, KMBOX_DIR_POS, a[2]);
			set_dir(KMBOX_AXIS_Y, KMBOX_DIR_NEG, a[3]);
			return R_OK;
		}
		if (strcmp(base, "wheel") == 0) {  // (down, up)
			uint8_t w = kmbox_get_axis_lock_dir(KMBOX_AXIS_W);
			if (na == 0) {
				snprintf(val, cap, "%d,%d", !!(w & KMBOX_DIR_NEG), !!(w & KMBOX_DIR_POS));
				return R_VALUE;
			}
			if (na != 2 || (a[0] != 0 && a[0] != 1) || (a[1] != 0 && a[1] != 1)) return R_ERR;
			set_dir(KMBOX_AXIS_W, KMBOX_DIR_NEG, a[0]);
			set_dir(KMBOX_AXIS_W, KMBOX_DIR_POS, a[1]);
			return R_OK;
		}
		return R_ERR;
	}
	if (strncmp(n, "lock_", 5) == 0) {
		kmbox_axis_t ax;
		uint8_t bits;
		int lb;
		if (!lock_target(n + 5, &ax, &bits, &lb)) return R_ERR;
		if (na == 0) {
			int v = lb >= 0 ? kmbox_get_button_lock((kmbox_button_t)lb)
			                : (kmbox_get_axis_lock_dir(ax) & bits) == bits;
			snprintf(val, cap, "%d", v);
			return R_VALUE;
		}
		if (na != 1 || (a[0] != 0 && a[0] != 1)) return R_ERR;
		if (lb >= 0) kmbox_set_button_lock((kmbox_button_t)lb, a[0]);
		else set_dir(ax, bits, a[0]);
		return R_OK;
	}
	if (strcmp(n, "buttons") == 0) {
		if (na == 0) { snprintf(val, cap, "%d", g_stream_mode); return R_VALUE; }
		if (na > 2 || a[0] < 0 || a[0] > 3) return R_ERR;   // period accepted and ignored
		g_stream_mode = (uint8_t)a[0];
		return R_OK;
	}
	if (strcmp(n, "baud") == 0) {
		// The PC link is USB CDC: any rate works, so the value is only reported.
		if (na == 0) { snprintf(val, cap, "%lu", (unsigned long)g_baud); return R_VALUE; }
		if (na != 1 || (a[0] != 0 && a[0] != 115200 && a[0] != 4000000)) return R_ERR;
		g_baud = a[0] == 0 ? MAKCU_BAUD_DEFAULT : (uint32_t)a[0];
		return R_OK;
	}
	if (strcmp(n, "getpos") == 0) {
		if (na) return R_ERR;
		snprintf(val, cap, "km.getpos(%ld,%ld)", (long)g_pos_x, (long)g_pos_y);
		return R_VALUE;
	}
	if (strcmp(n, "screen") == 0) {
		if (na == 0) { snprintf(val, cap, "km.screen(%ld,%ld)", (long)g_screen_w, (long)g_screen_h); return R_VALUE; }
		if (na != 2 || a[0] < 1 || a[0] > 32767 || a[1] < 1 || a[1] > 32767) return R_ERR;
		g_screen_w = a[0];
		g_screen_h = a[1];
		g_pos_x = g_screen_w / 2;
		g_pos_y = g_screen_h / 2;
		return R_OK;
	}
	if (strcmp(n, "moveto") == 0) {
		if (na < 2 || a[0] < 0 || a[0] > 32766 || a[1] < 0 || a[1] > 32766) return R_ERR;
		moveto(a[0], a[1]);
		return R_OK;
	}
	if (strcmp(n, "silent") == 0) {
		if (na != 2 || a[0] < 0 || a[0] > 32766 || a[1] < 0 || a[1] > 32766) return R_ERR;
		int32_t x0 = g_pos_x, y0 = g_pos_y;
		moveto(a[0], a[1]);
		int32_t tx = a[0] < g_screen_w ? a[0] : g_screen_w - 1, ty = a[1] < g_screen_h ? a[1] : g_screen_h - 1;
		start_clicks(0, 1, 0, now);
		g_back_pending = true;
		g_back_x = x0 - tx;
		g_back_y = y0 - ty;
		return R_OK;
	}
	if (strcmp(n, "moving") == 0) {
		if (na) return R_ERR;
		snprintf(val, cap, "%d", kmbox_has_pending_movement() || g_back_pending);
		return R_VALUE;
	}
	if (strcmp(n, "heartbeat") == 0) return na ? R_ERR : R_OK;   // restarts the autorelease timer
	if (g_raw && strcmp(n, "phys_buttons") == 0) {   // binary PHYS_BUTTONS (0x55) only
		if (na) return R_ERR;
		snprintf(val, cap, "%u", kmbox_get_physical_buttons());
		return R_VALUE;
	}
	if (strcmp(n, "autorelease") == 0) {
		if (na == 0) { snprintf(val, cap, "%lu", (unsigned long)g_autorelease_ms); return R_VALUE; }
		if (na != 1 || a[0] < 0 || a[0] > 60000) return R_ERR;
		g_autorelease_ms = (uint32_t)a[0];
		return R_OK;
	}
	return R_ERR;
}

void makcu_engine_line(const char *line, size_t len, uint32_t now_ms)
{
	bool raw = len >= 2 && line[0] == 'X' && line[1] == ' ';
	const char *cmd = raw ? line + 2 : line;
	size_t cn = raw ? len - 2 : len;

	mcmd_t c;
	char val[48] = "";
	g_raw = raw;
	int r = parse(cmd, cn, &c) ? run(&c, now_ms, val, sizeof val) : R_ERR;
	if (r != R_ERR) g_last_cmd_ms = now_ms;

	char out[HOST_TEXT_MAX];
	size_t n = 0;
	if (raw) {
		n = (size_t)snprintf(out, sizeof out, "%s%s", r == R_ERR ? "E" : r == R_VALUE ? "V" : "O",
		                     r == R_VALUE ? val : "");
	} else if (r == R_VERSION) {
		n = (size_t)snprintf(out, sizeof out, "km.MAKCU\r\n>>> ");   // never echoed
	} else {
		if (g_echo && len + 2 < sizeof out) {
			memcpy(out, line, len);
			memcpy(out + len, "\r\n", 2);
			n = len + 2;
		}
		const char *body = r == R_VALUE ? val : r == R_ERR ? "ERR" : NULL;
		if (body) n += (size_t)snprintf(out + n, sizeof out - n, "%s\r\n>>> ", body);
		else if (g_echo) n += (size_t)snprintf(out + n, sizeof out - n, ">>> ");
	}
	if (n > sizeof out) n = sizeof out;
	send(HOST_TEXT_RESULT, out, n);
}

//--------------------------------------------------------------------+
// Timers, streams, position
//--------------------------------------------------------------------+

void makcu_engine_physical(uint8_t kind, int32_t a, int32_t b, int32_t c)
{
	(void)b;
	(void)c;
	if (!g_active || kind != KMBOX_PHYS_BUTTONS || g_stream_mode == 0) return;
	uint32_t h = g_ev_head;
	if (h - __atomic_load_n(&g_ev_tail, __ATOMIC_ACQUIRE) >= EV_RING) return;
	g_ev[h % EV_RING] = (uint8_t)a;
	__atomic_store_n(&g_ev_head, h + 1, __ATOMIC_RELEASE);
}

void makcu_engine_output_frame(int32_t x, int32_t y)
{
	if (!g_active) return;
	g_pos_x += x;
	g_pos_y += y;
	if (g_pos_x < 0) g_pos_x = 0;
	if (g_pos_y < 0) g_pos_y = 0;
	if (g_pos_x > g_screen_w - 1) g_pos_x = g_screen_w - 1;
	if (g_pos_y > g_screen_h - 1) g_pos_y = g_screen_h - 1;
}

void makcu_engine_task(uint32_t now)
{
	if (!g_active) return;
	while (g_ev_tail != __atomic_load_n(&g_ev_head, __ATOMIC_ACQUIRE)) {
		uint8_t m = g_ev[g_ev_tail % EV_RING];
		__atomic_store_n(&g_ev_tail, g_ev_tail + 1, __ATOMIC_RELEASE);
		if (g_stream_mode == 3) {
			send(HOST_TEXT_ASYNC, (const char *)&m, 1);
		} else if (g_stream_mode) {
			char s[6] = {'k', 'm', '.', (char)m, '\r', '\n'};
			send(HOST_TEXT_ASYNC, s, sizeof s);
		}
	}
	bool clicking = false;
	for (int b = 0; b < KMBOX_BUTTON_COUNT; b++) {
		click_t *k = &g_click[b];
		if (!k->remaining) continue;
		clicking = true;
		if ((int32_t)(now - k->next_ms) < 0) continue;
		uint32_t t = k->hold ? k->hold : rand_range(35, 75);   // hold and gap are equal
		if (!k->down) {
			kmbox_set_button((kmbox_button_t)b, true, false, now);
			k->down = true;
		} else {
			kmbox_set_button((kmbox_button_t)b, false, false, now);
			k->down = false;
			k->remaining--;
		}
		k->next_ms = now + t;
	}
	if (g_back_pending && !clicking) {
		g_back_pending = false;
		soft_move(g_back_x, g_back_y);
	}
	// km.autorelease: no accepted command for that long while software holds
	// a button or clicks -> cancel the clicks and release the buttons.
	if (g_autorelease_ms && now - g_last_cmd_ms >= g_autorelease_ms &&
	    (kmbox_get_injected_buttons() || clicking)) {
		for (int b = 0; b < KMBOX_BUTTON_COUNT; b++) {
			g_click[b].remaining = 0;
			kmbox_set_button((kmbox_button_t)b, false, false, now);
		}
		g_back_pending = false;
	}
}

void makcu_engine_init(const makcu_platform_t *platform)
{
	g_plat = platform;
}

void makcu_engine_set_active(bool active)
{
	g_active = active;
	if (!active) {
		memset(g_click, 0, sizeof g_click);
		g_back_pending = false;
	}
}

bool makcu_engine_active(void)
{
	return g_active;
}

void makcu_engine_session_reset(void)
{
	g_echo = false;
	g_stream_mode = 0;
}
