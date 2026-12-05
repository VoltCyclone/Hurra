/**
 * makcu_session.c - PC-facing MAKCU session on the bridge. See makcu_session.h.
 */

#include "makcu_session.h"
#include "makcu_protocol.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static const makcu_session_io_t *g_io;

static uint8_t g_q[MAKCU_SESSION_QUEUE];
static size_t g_q_head, g_q_len;
static uint32_t g_last_input_ms, g_now;

static char g_line[MAKCU_LINE_MAX];
static size_t g_line_len;
static bool g_line_overflow;

// The request waiting for Board 1's answer
enum { P_TEXT, P_V2, P_V4 };
enum { C_STATUS, C_U8, C_PAIR, C_U32, C_V4_SILENT, C_INJ };
static bool g_waiting;
static uint32_t g_wait_since;
static uint8_t g_wait_proto, g_wait_cmd, g_wait_conv;

static void pc(const void *d, size_t n)
{
	if (n && g_io && g_io->pc_write) g_io->pc_write(d, n);
}

void makcu_session_init(const makcu_session_io_t *io)
{
	g_io = io;
	makcu_session_port_open();
}

void makcu_session_port_open(void)
{
	g_q_head = g_q_len = 0;
	g_line_len = 0;
	g_line_overflow = false;
	g_waiting = false;
}

bool makcu_session_waiting(void) { return g_waiting; }
size_t makcu_session_space(void) { return MAKCU_SESSION_QUEUE - g_q_len; }

size_t makcu_session_input(const uint8_t *data, size_t len)
{
	size_t n = 0;
	while (n < len && g_q_len < MAKCU_SESSION_QUEUE) {
		g_q[(g_q_head + g_q_len) % MAKCU_SESSION_QUEUE] = data[n++];
		g_q_len++;
	}
	if (n) g_last_input_ms = g_now;
	return n;
}

static uint8_t peek(size_t i) { return g_q[(g_q_head + i) % MAKCU_SESSION_QUEUE]; }
static void drop(size_t n) { g_q_head = (g_q_head + n) % MAKCU_SESSION_QUEUE; g_q_len -= n; }

//--------------------------------------------------------------------+
// Replies
//--------------------------------------------------------------------+

static void v2_reply(uint8_t cmd, const uint8_t *p, uint16_t n)
{
	uint8_t h[4] = {MAKCU_V2_START, cmd, (uint8_t)n, (uint8_t)(n >> 8)};
	pc(h, 4);
	pc(p, n);
}

static void v2_status(uint8_t cmd, bool ok)
{
	uint8_t s = ok ? MAKCU_STATUS_OK : MAKCU_STATUS_ERR;
	v2_reply(cmd, &s, 1);
}

static void v4_reply(uint8_t cmd, const uint8_t *p, uint16_t n)
{
	// MAK_API: LEN is the result length and does not include CMD.
	uint8_t h[5] = {MAKCU_V4_SYNC0, MAKCU_V4_SYNC1, (uint8_t)n, (uint8_t)(n >> 8), cmd};
	pc(h, 5);
	pc(p, n);
}

static void v4_error(uint8_t cmd)
{
	uint8_t e = MAKCU_V4_ERROR;
	v4_reply(cmd, &e, 1);
}

static void put16(uint8_t *p, long v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static void put32(uint8_t *p, unsigned long v)
{
	for (int i = 0; i < 4; i++) p[i] = (uint8_t)(v >> (8 * i));
}

// "a,b" or "km.name(a,b)" -> two integers
static bool parse_pair(const char *s, long *a, long *b)
{
	const char *p = strchr(s, '(');
	p = p ? p + 1 : s;
	char *e;
	*a = strtol(p, &e, 10);
	if (e == p || *e != ',') return false;
	p = e + 1;
	*b = strtol(p, &e, 10);
	return e != p;
}

void makcu_session_result(const uint8_t *text, size_t len)
{
	if (!g_waiting) return;   // late answer after a timeout
	g_waiting = false;
	if (g_wait_proto == P_TEXT) {
		pc(text, len);
		return;
	}
	char r[64];
	if (len >= sizeof r) len = sizeof r - 1;
	memcpy(r, text, len);
	r[len] = '\0';
	bool ok = len > 0 && r[0] != 'E';
	const char *v = r[0] == 'V' ? r + 1 : "";
	uint8_t cmd = g_wait_cmd;
	uint8_t out[8];

	if (g_wait_proto == P_V4) {
		long a, b;
		if (!ok) { v4_error(cmd); return; }
		switch (g_wait_conv) {
		case C_U8:  out[0] = (uint8_t)strtol(v, NULL, 10); v4_reply(cmd, out, 1); break;
		case C_INJ: out[0] = (strtol(v, NULL, 10) & 2) ? 1 : 0; v4_reply(cmd, out, 1); break;
		case C_U32: put32(out, strtoul(v, NULL, 10)); v4_reply(cmd, out, 4); break;
		case C_PAIR:
			if (!parse_pair(v, &a, &b)) { v4_error(cmd); break; }
			put16(out, a); put16(out + 2, b); v4_reply(cmd, out, 4);
			break;
		default: break;   // an accepted SET does not reply
		}
		return;
	}
	switch (g_wait_conv) {
	case C_U8:
		if (!ok) break;
		out[0] = (uint8_t)strtol(v, NULL, 10);
		v2_reply(cmd, out, 1);
		return;
	case C_U32:
		if (!ok) break;
		put32(out, strtoul(v, NULL, 10));
		v2_reply(cmd, out, 4);
		return;
	case C_PAIR: {
		long a, b;
		if (!ok || !parse_pair(v, &a, &b)) break;
		put16(out, a);
		put16(out + 2, b);
		v2_reply(cmd, out, 4);
		return;
	}
	default:
		break;
	}
	v2_status(cmd, ok);
}

//--------------------------------------------------------------------+
// Requests
//--------------------------------------------------------------------+

static void ask(uint8_t proto, uint8_t cmd, uint8_t conv, const char *fmt, ...)
	__attribute__((format(printf, 4, 5)));

#include <stdarg.h>
static void ask(uint8_t proto, uint8_t cmd, uint8_t conv, const char *fmt, ...)
{
	char line[96] = "X ";
	va_list ap;
	va_start(ap, fmt);
	int n = vsnprintf(line + 2, sizeof line - 2, fmt, ap);
	va_end(ap);
	g_wait_proto = proto;
	g_wait_cmd = cmd;
	g_wait_conv = conv;
	if (n < 0 || !g_io || !g_io->board1_line || !g_io->board1_line(line, (size_t)n + 2)) {
		g_waiting = true;           // answer the failure through the normal path
		makcu_session_result((const uint8_t *)"E", 1);
		return;
	}
	g_waiting = true;
	g_wait_since = g_now;
}

static int16_t le16(const uint8_t *p) { return (int16_t)(p[0] | (p[1] << 8)); }
static uint32_t le32(const uint8_t *p) { return p[0] | (p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24); }

static const char *v2_button(uint8_t cmd)
{
	switch (cmd) {
	case MAKCU_CMD_LEFT_BUTTON:   return "left";
	case MAKCU_CMD_RIGHT_BUTTON:  return "right";
	case MAKCU_CMD_MIDDLE_BUTTON: return "middle";
	case MAKCU_CMD_SIDE1_BUTTON:  return "side1";
	case MAKCU_CMD_SIDE2_BUTTON:  return "side2";
	default:                      return NULL;
	}
}

static void handle_v2(uint8_t cmd, const uint8_t *p, uint16_t n)
{
	const char *btn = v2_button(cmd);
	if (btn) {
		if (n == 0) ask(P_V2, cmd, C_U8, "km.%s()", btn);
		else ask(P_V2, cmd, C_STATUS, "km.%s(%u)", btn, p[0]);
		return;
	}
	switch (cmd) {
	case MAKCU_CMD_CLICK:
		if (n < 3) break;
		if (p[2]) ask(P_V2, cmd, C_STATUS, "km.click(%u,%u,%u)", p[0], p[1], p[2]);
		else ask(P_V2, cmd, C_STATUS, "km.click(%u,%u)", p[0], p[1]);
		return;
	case MAKCU_CMD_MOVE:
		if (n < 4) break;
		ask(P_V2, cmd, C_STATUS, "km.move(%d,%d)", le16(p), le16(p + 2));
		return;
	case MAKCU_CMD_MOVETO:
		if (n < 4) break;
		ask(P_V2, cmd, C_STATUS, "km.moveto(%d,%d)", le16(p), le16(p + 2));
		return;
	case MAKCU_CMD_WHEEL:
		if (n < 1) break;
		ask(P_V2, cmd, C_STATUS, "km.wheel(%d)", (int8_t)p[0]);
		return;
	case MAKCU_CMD_GETPOS:
		ask(P_V2, cmd, C_PAIR, "km.getpos()");
		return;
	case MAKCU_CMD_SCREEN:
		if (n == 0) ask(P_V2, cmd, C_PAIR, "km.screen()");
		else if (n >= 4) ask(P_V2, cmd, C_STATUS, "km.screen(%d,%d)", le16(p), le16(p + 2));
		else break;
		return;
	case MAKCU_CMD_BAUD:
		if (n == 0) ask(P_V2, cmd, C_U32, "km.baud()");
		else if (n >= 4) ask(P_V2, cmd, C_STATUS, "km.baud(%lu)", (unsigned long)le32(p));
		else break;
		return;
	case MAKCU_CMD_ECHO:
		if (n == 0) ask(P_V2, cmd, C_U8, "km.echo()");
		else ask(P_V2, cmd, C_STATUS, "km.echo(%u)", p[0]);
		return;
	case MAKCU_CMD_VERSION: {
		static const char v[] = "km.MAKCU";
		v2_reply(cmd, (const uint8_t *)v, sizeof v - 1);
		return;
	}
	default:
		break;
	}
	v2_status(cmd, false);   // not supported here
}

static const char *const v4_lock_target[] = {
	"ml", "mr", "mm", "ms1", "ms2", "mx", "mx+", "mx-", "my", "my+", "my-", "mw", "mw+", "mw-"};
static const char *const v4_button[] = {"left", "right", "middle", "side1", "side2"};

// MAK_API (V4): CMD and the exact payload shape select the operation.
static void handle_v4(uint8_t cmd, const uint8_t *p, uint16_t n)
{
	const uint8_t S = C_V4_SILENT;
	switch (cmd) {
	case 0x10:   // BUTTONS stream mode
		if (n == 0) { ask(P_V4, cmd, C_U8, "km.buttons()"); return; }
		if (n == 1) { ask(P_V4, cmd, S, "km.buttons(%u)", p[0]); return; }
		break;
	case 0x11: case 0x12: case 0x13: case 0x14: case 0x15:
		// GET is the injected shadow only (0/1); text km.left() reports 0..3.
		if (n == 0) { ask(P_V4, cmd, C_INJ, "km.%s()", v4_button[cmd - 0x11]); return; }
		if (n == 1) { ask(P_V4, cmd, S, "km.%s(%u)", v4_button[cmd - 0x11], p[0]); return; }
		break;
	case 0x16:   // MOVE_MASK left, right, down, up
		if (n == 4) { ask(P_V4, cmd, S, "km.move_mask(%u,%u,%u,%u)", p[0], p[1], p[2], p[3]); return; }
		break;
	case 0x17:   // WHEEL_MASK down, up
		if (n == 2) { ask(P_V4, cmd, S, "km.wheel_mask(%u,%u)", p[0], p[1]); return; }
		break;
	case 0x18:   // MOVE
		if (n == 4) { ask(P_V4, cmd, S, "km.move(%d,%d)", le16(p), le16(p + 2)); return; }
		break;
	case 0x19:   // WHEEL
		if (n == 2) { ask(P_V4, cmd, S, "km.wheel(%d)", le16(p)); return; }
		break;
	case 0x1A: case 0x1B: case 0x1C: case 0x1D: case 0x1E:   // *_MASK
		if (n == 1) { ask(P_V4, cmd, S, "km.%s_mask(%u)", v4_button[cmd - 0x1A], p[0]); return; }
		break;
	case 0x55:   // PHYS_BUTTONS
		if (n == 0) { ask(P_V4, cmd, C_U8, "km.phys_buttons()"); return; }
		break;
	case 0x60:   // LOCK: GET target, SET target + state
		if (n >= 1 && p[0] < sizeof v4_lock_target / sizeof v4_lock_target[0]) {
			if (n == 1) { ask(P_V4, cmd, C_U8, "km.lock_%s()", v4_lock_target[p[0]]); return; }
			if (n == 2) { ask(P_V4, cmd, S, "km.lock_%s(%u)", v4_lock_target[p[0]], p[1]); return; }
		}
		break;
	case 0x61:   // CLICK button [count [hold_ms u16]]; hold 0 = random
		if (n == 1) { ask(P_V4, cmd, S, "km.click(%u)", p[0]); return; }
		if (n == 2) { ask(P_V4, cmd, S, "km.click(%u,%u)", p[0], p[1]); return; }
		if (n == 4) {
			uint16_t hold = (uint16_t)(p[2] | (p[3] << 8));
			if (hold) ask(P_V4, cmd, S, "km.click(%u,%u,%u)", p[0], p[1], hold);
			else ask(P_V4, cmd, S, "km.click(%u,%u)", p[0], p[1]);
			return;
		}
		break;
	case 0x62:   // MOVETO
	case 0x65:   // SILENT
		if (n == 4) {
			ask(P_V4, cmd, S, cmd == 0x62 ? "km.moveto(%u,%u)" : "km.silent(%u,%u)",
			    (unsigned)(uint16_t)le16(p), (unsigned)(uint16_t)le16(p + 2));
			return;
		}
		break;
	case 0x63:   // GETPOS
		if (n == 0) { ask(P_V4, cmd, C_PAIR, "km.getpos()"); return; }
		break;
	case 0x64:   // SCREEN
		if (n == 0) { ask(P_V4, cmd, C_PAIR, "km.screen()"); return; }
		if (n == 4) {
			ask(P_V4, cmd, S, "km.screen(%u,%u)", (unsigned)(uint16_t)le16(p), (unsigned)(uint16_t)le16(p + 2));
			return;
		}
		break;
	case 0x66:   // MOVING
		if (n == 0) { ask(P_V4, cmd, C_U8, "km.moving()"); return; }
		break;
	case 0x67:   // MOVE_NOW
		if (n == 4) { ask(P_V4, cmd, S, "km.move_now(%d,%d)", le16(p), le16(p + 2)); return; }
		break;
	case 0x6E:   // AUTORELEASE: empty = query (u32), u32 = set
		if (n == 0) { ask(P_V4, cmd, C_U32, "km.autorelease()"); return; }
		if (n == 4) { ask(P_V4, cmd, S, "km.autorelease(%lu)", (unsigned long)le32(p)); return; }
		break;
	case 0x6F:   // HEARTBEAT
		if (n == 0) { ask(P_V4, cmd, S, "km.heartbeat()"); return; }
		break;
	case 0x70:   // API_VERSION
		if (n == 0) { ask(P_V4, cmd, C_U32, "km.api_version()"); return; }
		break;
	case MAKCU_V4_BAUD:   // legacy V3 set-baud frame: fixed baud:u32 payload
		if (n >= 4) { ask(P_V4, cmd, S, "km.baud(%lu)", (unsigned long)le32(p)); return; }
		break;
	default:
		break;
	}
	v4_error(cmd);   // not supported here, or a payload shape the command doesn't take
}

static void handle_text(void)
{
	size_t s = 0;
	while (s < g_line_len && (g_line[s] == ' ' || g_line[s] == '\t')) s++;
	if (s == g_line_len) return;   // blank line
	if (g_line_overflow || g_line[s] != 'k') {
		static const char err[] = "ERR\r\n>>> ";
		pc(err, sizeof err - 1);
		return;
	}
	g_wait_proto = P_TEXT;
	if (!g_io || !g_io->board1_line || !g_io->board1_line(g_line + s, g_line_len - s)) return;
	g_waiting = true;
	g_wait_since = g_now;
}

static bool v2_known(uint8_t cmd)
{
	return is_makcu_mouse_cmd(cmd) || is_makcu_keyboard_cmd(cmd) ||
	       (is_makcu_misc_cmd(cmd) && cmd != 0xB6);
}

// At the start of a line: a binary frame, if the queued bytes form one.
// Returns 1 handled, 0 not a frame (text), -1 wait for more bytes.
static int try_frame(void)
{
	uint8_t b0 = peek(0);
	bool stale = (uint32_t)(g_now - g_last_input_ms) >= MAKCU_SESSION_FRAME_TIMEOUT_MS;
	if (b0 == MAKCU_V2_START) {
		if (g_q_len < 4) return stale ? 0 : -1;
		uint8_t cmd = peek(1);
		uint16_t len = (uint16_t)(peek(2) | (peek(3) << 8));
		if (!v2_known(cmd) || len > MAKCU_MAX_PAYLOAD) return 0;   // 'P' in text
		if (g_q_len < 4u + len) {
			if (!stale) return -1;
			drop(g_q_len);   // a header with its payload missing: drop it
			return 1;
		}
		uint8_t p[MAKCU_MAX_PAYLOAD];
		for (uint16_t i = 0; i < len; i++) p[i] = peek(4 + i);
		drop(4u + len);
		handle_v2(cmd, p, len);
		return 1;
	}
	if (b0 == MAKCU_V4_SYNC0) {
		if (g_q_len < 2) return stale ? 0 : -1;
		if (peek(1) != MAKCU_V4_SYNC1) return 0;
		if (g_q_len < 5) {
			if (!stale) return -1;
			drop(g_q_len);   // a frame that stopped arriving is discarded after 50 ms
			return 1;
		}
		uint16_t len = (uint16_t)(peek(2) | (peek(3) << 8));
		uint8_t cmd = peek(4);
		// MAK_API LEN is the payload length without CMD. The legacy baud
		// frames (A5/A4, "DE AD 05 00 A5 <u32>") count CMD in LEN.
		bool legacy_baud = (cmd == MAKCU_V4_BAUD || cmd == 0xA4) && len >= 1;
		uint16_t payload = legacy_baud ? (uint16_t)(len - 1) : len;
		if (payload > MAKCU_MAX_PAYLOAD) {
			drop(5);
			v4_error(cmd);
			return 1;
		}
		if (g_q_len < 5u + payload) {
			if (!stale) return -1;
			drop(g_q_len);
			return 1;
		}
		uint8_t p[MAKCU_MAX_PAYLOAD];
		for (uint16_t i = 0; i < payload; i++) p[i] = peek(5 + i);
		drop(5u + payload);
		handle_v4(cmd, p, payload);
		return 1;
	}
	return 0;
}

void makcu_session_task(uint32_t now_ms)
{
	g_now = now_ms;
	if (g_waiting) {
		if ((uint32_t)(now_ms - g_wait_since) < MAKCU_SESSION_RESULT_TIMEOUT_MS) return;
		// Board 1 did not answer: binary callers get an error, text nothing.
		makcu_session_result((const uint8_t *)"E", g_wait_proto == P_TEXT ? 0 : 1);
	}
	while (g_q_len && !g_waiting) {
		if (g_line_len == 0 && !g_line_overflow) {
			int f = try_frame();
			if (f < 0) return;
			if (f > 0) continue;
		}
		uint8_t b = peek(0);
		drop(1);
		if (b == '\r' || b == '\n') {
			handle_text();
			g_line_len = 0;
			g_line_overflow = false;
		} else if (g_line_len < sizeof g_line) {
			g_line[g_line_len++] = (char)b;
		} else {
			g_line_overflow = true;
		}
	}
}
