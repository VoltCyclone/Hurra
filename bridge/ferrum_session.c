/**
 * ferrum_session.c - PC-facing Ferrum KM API session on the bridge.
 * See ferrum_session.h.
 */

#include "ferrum_session.h"
#include "ferrum_parse.h"
#include "ferrum_link.h"

#include <string.h>

static const ferrum_session_io_t *g_io;
static bool g_echo;                 // off by default (Legacy API compatible)
static ferrum_line_t g_lb;

// PC input waiting to be split into lines
static uint8_t g_q[FERRUM_SESSION_QUEUE];
static size_t g_q_head, g_q_len;

// A forwarded line whose result has not come back yet
static bool g_waiting;
static uint32_t g_wait_since;
static bool g_wait_armed;           // g_wait_since holds a real time
static uint32_t g_now;

static const char PROMPT[] = ">>> ";

static void pc(const void *d, size_t n)
{
	if (n && g_io && g_io->pc_write) g_io->pc_write(d, n);
}

void ferrum_session_init(const ferrum_session_io_t *io)
{
	g_io = io;
	ferrum_session_port_open();
}

void ferrum_session_port_open(void)
{
	// Spec: echo resets when the port is closed; our default is off.
	g_echo = false;
	ferrum_line_reset(&g_lb);
	g_q_head = g_q_len = 0;
	g_waiting = false;
}

bool ferrum_session_echo(void) { return g_echo; }
bool ferrum_session_waiting(void) { return g_waiting; }

size_t ferrum_session_space(void)
{
	return FERRUM_SESSION_QUEUE - g_q_len;
}

size_t ferrum_session_input(const uint8_t *data, size_t len)
{
	size_t n = 0;
	while (n < len && g_q_len < FERRUM_SESSION_QUEUE) {
		g_q[(g_q_head + g_q_len) % FERRUM_SESSION_QUEUE] = data[n++];
		g_q_len++;
	}
	return n;
}

static void finish_line(void)
{
	if (g_echo) pc(PROMPT, sizeof PROMPT - 1);
}

void ferrum_session_result(const uint8_t *text, size_t len)
{
	if (!g_waiting) return;   // late result after a timeout: drop it
	g_waiting = false;
	pc(text, len);
	finish_line();
}

// Text Board 1 can take as a line: normalized commands, or a quoted serial
// line raw. Board 1 reads a line starting with a non-letter as a binary
// packet (0x20 is FAST_CMD_XBOX_INPUT), so leading ignored characters go.
static bool forward(const ferrum_parser_t *ps, const char *raw, size_t raw_len)
{
	if (!g_io || !g_io->board1_line) return false;
	if (!ps->serial_line) return g_io->board1_line(ps->norm, ps->len);
	while (raw_len && !((*raw >= 'a' && *raw <= 'z') || (*raw >= 'A' && *raw <= 'Z'))) {
		raw++;
		raw_len--;
	}
	return g_io->board1_line(raw, raw_len);
}

static void handle_line(const char *raw, size_t len)
{
	static ferrum_parser_t ps;
	ferrum_parse_status_t st = ferrum_parse_begin(&ps, raw, len);
	if (st == FERRUM_PARSE_JUNK && g_io && g_io->junk_line) g_io->junk_line(raw, len);
	if (st == FERRUM_PARSE_EMPTY || st == FERRUM_PARSE_JUNK) return;  // no output at all

	// Echo changes apply first: km.echo(0) is not echoed itself.
	bool board1 = false;
	ferrum_cmd_t c;
	while (ferrum_parse_next(&ps, &c, &st)) {
		if (st != FERRUM_PARSE_OK) continue;   // UNKNOWN/BAD_ARGS: echoed, no effect
		if (c.kind == FERRUM_CMD_ECHO) {
			if (!c.query) g_echo = c.u.cb.enable != 0;
			continue;
		}
		board1 = true;
		if (c.kind == FERRUM_CMD_MOVE && g_io && g_io->on_move) g_io->on_move(c.u.move.x, c.u.move.y);
	}
	int owner = ferrum_link_result_owner(&ps);

	bool sent = board1 && forward(&ps, raw, len);

	if (g_echo) {
		pc(raw, len);
		pc("\r\n", 2);
	}
	if (owner == FERRUM_LINK_RESULT_ECHO) {
		char buf[FERRUM_FMT_MAX];
		pc(buf, ferrum_fmt_bool(buf, g_echo));
	} else if (owner == FERRUM_LINK_RESULT_BOARD1 && sent) {
		g_waiting = true;
		g_wait_since = g_now;
		g_wait_armed = true;
		return;   // the result and the prompt follow Board 1's frame
	}
	finish_line();
}

void ferrum_session_task(uint32_t now_ms)
{
	g_now = now_ms;
	if (g_waiting) {
		if (!g_wait_armed || (uint32_t)(now_ms - g_wait_since) < FERRUM_SESSION_RESULT_TIMEOUT_MS)
			return;
		// Board 1 did not answer: give up on the result, keep the stream going.
		g_waiting = false;
		finish_line();
	}
	ferrum_line_tick(&g_lb, now_ms);
	while (g_q_len && !g_waiting) {
		uint8_t b = g_q[g_q_head];
		g_q_head = (g_q_head + 1) % FERRUM_SESSION_QUEUE;
		g_q_len--;
		const char *line;
		uint16_t n;
		if (ferrum_line_feed(&g_lb, b, now_ms, &line, &n)) handle_line(line, n);
	}
}
