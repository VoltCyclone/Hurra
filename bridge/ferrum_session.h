/**
 * ferrum_session.h - PC-facing Ferrum KM API session on the bridge.
 *
 * The bridge owns the PC's serial port, so it owns the echo and the ">>> "
 * prompt. Board 1 owns the input state and runs the commands. For each line
 * from the PC the session:
 *   - discards empty and JUNK lines without any output;
 *   - applies km.echo(...) itself (it takes effect for its own line);
 *   - forwards every line that does something else to Board 1 as
 *     normalized text (quoted serial lines go raw), whole, in order;
 *   - writes the echo (raw line + "\r\n") when echo is on;
 *   - waits for Board 1's result frame when the line's last result is
 *     Board 1's (ferrum_link.h), holding later lines back to keep order;
 *   - then writes the result and, when echo is on, the prompt.
 * Echo is off by default (Legacy-API compatible) and returns to off when
 * the PC reopens the port.
 */

#ifndef FERRUM_SESSION_H
#define FERRUM_SESSION_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef struct {
	// Text for the PC.
	void (*pc_write)(const void *data, size_t len);
	// A line for Board 1, without its terminator. Return false if the link
	// could not take it (the line then gets no result).
	bool (*board1_line)(const char *line, size_t len);
	// Optional: a software move on its way (input classifier display).
	void (*on_move)(int32_t x, int32_t y);
	// Optional: a line Ferrum discards as JUNK. Nothing is written to the PC
	// for it; the bridge may still act on it (native KMBox "M x,y" text).
	void (*junk_line)(const char *line, size_t len);
} ferrum_session_io_t;

#define FERRUM_SESSION_RESULT_TIMEOUT_MS 100
#define FERRUM_SESSION_QUEUE 1024

void ferrum_session_init(const ferrum_session_io_t *io);

// The PC (re)opened the port: echo back to its default (off), drop input.
void ferrum_session_port_open(void);

// Bytes from the PC. Returns how many were taken; the rest must be offered
// again later (the queue is full while a result is outstanding).
size_t ferrum_session_input(const uint8_t *data, size_t len);
size_t ferrum_session_space(void);

// Process queued input; handles the result timeout.
void ferrum_session_task(uint32_t now_ms);

// Board 1's HOST_TEXT_RESULT frame for the oldest outstanding line.
void ferrum_session_result(const uint8_t *text, size_t len);

bool ferrum_session_echo(void);
bool ferrum_session_waiting(void);

#endif // FERRUM_SESSION_H
