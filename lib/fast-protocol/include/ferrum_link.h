/**
 * ferrum_link.h - Rules both boards share for Ferrum text forwarded over UART.
 *
 * The bridge owns the PC's serial port, so it writes the echo and the ">>> "
 * prompt. Board 1 owns the input state, so it runs the commands and sends the
 * result of a forwarded line back in one HOST_TEXT_RESULT frame. Both boards
 * parse the same line with the same parser and use this function to agree on
 * whether a result frame comes back: the bridge waits for it, Board 1 sends it.
 *
 * Requires ferrum_parse.h (lib/ferrum-parser).
 */

#ifndef FERRUM_LINK_H
#define FERRUM_LINK_H

#include "ferrum_parse.h"

#define FERRUM_LINK_RESULT_NONE   0   // no command on the line returns a value
#define FERRUM_LINK_RESULT_BOARD1 1   // Board 1 sends one HOST_TEXT_RESULT frame
#define FERRUM_LINK_RESULT_ECHO   2   // last result is km.echo(): the bridge answers

// Only the last result on a line is printed (Command Syntax: Multiple
// Commands). km.echo() is the one query the bridge answers, because the echo
// state lives where the echo is written.
static inline int ferrum_link_result_owner(ferrum_parser_t *ps)
{
	ferrum_cmd_t c;
	ferrum_parse_status_t st;
	int owner = FERRUM_LINK_RESULT_NONE;
	ferrum_parse_rewind(ps);
	while (ferrum_parse_next(ps, &c, &st)) {
		if (st == FERRUM_PARSE_OK && ferrum_cmd_has_result(&c))
			owner = (c.kind == FERRUM_CMD_ECHO) ? FERRUM_LINK_RESULT_ECHO
			                                    : FERRUM_LINK_RESULT_BOARD1;
	}
	ferrum_parse_rewind(ps);
	return owner;
}

#endif // FERRUM_LINK_H
