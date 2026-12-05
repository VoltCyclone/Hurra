/**
 * makcu_session.h - PC-facing MAKCU session on the bridge (MAKCU mode).
 *
 * Splits the PC's byte stream into MAKCU text lines and binary frames, keeps
 * replies in order, and writes the binary replies:
 *   - Text lines ("km....") go to Board 1's MAKCU engine, which returns the
 *     exact PC text for the line (makcu_engine.h).
 *   - V4 MAK_API frames: DE AD <len u16 LE> <cmd> <payload len-1>.
 *   - Legacy V2 frames:  0x50 <cmd> <len u16 LE> <payload len>.
 * A binary frame is only recognized at the start of a line, and a 0x50 only
 * when the next bytes form a valid V2 header (known opcode, sane length), so
 * a 'P' in text never takes over the text path.
 */

#ifndef MAKCU_SESSION_H
#define MAKCU_SESSION_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef struct {
	void (*pc_write)(const void *data, size_t len);
	// A line for Board 1, without its terminator.
	bool (*board1_line)(const char *line, size_t len);
} makcu_session_io_t;

#define MAKCU_SESSION_QUEUE 1024
#define MAKCU_SESSION_RESULT_TIMEOUT_MS 100
#define MAKCU_SESSION_FRAME_TIMEOUT_MS 50   // an incomplete binary frame is dropped
#define MAKCU_LINE_MAX 256
#define MAKCU_V2_START 0x50
#define MAKCU_V4_SYNC0 0xDE
#define MAKCU_V4_SYNC1 0xAD
#define MAKCU_V4_BAUD  0xA5
#define MAKCU_V4_ERROR 0xFF

void makcu_session_init(const makcu_session_io_t *io);
void makcu_session_port_open(void);
size_t makcu_session_input(const uint8_t *data, size_t len);
size_t makcu_session_space(void);
void makcu_session_task(uint32_t now_ms);
// Board 1's HOST_TEXT_RESULT frame for the line in flight.
void makcu_session_result(const uint8_t *text, size_t len);
bool makcu_session_waiting(void);

#endif // MAKCU_SESSION_H
