/**
 * makcu_engine.h - MAKCU V4 text API engine (Board 1).
 *
 * Runs MAKCU km.* lines the bridge forwards while the PC dialect is MAKCU,
 * against Board 1's input state, and answers each line with exactly one
 * HOST_TEXT_RESULT frame (possibly empty):
 *   "km.<cmd>(...)"   -> the PC text for the line: "km.MAKCU\r\n>>> " for
 *                        km.version(), "<result>\r\n>>> " for queries,
 *                        nothing for mutations with echo off, "ERR\r\n>>> "
 *                        for errors; echo on prefixes "<line>\r\n".
 *   "X km.<cmd>(...)" -> raw form for the bridge's binary protocols:
 *                        "O" done, "V<value>" a query's value, "E" error.
 */

#ifndef MAKCU_ENGINE_H
#define MAKCU_ENGINE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef struct {
	bool (*send)(uint8_t kind, const char *text, size_t len);
	void (*move)(int32_t x, int32_t y);    // software move
	void (*wheel)(int8_t amount);
} makcu_platform_t;

#define MAKCU_API_VERSION 1         // km.api_version(): no V4.131 extensions
#define MAKCU_BAUD_DEFAULT 115200u

void makcu_engine_init(const makcu_platform_t *platform);
void makcu_engine_set_active(bool active);
bool makcu_engine_active(void);
// The PC reopened its port: echo off, streams off.
void makcu_engine_session_reset(void);
void makcu_engine_line(const char *line, size_t len, uint32_t now_ms);
void makcu_engine_task(uint32_t now_ms);
// Physical input (any core; queued) and frames the Output PC accepted.
void makcu_engine_physical(uint8_t kind, int32_t a, int32_t b, int32_t c);
void makcu_engine_output_frame(int32_t x, int32_t y);

#endif // MAKCU_ENGINE_H
