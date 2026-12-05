/**
 * ferrum_engine.h - Ferrum KM API command engine (Board 1).
 *
 * Runs Ferrum lines forwarded by the bridge against Board 1's input state,
 * using the shared ferrum-parser. The bridge writes the echo and the prompt;
 * this engine sends only the line's result (ferrum_link.h decides when) and
 * the callbacks, through the platform's send hook.
 *
 * Mouse state (buttons, locks, scales, catch_xy) lives in kmbox_commands.c.
 * The keyboard injection state lives here, and the composed keyboard report
 * goes out through the platform's kb_report hook.
 */

#ifndef FERRUM_ENGINE_H
#define FERRUM_ENGINE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "ferrum_parse.h"

typedef struct {
	// Text for the PC, kind HOST_TEXT_RESULT or HOST_TEXT_ASYNC.
	bool (*send)(uint8_t kind, const char *text, size_t len);
	// A device of this type is connected (Device Presence).
	bool (*has_device)(ferrum_dev_t dev);
	// VID/PID of the first connected peripheral; false when none.
	bool (*device_ids)(uint16_t *vid, uint16_t *pid);
	// Software mouse movement. rendered selects ferrum.mouse_rendering.
	void (*move)(int32_t x, int32_t y, bool rendered);
	// Software wheel movement, already clamped to -128..127.
	void (*wheel)(int8_t amount);
	// Composed keyboard report (modifiers, reserved, 6 keys) to the Output PC.
	void (*kb_report)(const uint8_t report[8]);
	// Optional. Serial number of the device designated as dev; false when no
	// such device is connected. set/reset return false when not supported.
	bool (*serial_get)(ferrum_dev_t dev, char *out, uint8_t *len);
	bool (*serial_set)(ferrum_dev_t dev, const char *s, uint8_t len);
	bool (*serial_reset)(ferrum_dev_t dev);
} ferrum_platform_t;

void ferrum_engine_init(const ferrum_platform_t *platform);

// The PC reopened its port: per-port state (ferrum.output) back to defaults.
void ferrum_engine_session_reset(void);

// One line from the bridge, without its terminator.
void ferrum_engine_line(const char *line, size_t len, uint32_t now_ms);

// Timers (key releases/clicks), callbacks and ferrum.output. Call often.
void ferrum_engine_task(uint32_t now_ms);

// Physical input from the host side. Safe to call from the other core: these
// only queue, and ferrum_engine_task consumes. ferrum_engine_kb_physical
// returns true when the engine composes the keyboard output itself (the
// caller must then not forward the report).
void ferrum_engine_physical(uint8_t kind, int32_t a, int32_t b, int32_t c);
bool ferrum_engine_kb_physical(const uint8_t report[8]);

// A mouse frame the Output PC received (ferrum.output). Core 0 only.
void ferrum_engine_output_frame(uint32_t frame, int32_t x, int32_t y, int32_t scroll, uint8_t buttons);

// Engine on/off (the bridge selects the dialect). While off, physical input
// is not queued and keyboard reports pass through.
void ferrum_engine_set_active(bool active);
bool ferrum_engine_active(void);

#endif // FERRUM_ENGINE_H
