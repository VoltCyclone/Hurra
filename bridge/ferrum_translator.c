/**
 * Ferrum KM API → KMBox Binary Fast Command Translator
 *
 * Parsing and argument validation come from the shared ferrum-parser library
 * (lib/ferrum-parser), the same code the Hurra firmware family uses. This file
 * maps the commands the bridge accelerates onto 8-byte fast packets:
 *
 *   km.move(x, y)          → FAST_CMD_MOUSE_MOVE (0x01) with x/y
 *   km.wheel(n)            → FAST_CMD_MOUSE_MOVE with wheel
 *   km.left/right/middle/side1/side2(0|1)
 *                          → FAST_CMD_MOUSE_MOVE with the sticky button mask
 *
 * The movement coalescer in main.c intercepts move packets (0x01 with
 * non-zero x/y) and re-routes them through FAST_CMD_SMOOTH_MOVE (0x07) at a
 * controlled rate (≤250Hz) so the KMBox smooth injection queue can apply full
 * humanization without overflowing.
 *
 * Everything else — queries such as km.left(), keyboard, catch_xy, locks,
 * values out of packet range, unknown names — returns false, and the caller
 * forwards the line as text to the KMBox's own km.* parser.
 */

#include "ferrum_translator.h"
#include "ferrum_protocol.h"
#include "fast_commands.h"
#include "ferrum_parse.h"
#include <string.h>
#include <stddef.h>

// Persistent button state — buttons are sticky (press stays until release)
static uint8_t g_button_state = 0;

void ferrum_translator_init(void) {
    g_button_state = 0;
}

static uint8_t fast_button_mask(uint8_t ferrum_mask) {
    switch (ferrum_mask) {
    case FERRUM_BTN_LEFT:   return FAST_BTN_LEFT;
    case FERRUM_BTN_RIGHT:  return FAST_BTN_RIGHT;
    case FERRUM_BTN_MIDDLE: return FAST_BTN_MIDDLE;
    case FERRUM_BTN_SIDE1:  return FAST_BTN_BACK;
    case FERRUM_BTN_SIDE2:  return FAST_BTN_FORWARD;
    default:                return 0;
    }
}

bool ferrum_translate_line(const char *line, size_t len, ferrum_translated_t *out) {
    if (!line || len == 0 || len >= FERRUM_MAX_LINE || !out) return false;
    memset(out, 0, sizeof(ferrum_translated_t));

    // Only km.* lines reach the translator (the m(x, y) alias is not routed
    // here by the CDC sniffer); keep that contract explicit.
    if (len < FERRUM_PREFIX_LEN || strncmp(line, FERRUM_PREFIX, FERRUM_PREFIX_LEN) != 0)
        return false;

    ferrum_cmd_t cmd;
    if (ferrum_parse_line(line, len, &cmd) != FERRUM_PARSE_OK) return false;

    switch (cmd.kind) {
    case FERRUM_CMD_MOVE: {
        int32_t x = cmd.u.move.x, y = cmd.u.move.y;
        if (x < INT16_MIN || x > INT16_MAX || y < INT16_MIN || y > INT16_MAX) return false;
        // Direct accumulator (0x01) — the coalescer in main.c intercepts
        // move packets and re-routes through smooth queue (0x07).
        out->length = (uint16_t)fast_build_mouse_move(
            out->buffer, (int16_t)x, (int16_t)y, g_button_state, 0);
        break;
    }
    case FERRUM_CMD_WHEEL: {
        int32_t wheel = cmd.u.wheel.amount;
        if (wheel < INT8_MIN || wheel > INT8_MAX) return false;
        out->length = (uint16_t)fast_build_mouse_move(
            out->buffer, 0, 0, g_button_state, (int8_t)wheel);
        break;
    }
    case FERRUM_CMD_BUTTON: {
        if (cmd.query) return false;   // KMBox answers the button state query
        uint8_t mask = fast_button_mask(cmd.u.button.mask);
        if (cmd.u.button.state) g_button_state |= mask;
        else                    g_button_state &= (uint8_t)~mask;
        // FAST_CMD_MOUSE_MOVE with zero movement, current buttons, zero wheel
        out->length = (uint16_t)fast_build_mouse_move(out->buffer, 0, 0, g_button_state, 0);
        break;
    }
    default:
        return false;
    }

    out->needs_response = true;
    out->valid = true;
    return true;
}
