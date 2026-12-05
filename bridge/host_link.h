/**
 * host_link.h - Bridge side of Board 1's FAST_RSP_HOST_TEXT frames.
 *
 * Board 1 sends text for the PC as [0xFB][kind][len lo][len hi][payload].
 * The payload is binary-safe, so frames are parsed before any other UART RX
 * handling: a payload byte may be CR, LF or a packet leader.
 */

#ifndef HOST_LINK_H
#define HOST_LINK_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "fast_protocol.h"

typedef struct {
	uint8_t state;      // 0 idle, 1 kind, 2 len lo, 3 len hi, 4 payload
	uint8_t kind;
	uint16_t len, pos;
	uint8_t buf[HOST_TEXT_MAX];
} host_link_rx_t;

#define HOST_LINK_NONE     0   // byte is not part of a frame
#define HOST_LINK_CONSUMED 1   // byte belongs to a frame still in progress
#define HOST_LINK_FRAME    2   // frame complete: kind, buf, len

static inline void host_link_rx_reset(host_link_rx_t *r)
{
	r->state = 0;
	r->pos = 0;
}

static inline int host_link_rx(host_link_rx_t *r, uint8_t c)
{
	switch (r->state) {
	case 0:
		if (c != FAST_RSP_HOST_TEXT) return HOST_LINK_NONE;
		r->state = 1;
		return HOST_LINK_CONSUMED;
	case 1:
		r->kind = c;
		r->state = 2;
		return HOST_LINK_CONSUMED;
	case 2:
		r->len = c;
		r->state = 3;
		return HOST_LINK_CONSUMED;
	case 3:
		r->len |= (uint16_t)(c << 8);
		r->pos = 0;
		// An oversized length is skipped whole; its bytes are never text.
		r->state = 4;
		if (r->len == 0) {
			r->state = 0;
			return HOST_LINK_FRAME;
		}
		return HOST_LINK_CONSUMED;
	default:
		if (r->pos < HOST_TEXT_MAX) r->buf[r->pos] = c;
		r->pos++;
		if (r->pos < r->len) return HOST_LINK_CONSUMED;
		r->state = 0;
		if (r->len > HOST_TEXT_MAX) return HOST_LINK_CONSUMED;
		return HOST_LINK_FRAME;
	}
}

#endif // HOST_LINK_H
