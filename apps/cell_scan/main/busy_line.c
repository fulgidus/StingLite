/* SPDX-License-Identifier: AGPL-3.0-or-later */
#include "busy_line.h"

#include <string.h>

bool busy_line_add(struct busy_line *b, int ch, uint32_t now_ms)
{
	if (b->len && now_ms - b->ms > 10000) b->len = 0;
	b->ms = now_ms;
	if (ch == BUSY_STOP) {
		b->len = 0;
		return true;
	}
	if (ch == '\r' || ch == '\n') {
		const bool whole = b->len > 0 && b->len < BUSY_LINE;
		if (whole) b->text[b->len] = '\0';
		b->len = 0;
		if (!whole) return false;
		if (!strcmp(b->text, "stop")) return true;
		memcpy(b->wait, b->text, sizeof(b->wait));
	} else if (ch == 0x08 || ch == 0x7f) {
		if (b->len && b->len < BUSY_LINE) b->len--;
	} else if (ch >= 0x20 && ch < 0x7f && b->len < BUSY_LINE) {
		if (b->len == BUSY_LINE - 1) b->len = BUSY_LINE; /* no room for the end */
		else b->text[b->len++] = (char)ch;
	}
	return false;
}
