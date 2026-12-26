/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Writes a small PNG of up to 16 colours a row at a time, not compressed: no buffer for the picture.
 * Pure C, no ESP-IDF: built and tested on the host (tests/ui_png_test.c). */
#ifndef UI_PNG_H_
#define UI_PNG_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef bool (*ui_png_put)(void *arg, const void *p, size_t n);

struct ui_png {
	ui_png_put put;
	void *arg;
	uint32_t crc, a, b;	/* of the chunk being written; the pixels' Adler-32 */
	int w;
	bool ok;		/* everything was taken so far */
};

enum { UI_PNG_COLOURS = 16, UI_PNG_W_MAX = 240 };	/* one deflate block: h * (1 + w / 2) at most 65535 */

/* rgb: n colours of 3 bytes. Then h rows of w colour numbers, a byte each, then the end; true: all of it was written. */
void ui_png_begin(struct ui_png *p, ui_png_put put, void *arg, int w, int h, const uint8_t (*rgb)[3], int n);
void ui_png_row(struct ui_png *p, const uint8_t *px);
bool ui_png_end(struct ui_png *p);

#endif
