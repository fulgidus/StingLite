/* SPDX-License-Identifier: AGPL-3.0-or-later */
#include "ui_png.h"

static void put(struct ui_png *p, const void *data, size_t n)
{
	for (const uint8_t *b = data; b < (const uint8_t *)data + n; b++) {
		p->crc ^= *b;
		for (int i = 0; i < 8; i++) p->crc = p->crc >> 1 ^ (p->crc & 1 ? 0xEDB88320U : 0);
	}
	if (p->ok) p->ok = p->put(p->arg, data, n);
}

static void put32(struct ui_png *p, uint32_t v)
{
	const uint8_t b[4] = {(uint8_t)(v >> 24), (uint8_t)(v >> 16), (uint8_t)(v >> 8), (uint8_t)v};
	put(p, b, 4);
}

static void chunk(struct ui_png *p, const char *type, uint32_t len)
{
	put32(p, len);
	p->crc = 0xFFFFFFFFU;
	put(p, type, 4);
}

static void chunk_end(struct ui_png *p) { put32(p, ~p->crc); }

/* The pixels as deflate sees them. */
static void put_raw(struct ui_png *p, const uint8_t *d, size_t n)
{
	for (size_t i = 0; i < n; i++) {
		p->a = (p->a + d[i]) % 65521U;
		p->b = (p->b + p->a) % 65521U;
	}
	put(p, d, n);
}

void ui_png_begin(struct ui_png *p, ui_png_put out, void *arg, int w, int h, const uint8_t (*rgb)[3], int n)
{
	const uint32_t raw = (uint32_t)h * (1U + (uint32_t)(w + 1) / 2U);

	*p = (struct ui_png){.put = out, .arg = arg, .a = 1, .w = w, .ok = w > 0 && w <= UI_PNG_W_MAX && raw <= 65535U && n <= UI_PNG_COLOURS};
	put(p, "\x89PNG\r\n\x1a\n", 8);
	chunk(p, "IHDR", 13);
	put32(p, (uint32_t)w);
	put32(p, (uint32_t)h);
	put(p, "\x04\x03\0\0", 5);	/* 4 bits, colour numbers; the string's own 0 is the fifth */
	chunk_end(p);
	chunk(p, "PLTE", (uint32_t)n * 3U);
	put(p, rgb, (size_t)n * 3U);
	chunk_end(p);
	chunk(p, "IDAT", 2U + 5U + raw + 4U);
	const uint8_t head[7] = {0x78, 0x01, 1, (uint8_t)raw, (uint8_t)(raw >> 8), (uint8_t)~raw, (uint8_t)(~raw >> 8)};
	put(p, head, sizeof(head));
}

void ui_png_row(struct ui_png *p, const uint8_t *px)
{
	uint8_t row[1 + UI_PNG_W_MAX / 2] = {0};	/* starts with the filter: none */

	if (!p->ok) return;
	for (int x = 0; x < p->w; x++) row[1 + x / 2] |= (uint8_t)((px[x] & 15) << (x % 2 ? 0 : 4));
	put_raw(p, row, 1U + (size_t)(p->w + 1) / 2U);
}

bool ui_png_end(struct ui_png *p)
{
	put32(p, p->b << 16 | p->a);
	chunk_end(p);
	chunk(p, "IEND", 0);
	chunk_end(p);
	return p->ok;
}
