/* SPDX-License-Identifier: AGPL-3.0-or-later */
#include "serial_tail.h"

#include <string.h>

static void put(struct serial_tail *t, const char *s, size_t n, int mark)
{
	for (size_t i = 0; i < n; i++) {
		const char c = s[i] == '\t' ? ' ' : s[i];

		if (c != '\n' && ((unsigned char)c < 0x20 || (unsigned char)c > 0x7e)) continue;
		t->b[t->in++ % SERIAL_ROOM] = (char)(c == '\n' ? c : c | mark);
	}
}

void serial_put(struct serial_tail *t, const char *s, size_t n) { put(t, s, n, 0); }
void serial_put_in(struct serial_tail *t, const char *s, size_t n) { put(t, s, n, SERIAL_IN); }

void serial_put_command(struct serial_tail *t, const char *s, size_t n)
{
	if (t->in && t->b[(t->in - 1) % SERIAL_ROOM] != '\n') serial_put(t, "\n", 1);
	serial_put_in(t, "> ", 2);
	serial_put_in(t, s, n);
	serial_put(t, "\n", 1);
}

uint32_t serial_waiting(const struct serial_tail *t) { return t->in - t->out; }

size_t serial_take(struct serial_tail *t, char *out, size_t size, uint32_t *lost)
{
	size_t n = 0;

	*lost = serial_waiting(t) > SERIAL_ROOM ? serial_waiting(t) - SERIAL_ROOM : 0;
	t->out += *lost;
	while (n + 1 < size && t->out != t->in) out[n++] = (char)(t->b[t->out++ % SERIAL_ROOM] & 0x7f);
	if (size) out[n] = '\0';
	return n;
}

void serial_skip(struct serial_tail *t) { t->out = t->in; }

int serial_rows(const struct serial_tail *t, char *out, int rows, int cols)
{
	const uint32_t have = t->in < SERIAL_ROOM ? t->in : SERIAL_ROOM;
	int row = 0, col = 0, used = 0;

	/* Two passes over the text: count its rows, then keep the last ones. */
	for (int pass = 0, skip = 0; pass < 2; pass++) {
		row = col = 0;
		for (uint32_t i = t->in - have; i != t->in; i++) {
			const char c = t->b[i % SERIAL_ROOM];

			if (c == '\n') {
				row++, col = 0;
				continue;
			}
			if (col == cols) row++, col = 0;
			if (pass && row >= skip) out[(row - skip) * (cols + 1) + col] = c;
			col++;
		}
		if (pass) break;
		const int total = row + (col > 0);	/* no empty row for the last line feed */

		skip = total > rows ? total - rows : 0;
		used = total - skip;
		memset(out, 0, (size_t)used * (size_t)(cols + 1));
	}
	return used;
}
