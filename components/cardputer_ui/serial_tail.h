/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The console's last output: what the Serial page shows and what the card's serial log has still to write. Pure C,
 * host-tested (tests/serial_tail_test.c). One writer at a time; the caller locks. */
#ifndef SERIAL_TAIL_H_
#define SERIAL_TAIL_H_

#include <stddef.h>
#include <stdint.h>

enum { SERIAL_ROOM = 1024 };

struct serial_tail {
	char b[SERIAL_ROOM];
	uint32_t in, out;	/* bytes put in, bytes taken for the log; both run on */
};

/* Text only: a line feed stays, a tab is a space, other control characters go. */
void serial_put(struct serial_tail *t, const char *s, size_t n);
/* Bytes waiting for the log (more than SERIAL_ROOM: the oldest are lost). */
uint32_t serial_waiting(const struct serial_tail *t);
/* The next up to size - 1 of them, NUL terminated; *lost: how many were overwritten before. Returns the length. */
size_t serial_take(struct serial_tail *t, char *out, size_t size, uint32_t *lost);
void serial_skip(struct serial_tail *t);	/* nothing waits any more */
/* The last `rows` rows of `cols` characters into out (each cols + 1 long), long lines wrapped; returns the rows used. */
int serial_rows(const struct serial_tail *t, char *out, int rows, int cols);

#endif
