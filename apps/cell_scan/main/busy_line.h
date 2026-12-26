/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* What is typed on the console while the radio works: whole lines. Only `stop` (or Ctrl-C) ends the work; another line
 * waits until the radio is between two captures. Pure C. */
#ifndef BUSY_LINE_H
#define BUSY_LINE_H

#include <stdbool.h>
#include <stdint.h>

enum { BUSY_LINE = 48, BUSY_STOP = 0x03 };

struct busy_line {
	char text[BUSY_LINE], wait[BUSY_LINE]; /* being typed; whole, empty: none */
	uint8_t len;                           /* BUSY_LINE: too long, dropped at its end */
	uint32_t ms;                           /* of the last character */
};

/* The next character. True: stop now. What was typed more than 10 s before is forgotten: it may be our own output, which
 * a computer sends back when it opens the port. */
bool busy_line_add(struct busy_line *b, int ch, uint32_t now_ms);

#endif
