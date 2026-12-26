/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Date and time (UTC). The board has no clock that runs while it is off: they come from the USB console (settime) or from a
 * cell that sends SIB16, and last until the power goes. */
#ifndef WALL_CLOCK_H_
#define WALL_CLOCK_H_

#include <stdbool.h>
#include <stdint.h>

enum wall_clock_from { WALL_CLOCK_NONE, WALL_CLOCK_USB, WALL_CLOCK_CELL };
enum { WALL_CLOCK_TEXT = 20 };

int64_t wall_clock(void);	/* Unix seconds, 0: not set */
enum wall_clock_from wall_clock_from(void);
/* The same, 0 also while only one cell says so: any transmitter can broadcast any date. Two carriers that agree, or the
 * USB console, make it good enough to delete by. */
int64_t wall_clock_sure(void);

void wall_clock_set(int64_t unix_s);		/* from the USB console */
/* From the cell at khz. The USB console's time stays, and so does an earlier cell's. True: it set the clock. */
bool wall_clock_cell(int64_t unix_s, int32_t khz);

int64_t wall_clock_utc(int y, int month, int d, int h, int min, int s);	/* -1: no such time */
void wall_clock_text(int64_t unix_s, char out[WALL_CLOCK_TEXT]);		/* "2026-12-25 10:22:00" */
/* settime's words: "<Unix seconds>", or "<yyyy-mm-dd> <hh:mm[:ss]> [<hours ahead of UTC>]". -1: neither. */
int64_t wall_clock_words(char *const *w, int n);

#endif
