/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* A scan in progress kept in a file on the SD card, or in NVS without one, so that it can go on after a restart or a flat battery. Only this firmware build reads
 * it back. Flash writes stall the CPU: call between captures. */
#ifndef SCAN_SAVED_H_
#define SCAN_SAVED_H_

#include <stdio.h>

#include "scan.h"

struct scan_place {
	int32_t next_khz;	/* the first point not searched */
	int16_t n, permille;	/* cells so far; how much is done */
	/* A monitor in its pause (pass > 0; next_khz is 0): the pass done, its range (0: every band), whether `monitor` asked for
	 * it; when the sleep began, on the chip's own timer and by the date (0: not set); how long it should be. */
	int32_t from_khz, to_khz, pass, nap_s;
	bool once;
	uint8_t clock;
	int64_t slept_us, utc;
};

/* The place, after cells 0..n-1 that it counts. */
int scan_saved_cell(int i, const struct cell *c);
int scan_saved_place(const struct scan_place *p);
/* The kept scan: its cells into out, *p; false when there is none. */
bool scan_saved_load(struct cell *out, int max, struct scan_place *p);
void scan_saved_clear(void);
/* The same as a whole file. */
bool scan_saved_write(FILE *f, const struct cell *cells, const struct scan_place *p);
bool scan_saved_read(FILE *f, struct cell *out, int max, struct scan_place *p);

#endif
