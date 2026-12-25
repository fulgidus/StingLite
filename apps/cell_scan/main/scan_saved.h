/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* A scan in progress kept in NVS, so that it can go on after a restart or a flat battery. Only this firmware build reads
 * it back. Flash writes stall the CPU: call between captures. */
#ifndef SCAN_SAVED_H_
#define SCAN_SAVED_H_

#include "scan.h"

struct scan_place {
	int32_t next_khz;	/* the first point not searched */
	int16_t n, permille;	/* cells so far; how much is done */
};

/* The place, after cells 0..n-1 that it counts. */
int scan_saved_cell(int i, const struct cell *c);
int scan_saved_place(const struct scan_place *p);
/* The kept scan: its cells into out, *p; false when there is none. */
bool scan_saved_load(struct cell *out, int max, struct scan_place *p);
void scan_saved_clear(void);

#endif
