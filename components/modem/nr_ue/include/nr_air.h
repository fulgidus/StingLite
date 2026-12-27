/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The phone on one 5G cell: its time and frequency, single slots, SIB1; and, in a build that may transmit, the first access. */
#ifndef NR_AIR_H_
#define NR_AIR_H_
#include <stdbool.h>
#include <stdint.h>

#include "nr_camp.h"
#include "nr_radio.h"

struct nr_air {
	struct nr_camp camp;	/* the SSB's part by the caller */
	uint64_t t0;		/* the board's cycle count at slot 0 of frame sfn0 */
	int sfn0;
	int32_t ppb;		/* the cell's milliseconds are this much longer than the board's */
	float off;		/* the cell's frequencies are this much higher (a fraction) than the radio's */
	int fixed, tuned;	/* the slots of the last message and of the last correction of the frequency */
	float late, seen;	/* the last message against the expected time, samples at 15.36 MS/s; the same of any signal */
};
/* The SSB seen: in half frame half of frame sfn, its PSS at t_pss; hz: its frequency less what the radio was asked for.
 * Tunes to the cell. 0 or -errno. */
int nr_air_start(struct nr_air *l, uint64_t t_pss, int sfn, int half, float hz, int32_t corr_ppb);
/* The slot (counted from sfn0's first) that begins at least us from now. */
int nr_air_next(const struct nr_air *l, uint32_t us);
/* The board's cycle count at which slot n starts here; what to add to the uplink's frequencies (Hz) with the
 * LO at mhz. */
uint64_t nr_air_cycle(const struct nr_air *l, int n);
float nr_air_up_hz(const struct nr_air *l, int mhz);
/* Slot n, as nr_radio_slot(); -ETIME: too late for it. A message for rnti moves the time. */
int nr_air_slot(struct nr_air *l, int n, uint16_t rnti, enum nr_kind kind, int8_t *soft, struct nr_answer *ack, struct nr_run *r, uint8_t *out);
/* SIB1 within `looks` looks (2 a 20 ms), into camp.sib. out: 160 bytes. Its bytes, 0: not read, or -errno (-ENOTSUP: read, but not a
 * cell for this phone). */
int nr_air_sib1(struct nr_air *l, int looks, uint8_t *out);
#endif
