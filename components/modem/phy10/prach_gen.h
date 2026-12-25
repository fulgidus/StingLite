/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The 10 MHz PRACH preamble generator (prach_gen.c). Plain C: it also builds on a PC for the checks against
 * srsRAN. */
#ifndef PRACH_GEN_H
#define PRACH_GEN_H

#include <stdint.h>

/* The preamble's DAC words (40 MS/s) and its period at 11.52 MS/s. */
#define PRACH_GEN_WORDS 36125U
#define PRACH_GEN_GRID 9216U

/* The work area (104 KB; on the chip TX banks 2 and 1). */
struct prach_work {
	float tw[2 * 839];		/* exp(-j 2 pi i / 839) */
	float zc[2 * 839];		/* the DFT of the shifted root sequence */
	float fft[2 * 1024];
	float taps[1251];		/* the resampler's filter, one side */
	float s[2 * PRACH_GEN_GRID];	/* one period at 11.52 MS/s */
	uint32_t block[1024];
};

/* The format 0 preamble `rapid` of logical root `root`, zero correlation zone `zcz` (unrestricted set), at RB 7
 * of 50, as DAC words: emit gets them in order, up to 1024 at a time. Stops at emit's first nonzero return and
 * returns it. */
int prach_gen(struct prach_work *w, unsigned root, unsigned zcz, unsigned rapid,
	      int (*emit)(const uint32_t *words, unsigned count, void *arg), void *arg);

#endif
