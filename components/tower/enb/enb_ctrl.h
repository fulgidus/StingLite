/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* One subframe's control region (CRS, PCFICH and PDCCH of its first cfi symbols) built at run time, in the stream's
 * stored format, so that a DCI can name any RNTI, HARQ process, NDI and MCS. The same signal as enb_build_window_cb's
 * of those channels, by a cheaper way: integer REs, an int16 FFT per symbol, an 8-tap 48:125 resampler. */
#ifndef ENB_CTRL_H_
#define ENB_CTRL_H_

#include <stdint.h>

#include "enb_sib1.h"

#define ENB_CTRL_DCIS 2   /* the common search space holds two at L8 */
#define ENB_CTRL_WORK 8192
/* Samples at 40 MS/s to the start of symbol cfi: nothing of the region is left after ENB_CTRL_LEN(cfi) + 11. */
#define ENB_CTRL_LEN(cfi) ((8 + 1096 * (cfi)) * 125 / 48)

/* The first len samples of subframe sf as 4-bit I (bits 3:0) and Q (7:4), clamped to +-7: mult times
 * enb_build_window_cb's float unit. g: the n <= ENB_CTRL_DCIS DCIs, of one cfi (their .pcfich is not read: there
 * always is one). After esp_sdr_cell_regs_build for the cell (enb_dl1a_prepare does it). work: ENB_CTRL_WORK bytes,
 * 16-byte aligned, internal RAM. Task context (vector unit). 0, or -1. */
int enb_ctrl_build(uint32_t pci, int sf, const struct enb_dl1a_grant *g, int n, float mult, uint8_t *nib, int len,
		   void *work);

/* Its resampler, exposed for the tests: enb_ctrl_pie.S, on the PC m4/host/enb_ctrl_resamp_ref.c (bit-exact). */
struct enb_ctrl_resamp_job {	/* offsets used by enb_ctrl_pie.S */
	const int16_t *x;	/* +0  the first output's 8 input samples, Q I Q I ..; reads up to 48 bytes from x & ~15 */
	const int16_t *taps;	/* +4  8 per output, 16-byte aligned */
	uint8_t *dst;		/* +8  I | Q << 4 */
	uint32_t n;		/* +12 */
	int32_t p;		/* +16 48 j mod 125 of the first output j: x steps when p += 48 passes 125 */
	int32_t gain;		/* +20 dst = ((sum(x taps) >> 12) gain + 2^19) >> 20, to -8..7 */
};
void enb_ctrl_resamp_core(const struct enb_ctrl_resamp_job *job);

#endif /* ENB_CTRL_H_ */
