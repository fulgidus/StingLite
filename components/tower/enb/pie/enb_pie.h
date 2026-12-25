/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* ESP32-S3 PIE (128-bit vector unit) kernels for the tower's subframe staging. Cores in enb_pie.S, wrappers and
 * tables in enb_pie.c. Both outputs are bit-exact with the scalar C they replace:
 *
 *  enb_pie_expand()        = enb_stream.c expand(): dst[k] = lut[src[k]] (any 256-word table, any alignment).
 *                            EE.LDXQ.32 gathers 16 table words per 16 source bytes: 25 cycles / 16 words
 *                            (counted with TRM table 1.7-2; the board figure: test_app/).
 *  enb_pbch_live_mix_pie() = enb_pbch_live_mix() (enb_pbch_live.c, kept as the reference): the flat part of each
 *                            PBCH symbol (96% of the live span) on the vector unit, ~6.4 cycles a sample counted
 *                            (the nibble -> int16 pair gather, then 19 instructions per 4 words, in place); the
 *                            cross-fades, heads to a 16-byte aligned dst and tails under 4 words go to the C
 *                            reference (it is position-exact: any split of the range gives the same words).
 *                            Fixed configurations of nfft 512 (ENB_PBCH_LIVE_CFG_FW) and 256 (about 2 cycles a
 *                            sample more) only; anything else runs the C reference whole.
 *
 * They clobber q0..q7, QACC, SAR, SAR_BYTE. Task context only (no ISR): FreeRTOS saves the vector unit per task,
 * as for lte_phy's pie_pack. Tables the vector loads read are in internal RAM (vector loads from flash fault
 * when both cores run them, lte20_priv.h); the caller's buffers must be internal RAM too. */
#ifndef ENB_PIE_H_
#define ENB_PIE_H_

#include <stdint.h>

#include "enb_pbch_live.h"

/* dst[k] = lut[src[k]], k < n. dst 4-byte aligned, src any alignment, lut 256 words (4-byte aligned). Reads only
 * src[0..n) plus, at most, the rest of the 16-byte aligned block holding src[n-1]. */
void enb_pie_expand(uint32_t *dst, const uint8_t *src, int n, const uint32_t *lut);

/* Per-LUT state of the live mix: the nibble-pair table and the vector constants. 16-byte aligned (static, or
 * heap_caps_aligned_alloc(16, ..., MALLOC_CAP_INTERNAL)); 1.1 KB. */
struct enb_pie_mix {
	uint32_t pair[256];	/* byte v -> (uint16)lut16[v & 15] | lut16[v >> 4] << 16: the int16 I,Q pair */
	int16_t rnd[8];		/* 2^11 per lane: the C path's rounding of (... + 2^11) >> 12 */
	int16_t k[8];		/* 4096, 64 per word: the DAC word pack (I << 6 in the low half, then >> 6) */
	int16_t lut16[16];	/* the reference's table (heads, fades, tails) */
} __attribute__((aligned(16)));

void enb_pie_mix_init(struct enb_pie_mix *m, const int16_t lut16[16]);

/* As enb_pbch_live_mix(s, off, len, nib, m->lut16, sat, dst), same words. 0 <= sat <= 32767. */
void enb_pbch_live_mix_pie(const struct enb_pbch_live *s, int off, int len, const uint8_t *nib,
			   const struct enb_pie_mix *m, int sat, uint32_t *dst);

/* z = x conj(y) >> sar (wraps: keep |x| |y| >> sar below 2^15): nvec vectors of 4 complex int16 I,Q (enb_prach.c's correlation). z, x, y
 * 16-byte aligned. */
void enb_pie_cmulc(int16_t *z, const int16_t *x, const int16_t *y, unsigned nvec, unsigned sar);

/* ---- the vector cores (enb_pie.S) and their tables, exposed for the tests ---------------------------------- */

struct enb_pie_expand_job {	/* offsets used by enb_pie.S */
	const uint8_t *src;	/* +0  any alignment */
	uint32_t *dst;		/* +4  16-byte aligned */
	uint32_t nblk;		/* +8  blocks of 16 bytes -> 16 words; reads aligned blocks 0..nblk from src & ~15 */
	const uint32_t *lut;	/* +12 256 words */
};
void enb_pie_expand_core(const struct enb_pie_expand_job *job);

/* Linear interpolation of one symbol (words I | Q << 16, int16 Q ENB_PBCH_Q) at 4 outputs a group, 24/125 of a
 * symbol word per output: group entry e starts at phase 96 e mod 125 and reads words x[0..2] with per-lane weights
 * 256 - f, f (f = fq[p] = (256 p + 62) / 125, the C path's), then steps x by ctl[e] + 8 bytes. */
#define ENB_PIE_ENTRIES 125
struct enb_pie_mix_job {	/* offsets used by enb_pie.S */
	const uint32_t *x;	/* +0  the symbol word left of the first output */
	uint32_t *dst;		/* +4  16-byte aligned; holds the int16 I,Q pairs of the stored part on entry */
	uint32_t ngroups;	/* +8  <= ENB_PIE_ENTRIES - entry */
	const int16_t *coef;	/* +12 enb_pie_coef[entry][0] */
	const int32_t *ctl;	/* +16 enb_pie_ctl + entry */
	const int16_t *rnd;	/* +20 struct enb_pie_mix .rnd */
	const int16_t *k;	/* +24 struct enb_pie_mix .k */
	int32_t sat;		/* +28 */
	int32_t skip;		/* +32 bytes between two groups at dst */
};
void enb_pie_mix_core(const struct enb_pie_mix_job *job);
void enb_pie_zip_core(const struct enb_pie_expand_job *job);	/* words 0..7 of nblk blocks at dst -> 0 4 1 5 2 6 3 7 */

extern const int16_t enb_pie_coef[ENB_PIE_ENTRIES + 1][3][8];	/* entry, tap, lanes I0 Q0 .. I3 Q3 */
extern const int32_t enb_pie_ctl[ENB_PIE_ENTRIES + 1];		/* 4 * advance - 8 */

#endif /* ENB_PIE_H_ */
