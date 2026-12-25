/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The PUSCH receiver's vector kernels (enb_pusch.c): enb_pusch_pie.S on the S3, their C reference (bit-exact) in
 * host/enb_pusch_pie_ref.c elsewhere. Jobs and what they point to in internal RAM (vector loads from flash fault).
 * They clobber q0..q7, QACC, SAR, SAR_BYTE: task context only. */
#ifndef ENB_PUSCH_PIE_H_
#define ENB_PUSCH_PIE_H_

#include <stdint.h>

/* Correlations of 136 complex int16: lanes[i] = sat16(sum over n of z[8 n + i] q[8 n + i] >> shift), i < 8, then
 * lanes[8..15] with q + 272. Reads the 16-byte blocks from z's on to 576 bytes after its start. */
#define ENB_PUSCH_CORR 136
struct enb_pusch_corr {
	const int16_t *z;           /* +0  any int16 */
	const int16_t *q;           /* +4  544 int16, 16-byte aligned */
	int16_t *lanes;             /* +8  16, 16-byte aligned */
	int32_t shift;              /* +12 */
};
void enb_pusch_corr_core(const struct enb_pusch_corr *c);

/* One window of the max-log-MAP decoder of the 8-state LTE turbo code. A branch with systematic bit u and parity p
 * weighs +-x[k] +-y[k] (+: bit 1), so the metrics are twice srsRAN's; all sums saturate at int16.
 * beta: n steps down from x[0], y[0], from the metrics end[]; each step's 8 metrics to bw, bw - 8, ...
 * alpha: n steps up from x[0], y[0], from al[] less al[0]; with the 8 metrics at bw, bw + 8, ... the bits' LLRs
 * (halved: srsRAN's scale) to out[j], j stepped by the QPP recursion mod K. Updates al, j, step. */
struct enb_pusch_map {
	int16_t al[8];              /* +0   */
	int16_t sign[5][8];         /* +16  enb_pusch.c's map_sign: beta x (256), y; alpha x (256), y; the mask */
	int16_t end[8];             /* +96  */
	int16_t *bw;                /* +112 16-byte aligned */
	const int16_t *x;           /* +116 */
	const int8_t *y;            /* +120 */
	int32_t n;                  /* +124 */
	int16_t *out;               /* +128 */
	uint32_t j, step, delta, K; /* +132 */
} __attribute__((aligned(16)));
void enb_pusch_beta_core(const struct enb_pusch_map *m);
void enb_pusch_alpha_core(struct enb_pusch_map *m);

#endif /* ENB_PUSCH_PIE_H_ */
