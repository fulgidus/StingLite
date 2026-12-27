/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The PUSCH receiver's vector kernel (enb_pusch.c): enb_pusch_pie.S on the S3, their C reference (bit-exact) in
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

#endif /* ENB_PUSCH_PIE_H_ */
