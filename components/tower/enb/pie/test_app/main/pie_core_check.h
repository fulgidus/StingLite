/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* enb_pie_mix_core alone, with the int16 pairs filled by scalar C (no EE.LDXQ.32), against enb_pbch_live_mix on
 * the flat part of each symbol: if the full test fails, this tells the interpolation core from the gather. Shared
 * by the board test (app_main.c) and the host test (pie_host_test.c). */
#ifndef PIE_CORE_CHECK_H_
#define PIE_CORE_CHECK_H_

#include <string.h>

#include "enb_pie.h"

/* nib: subframe samples from ENB_PBCH_LIVE_J0; a, b: 16-byte aligned, >= 3000 words each. Mismatching words. */
static int pie_core_check(const struct enb_pbch_live *s, const struct enb_pie_mix *m, const uint8_t *nib,
			  uint32_t *a, uint32_t *b)
{
	static const int sym_b[4] = {7760, 8856, 9952, 11048};   /* enb_pbch_live.c */
	int bad = 0;
	for (int l = 0; l < 4; l++) {
		const int j = s->xf_j0[l] + ENB_PBCH_XF_N, ng = (s->xf_j0[l + 1] - j) / 4;
		const long q = 24L * j - 125L * sym_b[l] / 2 - 125L * s->qb[l];
		const uint32_t *x = s->symq[l] + q / 125;
		int ph = (int)(q % 125), e = (56 * ph) % 125;
		const uint8_t *src = nib + (j - ENB_PBCH_LIVE_J0);
		enb_pbch_live_mix(s, j, 4 * ng, src, m->lut16, 511, a);
		for (int k = 0; k < 4 * ng; k++) b[k] = m->pair[src[k]];
		uint32_t *d = b;
		for (int left = ng; left > 0;) {
			const int c = left < 125 - e ? left : 125 - e;
			const struct enb_pie_mix_job job = {x, d, (uint32_t)c, enb_pie_coef[e][0], enb_pie_ctl + e, m->rnd,
							    m->k, 511, 0};
			enb_pie_mix_core(&job);
			const int pos = ph + 96 * c;
			x += pos / 125;
			ph = pos % 125;
			d += 4 * c;
			left -= c;
			e = 0;
		}
		for (int k = 0; k < 4 * ng; k++) bad += a[k] != b[k];
	}
	return bad;
}

#endif
