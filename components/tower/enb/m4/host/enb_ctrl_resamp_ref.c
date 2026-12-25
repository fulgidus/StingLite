/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* C reference of enb_ctrl_pie.S (contract: enb_ctrl.h); host builds of enb_ctrl.c link it. */
#include "enb_ctrl.h"

static int nibble(int64_t sum, int gain)
{
	const int v = (int)(((sum >> 12) * gain + (1 << 19)) >> 20);
	return (v > 7 ? 7 : v < -8 ? -8 : v) & 15;
}

void enb_ctrl_resamp_core(const struct enb_ctrl_resamp_job *job)
{
	const int16_t *x = job->x, *h = job->taps;
	int p = job->p;
	for (uint32_t j = 0; j < job->n; j++, h += 8) {
		int64_t q = 0, i = 0;
		for (int t = 0; t < 8; t++) {
			q += h[t] * x[2 * t];
			i += h[t] * x[2 * t + 1];
		}
		job->dst[j] = (uint8_t)(nibble(i, job->gain) | nibble(q, job->gain) << 4);
		p += 48;
		if (p >= 125) p -= 125, x += 2;
	}
}
