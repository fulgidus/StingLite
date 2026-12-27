/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* C reference of enb_pusch_pie.S (contracts: enb_pusch_pie.h). */
#include "enb_pusch_pie.h"

static int16_t sat(int64_t v)
{
	return (int16_t)(v > 32767 ? 32767 : v < -32768 ? -32768 : v);
}

void enb_pusch_corr_core(const struct enb_pusch_corr *c)
{
	for (int i = 0; i < 16; i++) {
		int64_t s = 0;
		for (int n = 0; n < 2 * ENB_PUSCH_CORR; n += 8) s += c->z[n + i % 8] * c->q[n + i % 8 + (i & 8) * 34];
		c->lanes[i] = sat(s >> c->shift);
	}
}
