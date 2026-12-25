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

static int branch(const struct enb_pusch_map *m, int s, int k, int i)
{
	return m->x[k] * m->sign[s][i] / 256 + m->y[k] * m->sign[s + 1][i];
}

void enb_pusch_beta_core(const struct enb_pusch_map *m)
{
	const int16_t *b = m->end;
	for (int k = 0; k < m->n; k++) {
		int16_t *o = m->bw - 8 * k;
		for (int i = 0; i < 8; i++) {
			const int g = sat(branch(m, 0, -k, i)), p = sat(b[i / 2] + g), q = sat(b[4 + i / 2] - g);
			o[i] = (int16_t)(p > q ? p : q);
		}
		b = o;
	}
}

void enb_pusch_alpha_core(struct enb_pusch_map *m)
{
	int16_t al[8];
	for (int i = 0; i < 8; i++) al[i] = sat(m->al[i] - m->al[0]);
	for (int k = 0; k < m->n; k++) {
		int m0 = -32768, m1 = -32768;
		int16_t nw[8];
		for (int i = 0; i < 8; i++) {
			const int g = sat(branch(m, 2, k, i)), p = sat(al[2 * i % 8] + g), q = sat(al[2 * i % 8 + 1] - g);
			const int pb = sat(p + m->bw[8 * k + i]), qb = sat(q + m->bw[8 * k + i]);
			const int one = m->sign[4][i] ? qb : pb, zero = m->sign[4][i] ? pb : qb;
			if (one > m1) m1 = one;
			if (zero > m0) m0 = zero;
			nw[i] = (int16_t)(p > q ? p : q);
		}
		for (int i = 0; i < 8; i++) al[i] = nw[i];
		m->out[m->j] = (int16_t)((m1 - m0) >> 1);
		m->j += m->step;
		if (m->j >= m->K) m->j -= m->K;
		m->step += m->delta;
		if (m->step >= m->K) m->step -= m->K;
	}
	for (int i = 0; i < 8; i++) m->al[i] = al[i];
}
