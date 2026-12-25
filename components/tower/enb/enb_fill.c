/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* See enb_fill.h. Portable C. */

#include "enb_fill.h"

#include <math.h>
#include <string.h>

#include "srsran/phy/common/sequence.h"

#ifndef M_SQRT1_2
#define M_SQRT1_2 0.70710678118654752440
#endif

#define NFFT  1024
#define NUSED 600

/* Subframes 4 and 9, else (MBSFN) symbol 0 alone. */
static int fill_has_symbol(int sf, int l) { return l == 0 || ((sf == 4 || sf == 9) && (l == 4 || l == 7 || l == 11)); }

/* ---- PCFICH (36.211 6.7; the inverse of dl_rar.c pcfich_from_grid) --------------------------------------------- */

static inline int used_to_bin(int u) { return u < 300 ? NFFT - 300 + u : u - 300 + 1; }

static inline float qbit(uint8_t b) { return b ? -(float)M_SQRT1_2 : (float)M_SQRT1_2; }

/* The PCFICH's 16 REs of symbol 0: used subcarriers ks[16] and values v[32] (I,Q). 0, or -1. */
static int pcfich_res(uint32_t pci, int sf, int cfi, int ks[16], float v[32])
{
	if (pci > 503 || sf < 0 || sf > 9 || cfi < 1 || cfi > 3) return -1;
	static const uint8_t pat[3][3] = {{0, 1, 1}, {1, 0, 1}, {1, 1, 0}};
	uint8_t bits[32];
	float c[32];
	srsran_sequence_state_t st;
	srsran_sequence_state_init(&st, (uint32_t)(sf + 1) * (2U * pci + 1U) * 512U + pci);
	srsran_sequence_state_gen_f(&st, 1.0f, c, 32);   /* +1 for 0, -1 for 1 */
	for (int i = 0; i < 32; i++) bits[i] = (uint8_t)(pat[cfi - 1][i % 3] ^ (c[i] < 0.0f));

	/* 4 REGs of symbol 0 at kbar + floor(r N_RB / 2) * 6, CRS REs (k = pci mod 3 for 2 ports) skipped */
	const int kbar = 6 * (int)(pci % 100);
	int m = 0;
	for (int r = 0; r < 4; r++) {
		const int k0 = (kbar + ((r * 50) / 2) * 6) % NUSED;
		for (int j = 0; j < 6; j++)
			if ((k0 + j) % 3 != (int)(pci % 3) && m < 16) ks[m++] = k0 + j;
	}
	/* SFBC pairs, ports summed: RE a = d0 - conj(d1), RE b = d1 + conj(d0) */
	for (int p = 0; p < 8; p++) {
		const uint8_t *q = bits + 4 * p;
		const float d0r = qbit(q[0]), d0i = qbit(q[1]), d1r = qbit(q[2]), d1i = qbit(q[3]);
		v[4 * p] = d0r - d1r;     v[4 * p + 1] = d0i + d1i;
		v[4 * p + 2] = d0r + d1r; v[4 * p + 3] = d1i - d0i;
	}
	return 0;
}

/* ---- provider ---------------------------------------------------------------------------------------------------- */

int enb_fill_ctx(struct enb_fill *c, const struct enb_cell *cell, int sf)
{
	if (!c || !cell || sf < 1 || sf > 9 || sf == 5 || cell->pci < 0 || cell->pci > 503) return -1;
	memset(c, 0, sizeof(*c));
	c->pci = (uint32_t)cell->pci;
	c->sf = sf;
	c->cfi = ENB_FILL_CFI;
	return 0;
}

int enb_fill_provider(void *vc, int l, float *gr, float *gi)
{
	struct enb_fill *c = (struct enb_fill *)vc;
	if (!fill_has_symbol(c->sf, l)) return 0;
	/* CRS ports 0 and 1 summed (as enb_grid_symbol; different subcarriers, no collision) */
	float ref[2 * ENB_NCRS];
	int kp[ENB_NCRS];
	for (int port = 0; port < 2; port++) {
		enb_crs_symbol(c->pci, c->sf, l, port, ref, kp);
		for (int i = 0; i < ENB_NCRS; i++) {
			const int b = used_to_bin(kp[i]);
			gr[b] += ref[2 * i];
			gi[b] += ref[2 * i + 1];
		}
	}
	if (l == 0) {   /* PCFICH */
		int ks[16];
		float v[32];
		if (pcfich_res(c->pci, c->sf, c->cfi, ks, v) != 0) return 0;
		for (int i = 0; i < 16; i++) {
			const int b = used_to_bin(ks[i]);
			gr[b] += v[2 * i];
			gi[b] += v[2 * i + 1];
		}
	}
	return 1;
}
