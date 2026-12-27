/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* See enb_ctrl.h. On the PRACH detector's int16 FFT and enb_ctrl_pie.S's resampler. */
#include "enb_ctrl.h"

#include <math.h>
#include <string.h>

#include "cell_regs.h"
#include "enb_grid.h"
#include "enb_pbch_live.h"
#include "enb_prach.h"

#define NFFT 1024
#define T    8                  /* resampler taps */
#define PH   125                /* output sample j lies at input 48 j / 125 */
#define AMP  5790               /* of an RE value 1 / sqrt(2): REs are 0, 1 or 2 of it per component */

struct work {
	int16_t line[2 * (T + 80 + NFFT)];   /* the last symbol's end, this one's CP and body (16-byte aligned) */
	union {
		int16_t taps[PH][T];         /* Q15, [j % 125] for output j */
		struct { float ref[2 * ENB_NCRS]; int k[ENB_NCRS]; } crs;
	} u;
	uint8_t pcfich[32], pdcch[ENB_CTRL_DCIS][72 * 8];
};
_Static_assert(sizeof(struct work) <= ENB_CTRL_WORK, "control region work");

/* Add re + j im to used subcarrier u of the grid, I and Q swapped: the forward FFT then is the inverse one. */
static void put(int16_t *grid, int u, int re, int im)
{
	int16_t *x = grid + 2 * (u < 300 ? NFFT - 300 + u : u - 299);
	x[0] = (int16_t)(x[0] + AMP * im);
	x[1] = (int16_t)(x[1] + AMP * re);
}

/* One REG (600 symbol + first RE): bits[0..7] on its 4 data REs, 2 SFBC pairs, as enb_sib1.c's reg_put. */
static void reg_put(int16_t *grid, int reg, int pci, const uint8_t *b)
{
	for (int u = reg % 600, c = 0, k = 0; c < 4; u++) {
		if (reg < 600 && u % 3 == pci % 3) continue;
		if (c++ & 1) {
			const int d0r = 1 - 2 * b[0], d0i = 1 - 2 * b[1], d1r = 1 - 2 * b[2], d1i = 1 - 2 * b[3];
			put(grid, k, d0r - d1r, d0i + d1i);
			put(grid, u, d0r + d1r, d1i - d0i);
			b += 4;
		}
		k = u;
	}
}

static void symbol(struct work *w, uint32_t pci, int sf, int l, const struct enb_dl1a_grant *g, int n, int16_t *grid)
{
	for (int port = 0; port < 2 && l == 0; port++) {
		enb_crs_symbol(pci, sf, 0, port, w->u.crs.ref, w->u.crs.k);
		for (int i = 0; i < ENB_NCRS; i++)
			put(grid, w->u.crs.k[i], w->u.crs.ref[2 * i] > 0.0f ? 1 : -1, w->u.crs.ref[2 * i + 1] > 0.0f ? 1 : -1);
	}
	for (int r = 0; r < 4 && l == 0; r++) reg_put(grid, (6 * (int)(pci % 100U) + 150 * r) % 600, (int)pci, w->pcfich + 8 * r);
	for (int d = 0; d < n; d++)
		for (int i = 0; i < 9 * g[d].agg; i++) {
			const int reg = cell_pdcch_regs[g[d].cfi - 1][9 * g[d].cce + i];
			if (reg / 600 == l) reg_put(grid, reg, (int)pci, w->pdcch[d] + 8 * i);
		}
}

/* The interpolator: a sinc windowed by (1 - (x / 4)^2)^2, |x| < 4; taps[j][i] for output j and input i - 3 before it. */
static void taps_make(int16_t taps[PH][T])
{
	for (int j = 0; j < PH; j++) {
		const int p = 48 * j % PH;
		const float s = sinf((float)M_PI * (float)p / PH) * (float)(32767.0 / M_PI);
		for (int i = 0; i < T; i++) {
			const float x = (float)p / PH - (float)(i - 3), v = 1.0f - x * x / 16.0f;
			taps[j][i] = (int16_t)(p ? (i & 1 ? s : -s) / x * v * v : i == 3 ? 32767.0f : 0.0f);
		}
	}
}

int enb_ctrl_build(uint32_t pci, int sf, const struct enb_dl1a_grant *g, int n, float mult, uint8_t *nib, int len,
		   void *work)
{
	struct work *w = work;
	if (n < 1 || n > ENB_CTRL_DCIS || cell_regs_pci != (int)pci) return -1;
	for (int d = 0; d < n; d++)
		if (g[d].cfi != g[0].cfi || enb_dl1a_pdcch(&g[d], pci, sf, w->pcfich, w->pdcch[d]) != 0) return -1;
	/* line's unit: 1 / (AMP sqrt(2)) of the float builder's; the taps' 2^15 and the resampler's shifts on top */
	const int gain = (int)(mult * (float)(131072.0 / (AMP * 1.41421356)) + 0.5f);
	int16_t *const body = w->line + 2 * (T + 80);
	int j = 0;
	memset(w->line, 0, sizeof(w->line));
	for (int l = 0; l <= g[0].cfi; l++) {   /* the last one is silent */
		const int cp = l ? 72 : 80, s = enb_live_cp(l);
		int16_t *const x = body - 2 * (s + cp);   /* x + 2 i: input sample i */
		memmove(x + 2 * (s - T), body + 2 * (NFFT - T), 4 * T);
		memset(body, 0, 4 * NFFT);
		if (l < g[0].cfi) {
			symbol(w, pci, sf, l, g, n, body);
			enb_fft(body, NFFT);
		}
		if (l == 0) taps_make(w->u.taps);
		memcpy(x + 2 * s, body + 2 * (NFFT - cp), (size_t)(4 * cp));
		/* output j lies at input 48 j / 125 and needs 4 more: as many as this symbol allows, a turn of taps at a time */
		for (int end = (125 * (s + cp + NFFT - 4) + 47) / 48; j < len && j < end;) {
			const int k = j % PH, m = (len < end ? len : end) - j;
			const struct enb_ctrl_resamp_job job = {x + 2 * (48 * j / PH - 3), w->u.taps[k], nib + j,
							       (uint32_t)(m < PH - k ? m : PH - k), 48 * j % PH, gain};
			enb_ctrl_resamp_core(&job);
			j += (int)job.n;
		}
	}
	return j == len ? 0 : -1;
}
