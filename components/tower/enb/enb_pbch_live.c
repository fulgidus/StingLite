/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* See enb_pbch_live.h. Portable C, single-precision in the per-frame paths (the S3 FPU has no double). */

#include "enb_pbch_live.h"
#include "enb_prach.h"

#include <math.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

#include "srsran.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif
#ifndef M_SQRT1_2
#define M_SQRT1_2 0.70710678118654752440
#endif

#define NREF     1024       /* the full-band IDFT of enb_frame.c (15.36 MS/s) */
#define PH       125        /* 40 MS/s output j sits at 15.36 MS/s position 48*j/125: 125 fractional phases */
#define REF_TAPS 16         /* enb_frame.c resampler half-width (inputs -15..16) */
#define HALF     (ENB_LIVE_SC / 2)
#define N        256        /* the IDFT of a symbol: 3.84 MS/s */
#define C        12         /* 48 * N / NREF: a 40 MS/s output is C/125 of its samples */
#define WORDS    ((1104 + 64) * N / NREF + 4)   /* of a symbol: from its first read to its last */
#define PBCH_K0  264        /* first used subcarrier of the PBCH (enb_grid.c) */
#define PBCH_K1  336

static double ref_h(double x)   /* enb_frame.c's Hann-windowed sinc */
{
	if (fabs(x) < 1e-9) return 1.0;
	if (fabs(x) >= REF_TAPS) return 0.0;
	return 0.5 * (1.0 + cos(M_PI * x / REF_TAPS)) * sin(M_PI * x) / (M_PI * x);
}

/* Mean (over the 125 phases) responses of the reference resampler and the live interpolator at subcarrier offsets
 * k = 0..HALF (real and even in k: phases p and 125-p are mirror images). Each kernel tap is evaluated once (double:
 * 4000 reference taps); cos(k*theta) over k runs as a float Chebyshev recurrence -- cheap on the S3, which has no
 * double FPU. */
static void mean_resp(int live, float out[HALF + 1])
{
	const int lo = live ? 0 : -REF_TAPS + 1, hi = live ? 1 : REF_TAPS;
	float acc[HALF + 1] = {0};
	for (int p = 0; p < PH; p++) {
		const double fr = (double)p / PH;
		for (int t = lo; t <= hi; t++) {
			const float h = (float)(live ? 1.0 - fabs(fr - t) : ref_h(fr - t));
			const float c1 = (float)cos(2.0 * M_PI * (t - fr) / (live ? N : NREF));
			float cm = 1.0f, ck = c1;
			acc[0] += h;
			for (int k = 1; k <= HALF; k++) {
				acc[k] += h * ck;
				const float nx = 2.0f * c1 * ck - cm;
				cm = ck;
				ck = nx;
			}
		}
	}
	for (int k = 0; k <= HALF; k++) out[k] = acc[k] / PH;
}

void enb_pbch_live_free(struct enb_pbch_live *s)
{
	for (int l = 0; l < ENB_LIVE_NSYM; l++) free(s->symq[l]);
	free(s->work);
	free(s->xfq);
	memset(s, 0, sizeof(*s));
}

int enb_live_init(struct enb_pbch_live *s, int l0, int nsym, unsigned mask, uint32_t pci, float gain)
{
	memset(s, 0, sizeof(*s));
	if (l0 < 0 || nsym < 1 || nsym > ENB_LIVE_NSYM || l0 + nsym > 14 || pci > 503 || !(gain > 0.0f)) return -1;
	s->l0 = l0;
	s->nsym = nsym;
	s->pci = pci;
	s->gain = gain / (float)NREF * (float)(1 << ENB_PBCH_Q);   /* with the reference IDFT's 1/1024 */
	s->sfnq = -1;
	s->sfn = -1;
	bool ok = true;
	for (int l = 0; l < nsym; l++)
		if (mask >> l & 1U) ok &= (s->symq[l] = (uint32_t *)malloc(sizeof(uint32_t) * WORDS)) != NULL;
	ok &= (s->xfq = (int16_t *)malloc(sizeof(int16_t) * (nsym + 1) * ENB_PBCH_XF_N)) != NULL;
	if (!ok) {
		enb_pbch_live_free(s);
		return -1;
	}

	/* equalizer: live mean response -> reference mean response, per subcarrier */
	float hr[HALF + 1], hl[HALF + 1];
	mean_resp(0, hr);
	mean_resp(1, hl);
	for (int k = -HALF; k <= HALF; k++) s->eq[k + HALF] = hr[abs(k)] / hl[abs(k)];

	/* cross-fade at each CP start S: the share of the reference resampler's taps that read samples >= S */
	for (int b = 0; b <= nsym; b++) {
		const int S = enb_live_cp(l0 + b);
		const int j0 = (int)ceil((double)(S - REF_TAPS) * PH / 48.0);
		s->xf_j0[b] = j0;
		for (int n = 0; n < ENB_PBCH_XF_N; n++) {
			const long num = 48L * (j0 + n);
			const long i0 = num / PH;
			const double fr = (double)(num % PH) / PH;
			double all = 0.0, late = 0.0;
			for (int t = -REF_TAPS + 1; t <= REF_TAPS; t++) {
				const double h = ref_h(fr - t);
				all += h;
				if (i0 + t >= S) late += h;
			}
			s->xfq[b * ENB_PBCH_XF_N + n] = (int16_t)lround(late / all * 16384.0);
		}
	}
	enb_live_span(l0, nsym, &s->j0, &s->j1);
	/* each symbol's first read is at its rising cross-fade start (unwrapped N-grid index, floor) */
	for (int l = 0; l < nsym; l++) {
		const long Q = (long)C * s->xf_j0[l] - (long)PH * enb_live_body(l0 + l) * N / NREF;
		s->qb[l] = (int)((Q - (((Q % PH) + PH) % PH)) / PH);
	}
	return 0;
}

int enb_pbch_live_init(struct enb_pbch_live *s, const struct enb_mib *mib, uint32_t pci, float gain)
{
	if (enb_live_init(s, 7, 4, 0xfU, pci, gain) != 0) return -1;
	if ((s->work = malloc(ENB_LIVE_WORK)) == NULL) {
		enb_pbch_live_free(s);
		return -1;
	}
	s->mib = *mib;
	/* scrambling chips of the 4 segments (c_init = pci), as enb_pbch.c / the decoder */
	float chip[480];
	srsran_sequence_state_t st;
	srsran_sequence_state_init(&st, pci);
	for (int g = 0; g < 4; g++) {
		srsran_sequence_state_gen_f(&st, 1.0f, chip, 480);
		for (int e = 0; e < 480; e++)
			if (chip[e] < 0.0f) s->scr[(g * 480 + e) >> 3] |= (uint8_t)(1U << (e & 7));
	}
	return 0;
}

void enb_live_span(int l0, int nsym, int *j0, int *j1)
{
	*j0 = (enb_live_cp(l0) - REF_TAPS) * PH / 48;
	*j1 = ((enb_live_cp(l0 + nsym) - REF_TAPS) * PH + 47) / 48 + ENB_PBCH_XF_N;
}

/* --- per frame ------------------------------------------------------------------------------------------- */

static inline int bit(const uint8_t *v, int e) { return (v[e >> 3] >> (e & 7)) & 1; }

/* Symbol l (0..nsym-1) from its centre subcarriers band[2 * ENB_LIVE_SC] (which it overwrites): equalized, IDFT (the
 * vector unit's DFT, I and Q swapped for the inverse), into its time-ordered words. */
static void synth(struct enb_pbch_live *s, int l, float *band, void *work)
{
	int16_t *x = (int16_t *)(((uintptr_t)work + 15U) & ~(uintptr_t)15U);
	float top = 1.0f;
	for (int i = 0; i < 2 * ENB_LIVE_SC; i++) {
		band[i] *= s->eq[i / 2 + (i >= 2 * HALF)] * s->gain * N;
		if (fabsf(band[i]) > top) top = fabsf(band[i]);
	}
	int up = 0;   /* it halves at each stage: in as large as it can take (a complex value below 16384), out << up */
	while (top > 11500.0f) top *= 0.5f, up++;
	const float k = 1.0f / (float)(1 << up);
	memset(x, 0, sizeof(int16_t) * 2 * N);
	for (int i = 0; i < ENB_LIVE_SC; i++) {
		int16_t *v = x + 2 * (i < HALF ? N - HALF + i : i - HALF + 1);
		v[0] = (int16_t)(band[2 * i + 1] * k);
		v[1] = (int16_t)(band[2 * i] * k);
	}
	enb_fft(x, N);
	for (int i = 0; i < WORDS; i++) {
		const int16_t *v = x + 2 * ((s->qb[l] + i) & (N - 1));
		s->symq[l][i] = (uint32_t)(uint16_t)(v[1] << up) | (uint32_t)(uint16_t)(v[0] << up) << 16;
	}
}

int enb_pbch_live_set_sfn(struct enb_pbch_live *s, int sfn)
{
	if (!s->work || sfn < 0 || sfn > 1023) return -1;
	const int seg = sfn & 3;

	/* coded bits change every 4 frames: one enb_pbch_qpsk (segment 0) and unscramble its signs */
	if (s->sfnq != (sfn >> 2)) {
		float q0[480];
		if (enb_pbch_qpsk(&s->mib, s->pci, sfn & ~3, q0) != 0) return -1;
		memset(s->coded, 0, sizeof(s->coded));
		for (int e = 0; e < 480; e++)
			if ((q0[e] < 0.0f) ^ bit(s->scr, e)) s->coded[e >> 3] |= (uint8_t)(1U << (e & 7));
		s->sfnq = sfn >> 2;
	}

	/* QPSK of segment seg, Alamouti SFBC of ports 0+1 summed, onto the band (enb_grid.c's RE order) */
	const int vs3 = (int)(s->pci % 6) % 3;
	const float a = (float)M_SQRT1_2;
	int si = 0;
	float band[2 * ENB_LIVE_SC];
	for (int l = 0; l < 4; l++) {
		memset(band, 0, sizeof(band));
		int ks[72], cnt = 0;
		for (int k = PBCH_K0; k < PBCH_K1; k++) {
			if (l < 2 && (k % 3) == vs3) continue;   /* CRS / reserved REs in symbols 7 and 8 */
			ks[cnt++] = k;
		}
		for (int p = 0; p + 1 < cnt; p += 2, si += 2) {
			const int e = 2 * si;   /* I bit of d0; d0 = (e, e+1), d1 = (e+2, e+3) */
			float d[4];
			for (int m = 0; m < 4; m++)
				d[m] = (bit(s->coded, e + m) ^ bit(s->scr, seg * 480 + e + m)) ? -a : a;
			float *x = band + 2 * (ks[p] - (300 - HALF));
			x[0] = d[0] - d[2];
			x[1] = d[1] + d[3];
			x = band + 2 * (ks[p + 1] - (300 - HALF));
			x[0] = d[0] + d[2];
			x[1] = -(d[1] - d[3]);
		}
		synth(s, l, band, s->work);
	}
	s->sfn = sfn;
	return 0;
}

int enb_live_set(struct enb_pbch_live *s, int (*fill)(const void *ctx, int l, float *band), const void *ctx, void *work)
{
	float band[2 * ENB_LIVE_SC];
	for (int l = 0; l < s->nsym; l++) {
		if (!s->symq[l]) continue;
		memset(band, 0, sizeof(band));
		fill(ctx, s->l0 + l, band);
		synth(s, l, band, work);
	}
	s->sfn = 0;
	return 0;
}

/* --- into the stored subframe ------------------------------------------------------------------------------------ */

/* Q8 linear-interpolation weight of phase p: p/125. */
static inline int frac_q8(int p) { return (p * 256 + 62) / PH; }

struct lin {            /* a running read position in one symbol's time-ordered words */
	const uint32_t *x;  /* the word left of the position */
	int ph;             /* phase 0..124 (fraction ph/125 towards x[1]) */
};

static inline void lin_start(struct lin *r, const struct enb_pbch_live *s, int l, int j)
{
	const long Q = (long)C * j - (long)PH * enb_live_body(s->l0 + l) * N / NREF - (long)PH * s->qb[l];
	r->x = s->symq[l] + Q / PH;
	r->ph = (int)(Q % PH);
}

/* The symbol at the read position, Q(ENB_PBCH_Q + 8), then step one 40 MS/s sample. */
static inline __attribute__((always_inline)) void lin_next(struct lin *r, const uint8_t *fq, int *yi, int *yq)
{
	const uint32_t w0 = r->x[0], w1 = r->x[1];
	const int ai = (int16_t)w0, aq = (int32_t)w0 >> 16, bi = (int16_t)w1, bq = (int32_t)w1 >> 16;
	const int f = fq[r->ph];
	*yi = (ai << 8) + f * (bi - ai);
	*yq = (aq << 8) + f * (bq - aq);
	int ph = r->ph + C;
	const int t = ph >= PH;
	r->ph = t ? ph - PH : ph;
	r->x += t;
}

static inline __attribute__((always_inline)) int clampi(int v, int sat)
{
	v = v < sat ? v : sat;
	return v > -sat ? v : -sat;
}

static inline __attribute__((always_inline)) uint32_t word(int vi, int vq, int sat)
{
	return enb_pbch_live_word(clampi(vi, sat), clampi(vq, sat));
}

#define RND(y, sh) (((y) + (1 << ((sh) - 1))) >> (sh))

void enb_pbch_live_mix(const struct enb_pbch_live *s, int off, int len, const uint8_t *nib, const int16_t lut[16],
		       int sat, uint32_t *dst)
{
	const int end = off + len;
	uint8_t fq[PH];
	for (int p = 0; p < PH; p++) fq[p] = (uint8_t)frac_q8(p);
	const int on = s->sfn >= 0;
	/* segments: before | fade 0 | flat 0 | fade 1 | ... | flat nsym-1 | fade nsym | after; a symbol without words
	 * (silent) is stored-only flat and one-sided fades */
	const int nb = s->nsym;
	int j = off;
	while (j < end) {
		int g = -1, a = 0, b = 0;
		if (on && j >= s->xf_j0[0] && j < s->xf_j0[nb] + ENB_PBCH_XF_N) {
			for (int bd = 0; bd <= nb; bd++) {
				const int f0 = s->xf_j0[bd], f1 = f0 + ENB_PBCH_XF_N;
				if (j >= f0 && j < f1) { g = 2 * bd; a = f0; b = f1; break; }
				if (bd < nb && j >= f1 && j < s->xf_j0[bd + 1]) {
					g = s->symq[bd] ? 2 * bd + 1 : -1;
					a = f1;
					b = s->xf_j0[bd + 1];
					break;
				}
			}
		} else {
			a = j;
			b = !on ? end : j < s->xf_j0[0] ? s->xf_j0[0] : end;
		}
		const int m = (b < end ? b : end) - j;
		const uint8_t *src = nib + (j - off);
		const int k0 = j - off;
		if (g < 0) {                        /* outside the PBCH: the stored subframe only */
			for (int k = 0; k < m; k++) {
				const unsigned v = src[k];
				dst[k0 + k] = word(lut[v & 15], lut[v >> 4], sat);
			}
		} else if (g & 1) {                 /* flat: one symbol, walked interval by interval of its N grid */
			struct lin r;
			lin_start(&r, s, g >> 1, j);
			const uint32_t *x = r.x;
			int ph = r.ph, k = 0;
			while (k < m) {
				const uint32_t w0 = x[0], w1 = x[1];
				const int ai = (int16_t)w0, aq = (int32_t)w0 >> 16;
				const int di = (int16_t)w1 - ai, dq = ((int32_t)w1 >> 16) - aq;
				const int oi = (ai << 8) + (1 << (ENB_PBCH_Q + 7)), oq = (aq << 8) + (1 << (ENB_PBCH_Q + 7));
				do {                        /* the 5 or 6 outputs inside this interval */
					const int f = fq[ph];
					const unsigned v = src[k];
					dst[k0 + k] = word(lut[v & 15] + ((oi + f * di) >> (ENB_PBCH_Q + 8)),
					    lut[v >> 4] + ((oq + f * dq) >> (ENB_PBCH_Q + 8)), sat);
					k++;
					ph += C;
				} while (ph < PH && k < m);
				if (ph >= PH) { ph -= PH; x++; }
			}
		} else {                            /* cross-fade at boundary bd: symbol bd-1 out, symbol bd in */
			const int bd = g >> 1, out = bd > 0 && s->symq[bd - 1], in = bd < nb && s->symq[bd];
			struct lin ra = {0}, rb = {0};
			if (out) lin_start(&ra, s, bd - 1, j);
			if (in) lin_start(&rb, s, bd, j);
			const int16_t *w = s->xfq + bd * ENB_PBCH_XF_N + (j - a);
			for (int k = 0; k < m; k++) {
				const unsigned v = src[k];
				int yi = 0, yq = 0, ti, tq;
				if (out) {
					lin_next(&ra, fq, &ti, &tq);
					yi += (ti >> 8) * (16384 - w[k]);
					yq += (tq >> 8) * (16384 - w[k]);
				}
				if (in) {
					lin_next(&rb, fq, &ti, &tq);
					yi += (ti >> 8) * w[k];
					yq += (tq >> 8) * w[k];
				}
				dst[k0 + k] = word(lut[v & 15] + RND(yi, ENB_PBCH_Q + 14),
				    lut[v >> 4] + RND(yq, ENB_PBCH_Q + 14), sat);
			}
		}
		j += m;
	}
}
