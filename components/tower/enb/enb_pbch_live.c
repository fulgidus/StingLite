/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* See enb_pbch_live.h. Portable C, single-precision in the per-frame paths (the S3 FPU has no double). */

#include "enb_pbch_live.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "srsran/phy/common/sequence.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif
#ifndef M_SQRT1_2
#define M_SQRT1_2 0.70710678118654752440
#endif

#define NREF     1024       /* the full-band IDFT of enb_frame.c (15.36 MS/s) */
#define PH       125        /* 40 MS/s output j sits at 15.36 MS/s position 48*j/125: 125 fractional phases */
#define REF_TAPS 16         /* enb_frame.c resampler half-width (inputs -15..16) */
#define PBCH_K0  264        /* first used subcarrier of the PBCH (enb_grid.c) */
#define PBCH_K1  336

static double ref_h(double x)   /* enb_frame.c's Hann-windowed sinc */
{
	if (fabs(x) < 1e-9) return 1.0;
	if (fabs(x) >= REF_TAPS) return 0.0;
	return 0.5 * (1.0 + cos(M_PI * x / REF_TAPS)) * sin(M_PI * x) / (M_PI * x);
}

static double bessel_i0(double x)
{
	double sum = 1.0, term = 1.0, q = x * x / 4.0;
	for (int k = 1; k < 60; k++) {
		term *= q / ((double)k * k);
		sum += term;
		if (term < 1e-17 * sum) break;
	}
	return sum;
}

/* Live interpolator kernel at offset x (in N-grid samples), T taps. */
static double live_h(const struct enb_pbch_live_cfg *c, double x)
{
	const double half = c->taps / 2.0;
	if (fabs(x) >= half) return 0.0;
	if (c->taps == 2) return 1.0 - fabs(x);
	const double sinc = fabs(x) < 1e-12 ? 1.0 : sin(M_PI * x) / (M_PI * x);
	const double r = x / half;
	return sinc * bessel_i0(c->beta * sqrt(1.0 - r * r)) / bessel_i0(c->beta);
}

/* Mean (over the 125 phases) responses of the reference resampler and the live interpolator at subcarrier offsets
 * k = 0..36 (real and even in k: phases p and 125-p are mirror images). Each kernel tap is evaluated once (double:
 * 4000 reference taps); cos(k*theta) over k runs as a float Chebyshev recurrence -- cheap on the S3, which has no
 * double FPU. */
static void mean_resp(const struct enb_pbch_live_cfg *c, int live, float out[37])
{
	const int lo = live ? -c->taps / 2 + 1 : -REF_TAPS + 1, hi = live ? c->taps / 2 : REF_TAPS;
	const double n = live ? c->nfft : NREF;
	float acc[37] = {0};
	for (int p = 0; p < PH; p++) {
		const double fr = (double)p / PH;
		for (int t = lo; t <= hi; t++) {
			const float h = (float)(live ? live_h(c, fr - t) : ref_h(fr - t));
			const float c1 = (float)cos(2.0 * M_PI * (t - fr) / n);
			float cm = 1.0f, ck = c1;
			acc[0] += h;
			for (int k = 1; k <= 36; k++) {
				acc[k] += h * ck;
				const float nx = 2.0f * c1 * ck - cm;
				cm = ck;
				ck = nx;
			}
		}
	}
	for (int k = 0; k <= 36; k++) out[k] = acc[k] / PH;
}

void enb_pbch_live_free(struct enb_pbch_live *s)
{
	free(s->sym);
	for (int l = 0; l < ENB_LIVE_NSYM; l++) { free(s->symq[l]); s->symq[l] = NULL; }
	free(s->kern);
	free(s->xf);
	free(s->xfq);
	s->sym = s->kern = s->xf = NULL;
	s->xfq = NULL;
}

/* Symbols l0 .. l0 + nsym - 1 (those of mask), tables; the IDFT work symbol only if work (else the caller's). */
static int live_init(struct enb_pbch_live *s, const struct enb_pbch_live_cfg *cfg, int l0, int nsym, unsigned mask,
		     uint32_t pci, float gain, int work)
{
	static const struct enb_pbch_live_cfg def = ENB_PBCH_LIVE_CFG_FW;
	memset(s, 0, sizeof(*s));
	s->cfg = cfg ? *cfg : def;
	const struct enb_pbch_live_cfg *c = &s->cfg;
	if ((c->nfft != 128 && c->nfft != 256 && c->nfft != 512) || (c->taps != 2 && c->taps != 4 && c->taps != 6 &&
	    c->taps != 8) || (c->fixed && c->taps != 2) || l0 < 0 || nsym < 1 || nsym > ENB_LIVE_NSYM ||
	    l0 + nsym > 14 || pci > 503 || !(gain > 0.0f))
		return -1;
	s->l0 = l0;
	s->nsym = nsym;
	s->pci = pci;
	s->gain = gain;
	s->sfnq = -1;
	s->sfn = -1;
	int ok = 1;
	if (c->fixed) {
		s->qstride = ((1104 + 64) * c->nfft + NREF - 1) / NREF + 4;
		for (int l = 0; l < nsym; l++)
			if (mask >> l & 1U) ok &= (s->symq[l] = (uint32_t *)malloc(sizeof(uint32_t) * s->qstride)) != NULL;
		if (work) ok &= (s->sym = (float *)malloc(sizeof(float) * 2 * c->nfft)) != NULL;   /* IDFT work */
		ok &= (s->xfq = (int16_t *)malloc(sizeof(int16_t) * (nsym + 1) * ENB_PBCH_XF_N)) != NULL;
	} else {
		s->sym = (float *)calloc((size_t)(2 * nsym * c->nfft), sizeof(float));
		s->kern = (float *)malloc(sizeof(float) * PH * c->taps);
		s->xf = (float *)malloc(sizeof(float) * (nsym + 1) * ENB_PBCH_XF_N);
		ok = s->sym && s->kern && s->xf;
	}
	if (!ok) {
		enb_pbch_live_free(s);
		return -1;
	}

	/* interpolator table: phase p, tap t (-T/2+1 .. T/2) at x = p/125 - t */
	for (int p = 0; s->kern && p < PH; p++)
		for (int t = -c->taps / 2 + 1; t <= c->taps / 2; t++)
			s->kern[p * c->taps + t + c->taps / 2 - 1] = (float)live_h(c, (double)p / PH - t);

	/* equalizer: live mean response -> reference mean response, per subcarrier */
	{
		float hr[37], hl[37];
		if (c->equalize) { mean_resp(c, 0, hr); mean_resp(c, 1, hl); }
		for (int k = -36; k <= 36; k++)
			s->eq[k + 36] = c->equalize ? hr[k < 0 ? -k : k] / hl[k < 0 ? -k : k] : 1.0f;
	}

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
			const double w = c->xfade ? late / all : (i0 + fr >= S ? 1.0 : 0.0);
			if (s->xf) s->xf[b * ENB_PBCH_XF_N + n] = (float)w;
			if (s->xfq) s->xfq[b * ENB_PBCH_XF_N + n] = (int16_t)lround(w * 16384.0);
		}
	}
	enb_live_span(l0, nsym, &s->j0, &s->j1);
	/* fixed: each symbol's first read is at its rising cross-fade start (unwrapped N-grid index, floor) */
	for (int l = 0; c->fixed && l < nsym; l++) {
		const long Q = (long)(48 * c->nfft / NREF) * s->xf_j0[l] - (long)PH * enb_live_body(l0 + l) * c->nfft / NREF;
		s->qb[l] = (int)((Q - (((Q % PH) + PH) % PH)) / PH);
	}
	return 0;
}

int enb_pbch_live_init(struct enb_pbch_live *s, const struct enb_pbch_live_cfg *cfg, const struct enb_mib *mib,
		       uint32_t pci, float gain)
{
	if (!mib || live_init(s, cfg, 7, 4, 0xfU, pci, gain, 1) != 0) return -1;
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

int enb_live_init(struct enb_pbch_live *s, int l0, int nsym, unsigned mask, uint32_t pci, float gain)
{
	return live_init(s, NULL, l0, nsym, mask, pci, gain, 0);
}

int enb_live_init_cfg(struct enb_pbch_live *s, const struct enb_pbch_live_cfg *cfg, int l0, int nsym, unsigned mask,
		      uint32_t pci, float gain)
{
	return live_init(s, cfg, l0, nsym, mask, pci, gain, 0);
}

void enb_live_span(int l0, int nsym, int *j0, int *j1)
{
	*j0 = (enb_live_cp(l0) - REF_TAPS) * PH / 48;
	*j1 = ((enb_live_cp(l0 + nsym) - REF_TAPS) * PH + 47) / 48 + ENB_PBCH_XF_N;
}

/* --- per frame ------------------------------------------------------------------------------------------- */

static void ifft_radix2(float *x, int n)   /* in place, interleaved complex, unnormalized inverse */
{
	for (int i = 1, j = 0; i < n; i++) {
		int bit = n >> 1;
		for (; j & bit; bit >>= 1) j ^= bit;
		j ^= bit;
		if (i < j) {
			float t = x[2 * i]; x[2 * i] = x[2 * j]; x[2 * j] = t;
			t = x[2 * i + 1]; x[2 * i + 1] = x[2 * j + 1]; x[2 * j + 1] = t;
		}
	}
	for (int len = 2; len <= n; len <<= 1) {
		const float wr = cosf(2.0f * (float)M_PI / (float)len), wi = sinf(2.0f * (float)M_PI / (float)len);
		for (int i = 0; i < n; i += len) {
			float cr = 1.0f, ci = 0.0f;
			for (int k = 0; k < len / 2; k++) {
				float *a = x + 2 * (i + k), *b = x + 2 * (i + k + len / 2);
				const float vr = b[0] * cr - b[1] * ci, vi = b[0] * ci + b[1] * cr;
				b[0] = a[0] - vr; b[1] = a[1] - vi;
				a[0] += vr; a[1] += vi;
				const float ncr = cr * wr - ci * wi;
				ci = cr * wi + ci * wr;
				cr = ncr;
			}
		}
	}
}

static inline int bit(const uint8_t *v, int e) { return (v[e >> 3] >> (e & 7)) & 1; }

/* Symbol l (0..nsym-1) from its 72 centre subcarriers band[2 * 72] (used subcarriers 264..335) times scale:
 * equalized onto the N-bin grid g, IDFT, and (fixed) into its time-ordered int16 words. */
static void synth(struct enb_pbch_live *s, int l, const float *band, float scale, float *g)
{
	const int n = s->cfg.nfft;
	memset(g, 0, sizeof(float) * 2 * n);
	for (int i = 0; i < 72; i++) {
		const int off = i < 36 ? i - 36 : i - 35;   /* -36..-1, 1..36 */
		const float eq = s->eq[off + 36];
		float *x = g + 2 * ((off + n) % n);
		x[0] = band[2 * i] * eq * scale;
		x[1] = band[2 * i + 1] * eq * scale;
	}
	ifft_radix2(g, n);
	if (!s->cfg.fixed) return;
	uint32_t *q = s->symq[l];
	for (int k = 0; k < s->qstride; k++) {
		const int i = ((s->qb[l] + k) % n + n) % n;   /* time order: the body is N-periodic */
		int v[2];
		for (int c = 0; c < 2; c++) {
			const float y = g[2 * i + c];
			v[c] = (int)(y >= 0.0f ? y + 0.5f : y - 0.5f);
			if (v[c] > 32767) v[c] = 32767; else if (v[c] < -32767) v[c] = -32767;
		}
		q[k] = (uint32_t)(uint16_t)v[0] | ((uint32_t)(uint16_t)v[1] << 16);
	}
}

static float *sym_grid(struct enb_pbch_live *s, int l, float *work)
{
	return s->cfg.fixed ? work : s->sym + 2 * s->cfg.nfft * l;
}

int enb_pbch_live_set_sfn(struct enb_pbch_live *s, int sfn)
{
	if (!s->sym || sfn < 0 || sfn > 1023) return -1;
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
	const float a = (float)M_SQRT1_2 * s->gain / (float)NREF *    /* the reference IDFT's 1/1024 and the gain */
			(s->cfg.fixed ? (float)(1 << ENB_PBCH_Q) : 1.0f);
	int si = 0;
	float band[2 * 72];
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
			float *x = band + 2 * (ks[p] - PBCH_K0);
			x[0] = d[0] - d[2];
			x[1] = d[1] + d[3];
			x = band + 2 * (ks[p + 1] - PBCH_K0);
			x[0] = d[0] + d[2];
			x[1] = -(d[1] - d[3]);
		}
		synth(s, l, band, 1.0f, sym_grid(s, l, s->sym));
	}
	s->sfn = sfn;
	return 0;
}

int enb_live_set(struct enb_pbch_live *s, int (*fill)(const void *ctx, int l, float *band), const void *ctx,
		 float *work)
{
	float band[2 * 72];
	if (!fill || (s->cfg.fixed && !work)) return -1;
	for (int l = 0; l < s->nsym; l++) {
		if (s->cfg.fixed && !s->symq[l]) continue;
		memset(band, 0, sizeof(band));
		fill(ctx, s->l0 + l, band);
		synth(s, l, band, s->gain / (float)NREF * (s->cfg.fixed ? (float)(1 << ENB_PBCH_Q) : 1.0f),
		      sym_grid(s, l, work));
	}
	s->sfn = 0;
	return 0;
}

/* Interpolate symbol l (0..nsym-1) at 40 MS/s outputs [ja, jb), times weight w (NULL = 1, else w[j - ja]), into acc
 * (acc[0] is output joff). Position in the symbol's N grid, in 1/125 sample: Q = c*j - 125*B*N/1024 (c = 48N/1024),
 * taken mod 125*N: the body is N-periodic, so the CP and the cross-fade tails are circular reads. */
static void interp(const struct enb_pbch_live *s, int l, int ja, int jb, const float *w, int wsign, float *acc,
		   int joff)
{
	const int n = s->cfg.nfft, T = s->cfg.taps, c = 48 * n / NREF;
	const float *x = s->sym + 2 * n * l;
	long Q = (long)c * ja - (long)PH * enb_live_body(s->l0 + l) * n / NREF;
	Q %= (long)PH * n;
	if (Q < 0) Q += (long)PH * n;
	int i0 = (int)(Q / PH), ph = (int)(Q % PH);
	const int t0 = -T / 2 + 1;
	for (int j = ja; j < jb; j++) {
		const float *k = s->kern + ph * T;
		float yr = 0.0f, yi = 0.0f;
		int idx = i0 + t0;
		if (idx < 0) idx += n;
		for (int t = 0; t < T; t++) {
			const float h = k[t];
			yr += h * x[2 * idx];
			yi += h * x[2 * idx + 1];
			if (++idx == n) idx = 0;
		}
		if (w) {
			const float ww = wsign ? 1.0f - w[j - ja] : w[j - ja];
			yr *= ww; yi *= ww;
		}
		acc[2 * (j - joff)] += yr;
		acc[2 * (j - joff) + 1] += yi;
		ph += c;
		while (ph >= PH) { ph -= PH; if (++i0 == n) i0 = 0; }
	}
}

void enb_pbch_live_add_f(const struct enb_pbch_live *s, int off, int len, float *acc)
{
	if (s->sfn < 0 || s->cfg.fixed) return;
	const int lo = off, hi = off + len;
	for (int l = 0; l < s->nsym; l++) {
		/* symbol l: rising fade at boundary l, flat, falling fade at boundary l+1 */
		const int r0 = s->xf_j0[l], r1 = r0 + ENB_PBCH_XF_N, f0 = s->xf_j0[l + 1], f1 = f0 + ENB_PBCH_XF_N;
		const int seg[3][2] = {{r0, r1}, {r1, f0}, {f0, f1}};
		for (int g = 0; g < 3; g++) {
			const int a = seg[g][0] > lo ? seg[g][0] : lo, b = seg[g][1] < hi ? seg[g][1] : hi;
			if (a >= b) continue;
			const float *w = g == 0 ? s->xf + l * ENB_PBCH_XF_N + (a - r0)
				       : g == 2 ? s->xf + (l + 1) * ENB_PBCH_XF_N + (a - f0) : NULL;
			interp(s, l, a, b, w, g == 2, acc, off);
		}
	}
}

/* --- fixed path (firmware) ------------------------------------------------------------------------------------ */

/* Q8 linear-interpolation weight of phase p: p/125. */
static inline int frac_q8(int p) { return (p * 256 + 62) / PH; }

struct lin {            /* a running read position in one symbol's time-ordered words */
	const uint32_t *x;  /* the word left of the position */
	int ph;             /* phase 0..124 (fraction ph/125 towards x[1]) */
};

static inline void lin_start(struct lin *r, const struct enb_pbch_live *s, int l, int j)
{
	const int n = s->cfg.nfft;
	const long Q = (long)(48 * n / NREF) * j - (long)PH * enb_live_body(s->l0 + l) * n / NREF - (long)PH * s->qb[l];
	r->x = s->symq[l] + Q / PH;
	r->ph = (int)(Q % PH);
}

/* The symbol at the read position, Q(ENB_PBCH_Q + 8), then step one 40 MS/s sample (c/125 of an N-grid sample). */
static inline __attribute__((always_inline)) void lin_next(struct lin *r, int c, const uint8_t *fq, int *yi, int *yq)
{
	const uint32_t w0 = r->x[0], w1 = r->x[1];
	const int ai = (int16_t)w0, aq = (int32_t)w0 >> 16, bi = (int16_t)w1, bq = (int32_t)w1 >> 16;
	const int f = fq[r->ph];
	*yi = (ai << 8) + f * (bi - ai);
	*yq = (aq << 8) + f * (bq - aq);
	int ph = r->ph + c;
	const int t = ph >= PH;
	r->ph = t ? ph - PH : ph;
	r->x += t;
}

static inline __attribute__((always_inline)) int clampi(int v, int sat)
{
	v = v < sat ? v : sat;
	return v > -sat ? v : -sat;
}

static inline __attribute__((always_inline)) void put(int words, uint32_t *dw, int16_t *iq, int k, int vi, int vq,
						       int sat)
{
	vi = clampi(vi, sat);
	vq = clampi(vq, sat);
	if (words) dw[k] = enb_pbch_live_word(vi, vq);
	else { iq[2 * k] = (int16_t)vi; iq[2 * k + 1] = (int16_t)vq; }
}

#define RND(y, sh) (((y) + (1 << ((sh) - 1))) >> (sh))

static inline __attribute__((always_inline)) void mix_core(int words, const struct enb_pbch_live *s, int off,
							    int len, const uint8_t *nib, const int16_t *lut, int sat,
							    uint32_t *dw, int16_t *iq)
{
	const int c = 48 * s->cfg.nfft / NREF, end = off + len;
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
				put(words, dw, iq, k0 + k, lut[v & 15], lut[v >> 4], sat);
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
					put(words, dw, iq, k0 + k, lut[v & 15] + ((oi + f * di) >> (ENB_PBCH_Q + 8)),
					    lut[v >> 4] + ((oq + f * dq) >> (ENB_PBCH_Q + 8)), sat);
					k++;
					ph += c;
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
					lin_next(&ra, c, fq, &ti, &tq);
					yi += (ti >> 8) * (16384 - w[k]);
					yq += (tq >> 8) * (16384 - w[k]);
				}
				if (in) {
					lin_next(&rb, c, fq, &ti, &tq);
					yi += (ti >> 8) * w[k];
					yq += (tq >> 8) * w[k];
				}
				put(words, dw, iq, k0 + k, lut[v & 15] + RND(yi, ENB_PBCH_Q + 14),
				    lut[v >> 4] + RND(yq, ENB_PBCH_Q + 14), sat);
			}
		}
		j += m;
	}
}

void enb_pbch_live_mix(const struct enb_pbch_live *s, int off, int len, const uint8_t *nib, const int16_t lut16[16],
		       int sat, uint32_t *dst)
{
	mix_core(1, s, off, len, nib, lut16, sat, dst, NULL);
}

void enb_pbch_live_mix_i16(const struct enb_pbch_live *s, int off, int len, const uint8_t *nib,
			   const int16_t lut16[16], int sat, int16_t *iq)
{
	mix_core(0, s, off, len, nib, lut16, sat, NULL, iq);
}
