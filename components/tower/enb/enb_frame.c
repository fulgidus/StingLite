/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* See enb_frame.h. One 1 ms LTE FDD downlink subframe -> int16 I/Q at 40 MS/s.
 *
 * Chain: build the 1024-bin frequency grid per OFDM symbol (PSS/SSS on the 62 centre subcarriers) ->
 * 1024-pt IDFT + cyclic prefix -> 15360 samples at 15.36 MS/s -> windowed-sinc resample 48:125 to 40000
 * samples at 40 MS/s -> scale to the 10-bit DAC. The subframe is treated as periodic, so the resampler
 * wraps around and a looped subframe stays seamless (its edges are silence). */

#include "enb_frame.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* --- 3GPP sync references (match the cell_scan detector) --------------------------------------- */

static const int pss_roots[3] = {25, 29, 34};

float enb_sync_tone_hz(int k) { return (k < 31 ? k - 31 : k - 30) * 15000.0f; }

void enb_pss_value(int nid2, int k, float *re, float *im)
{
	const int u = pss_roots[nid2], e = k < 31 ? k * (k + 1) : (k + 1) * (k + 2);
	const double a = -M_PI * (double)((u * e) % 126) / 63.0;
	*re = (float)cos(a);
	*im = (float)sin(a);
}

/* m-sequences s~, c~, z~ with x(0..4) = 0 0 0 0 1, as +-1. */
static void sss_msequences(int8_t s[31], int8_t c[31], int8_t z[31])
{
	int8_t xs[31] = {0, 0, 0, 0, 1}, xc[31] = {0, 0, 0, 0, 1}, xz[31] = {0, 0, 0, 0, 1};
	for (int i = 0; i < 26; i++) {
		xs[i + 5] = (xs[i + 2] + xs[i]) & 1;
		xc[i + 5] = (xc[i + 3] + xc[i]) & 1;
		xz[i + 5] = (xz[i + 4] + xz[i + 2] + xz[i + 1] + xz[i]) & 1;
	}
	for (int i = 0; i < 31; i++) {
		s[i] = (int8_t)(1 - 2 * xs[i]);
		c[i] = (int8_t)(1 - 2 * xc[i]);
		z[i] = (int8_t)(1 - 2 * xz[i]);
	}
}

void enb_sss_values(int nid1, int nid2, int sf, int8_t d[62])
{
	int8_t s[31], c[31], z[31];
	sss_msequences(s, c, z);
	const int q1 = nid1 / 30, q = (nid1 + q1 * (q1 + 1) / 2) / 30, m = nid1 + q * (q + 1) / 2;
	const int m0 = m % 31, m1 = (m0 + m / 31 + 1) % 31;
	for (int n = 0; n < 31; n++) {
		const int s0 = s[(n + m0) % 31], s1 = s[(n + m1) % 31];
		const int c0 = c[(n + nid2) % 31], c1 = c[(n + nid2 + 3) % 31];
		const int z0 = z[(n + m0 % 8) % 31], z1 = z[(n + m1 % 8) % 31];
		d[2 * n] = (int8_t)((sf ? s1 : s0) * c0);
		d[2 * n + 1] = (int8_t)(sf ? s0 * c1 * z1 : s1 * c1 * z0);
	}
}

/* --- small portable complex FFT (iterative radix-2), used for the IDFT ------------------------- */

static void fft_radix2(float *re, float *im, int n, int inverse)
{
	for (int i = 1, j = 0; i < n; i++) {   /* bit reversal */
		int bit = n >> 1;
		for (; j & bit; bit >>= 1) j ^= bit;
		j ^= bit;
		if (i < j) {
			float tr = re[i]; re[i] = re[j]; re[j] = tr;
			float ti = im[i]; im[i] = im[j]; im[j] = ti;
		}
	}
	for (int len = 2; len <= n; len <<= 1) {
		const double ang = (inverse ? 2.0 : -2.0) * M_PI / len;   /* twiddle step in double, applied as float */
		const float wr = (float)cos(ang), wi = (float)sin(ang);
		for (int i = 0; i < n; i += len) {
			float cr = 1.0f, ci = 0.0f;
			for (int k = 0; k < len / 2; k++) {
				const int a = i + k, b = i + k + len / 2;
				const float ur = re[a], ui = im[a];
				const float vr = re[b] * cr - im[b] * ci, vi = re[b] * ci + im[b] * cr;
				re[a] = ur + vr; im[a] = ui + vi;
				re[b] = ur - vr; im[b] = ui - vi;
				const float ncr = cr * wr - ci * wi, nci = cr * wi + ci * wr;
				cr = ncr; ci = nci;
			}
		}
	}
}

/* --- frame build ------------------------------------------------------------------------------- */

/* Windowed-sinc resampler 48:125 (15.36 -> 40 MS/s). The subframe is periodic (index wraps mod ENB_SF_IN). */
#define ENB_TAPS 16
#define ENB_RATIO ((double)ENB_FS_IN / (double)ENB_FS_OUT)   /* 0.384 input samples per output sample */

/* ENB_FS_IN:ENB_FS_OUT reduces to 48:125 exactly (gcd 320000), so output sample j sits at input position
 * 48*j/125: integer part i0 = (48*j)/125, fractional phase p = (48*j) mod 125 -- one of ENB_PHASES=125 values.
 * Each phase has a fixed set of windowed-sinc taps over the same [-ENB_TAPS+1, ENB_TAPS] neighbourhood, so the
 * taps are precomputed once into a float table and the hot loop becomes a plain multiply-accumulate (no trig). */
#define ENB_DECIM  48
#define ENB_PHASES 125

/* 16 KB, only needed while windows are built: heap, released by enb_frame_release() so the RAM goes back to the
 * running cell (a plain S3's internal DRAM is tight and fragmented). */
/* The windowed sinc is even, so phase p at tap t equals phase ENB_PHASES - p at tap 1 - t: only phases
 * 0..ENB_PHASES/2 are stored (8 KB instead of 16 KB, the build's heap peak), the rest read mirrored. */
#define ENB_PHASES_STORED (ENB_PHASES / 2 + 1)
static float (*enb_taps)[2 * ENB_TAPS];

/* Build the polyphase tap table once. Same Hann-windowed sinc as the original per-sample code, evaluated in
 * double, then stored float for the single-precision S3 FPU (no double FPU). */
int enb_frame_prepare(void)
{
	if (enb_taps) return 0;
	enb_taps = malloc(sizeof(float) * ENB_PHASES_STORED * 2 * ENB_TAPS);
	if (!enb_taps) return -1;
	for (int p = 0; p < ENB_PHASES_STORED; p++) {
		const double frac = (double)p / (double)ENB_PHASES;
		for (int t = -ENB_TAPS + 1; t <= ENB_TAPS; t++) {
			const double x = frac - (double)t;
			double h;
			if (fabs(x) < 1e-9) h = 1.0;
			else {
				const double win = 0.5 * (1.0 + cos(M_PI * x / ENB_TAPS));   /* Hann window */
				h = win * sin(M_PI * x) / (M_PI * x);
			}
			enb_taps[p][t + ENB_TAPS - 1] = (float)h;
		}
	}
	return 0;
}

void enb_frame_release(void)
{
	free(enb_taps);
	enb_taps = NULL;
}

/* A window of the 15.36 MS/s subframe: absolute input sample s (mod ENB_SF_IN) lives at buf[(s - lo) mod SF]
 * when that offset is < len. Lets the S3 keep only the samples a window of output needs. */
struct in_window {
	float *buf;   /* interleaved I,Q */
	long lo, len;
};

static inline long win_index(const struct in_window *w, long s)
{
	const long k = ((s - w->lo) % ENB_SF_IN + ENB_SF_IN) % ENB_SF_IN;
	return k < w->len ? k : -1;
}

static void resample_one(const struct in_window *w, long j, float *ar, float *ai)
{
	const long num = (long)ENB_DECIM * j;                 /* j >= 0, so num >= 0 */
	const long i0 = num / ENB_PHASES;                     /* floor(48*j / 125) */
	const int ph = (int)(num % ENB_PHASES);               /* fractional phase */
	/* row[step * (t + ENB_TAPS - 1)] = tap t of phase ph (mirrored row for the upper phases) */
	const float *row = ph < ENB_PHASES_STORED ? enb_taps[ph] : enb_taps[ENB_PHASES - ph] + 2 * ENB_TAPS - 1;
	const int step = ph < ENB_PHASES_STORED ? 1 : -1;
	float sr = 0.0f, si = 0.0f;
	for (int t = -ENB_TAPS + 1; t <= ENB_TAPS; t++) {
		const long ii = i0 + t;
		const long k = win_index(w, ii);
		if (k < 0) continue;
		const float h = row[step * (t + ENB_TAPS - 1)];
		sr += h * w->buf[2 * k];
		si += h * w->buf[2 * k + 1];
	}
	*ar = sr; *ai = si;
}

int enb_build_window_cb(const struct enb_cell *cell, int which_sf, int j0, int n,
			enb_grid_fn fn, void *ctx, float mult, float *peakmag_out, int16_t *out)
{
	if (!cell || !fn || cell->pci < 0 || cell->pci > 503 || cell->peak <= 0 ||
	    cell->peak > 511 || which_sf < 0 || which_sf > 9 || j0 < 0 || n <= 0 || j0 + n > ENB_SF_OUT)
		return -1;

	/* input samples the output window [j0, j0+n) touches, taps included */
	struct in_window w;
	w.lo = (long)floor(j0 * ENB_RATIO) - ENB_TAPS;
	w.len = (long)ceil((j0 + n) * ENB_RATIO) + ENB_TAPS + 1 - w.lo;
	if (w.len > ENB_SF_IN) w.len = ENB_SF_IN;
	w.buf = (float *)calloc((size_t)(2 * w.len), sizeof(float));
	float *gr = (float *)malloc(sizeof(float) * ENB_FFT);
	float *gi = (float *)malloc(sizeof(float) * ENB_FFT);
	if (!w.buf || !gr || !gi) { free(w.buf); free(gr); free(gi); return -1; }

	/* FDD normal CP: symbols 0..13 of the subframe. The provider fills each symbol's grid; symbols it
	 * leaves empty (returns 0) are skipped, so only occupied symbols cost an IDFT. */
	long pos = 0;   /* absolute sample index at 15.36 MS/s */
	for (int l = 0; l < ENB_SYM_SLOT * ENB_SLOTS_SF; l++) {
		const int sym = l % ENB_SYM_SLOT;
		const int cp = (sym == 0) ? ENB_CP0 : ENB_CP1, len = cp + ENB_FFT;
		memset(gr, 0, sizeof(float) * ENB_FFT);
		memset(gi, 0, sizeof(float) * ENB_FFT);
		if (fn(ctx, l, gr, gi)) {
			fft_radix2(gr, gi, ENB_FFT, 1);             /* IDFT: time = IFFT(grid) */
			for (int t = 0; t < len; t++) {
				const int s = (t < cp) ? ENB_FFT - cp + t : t - cp;   /* CP, then body */
				const long k = win_index(&w, pos + t);
				if (k < 0) continue;
				w.buf[2 * k]     = gr[s] / ENB_FFT;
				w.buf[2 * k + 1] = gi[s] / ENB_FFT;
			}
		}
		pos += len;
	}
	free(gr); free(gi);

	/* resample. Pass 1 finds the window's peak magnitude (reported for a shared gain across chunks). If out
	 * is NULL this is a measure-only call. Pass 2 quantises with gain `mult` (or cell->peak/peak when mult<=0).
	 * The hot loop is pure float multiply-accumulate against the polyphase table (no per-sample trig). */
	if (enb_frame_prepare() != 0) { free(w.buf); return -1; }
	float peakmag2 = 1e-18f;   /* squared magnitude; one sqrtf after the loop */
	for (int j = 0; j < n; j++) {
		float ar, ai;
		resample_one(&w, j0 + j, &ar, &ai);
		const float m2 = ar * ar + ai * ai;
		if (m2 > peakmag2) peakmag2 = m2;
	}
	if (peakmag_out) *peakmag_out = sqrtf(peakmag2);
	if (!out) { free(w.buf); return 0; }

	const float g = (mult > 0.0f) ? mult : (float)cell->peak / sqrtf(peakmag2);
	for (int j = 0; j < n; j++) {
		float ar, ai;
		resample_one(&w, j0 + j, &ar, &ai);
		long qi = lroundf(ar * g), qq = lroundf(ai * g);
		if (qi > 511) qi = 511; else if (qi < -512) qi = -512;
		if (qq > 511) qq = 511; else if (qq < -512) qq = -512;
		out[2 * j] = (int16_t)qi;
		out[2 * j + 1] = (int16_t)qq;
	}
	free(w.buf);
	return 0;
}
