/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* See enb_prach.h. Portable C.
 *
 * Front end: the 800 us window is mixed to DC and decimated 16 -> 1.28 MS/s by integrating 12.5 input samples per
 * output (a boxcar: nulls on the 1.28 MHz grid, 2.6 dB droop at the PRACH band edges, aliases ~6..15 dB down: some
 * noise folds in, a near preamble does not care). ~11 instructions an input word (one table complex multiply and
 * accumulate). Correlation in int16: the window block-scaled to Q15, esp-dsp's S3 sc16 FFT (each stage halves: DFT /
 * 1024), the root product X conj(Y) in PIE (enb_pie_cmulc, block-scaled again), the sc16 FFT, then the power
 * profile in float (C on the PC, with the same scaling). Heap: root spectra 4 KB a root, y 8 KB, c 8 KB. */
#include "enb_prach.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#include <math.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

#define NZC ENB_PRACH_NZC
#define NF  ENB_PRACH_NFFT
#define NIN (NF * 25 / 2)                /* 12800 input words: the 800 us window */
#ifdef ESP_PLATFORM
#define HOT __attribute__((section(".iram1.prach")))   /* the hot loops off the shared flash cache */
#else
#define HOT
#endif
#define XC_SCALE 16384.0                 /* int16 root spectra: |X(k)| = sqrt(839) -> 2^14 */
#define FS2 1280000.0
#define TAU 6.283185307179586

/* TS 36.211 table 5.7.2-4, even logical indices; each odd one is 839 minus the even one before it (as
 * components/modem/phy10/prach_gen.c, the UE's generator). */
static const uint16_t zc_roots[419] = {
	129, 140, 120, 210, 168, 84, 105, 93, 70, 60, 2, 1, 56, 112, 148, 80,
	42, 40, 35, 73, 146, 31, 28, 30, 27, 29, 24, 48, 68, 74, 178, 136,
	86, 78, 43, 39, 20, 21, 95, 202, 190, 181, 137, 125, 151, 217, 128, 142,
	122, 203, 118, 110, 89, 103, 61, 55, 15, 14, 12, 23, 34, 37, 46, 207,
	179, 145, 130, 223, 228, 227, 132, 133, 143, 135, 161, 201, 173, 106, 83, 91,
	66, 53, 10, 9, 7, 8, 16, 47, 64, 57, 104, 101, 108, 208, 184, 197,
	191, 121, 141, 149, 216, 218, 152, 144, 134, 138, 199, 162, 176, 119, 158, 164,
	174, 171, 170, 87, 169, 88, 107, 81, 82, 100, 98, 71, 59, 65, 50, 49,
	26, 17, 13, 6, 5, 33, 51, 75, 99, 96, 97, 166, 172, 175, 187, 163,
	185, 200, 114, 189, 115, 194, 195, 192, 182, 157, 156, 211, 154, 123, 139, 212,
	153, 213, 215, 150, 225, 224, 221, 220, 127, 147, 124, 193, 205, 206, 116, 160,
	186, 167, 79, 85, 77, 92, 58, 62, 69, 54, 36, 32, 25, 18, 11, 4,
	3, 19, 22, 41, 38, 44, 52, 45, 63, 67, 72, 76, 94, 102, 90, 109,
	165, 111, 209, 204, 117, 188, 159, 198, 113, 183, 180, 177, 196, 155, 214, 126,
	131, 219, 222, 226, 230, 232, 262, 252, 418, 416, 413, 411, 376, 395, 283, 285,
	379, 390, 363, 384, 388, 386, 361, 387, 360, 310, 354, 328, 315, 337, 349, 335,
	324, 323, 320, 334, 359, 295, 385, 292, 291, 381, 399, 380, 397, 369, 377, 410,
	407, 281, 414, 247, 277, 271, 272, 264, 259, 237, 239, 244, 243, 275, 278, 250,
	246, 417, 248, 394, 393, 370, 365, 300, 299, 364, 362, 298, 312, 313, 314, 353,
	352, 343, 327, 350, 326, 319, 332, 333, 348, 347, 322, 330, 338, 341, 340, 342,
	301, 366, 401, 371, 408, 375, 249, 269, 238, 234, 257, 273, 255, 254, 245, 251,
	412, 372, 282, 403, 396, 392, 391, 382, 389, 294, 297, 311, 344, 345, 318, 331,
	325, 321, 346, 339, 351, 306, 289, 400, 378, 374, 415, 270, 241, 231, 260, 268,
	276, 409, 398, 290, 304, 308, 358, 316, 293, 288, 284, 368, 253, 256, 263, 242,
	274, 402, 383, 357, 329, 317, 307, 286, 287, 266, 261, 236, 303, 356, 355, 405,
	404, 406, 235, 267, 302, 309, 265, 233, 367, 296, 336, 305, 373, 280, 279, 419,
	240, 258, 229,
};
/* N_cs of the unrestricted set, table 5.7.2-2. */
static const uint16_t ncs_unrestricted[16] = {0, 13, 15, 18, 22, 26, 32, 38, 46, 59, 76, 93, 119, 167, 279, 419};

/* Physical root u of logical root index `logical`. */
static unsigned phys_root(unsigned logical)
{
	logical %= 838U;
	return logical & 1U ? NZC - zc_roots[logical / 2] : zc_roots[logical / 2];
}

/* 1 / u mod 839 */
static unsigned inverse_of(unsigned u)
{
	unsigned n = 1;
	while (u * n % NZC != 1) n++;
	return n;
}

/* DFT_839(x_u) into out[2 * NF] on the FFT grid (bin (k - 419) mod 1024, the rest 0), the closed form of
 * prach_gen.c: X(k) = X(0) conj(x_u(k / u)). */
static void root_dft(unsigned u, int16_t *out)
{
	double x0r = 0.0, x0i = 0.0;
	const unsigned inverse = inverse_of(u);
	for (unsigned n = 0; n < NZC; n++) {
		const unsigned e = (unsigned)((uint64_t)u * (n * (n + 1) / 2) % NZC);
		x0r += cos(TAU * e / NZC);
		x0i -= sin(TAU * e / NZC);
	}
	for (unsigned k = 0; k < NZC; k++) {
		const unsigned m = inverse * k % NZC;
		const unsigned e = (unsigned)((uint64_t)u * (m * (m + 1) / 2) % NZC);
		/* conj(x_u(m)) = exp(+j 2 pi e / 839); X = X0 conj(x_u(m)). */
		const double cr = cos(TAU * e / NZC), ci = sin(TAU * e / NZC);
		const int b = (int)(k - NZC / 2) & (NF - 1);
		out[2 * b] = (int16_t)lround((x0r * cr - x0i * ci) * XC_SCALE / sqrt((double)NZC));
		out[2 * b + 1] = (int16_t)lround((x0r * ci + x0i * cr) * XC_SCALE / sqrt((double)NZC));
	}
}

void enb_prach_free(struct enb_prach *p)
{
	if (!p) return;
	free(p->xc);
	free(p->y);
	free(p->c);
	memset(p, 0, sizeof(*p));
}

int enb_prach_init(struct enb_prach *p, const struct enb_prach_cfg *cfg)
{
	memset(p, 0, sizeof(*p));
	if (!cfg || cfg->zcz > 15 || cfg->root > 837 || cfg->n_preambles < 1 ||
	    cfg->n_preambles > ENB_PRACH_MAX_PREAMBLES || cfg->nprb < 6 || cfg->prach_rb + 6 > cfg->nprb)
		return -1;
	p->cfg = *cfg;
	p->ncs = ncs_unrestricted[cfg->zcz];
	p->per_root = p->ncs ? NZC / p->ncs : 1U;
	p->nroots = (cfg->n_preambles + p->per_root - 1) / p->per_root;
	/* 36.211 5.7.3: PRACH subcarrier k at (k + phi + K (k0 + 1/2)) 1.25 kHz, phi 7, K 12, k0 = 12 n_RA - 6 N_RB. */
	const int k0 = 12 * (int)cfg->prach_rb - 6 * (int)cfg->nprb;
	p->fc_hz = (double)(7 + 12 * k0 + 6 + NZC / 2) * 1250.0 + cfg->lo_offset_hz;
	p->xc = aligned_alloc(16, sizeof(int16_t) * 2 * NF * p->nroots);
	p->y = aligned_alloc(16, sizeof(float) * 2 * NF);   /* the S3 kernel's 64-bit vector loads and stores */
	p->c = aligned_alloc(16, sizeof(float) * 2 * NF);
	if (!p->xc || !p->y || !p->c) {
		enb_prach_free(p);
		return -1;
	}
	memset(p->xc, 0, sizeof(int16_t) * 2 * NF * p->nroots);
	for (unsigned r = 0; r < p->nroots; r++) root_dft(phys_root(cfg->root + r), p->xc + 2 * NF * r);
	return 0;
}

double enb_prach_window_nominal_us(const struct enb_prach *p)
{
	return ENB_PRACH_CP_US - p->cfg.adv_us;
}


/* y[m] = sum of the mixed input words [s0 + 12.5 m, s0 + 12.5 (m + 1)) (the shared middle word of each pair of
 * outputs counts half to each); s0 = P0 - 6: the boxcar centroid (5.75 words in) lands on P0 + 12.5 m. Per pair of
 * outputs (25 words): integer products with T[i] = e^(j w i) (Q14), then the pair times e^(j w s), s its first
 * word, in float. */
#define RX_I(w) ((int32_t)((w) << 12) >> 22)
#define RX_Q(w) ((int32_t)((w) << 22) >> 22)
#define MAC(i) do { const uint32_t v_ = x[i]; const int32_t a_ = RX_I(v_), b_ = RX_Q(v_); \
	ar += a_ * tr[i] - b_ * ti[i]; ai += a_ * ti[i] + b_ * tr[i]; } while (0)
/* The mixer's taps for one pair of outputs, and the receiver's DC offset through each sum's taps (0..11, 12, 13..24)
 * to take out: left in, it is the window's largest line (0 Hz is outside the preamble's bins, 18 dB down), find's
 * int16 scales follow it, and what is left of the noise rounds to a peak at one lag (metric 40..60 from 14 LSB on).
 * Once a capture, so not with the hot loops: RAM for code is the tower's scarcest. */
static __attribute__((noinline)) void front_taps(const struct enb_prach *p, double w, int32_t tr[25], int32_t ti[25],
						 int32_t dr[3], int32_t di[3])
{
	for (int i = 0; i < 25; i++) {
		const float h = i == 12 ? 8192.0f : 16384.0f;
		tr[i] = (int32_t)lroundf(h * cosf((float)(w * i)));
		ti[i] = (int32_t)lroundf(h * sinf((float)(w * i)));
	}
	for (int j = 0, i = 0; j < 3; j++) {
		int64_t a = 0, b = 0;
		for (const int end = j == 0 ? 12 : j == 1 ? 13 : 25; i < end; i++) a += tr[i], b += ti[i];
		dr[j] = (int32_t)((p->dc_i * a - p->dc_q * b) / 16);
		di[j] = (int32_t)((p->dc_i * b + p->dc_q * a) / 16);
	}
}

static void front(struct enb_prach *p, const uint32_t *words, long s0)
{
	const double w = -TAU * (p->fc_hz + p->cfg.cfo_hz) / ENB_PRACH_RX_HZ;
	int32_t tr[25], ti[25], dr[3], di[3];
	front_taps(p, w, tr, ti, dr, di);
	const double step = fmod(w * 25.0, TAU);
	const float sr = cosf((float)step), si = sinf((float)step);
	float c = 1.0f, d = 0.0f;
	for (int m = 0; m < NF; m += 2) {
		if ((m & 63) == 0) {   /* the pair phasor e^(j w s), exact every 32 pairs (the recursion drifts) */
			const float ph = (float)fmod(w * (double)(s0 + 25L * (m / 2)), TAU);
			c = cosf(ph);
			d = sinf(ph);
		}
		const uint32_t *x = words + s0 + 25L * (m / 2);
		int32_t ar = -dr[0], ai = -di[0];
		for (int i = 0; i < 12; i++) MAC(i);
		const int32_t r0 = ar, i0 = ai;
		ar = -dr[1], ai = -di[1];
		MAC(12);                                 /* the middle word, half weight, to both outputs */
		const float a0 = (float)(r0 + ar), b0 = (float)(i0 + ai);
		ar -= dr[2], ai -= di[2];
		for (int i = 13; i < 25; i++) MAC(i);
		const float a1 = (float)ar, b1 = (float)ai;
		p->y[2 * m] = a0 * c - b0 * d;
		p->y[2 * m + 1] = a0 * d + b0 * c;
		p->y[2 * m + 2] = a1 * c - b1 * d;
		p->y[2 * m + 3] = a1 * d + b1 * c;
		const float nc = c * sr - d * si;
		d = c * si + d * sr;
		c = nc;
	}
}

#ifdef ESP_PLATFORM
/* esp-dsp's S3 radix-4 kernel (twiddles e^(j 2 pi i / 1024), i < 768, from lte_phy's table into RAM: a flash table
 * misses the cache on every stride), then the base-4 digit reversal. Forward, unnormalized, in place. */
/* cmulc: z = x conj(y) >> sar,
 * nvec vectors of 4 complex (the shift keeps it in range). */
#include "w16_1024.h"
#include "enb_pie.h"
extern int dsps_fft2r_sc16_aes3_(int16_t *data, int n, int16_t *w);
const uint8_t dsps_fft2r_sc16_initialized = 1;   /* the two symbols the kernel references */
__attribute__((visibility("hidden"))) int dsp_is_power_of_two(int x) { return x > 0 && (x & (x - 1)) == 0; }
HOT void enb_fft1024(int16_t *d)
{
	static const uint8_t rev5[32] = {0, 16, 8, 24, 4, 20, 12, 28, 2, 18, 10, 26, 6, 22, 14, 30,
					 1, 17, 9, 25, 5, 21, 13, 29, 3, 19, 11, 27, 7, 23, 15, 31};
	(void)dsps_fft2r_sc16_aes3_(d, NF, w16_1024_table);
	typedef uint32_t pair __attribute__((may_alias));
	pair *w = (pair *)d;   /* bit reversal: swap the pairs of the opposite 5-bit halves (as lte_phy's) */
	for (unsigned row = 1; row < 32; row++)
		for (unsigned i = 0; i < row; i++) {
			pair *u = w + row * 32 + rev5[i], *v = w + i * 32 + rev5[row];
			const uint32_t t = *u;
			*u = *v;
			*v = t;
		}
}
#define cmulc enb_pie_cmulc
#else
void enb_fft1024(int16_t *d)
{
	float x[2 * NF];
	for (int i = 0; i < 2 * NF; i++) x[i] = d[i];
	for (int i = 1, j = 0; i < NF; i++) {
		int bit = NF >> 1;
		for (; j & bit; bit >>= 1) j ^= bit;
		j ^= bit;
		if (i < j) {
			float t = x[2 * i]; x[2 * i] = x[2 * j]; x[2 * j] = t;
			t = x[2 * i + 1]; x[2 * i + 1] = x[2 * j + 1]; x[2 * j + 1] = t;
		}
	}
	for (int len = 2; len <= NF; len <<= 1) {
		const double wr = cos(TAU / len), wi = -sin(TAU / len);
		for (int i = 0; i < NF; i += len) {
			double cr = 1.0, ci = 0.0;
			for (int k = 0; k < len / 2; k++) {
				float *a = x + 2 * (i + k), *b = a + len;
				const float vr = (float)(b[0] * cr - b[1] * ci), vi = (float)(b[0] * ci + b[1] * cr);
				b[0] = a[0] - vr; b[1] = a[1] - vi;
				a[0] += vr; a[1] += vi;
				const double ncr = cr * wr - ci * wi;
				ci = cr * wi + ci * wr;
				cr = ncr;
			}
		}
	}
	for (int i = 0; i < 2 * NF; i++) d[i] = (int16_t)lrintf(x[i] / NF);
}
static void cmulc(int16_t *z, const int16_t *x, const int16_t *y, unsigned nvec, unsigned sar)
{
	for (unsigned i = 0; i < 8 * nvec; i += 2) {
		const long xr = x[i], xi = x[i + 1], yr = y[i], yi = y[i + 1];
		z[i] = (int16_t)((xr * yr + xi * yi) >> sar);
		z[i + 1] = (int16_t)((xi * yr - xr * yi) >> sar);
	}
}
#endif

/* Block-scale the front end's float window to int16, largest component 2^14, in place (y's first half). */
static void to_q15(float *y)
{
	float lo = 0.0f, hi = 0.0f;
	for (int i = 0; i < 2 * NF; i++) {
		lo = y[i] < lo ? y[i] : lo;
		hi = y[i] > hi ? y[i] : hi;
	}
	const float g = 16384.0f / (hi > -lo ? hi : -lo > 0.0f ? -lo : 1.0f);
	int16_t *q = (int16_t *)y;   /* q[i] lies at or before y[i]: written after it is read */
	for (int i = 0; i < 2 * NF; i++) q[i] = (int16_t)(y[i] * g);
}

/* Noise floor of a power profile: the mean of the samples below 4x the mean (the peaks out), / 0.925 (that cut
 * mean of an exponential). */
static float floor_of(const float *pdp)
{
	float m = 0.0f, t = 0.0f;
	for (int i = 0; i < NF; i++) m += pdp[i];
	m *= 4.0f / NF;
	int n = 0;
	for (int i = 0; i < NF; i++)
		if (pdp[i] < m) { t += pdp[i]; n++; }
	return n ? t / (float)n / 0.925f : 1e-30f;
}

/* Window of preamble v on the 1024 grid: [lo, hi) before wrapping. */
static void window_of(const struct enb_prach *p, unsigned v, double o_g, double *lo, double *hi)
{
	const double scale = (double)NF / NZC;
	const unsigned cv = (v % p->per_root) * p->ncs;
	*lo = o_g - cv * scale;
	*hi = *lo + (p->ncs ? p->ncs : NZC) * scale;
}

/* The largest pdp sample of v's window (grid index into *m), as a raw power. */
static float window_peak(const struct enb_prach *p, const float *pdp, unsigned v, double o_g, int *mpeak)
{
	double lo, hi;
	window_of(p, v, o_g, &lo, &hi);
	float best = -1.0f;
	for (long m = (long)ceil(lo); m < (long)ceil(hi); m++) {
		const int i = (int)(m & (NF - 1));
		if (pdp[i] > best) {
			best = pdp[i];
			*mpeak = i;
		}
	}
	return best;
}

static double o_grid(const struct enb_prach *p)
{
	/* Lag window start: tau = d + offset + CP - w, d >= -adv (the hardware offset moves the windows too, else an
	 * uncalibrated offset outside -adv..21 us reports the neighbouring RAPID). */
	return (ENB_PRACH_CP_US - p->window_us - p->cfg.adv_us + p->cfg.delay_offset_us) * FS2 * 1e-6;
}

static bool in_window(const struct enb_prach *p, unsigned v, double o_g, int m)
{
	double lo, hi;
	window_of(p, v, o_g, &lo, &hi);
	const long first = (long)ceil(lo);
	return ((m - first) & (NF - 1)) < (long)ceil(hi) - first;
}

/* A peak on v's window edge that is the main-lobe skirt or first sinc sidelobe (-13 dB) of a preamble in the
 * neighbouring window (the adjacent cyclic shift): a larger sample within GHOST_SPAN of m, outside v's window. */
#define GHOST_SPAN 3
static bool neighbour_ghost(const struct enb_prach *p, const float *pdp, unsigned v, double o_g, int m, float peak)
{
	for (int k = -GHOST_SPAN; k <= GHOST_SPAN; k++)
		if (pdp[(m + k) & (NF - 1)] > peak && !in_window(p, v, o_g, m + k)) return true;
	return false;
}

/* A CFO f moves a share |f| / 1250 Hz of the amplitude to an image 1 / u lags on (f > 0) or back, on the 1024 grid: for
 * roots 128 and 129 three RAPIDs and 2.86 us away. */
static int image_lag(unsigned u)
{
	const int n = (int)inverse_of(u);
	return (int)lround((n > NZC / 2 ? n - NZC : n) * (double)NF / NZC);
}

static bool apart(int a, int b, int g)   /* b = a + g on the grid, +-2 */
{
	return ((b - a - g + 2) & (NF - 1)) <= 4;
}

/* The power of the lobe at grid index m: between two samples a peak loses up to 2 dB, their sum does not. */
static float lobe(const float *pdp, int m)
{
	return pdp[(m - 1) & (NF - 1)] + pdp[m & (NF - 1)] + pdp[(m + 1) & (NF - 1)];
}

float enb_prach_metric(const struct enb_prach *p, unsigned rapid)
{
	return rapid < p->cfg.n_preambles ? p->metric[rapid] : -1.0f;
}

HOT int enb_prach_front(struct enb_prach *p, const uint32_t *words, int n, double sf_start, double window_us)
{
	if (window_us <= 0.0) window_us = enb_prach_window_nominal_us(p);
	const long P0 = lround(sf_start + window_us * ENB_PRACH_RX_HZ * 1e-6);   /* integer window start word */
	if (P0 - 6 < 0 || P0 - 6 + NIN > (long)n) return -1;
	p->window_us = ((double)P0 - sf_start) / (ENB_PRACH_RX_HZ * 1e-6);
	front(p, words, P0 - 6);
	return 0;
}

int enb_prach_find(struct enb_prach *p, struct enb_prach_det *det, int max)
{
	const double o_g = o_grid(p);
	float strongest = 0.0f, power[ENB_PRACH_MAX_PREAMBLES];   /* of the detections, by RAPID */
	int found = 0;

	int16_t *y = (int16_t *)p->y, *cq = (int16_t *)p->c;
	float *pdp = p->c + NF;   /* c's second half */
	to_q15(p->y);
	enb_fft1024(y);
	/* The product's shift: X is Q14, so Y's largest component below 2^b gives below 2^13 after >> (b + 1). */
	unsigned ym = 1;
	for (int i = 0; i < 2 * NF; i++) ym |= (unsigned)abs(y[i]);
	const unsigned sar = 33U - (unsigned)__builtin_clz(ym);
	for (unsigned r = 0; r < p->nroots; r++) {
		/* The power delay profile of root r: |IDFT(Y conj(X))|^2 = |DFT(X conj(Y))|^2. */
		cmulc(cq, p->xc + 2 * NF * r, y, NF / 4, sar);
		enb_fft1024(cq);
		for (int k = 0; k < NF; k++) pdp[k] = (float)cq[2 * k] * cq[2 * k] + (float)cq[2 * k + 1] * cq[2 * k + 1];
		/* Floor over the whole profile (the other root's flat cross-correlation counts as noise: a strong
		 * preamble would else raise ghosts). */
		float noise = floor_of(pdp);
		if (noise <= 0.0f) noise = 1e-30f;
		/* All shifts of the root, also those no preamble of the cell uses: a CFO beyond +-625 Hz puts most of the
		 * power there. */
		const unsigned v0 = r * p->per_root, v1 = v0 + p->per_root < ENB_PRACH_MAX_PREAMBLES ? v0 + p->per_root : ENB_PRACH_MAX_PREAMBLES;
		const int g = image_lag(phys_root(p->cfg.root + r));
		float raw[ENB_PRACH_MAX_PREAMBLES] = {0.0f};
		int16_t at_m[ENB_PRACH_MAX_PREAMBLES];
		for (unsigned v = v0; v < v1; v++) {
			int m = 0;
			const float peak = window_peak(p, pdp, v, o_g, &m);
			p->metric[v] = peak / noise;
			at_m[v] = (int16_t)m;
			if (p->metric[v] >= p->cfg.threshold && !neighbour_ghost(p, pdp, v, o_g, m, peak)) raw[v] = lobe(pdp, m);
		}
		for (unsigned v = v0; v < v1; v++) {
			bool image = raw[v] == 0.0f;   /* nothing, or the weaker peak of a pair */
			for (unsigned w = v0; w < v1; w++)
				image |= raw[w] > raw[v] && (apart(at_m[v], at_m[w], g) || apart(at_m[w], at_m[v], g));
			if (image) continue;
			int m = at_m[v], t = (int)v;
			const float up = sqrtf(lobe(pdp, m + g)), dn = sqrtf(lobe(pdp, m - g)), im = up > dn ? up : -dn;
			float f = 1250.0f * im / (sqrtf(raw[v]) + fabsf(im));
			if (v >= p->cfg.n_preambles) {   /* the image of a preamble of the cell? */
				t = -1;
				for (int sign = -1; sign <= 1; sign += 2)
					for (unsigned w = v0; w < p->cfg.n_preambles && t < 0; w++)
						if (in_window(p, w, o_g, at_m[v] - sign * g)) {
							t = (int)w;
							m = (at_m[v] - sign * g) & (NF - 1);
							f += 1250.0f * (float)sign;
						}
				if (t < 0) continue;
			}
			if (raw[v] > strongest) strongest = raw[v];
			/* Parabolic refinement on the three samples around the peak. */
			const int i = at_m[v];
			const float a = pdp[(i + NF - 1) % NF], b = pdp[i], c = pdp[(i + 1) % NF];
			const float den = a - 2.0f * b + c;
			double frac = den < 0.0f ? 0.5 * (a - c) / den : 0.0;
			if (frac > 0.5) frac = 0.5;
			if (frac < -0.5) frac = -0.5;
			/* tau_g = o_g + ((m + Cv_g - o_g) mod NF) */
			const double cv_g = (double)(((unsigned)t % p->per_root) * p->ncs) * NF / NZC;
			double rel = fmod(m + cv_g - o_g, (double)NF);
			if (rel < 0.0) rel += NF;
			const double tau_us = (o_g + rel + frac) / FS2 * 1e6;
			const double d = tau_us - ENB_PRACH_CP_US + p->window_us - p->cfg.delay_offset_us;
			long ta = lround(d / ENB_PRACH_TA_US);
			ta = ta < 0 ? 0 : ta > 1282 ? 1282 : ta;
			power[t] = raw[v];
			const struct enb_prach_det e = {.rapid = (unsigned)t, .delay_us = d, .ta = (unsigned)ta,
							.metric = p->metric[v], .cfo_hz = f};
			/* insert by descending metric */
			int at = found < max ? found : max;
			while (at > 0 && det[at - 1].metric < e.metric) {
				if (at < max) det[at] = det[at - 1];
				at--;
			}
			if (at < max) det[at] = e;
			if (found < max) found++;
		}
	}
	/* Within rel_db of the strongest: a peak between two lags leaves sinc sidelobes in the neighbouring windows. */
	const float floor_rel = strongest * powf(10.0f, -p->cfg.rel_db / 10.0f);
	int kept = 0;
	for (int i = 0; i < found; i++)
		if (power[det[i].rapid] >= floor_rel) det[kept++] = det[i];
	return kept;
}

int enb_prach_detect(struct enb_prach *p, const uint32_t *words, int n, double sf_start, double window_us,
		     struct enb_prach_det *det, int max)
{
	return enb_prach_front(p, words, n, sf_start, window_us) != 0 ? -1 : enb_prach_find(p, det, max);
}
