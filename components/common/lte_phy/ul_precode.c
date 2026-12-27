/* SPDX-License-Identifier: AGPL-3.0-or-later */
/*
 * PUSCH transform precoder (36.211 5.3.3): M-point DFT / sqrt(M), M = 12..96, as an iterative Stockham FFT
 * (radix 4/3/2/5, float re/im). Reentrant (768-byte stack buffer).
 */
#include <math.h>

#include "esp_attr.h"
#include "lte_phy_internal.h"

/* e^(-2 pi i k / M), re and im, worked out by the compiler: a block for each M, at ul_precode_tw_off[M / 12]. */
#define TURN(k, m) (float)__builtin_cos(-2 * M_PI * (k) / (m)), (float)__builtin_sin(-2 * M_PI * (k) / (m))
#define TURNS_4(k, m) TURN(k, m), TURN((k) + 1, m), TURN((k) + 2, m), TURN((k) + 3, m)
#define TURNS_12(k, m) TURNS_4(k, m), TURNS_4((k) + 4, m), TURNS_4((k) + 8, m)
#define TURNS_24(k, m) TURNS_12(k, m), TURNS_12((k) + 12, m)
static const unsigned short ul_precode_tw_off[9] = {0, 0, 12, 36, 72, 120, 180, 0, 252};
static const DRAM_ATTR float ul_precode_tw[2 * 348] = {
	TURNS_12(0, 12),
	TURNS_24(0, 24),
	TURNS_24(0, 36), TURNS_12(24, 36),
	TURNS_24(0, 48), TURNS_24(24, 48),
	TURNS_24(0, 60), TURNS_24(24, 60), TURNS_12(48, 60),
	TURNS_24(0, 72), TURNS_24(24, 72), TURNS_24(48, 72),
	TURNS_24(0, 96), TURNS_24(24, 96), TURNS_24(48, 96), TURNS_24(72, 96),
};

#define UL_PRECODE_MAX 96
/* In IRAM like the renderer: no flash cache misses in flight. */
#define ULP_FAST __attribute__((section(".iram1.ul_precode")))

/* Radices in the order the stages use them; 0 when m is not 12 * (2^a 3^b 5^c) <= 96. */
static int plan(int m, uint8_t radix[8])
{
	int k = 0;

	if (m < 1 || m > UL_PRECODE_MAX) return 0;
	while (m % 4 == 0) { radix[k++] = 4; m /= 4; }
	while (m % 2 == 0) { radix[k++] = 2; m /= 2; }
	while (m % 3 == 0) { radix[k++] = 3; m /= 3; }
	while (m % 5 == 0) { radix[k++] = 5; m /= 5; }
	return m == 1 ? k : 0;
}

/* y = twiddle(index) * (re, im) */
#define TWID(idx, re, im, yr, yi) do { const float *w_ = tw + 2 * (idx); \
	(yr) = (re) * w_[0] - (im) * w_[1]; (yi) = (re) * w_[1] + (im) * w_[0]; } while (0)

ULP_FAST static void stage4(const float *tw, const float *x, float *y, int n, int s)
{
	const int m = n / 4;
	for (int j = 0; j < m; j++) {
		for (int q = 0; q < s; q++) {
			const float *a0 = x + 2 * (q + s * j), *a1 = x + 2 * (q + s * (j + m));
			const float *a2 = x + 2 * (q + s * (j + 2 * m)), *a3 = x + 2 * (q + s * (j + 3 * m));
			const float s02r = a0[0] + a2[0], s02i = a0[1] + a2[1], d02r = a0[0] - a2[0], d02i = a0[1] - a2[1];
			const float s13r = a1[0] + a3[0], s13i = a1[1] + a3[1], d13r = a1[0] - a3[0], d13i = a1[1] - a3[1];
			float *o = y + 2 * (q + s * 4 * j);
			/* r = 0..3: s02 + s13, d02 - i d13, s02 - s13, d02 + i d13 */
			o[0] = s02r + s13r;
			o[1] = s02i + s13i;
			if (j == 0) {
				o[2 * s] = d02r + d13i;
				o[2 * s + 1] = d02i - d13r;
				o[4 * s] = s02r - s13r;
				o[4 * s + 1] = s02i - s13i;
				o[6 * s] = d02r - d13i;
				o[6 * s + 1] = d02i + d13r;
			} else {
				const int e = j * s;
				TWID(e, d02r + d13i, d02i - d13r, o[2 * s], o[2 * s + 1]);
				TWID(2 * e, s02r - s13r, s02i - s13i, o[4 * s], o[4 * s + 1]);
				TWID(3 * e, d02r - d13i, d02i + d13r, o[6 * s], o[6 * s + 1]);
			}
		}
	}
}

ULP_FAST static void stage2(const float *tw, const float *x, float *y, int n, int s)
{
	const int m = n / 2;
	for (int j = 0; j < m; j++) {
		for (int q = 0; q < s; q++) {
			const float *a0 = x + 2 * (q + s * j), *a1 = x + 2 * (q + s * (j + m));
			float *o = y + 2 * (q + s * 2 * j);
			o[0] = a0[0] + a1[0];
			o[1] = a0[1] + a1[1];
			TWID(j * s, a0[0] - a1[0], a0[1] - a1[1], o[2 * s], o[2 * s + 1]);
		}
	}
}

ULP_FAST static void stage3(const float *tw, const float *x, float *y, int n, int s)
{
	const float h = 0.86602540378443865f;	/* sin(2 pi / 3) */
	const int m = n / 3;
	for (int j = 0; j < m; j++) {
		for (int q = 0; q < s; q++) {
			const float *a0 = x + 2 * (q + s * j), *a1 = x + 2 * (q + s * (j + m));
			const float *a2 = x + 2 * (q + s * (j + 2 * m));
			const float tr = a1[0] + a2[0], ti = a1[1] + a2[1];
			const float cr = a0[0] - 0.5f * tr, ci = a0[1] - 0.5f * ti;
			const float dr = h * (a1[0] - a2[0]), di = h * (a1[1] - a2[1]);
			float *o = y + 2 * (q + s * 3 * j);
			/* r = 1: c - i d, r = 2: c + i d */
			o[0] = a0[0] + tr;
			o[1] = a0[1] + ti;
			const int e = j * s;
			TWID(e, cr + di, ci - dr, o[2 * s], o[2 * s + 1]);
			TWID(2 * e, cr - di, ci + dr, o[4 * s], o[4 * s + 1]);
		}
	}
}

ULP_FAST static void stage5(const float *tw, const float *x, float *y, int n, int s)
{
	const float c1 = 0.30901699437494742f, c2 = -0.80901699437494742f;	/* cos(2 pi / 5), cos(4 pi / 5) */
	const float s1 = 0.95105651629515357f, s2 = 0.58778525229247313f;	/* sin(2 pi / 5), sin(4 pi / 5) */
	const int m = n / 5;
	for (int j = 0; j < m; j++) {
		for (int q = 0; q < s; q++) {
			const float *a0 = x + 2 * (q + s * j), *a1 = x + 2 * (q + s * (j + m));
			const float *a2 = x + 2 * (q + s * (j + 2 * m)), *a3 = x + 2 * (q + s * (j + 3 * m));
			const float *a4 = x + 2 * (q + s * (j + 4 * m));
			const float p1r = a1[0] + a4[0], p1i = a1[1] + a4[1], m1r = a1[0] - a4[0], m1i = a1[1] - a4[1];
			const float p2r = a2[0] + a3[0], p2i = a2[1] + a3[1], m2r = a2[0] - a3[0], m2i = a2[1] - a3[1];
			const float b1r = a0[0] + c1 * p1r + c2 * p2r, b1i = a0[1] + c1 * p1i + c2 * p2i;
			const float b2r = a0[0] + c2 * p1r + c1 * p2r, b2i = a0[1] + c2 * p1i + c1 * p2i;
			const float e1r = s1 * m1r + s2 * m2r, e1i = s1 * m1i + s2 * m2i;	/* r = 1 (and 4) */
			const float e2r = s2 * m1r - s1 * m2r, e2i = s2 * m1i - s1 * m2i;	/* r = 2 (and 3) */
			float *o = y + 2 * (q + s * 5 * j);
			/* r = 1: b1 - i e1, r = 4: b1 + i e1, r = 2: b2 - i e2, r = 3: b2 + i e2 */
			o[0] = a0[0] + p1r + p2r;
			o[1] = a0[1] + p1i + p2i;
			const int e = j * s;
			TWID(e, b1r + e1i, b1i - e1r, o[2 * s], o[2 * s + 1]);
			TWID(2 * e, b2r + e2i, b2i - e2r, o[4 * s], o[4 * s + 1]);
			TWID(3 * e, b2r - e2i, b2i + e2r, o[6 * s], o[6 * s + 1]);
			TWID(4 * e, b1r - e1i, b1i + e1r, o[8 * s], o[8 * s + 1]);
		}
	}
}

ULP_FAST int ul_precode(const float *in, float *out, int m)
{
	uint8_t radix[8];
	float tmp[2 * UL_PRECODE_MAX];
	const int stages = plan(m, radix);
	const float *tw = ul_precode_tw + 2 * ul_precode_tw_off[m / 12];
	const float *x = in;
	int n = m, s = 1;

	if (stages == 0) return -1;
	for (int k = 0; k < stages; k++) {
		float *y = (stages - 1 - k) % 2 == 0 ? out : tmp;	/* the last stage writes out */
		switch (radix[k]) {
		case 4: stage4(tw, x, y, n, s); break;
		case 2: stage2(tw, x, y, n, s); break;
		case 3: stage3(tw, x, y, n, s); break;
		default: stage5(tw, x, y, n, s); break;
		}
		n /= radix[k];
		s *= radix[k];
		x = y;
	}
	const float scale = 1.0f / sqrtf((float)m);
	for (int i = 0; i < 2 * m; i++) out[i] *= scale;
	return 0;
}
