/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The int16 transforms against one in double, on noise as strong as the receivers scale a symbol to (rms 2500) and on a weak one (80): the error must lie at
 * the size of the rounding, on both sides of 0 Hz, as it does not when nothing makes up for every stage's rounding down. With PIE_S: the S3's kernels
 * against their C models. */
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "lte_phy_internal.h"
#include "fft_table.h"
#ifdef PIE_S
#include "pie_emu.h"
#endif

enum { most = 2048 };
static int16_t in[2 * most + 24] __attribute__((aligned(16))), out[2 * most + 24] __attribute__((aligned(16)));

static int rev(int i, int n)
{
	int r = 0;
	for (; n > 1; n >>= 1, i >>= 1) r = r << 1 | (i & 1);
	return r;
}

static double noise(void)
{
	double s = -6;
	for (int i = 0; i < 12; i++) s += rand() / (double)RAND_MAX;
	return s;
}

#ifdef PIE_S
static void call(const char *kernel, void *x, int a, int b, int c)
{
	pie_emu_more[0] = (uint32_t)a, pie_emu_more[1] = (uint32_t)b, pie_emu_more[2] = (uint32_t)c;
	pie_emu_call(kernel, (uint32_t)(uintptr_t)x);
}
#endif

/* rms of the error of a component in the bins 1 to n / 4 above and below 0 Hz */
static void measure(int n, double rms, double err[2])
{
	enum { rounds = 40 };
	static double re[most], im[most];
	err[0] = err[1] = 0;
	for (int t = 0; t < rounds; t++) {
		for (int i = 0; i < 2 * n; i++) in[i] = (int16_t)lrint(fmax(-32768, fmin(32767, rms * noise())));
		for (int i = 0; i < n; i++) re[rev(i, n)] = in[2 * i], im[rev(i, n)] = in[2 * i + 1];
		for (int h = 1; h < n; h *= 2)
			for (int k = 0; k < h; k++) {
				const double c = cos(M_PI * k / h), s = -sin(M_PI * k / h);
				for (int i = k; i < n; i += 2 * h) {
					const double x = c * re[i + h] - s * im[i + h], y = c * im[i + h] + s * re[i + h];
					re[i + h] = re[i] - x, im[i + h] = im[i] - y, re[i] += x, im[i] += y;
				}
			}
		memcpy(out, in, 4 * (size_t)n);
		if (n == 256) fft_sc16(out, n, fft_table);
		else (n == 1024 ? fft1024_rev_sc16 : fft2048_rev_sc16)(out);
#ifdef PIE_S
		static int16_t chip[2 * most + 24] __attribute__((aligned(16))), model[2 * most] __attribute__((aligned(16)));
		const bool two = n == 2048;	/* its own stage; the rest is 1024 points twice */
		memcpy(chip, in, 4 * (size_t)n), memcpy(model, two ? in : out, 4 * (size_t)n);
		/* The guard: the largest value, and the halving it decides. */
		int16_t ends[2][16] __attribute__((aligned(16)));
		int peak = 0, down = 0;
		for (int i = 0; i < 2 * n; i++) if (abs(in[i]) > peak) peak = abs(in[i]);
		fft_peak(in, n / 8, ends[0]);
		call("fft_peak", in, n / 8, (int)(uintptr_t)ends[1], 0);
		if (memcmp(ends[0], ends[1], 32)) printf("FAIL: fft_peak differs from its model\n"), exit(1);
		if (n > 256) down = peak > 23170 ? 2 : peak > 11585;
		if (down) call("fft_scale", chip, n / 4, 1 << (15 - down), 15);
		if (two && down) fft_scale(model, n / 4, 1 << (15 - down), 15);
		if (two) fft_halves(model, 256), call("fft_halves", chip, 256, 0, 0);
		else call("fft_sc16", chip, n, (int)(uintptr_t)fft_table, 0);
		if (!two && down) call("fft_scale", chip, n / 4, 1 << down, 0);
		if (memcmp(chip, model, 4 * (size_t)n)) printf("FAIL: the kernel differs from its model, %d points\n", n), exit(1);
#endif
		for (int k = 1; k <= n / 4; k++)
			for (int side = 0; side < 2; side++) {
				const int b = side ? n - k : k, at = rev(b, n);
				err[side] += pow(out[2 * at] - re[b] / n, 2) + pow(out[2 * at + 1] - im[b] / n, 2);
			}
	}
	for (int side = 0; side < 2; side++) err[side] = sqrt(err[side] / (2 * rounds * (n / 4)));
}

int main(void)
{
	int bad = 0;
#ifdef PIE_S
	if (pie_emu_load(PIE_S)) return 2;
#endif
	for (int n = 256; n <= most; n *= n == 256 ? 4 : 2) {
		for (int l = 0; l < (n == 256 ? 2 : 4); l++) {	/* the last two: louder than the transform takes, and clipped */
			const double rms = (const double[]){80, 2500, 10000, 20000}[l];
			double e[2];
			measure(n, rms, e);
			const int no = e[0] > 0.62 * (l < 2 ? 1 : 4) || e[1] > 0.62 * (l < 2 ? 1 : 4);
			printf("%s: %4d points, rms %4.0f: error %.2f above 0 Hz, %.2f below\n", no ? "FAIL" : "ok", n, rms, e[0], e[1]);
			bad |= no;
		}
	}
	static int16_t a[1216] __attribute__((aligned(16)));
	for (int i = 0; i < 1024; i++) in[2 * rev(i, 1024)] = (int16_t)i, in[2 * rev(i, 1024) + 1] = (int16_t)-i;
#ifdef PIE_S
	call("fft1024_tones", in, (int)(uintptr_t)a, 19, (int)(uintptr_t)fft_rev5);
#else
	fft1024_tones(in, a, 19, fft_rev5);
#endif
	int wrong = 0;
#ifdef PIE_S
	static int16_t m[1032] __attribute__((aligned(16))), b[1032] __attribute__((aligned(16))), c[1032] __attribute__((aligned(16)));
	for (int i = 0; i < 1032; i++) m[i] = b[i] = (int16_t)(rand() % 22000 - 11000), c[i] = (int16_t)(rand() % 22000 - 11000);
	fft_product(m, c, 128, 14);
	call("fft_product", b, (int)(uintptr_t)c, 128, 14);
	wrong += memcmp(m, b, sizeof(m[0]) * 1024) != 0;
	printf("  product of 512: %s\n", wrong ? "FAIL" : "as the model");
#endif
	for (int bits = 8; bits <= 10; bits += 2) {
		for (int i = 0; i < 1 << bits; i++) out[2 * rev(i, 1 << bits)] = (int16_t)i, out[2 * rev(i, 1 << bits) + 1] = (int16_t)-i;
#ifdef PIE_S
		call("fft_order", out, 1 << bits, bits, 0);
#else
		fft_order(out, 1 << bits, bits);
#endif
		for (int i = 0; i < 1 << bits; i++) wrong += out[2 * i] != i || out[2 * i + 1] != -i;
	}
	for (int i = 0; i < 608; i++) wrong += a[2 * i] != i || a[2 * i + 1] != -i;
	printf("%s: tones in order\n", wrong ? "FAIL" : "ok");
	return bad | (wrong != 0);
}
