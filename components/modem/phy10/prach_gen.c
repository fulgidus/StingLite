/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The 10 MHz PRACH preamble, made on the chip from the cell's SIB2 settings. The same chain as srsRAN's
 * srsran_prach_gen for 50 PRB (768-point grid, 11.52 MS/s, 9216-point PRACH IFFT, cyclic prefix 1188), resampled
 * to the DAC's 40 MS/s like scipy's resample_poly(125, 36) (Kaiser 5, 2501 taps), peak 400, rounded to even.
 * Checked on a PC against srsRAN's PRACH generator (4608 root/zone/RAPID cases), then with a float FFT: within 1 LSB; with
 * the int16 one within 2 (error -50 dB). */
#include <math.h>
#include <stdint.h>
#include <string.h>

#include "esp_sdr/prach_tables.h"
#include "prach_gen.h"

/* lte_phy: forward, unnormalized, in place, natural order, interleaved re, im; 16-byte aligned. */
void fft1024_fwd(float *data);

enum {
	zc_len = 839, grid = PRACH_GEN_GRID, cp_len = 1188, seq_len = cp_len + grid, up = 125, half = 1250,
	/* The first PRACH bin around the 9216-point grid's centre: PHI 7 + 12 * k0 + 6 at RB 7 of 50. */
	first_bin = 7 + 12 * (12 * 7 - 300 + 384) + 6 - grid / 2,
};

static float bessel_i0(float x)
{
	float sum = 1, term = 1;
	for (int k = 1; k < 30; k++) {
		term *= x * x / (4.0f * (float)(k * k));
		sum += term;
	}
	return sum;
}

/* One period at 11.52 MS/s (srsran_prach_gen's IFFT output, another constant scale). */
static void prach_grid(struct prach_work *w, unsigned root, unsigned zcz, unsigned rapid)
{
	const float tau = 6.2831853f;
	/* The physical root u and cyclic shift C_v of the preamble (36.211 5.7.2): roots in logical order. */
	const unsigned ncs = ncs_unrestricted[zcz], per_root = ncs ? zc_len / ncs : 1U;
	const unsigned logical = (root + rapid / per_root) % 838U, cv = rapid % per_root * ncs;
	const unsigned u = logical & 1U ? zc_len - zc_roots[logical / 2] : zc_roots[logical / 2];
	for (unsigned i = 0; i < zc_len; i++) {
		w->tw[2 * i] = cosf(tau * (float)i / zc_len);
		w->tw[2 * i + 1] = -sinf(tau * (float)i / zc_len);
	}
	/* x_u(n) = exp(-j pi u n (n + 1) / 839) = tw[u n (n + 1) / 2]. The DFT of x_u(n + C_v) in closed form:
	 * X(k) = X_u(0) conj(x_u(k / u)) exp(j 2 pi C_v k / 839), X_u(0) the sum of x_u(n). */
	float x0r = 0, x0i = 0;
	unsigned inverse = 1;
	for (unsigned n = 0; n < zc_len; n++) {
		const unsigned e = (unsigned)((uint64_t)u * (n * (n + 1) / 2) % zc_len);
		x0r += w->tw[2 * e];
		x0i += w->tw[2 * e + 1];
		if (u * n % zc_len == 1) inverse = n;
	}
	for (unsigned k = 0; k < zc_len; k++) {
		const unsigned m = inverse * k % zc_len;
		const unsigned e = (unsigned)(((uint64_t)u * (m * (m + 1) / 2) + (uint64_t)cv * k) % zc_len);
		w->zc[2 * k] = x0r * w->tw[2 * e] + x0i * w->tw[2 * e + 1];
		w->zc[2 * k + 1] = x0i * w->tw[2 * e] - x0r * w->tw[2 * e + 1];
	}
	/* The 9216-point IFFT as 9 interleaved 1024-point ones: s[9 l + r] = IFFT1024(X(f) exp(j 2 pi f r / 9216)),
	 * the inverse as conjugate, forward FFT, conjugate. */
	for (unsigned r = 0; r < grid / 1024; r++) {
		memset(w->fft, 0, sizeof(w->fft));
		for (unsigned m = 0; m < zc_len; m++) {
			const int f = first_bin + (int)m;
			const float a = tau * (float)((f * (int)r % (int)grid + (int)grid) % (int)grid) / grid;
			const float c = cosf(a), sn = sinf(a);
			const unsigned bin = (unsigned)f & 1023U;
			w->fft[2 * bin] = w->zc[2 * m] * c - w->zc[2 * m + 1] * sn;
			w->fft[2 * bin + 1] = -(w->zc[2 * m] * sn + w->zc[2 * m + 1] * c);
		}
		fft1024_fwd(w->fft);
		for (unsigned l = 0; l < 1024; l++) {
			w->s[2 * (9 * l + r)] = w->fft[2 * l];
			w->s[2 * (9 * l + r) + 1] = -w->fft[2 * l + 1];
		}
	}
}

/* resample_poly(125, 36) output j: the sum over n of h[36 j - 125 n + 1250] x[n], x = prefix + period, zero
 * outside. */
static void resample_one(const struct prach_work *w, unsigned j, float *re, float *im)
{
	const int t = 36 * (int)j + half;
	int n = t > 2 * half ? (t - 2 * half + up - 1) / up : 0;
	const int last = t / up < seq_len - 1 ? t / up : seq_len - 1;
	unsigned i = (unsigned)(n + (int)grid - cp_len) % grid;
	float a = 0, b = 0;
	for (int d = t - up * n; n <= last; n++, d -= up) {
		const float h = w->taps[d > half ? d - half : half - d];
		a += h * w->s[2 * i];
		b += h * w->s[2 * i + 1];
		if (++i == grid) i = 0;
	}
	*re = a;
	*im = b;
}

int prach_gen(struct prach_work *w, unsigned root, unsigned zcz, unsigned rapid,
	      int (*emit)(const uint32_t *words, unsigned count, void *arg), void *arg)
{
	prach_grid(w, root, zcz, rapid);
	/* firwin(2501, 1 / 125, ('kaiser', 5)) * 125 */
	float sum = 0;
	for (int d = 0; d <= half; d++) {
		const float r = (float)d / half, m = 3.14159265f * (float)d / up;
		w->taps[d] = (d ? sinf(m) / m : 1.0f) * bessel_i0(5.0f * sqrtf(1.0f - r * r));
		sum += d ? 2 * w->taps[d] : w->taps[d];
	}
	for (int d = 0; d <= half; d++) w->taps[d] *= up / sum;
	/* Two passes: the peak, then the words. */
	float peak = 0, re, im;
	for (unsigned j = 0; j < PRACH_GEN_WORDS; j++) {
		resample_one(w, j, &re, &im);
		if (re * re + im * im > peak) peak = re * re + im * im;
	}
	const float scale = 400.0f / sqrtf(peak);
	unsigned count = 0;
	for (unsigned j = 0; j < PRACH_GEN_WORDS; j++) {
		resample_one(w, j, &re, &im);
		w->block[count++] = ((uint32_t)lrintf(re * scale) & 1023U) | ((uint32_t)lrintf(im * scale) & 1023U) << 10;
		if (count == 1024 || j == PRACH_GEN_WORDS - 1) {
			const int ret = emit(w->block, count, arg);
			if (ret != 0) return ret;
			count = 0;
		}
	}
	return 0;
}
