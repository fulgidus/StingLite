/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The 10 MHz PRACH preamble, made on the chip from the cell's SIB2 settings. The same chain as srsRAN's
 * srsran_prach_gen for 50 PRB (768-point grid, 11.52 MS/s, 9216-point PRACH IFFT, cyclic prefix 1188), resampled
 * to the DAC's 40 MS/s like scipy's resample_poly(125, 36) (Kaiser 5, 2501 taps), peak 400, rounded to even.
 * Checked on a PC against srsRAN's PRACH generator (4608 root/zone/RAPID cases) and the tables it replaced: within 1 LSB. */
#include <math.h>
#include <stdint.h>
#include <string.h>

#include "prach_gen.h"

/* lte_phy: forward, unnormalized, in place, natural order, interleaved re, im. */
void fft1024_fwd(float *data);

enum {
	zc_len = 839, grid = PRACH_GEN_GRID, cp_len = 1188, seq_len = cp_len + grid, up = 125, half = 1250,
	/* The first PRACH bin around the 9216-point grid's centre: PHI 7 + 12 * k0 + 6 at RB 7 of 50. */
	first_bin = 7 + 12 * (12 * 7 - 300 + 384) + 6 - grid / 2,
};

/* TS 36.211 table 5.7.2-4, even logical indices; each odd one is 839 minus the even one before it. */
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
