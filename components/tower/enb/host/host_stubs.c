/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Host stand-ins for the ESP-only pieces the UE downlink decoder links against:
 *  - sdr_os: heap, console, cycle counter;
 *  - the PHY worker (never started here: every decode runs on the one thread, a path the board also takes);
 *  - the radio driver's bank getters (no banks on the PC);
 *  - esp-dsp's two S3 assembly FFT kernels that dft_pruned.c calls, in C with the same data layout: the real
 *    dft_pruned.c (its digit/bit reversals and scalings) is compiled unchanged around them. */
#include <errno.h>
#include <math.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "sdr_os.h"

/* ---- sdr_os ---------------------------------------------------------------------------------------------- */

void *sdr_malloc(size_t n)
{
	return malloc(n);
}

uint64_t sdr_cycles64(void)
{
	struct timespec ts;
	clock_gettime(CLOCK_MONOTONIC, &ts);
	return (uint64_t)ts.tv_sec * 240000000ULL + (uint64_t)ts.tv_nsec * 240ULL / 1000ULL;
}

uint32_t sdr_cycles32(void)
{
	return (uint32_t)sdr_cycles64();
}

int sdr_console_printf(const char *fmt, ...)
{
	va_list ap;
	va_start(ap, fmt);
	int n = vprintf(fmt, ap);
	va_end(ap);
	return n;
}

/* ---- PHY worker: not started, so callers do the work themselves ----------------------------------------- */

int sdr_phy_worker_start(void) { return -ENOSYS; }
int sdr_phy_worker_start_on(int core) { (void)core; return -ENOSYS; }
void sdr_phy_worker_submit(void (*fn)(void *), void *arg) { fn(arg); }
bool sdr_phy_worker_submit_if_idle(void (*fn)(void *), void *arg) { (void)fn; (void)arg; return false; }
void sdr_phy_worker_join(void) {}
bool sdr_phy_worker_try_join(void) { return true; }

/* ---- radio driver: no dump banks on the host ------------------------------------------------------------ */

uint32_t *esp_sdr_tx_loop_buf(int bank, size_t *words)
{
	(void)bank;
	if (words) *words = 0;
	return NULL;
}

uint32_t *esp_sdr_rx_burst_words(void)
{
	return NULL;
}

/* ---- esp-dsp FFT kernels ----------------------------------------------------------------------------------- */

/* Natural-order forward DFT X[k] = sum x[n] e^(-j 2 pi n k / N), double precision, N a power of two. */
static void dft_forward_pow2(double *re, double *im, int n)
{
	for (int i = 1, j = 0; i < n; i++) {
		int bit = n >> 1;
		for (; j & bit; bit >>= 1) j ^= bit;
		j ^= bit;
		if (i < j) {
			double t = re[i]; re[i] = re[j]; re[j] = t;
			t = im[i]; im[i] = im[j]; im[j] = t;
		}
	}
	for (int len = 2; len <= n; len <<= 1) {
		const double ang = -2.0 * M_PI / len;
		for (int i = 0; i < n; i += len) {
			for (int k = 0; k < len / 2; k++) {
				const double wr = cos(ang * k), wi = sin(ang * k);
				const int a = i + k, b = a + len / 2;
				const double tr = re[b] * wr - im[b] * wi, ti = re[b] * wi + im[b] * wr;
				re[b] = re[a] - tr; im[b] = im[a] - ti;
				re[a] += tr; im[a] += ti;
			}
		}
	}
}

/* Base-4 digit reversal of i over log4(n) digits. */
static int digit_rev4(int i, int n)
{
	int r = 0;
	for (int m = n; m > 1; m >>= 2) {
		r = (r << 2) | (i & 3);
		i >>= 2;
	}
	return r;
}

/* dsps_fft4r_fc32_aes3_: in-place radix-4 forward FFT of N interleaved complex floats, unnormalised, natural
 * order in, base-4 digit-reversed order out (dft_pruned.c's bitrev4_1024 restores natural order). The twiddle
 * table is not needed here. */
int dsps_fft4r_fc32_aes3_(float *data, int N, float *table, int table_size)
{
	(void)table;
	(void)table_size;
	double *re = malloc(sizeof(double) * (size_t)N), *im = malloc(sizeof(double) * (size_t)N);
	if (!re || !im) abort();
	for (int i = 0; i < N; i++) { re[i] = data[2 * i]; im[i] = data[2 * i + 1]; }
	dft_forward_pow2(re, im, N);
	for (int k = 0; k < N; k++) {
		const int at = digit_rev4(k, N);
		data[2 * at] = (float)re[k];
		data[2 * at + 1] = (float)im[k];
	}
	free(re);
	free(im);
	return 0;
}

static inline int16_t sat16(int32_t v)
{
	return (int16_t)(v > 32767 ? 32767 : v < -32768 ? -32768 : v);
}

/* dsps_fft2r_sc16_aes3_: esp-dsp's in-place radix-2 sc16 forward FFT as the S3 kernel computes it: natural
 * order in, bit-reversed order out, twiddles w[] = (cos, sin)(2 pi i / N) in bit-reversed order (w16_1024.h),
 * one twiddle per butterfly group. Each stage halves: a * 0x7fff >> 16 and (m * conj(w)) >> 16 (Q15 twiddle,
 * arithmetic shift as the vector unit's SAR = 16), then saturating add/sub. Output = DFT / N. */
int dsps_fft2r_sc16_aes3_(int16_t *data, int N, int16_t *w)
{
	int ie = 1;
	for (int n2 = N / 2; n2 > 0; n2 >>= 1) {
		int ia = 0;
		for (int j = 0; j < ie; j++) {
			const int32_t c = w[2 * j], s = w[2 * j + 1];
			for (int i = 0; i < n2; i++, ia++) {
				const int m = ia + n2;
				const int32_t mr = data[2 * m], mi = data[2 * m + 1];
				const int32_t tr = (c * mr + s * mi) >> 16;
				const int32_t ti = (c * mi - s * mr) >> 16;
				const int32_t ar = ((int32_t)data[2 * ia] * 0x7fff) >> 16;
				const int32_t ai = ((int32_t)data[2 * ia + 1] * 0x7fff) >> 16;
				data[2 * m] = sat16(ar - tr);
				data[2 * m + 1] = sat16(ai - ti);
				data[2 * ia] = sat16(ar + tr);
				data[2 * ia + 1] = sat16(ai + ti);
			}
			ia += n2;
		}
		ie <<= 1;
	}
	return 0;
}
