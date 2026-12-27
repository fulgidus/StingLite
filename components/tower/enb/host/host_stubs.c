/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Host stand-ins for the ESP-only pieces the UE downlink decoder links against:
 *  - sdr_os: heap, console, cycle counter;
 *  - the PHY worker (never started here: every decode runs on the one thread, a path the board also takes);
 *  - the radio driver's bank getters (no banks on the PC);
 *  - the vector kernels of lte_phy (fft_sc16.S, pie_rotate.S), in C, bit for bit. */
#include "pie_kernels.h"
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

/* ---- the vector kernels of lte_phy, in C ---- */

static inline int16_t sat16(int32_t v)
{
	return (int16_t)(v > 32767 ? 32767 : v < -32768 ? -32768 : v);
}

/* fft_sc16.S in C, bit for bit: natural order in, bit-reversed out; every stage halves and rounds down, 1 more before the last. */
void fft_sc16(int16_t *x, int n, const int16_t *w)
{
	w += n == 1024 ? 0 : 1024;
	for (int h = n / 2; h; h /= 2) {
		for (int k = 0; k < n; k++) {
			if (k & h) continue;
			int16_t *a = x + 2 * k, *b = a + 2 * h;
			const int t = k & (h - 1), more = h == 1;
			const int16_t *u = h < 512 ? w + 2 * t : t % 2 ? w + t - 1 : w + 512 + t;	/* the first stage's odd ones, and the next stage's */
			const int ar = a[0] + more, ai = a[1] + more, br = b[0] + more, bi = b[1] + more;
			const int16_t dr = (int16_t)(ar - br), di = (int16_t)(ai - bi);
			a[0] = (int16_t)((ar + br) >> 1), a[1] = (int16_t)((ai + bi) >> 1);
			b[0] = (int16_t)((dr * u[0] + di * u[1]) >> 15), b[1] = (int16_t)((di * u[0] - dr * u[1]) >> 15);
		}
		w += h < 512 ? 2 * h : 512;
	}
}

/* pie_rotate.S */
void pie_rotate_core(const struct pie_rotate_job *j)
{
	for (uint32_t t = 0; t < 16 * j->nblk + 4 * j->tail; t++) {
		const int cr = (int16_t)j->coarse[t / 16], ci = (int16_t)(j->coarse[t / 16] >> 16), fr = j->fine[2 * (t % 16)], fi = j->fine[2 * (t % 16) + 1];
		const int pr = (cr * fr - ci * fi) >> 15, pi = (cr * fi + ci * fr) >> 15, a = j->x[2 * t], b = j->x[2 * t + 1];
		j->x[2 * t] = sat16((a * pr - b * pi) >> j->sar), j->x[2 * t + 1] = sat16((a * pi + b * pr) >> j->sar);
	}
}

void fft_halves(int16_t *x, int vectors)
{
	for (int i = 0, h = 8 * vectors; i < h; i++) {
		const int a = x[i], b = x[i + h];
		x[i] = (int16_t)((a + b) >> 1), x[i + h] = (int16_t)(a - b);
	}
}

void fft_peak(const int16_t *x, int pairs, int16_t ends[16])
{
	for (int i = 0; i < 16; i++) ends[i] = x[i % 8];
	for (int i = 0; i < 16 * pairs; i++) {
		if (x[i] > ends[i % 8]) ends[i % 8] = x[i];
		if (x[i] < ends[8 + i % 8]) ends[8 + i % 8] = x[i];
	}
}

void fft_scale(int16_t *x, int vectors, int factor, int sar)
{
	for (int i = 0; i < 8 * vectors; i++) x[i] = (int16_t)(x[i] * factor >> sar);
}

void fft_product(int16_t *x, const int16_t *y, int vectors, int sar)
{
	for (int i = 0; i < 8 * vectors; i += 2) {
		const int64_t a = x[i], b = x[i + 1], c = y[i], s = y[i + 1];
		x[i] = (int16_t)((a * c + b * s) >> sar), x[i + 1] = (int16_t)((b * c - a * s) >> sar);
	}
}

void fft_order(int16_t *x, int n, int bits)
{
	uint32_t *v = (uint32_t *)x;
	for (int i = 0; i < n; i++) {
		int r = 0;
		for (int k = 0; k < bits; k++) r |= (i >> k & 1) << (bits - 1 - k);
		if (r > i) { const uint32_t t = v[i]; v[i] = v[r], v[r] = t; }
	}
}

void fft1024_tones(const int16_t *x, int16_t *out, int rows, const uint16_t rev5[32])
{
	for (int k = 0; k < 32 * rows; k++) memcpy(out + 2 * k, x + 2 * (rev5[k & 31] | rev5[k >> 5] >> 5), 4);
}
