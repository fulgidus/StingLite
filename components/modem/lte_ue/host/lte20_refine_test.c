/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The 20 MHz phone's timing and frequency measure (lte20_refine) on an idle cell, pilots only, with LO leakage of half the signal and
 * more: the offset within 50 Hz, and no lock on empty symbols. Fails without the mean removed. Run by mhz20_sim.sh. */
#include <complex.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#include <esp_sdr/esp_sdr_rx.h>

#include "lte20_priv.h"

enum { lead = 400, signal = 20 };	/* samples before the subframe; the pilots' rms in ADC steps */
static double complex clean[LTE20_SF_CAPTURE];
static uint32_t words[LTE20_SF_CAPTURE];

void esp_sdr_rx_span_copy(const struct esp_sdr_rx_span *s, size_t from, size_t count, uint32_t *out)
{
	while (count--) *out++ = s->seg[0].words[from++];
}
static double noise(void) { return sqrt(-log(1 - drand48())) * cos(2 * M_PI * drand48()); }

/* Locks in 40 captures of `count` samples; *hz the mean offset measured. */
static int measure(double offset, double leak, unsigned count, double *hz)
{
	int locks = 0;

	*hz = 0;
	for (int n = 0; n < 40; n++) {
		const double complex dc = signal * leak * cexp(2 * M_PI * I * drand48()), turn = cexp(2 * M_PI * I * drand48());

		for (unsigned x = 0; x < count; x++) {
			const double complex v = clean[x] * turn * cexp(2 * M_PI * I * offset * x / 40e6) + dc +
						 0.3 * signal * (noise() + I * noise());

			words[x] = ((uint32_t)lrint(creal(v)) & 1023U) << 10 | ((uint32_t)lrint(cimag(v)) & 1023U);
		}
		const struct esp_sdr_rx_span span = {.segs = 1, .count = count, .seg[0] = {.words = words, .count = count}};
		bool locked = false;
		float cfo = 0;

		(void)lte20_refine(&span, lead, 100, &locked, &cfo);
		if (locked) locks++, *hz += cfo;
	}
	*hz /= locks ? locks : 1;
	return locks;
}

int main(void)
{
	const double start[] = {0, 11416.67, 20000, 31416.67}, cp[] = {208.33, 187.5, 208.33, 187.5}, useful = 40e6 / 15e3;
	int bad = 0;

	for (int s = 0; s < 4; s++) {	/* symbols 0 and 4 of both slots: every third of 1,200 subcarriers */
		double complex tone[400];

		for (int k = 0; k < 400; k++) tone[k] = cexp(I * M_PI / 2 * (lrand48() >> 8 & 3)) * signal / 20;
		for (int x = 0; x < cp[s] + useful; x++) {
			for (int k = 0; k < 400; k++) {
				const int at = 3 * k < 600 ? 3 * k - 600 : 3 * k - 599;

				clean[lead + (int)ceil(start[s]) + x] += tone[k] * cexp(2 * M_PI * I * at * (x - cp[s]) / useful);
			}
		}
	}
	for (int sign = -1; sign <= 1; sign += 2) {
		double hz;
		const int locks = measure(700 * sign, 0.5, LTE20_SF_CAPTURE, &hz);
		const bool ok = locks == 40 && fabs(hz - 700 * sign) < 50;

		printf("%s: whole subframe, %d Hz: %d of 40 locked, %.0f Hz measured\n", ok ? "ok" : "FAIL", 700 * sign, locks, hz);
		bad += !ok;
	}
	for (int half = 1; half <= 2; half++) {
		double hz;
		const int locks = measure(700, 0.5 * half, LTE20_CTRL_SAMPLES, &hz);

		printf("%s: empty symbols, leakage %.1f of the signal: %d of 40 locked\n", locks ? "FAIL" : "ok", 0.5 * half, locks);
		bad += locks != 0;
	}
	return bad != 0;
}
