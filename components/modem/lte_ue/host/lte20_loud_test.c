/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The 20 MHz phone's front end where the control symbols, which set the scale, are quiet and a data symbol is 0, 12 or 18 dB louder: its 1200 tones must stay
 * clean (30 dB). Fails when the transform wraps or the resampler clips. Run by mhz20_sim.sh. */
#include <complex.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <esp_sdr/esp_sdr_rx.h>

#include "lte20_priv.h"
#include "pie_kernels.h"
#define l20_unpack_pie unpack
#define l20_resamp_pie resamp
#include "../../../common/nr/host/pie_model.h"
#undef l20_unpack_pie
#undef l20_resamp_pie

/* What the front end links on the chip: the two vector kernels, the copy out of the capture. */
void l20_unpack_pie(uint32_t *w, int quads) { unpack(w, quads); }
const int16_t *l20_resamp_pie(const int16_t *x, int16_t *out, const int16_t *coef, const int32_t *step, int n, int shift) { return resamp(x, out, coef, step, n, shift); }
void esp_sdr_rx_span_copy(const struct esp_sdr_rx_span *s, size_t from, size_t n, uint32_t *out) { memcpy(out, s->seg[0].words + from, 4 * n); }

enum { loud = 7, count = 24000 };

static double noise(void) { return sqrt(-2 * log(1 - drand48())) * cos(2 * M_PI * drand48()); }

int main(void)
{
	static double complex symbol[2 * 2667 + 1000], tone[1200];
	static uint32_t words[count];
	static int16_t buf[2 * L20_NFFT + 24] __attribute__((aligned(16)));
	const double at = l20_symbol_offset(loud) * (double)L20_DOWN / L20_UP;	/* its useful part, in samples of 40 MS/s */
	int bad = 0;

	if (lte20_init()) return 2;
	for (int k = 0; k < 1200; k++) {
		tone[k] = cexp(I * M_PI / 2 * (lrand48() >> 8 & 3));
		for (int x = -300; x < 2900; x++) symbol[x + 300] += tone[k] * cexp(2 * M_PI * I * (k < 600 ? k - 600 : k - 599) * (ceil(at) + x - at) * 15e3 / 40e6) / sqrt(1200);
	}
	for (int db = 0; db <= 18; db += db ? 6 : 12) {
		const double quiet = 22, high = quiet * pow(10, db / 20.0);	/* ADC steps, rms of a component */
		double e = 0, p = 0;

		for (int i = 0; i < count; i++) {
			const int x = i - (int)ceil(at);
			const double complex v = x >= -300 && x < 2900 ? high * M_SQRT2 * symbol[x + 300] : quiet * (noise() + I * noise());
			const long a = lrint(fmax(-512, fmin(511, creal(v)))), b = lrint(fmax(-512, fmin(511, cimag(v))));

			words[i] = ((uint32_t)a & 1023U) << 10 | ((uint32_t)b & 1023U);
		}
		const struct esp_sdr_rx_span span = {.segs = 1, .count = count, .seg[0] = {.words = words, .count = count}};
		const int shift = l20_shift(&span, 0);

		if (!l20_resample(&span, 0, loud, shift, buf)) return 2;
		fft2048_rev_sc16(buf);
		double complex h[1200];	/* each tone's channel against its neighbours' */
		for (int k = 0; k < 1200; k++) h[k] = (buf[2 * l20.bin[k]] + I * buf[2 * l20.bin[k] + 1]) / tone[k] * cexp(2 * M_PI * I * (k < 600 ? k - 600 : k - 599) * L20_ADV / L20_NFFT);
		for (int k = 4; k < 1196; k++) {
			const double complex m = (h[k - 4] + h[k - 3] + h[k - 2] + h[k - 1] + h[k + 1] + h[k + 2] + h[k + 3] + h[k + 4]) / 8;

			p += cabs(m) * cabs(m), e += cabs(h[k] - m) * cabs(h[k] - m) * 8 / 9;
		}
		const double snr = 10 * log10(p / e);

		printf("%s: data symbol %2d dB louder than what set the scale (shift %d): %.1f dB clean\n", snr >= 30 ? "ok" : "FAIL", db, shift, snr);
		bad += snr < 30;
	}
	return bad != 0;
}
