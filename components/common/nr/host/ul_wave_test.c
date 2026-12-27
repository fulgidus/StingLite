/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* ul_wave_test <SIB1 hex> <pci> <first pilot>: Msg3 and the PUCCH as DAC words from LTE's builder, seen the way a base station
 * sees them (a DFT at every tone's own frequency, phase 0 at each symbol's start at the RF), against nr_ul.c's tones. */
#include <complex.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "nr_dl.h"
#include "nr_ul.h"
uint32_t *esp_sdr_tx_loop_buf(int bank, size_t *words);
enum { prbs = 106, sc = 12 * prbs };
static double complex air[40000], want[14 * sc];
static const int skip[3] = {0, 14292 + 14, 14292 + 14 + 14278 + 14};

static void play(const size_t counts[3])
{
	memset(air, 0, sizeof(air));
	for (int b = 0; b < 3; b++) {
		size_t n;
		const uint32_t *w = esp_sdr_tx_loop_buf(b, &n);
		for (size_t i = 0; i < counts[b]; i++) air[skip[b] + i] = ((int32_t)(w[i] << 22) >> 22) + I * ((int32_t)(w[i] << 12) >> 22);
	}
}

/* Tones [k0, k1) of the uplink grid: error against want after one common gain, dB; the leak into the blocks beside, dB. */
static double check(double lo, double up, int k0, int k1, double complex *gain, double *beside)
{
	double complex num = 0;
	double den = 0, err = 0, pow = 0, out = 0;
	static double complex got[14 * sc];
	for (int l = 0; l < 14; l++) {
		const double tl = (80 + 1096 * l + (l >= 7 ? 8 : 0)) / 15.36e6;
		for (int k = k0 - 12 < 0 ? 0 : k0 - 12; k < k1 + 12 && k < sc; k++) {
			const double f = up + 15e3 * k;
			double complex s = 0, r = cexp(-2 * I * M_PI * (f - lo) / 40e6);
			const int n0 = (int)ceil(tl * 40e6), n1 = n0 + 2666;
			double complex p = cexp(-2 * I * M_PI * fmod((f - lo) * (n0 / 40e6), 1));
			for (int n = n0; n < n1; n++, p *= r) s += air[n] * p;
			got[l * sc + k] = s * cexp(2 * I * M_PI * fmod(f * tl, 1));
			if (k >= k0 && k < k1) num += got[l * sc + k] * conj(want[l * sc + k]), den += creal(want[l * sc + k] * conj(want[l * sc + k]));
			else out += creal(got[l * sc + k] * conj(got[l * sc + k]));
		}
	}
	*gain = num / den;
	for (int l = 0; l < 14; l++) for (int k = k0; k < k1; k++) {
		const double complex e = got[l * sc + k] / *gain - want[l * sc + k];
		err += creal(e * conj(e)), pow += creal(want[l * sc + k] * conj(want[l * sc + k]));
	}
	*beside = 10 * log10(out / (cabs(*gain) * cabs(*gain)) / pow + 1e-12);
	return 10 * log10(err / pow);
}

int main(int n, char **v)
{
	static struct nr_sib1 s;
	static uint8_t b[512], mem[NR_UL_MEM] __attribute__((aligned(16)));
	size_t len = 0, counts[3];
	unsigned x;
	FILE *f = fopen(v[1], "r");
	while (fscanf(f, "%2x", &x) == 1) b[len++] = (uint8_t)x;
	const int pci = atoi(v[2]), first = atoi(v[3]);
	if (n < 4 || nr_sib1_parse(b, len, &s)) return 2;
	const int32_t up = (int32_t)s.up_arfcn * 5;
	double worst = -99, side = -99, level = 0;
	for (int t = 0; t < 40; t++) {
		struct nr_rar r = {.prbs = 1 + rand() % 8, .row = rand() % s.npusch, .mcs = rand() % 6, .tc_rnti = 1 + rand() % 60000};
		r.prb = rand() % (prbs - r.prbs + 1);
		const struct nr_pusch p = nr_msg3(&r, &s, pci, first, rand() % 10);
		if (!p.tbs) continue;
		uint8_t block[256], bits[24 * 14 * 12];
		static float tone[2 * sc];
		for (int i = 0; i < p.tbs / 8; i++) block[i] = (uint8_t)(rand() >> 4);
		const int32_t lo = up + 180 * (p.prb - 1);
		if (nr_msg3_stage(&p, block, lo, up, 0, mem, counts)) return printf("stage\n"), 1;
		nr_frame_join();
		play(counts);
		memset(want, 0, sizeof(want));
		nr_pusch_encode(&p, block, bits);
		for (int l = 0; l < 14; l++) if (nr_pusch_symbol(&p, bits, l, tone)) for (int k = 0; k < 12 * p.prbs; k++) want[l * sc + 12 * p.prb + k] = tone[2 * k] + I * tone[2 * k + 1];
		double complex g; double o;
		const double e = check(lo * 1e3, up * 1e3, 12 * p.prb, 12 * (p.prb + p.prbs), &g, &o);
		worst = e > worst ? e : worst, side = o > side ? o : side, level = cabs(g);
	}
	double peak = 0;
	for (int i = 0; i < 40000; i++) peak = cabs(air[i]) > peak ? cabs(air[i]) : peak;
	printf("cell %d Msg3: 40 grants, worst error %.1f dB, worst leak beside %.1f dB, last peak %.0f of 511\n", pci, worst, side, peak);
	double w2 = -99, s2 = -99;
	for (int t = 0; t < 96; t++) {	/* the last 32: a place of the phone's own */
		const int slot = rand() % 10, r = t % 16;
		const bool ack = t & 16;
		static int16_t room[NR_ROOM] __attribute__((aligned(16)));
		static struct nr_answer a;
		const int q0 = rand() % prbs;
		const struct nr_place mine = {.prb = q0, .prb2 = q0, .shift = rand() % 12, .start = rand() % 8, .symbols = 4 + rand() % 3}, *own = t < 64 ? NULL : &mine;
		a = (struct nr_answer){.s = &s, .pci = pci, .slot = slot, .r = r, .own = own, .ack = ack, .up_khz = up, .lo_khz = nr_pucch_lo(&s, up)};
		size_t words, frame[3] = NR_FRAME_WORDS;
		for (int b = 0; b < 3; b++) a.bank[b] = esp_sdr_tx_loop_buf(b, &words);
		nr_pucch_begin(&a, room);
		for (int l = 0; l < 14; l++) nr_pucch_build(&a, (l * 5 + t) % 14, room);
		memcpy(counts, frame, sizeof(frame));
		play(counts);
		memset(want, 0, sizeof(want));
		int prb[14], first = -1; float t1[24];
		for (int l = 0; l < 14; l++) { prb[l] = nr_pucch_symbol(&s, pci, slot, r, own, ack, l, t1); if (prb[l] < 0) continue; first = prb[l]; for (int k = 0; k < 12; k++) want[l * sc + 12 * prb[l] + k] = t1[2 * k] + I * t1[2 * k + 1]; }
		/* both hops at once, one gain: over all tones used */
		static double complex keep[14 * sc]; memcpy(keep, want, sizeof(keep));
		for (int h = 0; h < (own ? 1 : 2); h++) {
			for (int l = 0; l < 14; l++) if (!own && (l >= 7) != h) memset(want + l * sc, 0, sizeof(want[0]) * sc);
			double complex g; double o; double complex cut[40000]; memcpy(cut, air, sizeof(cut));
			for (int i = 0; i < 40000; i++) if (!own && (i >= 20000) != h) air[i] = 0;
			const double e = check(nr_pucch_lo(&s, up) * 1e3, up * 1e3, 12 * (own ? first : prb[7 * h]), 12 * (own ? first : prb[7 * h]) + 12, &g, &o);
			w2 = e > w2 ? e : w2, s2 = o > s2 ? o : s2;
			memcpy(air, cut, sizeof(cut)); memcpy(want, keep, sizeof(keep));
		}
	}
	printf("cell %d PUCCH: 96 answers, worst error of a hop %.1f dB, worst leak beside %.1f dB\n", pci, w2, s2);
	(void)level;
	return worst > -25 || w2 > -25;
}
