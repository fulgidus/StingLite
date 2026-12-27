/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* nr_wide.h. 38.211 7.3.2, 7.4.1.3, 38.212 7.3.2 to 7.3.4. */
#include <math.h>
#include <string.h>

#include "srsran.h"

#include "nr_dl_priv.h"
#include "nr_wide.h"
#include "../../modem/lte20/l20_resamp_taps.h"

enum { points = 2048, half = points / 2, up = 96, down = 125, groups = 24, inputs = 12, chunk = 140, prefix = 160 };

int nr_wide_words(int start) { return (start + prefix + points) * down / up + 2 * inputs; }

void nr_wide_tones(struct nr_wide *g, const uint32_t *words, int start, int16_t *room, int16_t *tones)
{
	const int count = nr_wide_words(start), from = (start + prefix) * down;
	/* The level, by some of the words. */
	float sum = 0;
	for (int i = 0; i < count; i += 32) {
		const float a = (float)((int32_t)(words[i] << 12) >> 22) - g->dc_i, b = (float)((int32_t)(words[i] << 22) >> 22) - g->dc_q;
		sum += a * a + b * b;
	}
	const float rms = sqrtf(sum * 16.0f / (float)count);
	int shift = 0;
	while (shift < 6 && rms * (float)(64 << shift) < FFT_LEVEL) shift++;
	/* 1. 2048 samples at 30.72 MS/s, by the 20 MHz LTE receiver's filter. */
	uint32_t w[chunk] __attribute__((aligned(16)));
	int in = from / up - 3, at = 5 * (from % up / 4) % groups;
	int16_t *out = room;
	for (int left = points / 4; left;) {
		const int n = left < groups ? left : groups, first = n < groups - at ? n : groups - at;
		memcpy(w, words + in, 4 * (size_t)(count - in < chunk ? count - in : chunk));
		l20_unpack_pie(w, chunk / 4);
		const int16_t *x = l20_resamp_pie((const int16_t *)w, out, l20_resamp_groups[at][0], l20_resamp_step + at, first, 9 - shift);
		if (n > first) x = l20_resamp_pie(x, out + 8 * first, l20_resamp_groups[0][0], l20_resamp_step, n - first, 9 - shift);
		in += (int)(x - (const int16_t *)w) / 2;
		at = (at + n) % groups, out += 8 * n, left -= n;
	}
	/* The mean over the symbol follows slowly; every second sample will do, since nothing lies 15.36 MHz away. */
	const float dc = (float)(32 << shift);
	int32_t i_sum = 0, q_sum = 0;
	for (const int16_t *x = room; x < room + 2 * points; x += 4) i_sum += x[0], q_sum += x[1];
	g->dc_i += 0.25f * ((float)i_sum / (half * dc) - g->dc_i), g->dc_q += 0.25f * ((float)q_sum / (half * dc) - g->dc_q);
	nr_dc_pie(room, points / 4, ((uint32_t)(int)(dc * g->dc_i) & 0xffffU) | (uint32_t)(int)(dc * g->dc_q) << 16);
	/* 2. The offset, the first tone to 0 Hz, and the LO's phase at the symbol's start; then the even tones lie in the first half, the odd ones behind. */
	const float off = -g->cfo_hz / 30.72e6f, turn = (float)((uint64_t)(uint32_t)g->lo_khz * prefix % 30720U) / 30720.0f + off * prefix, step = off - (float)g->tone0 / points;
	nr_turn(room, turn, step, 32000), nr_turn(room + 2 * half, turn + step * half, step, 32000);
	fft2048_rev_sc16(room);
	const uint32_t *even = (const uint32_t *)room, *odd = even + half;
	uint32_t *t = (uint32_t *)tones;
	for (unsigned k = 0; k < 36U * g->cces; k++) {
		const unsigned at = fft_bin(k);
		*t++ = even[at], *t++ = odd[at];
	}
}

/* Is there a message of size bits for rnti in these soft bits? */
static bool message(int16_t *llr, int n, int size, uint16_t rnti, uint8_t *out)
{
	static srsran_crc_t crc;
	if (!crc.order) srsran_crc_init(&crc, 0x1B2B117, 24);
	uint8_t b[24 + NR_WIDE_BITS + 24], *u = b + 24;
	unsigned got = 0;
	nr_polar_read(llr, n, size + 24, u);
	for (int i = 0; i < 24; i++) got = got << 1 | (u[size + i] ^ (i < 8 ? 0U : (unsigned)rnti >> (23 - i) & 1U));
	memset(b, 1, 24);
	if (srsran_crc_checksum(&crc, b, 24 + size) != got) return false;
	memcpy(out, u, (size_t)size);
	return true;
}

enum { each = 108, pilots_each = 18 };	/* soft bits, pilots of a CCE */

/* The soft bits of the CCE at y, whose pilots' sequence is v. */
static void cce_bits(const int16_t *y, const float *v, int16_t *o)
{
	struct ch h[pilots_each];
	float power = 0;
	nr_pilots(y + 2, v, 4, pilots_each, 5, h);
	for (int i = 0; i < pilots_each; i++) power += (h[i].re * h[i].re + h[i].im * h[i].im) * h[i].sure;
	const float scale = 100.0f * pilots_each * 1.41421356f / (power + 1e-9f);
	for (int i = 0; i < pilots_each; i++, y += 8) {
		const float sure = h[i].sure * scale;
		o = nr_soft6(y, h[i].re * sure, h[i].im * sure, o);
	}
}

int nr_wide_find(const struct nr_wide *g, const int16_t *tones, int pci, int slot, uint16_t rnti, const struct nr_try *tries, uint8_t *mem, struct nr_heard *f, float *late)
{
	enum { most = 32 };
	int16_t *llr = (int16_t *)mem, *soft = llr + 1024;
	float *v = (float *)(soft + each * NR_WIDE_CCES);
	struct { float re, im, all; } sum[NR_WIDE_CCES];
	float rank[most];
	uint32_t there = 0;	/* CCEs with their soft bits */
	srsran_sequence_state_t q;
	const uint32_t id = g->id < 0 ? (uint32_t)pci : (uint32_t)g->id;
	srsran_sequence_state_init(&q, (uint32_t)(((uint64_t)(14 * slot + 1) * (2U * id + 1U) << 17) + 2U * id) & 0x7fffffffU);
	srsran_sequence_state_advance(&q, 2U * 3U * (uint32_t)g->block0);
	srsran_sequence_state_gen_f(&q, 1.0f, v, 2U * pilots_each * (uint32_t)g->cces);
	/* Are pilots there? They turn alike from one to the next. */
	for (int c = 0; c < g->cces; c++) {
		const int16_t *p = tones + 144 * c + 2;
		const float *w = v + 2 * pilots_each * c;
		float re = 0, im = 0, all = 0, br = 0, bi = 0;
		for (int i = 0; i < pilots_each; i++, p += 8, w += 2) {
			const float zr = (float)p[0] * w[0] + (float)p[1] * w[1], zi = (float)p[1] * w[0] - (float)p[0] * w[1];
			re += zr * br + zi * bi, im += zi * br - zr * bi, all += zr * zr + zi * zi;
			br = zr, bi = zi;
		}
		sum[c].re = re, sum[c].im = im, sum[c].all = all;
	}
	/* A message has them on all its CCEs: the more of them, the likelier it is this one and not a part of it. */
	int n_tries = 0;
	for (; n_tries < most && tries[n_tries].cces; n_tries++) {
		const int at = tries[n_tries].at, cces = tries[n_tries].cces;
		float re = 0, im = 0, all = 0, least = 1e30f;
		rank[n_tries] = 0;
		if (at + cces > g->cces) continue;
		for (int c = at; c < at + cces; c++) re += sum[c].re, im += sum[c].im, all += sum[c].all, least = fminf(least, sum[c].all);
		if (re * re + im * im < fmaxf(0.06f, 0.3f / (float)cces) * all * all) continue;	/* as nr_dl.c's: noise passes once in some hundred */
		rank[n_tries] = least * (float)cces > 0.2f * all ? sqrtf(re * re + im * im) : 1e-6f * all;
	}
	/* The scrambling starts anew for every message: its bits, kept for the next slot. */
	static uint8_t flip[16 * each / 8];
	static uint32_t flip_seed = ~0U;
	const uint32_t seed = (g->id < 0 ? id : ((uint32_t)rnti << 16) + id) & 0x7fffffffU;
	if (flip_seed != seed) {
		srsran_sequence_state_init(&q, seed);
		for (int i = 0; i < 16 * each; i += 8) {
			float x[8];
			srsran_sequence_state_gen_f(&q, 1.0f, x, 8);
			flip[i / 8] = 0;
			for (int k = 0; k < 8; k++) flip[i / 8] |= (uint8_t)((x[k] < 0) << k);
		}
		flip_seed = seed;
	}
	for (;;) {
		int b = 0;
		for (int i = 1; i < n_tries; i++) if (rank[i] > rank[b]) b = i;
		if (!n_tries || rank[b] <= 0) return 0;
		rank[b] = 0;
		const int at = tries[b].at, cces = tries[b].cces, bits = each * cces, n = bits < 432 ? 256 : 512, run = n / 32;
		for (int c = at; c < at + cces; c++) {
			if (there >> c & 1) continue;
			cce_bits(tones + 144 * c, v + 2 * pilots_each * c, soft + each * c);
			there |= 1U << c;
		}
		for (int k = 0; k < 2 && g->sizes[k]; k++) {
			memset(llr, 0, 2 * (size_t)n);
			const int16_t *x = soft + each * at;
			for (int i = 0, e = bits < n ? n - bits : 0; i < bits;) {	/* a short message lacks the first ones */
				int16_t *to = llr + nr_polar_place(e, n);
				const int stop = run - e % run < bits - i ? run - e % run : bits - i;
				for (int j = 0; j < stop; j++, i++) {
					const int w = -(flip[i / 8] >> i % 8 & 1);
					to[j] = (int16_t)(to[j] + ((x[i] ^ w) - w));	/* four copies of 4096 at most */
				}
				e += stop;
			}
			if (!message(llr, n, g->sizes[k], rnti, f->bits)) continue;
			f->cce = at, f->cces = cces, f->size = g->sizes[k];
			float re = 0, im = 0;
			for (int c = at; c < at + cces; c++) re += sum[c].re, im += sum[c].im;
			if (late) *late = -atan2f(im, re) * 1024.0f / (4.0f * 6.28318531f);
			return 1;
		}
	}
}
