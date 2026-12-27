/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* From raw 16 MS/s words to a symbol's tones: 8-tap polyphase to 15.36 MS/s (24/25) with the 20 MHz receiver's vector kernels,
 * the frequency offset and NR's symbol phase (38.211 5.4) in one rotation, LTE's 1024 point FFT. */
#include <math.h>
#include <string.h>

#include <esp_sdr/esp_sdr_rx.h>

#include "nr_dl_priv.h"
#include "nr_dl.h"
#include "nr_ul.h"	/* nr_phasors() */

enum { groups = 24, inputs = 12, chunk = 112, up = 24, down = 25 };	/* 4 outputs a group; the filter repeats after 6 groups */
static int16_t taps[groups + 1][inputs][8] __attribute__((aligned(16)));	/* the kernel loads one vector ahead */
static int32_t steps[groups];

void nr_front_init(void)
{
	for (int g = 0; g < groups; g++) {
		const int phase = 4 * (g % 6);
		for (int j = 0; j < 4; j++) {
			const float at = 3.0f + (float)(phase + down * j) / (float)up;
			float c[inputs], sum = 0;
			for (int i = 0; i < inputs; i++) {
				const float d = (float)i - at, w = fabsf(d) < 4.0f ? cosf((float)M_PI * d / 8.0f) : 0.0f;
				sum += c[i] = (fabsf(d) < 1e-4f ? 1.0f : sinf((float)M_PI * d) / ((float)M_PI * d)) * w * w;
			}
			for (int i = 0; i < inputs; i++) taps[g][i][2 * j] = taps[g][i][2 * j + 1] = (int16_t)lrintf(16384.0f * c[i] / sum);
		}
		steps[g] = 4 * (4 + (g % 6 == 5)) - 4 * inputs;
	}
}

static int body(int l) { return 80 + 1096 * l + (l >= 7 ? 8 : 0); }	/* symbol l's first sample after its prefix, at 15.36 MS/s */

int nr_symbol_end(const struct nr_dl_slot *s, int l) { return ((s->start & ~3) + body(l) + 1024) * down / up + inputs; }

void nr_phasors(int16_t *out, int n, float a, float phase, float step)
{
	float re = a * cosf(6.28318531f * phase), im = a * sinf(6.28318531f * phase);
	const float wr = cosf(6.28318531f * step), wi = sinf(6.28318531f * step);
	for (int i = 0; i < n; i++) {
		out[2 * i] = (int16_t)re, out[2 * i + 1] = (int16_t)im;
		const float t = re * wr - im * wi;
		im = re * wi + im * wr, re = t;
	}
}

void nr_turn(int16_t *x, float turn, float step, float gain)
{
	int16_t fine[32] __attribute__((aligned(16)));
	uint32_t coarse[65];
	nr_phasors(fine, 16, 32767.0f, 0, step);
	nr_phasors((int16_t *)coarse, 64, gain, turn, 16 * step);
	const struct pie_rotate_job job = {x, 64, 0, coarse, fine, 15};
	pie_rotate_core(&job);
}

void nr_dl_tones(const struct nr_dl_slot *s, const uint32_t *words, int l, int16_t *room, int16_t *tones)
{
	/* 1. 1024 samples. Every symbol starts at the same phase of the filter: body() is a multiple of 8. */
	uint32_t w[chunk] __attribute__((aligned(16)));
	const int from = ((s->start & ~3) + body(l)) * down;
	int at = from / up - 3, g = from % up / 4;
	int16_t *out = room;
	for (int left = 256; left; g = 0) {
		const int n = left < groups - g ? left : groups - g;
		int have = s->count - at < chunk ? s->count - at : chunk;
		if (have < 0) have = 0;
		const int from_ring = (int)((s->first + (uint32_t)at) % ESP_SDR_RX_RING), one = have < (int)ESP_SDR_RX_RING - from_ring ? have : (int)ESP_SDR_RX_RING - from_ring;
		memcpy(w, words + from_ring, 4 * (size_t)one);
		memcpy(w + one, words, 4 * (size_t)(have - one));
		memset(w + have, 0, 4 * (size_t)(chunk - have));
		l20_unpack_pie(w, chunk / 4);
		at += (int)(l20_resamp_pie((const int16_t *)w, out, taps[g][0], steps + g, n, 9 - s->shift) - (const int16_t *)w) / 2;
		out += 8 * n;
		left -= n;
	}
	const float dc = (float)(32 << s->shift);
	if (s->dc_i != 0 || s->dc_q != 0) nr_dc_pie(room, 256, ((uint32_t)(int)(dc * s->dc_i) & 0xffffU) | (uint32_t)(int)(dc * s->dc_q) << 16);
	/* 2. The offset, the first tone to 0 Hz, and the LO's cycles up to the symbol's start: NR starts every symbol with phase 0 at the RF. */
	const float step = -s->cfo_hz / 15.36e6f;
	nr_turn(room, (float)((uint64_t)(uint32_t)s->lo_khz * (uint32_t)body(l) % 15360U) / 15360.0f + step * (float)body(l), step - (float)s->tone0 / 1024.0f, 32000.0f);
	/* 3. */
	fft1024_rev_sc16(room);
	fft1024_tones(room, tones, NR_TONES / 32, fft_rev5);
}

/* By the 1067 words of symbol 0 behind its prefix (the control channel, on all tones): how far the samples can be shifted up (as l20_shift()),
 * and the mean, which moves while the board warms up: left in, it makes an empty slot look like a message. All tones but the LO's cancel. */
void nr_front_shift(struct nr_dl_slot *s, const uint32_t *words)
{
	enum { looks = 256, whole = 1067 };
	int32_t i = 0, q = 0;
	for (int k = 0; k < whole; k++) i += (int32_t)(words[k] << 12) >> 22, q += (int32_t)(words[k] << 22) >> 22;
	const float mi = (float)i / whole, mq = (float)q / whole, di = mi - s->dc_i, dq = mq - s->dc_q;
	float sum = 0;
	for (int k = 0; k < looks; k++) {
		const uint32_t w = words[4 * k];
		const float a = (float)((int32_t)(w << 12) >> 22) - mi, b = (float)((int32_t)(w << 22) >> 22) - mq;
		sum += a * a + b * b;
	}
	const float rms = sqrtf(sum / (2 * looks)), part = di * di + dq * dq > 0.1f * rms * rms ? 1.0f : 0.25f;	/* no signal's own mean is so large: it has jumped */
	s->dc_i += part * di, s->dc_q += part * dq;
	const float most = fmaxf(fabsf(s->dc_i), fabsf(s->dc_q));	/* it is taken away after the shift */
	for (s->shift = 0; s->shift < 6 && rms * (float)(64 << s->shift) < FFT_LEVEL && most * (float)(64 << s->shift) < 24000.0f;) s->shift++;
}

/* The mean, and the shift by all of the words. */
void nr_front_level(struct nr_dl_slot *s, const uint32_t *words, int count)
{
	int32_t i = 0, q = 0;
	uint64_t sum = 0;
	for (int k = 0; k < count; k++) {
		const int a = (int32_t)(words[k] << 12) >> 22, b = (int32_t)(words[k] << 22) >> 22;
		i += a, q += b, sum += (uint32_t)(a * a + b * b);
	}
	s->dc_i = (float)i / (float)count, s->dc_q = (float)q / (float)count;
	const float rms = sqrtf((float)sum / (float)(2 * count));
	for (s->shift = 0; s->shift < 6 && rms * (float)(64 << s->shift) < FFT_LEVEL;) s->shift++;
}
