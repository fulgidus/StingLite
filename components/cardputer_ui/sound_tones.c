/* SPDX-License-Identifier: AGPL-3.0-or-later */
#include "sound_tones.h"

#include <math.h>

/* from == 0: silence. to: the pitch at the end of a sweep, 0 for a steady note. */
struct sound_note { uint16_t from, to, ms; bool square, fade; };

#define NOTE(hz, len) {.from = (hz), .ms = (len)}
#define REST(len) {.ms = (len)}
#define SWEEP(lo, hi, len) {.from = (lo), .to = (hi), .ms = (len)}
#define END {.ms = 0}
static const struct sound_note start[] = {NOTE(1047, 120), NOTE(1319, 120), NOTE(1568, 120), NOTE(2093, 200), END};
static const struct sound_note coin[] = {{.from = 988, .ms = 80, .square = true}, {.from = 1319, .ms = 420, .square = true, .fade = true}, END};
#define BEEPS NOTE(600, 60), REST(50), NOTE(600, 60), REST(50), NOTE(600, 60)
static const struct sound_note hint[] = {BEEPS, REST(300), BEEPS, END};
static const struct sound_note whoop[] = {SWEEP(500, 1900, 380), REST(90), SWEEP(500, 1900, 380), END};
static const struct sound_note *const sounds[CP_SOUND_COUNT] = {start, coin, hint, whoop};

void sound_tone_start(struct sound_tone *t, enum cp_sound_kind kind)
{
	*t = (struct sound_tone){.note = sounds[kind]};
}

bool sound_tone_fill(struct sound_tone *t, int16_t *out, int n)
{
	const float two_pi = 6.2831853f;
	const int ramp = SOUND_RATE / 250; /* 4 ms at both ends: no clicks */
	int i = 0;

	if (!t->note->ms) return false;
	while (i < n && t->note->ms) {
		const struct sound_note *const s = t->note;
		const int total = SOUND_RATE / 1000 * s->ms;
		/* A sweep rises by the same ratio each sample, as the ear hears pitch. */
		const float rise = s->to ? powf((float)s->to / s->from, 1.0f / (float)total) : 1.0f;

		if (t->at == 0) t->hz = s->from, t->phase = 0;
		for (; i < n && t->at < total; i++, t->at++) {
			const int left = total - 1 - t->at, edge = t->at < left ? t->at : left;
			float a = edge < ramp ? (float)edge / ramp : 1.0f;

			if (s->fade) a *= (float)left / (float)total;
			/* a square wave sounds louder than a sine of its height */
			out[i] = !s->from ? 0 : (int16_t)(a * (s->square ? (t->phase < two_pi / 2 ? 8000.0f : -8000.0f) : 16000.0f * sinf(t->phase)));
			t->phase += two_pi * t->hz / SOUND_RATE;
			if (t->phase >= two_pi) t->phase -= two_pi;
			t->hz *= rise;
		}
		if (t->at == total) t->note++, t->at = 0;
	}
	for (; i < n; i++) out[i] = 0;
	return true;
}
