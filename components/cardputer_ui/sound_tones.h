/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The scanner's sounds, computed as they play: no samples in memory. Pure C, host-tested (tests/sound_tones_test.c). */
#ifndef SOUND_TONES_H_
#define SOUND_TONES_H_

#include <stdbool.h>
#include <stdint.h>

enum { SOUND_RATE = 48000 };

enum cp_sound_kind {
	CP_SOUND_START,	/* the start tune */
	CP_SOUND_NEW,	/* a new cell: two quick square notes, the second fades, as a coin in an 8-bit game */
	CP_SOUND_HINT,	/* a suspicious cell: three short beeps, a pause, three more */
	CP_SOUND_ALARM,	/* a serious one: two rising sweeps, as an aircraft's ground warning */
	CP_SOUND_COUNT
};

struct sound_note;
struct sound_tone { const struct sound_note *note; int at; float phase, hz; };

void sound_tone_start(struct sound_tone *t, enum cp_sound_kind kind);
/* The next n samples (silence after the end); false when the sound had ended before them. */
bool sound_tone_fill(struct sound_tone *t, int16_t *out, int n);

#endif
