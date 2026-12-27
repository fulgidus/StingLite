/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The speech side of the test call: a task of the lowest priority that codes and decodes a frame every 20 ms (AMR 4.75), so that it only gets the time
 * the radio leaves. No microphone and no loudspeaker: it says a made-up voice, and what it hears is only measured. CONFIG_AMR_NB. */
#ifndef VOICE_H_
#define VOICE_H_
#include <stdbool.h>
#include <stdint.h>

struct nr_call;
struct voice_stats {
	uint32_t frames, late;		/* coded; begun over 20 ms after their time, because the radio had the processor */
	uint32_t behind;		/* the last one, ms; growing: the processor does not suffice */
	uint32_t heard, missing;	/* frames that came, that did not */
	uint32_t us, most_us;		/* coding and decoding a frame, with everything that came between: the mean, the longest */
	uint32_t level;			/* of what was heard last: the mean of the samples' amounts */
	uint32_t stack;			/* never used, bytes */
};
/* The load alone, without a call: ECHO codes and decodes the own frames, TALK only codes, as a two-way radio does while its key is pressed. */
enum voice_mode { VOICE_CALL, VOICE_ECHO, VOICE_TALK };
/* core: where the radio has most to spare. 0 or -ENOMEM. */
int voice_start(int core, enum voice_mode mode);
void voice_stop(void);
/* Often, in the phone's task (the one all nr_call_*() belong to): frames to and from the call. */
void voice_turn(struct nr_call *call);
void voice_read(struct voice_stats *s);
#endif
