/* SPDX-License-Identifier: AGPL-3.0-or-later */
#include "voice.h"

#include <errno.h>
#include <stdlib.h>
#include <string.h>

#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "interf_dec.h"
#include "interf_enc.h"
#include "nr_call.h"

enum { samples = 160, coded = NR_CALL_FRAME + 1, stack_bytes = 12288 /* the coder alone: 7968 at most, measured */, waiting = 4, first_byte = 0x04 };	/* AMR 4.75, a good frame (RFC 4867) */
struct frame { bool here; uint8_t bytes[NR_CALL_FRAME]; };

static struct {
	void *coder, *decoder;
	QueueHandle_t up, down;
	TaskHandle_t task;
	volatile bool run;
	enum voice_mode mode;
	struct voice_stats s;
	uint64_t us;
	uint32_t noise, at, pulse;
	int32_t mouth[2];
} v;

#ifdef VOICE_SPEECH
extern const int16_t speech_begin[] asm("_binary_speech_raw_start"), speech_end[] asm("_binary_speech_raw_end");
static void say(int16_t *pcm)
{
	if (speech_begin + v.at + samples > speech_end) v.at = 0;
	memcpy(pcm, speech_begin + v.at, samples * sizeof(*pcm)), v.at += samples;
}
#else
/* A vowel of a sort: pulses of 100 to 160 Hz and a little noise through one resonance at 600 Hz, louder and softer three times a second. */
static void say(int16_t *pcm)
{
	for (int i = 0; i < samples; i++, v.at++) {
		const uint32_t beat = v.at % 2667U, loud = beat < 1333U ? beat : 2667U - beat;
		v.noise = v.noise * 69069U + 1U;
		int32_t in = (int32_t)(v.noise >> 25) - 64;
		if (++v.pulse >= 50U + loud / 44U) v.pulse = 0, in += 3000;
		const int32_t out = in + (v.mouth[0] * 1690 - v.mouth[1] * 922) / 1024;
		v.mouth[1] = v.mouth[0], v.mouth[0] = out;
		pcm[i] = (int16_t)(out * (int32_t)loud / 1333);
	}
}
#endif

static void speech(void *arg)
{
	int64_t due = esp_timer_get_time();
	(void)arg;
	while (v.run) {
		int16_t pcm[samples];
		uint8_t frame[32] = {0};
		struct frame up, down = {0};
		const int64_t behind = esp_timer_get_time() - due;	/* below 0: a little early, the ticks are whole milliseconds */
		v.s.behind = behind > 0 ? (uint32_t)(behind / 1000) : 0;
		if (behind > 20000) v.s.late++;
		const int64_t t = esp_timer_get_time();
		say(pcm);
		(void)Encoder_Interface_Encode(v.coder, MR475, pcm, frame, 1);	/* writes over pcm */
		memcpy(up.bytes, frame + 1, NR_CALL_FRAME), up.here = true;
		if (v.mode == VOICE_ECHO) down = up;
		if (v.mode == VOICE_CALL) (void)xQueueSend(v.up, &up, 0), (void)xQueueReceive(v.down, &down, 0);
		frame[0] = first_byte;
		memcpy(frame + 1, down.bytes, NR_CALL_FRAME);
		if (v.mode != VOICE_TALK) Decoder_Interface_Decode(v.decoder, frame, pcm, !down.here);
		uint32_t sum = 0;
		for (int i = 0; i < samples; i++) sum += (uint32_t)abs(pcm[i]);
		const uint32_t us = (uint32_t)(esp_timer_get_time() - t);
		v.s.level = sum / samples, v.us += us, v.s.frames++;
		if (us > v.s.most_us) v.s.most_us = us;
		*(down.here ? &v.s.heard : &v.s.missing) += 1;
		due += 1000 * NR_CALL_MS;
		const int64_t left = due - esp_timer_get_time();
		if (left > 0) vTaskDelay(pdMS_TO_TICKS((uint32_t)left / 1000U));
		else if (v.s.frames % 50U == 0) vTaskDelay(2);	/* the idle task must run now and then, or the watchdog resets the board */
	}
	v.task = NULL;
	vTaskDelete(NULL);
}

int voice_start(int core, enum voice_mode mode)
{
	voice_stop();
	memset(&v.s, 0, sizeof(v.s));
	v.us = 0, v.mode = mode, v.run = true;
	if (!v.up) v.up = xQueueCreate(waiting, sizeof(struct frame)), v.down = xQueueCreate(waiting, sizeof(struct frame));
	if (v.up && v.down) xQueueReset(v.up), xQueueReset(v.down);
	if (!v.coder) v.coder = Encoder_Interface_init(0);
	if (!v.decoder) v.decoder = Decoder_Interface_init();
	return v.up && v.down && v.coder && v.decoder && xTaskCreatePinnedToCore(speech, "voice", stack_bytes, NULL, tskIDLE_PRIORITY + 1, &v.task, core) == pdPASS ? 0 : -ENOMEM;
}

void voice_stop(void)
{
	v.run = false;
	while (v.task) vTaskDelay(1);
}

void voice_turn(struct nr_call *call)
{
	struct frame f;
	while (v.up && v.run && v.mode == VOICE_CALL && xQueueReceive(v.up, &f, 0) == pdTRUE) {	/* each frame said is also the time for one to hear */
		nr_call_talk(call, f.bytes);
		f.here = nr_call_listen(call, f.bytes);
		(void)xQueueSend(v.down, &f, 0);
	}
}

void voice_read(struct voice_stats *s)
{
	*s = v.s;
	s->us = v.s.frames ? (uint32_t)(v.us / v.s.frames) : 0;
	s->stack = v.task ? uxTaskGetStackHighWaterMark(v.task) : 0;
}
