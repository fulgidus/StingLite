/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The Cardputer ADV speaker: an ES8311 codec on the system I2C, fed over I2S. The I2S channel and its small DMA memory
 * are taken once, at the start; its clock runs only while a sound plays, and the caller waits for the end, so nothing
 * plays while the radio records. */
#include "cardputer_internal.h"
#include "cardputer_pins.h"

#if defined(ESP_PLATFORM)

#include <math.h>

#include "driver/i2c_master.h"
#include "driver/i2s_std.h"

enum { rate = 48000, chunk = 120, buffers = 4, settle_ms = 300 };

struct note { uint16_t hz, ms; };	/* 0 Hz: silence */

/* High notes: the speaker is tiny. */
static const struct note start[] = {{1047, 120}, {1319, 120}, {1568, 120}, {2093, 200}, {0, 0}};
static const struct note hint[] = {{1760, 120}, {0, 80}, {1760, 120}, {0, 0}};
static const struct note alarm[] = {{2349, 130}, {1568, 130}, {2349, 130}, {1568, 130}, {2349, 200}, {0, 0}};

static i2c_master_dev_handle_t s_codec;
static i2s_chan_handle_t s_tx;
static bool s_settled;	/* the codec's analog part has been on for settle_ms */

static bool codec(const uint8_t (*regs)[2], int n)
{
	for (int i = 0; i < n; i++)
		if (i2c_master_transmit(s_codec, regs[i], 2, 20) != ESP_OK) return false;
	return true;
}

static bool codec_reads(uint8_t reg, uint8_t want)
{
	uint8_t v = 0;

	return i2c_master_transmit_receive(s_codec, &reg, 1, &v, 1, 20) == ESP_OK && v == want;
}

static enum ui_sound reserve(void)
{
	i2s_chan_config_t chan = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_AUTO, I2S_ROLE_MASTER);
	const i2s_std_config_t std = {
		.clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(rate),
		.slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO),
		.gpio_cfg = {.mclk = I2S_GPIO_UNUSED, .bclk = CP_I2S_BCLK, .ws = CP_I2S_WS, .dout = CP_I2S_DOUT, .din = I2S_GPIO_UNUSED},
	};

	if (s_codec == NULL && !cp_i2c_add(CP_CODEC_ADDR, &s_codec)) return UI_SOUND_CHIP;
	if (s_tx != NULL) return UI_SOUND_OK;
	chan.dma_desc_num = buffers;
	chan.dma_frame_num = chunk;
	chan.auto_clear_after_cb = true; /* silence, not the last buffer again, when the writer is late */
	esp_err_t err = i2s_new_channel(&chan, &s_tx, NULL);
	if (err != ESP_OK) {
		s_tx = NULL;
	} else if ((err = i2s_channel_init_std_mode(s_tx, &std)) != ESP_OK) {
		(void)i2s_del_channel(s_tx);
		s_tx = NULL;
	}
	return err == ESP_OK ? UI_SOUND_OK : err == ESP_ERR_NO_MEM ? UI_SOUND_MEMORY : UI_SOUND_ERROR;
}

int cp_sound_init(void) { return reserve() == UI_SOUND_OK ? 0 : -1; }

/* A sine with 5 ms ramps, so that the notes do not click. */
static bool play(const struct note *n)
{
	int16_t out[chunk][2];
	size_t done;

	for (; n->ms; n++) {
		const int total = rate / 1000 * n->ms, ramp = rate / 200;
		const float step = 2.0f * (float)M_PI * n->hz / rate;
		float phase = 0;

		for (int at = 0; at < total; at += chunk) {
			for (int i = 0; i < chunk; i++) {
				const int left = total - at - i, edge = at + i < left ? at + i : left;
				const float a = edge <= 0 ? 0 : edge < ramp ? (float)edge / ramp : 1.0f;

				out[i][0] = out[i][1] = (int16_t)(16000.0f * a * sinf(phase));
				phase += step;
				if (phase > 2.0f * (float)M_PI) phase -= 2.0f * (float)M_PI;
			}
			if (i2s_channel_write(s_tx, out, sizeof(out), &done, 200) != ESP_OK) return false;
		}
	}
	return true;
}

static bool silence(int ms)
{
	const struct note quiet[] = {{0, (uint16_t)ms}, {0, 0}};

	return play(quiet);
}

enum ui_sound cp_sound(enum cp_sound_kind kind)
{
	/* M5Unified's settings for this board: the clock from BCLK (no MCLK pin), the DAC to the amplifier, 0 dB. */
	static const uint8_t on[][2] = {{0x00, 0x80}, {0x01, 0xB5}, {0x02, 0x18}, {0x0D, 0x01}, {0x12, 0x00}, {0x13, 0x10},
					{0x32, 0xBF}, {0x37, 0x08}};
	static const uint8_t mute[][2] = {{0x32, 0x00}}; /* the analog part stays on: it needs time to settle again */
	enum ui_sound state = reserve();

	if (state != UI_SOUND_OK) return state;
	if (i2s_channel_enable(s_tx) != ESP_OK) return UI_SOUND_ERROR;
	/* 0xFD, 0xFE: the chip's number, 8311 */
	if (!codec(on, sizeof(on) / sizeof(on[0])) || !codec_reads(0xFD, 0x83) || !codec_reads(0xFE, 0x11) || !codec_reads(0x32, 0xBF)) {
		state = UI_SOUND_CHIP;
	} else if (!silence(s_settled ? 40 : settle_ms) ||
		   !play(kind == CP_SOUND_START ? start : kind == CP_SOUND_HINT ? hint : alarm) || !silence(20)) {
		state = UI_SOUND_ERROR;
	} else {
		s_settled = true;
	}
	(void)codec(mute, sizeof(mute) / sizeof(mute[0]));
	(void)i2s_channel_disable(s_tx);
	return state;
}

#endif
