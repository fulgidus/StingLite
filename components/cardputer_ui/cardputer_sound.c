/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The Cardputer ADV speaker: an ES8311 codec on the system I2C, fed over I2S. The I2S driver and its memory exist only
 * while a sound plays; the caller waits for the end, so nothing plays while the radio records. */
#include "cardputer_internal.h"
#include "cardputer_pins.h"

#if defined(ESP_PLATFORM)

#include <math.h>
#include <string.h>

#include "driver/i2c_master.h"
#include "driver/i2s_std.h"

enum { rate = 48000, chunk = 240 };

struct note { uint16_t hz, ms; };	/* 0 Hz: silence */

static const struct note start[] = {{523, 70}, {659, 70}, {784, 110}, {0, 0}};
static const struct note hint[] = {{880, 80}, {0, 60}, {880, 80}, {0, 0}};
static const struct note alarm[] = {{1175, 110}, {784, 110}, {1175, 110}, {784, 110}, {1175, 160}, {0, 0}};

static i2c_master_dev_handle_t s_codec;

static bool codec(const uint8_t (*regs)[2], int n)
{
	for (int i = 0; i < n; i++)
		if (i2c_master_transmit(s_codec, regs[i], 2, 20) != ESP_OK) return false;
	return true;
}

int cp_sound_init(void)
{
	return cp_i2c_add(CP_CODEC_ADDR, &s_codec) ? 0 : -1;
}

/* A sine with 5 ms ramps, so that the notes do not click. */
static bool play(i2s_chan_handle_t tx, const struct note *n)
{
	int16_t out[chunk][2];
	size_t done;

	/* The codec's analog part has just been switched on: silence until it has settled, or the first notes are lost. */
	memset(out, 0, sizeof(out));
	for (int i = 0; i < 300 * (rate / 1000) / chunk; i++)
		if (i2s_channel_write(tx, out, sizeof(out), &done, 200) != ESP_OK) return false;
	for (; n->ms; n++) {
		const int total = rate / 1000 * n->ms, ramp = rate / 200;
		const float step = 2.0f * (float)M_PI * n->hz / rate;
		float phase = 0;

		for (int at = 0; at < total; at += chunk) {
			for (int i = 0; i < chunk; i++) {
				const int left = total - at - i, edge = at + i < left ? at + i : left;
				const float a = edge <= 0 ? 0 : edge < ramp ? (float)edge / ramp : 1.0f;

				out[i][0] = out[i][1] = (int16_t)(9000.0f * a * sinf(phase));
				phase += step;
				if (phase > 2.0f * (float)M_PI) phase -= 2.0f * (float)M_PI;
			}
			if (i2s_channel_write(tx, out, sizeof(out), &done, 200) != ESP_OK) return false;
		}
	}
	for (int i = 0; i < chunk; i++) out[i][0] = out[i][1] = 0;
	for (int i = 0; i < 6; i++) (void)i2s_channel_write(tx, out, sizeof(out), &done, 200); /* what is still in the DMA */
	return true;
}

enum ui_sound cp_sound(enum cp_sound_kind kind)
{
	enum ui_sound state = UI_SOUND_ERROR;
	/* M5Unified's settings for this board: the clock from BCLK (no MCLK pin), the DAC to the amplifier, 0 dB. */
	static const uint8_t on[][2] = {{0x00, 0x80}, {0x01, 0xB5}, {0x02, 0x18}, {0x0D, 0x01}, {0x12, 0x00}, {0x13, 0x10},
					{0x32, 0xBF}, {0x37, 0x08}};
	static const uint8_t off[][2] = {{0x32, 0x00}, {0x12, 0x02}}; /* volume 0, DAC off */
	i2s_chan_config_t chan = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_AUTO, I2S_ROLE_MASTER);
	const i2s_std_config_t std = {
		.clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(rate),
		.slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO),
		.gpio_cfg = {.mclk = I2S_GPIO_UNUSED, .bclk = CP_I2S_BCLK, .ws = CP_I2S_WS, .dout = CP_I2S_DOUT, .din = I2S_GPIO_UNUSED},
	};
	i2s_chan_handle_t tx = NULL;

	chan.dma_desc_num = 4;
	chan.dma_frame_num = chunk;
	if (s_codec == NULL && cp_sound_init() != 0) return UI_SOUND_CHIP;
	if (i2s_new_channel(&chan, &tx, NULL) != ESP_OK) return UI_SOUND_MEMORY;
	const esp_err_t err = i2s_channel_init_std_mode(tx, &std); /* takes the DMA memory */
	if (err == ESP_ERR_NO_MEM) state = UI_SOUND_MEMORY;
	if (err == ESP_OK && i2s_channel_enable(tx) == ESP_OK) {
		if (!codec(on, sizeof(on) / sizeof(on[0]))) state = UI_SOUND_CHIP;
		else if (play(tx, kind == CP_SOUND_START ? start : kind == CP_SOUND_HINT ? hint : alarm)) state = UI_SOUND_OK;
		(void)codec(off, sizeof(off) / sizeof(off[0]));
		(void)i2s_channel_disable(tx);
	}
	(void)i2s_del_channel(tx);
	return state;
}

#endif
