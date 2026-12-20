/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The verdict LED (verdict_led.h): a WS2812 RGB LED driven with RMT on the SuperMini's GPIO48. */
#include <stddef.h>

#include "scan_verdict.h"
#include "verdict_led.h"

uint32_t verdict_led_rgb(bool any_cell, bool flagged, bool pref_legacy)
{
	if (!any_cell) return 0;
	if (pref_legacy) return 0xff0000;  /* red: legacy priority beats LTE */
	if (flagged) return 0xffa000;      /* amber: soft hints (SIB1/SI/priority/identity) */
	return 0x00ff00;                   /* green: cells heard, nothing odd */
}

#if defined(ESP_PLATFORM)
#include "driver/rmt_tx.h"
#include "esp_err.h"
#include "soc/gpio_num.h"

#define LED_GPIO CONFIG_VERDICT_LED_GPIO
#if LED_GPIO >= 0

static rmt_channel_handle_t g_chan;
static rmt_encoder_handle_t g_enc;
static bool g_ready;

int verdict_led_init(void)
{
	if (g_ready) return 0;
	rmt_tx_channel_config_t c = {
		.gpio_num = (gpio_num_t)LED_GPIO,
		.clk_src = RMT_CLK_SRC_DEFAULT,
		.resolution_hz = 10 * 1000 * 1000, /* 0.1 us per tick */
		.mem_block_symbols = 48,
		.trans_queue_depth = 1,
	};
	esp_err_t e = rmt_new_tx_channel(&c, &g_chan);
	if (e != ESP_OK) return (int)e;
	e = rmt_new_copy_encoder(NULL, &g_enc);
	if (e != ESP_OK) return (int)e;
	e = rmt_enable(g_chan);
	if (e != ESP_OK) return (int)e;
	g_ready = true;
	return 0;
}

/* WS2812 timings (T0H 0.4 us, T0L 0.85 us, T1H 0.8 us, T1L 0.45 us) at 0.1 us ticks; GRB byte order. */
void verdict_led_show(uint32_t rgb)
{
	if (!g_ready) return;
	const uint8_t grb[3] = { (uint8_t)((rgb >> 8) & 0xff), (uint8_t)((rgb >> 16) & 0xff),
				 (uint8_t)(rgb & 0xff) };
	rmt_symbol_word_t sym[24];
	int k = 0;
	for (int b = 0; b < 3; b++)
		for (int bit = 7; bit >= 0; bit--) {
			const int one = (grb[b] >> bit) & 1;
			sym[k].level0 = 1;
			sym[k].duration0 = one ? 8 : 4;
			sym[k].level1 = 0;
			sym[k].duration1 = one ? 4 : 9;
			k++;
		}
	rmt_transmit_config_t tc = { .loop_count = 0 };
	if (rmt_transmit(g_chan, g_enc, sym, sizeof(sym), &tc) == ESP_OK)
		rmt_tx_wait_all_done(g_chan, 100);
}
#else
int verdict_led_init(void) { return 0; }
void verdict_led_show(uint32_t rgb) { (void)rgb; }
#endif
#endif
