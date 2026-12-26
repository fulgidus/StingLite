/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The verdict LED (verdict_led.h): a WS2812 RGB LED driven with RMT on the SuperMini's GPIO48. */
#include <stddef.h>

#include "scan_verdict.h"
#include "verdict_led.h"

uint32_t verdict_led_rgb(enum scan_cell_verdict v, bool any_cell, enum verdict_handshake hs)
{
	if (hs == VERDICT_HS_NULL_CIPHER) return VERDICT_LED_RED;
	if (!any_cell) return VERDICT_LED_OFF;
	switch (v) {
	case SCAN_CELL_CIPHER_STRIPPED:
	case SCAN_CELL_IDENTITY_ASKED:
	case SCAN_CELL_REDIRECT:
	case SCAN_CELL_DOWNGRADE:
		return VERDICT_LED_RED;
	case SCAN_CELL_LEGACY_ONLY:
	case SCAN_CELL_HINT:
		return VERDICT_LED_AMBER;
	default:
		break;
	}
	if (hs == VERDICT_HS_CLEAN) return VERDICT_LED_BLUE;
	if (v == SCAN_CELL_NOT_READ) return VERDICT_LED_WHITE; /* nothing odd, but not every cell was read */
	return VERDICT_LED_GREEN;                    /* cells heard and read, nothing odd */
}

/* The startup rainbow: hue from 0 to 360 degrees over VERDICT_STEP_STARTUP steps (a fast sweep, red ->
 * yellow -> green -> cyan -> blue -> magenta, once). 12 steps of 30 degrees at value 0x40: each step a
 * distinct colour (hue_rgb is exact at the 60-degree corners). */
static uint32_t hue_rgb(unsigned deg)
{
	const unsigned h = deg % 360, f60 = h / 60, s60 = h % 60;
	const unsigned v = 0x40, up = v * s60 / 60, dn = v * (60 - s60) / 60;
	switch (f60) {
	case 0: return v << 16 | up << 8;              /* R=V, G=up, B=0 */
	case 1: return dn << 16 | v << 8;              /* R=dn, G=V, B=0 */
	case 2: return v << 8 | up;                    /* R=0, G=V, B=up */
	case 3: return dn << 8 | v;                    /* R=0, G=dn, B=V */
	case 4: return up << 16 | v;                   /* R=up, G=0, B=V */
	default: return v << 16 | dn;                  /* R=V, G=0, B=dn */
	}
}

struct verdict_step verdict_led_rainbow(int i)
{
	struct verdict_step s = { hue_rgb((unsigned)i * (360U / VERDICT_STEP_STARTUP)), VERDICT_STEP_MS };
	return s;
}

int verdict_led_plan(enum scan_cell_verdict vv, bool any_cell, enum verdict_handshake hs,
		     struct verdict_step out[2])
{
	const uint32_t v = verdict_led_rgb(vv, any_cell, hs);
	out[0].rgb = v;
	out[0].ms = 0; /* steady: until the next scan */
	if (hs == VERDICT_HS_CLEAN) {
		out[0].rgb = VERDICT_LED_BLUE;
		out[0].ms = VERDICT_STEP_BLUE_SECONDS * 1000;
		out[1].rgb = v;
		out[1].ms = 0;
		return 2;
	}
	return 1;
}

#if defined(ESP_PLATFORM)
#include "driver/rmt_tx.h"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "soc/gpio_num.h"

#ifndef CONFIG_VERDICT_LED_GPIO
#define CONFIG_VERDICT_LED_GPIO -1 /* apps that do not carry the cell_scan Kconfig: no LED */
#endif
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

void verdict_led_startup(void)
{
	for (int i = 0; i < VERDICT_STEP_STARTUP; i++) {
		const struct verdict_step s = verdict_led_rainbow(i);
		verdict_led_show(s.rgb);
		vTaskDelay(pdMS_TO_TICKS(s.ms));
	}
	verdict_led_show(VERDICT_LED_OFF);
}

void verdict_led_run(enum scan_cell_verdict v, bool any_cell, enum verdict_handshake hs)
{
	struct verdict_step steps[2];
	const int n = verdict_led_plan(v, any_cell, hs, steps);
	for (int i = 0; i < n; i++) {
		verdict_led_show(steps[i].rgb);
		if (steps[i].ms) vTaskDelay(pdMS_TO_TICKS(steps[i].ms));
	}
}
#else
int verdict_led_init(void) { return 0; }
void verdict_led_show(uint32_t rgb) { (void)rgb; }
void verdict_led_startup(void) {}
void verdict_led_run(enum scan_cell_verdict v, bool any_cell, enum verdict_handshake hs)
{
	(void)v; (void)any_cell; (void)hs;
}
#endif
#endif
