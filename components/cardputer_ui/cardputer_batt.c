/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The Cardputer ADV battery: the battery voltage divider on ADC1 channel 10 (CP_BATT_ADC), sampled every
 * 2 s (average of 8 oneshot reads), mapped linearly 3.3 V -> 0 %, 4.2 V -> 100 %. There is no documented
 * charger-status pin on the ADV board: charging is a heuristic (the voltage rose by at least 30 mV over
 * the last ~30 s, or a USB cable is present) behind cp_charging_now() so it can be swapped. */
#include <stdbool.h>
#include <stdint.h>

#include "cardputer_internal.h"
#include "cardputer_pins.h"

#if defined(ESP_PLATFORM)

#include "esp_adc/adc_oneshot.h"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

enum {
	BATT_RATIO_X2 = 2,          /* 2:1 divider (measure on the board; the single place to change) */
	BATT_MV_MIN = 3300,         /* 0 % */
	BATT_MV_MAX = 4200,         /* 100 % */
	BATT_SAMPLES = 8,
	BATT_PERIOD_MS = 2000,
	BATT_RISE_MV = 30,          /* a rise this large over the window means charging */
	BATT_WINDOW_SAMPLES = 15,   /* 15 * 2 s = 30 s */
};

static adc_oneshot_unit_handle_t s_unit;
static adc_channel_t s_ch;
static volatile int s_pct = -1;
static volatile bool s_charging;

static int batt_mv_read(void)
{
	int sum = 0, raw = 0;

	for (int i = 0; i < BATT_SAMPLES; i++) {
		if (adc_oneshot_read(s_unit, s_ch, &raw) != ESP_OK) return -1;
		sum += raw;
	}
	/* 12-bit, 12 dB attenuation: the raw value spans ~0..4095 over ~0..3.1 V at the pin. */
	const int pin_mv = (sum / BATT_SAMPLES) * 3100 / 4095;

	return pin_mv * BATT_RATIO_X2;
}

static int pct_of_mv(int mv)
{
	int pct;

	if (mv <= BATT_MV_MIN) return 0;
	if (mv >= BATT_MV_MAX) return 100;
	pct = (mv - BATT_MV_MIN) * 100 / (BATT_MV_MAX - BATT_MV_MIN);
	return pct < 0 ? 0 : pct > 100 ? 100 : pct;
}

static void batt_task(void *arg)
{
	int hist[BATT_WINDOW_SAMPLES] = {0};
	int idx = 0, filled = 0;

	(void)arg;
	for (;;) {
		const int mv = batt_mv_read();

		if (mv > 0) {
			s_pct = pct_of_mv(mv);
			hist[idx] = mv;            /* the slot about to be overwritten holds the oldest sample */
			idx = (idx + 1) % BATT_WINDOW_SAMPLES;
			if (filled < BATT_WINDOW_SAMPLES) filled++;
			if (filled >= BATT_WINDOW_SAMPLES) s_charging = (mv - hist[idx]) >= BATT_RISE_MV;
		}
		vTaskDelay(pdMS_TO_TICKS(BATT_PERIOD_MS));
	}
}

int cp_batt_init(void)
{
	adc_unit_t unit = ADC_UNIT_1;

	if (s_unit) return 0;
	adc_oneshot_unit_init_cfg_t u = {.unit_id = ADC_UNIT_1};
	if (adc_oneshot_new_unit(&u, &s_unit) != ESP_OK) return -1;
	/* ADC1 channel 10 is the Cardputer ADV's battery divider (CP_BATT_ADC = GPIO10). */
	if (adc_oneshot_io_to_channel(CP_BATT_ADC, &unit, &s_ch) != ESP_OK) unit = ADC_UNIT_1;
	if (unit != ADC_UNIT_1) return -2;
	adc_oneshot_chan_cfg_t c = {.atten = ADC_ATTEN_DB_12, .bitwidth = ADC_BITWIDTH_DEFAULT};
	if (adc_oneshot_config_channel(s_unit, s_ch, &c) != ESP_OK) return -3;
	if (xTaskCreatePinnedToCore(batt_task, "cp_batt", 3072, NULL, 3, NULL, 0) != pdPASS) return -4;
	return 0;
}

int cp_batt_pct(void)
{
	const int p = s_pct;

	return p < 0 ? 0 : p;
}

bool cp_batt_charging(void)
{
	return s_charging;
}

#else /* !ESP_PLATFORM */

int cp_batt_init(void) { return -1; }
int cp_batt_pct(void) { return 0; }
bool cp_batt_charging(void) { return false; }

#endif
