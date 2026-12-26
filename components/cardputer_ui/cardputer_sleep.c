/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The pause between two scans: the chip sleeps on its own timer, no clock chip needed. G0 (an RTC pin) wakes it too. In
 * light sleep the memory stays and the program goes on after the call; from deep sleep the board starts again. */
#include "cardputer_internal.h"
#include "cardputer_pins.h"

#if defined(ESP_PLATFORM)

#include "driver/gpio.h"
#include "driver/rtc_io.h"
#include "esp_sleep.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

enum cp_woke cp_woke(void)
{
	const uint32_t by = esp_sleep_get_wakeup_causes();

	return by & BIT(ESP_SLEEP_WAKEUP_EXT1) ? CP_WOKE_BUTTON : by & BIT(ESP_SLEEP_WAKEUP_TIMER) ? CP_WOKE_TIMER : CP_WOKE_UNKNOWN;
}

enum cp_woke cp_sleep(uint32_t seconds, bool deep)
{
	enum cp_woke by = CP_WOKE_UNKNOWN;

	cp_display_sleep(true);
	if (deep) cp_sound_off(); /* the pins let go then; turning it off can click once itself, so not for light sleep */
	for (int i = 0; i < 100 && gpio_get_level(CP_BTN_G0) == 0; i++) vTaskDelay(pdMS_TO_TICKS(20)); /* still held: it would wake at once */
	(void)rtc_gpio_pullup_en(CP_BTN_G0);
	(void)rtc_gpio_pulldown_dis(CP_BTN_G0);
	(void)esp_sleep_pd_config(ESP_PD_DOMAIN_RTC_PERIPH, ESP_PD_OPTION_ON); /* the pull-up's */
	if (esp_sleep_enable_timer_wakeup((uint64_t)seconds * 1000000U) == ESP_OK) {
		(void)esp_sleep_enable_ext1_wakeup_io(1ULL << CP_BTN_G0, ESP_EXT1_WAKEUP_ANY_LOW);
		if (deep) esp_deep_sleep_start();
		(void)esp_sleep_pd_config(ESP_PD_DOMAIN_MODEM, ESP_PD_OPTION_ON); /* the radio's registers stay */
		esp_sleep_enable_gpio_switch(false); /* the pins stay as they are: a floating I2S pin clicks in the speaker */
		if (esp_light_sleep_start() == ESP_OK) by = cp_woke();
		esp_sleep_enable_gpio_switch(true);
		(void)esp_sleep_pd_config(ESP_PD_DOMAIN_MODEM, ESP_PD_OPTION_AUTO);
		(void)esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_ALL);
	}
	(void)rtc_gpio_deinit(CP_BTN_G0); /* a plain input again */
	for (int i = 0; i < 100 && gpio_get_level(CP_BTN_G0) == 0; i++) vTaskDelay(pdMS_TO_TICKS(20));
	(void)cp_btn_init();
	(void)cp_btn_hit(); /* the press that woke it is not a key */
	cp_display_sleep(false);
	return by;
}

#endif
