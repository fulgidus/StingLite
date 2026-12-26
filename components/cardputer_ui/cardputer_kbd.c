/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The Cardputer ADV keyboard: a TCA8418 keypad controller at 0x34 on the system I2C (SDA=G8, SCL=G9), polled.
 * KEY_LCK_EC holds how many events are queued, KEY_EVENT_A hands them out; kbd_decode.c turns them into keys. */
#include <stdbool.h>
#include <stdint.h>

#include "cardputer_internal.h"
#include "cardputer_pins.h"
#include "kbd_decode.h"

#if defined(ESP_PLATFORM)

#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_timer.h"

static const char *TAG = "cp_kbd";

enum {
	TCA_REG_CFG = 0x01,
	TCA_REG_INT_STAT = 0x02,
	TCA_REG_KEY_LCK_EC = 0x03,
	TCA_REG_KEY_EVENT_A = 0x04,
	TCA_REG_KP_GPIO1 = 0x1D,     /* the matrix: rows, columns 0-7, columns 8-9 */
	TCA_REG_GPI_EM1 = 0x20,      /* pins outside the matrix that queue events: none */
	TCA_CFG_VALUE = 0x01,        /* INT on key events */
};

static struct kbd_mods s_mods;
static i2c_master_bus_handle_t s_bus;
static i2c_master_dev_handle_t s_dev;
static bool s_ready;

static esp_err_t reg_write(uint8_t reg, uint8_t val)
{
	const uint8_t b[2] = {reg, val};

	return i2c_master_transmit(s_dev, b, 2, 20);
}

static esp_err_t reg_read(uint8_t reg, uint8_t *val, size_t n)
{
	return i2c_master_transmit_receive(s_dev, &reg, 1, val, n, 20);
}

/* G0, the button on the side: an interrupt keeps a press that comes while the radio records. It is the boot pin
 * only at reset; here it is an input and is never driven. */
static struct btn s_btn;
static volatile bool s_btn_hit;

static void btn_isr(void *arg)
{
	(void)arg;
	if (btn_edge(&s_btn, (uint32_t)(esp_timer_get_time() / 1000), gpio_get_level(CP_BTN_G0) == 0)) s_btn_hit = true;
}

int cp_btn_init(void)
{
	const gpio_config_t io = {
		.pin_bit_mask = 1ULL << CP_BTN_G0,
		.mode = GPIO_MODE_INPUT,
		.pull_up_en = GPIO_PULLUP_ENABLE,
		.intr_type = GPIO_INTR_ANYEDGE,
	};
	esp_err_t rc = gpio_install_isr_service(0);

	if (rc != ESP_OK && rc != ESP_ERR_INVALID_STATE) return -1; /* INVALID_STATE: already there */
	if (gpio_config(&io) != ESP_OK || gpio_isr_handler_add(CP_BTN_G0, btn_isr, NULL) != ESP_OK) return -2;
	return 0;
}

bool cp_btn_hit(void)
{
	if (!s_btn_hit) return false;
	s_btn_hit = false;
	return true;
}

int cp_kbd_init(void)
{
	if (s_ready) return 0;

	i2c_master_bus_config_t bus_cfg = {
		.i2c_port = -1,              /* auto-select */
		.sda_io_num = CP_KBD_SDA,
		.scl_io_num = CP_KBD_SCL,
		.clk_source = I2C_CLK_SRC_DEFAULT,
		.glitch_ignore_cnt = 7,
		.flags.enable_internal_pullup = true,
	};
	if (i2c_new_master_bus(&bus_cfg, &s_bus) != ESP_OK) return -1;
	i2c_device_config_t dev_cfg = {
		.dev_addr_length = I2C_ADDR_BIT_LEN_7,
		.device_address = CP_KBD_ADDR,
		.scl_speed_hz = 400000,
	};
	if (i2c_master_bus_add_device(s_bus, &dev_cfg, &s_dev) != ESP_OK) return -2;
	if (i2c_master_probe(s_bus, CP_KBD_ADDR, 50) != ESP_OK) {
		ESP_LOGW(TAG, "no TCA8418 at 0x%02x", CP_KBD_ADDR);
		return -3;
	}
	if (reg_write(TCA_REG_CFG, TCA_CFG_VALUE) != ESP_OK) return -4;
	/* 7 rows x 8 columns; the chip starts with every pin a GPIO, and the launcher may leave its own setup. */
	static const uint8_t setup[][2] = {
		{TCA_REG_KP_GPIO1, 0x7F}, {TCA_REG_KP_GPIO1 + 1, 0xFF}, {TCA_REG_KP_GPIO1 + 2, 0},
		{TCA_REG_GPI_EM1, 0}, {TCA_REG_GPI_EM1 + 1, 0}, {TCA_REG_GPI_EM1 + 2, 0},
	};
	for (unsigned i = 0; i < sizeof(setup) / sizeof(setup[0]); i++)
		if (reg_write(setup[i][0], setup[i][1]) != ESP_OK) return -4;
	uint8_t old = 1;
	for (int i = 0; i < 16 && old; i++)        /* keys pressed before the start */
		if (reg_read(TCA_REG_KEY_EVENT_A, &old, 1) != ESP_OK) break;
	(void)reg_write(TCA_REG_INT_STAT, 0xFF);   /* clear pending */
	s_ready = true;
	return 0;
}

bool cp_i2c_add(uint8_t addr, i2c_master_dev_handle_t *dev)
{
	const i2c_device_config_t cfg = {.dev_addr_length = I2C_ADDR_BIT_LEN_7, .device_address = addr, .scl_speed_hz = 400000};

	return s_bus && i2c_master_probe(s_bus, addr, 50) == ESP_OK && i2c_master_bus_add_device(s_bus, &cfg, dev) == ESP_OK;
}

struct ui_event cp_kbd_poll(void)
{
	const struct ui_event none = {UI_KEY_NONE, 0};
	uint8_t queued = 0;

	if (!s_ready || reg_read(TCA_REG_KEY_LCK_EC, &queued, 1) != ESP_OK) return none;
	for (int n = queued & 0x0F; n > 0; n--) {
		uint8_t ev = 0;

		if (reg_read(TCA_REG_KEY_EVENT_A, &ev, 1) != ESP_OK) break;
		const struct ui_event e = kbd_decode(&s_mods, ev);
		if (e.key != UI_KEY_NONE) return e; /* the rest stays queued */
	}
	return none;
}

bool cp_kbd_ready(void) { return s_ready; }

#else /* !ESP_PLATFORM */

int cp_kbd_init(void) { return -1; }
struct ui_event cp_kbd_poll(void) { struct ui_event e = {UI_KEY_NONE, 0}; return e; }

#endif
