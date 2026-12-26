/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The Cardputer ADV keyboard: a TCA8418 keypad controller at 0x34 on the system I2C (SDA=G8, SCL=G9).
 * The TCA8418 is an 8x10 matrix: KEY_LCK_EC holds how many events are queued, KEY_EVENT_A holds them
 * (bit 7 = press/release, bits 6..0 = keycode = row*10 + col). The Cardputer's 4x14 keyboard sits on
 * matrix rows 0..3; the keymap below is the M5Cardputer library's `keymap` (Keyboard.cpp). The Fn layer
 * (TCA8418 bit 6 in the event byte) turns `;` `,` `.` `/` into the arrows. ESC is the physical top-left
 * `` ` `` key. Every key not in the map is dropped. */
#include <stdbool.h>
#include <stdint.h>

#include "cardputer_internal.h"
#include "cardputer_pins.h"

#if defined(ESP_PLATFORM)

#include "driver/i2c_master.h"
#include "esp_err.h"
#include "esp_log.h"

static const char *TAG = "cp_kbd";

enum {
	TCA_REG_CFG = 0x01,
	TCA_REG_INT_STAT = 0x02,
	TCA_REG_KEY_LCK_EC = 0x03,
	TCA_REG_KEY_EVENT_A = 0x04,
	TCA_CFG_VALUE = 0x1B,        /* keypad matrix 8x10, INT on key events */
	TCA_INT_KEY_EVENT = 1 << 0,
	TCA_EV_PRESS = 0x80,
	TCA_EV_FN = 0x40,
};

/* M5Cardputer Keyboard.cpp keymap: 4 rows x 14 columns on TCA8418 matrix rows 0..3. */
static const char kbd_map[4][14] = {
	{'`', '1', '2', '3', '4', '5', '6', '7', '8', '9', '0', '-', '=', 0},
	{'t', 'q', 'w', 'e', 'r', 'y', 'u', 'i', 'o', 'p', '[', ']', '\\', 0},
	{'a', 's', 'd', 'f', 'g', 'h', 'j', 'k', 'l', ';', '\'', '\n', 0, 0},
	{'z', 'x', 'c', 'v', 'b', 'n', 'm', ',', '.', '/', 0, 0, 0, 0},
};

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
	(void)reg_write(TCA_REG_INT_STAT, 0xFF);   /* clear pending */
	s_ready = true;
	return 0;
}

static struct ui_event decode(uint8_t ev)
{
	struct ui_event out = {UI_KEY_NONE, 0};
	const bool press = (ev & TCA_EV_PRESS) != 0;
	const bool fn = (ev & TCA_EV_FN) != 0;
	const uint8_t code = ev & 0x3F;
	const int row = code / 10, col = code % 10;
	char ch;

	if (!press || row < 0 || row >= 4 || col < 0 || col >= 14) return out;
	ch = kbd_map[row][col];
	if (!ch) return out;
	if (fn) {
		switch (ch) {
		case ';': out.key = UI_KEY_LEFT; return out;
		case ',': out.key = UI_KEY_RIGHT; return out;
		case '.': out.key = UI_KEY_UP; return out;
		case '/': out.key = UI_KEY_DOWN; return out;
		default: break;
		}
	}
	if (ch == '`') {
		out.key = UI_KEY_ESC;
		return out;
	}
	if (ch == '\n') {
		out.key = UI_KEY_ENTER;
		return out;
	}
	out.key = UI_KEY_ASCII;
	out.ch = ch;
	return out;
}

struct ui_event cp_kbd_poll(void)
{
	struct ui_event none = {UI_KEY_NONE, 0};
	uint8_t st = 0, lck = 0;
	int n;

	if (!s_ready) return none;
	if (reg_read(TCA_REG_INT_STAT, &st, 1) != ESP_OK) return none;
	if (!(st & TCA_INT_KEY_EVENT)) return none;
	if (reg_read(TCA_REG_KEY_LCK_EC, &lck, 1) != ESP_OK) lck = 1;
	n = lck & 0x0F;
	for (int i = 0; i < n && i < 16; i++) {
		uint8_t ev = 0;

		if (reg_read(TCA_REG_KEY_EVENT_A, &ev, 1) != ESP_OK) break;
		const struct ui_event e = decode(ev);
		if (e.key != UI_KEY_NONE) {
			(void)reg_write(TCA_REG_INT_STAT, (uint8_t)TCA_INT_KEY_EVENT);
			return e;
		}
	}
	(void)reg_write(TCA_REG_INT_STAT, (uint8_t)TCA_INT_KEY_EVENT);
	return none;
}

#else /* !ESP_PLATFORM */

int cp_kbd_init(void) { return -1; }
struct ui_event cp_kbd_poll(void) { struct ui_event e = {UI_KEY_NONE, 0}; return e; }

#endif
