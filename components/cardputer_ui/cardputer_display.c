/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The Cardputer ADV display: an ST7789V2 240x135 over SPI2_HOST (pins in cardputer_pins.h), driven through
 * esp_lcd. There is no PSRAM on this board, so there is no frame buffer: each of the 11 text rows
 * (6x8 glyphs, 240x8 = 3.84 KB) is drawn into one strip buffer and pushed with esp_lcd_panel_draw_bitmap.
 * ESP-IDF only; the host build only needs the constants and the ui_layout.h types. */
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "cardputer_internal.h"
#include "cardputer_pins.h"
#include "ui_layout.h"
#include "ui_logo.h"

#if defined(ESP_PLATFORM)

#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_rom_sys.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/spi_master.h"
#include "esp_err.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_panel_st7789.h"

#define CP_STRIP_ROWS 6
#define CP_ROW_PITCH 12 /* 11 text rows of 12 lines, each sent as two strips: 132 of the 135 */
#define CP_ROW_TOP 1    /* one pixel stays black around everything: x 0 and 239, y 0, 133 and 134 */
#define CP_TEXT_X 3     /* 39 characters of 6: 3..236 */
#define CP_TEXT_Y 2

/* RGB565, high byte first on the wire. The panel is inverted at init, so 0 is black. */
#define COL(r, g, b) \
	((uint16_t)((((r) & 0xF8) | (g) >> 5) | ((((g) & 0x1C) << 3 | (b) >> 3) << 8)))
#define COL_BG 0
#define COL_TITLE COL(0, 48, 96)
#define COL_SEL COL(48, 48, 72)
#define COL_LOGO COL(57, 255, 106)
#define COL_LOGO_LINE COL(24, 112, 48)

static const uint16_t colours[] = { /* by UI_C_*, 0 unused */
	0, COL(255, 255, 255), COL(150, 160, 176), COL(64, 224, 96), COL(255, 176, 0), COL(255, 72, 64), COL(64, 200, 255),
};
enum { C_TEXT = 1, C_LABEL, C_GOOD, C_WARN, C_BAD, C_LIVE, C_BAR };

static esp_lcd_panel_io_handle_t s_io;
static esp_lcd_panel_handle_t s_panel;
static uint16_t s_strip[CP_LCD_W * CP_STRIP_ROWS] __attribute__((aligned(4)));
static bool s_ready;
static bool s_bus_init;
static int s_y0;                    /* the strip's first line in the row being drawn */
static uint32_t s_shown[UI_ROWS];   /* a hash of what each row shows, 0: not drawn yet */

/* 6x8 glyphs, one byte per column, bit 0 = top row (classic 8x8 cell font, first 6 columns). Only
 * 32..126 are present; anything else draws as a space. */
static const uint8_t font6x8[95][6] = {
	{0x00,0x00,0x00,0x00,0x00,0x00}, {0x00,0x00,0x5f,0x00,0x00,0x00}, {0x00,0x07,0x00,0x07,0x00,0x00},
	{0x14,0x7f,0x14,0x7f,0x14,0x00}, {0x24,0x2a,0x7f,0x2a,0x12,0x00}, {0x23,0x13,0x08,0x64,0x62,0x00},
	{0x36,0x49,0x55,0x22,0x50,0x00}, {0x00,0x05,0x03,0x00,0x00,0x00}, {0x00,0x1c,0x22,0x41,0x00,0x00},
	{0x00,0x41,0x22,0x1c,0x00,0x00}, {0x14,0x08,0x3e,0x08,0x14,0x00}, {0x08,0x08,0x3e,0x08,0x08,0x00},
	{0x00,0x50,0x30,0x00,0x00,0x00}, {0x08,0x08,0x08,0x08,0x08,0x00}, {0x00,0x60,0x60,0x00,0x00,0x00},
	{0x20,0x10,0x08,0x04,0x02,0x00}, {0x3e,0x51,0x49,0x45,0x3e,0x00}, {0x00,0x42,0x7f,0x40,0x00,0x00},
	{0x42,0x61,0x51,0x49,0x46,0x00}, {0x21,0x41,0x45,0x4b,0x31,0x00}, {0x18,0x14,0x12,0x7f,0x10,0x00},
	{0x27,0x45,0x45,0x45,0x39,0x00}, {0x3c,0x4a,0x49,0x49,0x30,0x00}, {0x01,0x71,0x09,0x05,0x03,0x00},
	{0x36,0x49,0x49,0x49,0x36,0x00}, {0x06,0x49,0x49,0x29,0x1e,0x00}, {0x00,0x36,0x36,0x00,0x00,0x00},
	{0x00,0x56,0x36,0x00,0x00,0x00}, {0x00,0x08,0x14,0x22,0x41,0x00}, {0x14,0x14,0x14,0x14,0x14,0x00},
	{0x41,0x22,0x14,0x08,0x00,0x00}, {0x02,0x01,0x51,0x09,0x06,0x00}, {0x32,0x49,0x79,0x41,0x3e,0x00},
	{0x7e,0x11,0x11,0x11,0x7e,0x00}, {0x7f,0x49,0x49,0x49,0x36,0x00}, {0x3e,0x41,0x41,0x41,0x22,0x00},
	{0x7f,0x41,0x41,0x22,0x1c,0x00}, {0x7f,0x49,0x49,0x49,0x41,0x00}, {0x7f,0x09,0x09,0x09,0x01,0x00},
	{0x3e,0x41,0x41,0x51,0x32,0x00}, {0x7f,0x08,0x08,0x08,0x7f,0x00}, {0x00,0x41,0x7f,0x41,0x00,0x00},
	{0x20,0x40,0x41,0x3f,0x01,0x00}, {0x7f,0x08,0x14,0x22,0x41,0x00}, {0x7f,0x40,0x40,0x40,0x40,0x00},
	{0x7f,0x02,0x04,0x02,0x7f,0x00}, {0x7f,0x04,0x08,0x10,0x7f,0x00}, {0x3e,0x41,0x41,0x41,0x3e,0x00},
	{0x7f,0x09,0x09,0x09,0x06,0x00}, {0x3e,0x41,0x51,0x21,0x5e,0x00}, {0x7f,0x09,0x19,0x29,0x46,0x00},
	{0x46,0x49,0x49,0x49,0x31,0x00}, {0x01,0x01,0x7f,0x01,0x01,0x00}, {0x3f,0x40,0x40,0x40,0x3f,0x00},
	{0x1f,0x20,0x40,0x20,0x1f,0x00}, {0x7f,0x20,0x18,0x20,0x7f,0x00}, {0x63,0x14,0x08,0x14,0x63,0x00},
	{0x03,0x04,0x78,0x04,0x03,0x00}, {0x61,0x51,0x49,0x45,0x43,0x00}, {0x00,0x00,0x7f,0x41,0x41,0x00},
	{0x02,0x04,0x08,0x10,0x20,0x00}, {0x41,0x41,0x7f,0x00,0x00,0x00}, {0x04,0x02,0x01,0x02,0x04,0x40},
	{0x40,0x40,0x40,0x40,0x40,0x00}, {0x00,0x01,0x02,0x04,0x00,0x00}, {0x20,0x54,0x54,0x54,0x78,0x00},
	{0x7f,0x48,0x44,0x44,0x38,0x00}, {0x38,0x44,0x44,0x44,0x20,0x00}, {0x38,0x44,0x44,0x48,0x7f,0x00},
	{0x38,0x54,0x54,0x54,0x18,0x00}, {0x08,0x7e,0x09,0x01,0x02,0x00}, {0x08,0x14,0x54,0x54,0x3c,0x00},
	{0x7f,0x08,0x04,0x04,0x78,0x00}, {0x00,0x44,0x7d,0x40,0x00,0x00}, {0x20,0x40,0x44,0x3d,0x00,0x00},
	{0x00,0x7f,0x10,0x28,0x44,0x00}, {0x00,0x41,0x7f,0x40,0x00,0x00}, {0x7c,0x04,0x18,0x04,0x78,0x00},
	{0x7c,0x08,0x04,0x04,0x78,0x00}, {0x38,0x44,0x44,0x44,0x38,0x00}, {0x7c,0x14,0x14,0x14,0x08,0x00},
	{0x08,0x14,0x14,0x18,0x7c,0x00}, {0x7c,0x08,0x04,0x04,0x08,0x00}, {0x48,0x54,0x54,0x54,0x20,0x00},
	{0x04,0x3f,0x44,0x40,0x20,0x00}, {0x3c,0x40,0x40,0x20,0x7c,0x00}, {0x1c,0x20,0x40,0x20,0x1c,0x00},
	{0x3c,0x40,0x30,0x40,0x3c,0x00}, {0x44,0x28,0x10,0x28,0x44,0x00}, {0x0c,0x50,0x50,0x50,0x3c,0x00},
	{0x44,0x64,0x54,0x4c,0x44,0x00}, {0x00,0x08,0x36,0x41,0x00,0x00}, {0x00,0x00,0x7f,0x00,0x00,0x00},
	{0x00,0x41,0x36,0x08,0x00,0x00}, {0x08,0x04,0x08,0x10,0x08,0x00},
};

static void strip_clear(void) { memset(s_strip, 0, sizeof(s_strip)); }

/* x on the screen, y in the row (0..11): only what falls into the strip is drawn. */
static void strip_px(int x, int y, uint16_t col)
{
	y -= s_y0;
	if (x < 1 || x >= CP_LCD_W - 1 || y < 0 || y >= CP_STRIP_ROWS) return;
	s_strip[y * CP_LCD_W + x] = col;
}

static void strip_fill(int x, int y, int w, int h, uint16_t col)
{
	for (int r = y; r < y + h; r++)
		for (int i = x; i < x + w; i++) strip_px(i, r, col);
}

/* A row's text with its colours and bars (cardputer_internal.h); cut at UI_COLS characters. */
static void strip_text(const char *s, int first)
{
	uint16_t fg = colours[first];
	int col = 0;

	for (; s && *s && col < UI_COLS; s++) {
		const uint8_t c = (uint8_t)*s;
		const int x = CP_TEXT_X + col * 6;

		if (c >= C_TEXT && c <= C_LIVE) {
			fg = colours[c];
			continue;
		}
		if (c == C_BAR) {
			if (!s[1] || !s[2]) return;
			const int pct = (uint8_t)s[1] - 1, cols = (uint8_t)s[2] < UI_COLS - col ? (uint8_t)s[2] : UI_COLS - col;
			const int w = cols * 6 - 2, full = w * (pct > 100 ? 100 : pct) / 100;

			strip_fill(x, CP_TEXT_Y, full, 7, fg);
			strip_fill(x + full, CP_TEXT_Y + 6, w - full, 1, colours[C_LABEL]);
			col += cols;
			s += 2;
			continue;
		}
		const uint8_t *g = c >= 0x20 && c <= 0x7e ? font6x8[c - 0x20] : font6x8[0];
		for (int dx = 0; dx < 6; dx++)
			for (int dy = 0; dy < 8; dy++)
				if ((g[dx] >> dy) & 1) strip_px(x + dx, CP_TEXT_Y + dy, fg);
		col++;
	}
}

/* A screenshot: there is no picture in memory, so the rows are drawn once more, into a PNG. */
static struct ui_png s_png;
static bool s_shot;
static int s_shot_y;	/* its next line */

static const uint16_t more_colours[] = {COL_BG, COL_TITLE, COL_SEL, COL_LOGO, COL_LOGO_LINE};
enum { N_COLOURS = sizeof(colours) / sizeof(colours[0]), N_MORE = sizeof(more_colours) / sizeof(more_colours[0]) };
_Static_assert(N_COLOURS + N_MORE <= UI_PNG_COLOURS, "a colour more than the screenshot's PNG can have");

static uint16_t shot_colour(int i) { return i < N_COLOURS ? colours[i] : more_colours[i - N_COLOURS]; }

/* The lines up to y are black: the margins between and around the rows. */
static void shot_blank(int y)
{
	static const uint8_t black[CP_LCD_W];

	for (; s_shot_y < y; s_shot_y++) ui_png_row(&s_png, black);
}

static void shot_strip(int y, int h)
{
	shot_blank(y);
	for (int r = 0; r < h; r++, s_shot_y++) {
		uint8_t *px = (uint8_t *)&s_strip[r * CP_LCD_W]; /* over the pixels, which nobody needs any more: little stack is left */

		for (int x = 0; x < CP_LCD_W; x++) {
			const uint16_t c = s_strip[r * CP_LCD_W + x];
			int i = 0;

			while (i < N_COLOURS + N_MORE - 1 && shot_colour(i) != c) i++;
			px[x] = (uint8_t)i;
		}
		ui_png_row(&s_png, px);
	}
}

void cp_shot_begin(ui_png_put put, void *arg)
{
	uint8_t rgb[N_COLOURS + N_MORE][3];

	for (int i = 0; i < N_COLOURS + N_MORE; i++) {
		const uint16_t c = (uint16_t)(shot_colour(i) << 8 | shot_colour(i) >> 8);

		rgb[i][0] = (uint8_t)((c >> 11) * 255 / 31);
		rgb[i][1] = (uint8_t)((c >> 5 & 63) * 255 / 63);
		rgb[i][2] = (uint8_t)((c & 31) * 255 / 31);
	}
	ui_png_begin(&s_png, put, arg, CP_LCD_W, CP_LCD_H, rgb, N_COLOURS + N_MORE);
	memset(s_shown, 0, sizeof(s_shown));
	s_shot_y = 0;
	s_shot = true;
}

bool cp_shot_end(void)
{
	shot_blank(CP_LCD_H);
	s_shot = false;
	memset(s_shown, 0, sizeof(s_shown)); /* the panel may show something older */
	return ui_png_end(&s_png);
}

/* The strip to the panel at line y. draw_bitmap only queues it: wait until it is out, the next row reuses the buffer. */
static void strip_send(int y, int h)
{
	if (s_shot) {
		shot_strip(y, h);
		return;
	}
	esp_lcd_panel_draw_bitmap(s_panel, 0, y, CP_LCD_W, y + h, s_strip);
	esp_lcd_panel_io_tx_param(s_io, -1, NULL, 0);
}

static uint32_t hash(uint32_t h, const void *p, size_t n)
{
	for (const uint8_t *b = p; n--; b++) h = (h ^ *b) * 16777619U;
	return h;
}

/* True when the row does not show this yet. */
static bool row_changed(int row, uint32_t h)
{
	if (!s_ready || row < 0 || row >= UI_ROWS || s_shown[row] == h) return false;
	s_shown[row] = h;
	return true;
}

int cp_display_init(void)
{
	if (s_ready) return 0;
	if (!s_bus_init) {
		spi_bus_config_t bus = {
			.mosi_io_num = CP_LCD_MOSI,
			.miso_io_num = -1,
			.sclk_io_num = CP_LCD_SCK,
			.quadwp_io_num = -1,
			.quadhd_io_num = -1,
			.max_transfer_sz = CP_LCD_W * CP_STRIP_ROWS * 2,
		};
		if (spi_bus_initialize(SPI2_HOST, &bus, SPI_DMA_CH_AUTO) != ESP_OK) return -1;
		s_bus_init = true;
	}
	esp_lcd_panel_io_spi_config_t io_cfg = {
		.cs_gpio_num = CP_LCD_CS,
		.dc_gpio_num = CP_LCD_DC,
		.spi_mode = 0,
		.pclk_hz = CP_LCD_PCLK_HZ,
		.trans_queue_depth = 4,
		.lcd_cmd_bits = 8,
		.lcd_param_bits = 8,
	};
	if (esp_lcd_new_panel_io_spi((esp_lcd_spi_bus_handle_t)SPI2_HOST, &io_cfg, &s_io) != ESP_OK) return -2;
	esp_lcd_panel_dev_config_t dev = {
		.reset_gpio_num = CP_LCD_RST,
		.rgb_ele_order = LCD_RGB_ELEMENT_ORDER_RGB,
		.bits_per_pixel = 16,
	};
	if (esp_lcd_new_panel_st7789(s_io, &dev, &s_panel) != ESP_OK) return -3;
	esp_lcd_panel_reset(s_panel);
	esp_lcd_panel_init(s_panel);
	esp_lcd_panel_invert_color(s_panel, true);
	/* Landscape 240x135: mirror_x + swap_xy, gaps 40/53 (xiaozhi-esp32 Cardputer ADV board file).
	 * If the picture is rotated/mirrored on a real board, flip these two lines (single place). */
	esp_lcd_panel_mirror(s_panel, true, false);
	esp_lcd_panel_swap_xy(s_panel, true);
	esp_lcd_panel_set_gap(s_panel, 40, 53);
	/* The panel's memory still holds the last firmware's picture, also between the text rows. */
	strip_clear();
	for (int y = 0; y < CP_LCD_H; y += CP_STRIP_ROWS)
		strip_send(y, CP_LCD_H - y < CP_STRIP_ROWS ? CP_LCD_H - y : CP_STRIP_ROWS);
	esp_lcd_panel_disp_on_off(s_panel, true);
	s_ready = true;
	cp_display_light(100);
	return 0;
}

/* The backlight (also the RGB LED's power enable), as M5GFX drives it on this board: always by pulses, 256 Hz, 9 bits,
 * channel 7, and an offset of 16 of 255, since the lowest duties give no light. 0 is off, 100 a constant level. */
void cp_display_light(int percent)
{
	enum { bits = 9, offset = 16 };
	static bool started;
	const uint32_t of_255 = (uint32_t)percent * 255 / 100;
	const uint32_t duty = percent <= 0 ? 0 : (of_255 * (257 - offset) + offset * 255 + (1U << (15 - bits))) >> (16 - bits);

	if (!s_ready) return;
	if (!started) {
		const gpio_config_t bl = {.pin_bit_mask = 1ULL << CP_LCD_BL, .mode = GPIO_MODE_INPUT_OUTPUT}; /* input: cp_display_light_seen() */
		const ledc_channel_config_t c = {.gpio_num = CP_LCD_BL, .speed_mode = LEDC_LOW_SPEED_MODE, .channel = LEDC_CHANNEL_7,
						 .timer_sel = LEDC_TIMER_3, .duty = 0};
		const ledc_timer_config_t t = {.speed_mode = LEDC_LOW_SPEED_MODE, .duty_resolution = (ledc_timer_bit_t)bits,
					       .timer_num = LEDC_TIMER_3, .freq_hz = 256, .clk_cfg = LEDC_USE_XTAL_CLK};

		gpio_set_level(CP_LCD_BL, percent > 0); /* stays so if the pulses cannot be had */
		if (gpio_config(&bl) != ESP_OK || ledc_timer_config(&t) != ESP_OK || ledc_channel_config(&c) != ESP_OK) return;
		started = true;
	}
	(void)ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_7, duty);
	(void)ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_7);
}

/* How much of the time the backlight's pin is high, in percent: measured on the pin over four pulses. */
int cp_display_light_seen(void)
{
	enum { reads = 800 };
	int high = 0;

	for (int i = 0; i < reads; i++) {
		high += gpio_get_level(CP_LCD_BL);
		esp_rom_delay_us(20);
	}
	return (high * 100 + reads / 2) / reads;
}

void cp_display_sleep(bool on)
{
	if (!s_ready) return;
	if (on) cp_display_light(0);
	esp_lcd_panel_disp_sleep(s_panel, on); /* it keeps its picture */
}

void cp_row_text(int row, const char *text, bool sel)
{
	if (!text) text = "";
	if (!row_changed(row, hash(2166136261U + sel, text, strlen(text)))) return;
	for (s_y0 = 0; s_y0 < CP_ROW_PITCH; s_y0 += CP_STRIP_ROWS) {
		strip_clear();
		if (sel) strip_fill(1, 0, CP_LCD_W - 2, CP_ROW_PITCH, COL_SEL);
		strip_text(text, row == UI_ROWS - 1 ? C_LABEL : C_TEXT);
		strip_send(CP_ROW_TOP + row * CP_ROW_PITCH + s_y0, CP_STRIP_ROWS);
	}
}

/* The logo over three rows from this one: one of its lines is as high as a strip. In the web page's green. */
void cp_logo(int row)
{
	const int x0 = (CP_LCD_W - UI_LOGO_W) / 2;

	_Static_assert(UI_LOGO_CH == CP_STRIP_ROWS && UI_LOGO_H == 3 * CP_ROW_PITCH, "the logo's lines are the strips");
	for (int l = 0; l < UI_LOGO_ROWS; l++) {
		const int r = row + l / 2;

		if (l % 2 == 0 && !row_changed(r, hash(2166136261U + (uint32_t)l, ui_logo, sizeof(ui_logo)))) {
			l++;
			continue;
		}
		strip_clear();
		for (int y = 0; y < CP_STRIP_ROWS; y++)
			for (int x = 0; x < UI_LOGO_W; x++) {
				const enum ui_logo_px px = ui_logo_at(x, l * UI_LOGO_CH + y);
				if (px != UI_LOGO_NONE) s_strip[y * CP_LCD_W + x0 + x] = px == UI_LOGO_FACE ? COL_LOGO : COL_LOGO_LINE;
			}
		strip_send(CP_ROW_TOP + r * CP_ROW_PITCH + l % 2 * CP_STRIP_ROWS, CP_STRIP_ROWS);
	}
}

/* What the radio does, 13 x 8 at x: waves moving out while it scans, a dot in a blinking frame while it follows a
 * cell, two bars for a scan that can go on. */
static void icon_run(int x, enum ui_run run, bool paused, unsigned tick)
{
	const int y = CP_TEXT_Y;

	if (run == UI_RUN_SCAN) {
		static const uint8_t half[3] = {1, 2, 4}; /* the arcs' half heights */

		strip_fill(x, y + 3, 2, 2, colours[C_LIVE]);
		for (int a = 0; a < 3; a++) {
			const uint16_t c = colours[C_LIVE];
			const int ax = x + 4 + a * 3;

			if ((int)(tick % 4) <= a) continue;
			strip_fill(ax + 1, y + 4 - half[a], 1, 2 * half[a], c);
			strip_px(ax, y + 3 - half[a], c);
			strip_px(ax, y + 4 + half[a], c);
		}
	} else if (run == UI_RUN_LOCK) {
		strip_fill(x + 4, y + 2, 4, 4, colours[C_LIVE]);
		if (tick % 2) {
			strip_fill(x + 1, y, 10, 1, colours[C_LIVE]);
			strip_fill(x + 1, y + 7, 10, 1, colours[C_LIVE]);
			strip_fill(x + 1, y, 1, 8, colours[C_LIVE]);
			strip_fill(x + 10, y, 1, 8, colours[C_LIVE]);
		}
	} else if (paused) {
		strip_fill(x + 3, y, 2, 7, colours[C_WARN]);
		strip_fill(x + 7, y, 2, 7, colours[C_WARN]);
	}
}

/* Top bar: title on the left; on the right the radio's icon, the battery and its percent (in the text). */
void cp_row_top(int row, const char *text, struct ui_batt batt, enum ui_run run, bool paused, bool usb, enum ui_clock clock, unsigned tick)
{
	const uint8_t extra[] = {batt.cells, batt.bolt, (uint8_t)run, paused, usb, (uint8_t)clock, run == UI_RUN_IDLE ? 0 : (uint8_t)(tick % 4)};
	const int bx = CP_TEXT_X + (UI_COLS - 6) * 6 - 18, by = CP_TEXT_Y + 1; /* left of "100%+" */
	const uint16_t bc = colours[batt.bolt || batt.cells > 1 ? C_GOOD : batt.cells ? C_WARN : C_BAD];

	if (!row_changed(row, hash(hash(2166136261U, text, strlen(text)), extra, sizeof(extra)))) return;
	for (s_y0 = 0; s_y0 < CP_ROW_PITCH; s_y0 += CP_STRIP_ROWS) {
		strip_clear();
		strip_fill(1, 0, CP_LCD_W - 2, CP_ROW_PITCH, COL_TITLE);
		strip_text(text, C_TEXT);
		icon_run(bx - 28, run, paused, tick);
		if (usb) { /* a plug: something came in on the USB port */
			const uint16_t c = colours[C_LIVE];
			const int x = bx - 44, y = CP_TEXT_Y;

			strip_fill(x + 2, y, 1, 2, c);
			strip_fill(x + 6, y, 1, 2, c);
			strip_fill(x, y + 2, 9, 1, c);
			strip_fill(x + 1, y + 3, 7, 2, c);
			strip_fill(x + 3, y + 5, 3, 1, c);
			strip_fill(x + 4, y + 6, 1, 2, c);
		}
		if (clock != UI_CLOCK_NONE) { /* the date is set: blue from the USB port, green from a cell */
			const uint16_t c = colours[clock == UI_CLOCK_USB ? C_LIVE : C_GOOD];
			const int x = bx - 58, y = CP_TEXT_Y;

			strip_fill(x + 2, y, 5, 1, c);
			strip_fill(x + 2, y + 8, 5, 1, c);
			strip_fill(x, y + 2, 1, 5, c);
			strip_fill(x + 8, y + 2, 1, 5, c);
			strip_fill(x + 1, y + 1, 1, 1, c);
			strip_fill(x + 7, y + 1, 1, 1, c);
			strip_fill(x + 1, y + 7, 1, 1, c);
			strip_fill(x + 7, y + 7, 1, 1, c);
			strip_fill(x + 4, y + 2, 1, 3, c);
			strip_fill(x + 4, y + 4, 3, 1, c);
		}
		strip_fill(bx, by, 16, 1, bc);
		strip_fill(bx, by + 6, 16, 1, bc);
		strip_fill(bx, by, 1, 7, bc);
		strip_fill(bx + 15, by, 1, 7, bc);
		strip_fill(bx + 16, by + 2, 1, 3, bc);
		for (int c = 0; c < batt.cells; c++) strip_fill(bx + 2 + c * 4, by + 2, 3, 3, bc);
		if (batt.bolt) { /* left of the cells */
			static const uint8_t from[9] = {3, 2, 2, 1, 0, 2, 2, 1, 1}, wide[9] = {2, 2, 2, 2, 6, 2, 2, 2, 1};
			for (int i = 0; i < 9; i++) strip_fill(bx - 9 + from[i], CP_TEXT_Y + i, wide[i], 1, colours[C_WARN]);
		}
		strip_send(CP_ROW_TOP + row * CP_ROW_PITCH + s_y0, CP_STRIP_ROWS);
	}
}

#else /* !ESP_PLATFORM: the host tests do not draw; nothing here is linked into them. */

#endif
