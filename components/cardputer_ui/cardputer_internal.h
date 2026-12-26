/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Internal API of the cardputer_ui drivers (display, keyboard, battery): each driver is ESP-only, the
 * screens in cardputer_ui.c call these. Not installed: the public surface is ui_layout.h, ui_state.h and
 * the cardputer_ui.h facade. */
#ifndef CARDPUTER_INTERNAL_H_
#define CARDPUTER_INTERNAL_H_

#include <stdio.h>
#include <stdbool.h>
#include <stdint.h>

#include "cardputer_ui.h"
#include "sound_tones.h"
#include "ui_layout.h"
#include "ui_png.h"
#include "ui_state.h"

/* cardputer_display.c: 0 on success, negative on an ESP-IDF error. One call per text row (0..10). */
int cp_display_init(void);
/* A row is drawn only when it changed. In a text UI_C_* change the colour from there on (they take no room), and
 * UI_BAR, a byte 1 + percent and a byte with the width in characters draw a bar. sel: the selected line's background. */
void cp_row_text(int row, const char *text, bool sel);
void cp_row_top(int row, const char *text, struct ui_batt batt, enum ui_run run, bool paused, bool usb, enum ui_clock clock, unsigned tick);

/* The backlight, 0..100 %, and the panel's own sleep with the backlight off. */
void cp_display_light(int percent);
int cp_display_light_seen(void);
void cp_sound_off(void);
void cp_display_sleep(bool on);

/* The splash logo, on the rows row to row + 2. */
void cp_logo(int row);
/* Between the two, everything drawn goes into a PNG in place of the panel: all the rows once, from the top. True: written. */
void cp_shot_begin(ui_png_put put, void *arg);
bool cp_shot_end(void);

#define UI_C_TEXT  "\x01"
#define UI_C_LABEL "\x02"	/* what a value is; also what is not known */
#define UI_C_GOOD  "\x03"
#define UI_C_WARN  "\x04"
#define UI_C_BAD   "\x05"
#define UI_C_LIVE  "\x06"	/* the radio works */
#define UI_BAR     "\x07"

/* cardputer_kbd.c: 0 on success. */
int cp_kbd_init(void);
/* Next decoded key, UI_KEY_NONE when none is waiting (polls the TCA8418 FIFO over I2C). */
struct ui_event cp_kbd_poll(void);

bool cp_kbd_ready(void);
/* The G0 button: 0 on success; true once for each press. */
int cp_btn_init(void);
bool cp_btn_hit(void);

/* cardputer_sleep.c: sleeps; back only from light sleep (UNKNOWN: it did not sleep). cp_woke(): what ended the last sleep, also
 * after a start from deep sleep, unless another program ran in between. */
enum cp_woke cp_sleep(uint32_t seconds, bool deep);
enum cp_woke cp_woke(void);

/* Another device on the keyboard's I2C bus (400 kHz). */
struct i2c_master_dev_t;
bool cp_i2c_add(uint8_t addr, struct i2c_master_dev_t **dev);

/* cardputer_sound.c: plays to the end. */
int cp_sound_init(void);
enum ui_sound cp_sound(enum cp_sound_kind kind);
enum ui_sound cp_sound_test(void); /* all in turn, up to the first that fails */

/* cardputer_sd.c. cp_sd_open() mounts the card, or checks that it is still there; cp_sd_add() adds a line to
 * /stinglite/<name>, after head in a new file. */
enum ui_sd cp_sd_open(void);
void cp_sd_close(void);
/* The folder of the logs (UI_FOLDER_MAX characters at most); made when the card is there. */
void cp_sd_folder(const char *name);
bool cp_sd_add(const char *name, const char *head, const char *line);
bool cp_sd_save(const char *name, bool (*write)(FILE *f, void *arg), void *arg);
FILE *cp_sd_read(const char *name);
void cp_sd_remove(const char *name);
void cp_sd_list(const char *sub, void (*each)(const char *name, long bytes));

/* cardputer_batt.c: 0 on success. cp_batt_tick() samples when 2 s have passed: true with a new value. */
int cp_batt_init(void);
bool cp_batt_tick(void);
int cp_batt_mv(void);	/* -1: none yet */
int cp_batt_pct(void);
bool cp_batt_charging(void);

#endif
