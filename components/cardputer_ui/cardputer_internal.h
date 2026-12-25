/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Internal API of the cardputer_ui drivers (display, keyboard, battery): each driver is ESP-only, the
 * screens in cardputer_ui.c call these. Not installed: the public surface is ui_layout.h, ui_state.h and
 * the cardputer_ui.h facade. */
#ifndef CARDPUTER_INTERNAL_H_
#define CARDPUTER_INTERNAL_H_

#include <stdbool.h>
#include <stdint.h>

#include "ui_layout.h"
#include "ui_state.h"

/* cardputer_display.c: 0 on success, negative on an ESP-IDF error. One call per text row (0..10). */
int cp_display_init(void);
/* A row is drawn only when it changed. In a text UI_C_* change the colour from there on (they take no room), and
 * UI_BAR, a byte 1 + percent and a byte with the width in characters draw a bar. sel: the selected line's background. */
void cp_row_text(int row, const char *text, bool sel);
void cp_row_top(int row, const char *text, struct ui_batt batt, enum ui_run run, bool paused, unsigned tick);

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

/* cardputer_batt.c: 0 on success. cp_batt_tick() samples when 2 s have passed: true with a new value. */
int cp_batt_init(void);
bool cp_batt_tick(void);
int cp_batt_mv(void);	/* -1: none yet */
int cp_batt_pct(void);
bool cp_batt_charging(void);

#endif
