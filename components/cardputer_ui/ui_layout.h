/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Text layout for the 240x135 Cardputer screen: a top bar, a content area, a hint bar.
 * Pure C, no ESP-IDF: built and tested on the host (tests/ui_layout_test.c). */
#ifndef UI_LAYOUT_H_
#define UI_LAYOUT_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

enum { UI_COLS = 39, UI_ROWS = 11 };          /* 6x12 px glyphs: 39 cols in 240 px, 11 rows */
enum { UI_TOP_ROWS = 1, UI_HINT_ROWS = 1 };
enum { UI_CONTENT_ROWS = UI_ROWS - UI_TOP_ROWS - UI_HINT_ROWS }; /* 9 content rows */

/* A block of lines -> pages of UI_CONTENT_ROWS lines; returns the page count (>=1 with n>0, 1 for n==0). */
int ui_pages(int nlines);
/* The i-th page's lines (first = page * UI_CONTENT_ROWS, count <= UI_CONTENT_ROWS).
 * Out-of-range pages give 0 lines and *first = -1; first may be NULL. */
int ui_page_lines(int nlines, int page, int *first);

/* Top bar: title on the left, battery percent on the right ("72%" / "72%+" when charging);
 * single row of <= UI_COLS chars, NUL terminated. Title truncated with ".." if it leaves no room
 * for the percent. Returns 0, or -1 for a NULL out. */
int ui_top_row(const char *title, int batt_pct, bool charging, char out[UI_COLS + 1]);

/* Battery icon data: 3 cells (0..3 filled: >75 -> 3, >50 -> 2, >20 -> 1, else 0), bolt = charging. */
struct ui_batt { uint8_t cells; bool bolt; };
struct ui_batt ui_batt_icon(int batt_pct, bool charging);

/* The board has no pin that says "charging": the battery voltage, averaged over 30 s, tells it by rising 12 mV above its
 * lowest, until it falls 12 mV below its highest. A gap in the readings (a scan) starts the comparison again. */
struct batt_trend { int64_t from_s, last_s; int32_t sum; int16_t n, low, high; bool rising; };
void batt_trend_add(struct batt_trend *t, int mv, int64_t now_s);

/* Hint bar: the key legend for the current page; truncated/padded to UI_COLS, NUL terminated. */
void ui_hint_row(const char *hint, char out[UI_COLS + 1]);

#endif
