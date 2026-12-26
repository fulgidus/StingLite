/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The StingLite logo of the web page (docs/flash/index.html) for the splash screen, 201 x 36 pixels.
 * Pure C, no ESP-IDF: built and tested on the host (tests/ui_logo_test.c). */
#ifndef UI_LOGO_H_
#define UI_LOGO_H_

enum { UI_LOGO_COLS = 67, UI_LOGO_ROWS = 6, UI_LOGO_CW = 3, UI_LOGO_CH = 6 }; /* characters, and pixels of one */
enum { UI_LOGO_W = UI_LOGO_COLS * UI_LOGO_CW, UI_LOGO_H = UI_LOGO_ROWS * UI_LOGO_CH };
enum ui_logo_px { UI_LOGO_NONE, UI_LOGO_FACE, UI_LOGO_LINE }; /* a letter's body, its double outline */

/* One character a cell: # full block, - and | double lines, r 7 L J their corners. */
extern const char ui_logo[UI_LOGO_ROWS][UI_LOGO_COLS + 1];

/* The pixel at x, y of the logo; UI_LOGO_NONE outside it. */
enum ui_logo_px ui_logo_at(int x, int y);

#endif
