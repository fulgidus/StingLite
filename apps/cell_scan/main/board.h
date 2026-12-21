/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The board layer of cell_scan: on the SuperMini everything is a no-op (the RGB LED and the console are
 * the surfaces); on the Cardputer ADV (CONFIG_CELL_SCAN_BOARD_CARDPUTER) the screen is the surface and its
 * keyboard is the input. The scan/verdict logic stays board-agnostic. */
#ifndef BOARD_H_
#define BOARD_H_

#include "scan.h"
#include "ui_state.h"

/* Bring up the board's own hardware (display, keyboard, battery on the Cardputer; nothing on the
 * SuperMini). Call once the radio is up. The actions are the quick-action callbacks the keys fire. */
void board_display_init(void (*scan)(void), void (*lock)(void), void (*xtal)(void), void (*diag)(void),
			void (*reset)(void));

/* Draw one frame of the screens from the model (board_model) and the state (board_state). */
void board_frame(void);

/* Fill the model from the last scan (g_cells/g_n via board_cells), the battery and the current state. */
void board_model(struct ui_model *m);

/* A scan finished: update the model (count, crystal, battery, worst verdict) and redraw. */
void board_scan_done(const struct cell *cells, int n, bool crystal_stored);

/* Refresh the battery fields of the model (cheap: read the sampler's last value). */
void board_battery_update(int pct, bool charging);

/* The Diag page's extra lines: build stamp, heap, gain. */
void board_diag_info(const char *stamp, const char *heap, const char *gain);

/* Convert + store the scan cells for the screens (n <= UI_CELLS_MAX). */
void board_cells(const struct cell *cells, int n);

/* The keyboard as the shell's input: next character, -1 when none is waiting. NULL on the SuperMini. */
int (*board_getc_hook(void))(void);

/* The state the keys drive; NULL on the SuperMini. */
struct ui_state *board_state(void);

/* 1 when this board has a screen/keyboard (the Cardputer). */
int board_has_screen(void);

#endif
