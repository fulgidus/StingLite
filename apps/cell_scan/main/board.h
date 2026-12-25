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

/* Draw the screen from the model (board_model) and the state (board_state). */
void board_frame(void);

/* Fill the model from the last scan (g_cells/g_n via board_cells), the battery and the current state. */
void board_model(struct ui_model *m);

/* A scan finished: its cells, count and worst verdict into the model. */
void board_scan_done(const struct cell *cells, int n);

/* Around every command: while one runs a key only stops it, and the screen follows scan_progress (scan.h). */
void board_busy(bool busy);

/* The Overview's verdict line, for a message such as a failed start. */
void board_message(const char *line);

/* The crystal correction in use. */
void board_crystal(int32_t ppb, bool stored);

/* The Diag page's extra lines: build stamp, heap, gain. */
void board_diag_info(const char *stamp, const char *heap, const char *gain);

/* Convert + store the scan cells for the screens (n <= UI_CELLS_MAX). */
void board_cells(const struct cell *cells, int n);

/* The shell's input on a board with keys: it also runs the screens (keys, battery). NULL on the SuperMini. */
int (*board_getc_hook(void))(void);

/* The state the keys drive; NULL on the SuperMini. */
struct ui_state *board_state(void);

/* 1 when this board has a screen/keyboard (the Cardputer). */
int board_has_screen(void);

#endif
