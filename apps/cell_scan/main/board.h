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
struct board_actions { void (*scan)(void), (*scan_new)(void), (*lock)(void), (*xtal)(void), (*diag)(void), (*reset)(void); };
void board_display_init(const struct board_actions *a);

/* Draw the screen from the model (board_model) and the state (board_state). */
void board_frame(void);

/* Fill the model from the last scan (g_cells/g_n via board_cells), the battery and the current state. */
void board_model(struct ui_model *m);

/* A scan finished: its cells, count and worst verdict into the model. */
void board_scan_done(const struct cell *cells, int n);

/* Around every command. While one runs the keys still move through the pages, the stop key ends it, and the screen
 * follows scan_progress (scan.h). */
void board_busy(bool busy);

/* A scan begins, a lock begins: what the busy radio does. cells: where the scan puts what it finds; keep: the
 * whole scan, kept in flash as it goes so that a restart does not lose it;
 * resume: the kept one goes on. */
void board_scan_start(const struct cell *cells, bool keep, bool resume);
void board_lock_start(void);
/* The monitor setting: the board's own where it has a Settings page, else `on`. _set: the console changed it. */
bool board_monitor(bool on);
void board_monitor_set(bool on);
/* A stopped scan can go on from khz; 0: there is nothing to go on with. */
void board_paused(int32_t khz);
/* At the start: the scan that a restart cut, into cells; its next point and *n, or 0. */
int32_t board_scan_restore(struct cell *cells, int max, int *n);
/* A monitor's pause after a pass, with the sleep that Settings asks for; m: pass, range, once and n. True: stopped in it. No
 * pause set: false at once. Deep sleep does not come back: after the start board_nap_over() has the cells and *p, true when
 * the monitor goes on. */
struct scan_place;
bool board_nap(const struct scan_place *m);
bool board_nap_over(struct cell *cells, int max, struct scan_place *p);
/* The start after such a pause: no splash, no tune, the screen at rest. */
void board_started_again(void);
/* The console's settings for the screen's rest and the pause; -1: as it is. */
enum { BOARD_NAP_MAX = 86400 };
void board_screen_set(int dim_s, int dark_s);
void board_pause_set(int seconds, int deep);
void board_rest_print(void);
void board_quiet_set(int how); /* a test: cp_sleep_quiet, until the next start */
/* After board_display_init(): the settings and the start sound behind a splash of 3 s; a key ends it sooner. */
void board_started(void);

/* The known cells (scan_known): on the SD card when there is one, else in flash. */
void board_known_load(void);
void board_known_save(void);
void board_known_clear(void);
/* What the SD card keeps of one known cell, as a line of full.csv. */
void board_known_print(int32_t khz, int pci);
/* The SD card's files, or the last lines of one (0: all). It only reads. */
void board_logs(const char *name, int lines);
/* The screen as a PNG in base64 on the console, between BEGIN and END lines (scripts/screenshot.py). */
void board_shot(void);
/* The flash is full: removes what this program can do without there. Other programs' values stay. */
void board_make_room(void);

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
