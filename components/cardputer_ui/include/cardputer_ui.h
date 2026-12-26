/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The Cardputer ADV screen: ST7789 display, TCA8418 keyboard and battery drivers, the multi-screen UI
 * (pages from ui_state.h, drawn by cardputer_ui.c) and the quick actions. ESP-only: the pure layout and
 * state parts (ui_layout.h, ui_state.h) are host-tested; apps/cell_scan/main/board.c calls this. */
#ifndef CARDPUTER_UI_H_
#define CARDPUTER_UI_H_

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#include "serial_tail.h"
#include "ui_layout.h"
#include "ui_png.h"
#include "ui_state.h"

/* The quick actions a key can fire (ui_action), wired by the app. Any field may be NULL. */
struct ui_actions {
	void (*scan)(void);           /* goes on with a stopped scan */
	void (*scan_new)(void);
	void (*stop)(void);
	void (*lock)(void);
	void (*xtal)(void);
	void (*diag)(void);
	void (*reset)(void);
	void (*setting)(enum ui_setting which);  /* its next value */
	void (*shot)(void);
	void (*line)(const char *command);       /* typed on the Serial page */
};

enum { UI_CELLS_MAX = 64 }; /* 32 of this run and 32 earlier ones */

/* How a verdict is coloured, worst last. */
enum ui_level { UI_LVL_UNKNOWN, UI_LVL_GOOD, UI_LVL_WARN, UI_LVL_BAD };

/* One cell's fields the screens show; board.c fills it from `struct cell` (scan.h). Strings are already
 * formatted by the board layer (which owns the scan_verdict.h functions). */
struct ui_cell {
	int32_t khz;
	int band, pci;
	int signal_db, snr_db;        /* in dB x 10 (so 0.1 dB resolution) for the meter */
	int width_mhz;               /* 0: no MIB */
	int ports;
	int32_t channel;             /* EARFCN, -1: unknown */
	bool old, bare;              /* not heard in this run; nothing kept but where and when */
	char when[22];               /* old: "25/12/2026 18:05 UTC", or empty */
	int age_s;                   /* since it was last heard, for the others */
	bool sib1;
	unsigned tac, cell_id;
	bool barred;
	unsigned nplmn;
	char plmn[48];               /* "222/01 ..." */
	unsigned lte_prio, legacy_prio;
	bool lte_set, legacy_set;
	uint64_t sib_seen_mask;
	int prach_index;             /* -1: not decoded */
	char ra_rnti[40];            /* "5,10,15,..." */
	bool null_cipher;
	char redirect[16];           /* "geran", "none" */
	char imsi[24];               /* "high", "info", "no" */
	char seen_sibs[24];          /* "3,5,6,7" */
	char reason[40];             /* scan_details_text: why no SIB1 details */
	char verdict[20];            /* scan_cell_verdict_name (scan_verdict.h) */
	enum ui_level level;
};

/* Init the display, the keyboard and the battery sampler. 0 on success. */
int cardputer_ui_init(const struct ui_actions *actions);
/* The list in its order: at(i, out) fills cell i (0 <= i < n) when a page draws it; n <= UI_CELLS_MAX. */
void cardputer_ui_set_cells(void (*at)(int i, struct ui_cell *out), int n);
/* Extra lines on the Diag page: gain, heap, build stamp (optional; NULL clears). */
void cardputer_ui_diag_info(const char *stamp, const char *heap, const char *gain);
/* The Overview's verdict line (the scan summary's worst tag; NULL/"" clears). */
void cardputer_ui_summary(const char *line, enum ui_level level);
/* Draw the current state with the model given. */
void cardputer_ui_render(const struct ui_state *s, const struct ui_model *m);
/* The same as a PNG of about 17 KB, given to put in pieces; the panel does not change. True: put took all of it. */
bool cardputer_ui_shot(const struct ui_state *s, const struct ui_model *m, ui_png_put put, void *arg);
/* A message in place of the key legend, until "". */
void cardputer_ui_note(const char *text);
/* The screen's brightness; off: nothing needs to be drawn. */
void cardputer_ui_light(enum ui_light light);
int cardputer_ui_light_seen(void); /* percent, measured on the pin (16 ms) */
/* The chip sleeps, until the time is over or G0. Back only from light sleep. */
/* What keeps the speaker quiet over a sleep: 1 the pins keep their state (light sleep), 2 the codec is off, 3 both. */
extern int cp_sleep_quiet;
enum cp_woke { CP_WOKE_UNKNOWN, CP_WOKE_TIMER, CP_WOKE_BUTTON };
enum cp_woke cardputer_ui_sleep(uint32_t seconds, bool deep);
enum cp_woke cardputer_ui_woke(void);
/* The next key pressed, UI_KEY_NONE when none is waiting. The G0 button is s, on any page. */
struct ui_event cardputer_ui_event(void);
/* One key through ui_state_key(), and the action it fires. The caller redraws. */
void cardputer_ui_key(struct ui_state *s, struct ui_event e, const struct ui_model *m);
/* Every 2 s: samples the battery and returns true. Not while the radio records. */
bool cardputer_ui_battery(int *pct, bool *charging);
/* The speaker: a short tune at the start; for a new cell a coin (GOOD), beeps (WARN) or a whoop (BAD). Returns when it has played. */
enum ui_sound cardputer_ui_sound_start(void);
/* All the sounds in turn. */
enum ui_sound cardputer_ui_sound_test(void);
/* The start screen; the next cardputer_ui_render() replaces it. */
void cardputer_ui_splash(void);
enum ui_sound cardputer_ui_sound_cell(enum ui_level level);
/* The microSD card: looks for it (UI_SD_OK: it can be written), lets it go, adds a line to <name> in the logs' folder. */
enum ui_sd cardputer_ui_sd_open(void);
void cardputer_ui_sd_close(void);
void cardputer_ui_sd_folder(const char *name);
bool cardputer_ui_sd_add(const char *name, const char *head, const char *line);
/* A whole file in that folder: replaced in one step, read (NULL: none; the caller closes it), removed. */
bool cardputer_ui_sd_save(const char *name, bool (*write)(FILE *f, void *arg), void *arg);
FILE *cardputer_ui_sd_read(const char *name);
void cardputer_ui_sd_remove(const char *name);
/* The files of that folder, or of the folder sub in it, one call each; not a place to open or remove one. A file of a
 * subfolder is "sub/name"; saving makes the subfolder. */
void cardputer_ui_sd_list(const char *sub, void (*each)(const char *name, long bytes));
/* What the Serial page shows; it is read while the page is drawn. */
void cardputer_ui_serial(const struct serial_tail *t);
/* The help overlay (the `?` legend). */
void cardputer_ui_show_help(const struct ui_model *m);

#endif
