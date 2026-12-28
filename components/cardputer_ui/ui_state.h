/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The Cardputer screen state machine and key routing: which page is shown, the list selection,
 * the help overlay, and the quick actions the letters fire. Pure C, no ESP-IDF: built and tested
 * on the host (tests/ui_state_test.c). The drawing side (cardputer_ui.c) only reads the state. */
#ifndef UI_STATE_H_
#define UI_STATE_H_

#include <stdbool.h>
#include <stdint.h>

enum ui_page {
	UI_PAGE_OVERVIEW,   /* verdict, cell count, crystal, battery */
	UI_PAGE_CELLS,      /* list of cells; up/down selects; enter -> details */
	UI_PAGE_DETAILS,    /* the selected cell's fields; only from the list, up/down: the next one */
	UI_PAGE_CAPTURE,    /* what the DL chain saw: RA-RNTI, null cipher, redirect, IMSI request */
	UI_PAGE_METER,      /* the lock's signal, else the strongest cells */
	UI_PAGE_SETTINGS,   /* sound, log on the SD card, 15/20 MHz cells */
	UI_PAGE_DIAG,       /* clock correction, gain, heap, version, battery */
	UI_PAGE_SERIAL,     /* the last lines on the USB port */
	UI_PAGE_COUNT,
};

enum ui_key {
	UI_KEY_NONE = 0,
	UI_KEY_LEFT,
	UI_KEY_RIGHT,
	UI_KEY_UP,
	UI_KEY_DOWN,
	UI_KEY_ENTER,
	UI_KEY_ESC,
	UI_KEY_ASCII,
	UI_KEY_BUTTON,      /* G0: s, also while a name is typed */
};

struct ui_event { enum ui_key key; char ch; };            /* ch for UI_KEY_ASCII; for an arrow its key's character, 0 with Fn */

enum ui_run { UI_RUN_IDLE, UI_RUN_SCAN, UI_RUN_LOCK };     /* what the radio does now */

enum ui_log { UI_LOG_OFF, UI_LOG_ANON, UI_LOG_FULL, UI_LOG_COUNT };
enum ui_sd { UI_SD_UNUSED, UI_SD_OK, UI_SD_NONE, UI_SD_ERROR, UI_SD_MEMORY, UI_SD_FOLDER };
enum ui_sound { UI_SOUND_OK, UI_SOUND_CHIP, UI_SOUND_MEMORY, UI_SOUND_ERROR };
enum { UI_LINE_MAX = 47 };                                 /* a command typed on the Serial page; busy_line.h takes no more */
enum { UI_FOLDER_MAX = 20 };                               /* characters of the log folder's name */
enum ui_setting { UI_SET_SOUND, UI_SET_TEST, UI_SET_DIM, UI_SET_DARK, UI_SET_LOG, UI_SET_SERIAL, UI_SET_FOLDER, UI_SET_WIDE,
		  UI_SET_MONITOR, UI_SET_PAUSE, UI_SET_SLEEP, UI_SET_DAYS, UI_SET_SCANS, UI_SET_PRIO, UI_SET_COUNT };
enum ui_light { UI_LIGHT_FULL, UI_LIGHT_DIM, UI_LIGHT_OFF };
enum ui_clock { UI_CLOCK_NONE, UI_CLOCK_USB, UI_CLOCK_CELL }; /* where the date and time came from */

/* The list's order: `o` on its page takes the next. The channel is the EARFCN. */
enum ui_sort { UI_SORT_SEEN_UP, UI_SORT_SEEN_DOWN, UI_SORT_MHZ_UP, UI_SORT_MHZ_DOWN, UI_SORT_CH_UP, UI_SORT_CH_DOWN, UI_SORT_COUNT };
struct ui_row { uint32_t seen; int32_t khz, ch; int16_t pci; uint8_t at; }; /* seen: larger is later, 0: unknown; at: the caller's */
void ui_sort_rows(struct ui_row *r, int n, enum ui_sort by);
/* The row of this cell, which may have moved a point or two; -1: gone. */
int ui_find_row(const struct ui_row *r, int n, int32_t khz, int pci);

struct ui_model {                                          /* the data the screens show */
	int ncells, nlist, sel;                                  /* cells of this run; with the earlier ones, as in the list; 0..nlist-1 */
	enum ui_run run; int scan_khz, permille;                 /* permille: how much of the scan is done */
	bool monitor; int pass;                                  /* the setting; the pass that runs, 0: a single scan */
	int dim_s, dark_s;                                       /* no key for so long: the screen dims, goes off; 0: never */
	int pause_s; bool deep;                                  /* a monitor's pause between two passes, 0: none; its sleep */
	bool pausing;                                            /* it is about to sleep */
	bool paused;                                             /* a stopped scan can go on */
	bool stopping;                                           /* asked, not stopped yet */
	unsigned tick;                                           /* moves the icon while the radio works */
	int batt_pct; bool charging;                             /* charging: the voltage rises (a guess) */
	bool host;                                               /* a computer on the USB port: there is power for sure */
	bool sound, wide, prio, sound_tested; enum ui_sound sound_state; enum ui_log log; enum ui_sd sd;
	bool serial, usb;                                        /* serial log on the card; the USB port is in use */
	char folder[UI_FOLDER_MAX + 1];                          /* the logs' folder on the card */
	bool unsaved;                                            /* the last setting did not fit in the flash */
	int days, scans, known;                                  /* a known cell is forgotten after; how many there are */
	enum ui_clock clock; int64_t utc;                        /* Unix seconds */
	uint64_t seen_mask; int lte_prio, legacy_prio; bool lte_set, legacy_set;
	int crystal_ppb; bool crystal_stored;
	int signal_db, snr_db;                                   /* the strongest cell of the last scan */
	bool heard; int lock_signal_db, lock_snr_db;             /* the cell a lock follows, now */
};

enum { UI_LIGHT_TIMES = 10 };

enum ui_action {
	UI_ACT_NONE = 0,
	UI_ACT_SCAN,        /* start, or go on with a stopped scan */
	UI_ACT_NEW,         /* start over */
	UI_ACT_STOP,        /* the scan or the lock that runs */
	UI_ACT_LOCK,
	UI_ACT_XTAL,
	UI_ACT_DIAG,
	UI_ACT_RESET,
	UI_ACT_HELP,
	UI_ACT_SHOT,        /* the screen as a picture on the SD card; the help stays open */
	UI_ACT_SETTING,     /* the next value of setting ui_state.set */
	UI_ACT_LINE,        /* the command in ui_state.text, to the console; who runs it empties the text */
};

/* edit: the folder's name is typed into text; enter gives UI_ACT_SETTING with set UI_SET_FOLDER, esc drops it.
 * On the Serial page it is a command: enter gives UI_ACT_LINE and typing goes on, esc ends it. */
struct ui_state { enum ui_page page; int sel; bool help; int set; enum ui_sort sort; bool edit; char text[UI_LINE_MAX + 1]; };

/* Apply a key: page switching, selection, help toggle, quick-action letters. Fills *act.
 * While help is open any key closes it (act stays UI_ACT_NONE, the page does not move).
 * While a scan or a lock runs the pages stay usable: only s (and l or enter on the Meter for a lock) stops it,
 * and what needs the radio does nothing. Returns the action. */
enum ui_action ui_state_key(struct ui_state *s, struct ui_event e, const struct ui_model *m);
/* The screen after idle_s without a key. */
enum ui_light ui_light_of(int64_t idle_s, int dim_s, int dark_s);
/* The times that Settings offers for the screen, in seconds, 0 (never) first; the one after s. */
extern const uint16_t ui_light_times[UI_LIGHT_TIMES];
int ui_time_next(const uint16_t *list, int n, int s);
/* "off", "45 s", "5 min", "1 h" */
void ui_time_text(char out[12], int s);
const char *ui_state_title(const struct ui_state *s);
const char *ui_state_hint(const struct ui_state *s, const struct ui_model *m);
/* Quick actions: s scan, n new scan, l lock, x xtal, d diag, r reset, c screenshot, ? / h help. 0: none. */
enum ui_action ui_action_of(char ch);

#endif
