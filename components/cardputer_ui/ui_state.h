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
	UI_PAGE_DETAILS,    /* the selected cell's fields + priority verdict */
	UI_PAGE_CAPTURE,    /* what the DL chain saw: RA-RNTI, null cipher, redirect, IMSI request */
	UI_PAGE_METER,      /* live lock signal (the scan_lock meter) */
	UI_PAGE_DIAG,       /* xtal, gain, ppb, heap, version, reset */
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
};

struct ui_event { enum ui_key key; char ch; };            /* ch only for UI_KEY_ASCII */

struct ui_model {                                          /* the data the screens show */
	int ncells, sel;                                         /* list selection (0..ncells-1) */
	bool scan_running; int batt_pct; bool charging;
	uint64_t seen_mask; int lte_prio, legacy_prio; bool lte_set, legacy_set;
	int crystal_ppb; bool crystal_stored;
	int signal_db, snr_db;
};

enum ui_action {
	UI_ACT_NONE = 0,
	UI_ACT_SCAN,
	UI_ACT_LOCK,
	UI_ACT_XTAL,
	UI_ACT_DIAG,
	UI_ACT_RESET,
	UI_ACT_HELP,
	UI_ACT_REFERENCE,
};

struct ui_state { enum ui_page page; int sel; bool help; };

/* Apply a key: page switching, selection, help toggle, quick-action letters. Fills *act.
 * While help is open any key closes it (act stays UI_ACT_NONE, the page does not move).
 * act may be NULL. Returns the action. */
enum ui_action ui_state_key(struct ui_state *s, struct ui_event e, const struct ui_model *m);
const char *ui_state_title(const struct ui_state *s);
const char *ui_state_hint(const struct ui_state *s);
/* Quick actions: s scan, l lock, x xtal, d diag, r reset, ? / h help. 0: none. */
enum ui_action ui_action_of(char ch);

#endif
