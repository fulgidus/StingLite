/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The board layer of cell_scan (board.h): no-op on the SuperMini, the Cardputer ADV screen/keyboard on
 * CONFIG_CELL_SCAN_BOARD_CARDPUTER. Converts the scan cells (scan.h) into the screens' ui_cell and the
 * verdicts (scan_verdict.h) into the model, so cardputer_ui stays free of the scanner's headers. */
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "sdkconfig.h"

#include "board.h"
#include "scan.h"
#include "scan_verdict.h"

#if CONFIG_CELL_SCAN_BOARD_CARDPUTER

#include "cardputer_ui.h"
#include "sdr_os.h"

static const struct cell *g_scan_cells;	/* app_main.c's array: converted when drawn, a second copy costs 9 KB of RAM */
static struct ui_state g_state = {.page = UI_PAGE_OVERVIEW, .sel = 0, .help = false};
static struct ui_model g_model;
static int g_ncells;

/* The detection engine's verdict for one cell (scan_verdict.h): downgrade from the priorities decoded (plus
 * the soft hints the SIB1 schedule gives) and the downlink signals the foreign chain sets. */
static enum scan_cell_verdict cell_verdict(const struct cell *c)
{
	struct scan_signals sg = {0};

	const enum scan_downgrade dg = scan_downgrade_verdict(c->lte_prio_set, c->lte_prio, c->legacy_prio_set,
							     c->legacy_prio);
	sg.downgrade = dg == SCAN_DOWNGRADE_PREFERS_LEGACY;
	sg.legacy_only = dg == SCAN_DOWNGRADE_LEGACY_ONLY;
	sg.redirect_rat = c->redirect_rat;
	sg.null_cipher = c->null_cipher;
	sg.imsi_high = c->imsi_verdict == SCAN_IMSI_HIGH;
	if (c->sib1) {
		const unsigned sib1a = scan_sib1_anomalies(c->n_sched, (unsigned)c->si.nplmn, c->si.barred);
		const unsigned sia = c->si_overflow ? SCAN_SI_ANOM_WINDOW_OVERFLOW : SCAN_SI_ANOM_NONE;
		const uint64_t unseen = scan_si_unseen(c->sib_schedule_mask, c->sib_seen_mask);
		const unsigned ida = scan_cell_identity_anomalies(c->khz, (unsigned)c->si.band, c->pci);
		const unsigned ph = scan_priority_hints(c->lte_prio_set, c->lte_prio, c->legacy_prio_set,
							c->legacy_prio);
		sg.hint = scan_cell_flagged(scan_sib1_incomplete(c->n_sched), sib1a, sia, unseen != 0, ph, ida);
	}
	return scan_detect(&sg);
}

/* Cell i of the last scan as the screens show it. */
static void ui_cell_at(int i, struct ui_cell *u)
{
	const struct cell *c = &g_scan_cells[i];

	memset(u, 0, sizeof(*u));
	u->khz = c->khz;
	u->band = scan_band_of_khz(c->khz);
	u->pci = c->pci;
	u->signal_db = (int)(c->signal_db * 10.0f + (c->signal_db < 0 ? -0.5f : 0.5f));
	u->snr_db = (int)(c->snr_db * 10.0f + (c->snr_db < 0 ? -0.5f : 0.5f));
	u->width_mhz = c->nprb ? (c->nprb == 6 ? 1 : c->nprb / 5) : 0;
	u->ports = c->ports;
	u->sib1 = c->sib1;
	if (c->sib1) {
		u->tac = c->si.tac;
		u->cell_id = c->si.cell_id;
		u->barred = c->si.barred;
		u->nplmn = (unsigned)c->si.nplmn;
		size_t at = 0;

		for (int j = 0; j < c->si.nplmn && at + 12 < sizeof(u->plmn); j++)
			at += (size_t)snprintf(u->plmn + at, sizeof(u->plmn) - at, "%s%03d/%0*d", j ? " " : "",
					       c->si.plmn[j].mcc, c->si.plmn[j].mnc_digits, c->si.plmn[j].mnc);
	}
	u->lte_prio = c->lte_prio;
	u->legacy_prio = c->legacy_prio;
	u->lte_set = c->lte_prio_set;
	u->legacy_set = c->legacy_prio_set;
	u->sib_seen_mask = c->sib_seen_mask;
	u->prach_index = c->prach_index;
	u->null_cipher = c->null_cipher;
	if (c->prach_index >= 0) {
		uint16_t ra[10], ra_odd[10];
		const unsigned ne = scan_rnti_ra_list((unsigned)c->prach_index, 0, ra, 10);
		const unsigned no = scan_rnti_ra_list((unsigned)c->prach_index, 1, ra_odd, 10);
		size_t at = 0;

		for (unsigned j = 0; j < ne && at + 8 < sizeof(u->ra_rnti); j++)
			at += (size_t)snprintf(u->ra_rnti + at, sizeof(u->ra_rnti) - at, "%s%u", j ? "," : "",
					       ra[j]);
		for (unsigned j = 0; j < no && at + 8 < sizeof(u->ra_rnti); j++)
			at += (size_t)snprintf(u->ra_rnti + at, sizeof(u->ra_rnti) - at, "%s%u",
					       (j || ne) ? "," : "", ra_odd[j]);
	}
	snprintf(u->redirect, sizeof(u->redirect), "%s",
		 scan_redirect_downgrade(c->redirect_rat) ? scan_redirect_name(c->redirect_rat) : "none");
	snprintf(u->imsi, sizeof(u->imsi), "%s",
		 c->imsi_verdict == SCAN_IMSI_HIGH ? "high"
		 : c->imsi_verdict == SCAN_IMSI_INFO ? "info" : "no");
	{
		size_t at = 0;

		for (int s = 3; s <= 7 && at + 4 < sizeof(u->seen_sibs); s++)
			if (c->sib_seen_mask & (1ULL << s))
				at += (size_t)snprintf(u->seen_sibs + at, sizeof(u->seen_sibs) - at, "%s%d",
						       at ? "," : "", s);
	}
	{
		const enum scan_details_reason why = scan_mib_accept(c->nprb, c->ports, c->layout);

		if (!c->sib1)
			snprintf(u->reason, sizeof(u->reason), "%s",
				 why && scan_details_text(why) ? scan_details_text(why) : "SIB1 not decoded");
	}
	snprintf(u->verdict, sizeof(u->verdict), "%s", scan_cell_verdict_name(cell_verdict(c)));
}

void board_cells(const struct cell *cells, int n)
{
	if (n < 0 || !cells) n = 0;
	if (n > UI_CELLS_MAX) n = UI_CELLS_MAX;
	g_scan_cells = cells;
	g_ncells = n;
	cardputer_ui_set_cells(ui_cell_at, n);
}

void board_battery_update(int pct, bool charging)
{
	g_model.batt_pct = pct;
	g_model.charging = charging;
}

/* Update the model from a scan: the cell count, the worst verdict (scan_detect_worst), the crystal, the
 * battery; the summary line of `scan_print`'s verdict for the Overview page. */
void board_scan_done(const struct cell *cells, int n, bool crystal_stored)
{
	enum scan_cell_verdict cvs[SCAN_CELLS_MAX];
	const int lim = n < SCAN_CELLS_MAX ? n : SCAN_CELLS_MAX;

	for (int i = 0; i < lim; i++) cvs[i] = cell_verdict(&cells[i]);
	g_model.ncells = n;
	g_model.scan_running = false;
	g_model.crystal_stored = crystal_stored;
	g_model.seen_mask = 0;
	g_model.lte_set = g_model.legacy_set = false;
	g_model.lte_prio = g_model.legacy_prio = 0;
	if (lim > 0) {
		const struct cell *c = &cells[0];

		g_model.seen_mask = c->sib_seen_mask;
		g_model.lte_set = c->lte_prio_set;
		g_model.legacy_set = c->legacy_prio_set;
		g_model.lte_prio = c->lte_prio;
		g_model.legacy_prio = c->legacy_prio;
		g_model.signal_db = (int)(c->signal_db * 10.0f + (c->signal_db < 0 ? -0.5f : 0.5f));
		g_model.snr_db = (int)(c->snr_db * 10.0f + (c->snr_db < 0 ? -0.5f : 0.5f));
	}
	/* the worst verdict is what the Overview names; scan_detect_worst over the cells' verdicts */
	const enum scan_cell_verdict worst = lim > 0 ? scan_detect_worst(cvs, lim) : SCAN_CELL_CLEAN;
	char sum[UI_COLS + 1];

	(void)snprintf(sum, sizeof(sum), "%s (%d cells)", scan_cell_verdict_name(worst), n);
	cardputer_ui_summary(sum);
	board_cells(cells, lim);
}

void board_diag_info(const char *stamp, const char *heap, const char *gain)
{
	cardputer_ui_diag_info(stamp, heap, gain);
}

void board_model(struct ui_model *m)
{
	if (!m) return;
	memset(m, 0, sizeof(*m));
	m->ncells = g_model.ncells;
	m->sel = g_state.sel;
	m->scan_running = g_model.scan_running;
	m->batt_pct = g_model.batt_pct;
	m->charging = g_model.charging;
	m->seen_mask = g_model.seen_mask;
	m->lte_prio = g_model.lte_prio;
	m->legacy_prio = g_model.legacy_prio;
	m->lte_set = g_model.lte_set;
	m->legacy_set = g_model.legacy_set;
	m->crystal_ppb = g_model.crystal_ppb;
	m->crystal_stored = g_model.crystal_stored;
	m->signal_db = g_model.signal_db;
	m->snr_db = g_model.snr_db;
}

void board_frame(void)
{
	struct ui_model m;
	struct ui_state *s = board_state();

	if (!s) return;
	board_model(&m);
	cardputer_ui_poll(s, &m);
	cardputer_ui_render(s, &m);
}

void board_display_init(void (*scan)(void), void (*lock)(void), void (*xtal)(void), void (*diag)(void),
			void (*reset)(void))
{
	const struct ui_actions a = {.scan = scan, .lock = lock, .xtal = xtal, .diag = diag, .reset = reset};

	if (cardputer_ui_init(&a) != 0) return;
	(void)g_ncells;
	g_state.page = UI_PAGE_OVERVIEW;
}

static int board_getc(void)
{
	return cardputer_ui_getc(-1);
}

int (*board_getc_hook(void))(void)
{
	return board_getc;
}

int board_has_screen(void)
{
	return 1;
}

struct ui_state *board_state(void)
{
	return &g_state;
}

#else /* SuperMini: no screen, no keyboard. */

void board_battery_update(int pct, bool charging) { (void)pct; (void)charging; }
void board_diag_info(const char *stamp, const char *heap, const char *gain)
{
	(void)stamp; (void)heap; (void)gain;
}
void board_scan_done(const struct cell *cells, int n, bool crystal_stored)
{
	(void)cells; (void)n; (void)crystal_stored;
}
void board_display_init(void (*scan)(void), void (*lock)(void), void (*xtal)(void), void (*diag)(void),
			void (*reset)(void))
{
	(void)scan; (void)lock; (void)xtal; (void)diag; (void)reset;
}
void board_frame(void) {}
void board_cells(const struct cell *cells, int n) { (void)cells; (void)n; }
void board_model(struct ui_model *m) { if (m) memset(m, 0, sizeof(*m)); }
int (*board_getc_hook(void))(void) { return NULL; }
int board_has_screen(void) { return 0; }
struct ui_state *board_state(void) { return NULL; }

#endif
