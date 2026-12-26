/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The board layer of cell_scan (board.h): no-op on the SuperMini, the Cardputer ADV screen/keyboard on
 * CONFIG_CELL_SCAN_BOARD_CARDPUTER. Converts the scan cells (scan.h) into the screens' ui_cell and the
 * verdicts (scan_verdict.h) into the model, so cardputer_ui stays free of the scanner's headers. */
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "sdkconfig.h"

#include "board.h"
#include "scan.h"
#include "scan_verdict.h"

#if CONFIG_CELL_SCAN_BOARD_CARDPUTER

#include "board_xtal.h"
#include "cardputer_ui.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "scan_log.h"
#include "scan_saved.h"
#include "sdr_os.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const struct cell *g_scan_cells;	/* app_main.c's array: converted when drawn, a second copy costs 9 KB of RAM */
static struct ui_state g_state = {.page = UI_PAGE_OVERVIEW, .sel = 0, .help = false};
static struct ui_model g_model;
static bool g_busy;	/* a command runs */
static bool g_keep;	/* the scan that runs is kept in flash */
static int g_kept_permille;
static unsigned g_boot;
static bool g_anon_due;	/* a scan ran since the last anonymous line */
static struct serial_tail g_serial;	/* the console's last output */
static int64_t g_usb_us = INT64_MIN / 2;	/* the last byte that came in on the USB port */
static bool g_usb_cmd;	/* the command that runs came from there */
static bool g_stop;	/* the stop key: kept until the scan or the lock takes it */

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

static enum ui_level verdict_level(enum scan_cell_verdict v)
{
	return v == SCAN_CELL_CLEAN ? UI_LVL_GOOD : v == SCAN_CELL_HINT || v == SCAN_CELL_LEGACY_ONLY ? UI_LVL_WARN : UI_LVL_BAD;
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
	const unsigned now = (unsigned)(esp_timer_get_time() / 1000000) + 1;
	u->age_s = !c->heard_s ? -1 : now > c->heard_s ? (int)(now - c->heard_s) : 0;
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
				 why == SCAN_DETAILS_OK ? scan_sib1_why(c) : scan_details_text(why));
	}
	const enum scan_cell_verdict v = cell_verdict(c);
	/* Nothing found in a cell whose SIB1 was not read says nothing about it: not "clean". */
	const bool unread = v == SCAN_CELL_CLEAN && !c->sib1;
	snprintf(u->verdict, sizeof(u->verdict), "%s", unread ? "not read" : scan_cell_verdict_name(v));
	u->level = unread ? UI_LVL_UNKNOWN : verdict_level(v);
}

void board_cells(const struct cell *cells, int n)
{
	if (n < 0 || !cells) n = 0;
	if (n > UI_CELLS_MAX) n = UI_CELLS_MAX;
	g_scan_cells = cells;
	cardputer_ui_set_cells(ui_cell_at, n);
}

static int tenths(float db) { return (int)(db * 10.0f + (db < 0 ? -0.5f : 0.5f)); }

/* A line on the card. Without a card the scan goes on; it is looked for again at the next scan or on Settings. */
static void log_line(const char *name, const char *head, const char *line)
{
	if (g_model.sd == UI_SD_OK && !cardputer_ui_sd_add(name, head, line)) g_model.sd = UI_SD_ERROR;
}

static portMUX_TYPE g_serial_lock = portMUX_INITIALIZER_UNLOCKED; /* the PHY worker may print too */

static void serial_flush(void)
{
	static bool busy;
	char chunk[SERIAL_ROOM / 2 + 1];
	uint32_t lost;

	if (busy) return; /* a driver's message about the card, printed from here */
	busy = true;
	while (g_model.serial && g_model.sd == UI_SD_OK && serial_waiting(&g_serial)) {
		portENTER_CRITICAL(&g_serial_lock);
		(void)serial_take(&g_serial, chunk, sizeof(chunk), &lost);
		portEXIT_CRITICAL(&g_serial_lock);
		if (lost) {
			char note[40];
			(void)snprintf(note, sizeof(note), "\n[%u characters lost]\n", (unsigned)lost);
			log_line("serial.txt", "", note);
		}
		log_line("serial.txt", "", chunk);
	}
	busy = false;
}

static TaskHandle_t g_task;	/* the one that scans and runs the screens */

/* sdr_console_set_tap(): any task. The card is written from ours only, before the next text would push this one out. */
static void serial_tap(const char *buf, size_t len)
{
	portENTER_CRITICAL(&g_serial_lock);
	serial_put(&g_serial, buf, len);
	portEXIT_CRITICAL(&g_serial_lock);
	if (g_model.serial && serial_waiting(&g_serial) > SERIAL_ROOM * 3 / 4 && xTaskGetCurrentTaskHandle() == g_task) serial_flush();
}

/* Between captures: the rest of the text to the card every few seconds, the icon off when the port is quiet. True: draw. */
static bool serial_tick(void)
{
	static int64_t flushed;
	static uint32_t drawn;
	const int64_t now = esp_timer_get_time();
	const bool usb = g_usb_cmd || now - g_usb_us < 3000000;
	bool draw = usb != g_model.usb;

	g_model.usb = usb;
	if (now - flushed > 5000000) {
		flushed = now;
		serial_flush();
	}
	if (g_state.page == UI_PAGE_SERIAL && drawn != g_serial.in) {
		drawn = g_serial.in;
		draw = true;
	}
	return draw;
}

static void log_card(void)
{
	g_model.sd = g_model.log == UI_LOG_OFF && !g_model.serial ? UI_SD_UNUSED : cardputer_ui_sd_open();
}

static enum ui_level heard_level(enum scan_cell_verdict v) { return v == SCAN_CELL_CLEAN ? UI_LVL_GOOD : verdict_level(v); }

/* A cell just found or read better: kept, logged, heard. */
static void new_cell(struct cell *c, int32_t khz, int n, int permille)
{
	const int i = g_scan_cells ? (int)(c - g_scan_cells) : -1;
	const enum scan_cell_verdict v = cell_verdict(c);
	const enum ui_level level = heard_level(v);

	const bool tell = c->told <= (uint8_t)level;

	if (tell) c->told = (uint8_t)(level + 1);
	if (g_keep && g_scan_cells) {
		(void)scan_saved_cell(i, c);
		(void)scan_saved_place(&(struct scan_place){.next_khz = khz, .n = (int16_t)n, .permille = (int16_t)permille});
	}
	if (g_model.log == UI_LOG_FULL) {
		char line[400];
		if (scan_log_full(line, sizeof(line), c, v, g_boot, (unsigned)(esp_timer_get_time() / 1000000)) > 0)
			log_line("full.csv", scan_log_full_head, line);
	}
	/* Once for a cell, also over a monitor's passes; again only when a reading makes it worse. */
	if (tell && g_model.sound) g_model.sound_state = cardputer_ui_sound_cell(level);
}

/* scan_progress (scan.h): the screen while a scan or a lock runs. */
static void board_progress(int32_t khz, int n, int permille, struct cell *seen)
{
	g_model.scan_khz = (int)khz;
	if (n >= 0) {
		g_model.ncells = n;
		g_model.permille = permille;
		if (g_scan_cells) board_cells(g_scan_cells, n);
		board_frame();
		if (seen) {
			new_cell(seen, khz, n, permille);
		} else if (g_keep && permille - g_kept_permille >= 20) { /* about every 2 % */
			g_kept_permille = permille;
			(void)scan_saved_place(&(struct scan_place){.next_khz = khz, .n = (int16_t)n, .permille = (int16_t)permille});
		}
		return;
	}
	if (seen) {
		g_model.heard = seen->pci >= 0;
		g_model.lock_signal_db = tenths(seen->signal_db);
		g_model.lock_snr_db = tenths(seen->snr_db);
		if (g_model.log == UI_LOG_FULL && g_model.heard) {
			char line[80];
			(void)snprintf(line, sizeof(line), "%08x,%u,%ld.%ld,%d,%.1f,%.1f\n", g_boot, (unsigned)(esp_timer_get_time() / 1000000),
				       (long)(khz / 1000), (long)(khz % 1000 / 100), seen->pci, (double)seen->signal_db, (double)seen->snr_db);
			log_line("follow.csv", "boot,uptime_s,mhz,pci,signal_db,snr_db\n", line);
		}
	}
	board_frame();
}

void board_busy(bool busy)
{
	g_busy = busy;
	g_usb_cmd = busy && esp_timer_get_time() - g_usb_us < 1000000;
	g_stop = g_model.stopping = false;
	g_model.run = UI_RUN_IDLE;
	if (!busy || serial_tick()) board_frame();
}

void board_scan_start(const struct cell *cells, bool keep, bool resume)
{
	if (!resume) scan_saved_clear();
	g_keep = keep;
	g_anon_due = true;
	g_kept_permille = resume ? g_model.permille : 0;
	log_card();
	g_scan_cells = cells;
	g_model.run = UI_RUN_SCAN;
	g_model.paused = false;
	g_model.pass = scan_pass > 1 || (keep && g_model.monitor) ? scan_pass : 0;
	if (!resume) cardputer_ui_summary("", UI_LVL_UNKNOWN); /* a monitor's next pass keeps the last verdict on show */
}

void board_lock_start(void)
{
	log_card();
	g_model.run = UI_RUN_LOCK;
	g_model.heard = false;
}

bool board_monitor(bool on)
{
	(void)on;
	return g_model.monitor;
}

void board_monitor_set(bool on) { g_model.monitor = on; }

void board_paused(int32_t khz)
{
	g_model.paused = khz != 0;
	if (khz) g_model.scan_khz = (int)khz;
	if (!g_keep) return;
	g_keep = false;
	if (!khz) {
		scan_saved_clear();
		return;
	}
	for (int i = 0; i < g_model.ncells && g_scan_cells; i++) (void)scan_saved_cell(i, &g_scan_cells[i]); /* sorted now */
	(void)scan_saved_place(&(struct scan_place){.next_khz = khz, .n = (int16_t)g_model.ncells, .permille = (int16_t)g_model.permille});
}

int32_t board_scan_restore(struct cell *cells, int max, int *n)
{
	struct scan_place p;

	if (!scan_saved_load(cells, max, &p)) return 0;
	*n = p.n;
	for (int i = 0; i < p.n; i++) cells[i].heard_s = 0; /* before this start */
	g_model.permille = p.permille;
	board_paused(p.next_khz);
	board_scan_done(cells, p.n);
	return p.next_khz;
}

static void setting(enum ui_setting which)
{
	if (which == UI_SET_SOUND) {
		g_model.sound = !g_model.sound;
		(void)board_value_store("ui_sound", g_model.sound);
		if (g_model.sound) g_model.sound_state = cardputer_ui_sound_start();
	} else if (which == UI_SET_TEST) { /* also with the sounds off */
		g_model.sound_state = cardputer_ui_sound_test();
		g_model.sound_tested = true;
	} else if (which == UI_SET_WIDE) {
		g_model.wide = scan_wide = !scan_wide;
		(void)board_value_store("ui_wide", scan_wide);
	} else if (which == UI_SET_MONITOR) {
		g_model.monitor = !g_model.monitor;
		(void)board_value_store("ui_monitor", g_model.monitor);
	} else if (which == UI_SET_LOG) {
		g_model.log = (enum ui_log)((g_model.log + 1) % UI_LOG_COUNT);
		(void)board_value_store("ui_log", g_model.log);
		if (g_model.log == UI_LOG_OFF && !g_model.serial) cardputer_ui_sd_close();
		log_card();
	} else if (which == UI_SET_SERIAL) {
		if (g_model.serial) serial_flush();
		else serial_skip(&g_serial); /* from now on */
		g_model.serial = !g_model.serial;
		(void)board_value_store("ui_serial", g_model.serial);
		if (g_model.log == UI_LOG_OFF && !g_model.serial) cardputer_ui_sd_close();
		log_card();
	} else if (which == UI_SET_FOLDER) {
		serial_flush();
		(void)snprintf(g_model.folder, sizeof(g_model.folder), "%s", g_state.text);
		(void)board_text_store("ui_folder", g_model.folder);
		cardputer_ui_sd_folder(g_model.folder);
		g_model.sd = cardputer_ui_sd_open(); /* also with the logs off: makes the folder and says whether it can */
		if (g_model.log == UI_LOG_OFF && !g_model.serial) cardputer_ui_sd_close();
	}
}

void board_started(void)
{
	const int64_t splash_end = esp_timer_get_time() + 3000000;
	int32_t v;

	cardputer_ui_splash();
	g_boot = (unsigned)esp_random();
	g_model.sound = board_value_load("ui_sound", &v) != 0 || v != 0; /* on until switched off */
	g_model.log = board_value_load("ui_log", &v) == 0 && v > UI_LOG_OFF && v < UI_LOG_COUNT ? (enum ui_log)v : UI_LOG_OFF;
	g_model.wide = scan_wide = board_value_load("ui_wide", &v) != 0 || v != 0;
	g_model.monitor = board_value_load("ui_monitor", &v) == 0 && v != 0;
	g_model.serial = board_value_load("ui_serial", &v) == 0 && v != 0;
	if (board_text_load("ui_folder", g_model.folder, sizeof(g_model.folder)) != 0 || !g_model.folder[0])
		(void)snprintf(g_model.folder, sizeof(g_model.folder), "stinglite");
	cardputer_ui_sd_folder(g_model.folder);
	if (g_model.sound) g_model.sound_state = cardputer_ui_sound_start();
	log_card();
	while (esp_timer_get_time() < splash_end && cardputer_ui_event().key == UI_KEY_NONE) sdr_sleep_us(20000);
}

void board_message(const char *line) { cardputer_ui_summary(line, UI_LVL_BAD); }

void board_crystal(int32_t ppb, bool stored)
{
	g_model.crystal_ppb = (int)ppb;
	g_model.crystal_stored = stored;
}

/* Update the model from a scan: the cell count, the worst verdict (scan_detect_worst), the crystal, the
 * battery; the summary line of `scan_print`'s verdict for the Overview page. */
void board_scan_done(const struct cell *cells, int n)
{
	enum scan_cell_verdict cvs[SCAN_CELLS_MAX];
	const int lim = n < SCAN_CELLS_MAX ? n : SCAN_CELLS_MAX;

	int unread = 0;

	for (int i = 0; i < lim; i++) {
		cvs[i] = cell_verdict(&cells[i]);
		unread += !cells[i].sib1;
	}
	g_model.ncells = n;
	if (g_model.log == UI_LOG_ANON && g_anon_due) {
		char line[96];
		if (scan_log_anon(line, sizeof(line), cells, cvs, lim, !g_model.paused) > 0) log_line("anon.csv", scan_log_anon_head, line);
	}
	if (g_model.log == UI_LOG_FULL && g_anon_due) {
		char line[120];
		if (scan_log_scan(line, sizeof(line), &scan_stats, n, !g_model.paused, g_boot, (unsigned)(esp_timer_get_time() / 1000000)) > 0)
			log_line("scans.csv", scan_log_scan_head, line);
	}
	g_anon_due = false;
	g_model.seen_mask = 0;
	g_model.lte_set = g_model.legacy_set = false;
	g_model.lte_prio = g_model.legacy_prio = 0;
	if (lim > 0) {
		const struct cell *c = &cells[0]; /* the strongest */

		for (int i = 1; i < lim; i++)
			if (cells[i].signal_db > c->signal_db) c = &cells[i];
		g_model.seen_mask = c->sib_seen_mask;
		g_model.lte_set = c->lte_prio_set;
		g_model.legacy_set = c->legacy_prio_set;
		g_model.lte_prio = c->lte_prio;
		g_model.legacy_prio = c->legacy_prio;
		g_model.signal_db = tenths(c->signal_db);
		g_model.snr_db = tenths(c->snr_db);
	}
	/* the worst verdict is what the Overview names; scan_detect_worst over the cells' verdicts */
	const enum scan_cell_verdict worst = lim > 0 ? scan_detect_worst(cvs, lim) : SCAN_CELL_CLEAN;
	char sum[UI_COLS + 1];

	if (lim <= 0 && scan_stats.not_heard) (void)snprintf(sum, sizeof(sum), "no cells, %d points not heard", scan_stats.not_heard);
	else if (lim <= 0 && scan_stats.weak) (void)snprintf(sum, sizeof(sum), "no cells, %d too weak", scan_stats.weak);
	else if (lim <= 0) (void)snprintf(sum, sizeof(sum), "no cells");
	else if (worst == SCAN_CELL_CLEAN && unread == lim) (void)snprintf(sum, sizeof(sum), "none, no cell was read");
	else if (unread) (void)snprintf(sum, sizeof(sum), "%s, %d/%d not read", scan_cell_verdict_name(worst), unread, lim);
	else (void)snprintf(sum, sizeof(sum), "%s (%d cells)", scan_cell_verdict_name(worst), lim);
	cardputer_ui_summary(sum, lim <= 0 || (worst == SCAN_CELL_CLEAN && unread == lim) ? UI_LVL_UNKNOWN : verdict_level(worst));
	board_cells(cells, lim);
}

void board_diag_info(const char *stamp, const char *heap, const char *gain)
{
	cardputer_ui_diag_info(stamp, heap, gain);
}

void board_model(struct ui_model *m)
{
	if (!m) return;
	*m = g_model;
	m->sel = g_state.sel;
}

void board_frame(void)
{
	struct ui_model m;
	struct ui_state *s = board_state();

	if (!s) return;
	board_model(&m);
	cardputer_ui_render(s, &m);
}

static void stop_running(void)
{
	g_stop = g_model.stopping = true;
}

/* One waiting key through the screens. */
static void board_keys(void)
{
	const struct ui_event e = cardputer_ui_event();
	struct ui_model m;

	if (e.key == UI_KEY_NONE) return;
	board_model(&m);
	cardputer_ui_key(&g_state, e, &m); /* starts a scan too: it comes back when that ends */
	board_frame();
}

/* scan_poll (scan.h): the keys and the moving icon while a scan or a lock runs. */
static bool board_poll(void)
{
	const unsigned tick = (unsigned)(esp_timer_get_time() / 300000);

	board_keys();
	(void)serial_tick(); /* drawn with the tick */
	if (tick != g_model.tick) {
		g_model.tick = tick;
		board_frame();
	}
	return g_stop;
}

/* The shell's input: the keys drive the screens, the text comes from the USB console as on the other boards. */
static int board_getc(void)
{
	if (g_busy) {
		if (board_poll()) {
			g_stop = false;
			return 0x1B; /* taken as the key that stops a scan or a lock */
		}
	} else {
		board_keys();
		const bool batt = cardputer_ui_battery(&g_model.batt_pct, &g_model.charging);
		if (serial_tick() || batt) board_frame();
	}
	const int ch = sdr_console_getc();
	if (ch >= 0) g_usb_us = esp_timer_get_time();
	return ch;
}

void board_display_init(const struct board_actions *b)
{
	const struct ui_actions a = {.scan = b->scan, .scan_new = b->scan_new, .stop = stop_running, .lock = b->lock,
				     .xtal = b->xtal, .diag = b->diag, .reset = b->reset, .setting = setting};

	const int rc = cardputer_ui_init(&a);

	g_task = xTaskGetCurrentTaskHandle();
	cardputer_ui_serial(&g_serial);
	sdr_console_set_tap(serial_tap);

	if (rc != 0) {
		sdr_console_printf("cell_scan: the screen did not start (%d)\n", rc);
		return;
	}
	scan_progress = board_progress;
	scan_poll = board_poll;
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

void board_busy(bool busy) { (void)busy; }
void board_message(const char *line) { (void)line; }
void board_scan_start(const struct cell *cells, bool keep, bool resume) { (void)cells; (void)keep; (void)resume; }
void board_lock_start(void) {}
bool board_monitor(bool on) { return on; }
void board_monitor_set(bool on) { (void)on; }
void board_paused(int32_t khz) { (void)khz; }
int32_t board_scan_restore(struct cell *cells, int max, int *n) { (void)cells; (void)max; (void)n; return 0; }
void board_started(void) {}
void board_crystal(int32_t ppb, bool stored) { (void)ppb; (void)stored; }
void board_diag_info(const char *stamp, const char *heap, const char *gain)
{
	(void)stamp; (void)heap; (void)gain;
}
void board_scan_done(const struct cell *cells, int n) { (void)cells; (void)n; }
void board_display_init(const struct board_actions *a) { (void)a; }
void board_frame(void) {}
void board_cells(const struct cell *cells, int n) { (void)cells; (void)n; }
void board_model(struct ui_model *m) { if (m) memset(m, 0, sizeof(*m)); }
int (*board_getc_hook(void))(void) { return NULL; }
int board_has_screen(void) { return 0; }
struct ui_state *board_state(void) { return NULL; }

#endif
