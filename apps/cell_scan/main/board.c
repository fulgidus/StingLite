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
#include "board_xtal.h"
#include "busy_line.h"
#include "wall_clock.h"
#include "sdr_os.h"
#include "scan_saved.h"

#if CONFIG_CELL_SCAN_BOARD_CARDPUTER

#include "cardputer_ui.h"
_Static_assert(UI_LINE_MAX == BUSY_LINE - 1, "a typed command must also fit while a scan runs");
#include "driver/usb_serial_jtag.h"
#include "esp_random.h"
#include "esp_rtc_time.h"
#include "esp_sdr/esp_sdr.h"
#include "esp_timer.h"
#include "scan_log.h"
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
static int64_t g_key_us;	/* the last key: the screen's rest counts from it */
static enum ui_light g_light;
static bool g_stop;	/* the stop key: kept until the scan or the lock takes it */

/* The detection engine's verdict for one cell (scan_verdict.h): downgrade from the priorities decoded (plus
 * the soft hints the SIB1 schedule gives) and the downlink signals the foreign chain sets. */
static enum scan_cell_verdict cell_verdict(const struct cell *c)
{
	const struct scan_signals s = scan_cell_signals(c);
	return scan_detect(&s);
}

static enum ui_level verdict_level(enum scan_cell_verdict v)
{
	return v == SCAN_CELL_CLEAN ? UI_LVL_GOOD : v == SCAN_CELL_NOT_READ ? UI_LVL_UNKNOWN : v == SCAN_CELL_HINT || v == SCAN_CELL_LEGACY_ONLY ? UI_LVL_WARN : UI_LVL_BAD;
}

/* The list: this run's cells, then the known ones that it has not heard, in the order of g_state.sort. */
enum { FROM_KNOWN = 128 }; /* in ui_row.at: an index in scan_known, not in g_scan_cells */
static struct ui_row g_rows[UI_CELLS_MAX];
static int g_nrows;
static struct { int32_t khz; int pci; } g_sel; /* the selected cell: it stays selected when the list changes; khz 0: none */
static struct { struct cell c; int32_t khz; int pci; bool have; } g_old; /* the earlier cell read from the card last; khz 0: none */

static const struct known_cell *known_of(int32_t khz, int pci)
{
	for (int i = 0; i < scan_known.n; i++)
		if (scan_known.e[i].pci == pci && labs((long)(scan_known.e[i].khz - khz)) <= 300) return &scan_known.e[i];
	return NULL;
}

static void list_make(void)
{
	const unsigned now = (unsigned)(esp_timer_get_time() / 1000000) + 1;
	const int cur = g_scan_cells && g_model.ncells > 0 ? g_model.ncells : 0;
	int n = 0;

	for (int i = 0; i < cur && i < SCAN_CELLS_MAX; i++) {
		const struct cell *c = &g_scan_cells[i];
		const struct known_cell *k = c->heard_s ? NULL : known_of(c->khz, c->pci);

		g_rows[n++] = (struct ui_row){.khz = c->khz, .pci = (int16_t)c->pci, .at = (uint8_t)i, /* those of this run are the latest */
					      .seen = c->heard_s ? UINT32_MAX - (now > c->heard_s ? now - c->heard_s : 0) : k ? k->seen : 0};
	}
	const int ncur = n;
	for (int i = 0; i < scan_known.n && n < UI_CELLS_MAX; i++) {
		const struct known_cell *k = &scan_known.e[i];

		if (k->pci < 0 || ui_find_row(g_rows, ncur, k->khz, k->pci) >= 0) continue;
		g_rows[n++] = (struct ui_row){.khz = k->khz, .pci = k->pci, .at = (uint8_t)(FROM_KNOWN + i), .seen = k->seen};
	}
	for (int i = 0; i < n; i++) g_rows[i].ch = scan_earfcn_of_khz(g_rows[i].khz);
	ui_sort_rows(g_rows, n, g_state.sort);
	g_nrows = n;
	const int at = g_sel.khz ? ui_find_row(g_rows, n, g_sel.khz, g_sel.pci) : -1;
	if (at >= 0) g_state.sel = at;
	else g_sel.khz = 0; /* forgotten: the place in the list stays */
	if (g_state.sel >= n) g_state.sel = n > 0 ? n - 1 : 0;
}

/* After a key: the cell it left selected. */
static void list_selected(void)
{
	if (g_state.sel < 0 || g_state.sel >= g_nrows) return;
	g_sel.khz = g_rows[g_state.sel].khz;
	g_sel.pci = g_rows[g_state.sel].pci;
}

static void ui_cell_from(const struct cell *c, struct ui_cell *u);

/* Row i of the list as the screens show it. */
static void ui_cell_at(int i, struct ui_cell *u)
{
	const struct ui_row *r = &g_rows[i];
	const bool known = r->at >= FROM_KNOWN;
	const bool have = known && g_old.khz && g_old.have && g_old.pci == r->pci && g_old.khz == r->khz;

	memset(u, 0, sizeof(*u));
	if (!known) ui_cell_from(&g_scan_cells[r->at], u);
	else if (have) ui_cell_from(&g_old.c, u);
	u->old = known || !g_scan_cells[r->at].heard_s; /* or from before the start */
	u->bare = known && !have;
	u->khz = r->khz;
	u->band = scan_band_of_khz(r->khz);
	u->pci = r->pci;
	u->channel = r->ch;
	if (!u->old) return;
	const struct known_cell *k = known_of(r->khz, r->pci);
	if (!k || !k->seen) return;
	char at[WALL_CLOCK_TEXT];
	wall_clock_text(k->seen, at);
	(void)snprintf(u->when, sizeof(u->when), "%.2s/%.2s/%.4s %.5s%s", at + 8, at + 5, at, at + 11, /* day first, no seconds */
		       k->flags & KNOWN_DOUBT ? " UTC?" : " UTC");
}

static void ui_cell_from(const struct cell *c, struct ui_cell *u)
{
	u->signal_db = (int)(c->signal_db * 10.0f + (c->signal_db < 0 ? -0.5f : 0.5f));
	u->snr_db = (int)(c->snr_db * 10.0f + (c->snr_db < 0 ? -0.5f : 0.5f));
	u->width_mhz = c->nprb ? (c->nprb == 6 ? 1 : c->nprb / 5) : 0;
	u->ports = c->ports;
	u->sib1 = c->sib1;
	const unsigned now = (unsigned)(esp_timer_get_time() / 1000000) + 1;
	u->age_s = now > c->heard_s ? (int)(now - c->heard_s) : 0;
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
	snprintf(u->verdict, sizeof(u->verdict), "%s", scan_cell_verdict_name(v));
	u->level = verdict_level(v);
}

void board_cells(const struct cell *cells, int n)
{
	if (n < 0 || !cells) n = 0;
	if (n > SCAN_CELLS_MAX) n = SCAN_CELLS_MAX;
	g_scan_cells = cells;
	g_model.ncells = n;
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
		/* The time on a line of its own, once a minute while there is text. */
		static int64_t stamped;
		static bool inside; /* the text so far ends within a line */
		const int64_t now = wall_clock();
		if (now && !inside && (now - stamped >= 60 || now < stamped)) {
			char note[WALL_CLOCK_TEXT + 8], at[WALL_CLOCK_TEXT];
			wall_clock_text(now, at);
			(void)snprintf(note, sizeof(note), "[%s UTC]\n", at);
			log_line("serial.txt", "", note);
			stamped = now;
		}
		const size_t len = strlen(chunk);
		if (len) inside = chunk[len - 1] != '\n';
		log_line("serial.txt", "", chunk);
	}
	busy = false;
}

static TaskHandle_t g_task;	/* the one that scans and runs the screens */

static int g_in = -1;	/* the character that board_getc() gave last: the shell echoes it before it asks for the next */

/* sdr_console_set_tap(): any task. The card is written from ours only, before the next text would push this one out. */
static void serial_tap(const char *buf, size_t len)
{
	portENTER_CRITICAL(&g_serial_lock);
	if (len == 1 && buf[0] == g_in) serial_put_in(&g_serial, buf, len);
	else serial_put(&g_serial, buf, len);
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
	static int64_t host_us = -3000000;
	if (usb_serial_jtag_is_connected()) host_us = now; /* a capture can hide the host's frames for a moment */
	const bool host = now - host_us < 3000000;
	bool draw = usb != g_model.usb || host != g_model.host;

	g_model.usb = usb;
	g_model.host = host;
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

/* The card's memory goes back when no log needs it all the time. */
static void card_end(void)
{
	if (g_model.log == UI_LOG_OFF && !g_model.serial) cardputer_ui_sd_close();
}

/* Is there a card? Asked at the start, at each scan and on Settings. */
static void log_card(void)
{
	g_model.sd = cardputer_ui_sd_open();
	card_end();
}

/* The card for a file: cardputer_ui_sd_save() and the others, then card_end(). */
static bool card_begin(void)
{
	if (g_model.sd == UI_SD_OK) g_model.sd = cardputer_ui_sd_open();
	return g_model.sd == UI_SD_OK;
}

static const char scan_file[] = "scan.bin", known_file[] = "known.csv", known_key[] = "scan_known";
static bool g_flash_used = true; /* the flash may hold an older copy of what is on the card */

static bool write_scan(FILE *f, void *arg) { return scan_saved_write(f, g_scan_cells, arg); }

/* The scan's place and its cells: on the card, or in flash. i: the cell that changed, -1: none, all of them: -2. False: it is
 * nowhere. */
static bool keep_place(int i, struct scan_place *p)
{
	if (card_begin()) {
		const bool ok = cardputer_ui_sd_save(scan_file, write_scan, p);
		if (!ok) g_model.sd = UI_SD_ERROR;
		card_end();
		if (ok) {
			if (g_flash_used) scan_saved_clear();
			g_flash_used = false;
			return true;
		}
	}
	if (!g_flash_used) i = -2; /* the card has gone: the flash has none of them */
	g_flash_used = true;
	bool ok = true;
	for (int k = i == -2 ? 0 : i; k >= 0 && k < (i == -2 ? p->n : i + 1); k++) ok &= scan_saved_cell(k, &g_scan_cells[k]) == 0;
	return scan_saved_place(p) == 0 && ok;
}

static void keep_scan(int i, int32_t khz, int n, int permille)
{
	struct scan_place p = {.next_khz = khz, .n = (int16_t)n, .permille = (int16_t)permille};

	(void)keep_place(i, &p);
}

static void drop_scan(void)
{
	scan_saved_clear();
	if (!card_begin()) return;
	cardputer_ui_sd_remove(scan_file);
	card_end();
}

/* What was read of each known cell: a file of its own in cells/, "26800-60.csv" (100 kHz units, PCI) with a line as in
 * full.csv. The known list says which of them are kept. */
static const char cells_dir[] = "cells";
enum { CELL_FILE = 24, CELL_LINE = 400 };
static struct { int32_t khz; int pci; char name[16]; } g_find; /* for the two below */

static bool cell_file(const char *name, int32_t *khz, int *pci)
{
	long tenths;
	int end = 0;

	if (sscanf(name, "%ld-%d.csv%n", &tenths, pci, &end) != 2 || !end || name[end] || strlen(name) >= sizeof(g_find.name)) return false;
	*khz = (int32_t)(tenths * 100);
	return true;
}

static void find_cell(const char *name, long bytes)
{
	int32_t khz;
	int pci;

	(void)bytes;
	if (!g_find.name[0] && cell_file(name, &khz, &pci) && pci == g_find.pci && labs((long)(khz - g_find.khz)) <= 300)
		(void)snprintf(g_find.name, sizeof(g_find.name), "%s", name);
}

static void find_orphan(const char *name, long bytes)
{
	int32_t khz;
	int pci;

	(void)bytes;
	if (!g_find.name[0] && cell_file(name, &khz, &pci) && !known_of(khz, pci)) (void)snprintf(g_find.name, sizeof(g_find.name), "%s", name);
}

/* The card is open. False: there is no file of this cell. */
static bool cell_path(int32_t khz, int pci, char path[CELL_FILE])
{
	g_find.khz = khz, g_find.pci = pci, g_find.name[0] = '\0';
	cardputer_ui_sd_list(cells_dir, find_cell);
	(void)snprintf(path, CELL_FILE, "%s/%s", cells_dir, g_find.name);
	return g_find.name[0] != '\0';
}

static bool write_cell(FILE *f, void *line) { return fputs(scan_log_full_head, f) >= 0 && fputs(line, f) >= 0; }

/* line: scan_log_full()'s of this cell. */
static void cell_save(const struct cell *c, char *line)
{
	char path[CELL_FILE];

	if (g_old.pci == c->pci) g_old.khz = 0; /* read again when it is shown */
	if (!known_of(c->khz, c->pci) || !card_begin()) return;
	const bool have = cell_path(c->khz, c->pci, path);
	if (!have) (void)snprintf(path, sizeof(path), "%s/%ld-%d.csv", cells_dir, (long)(c->khz / 100), c->pci);
	/* A weak reading without SIB1 does not take the place of a better one. */
	if ((c->sib1 || !have) && !cardputer_ui_sd_save(path, write_cell, line)) g_model.sd = UI_SD_ERROR;
	card_end();
}

/* Out go the files of the cells that the known list has forgotten. */
static void cells_sweep(void)
{
	char path[CELL_FILE];

	if (!card_begin()) return;
	for (int i = 0; i < 2 * KNOWN_MAX; i++) {
		g_find.name[0] = '\0';
		cardputer_ui_sd_list(cells_dir, find_orphan);
		if (!g_find.name[0]) break;
		(void)snprintf(path, sizeof(path), "%s/%s", cells_dir, g_find.name);
		cardputer_ui_sd_remove(path);
	}
	card_end();
}

/* The line kept of a cell. */
static bool cell_line(int32_t khz, int pci, char line[CELL_LINE])
{
	char path[CELL_FILE];
	bool ok = false;

	if (!card_begin()) return false;
	FILE *f = cell_path(khz, pci, path) ? cardputer_ui_sd_read(path) : NULL;
	if (f) {
		while (fgets(line, CELL_LINE, f)) ok = true; /* the second, after the columns' names */
		(void)fclose(f);
	}
	card_end();
	return ok;
}

/* The earlier cell that a page shows, from the card into g_old, once. */
static void __attribute__((noinline)) old_load(void)
{
	char line[CELL_LINE];
	const struct ui_row *r = &g_rows[g_state.sel];

	if (g_state.sel >= g_nrows || r->at < FROM_KNOWN || (g_old.khz == r->khz && g_old.pci == r->pci)) return;
	g_old.khz = r->khz, g_old.pci = r->pci;
	g_old.have = cell_line(r->khz, r->pci, line) && scan_log_full_read(line, &g_old.c);
}

void board_known_print(int32_t khz, int pci)
{
	char line[CELL_LINE];

	if (cell_line(khz, pci, line)) sdr_console_printf("%s%s", scan_log_full_head, line);
	else sdr_console_printf("known: nothing kept of PCI %d at %ld.%ld MHz on the SD card\n", pci, (long)(khz / 1000), (long)(khz % 1000 / 100));
}

static bool write_known(FILE *f, void *arg)
{
	char line[KNOWN_LINE];
	bool ok = fputs(known_head, f) >= 0;

	(void)arg;
	for (int i = 0; i < scan_known.n && ok; i++) {
		known_line(&scan_known.e[i], line);
		ok = fputs(line, f) >= 0;
	}
	return ok;
}

void board_known_load(void)
{
	char text[KNOWN_TEXT];

	memset(&scan_known, 0, sizeof(scan_known));
	if (card_begin()) {
		FILE *f = cardputer_ui_sd_read(known_file);
		while (f && fgets(text, KNOWN_LINE, f)) (void)known_read_line(&scan_known, text);
		if (f) (void)fclose(f);
		card_end();
	}
	scan_known.changed = false;
	if (board_text_load(known_key, text, sizeof(text)) == 0) { /* from a scan without the card, or an older build */
		known_read_text(&scan_known, text);
		scan_known.changed = true;
	}
}

void board_known_save(void)
{
	char text[KNOWN_TEXT];

	if (card_begin()) {
		const bool ok = cardputer_ui_sd_save(known_file, write_known, NULL);
		if (!ok) g_model.sd = UI_SD_ERROR;
		card_end();
		if (ok) {
			(void)board_value_clear(known_key);
			scan_known.changed = false;
			cells_sweep();
			return;
		}
	}
	known_text(&scan_known, text);
	if (board_text_store(known_key, text) == 0) scan_known.changed = false;
	else sdr_console_printf("known: no SD card and no room in the flash: remembered until the power goes\n");
}

void board_known_clear(void)
{
	(void)board_value_clear(known_key);
	log_card();
	if (!card_begin()) return;
	cardputer_ui_sd_remove(known_file);
	card_end();
	cells_sweep();
	g_old.khz = 0;
}

static void list_file(const char *name, long bytes) { sdr_console_printf("  %-16s %ld bytes\n", name, bytes); }
static bool key_stops(void) { return sdr_console_getc() >= 0; }

void board_logs(const char *name, int lines)
{
	if (g_model.serial) serial_flush(); /* what waits goes in first */
	log_card();
	if (!card_begin()) {
		sdr_console_printf("logs: no SD card that can be read (%d)\n", (int)g_model.sd);
		return;
	}
	sdr_console_set_tap(NULL); /* a log printed is not logged again, and the card opens one file at a time */
	if (!name) {
		sdr_console_printf("logs: in the folder %s\n", g_model.folder);
		cardputer_ui_sd_list(NULL, list_file);
	} else {
		FILE *f = cardputer_ui_sd_read(name);
		const size_t len = strlen(name);
		if (f) scan_log_tail(f, len > 4 && !strcmp(name + len - 4, ".csv"), lines, sdr_console_printf, key_stops);
		else sdr_console_printf("logs: no file %s\n", name);
		if (f) (void)fclose(f);
	}
	sdr_console_printf("logs: end\n");
	sdr_console_set_tap(serial_tap);
	card_end();
}

void board_make_room(void)
{
	scan_saved_clear();
	if (g_model.sd == UI_SD_OK) board_known_save(); /* its copy in flash goes */
	else (void)board_value_clear(known_key);
}

static enum ui_level heard_level(enum scan_cell_verdict v) { return v == SCAN_CELL_NOT_READ ? UI_LVL_GOOD : verdict_level(v); }

/* A cell just found or read better: kept, logged, heard. */
static void new_cell(struct cell *c, int32_t khz, int n, int permille)
{
	const int i = g_scan_cells ? (int)(c - g_scan_cells) : -1;
	const enum scan_cell_verdict v = cell_verdict(c);
	const enum ui_level level = heard_level(v);

	const bool tell = c->told <= (uint8_t)level;

	if (tell) c->told = (uint8_t)(level + 1);
	if (g_keep && g_scan_cells) keep_scan(i, khz, n, permille);
	char line[CELL_LINE];
	if (scan_log_full(line, sizeof(line), c, v, g_boot, (unsigned)(esp_timer_get_time() / 1000000), wall_clock()) > 0) {
		if (g_model.log == UI_LOG_FULL) log_line("full.csv", scan_log_full_head, line);
		cell_save(c, line);
	}
	/* Once for a cell, also over a monitor's passes; again only when a reading makes it worse. The coin is for cells never
	 * read before; a warning sounds for a known one too. */
	if (tell && (level != UI_LVL_GOOD || !c->known) && g_model.sound) g_model.sound_state = cardputer_ui_sound_cell(level);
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
		} else if (g_keep && permille - g_kept_permille >= 40) { /* about every 4 % */
			g_kept_permille = permille;
			keep_scan(-1, khz, n, permille);
		}
		return;
	}
	if (seen) {
		g_model.heard = seen->pci >= 0;
		g_model.lock_signal_db = tenths(seen->signal_db);
		g_model.lock_snr_db = tenths(seen->snr_db);
		if (g_model.log == UI_LOG_FULL && g_model.heard) {
			char line[100], at[WALL_CLOCK_TEXT] = "";
			if (wall_clock()) wall_clock_text(wall_clock(), at);
			(void)snprintf(line, sizeof(line), "%08x,%u,%ld.%ld,%d,%.1f,%.1f,%s\n", g_boot, (unsigned)(esp_timer_get_time() / 1000000),
				       (long)(khz / 1000), (long)(khz % 1000 / 100), seen->pci, (double)seen->signal_db, (double)seen->snr_db, at);
			log_line("follow.csv", "boot,uptime_s,mhz,pci,signal_db,snr_db,utc\n", line);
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
	log_card();
	if (!resume) drop_scan();
	g_keep = keep;
	g_old.khz = 0; /* there may be another card now */
	g_anon_due = true;
	g_kept_permille = resume ? g_model.permille : 0;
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
	if (!khz) drop_scan();
	else if (g_scan_cells) keep_scan(-2, khz, g_model.ncells, g_model.permille); /* they are sorted now */
}

static bool load_place(struct cell *cells, int max, struct scan_place *p)
{
	bool have = scan_saved_load(cells, max, p); /* in flash only when the card failed after it */

	if (!have && card_begin()) {
		FILE *f = cardputer_ui_sd_read(scan_file);
		have = f && scan_saved_read(f, cells, max, p);
		if (f) (void)fclose(f);
		card_end();
	}
	return have;
}

int32_t board_scan_restore(struct cell *cells, int max, int *n)
{
	struct scan_place p;

	if (!load_place(cells, max, &p) || p.pass > 0) return 0;
	*n = p.n;
	for (int i = 0; i < p.n; i++) cells[i].heard_s = 0; /* before this start */
	g_model.permille = p.permille;
	board_paused(p.next_khz);
	board_scan_done(cells, p.n);
	return p.next_khz;
}

/* The screen dims and goes off when no key comes for the times in Settings. */
static void light_tick(void)
{
	const enum ui_light l = ui_light_of((esp_timer_get_time() - g_key_us) / 1000000, g_model.dim_s, g_model.dark_s);
	const bool back = g_light == UI_LIGHT_OFF && l != UI_LIGHT_OFF;

	if (l == g_light) return;
	g_light = l;
	if (back) board_frame(); /* nothing was drawn meanwhile */
	cardputer_ui_light(l);
}

void board_screen_set(int dim_s, int dark_s)
{
	if (dim_s >= 0) (void)board_value_store("ui_dim", g_model.dim_s = dim_s);
	if (dark_s >= 0) (void)board_value_store("ui_dark", g_model.dark_s = dark_s);
	g_key_us = esp_timer_get_time(); /* from now on */
	light_tick();
}

void board_pause_set(int seconds, int deep)
{
	if (seconds >= 0) (void)board_value_store("ui_pause", g_model.pause_s = seconds);
	if (deep >= 0) (void)board_value_store("ui_deep", g_model.deep = deep != 0);
}

static char g_nap[80] = "none since the start"; /* the last pause */

void board_rest_print(void)
{
	char dim[12], dark[12], nap[12];

	ui_time_text(dim, g_model.dim_s);
	ui_time_text(dark, g_model.dark_s);
	ui_time_text(nap, g_model.pause_s);
	sdr_console_printf("screen: dim %s, off %s; now %s (light %d %%)\n", g_model.dim_s ? dim : "never", g_model.dark_s ? dark : "never",
			   g_light == UI_LIGHT_OFF ? "off" : g_light == UI_LIGHT_DIM ? "dim" : "on", cardputer_ui_light_seen());
	sdr_console_printf("pause: %s, %s sleep; the last one: %s\n", g_model.pause_s ? nap : "none", g_model.deep ? "deep" : "light", g_nap);
}

static bool nap_done(bool deep, int32_t want_s, int64_t us, enum cp_woke by, int pass)
{
	(void)snprintf(g_nap, sizeof(g_nap), "%s sleep, %.1f s of %d, ended by %s", deep ? "deep" : "light", (double)us / 1e6, (int)want_s,
		       by == CP_WOKE_BUTTON ? "G0" : by == CP_WOKE_TIMER ? "the timer" : "another start");
	sdr_console_printf("monitor: pause after pass %d: %s\n", pass, g_nap);
	if (by == CP_WOKE_BUTTON) sdr_console_printf("monitor: stopped with G0\n");
	return by == CP_WOKE_BUTTON;
}

bool board_nap(const struct scan_place *m)
{
	const int32_t want = g_model.pause_s;
	struct scan_place p = *m;
	bool deep = g_model.deep;

	if (!want) return false;
	sdr_console_printf("monitor: pause of %d s after pass %d, %s sleep in 3 s; `stop` or G0 ends the monitor\n", (int)want, (int)p.pass,
			   deep ? "deep" : "light");
	g_model.pausing = true;
	board_frame();
	const bool stop = scan_wait(3000);
	g_model.pausing = false;
	if (stop) {
		sdr_console_printf("monitor: stopped in the pause\n");
		return true;
	}
	p.next_khz = 0;
	p.permille = 1000;
	p.nap_s = want;
	p.utc = wall_clock();
	p.clock = (uint8_t)wall_clock_from();
	p.slept_us = (int64_t)esp_rtc_get_time_us();
	if (deep && !keep_place(-2, &p)) {
		sdr_console_printf("monitor: no SD card and no room in the flash to keep the cells: light sleep\n");
		drop_scan();
		deep = false;
	}
	serial_flush();
	cardputer_ui_sd_close();
	esp_sdr_sleep();
	p.slept_us = (int64_t)esp_rtc_get_time_us();
	const enum cp_woke by = cardputer_ui_sleep((uint32_t)want, deep); /* from deep sleep: board_nap_over(), after a start */
	const int64_t us = (int64_t)esp_rtc_get_time_us() - p.slept_us;
	esp_sdr_wake();
	if (by == CP_WOKE_BUTTON) g_key_us = esp_timer_get_time();
	g_light = UI_LIGHT_OFF; /* so it is now */
	light_tick();
	if (g_model.log != UI_LOG_OFF || g_model.serial) log_card();
	return nap_done(false, want, us, by, (int)p.pass);
}

bool board_nap_over(struct cell *cells, int max, struct scan_place *p)
{
	if (!load_place(cells, max, p) || p->pass <= 0) return false;
	g_scan_cells = cells;
	drop_scan(); /* it goes on once */
	const int64_t us = (int64_t)esp_rtc_get_time_us() - p->slept_us;
	/* The timer runs on over a sleep and a restart, not without power. The launcher may have run first. */
	if (us < 0 || us > ((int64_t)p->nap_s + 120) * 1000000) {
		sdr_console_printf("monitor: it was in a pause when the power went: not started again\n");
		return false;
	}
	enum cp_woke by = cardputer_ui_woke();
	if (by == CP_WOKE_UNKNOWN && us < (int64_t)p->nap_s * 950000 - 1000000) by = CP_WOKE_BUTTON; /* too early for the timer */
	if (!wall_clock() && p->utc) { /* lost on the way */
		if (p->clock == WALL_CLOCK_USB) wall_clock_set(p->utc + us / 1000000);
		else (void)wall_clock_cell(p->utc + us / 1000000, 0);
	}
	for (int i = 0; i < p->n; i++) cells[i].heard_s = 0; /* before this start */
	const bool stop = nap_done(true, p->nap_s, us, by, (int)p->pass);
	if (stop) g_key_us = esp_timer_get_time();
	board_scan_done(cells, p->n);
	return !stop;
}

static bool stored(const char *name, int32_t v, const char *text) { return (text ? board_text_store(name, text) : board_value_store(name, v)) == 0; }

/* A setting into the flash; the Settings page says when it does not fit. */
static void store(const char *name, int32_t v, const char *text)
{
	g_model.unsaved = false;
	if (stored(name, v, text)) return;
	board_make_room();
	g_model.unsaved = !stored(name, v, text);
}

/* The value after v; 0 is never. */
static int next_of(const uint8_t *list, int n, int v)
{
	for (int i = 0; i < n; i++)
		if (list[i] == v) return list[(i + 1) % n];
	return list[0];
}

static void setting(enum ui_setting which)
{
	static const uint8_t days[] = {7, 14, 30, 0, 1, 3}, scans[] = {10, 20, 50, 0, 3, 5};

	if (which == UI_SET_DAYS) {
		g_model.days = known_days = next_of(days, sizeof(days), known_days);
		store("ui_days", known_days, NULL);
	} else if (which == UI_SET_SCANS) {
		g_model.scans = known_scans = next_of(scans, sizeof(scans), known_scans);
		store("ui_scans", known_scans, NULL);
	} else if (which == UI_SET_DIM) {
		store("ui_dim", g_model.dim_s = ui_time_next(ui_light_times, UI_LIGHT_TIMES, g_model.dim_s), NULL);
	} else if (which == UI_SET_DARK) {
		store("ui_dark", g_model.dark_s = ui_time_next(ui_light_times, UI_LIGHT_TIMES, g_model.dark_s), NULL);
	} else if (which == UI_SET_PAUSE) {
		static const uint16_t pauses[] = {0, 10, 30, 60, 300, 900, 1800, 3600};
		store("ui_pause", g_model.pause_s = ui_time_next(pauses, sizeof(pauses) / sizeof(pauses[0]), g_model.pause_s), NULL);
	} else if (which == UI_SET_SLEEP) {
		g_model.deep = !g_model.deep;
		store("ui_deep", g_model.deep, NULL);
	} else if (which == UI_SET_SOUND) {
		g_model.sound = !g_model.sound;
		store("ui_sound", g_model.sound, NULL);
		if (g_model.sound) g_model.sound_state = cardputer_ui_sound_start();
	} else if (which == UI_SET_TEST) { /* also with the sounds off */
		g_model.sound_state = cardputer_ui_sound_test();
		g_model.sound_tested = true;
	} else if (which == UI_SET_WIDE) {
		g_model.wide = scan_wide = !scan_wide;
		store("ui_wide", scan_wide, NULL);
	} else if (which == UI_SET_PRIO) {
		g_model.prio = scan_prio = !scan_prio;
		store("ui_prio", scan_prio, NULL);
	} else if (which == UI_SET_MONITOR) {
		g_model.monitor = !g_model.monitor;
		store("ui_monitor", g_model.monitor, NULL);
	} else if (which == UI_SET_LOG) {
		g_model.log = (enum ui_log)((g_model.log + 1) % UI_LOG_COUNT);
		store("ui_log", g_model.log, NULL);
		log_card();
	} else if (which == UI_SET_SERIAL) {
		if (g_model.serial) serial_flush();
		else serial_skip(&g_serial); /* from now on */
		g_model.serial = !g_model.serial;
		store("ui_serial", g_model.serial, NULL);
		log_card();
	} else if (which == UI_SET_FOLDER) {
		serial_flush();
		(void)snprintf(g_model.folder, sizeof(g_model.folder), "%.*s", UI_FOLDER_MAX, g_state.text);
		store("ui_folder", 0, g_model.folder);
		cardputer_ui_sd_folder(g_model.folder);
		log_card(); /* makes the folder and says whether it can */
		scan_known.changed = true; /* its file follows at the next scan's end */
	}
}

static void load_settings(void)
{
	int32_t v;

	g_model.days = known_days = board_value_load("ui_days", &v) == 0 && v >= 0 && v <= 30 ? (int)v : 7;
	g_model.scans = known_scans = board_value_load("ui_scans", &v) == 0 && v >= 0 && v <= 50 ? (int)v : 10;
	g_model.dim_s = board_value_load("ui_dim", &v) == 0 && v >= 0 && v <= 300 ? (int)v : 0;
	g_model.dark_s = board_value_load("ui_dark", &v) == 0 && v >= 0 && v <= 300 ? (int)v : 0;
	g_model.pause_s = board_value_load("ui_pause", &v) == 0 && v >= 0 && v <= BOARD_NAP_MAX ? (int)v : 0;
	g_model.deep = board_value_load("ui_deep", &v) == 0 && v != 0;
	g_boot = (unsigned)esp_random();
	g_state.sort = board_value_load("ui_sort", &v) == 0 && v >= 0 && v < UI_SORT_COUNT ? (enum ui_sort)v : UI_SORT_MHZ_UP;
	g_model.sound = board_value_load("ui_sound", &v) != 0 || v != 0; /* on until switched off */
	g_model.log = board_value_load("ui_log", &v) == 0 && v > UI_LOG_OFF && v < UI_LOG_COUNT ? (enum ui_log)v : UI_LOG_OFF;
	g_model.wide = scan_wide = board_value_load("ui_wide", &v) != 0 || v != 0;
	g_model.prio = scan_prio = board_value_load("ui_prio", &v) != 0 || v != 0; /* on until switched off */
	g_model.monitor = board_value_load("ui_monitor", &v) == 0 && v != 0;
	g_model.serial = board_value_load("ui_serial", &v) == 0 && v != 0;
	if (board_text_load("ui_folder", g_model.folder, sizeof(g_model.folder)) != 0 || !g_model.folder[0])
		(void)snprintf(g_model.folder, sizeof(g_model.folder), "stinglite");
	cardputer_ui_sd_folder(g_model.folder);
	log_card();
}

void board_started(void)
{
	const int64_t splash_end = esp_timer_get_time() + 3000000;

	cardputer_ui_splash();
	if (g_model.sound) g_model.sound_state = cardputer_ui_sound_start();
	while (esp_timer_get_time() < splash_end && cardputer_ui_event().key == UI_KEY_NONE) sdr_sleep_us(20000);
	g_key_us = esp_timer_get_time();
}

void board_started_again(void) { light_tick(); }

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
		unread += cvs[i] == SCAN_CELL_NOT_READ;
	}
	g_model.ncells = n;
	if (g_model.log == UI_LOG_ANON && g_anon_due) {
		char line[96];
		if (scan_log_anon(line, sizeof(line), cvs, lim, !g_model.paused) > 0) log_line("anon.csv", scan_log_anon_head, line);
	}
	if (g_model.log == UI_LOG_FULL && g_anon_due) {
		char line[140];
		if (scan_log_scan(line, sizeof(line), &scan_stats, n, !g_model.paused, g_boot, (unsigned)(esp_timer_get_time() / 1000000), wall_clock()) > 0)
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
	else if (worst == SCAN_CELL_NOT_READ) (void)snprintf(sum, sizeof(sum), "%d of %d not read", unread, lim);
	else if (unread) (void)snprintf(sum, sizeof(sum), "%s, %d/%d not read", scan_cell_verdict_name(worst), unread, lim);
	else (void)snprintf(sum, sizeof(sum), "%s (%d cells)", scan_cell_verdict_name(worst), lim);
	cardputer_ui_summary(sum, lim <= 0 ? UI_LVL_UNKNOWN : verdict_level(worst));
	board_cells(cells, lim);
}

void board_diag_info(const char *stamp, const char *heap, const char *gain)
{
	cardputer_ui_diag_info(stamp, heap, gain);
}

void board_model(struct ui_model *m)
{
	if (!m) return;
	list_make();
	cardputer_ui_set_cells(ui_cell_at, g_nrows);
	*m = g_model;
	m->nlist = g_nrows;
	m->known = scan_known.n;
	m->utc = wall_clock();
	m->clock = wall_clock_from() == WALL_CLOCK_USB ? UI_CLOCK_USB : m->utc ? UI_CLOCK_CELL : UI_CLOCK_NONE;
	m->sel = g_state.sel;
}

void board_frame(void)
{
	struct ui_model m;
	struct ui_state *s = board_state();

	if (!s || g_light == UI_LIGHT_OFF) return;
	board_model(&m);
	if (s->page == UI_PAGE_DETAILS || s->page == UI_PAGE_CAPTURE) old_load();
	cardputer_ui_render(s, &m);
}

/* The screenshot's name: with the date, or the next free number while the clock is not set. */
static int g_shot_no;
static void shot_number(const char *name, long bytes)
{
	int no;

	(void)bytes;
	if (strlen(name) == 13 && sscanf(name, "shot-%4d.png", &no) == 1 && no > g_shot_no) g_shot_no = no;
}

enum { SHOT_NAME = 32 };

static void shot_name(char out[SHOT_NAME])
{
	char at[WALL_CLOCK_TEXT];
	const int64_t now = wall_clock();

	if (now) { /* "2026-12-26 19:03:10" */
		wall_clock_text(now, at);
		(void)snprintf(out, SHOT_NAME, "shots/shot-%.2s%.2s%.2s-%.2s%.2s%.2s.png", at + 2, at + 5, at + 8, at + 11, at + 14, at + 17);
		return;
	}
	g_shot_no = 0;
	cardputer_ui_sd_list("shots", shot_number);
	(void)snprintf(out, SHOT_NAME, "shots/shot-%04d.png", g_shot_no % 9999 + 1);
}

static bool to_file(void *arg, const void *p, size_t n) { return fwrite(p, 1, n, arg) == n; }

static bool write_shot(FILE *f, void *arg)
{
	struct ui_model m;

	(void)arg;
	board_model(&m);
	return cardputer_ui_shot(&g_state, &m, to_file, f);
}

static int64_t g_note_end;	/* 0: no message in place of the key legend */

static void note(const char *text)
{
	cardputer_ui_note(text);
	g_note_end = text[0] ? esp_timer_get_time() + 3000000 : 0;
}

/* The c key: the screen as it is, onto the card. */
static void shot_key(void)
{
	char name[SHOT_NAME], text[UI_COLS + 1];

	note("");
	log_card(); /* perhaps it was put in only now */
	if (!card_begin()) {
		note("screenshot: no SD card");
		return;
	}
	shot_name(name);
	const bool ok = cardputer_ui_sd_save(name, write_shot, NULL);
	if (!ok) g_model.sd = UI_SD_ERROR;
	card_end();
	(void)snprintf(text, sizeof(text), ok ? "saved %s" : "screenshot: the card took no file", name);
	note(text);
}

/* Base64 lines of 76 characters on the console. */
struct shot_text { uint8_t in[57]; size_t n; };

static void shot_line(struct shot_text *t)
{
	static const char digit[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
	char out[78];
	size_t at = 0;

	if (!t->n) return;
	for (size_t i = 0; i < t->n; i += 3) {
		const uint32_t v = (uint32_t)t->in[i] << 16 | (i + 1 < t->n ? (uint32_t)t->in[i + 1] << 8 : 0) | (i + 2 < t->n ? t->in[i + 2] : 0);

		out[at++] = digit[v >> 18];
		out[at++] = digit[v >> 12 & 63];
		out[at++] = i + 1 < t->n ? digit[v >> 6 & 63] : '=';
		out[at++] = i + 2 < t->n ? digit[v & 63] : '=';
	}
	out[at++] = '\n';
	(void)sdr_console_write(out, at);
	t->n = 0;
}

static bool to_console(void *arg, const void *p, size_t n)
{
	struct shot_text *t = arg;

	for (const uint8_t *b = p; n--; b++) {
		t->in[t->n++] = *b;
		if (t->n == sizeof(t->in)) shot_line(t);
	}
	return true;
}

void board_shot(void)
{
	struct shot_text t = {.n = 0};
	struct ui_model m;

	board_model(&m);
	sdr_console_set_tap(NULL); /* not into serial.txt, nor on the Serial page */
	sdr_console_printf("-----BEGIN PNG-----\n");
	const bool ok = cardputer_ui_shot(&g_state, &m, to_console, &t);
	shot_line(&t);
	sdr_console_printf("-----END PNG-----\n");
	sdr_console_set_tap(serial_tap);
	if (!ok) sdr_console_printf("screenshot: the screen did not start\n");
	board_frame();
}

static void stop_running(void)
{
	g_stop = g_model.stopping = true;
}

/* A command typed on the Serial page: board_getc() gives it to the console as if it came in on the USB port. */
static char g_line[UI_LINE_MAX + 2];
static int g_line_at;

static void line_typed(const char *command)
{
	(void)snprintf(g_line, sizeof(g_line), "%s\n", command);
	g_line_at = 0;
	if (!g_busy) return; /* the shell echoes it */
	sdr_console_set_tap(NULL); /* for the computer only: busy_echo() has it for the page */
	sdr_console_printf("> %s", g_line);
	sdr_console_set_tap(serial_tap);
}

/* One waiting key through the screens. */
static void board_keys(void)
{
	const struct ui_event e = cardputer_ui_event();
	struct ui_model m;

	if (g_note_end && (e.key != UI_KEY_NONE || esp_timer_get_time() > g_note_end)) {
		note("");
		board_frame();
	}
	if (e.key == UI_KEY_NONE) {
		light_tick();
		return;
	}
	const bool dark = g_light == UI_LIGHT_OFF;
	g_key_us = esp_timer_get_time();
	light_tick();
	if (dark) return; /* it only wakes the screen */
	board_model(&m);
	const enum ui_sort sort = g_state.sort;
	const int sel = g_state.sel;
	const enum ui_page page = g_state.page;
	cardputer_ui_key(&g_state, e, &m); /* starts a scan too: it comes back when that ends */
	if (g_state.sel != sel || g_state.page != page || g_state.sort != sort) list_selected();
	if (g_state.sort != sort) store("ui_sort", g_state.sort, NULL);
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

/* While the radio works nothing echoes a command: the Serial page gets it when its line is whole. */
static void busy_echo(int ch)
{
	static char text[BUSY_LINE];
	static size_t n;

	if (ch == '\r' || ch == '\n') {
		portENTER_CRITICAL(&g_serial_lock);
		if (n) serial_put_command(&g_serial, text, n);
		portEXIT_CRITICAL(&g_serial_lock);
		n = 0;
	} else if (ch == 0x08 || ch == 0x7f) {
		if (n) n--;
	} else if (ch >= 0x20 && n < sizeof(text)) {
		text[n++] = (char)ch;
	}
}

static int came_in(int ch)
{
	if (g_busy && ch >= 0) busy_echo(ch);
	g_in = g_busy ? -1 : ch;
	return ch;
}

/* The shell's input: the keys drive the screens, the text comes from the USB console as on the other boards. */
static int board_getc(void)
{
	if (g_line[g_line_at]) return came_in(g_line[g_line_at++]);
	if (g_busy) {
		if (board_poll()) {
			g_stop = false;
			return BUSY_STOP;
		}
	} else {
		board_keys();
		const bool batt = cardputer_ui_battery(&g_model.batt_pct, &g_model.charging);
		if (serial_tick() || batt) board_frame();
	}
	const int ch = sdr_console_getc();
	if (ch >= 0) g_usb_us = esp_timer_get_time();
	return came_in(ch);
}

void board_display_init(const struct board_actions *b)
{
	const struct ui_actions a = {.scan = b->scan, .scan_new = b->scan_new, .stop = stop_running, .lock = b->lock,
				     .xtal = b->xtal, .diag = b->diag, .reset = b->reset, .setting = setting, .shot = shot_key, .line = line_typed};

	const int rc = cardputer_ui_init(&a);
	g_key_us = INT64_MIN / 2; /* board_started() starts the screen's time; after a pause it stays at rest until a key */

	g_task = xTaskGetCurrentTaskHandle();
	load_settings();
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
static const char known_key[] = "scan_known";
void board_known_load(void)
{
	char text[KNOWN_TEXT];
	memset(&scan_known, 0, sizeof(scan_known));
	if (board_text_load(known_key, text, sizeof(text)) == 0) known_read_text(&scan_known, text);
	scan_known.changed = false;
}
void board_known_save(void)
{
	char text[KNOWN_TEXT];
	known_text(&scan_known, text);
	if (board_text_store(known_key, text) == 0) scan_known.changed = false;
}
void board_known_clear(void) { (void)board_value_clear(known_key); }
void board_logs(const char *name, int lines) { (void)name; (void)lines; sdr_console_printf("logs: this board has no SD card\n"); }
void board_shot(void) { sdr_console_printf("screenshot: this board has no screen\n"); }
void board_make_room(void) {}
void board_known_print(int32_t khz, int pci) { (void)khz; (void)pci; sdr_console_printf("known: this board has no SD card\n"); }
void board_message(const char *line) { (void)line; }
void board_scan_start(const struct cell *cells, bool keep, bool resume) { (void)cells; (void)keep; (void)resume; }
void board_lock_start(void) {}
bool board_monitor(bool on) { return on; }
void board_monitor_set(bool on) { (void)on; }
void board_paused(int32_t khz) { (void)khz; }
int32_t board_scan_restore(struct cell *cells, int max, int *n) { (void)cells; (void)max; (void)n; return 0; }
void board_started(void) {}
void board_started_again(void) {}
bool board_nap(const struct scan_place *m) { (void)m; return false; }
bool board_nap_over(struct cell *cells, int max, struct scan_place *p) { (void)cells; (void)max; (void)p; return false; }
void board_screen_set(int dim_s, int dark_s) { (void)dim_s; (void)dark_s; }
void board_pause_set(int seconds, int deep) { (void)seconds; (void)deep; }
void board_rest_print(void) {}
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
