/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The Cardputer ADV screens: the page state machine (ui_state.c) drawn with the 11-row strip display
 * (cardputer_display.c), keys from the TCA8418 keyboard (cardputer_kbd.c), the battery (cardputer_batt.c)
 * and the quick actions. board.c owns the ui_model and the cell list; this file only draws them. ESP-only. */
#include <stdbool.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <time.h>

#include "cardputer_ui.h"
#include "cardputer_internal.h"
#include "ui_layout.h"
#include "ui_state.h"

static struct ui_actions s_actions;
static void (*s_cell_at)(int i, struct ui_cell *out);
static int s_ncells;
static const struct serial_tail *s_serial;
static bool s_ready;
static char s_stamp[40], s_heap[48], s_gain[24], s_summary[UI_COLS + 1];
static enum ui_level s_summary_level;
static char s_note[UI_COLS + 1];

enum { LINE = UI_COLS + 25 };	/* a row with the colour changes in it */

/* vsnprintf into a line; what goes past UI_COLS characters is cut when drawn. */
static void fmt_line(char out[LINE], const char *fmt, ...)
{
	va_list ap;

	va_start(ap, fmt);
	(void)vsnprintf(out, LINE, fmt, ap);
	va_end(ap);
}

/* A row of the Serial page: what came in is blue, what this board says white. */
static void serial_line(char out[LINE], const char *row)
{
	size_t at = 0;
	int in = 0;

	for (; *row && at + 2 < LINE; row++) {
		if ((*row & SERIAL_IN) != in) {
			in = *row & SERIAL_IN;
			out[at++] = in ? UI_C_LIVE[0] : UI_C_TEXT[0];
		}
		out[at++] = (char)(*row & 0x7f);
	}
	out[at] = '\0';
}

static const char *level_colour(enum ui_level l)
{
	return l == UI_LVL_GOOD ? UI_C_GOOD : l == UI_LVL_WARN ? UI_C_WARN : l == UI_LVL_BAD ? UI_C_BAD : UI_C_LABEL;
}

static const char *snr_colour(int tenths) { return tenths >= 100 ? UI_C_GOOD : tenths >= 30 ? UI_C_WARN : UI_C_BAD; }

/* A bar of `cols` characters for snprintf's "%s". */
static const char *bar(char out[4], int percent, int cols)
{
	out[0] = UI_BAR[0];
	out[1] = (char)(1 + (percent < 0 ? 0 : percent > 100 ? 100 : percent));
	out[2] = (char)cols;
	out[3] = '\0';
	return out;
}

/* 0..20 dB, as the console's bar */
static int snr_percent(int tenths) { return tenths / 2; }

/* Draw the screen: top bar (title + battery), 9 content rows (sel marked), hint row. */
static void draw_screen(const struct ui_state *s, const struct ui_model *m, const char *const *lines, int n,
			int sel)
{
	char row[UI_COLS + 1];
	const struct ui_batt batt = ui_batt_icon(m->batt_pct, m->host || m->charging);

	ui_top_row(s->help ? "Keys" : ui_state_title(s), m->batt_pct, m->host || m->charging, row);
	cp_row_top(0, row, batt, m->run, m->paused, m->usb, m->clock, m->tick);
	for (int i = 0; i < UI_CONTENT_ROWS; i++) cp_row_text(1 + i, i < n ? lines[i] : "", i == sel);
	ui_hint_row(s_note[0] ? s_note : ui_state_hint(s, m), row);
	cp_row_text(UI_ROWS - 1, row, false);
}

/* " 12m", 4 columns: how long ago a cell was heard; empty below two minutes. */
static const char *age(char out[8], int s)
{
	out[0] = '\0';
	if (s < 120) return out;
	if (s >= 5940) (void)snprintf(out, 8, "%3dh", s / 3600 > 99 ? 99 : s / 3600);
	else (void)snprintf(out, 8, "%3dm", s / 60);
	return out;
}

/* The selected cell into *c; false when there is none. */
static bool sel_cell(const struct ui_model *m, const struct ui_state *s, struct ui_cell *c)
{
	const int i = s->sel < m->nlist ? s->sel : 0;

	if (m->nlist <= 0 || !s_cell_at || i >= s_ncells) return false;
	s_cell_at(i, c);
	return true;
}

void cardputer_ui_show_help(const struct ui_model *m)
{
	static const char *const help[] = {
		UI_C_LIVE "G0 or s" UI_C_TEXT "  start / stop the scan",
		UI_C_LIVE "n" UI_C_TEXT "  new scan from the start",
		UI_C_LIVE "< >" UI_C_TEXT "  change page, also during a scan",
		UI_C_LIVE "^ v" UI_C_TEXT "  next cell   " UI_C_LIVE "o" UI_C_TEXT "  order of the list",
		UI_C_LIVE "enter" UI_C_TEXT "  open the cell / follow it",
		UI_C_LIVE "l" UI_C_TEXT "  follow the strongest cell",
		UI_C_LIVE "esc (`)" UI_C_TEXT "  back to Overview",
		UI_C_LIVE "d" UI_C_TEXT " diag  " UI_C_LIVE "r" UI_C_TEXT " restart  " UI_C_LIVE "c" UI_C_TEXT " screenshot",
		UI_C_GOOD "clean " UI_C_WARN "hint " UI_C_BAD "suspicious " UI_C_LABEL "not read",
	};
	struct ui_state hs = {.page = UI_PAGE_OVERVIEW, .sel = 0, .help = true};

	if (!s_ready || !m) return;
	draw_screen(&hs, m, help, (int)(sizeof(help) / sizeof(help[0])), -1);
}

void cardputer_ui_render(const struct ui_state *s, const struct ui_model *m)
{
	char lines[UI_CONTENT_ROWS][LINE], b[4], ago[8];
	const char *lp[UI_CONTENT_ROWS];
	struct ui_cell cell;
	int n = 0, sel = -1;

	if (!s_ready || !s || !m) return;
	memset(lines, 0, sizeof(lines));
	if (s->help) {
		cardputer_ui_show_help(m);
		return;
	}
	switch (s->page) {
	case UI_PAGE_OVERVIEW: {
		char earlier[28] = "";

		if (m->nlist > m->ncells) (void)snprintf(earlier, sizeof(earlier), "  and %d earlier", m->nlist - m->ncells);
		if (m->run == UI_RUN_LOCK) {
			fmt_line(lines[n++], UI_C_LIVE "following a cell: see Meter");
		} else if (m->pausing) {
			char t[12];
			ui_time_text(t, m->pause_s);
			fmt_line(lines[n++], UI_C_WARN "pause" UI_C_TEXT " %s, %s sleep" UI_C_LABEL "  G0 ends it", t, m->deep ? "deep" : "light");
		} else if (m->run == UI_RUN_SCAN) {
			char pass[20] = "";
			if (m->pass) (void)snprintf(pass, sizeof(pass), "  pass %d", m->pass);
			fmt_line(lines[n++], UI_C_LIVE "%s" UI_C_TEXT "  %d.%d MHz" UI_C_LABEL "%s", m->stopping ? "stopping" : m->pass ? "monitor" : "scanning",
				 m->scan_khz / 1000, m->scan_khz % 1000 / 100, pass);
		} else if (m->paused) {
			fmt_line(lines[n++], UI_C_WARN "stopped" UI_C_TEXT " at %d.%d MHz", m->scan_khz / 1000,
				 m->scan_khz % 1000 / 100);
		} else {
			fmt_line(lines[n++], UI_C_LABEL "idle");
		}
		if (m->run == UI_RUN_SCAN || m->paused)
			fmt_line(lines[n++], "%s%s" UI_C_TEXT " %d%%", m->paused ? UI_C_WARN : UI_C_LIVE,
				 bar(b, m->permille / 10, 33), m->permille / 10);
		else
			lines[n++][0] = '\0';
		fmt_line(lines[n++], UI_C_LABEL "cells    " UI_C_TEXT "%d" UI_C_LABEL "%s", m->ncells, earlier);
		if (s_summary[0]) fmt_line(lines[n++], UI_C_LABEL "verdict  %s%s", level_colour(s_summary_level), s_summary);
		if (m->ncells > 0 && m->run != UI_RUN_SCAN) {
			fmt_line(lines[n++], UI_C_LABEL "best     " UI_C_TEXT "%.1f dB  %ssnr %.1f dB", m->signal_db / 10.0,
				 snr_colour(m->snr_db), m->snr_db / 10.0);
			if (m->lte_set || m->legacy_set)
				fmt_line(lines[n++], UI_C_LABEL "priority " UI_C_TEXT "lte %d%s  2g/3g %d%s", m->lte_prio,
					 m->lte_set ? "" : " (unset)", m->legacy_prio, m->legacy_set ? "" : " (unset)");
		}
		if (m->crystal_stored) fmt_line(lines[n++], UI_C_LABEL "crystal  " UI_C_TEXT "corrected %+.1f ppm", m->crystal_ppb / 1000.0);
		else fmt_line(lines[n++], UI_C_LABEL "crystal  not measured yet, slower scan");
		break;
	}
	case UI_PAGE_CELLS: {
		const int first = (s->sel / UI_CONTENT_ROWS) * UI_CONTENT_ROWS;

		for (int i = 0; i < UI_CONTENT_ROWS && first + i < s_ncells && first + i < m->nlist; i++) {
			const struct ui_cell *c = &cell;

			s_cell_at(first + i, &cell);
			char where[12];

			if (s->sort < UI_SORT_CH_UP) (void)snprintf(where, sizeof(where), "%4ld.%ld", (long)(c->khz / 1000), (long)(c->khz % 1000 / 100));
			else if (c->channel < 0) (void)snprintf(where, sizeof(where), "ch   ?");
			else (void)snprintf(where, sizeof(where), "%6ld", (long)c->channel);
			(void)age(ago, c->age_s);
			char day[sizeof(c->when)] = "no date";

			if (c->when[0]) (void)snprintf(day, sizeof(day), "%.5s%.11s", c->when, c->when + 10); /* without the year */
			if (c->old) /* all in grey, with the day and time in place of what it was like */
				fmt_line(lines[n], UI_C_LABEL "%s b%-2d pci%3d %s", where, c->band, c->pci, day);
			else fmt_line(lines[n], "%s " UI_C_LABEL "b%-2d pci" UI_C_TEXT "%3d %s%s" UI_C_TEXT " %s%s",
				 where, c->band, c->pci, ago[0] ? UI_C_LABEL : snr_colour(c->snr_db),
				 ago[0] ? ago : bar(b, snr_percent(c->snr_db), 4), level_colour(c->level), c->verdict); /* an old level says little */
			if (first + i == s->sel) sel = n;
			n++;
		}
		if (m->nlist == 0) fmt_line(lines[n++], UI_C_LABEL "%s", m->run == UI_RUN_SCAN ? "no cells so far" : "no cells: G0 starts a scan");
		break;
	}
	case UI_PAGE_DETAILS: {
		const struct ui_cell *c = sel_cell(m, s, &cell) ? &cell : NULL;

		if (!c) {
			fmt_line(lines[n++], UI_C_LABEL "no cell selected");
			break;
		}
		fmt_line(lines[n++], "%s%ld.%ld MHz  " UI_C_LABEL "band %d  pci %s%d" UI_C_LABEL "  %d/%d", c->old ? UI_C_LABEL : UI_C_TEXT,
			 (long)(c->khz / 1000), (long)(c->khz % 1000 / 100), c->band, c->old ? UI_C_LABEL : UI_C_TEXT, c->pci,
			 s->sel < m->nlist ? s->sel + 1 : 1, m->nlist);
		if (c->channel >= 0) fmt_line(lines[n++], UI_C_LABEL "channel " UI_C_TEXT "%ld", (long)c->channel);
		if (c->bare) {
			fmt_line(lines[n++], UI_C_LABEL "last heard %s", c->when[0] ? c->when : "at an unknown time");
			fmt_line(lines[n++], UI_C_LABEL "no more of it is on the SD card");
			break;
		}
		if (c->width_mhz)
			fmt_line(lines[n++], UI_C_LABEL "width " UI_C_TEXT "%d MHz  " UI_C_LABEL "ports " UI_C_TEXT "%d",
				 c->width_mhz, c->ports);
		fmt_line(lines[n++], UI_C_LABEL "signal " UI_C_TEXT "%.1f dB  " UI_C_LABEL "snr %s%.1f dB", c->signal_db / 10.0,
			 snr_colour(c->snr_db), c->snr_db / 10.0);
		if (c->sib1) {
			fmt_line(lines[n++], UI_C_LABEL "plmn " UI_C_TEXT "%s", c->plmn);
			fmt_line(lines[n++], UI_C_LABEL "tac " UI_C_TEXT "%u  " UI_C_LABEL "cell " UI_C_TEXT "%u" UI_C_WARN "%s", c->tac,
				 c->cell_id, c->barred ? " barred" : "");
			fmt_line(lines[n++], UI_C_LABEL "priority " UI_C_TEXT "lte %u%s  2g/3g %u%s", c->lte_prio,
				 c->lte_set ? "" : " (unset)", c->legacy_prio, c->legacy_set ? "" : " (unset)");
		} else {
			fmt_line(lines[n++], UI_C_LABEL "%s", c->reason[0] ? c->reason : "SIB1 not read");
		}
		fmt_line(lines[n++], UI_C_LABEL "verdict %s%s", level_colour(c->level), c->verdict);
		if (c->old) fmt_line(lines[n++], UI_C_LABEL "heard   %s", c->when[0] ? c->when : "in an earlier scan, no date");
		else if (c->age_s < 120) fmt_line(lines[n++], UI_C_LABEL "heard   " UI_C_TEXT "%d s ago", c->age_s);
		else fmt_line(lines[n++], UI_C_LABEL "heard   " UI_C_TEXT "%d min ago", c->age_s / 60);
		break;
	}
	case UI_PAGE_CAPTURE: {
		const struct ui_cell *c = sel_cell(m, s, &cell) ? &cell : NULL;

		if (!c) {
			fmt_line(lines[n++], UI_C_LABEL "no cell selected");
			break;
		}
		fmt_line(lines[n++], "%ld.%ld MHz  " UI_C_LABEL "pci " UI_C_TEXT "%d", (long)(c->khz / 1000),
			 (long)(c->khz % 1000 / 100), c->pci);
		fmt_line(lines[n++], UI_C_LABEL "sibs read    " UI_C_TEXT "%s", c->seen_sibs[0] ? c->seen_sibs : "-");
		fmt_line(lines[n++], UI_C_LABEL "prach index  " UI_C_TEXT "%d", c->prach_index);
		fmt_line(lines[n++], UI_C_LABEL "ra-rnti      " UI_C_TEXT "%s", c->ra_rnti[0] ? c->ra_rnti : "-");
		fmt_line(lines[n++], UI_C_LABEL "null cipher  %s", c->null_cipher ? UI_C_BAD "EEA0 asked" : UI_C_TEXT "not seen");
		fmt_line(lines[n++], UI_C_LABEL "redirect     %s%s", strcmp(c->redirect, "none") ? UI_C_BAD : UI_C_TEXT,
			 strcmp(c->redirect, "none") ? c->redirect : "not seen");
		fmt_line(lines[n++], UI_C_LABEL "imsi request %s%s", !strcmp(c->imsi, "high") ? UI_C_BAD : !strcmp(c->imsi, "info") ?
			 UI_C_WARN : UI_C_TEXT, strcmp(c->imsi, "no") ? c->imsi : "not seen");
		break;
	}
	case UI_PAGE_METER: {
		if (m->run == UI_RUN_LOCK) {
			fmt_line(lines[n++], UI_C_LIVE "%s" UI_C_TEXT " %d.%d MHz", m->stopping ? "stopping" : "following",
				 m->scan_khz / 1000, m->scan_khz % 1000 / 100);
			lines[n++][0] = '\0';
			if (!m->heard) {
				fmt_line(lines[n++], UI_C_LABEL "not heard now");
				break;
			}
			fmt_line(lines[n++], UI_C_LABEL "signal " UI_C_TEXT "%.1f dB", m->lock_signal_db / 10.0);
			fmt_line(lines[n++], UI_C_LABEL "snr    %s%.1f dB", snr_colour(m->lock_snr_db), m->lock_snr_db / 10.0);
			fmt_line(lines[n++], "%s%s", snr_colour(m->lock_snr_db), bar(b, snr_percent(m->lock_snr_db), UI_COLS));
			break;
		}
		/* the strongest cells so far, also while the scan finds them */
		int top[UI_CONTENT_ROWS], db[UI_CONTENT_ROWS], k = 0;

		for (int i = 0; i < s_ncells && i < m->nlist; i++) {
			int at = k < UI_CONTENT_ROWS ? k : UI_CONTENT_ROWS;

			s_cell_at(i, &cell);
			if (cell.old) continue;
			while (at > 0 && cell.signal_db > db[at - 1]) at--;
			if (at == UI_CONTENT_ROWS) continue;
			if (k < UI_CONTENT_ROWS) k++;
			for (int j = k - 1; j > at; j--) top[j] = top[j - 1], db[j] = db[j - 1];
			top[at] = i, db[at] = cell.signal_db;
		}
		for (; n < k; n++) {
			s_cell_at(top[n], &cell);
			fmt_line(lines[n], "%4ld.%ld " UI_C_LABEL "pci" UI_C_TEXT "%3d %5.1f %s%s", (long)(cell.khz / 1000),
				 (long)(cell.khz % 1000 / 100), cell.pci, cell.signal_db / 10.0, snr_colour(cell.snr_db),
				 bar(b, snr_percent(cell.snr_db), 18));
		}
		if (!k) fmt_line(lines[n++], UI_C_LABEL "%s", m->run == UI_RUN_SCAN ? "no cells so far" : "no cells: G0 starts a scan");
		break;
	}
	case UI_PAGE_SETTINGS: {
		static const char *const log[] = {UI_C_LABEL "off", UI_C_GOOD "anon", UI_C_WARN "full"};
		static const char *const log_what[] = {
			"nothing is written",
			"counts only, no cell or place",
			"everything, shows where you are",
		};
		static const char *const card[] = {
			UI_C_LABEL "not used", UI_C_GOOD "ready", UI_C_BAD "not found",
			UI_C_BAD "not readable (FAT only)", UI_C_BAD "no memory for it",
			UI_C_BAD "folder name not usable",
		};

		static const char *const sound[] = {UI_C_GOOD "on", UI_C_BAD "on, chip not answering", UI_C_BAD "on, no memory for it",
						    UI_C_BAD "on, did not play"};

		enum { shown = UI_CONTENT_ROWS - 2 }; /* the rest scrolls; two rows below for the help and the card */
		const int first = s->set < shown / 2 ? 0 : s->set > UI_SET_COUNT - 1 - shown / 2 ? UI_SET_COUNT - shown : s->set - shown / 2;

		char t[12];

		sel = s->set - first;
		for (int i = first; i < first + shown; i++) switch ((enum ui_setting)i) {
		case UI_SET_SOUND: fmt_line(lines[n++], "sound        %s", m->sound ? sound[m->sound_state] : UI_C_LABEL "off"); break;
		case UI_SET_TEST:
			fmt_line(lines[n++], "audio test   %s", !m->sound_tested ? UI_C_LABEL "enter plays them all"
				 : m->sound_state == UI_SOUND_OK ? UI_C_GOOD "played" : sound[m->sound_state] + strlen(UI_C_BAD "on, "));
			break;
		case UI_SET_DIM:
			ui_time_text(t, m->dim_s);
			if (m->dim_s) fmt_line(lines[n++], "screen dims  after %s", t);
			else fmt_line(lines[n++], "screen dims  " UI_C_LABEL "never");
			break;
		case UI_SET_DARK:
			ui_time_text(t, m->dark_s);
			if (m->dark_s) fmt_line(lines[n++], "screen off   after %s", t);
			else fmt_line(lines[n++], "screen off   " UI_C_LABEL "never");
			break;
		case UI_SET_PAUSE:
			ui_time_text(t, m->pause_s);
			if (m->pause_s) fmt_line(lines[n++], "  pause      %s after each scan", t);
			else fmt_line(lines[n++], "  pause      " UI_C_LABEL "none");
			break;
		case UI_SET_SLEEP: fmt_line(lines[n++], "  sleep      %s", m->deep ? "deep" : "light"); break;
		case UI_SET_LOG: fmt_line(lines[n++], "log on SD    %s", log[m->log]); break;
		case UI_SET_SERIAL: fmt_line(lines[n++], "serial on SD %s", m->serial ? UI_C_WARN "on" : UI_C_LABEL "off"); break;
		case UI_SET_FOLDER:
			if (s->edit) fmt_line(lines[n++], "log folder   " UI_C_LIVE "%s_", s->text);
			else fmt_line(lines[n++], "log folder   " UI_C_LABEL "%s", m->folder);
			break;
		case UI_SET_WIDE: fmt_line(lines[n++], "15/20 MHz    %s", m->wide ? UI_C_GOOD "read" : UI_C_LABEL "skip"); break;
		case UI_SET_PRIO: fmt_line(lines[n++], "SIB prios    %s", m->prio ? UI_C_GOOD "read" : UI_C_LABEL "skip"); break;
		case UI_SET_MONITOR: fmt_line(lines[n++], "monitor      %s", m->monitor ? UI_C_GOOD "on, scans until G0" : UI_C_LABEL "off"); break;
		case UI_SET_DAYS:
			if (m->days) fmt_line(lines[n++], "forget after %d day%s", m->days, m->days == 1 ? "" : "s");
			else fmt_line(lines[n++], "forget after " UI_C_LABEL "never by date");
			break;
		case UI_SET_SCANS:
			if (m->scans) fmt_line(lines[n++], "  or after   %d scans without it", m->scans);
			else fmt_line(lines[n++], "  or after   " UI_C_LABEL "never by scans");
			break;
		default: break;
		}
		if (s->edit) fmt_line(lines[n++], UI_C_LABEL "letters, digits and -");
		else if (s->set == UI_SET_SERIAL) fmt_line(lines[n++], UI_C_WARN "shows where you are, even with anon");
		else if (s->set == UI_SET_MONITOR) fmt_line(lines[n++], UI_C_LABEL "G0 starts it; sounds only for news");
		else if (s->set == UI_SET_DIM || s->set == UI_SET_DARK) fmt_line(lines[n++], UI_C_LABEL "without a key; the next one wakes it");
		else if (s->set == UI_SET_PAUSE) fmt_line(lines[n++], UI_C_LABEL "asleep: no USB; G0 ends the monitor");
		else if (s->set == UI_SET_SLEEP) fmt_line(lines[n++], UI_C_LABEL "%s", m->deep ? "uses least, starts again after it" : "uses more, goes on where it was");
		else if (s->set == UI_SET_DAYS) fmt_line(lines[n++], UI_C_LABEL "%d known; by date if the clock is set", m->known);
		else if (s->set == UI_SET_SCANS) fmt_line(lines[n++], UI_C_LABEL "%d known; for those without a date", m->known);
		else fmt_line(lines[n++], UI_C_LABEL "log: %s", log_what[m->log]);
		if (m->unsaved) fmt_line(lines[n++], UI_C_BAD "not saved: the flash is full");
		else fmt_line(lines[n++], UI_C_LABEL "SD card      %s", card[m->sd]);
		break;
	}
	case UI_PAGE_DIAG:
		if (m->crystal_stored)
			fmt_line(lines[n++], UI_C_LABEL "crystal  " UI_C_TEXT "%+d ppb, saved", m->crystal_ppb);
		else
			fmt_line(lines[n++], UI_C_LABEL "crystal  " UI_C_TEXT "not measured yet (%d ppb)", m->crystal_ppb);
		fmt_line(lines[n++], UI_C_LABEL "gain     " UI_C_TEXT "%s", s_gain[0] ? s_gain : "40");
		fmt_line(lines[n++], UI_C_LABEL "memory   " UI_C_TEXT "%s", s_heap[0] ? s_heap : "-");
		fmt_line(lines[n++], UI_C_LABEL "build    " UI_C_TEXT "%s", s_stamp[0] ? s_stamp : "cell_scan");
		fmt_line(lines[n++], UI_C_LABEL "battery  " UI_C_TEXT "%d mV" UI_C_LABEL "%s", cp_batt_mv(),
			 m->host ? ", power from USB" : m->charging ? ", rising: charging?" : "");
		if (m->clock != UI_CLOCK_NONE) {
			const time_t t = (time_t)m->utc;
			struct tm d;
			char when[20];

			(void)gmtime_r(&t, &d);
			(void)strftime(when, sizeof(when), "%d/%m/%Y %H:%M", &d);
			fmt_line(lines[n++], UI_C_LABEL "time     %s%s UTC" UI_C_LABEL " %s", m->clock == UI_CLOCK_USB ? UI_C_LIVE : UI_C_GOOD, when,
				 m->clock == UI_CLOCK_USB ? "usb" : "cell");
		} else {
			fmt_line(lines[n++], UI_C_LABEL "time     not set: settime on USB");
		}
		fmt_line(lines[n++], UI_C_LABEL "keyboard %s", cp_kbd_ready() ? UI_C_TEXT "ok" : UI_C_BAD "not found");
		fmt_line(lines[n++], UI_C_LABEL "colours  " UI_C_BAD "red " UI_C_WARN "amber " UI_C_GOOD "green " UI_C_LIVE "blue");
		break;
	case UI_PAGE_SERIAL: {
		char rows[UI_CONTENT_ROWS][UI_COLS + 1];

		if (s_serial) n = serial_rows(s_serial, rows[0], UI_CONTENT_ROWS - s->edit, UI_COLS);
		for (int i = 0; i < n; i++) serial_line(lines[i], rows[i]);
		if (s->edit) { /* the end of a long command */
			const int len = (int)strlen(s->text), cut = len > UI_COLS - 3 ? len - (UI_COLS - 3) : 0;

			n = UI_CONTENT_ROWS;
			fmt_line(lines[n - 1], UI_C_LIVE "> " UI_C_TEXT "%s" UI_C_LIVE "_", s->text + cut);
			sel = n - 1;
		}
		break;
	}
	default: break;
	}
	for (int i = 0; i < n && i < UI_CONTENT_ROWS; i++) lp[i] = lines[i];
	draw_screen(s, m, lp, n, sel);
}

bool cardputer_ui_shot(const struct ui_state *s, const struct ui_model *m, ui_png_put put, void *arg)
{
	if (!s_ready || !s || !m) return false;
	cp_shot_begin(put, arg);
	cardputer_ui_render(s, m);
	return cp_shot_end();
}

void cardputer_ui_note(const char *text) { (void)snprintf(s_note, sizeof(s_note), "%s", text); }

struct ui_event cardputer_ui_event(void)
{
	if (!s_ready) return (struct ui_event){UI_KEY_NONE, 0};
	if (cp_btn_hit()) return (struct ui_event){UI_KEY_BUTTON, 0};
	return cp_kbd_poll();
}

void cardputer_ui_key(struct ui_state *s, struct ui_event e, const struct ui_model *m)
{
	switch (ui_state_key(s, e, m)) {
	case UI_ACT_SCAN: if (s_actions.scan) s_actions.scan(); break;
	case UI_ACT_NEW: if (s_actions.scan_new) s_actions.scan_new(); break;
	case UI_ACT_STOP: if (s_actions.stop) s_actions.stop(); break;
	case UI_ACT_LOCK: if (s_actions.lock) s_actions.lock(); break;
	case UI_ACT_XTAL: if (s_actions.xtal) s_actions.xtal(); break;
	case UI_ACT_DIAG: if (s_actions.diag) s_actions.diag(); break;
	case UI_ACT_RESET: if (s_actions.reset) s_actions.reset(); break;
	case UI_ACT_SHOT: if (s_actions.shot) s_actions.shot(); break;
	case UI_ACT_LINE:
		if (s_actions.line) s_actions.line(s->text);
		s->text[0] = '\0';
		break;
	case UI_ACT_SETTING: if (s_actions.setting) s_actions.setting((enum ui_setting)s->set); break;
	default: break;
	}
}

bool cardputer_ui_battery(int *pct, bool *charging)
{
	if (!s_ready || !cp_batt_tick()) return false;
	*pct = cp_batt_pct();
	*charging = cp_batt_charging();
	return true;
}

void cardputer_ui_set_cells(void (*at)(int i, struct ui_cell *out), int n)
{
	if (n < 0) n = 0;
	if (n > UI_CELLS_MAX) n = UI_CELLS_MAX;
	s_cell_at = at;
	s_ncells = at ? n : 0;
}

void cardputer_ui_diag_info(const char *stamp, const char *heap, const char *gain)
{
	(void)snprintf(s_stamp, sizeof(s_stamp), "%s", stamp ? stamp : "");
	(void)snprintf(s_heap, sizeof(s_heap), "%s", heap ? heap : "");
	(void)snprintf(s_gain, sizeof(s_gain), "%s", gain ? gain : "");
}

void cardputer_ui_summary(const char *line, enum ui_level level)
{
	s_summary_level = level;
	(void)snprintf(s_summary, sizeof(s_summary), "%s", line ? line : "");
}

void cardputer_ui_splash(void)
{
	char row[LINE];

	if (!s_ready) return;
	cp_logo(1);
	for (int i = 0; i < UI_ROWS; i++) {
		if (i >= 1 && i <= 3) continue; /* the logo */
		row[0] = '\0';
		if (i == 5) fmt_line(row, "%7spassive LTE cell scanner", "");
		if (i == 6) fmt_line(row, UI_C_LABEL "%6sreceives only, never sends", "");
		if (i == 9) fmt_line(row, UI_C_LABEL "%*s%s", (UI_COLS - (int)strlen(s_stamp)) / 2, "", s_stamp);
		cp_row_text(i, row, false);
	}
}

int cardputer_ui_init(const struct ui_actions *actions)
{
	if (actions) s_actions = *actions;
	if (cp_display_init() != 0) return -1;
	(void)cp_kbd_init();
	(void)cp_btn_init();
	(void)cp_sound_init();
	(void)cp_batt_init();
	s_ready = true;
	return 0;
}

enum ui_sound cardputer_ui_sound_start(void)
{
	return s_ready ? cp_sound(CP_SOUND_START) : UI_SOUND_ERROR;
}

enum ui_sound cardputer_ui_sound_test(void)
{
	return s_ready ? cp_sound_test() : UI_SOUND_ERROR;
}

enum ui_sound cardputer_ui_sound_cell(enum ui_level level)
{
	return s_ready ? cp_sound(level == UI_LVL_BAD ? CP_SOUND_ALARM : level == UI_LVL_WARN ? CP_SOUND_HINT : CP_SOUND_NEW) : UI_SOUND_ERROR;
}

void cardputer_ui_light(enum ui_light light) { cp_display_light(light == UI_LIGHT_OFF ? 0 : light == UI_LIGHT_DIM ? 20 : 100); }
int cardputer_ui_light_seen(void) { return s_ready ? cp_display_light_seen() : 0; }
enum cp_woke cardputer_ui_sleep(uint32_t seconds, bool deep) { return s_ready ? cp_sleep(seconds, deep) : CP_WOKE_UNKNOWN; }
enum cp_woke cardputer_ui_woke(void) { return cp_woke(); }
enum ui_sd cardputer_ui_sd_open(void) { return cp_sd_open(); }
void cardputer_ui_sd_folder(const char *name) { cp_sd_folder(name); }
void cardputer_ui_serial(const struct serial_tail *t) { s_serial = t; }
void cardputer_ui_sd_close(void) { cp_sd_close(); }
bool cardputer_ui_sd_add(const char *name, const char *head, const char *line) { return cp_sd_add(name, head, line); }
bool cardputer_ui_sd_save(const char *name, bool (*write)(FILE *f, void *arg), void *arg) { return cp_sd_save(name, write, arg); }
FILE *cardputer_ui_sd_read(const char *name) { return cp_sd_read(name); }
void cardputer_ui_sd_remove(const char *name) { cp_sd_remove(name); }
void cardputer_ui_sd_list(const char *sub, void (*each)(const char *name, long bytes)) { cp_sd_list(sub, each); }
