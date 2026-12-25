/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The Cardputer ADV screens: the page state machine (ui_state.c) drawn with the 11-row strip display
 * (cardputer_display.c), keys from the TCA8418 keyboard (cardputer_kbd.c), the battery (cardputer_batt.c)
 * and the quick actions. board.c owns the ui_model and the cell list; this file only draws them. ESP-only. */
#include <stdbool.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "cardputer_ui.h"
#include "cardputer_internal.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "ui_layout.h"
#include "ui_state.h"

static struct ui_actions s_actions;
static void (*s_cell_at)(int i, struct ui_cell *out);
static int s_ncells;
static bool s_ready;
static char s_stamp[40], s_heap[48], s_gain[24], s_summary[UI_COLS + 1];

/* vsnprintf into a UI_COLS-wide line, NUL terminated. */
static void fmt_line(char out[UI_COLS + 1], const char *fmt, ...)
{
	va_list ap;

	va_start(ap, fmt);
	(void)vsnprintf(out, UI_COLS + 1, fmt, ap);
	va_end(ap);
	out[UI_COLS] = '\0';
}

/* Draw the screen: top bar (title + battery), 9 content rows (sel inverted), hint row. */
static void draw_screen(const struct ui_state *s, const struct ui_model *m, const char *const *lines, int n,
			int sel)
{
	char row[UI_COLS + 1];
	const struct ui_batt batt = ui_batt_icon(m->batt_pct, m->charging);

	ui_top_row(ui_state_title(s), m->batt_pct, m->charging, row);
	cp_row_top(0, row, batt);
	for (int i = 0; i < UI_CONTENT_ROWS; i++) {
		if (i < n && lines[i]) cp_row_text(1 + i, lines[i], i == sel);
		else cp_row_clear(1 + i);
	}
	ui_hint_row(ui_state_hint(s), row);
	cp_row_text(UI_ROWS - 1, row, false);
}

/* The selected cell into *c; false when there is none. */
static bool sel_cell(const struct ui_model *m, const struct ui_state *s, struct ui_cell *c)
{
	const int i = s->sel < m->ncells ? s->sel : 0;

	if (m->ncells <= 0 || !s_cell_at || i >= s_ncells) return false;
	s_cell_at(i, c);
	return true;
}

void cardputer_ui_show_help(const struct ui_model *m)
{
	static const char *const help[] = {
		"<>  switch page (wrap)",
		"^v  move in the cell list",
		"enter  scan / open cell / lock",
		"esc (`)  back to Overview",
		"s scan  l lock  x xtal  d diag",
		"r  reset",
		"?  this legend (any key closes)",
		"battery icon: cells + bolt=charging",
	};
	struct ui_state hs = {.page = UI_PAGE_OVERVIEW, .sel = 0, .help = true};

	if (!s_ready || !m) return;
	draw_screen(&hs, m, help, (int)(sizeof(help) / sizeof(help[0])), -1);
}

void cardputer_ui_render(const struct ui_state *s, const struct ui_model *m)
{
	char lines[UI_CONTENT_ROWS][UI_COLS + 1];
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
	case UI_PAGE_OVERVIEW:
		fmt_line(lines[n++], "cells: %d  %s", m->ncells, m->scan_running ? "scanning..." : "idle");
		if (s_summary[0]) fmt_line(lines[n++], "verdict: %s", s_summary);
		fmt_line(lines[n++], "crystal: %d ppb (%s)", m->crystal_ppb,
			 m->crystal_stored ? "stored" : "not measured");
		fmt_line(lines[n++], "sibs seen: 0x%llx", (unsigned long long)m->seen_mask);
		if (m->lte_set || m->legacy_set)
			fmt_line(lines[n++], "prio lte %u%s  legacy %u%s", m->lte_prio,
				 m->lte_set ? "" : " (unset)", m->legacy_prio, m->legacy_set ? "" : " (unset)");
		fmt_line(lines[n++], "signal %.1f dB  snr %.1f dB", m->signal_db / 10.0, m->snr_db / 10.0);
		fmt_line(lines[n++], "s scan  l lock  x xtal  d diag  r reset  ? help");
		break;
	case UI_PAGE_CELLS: {
		const int first = (s->sel / UI_CONTENT_ROWS) * UI_CONTENT_ROWS;

		for (int i = 0; i < UI_CONTENT_ROWS && first + i < s_ncells && first + i < m->ncells; i++) {
			const struct ui_cell *c = &cell;

			s_cell_at(first + i, &cell);
			fmt_line(lines[n], "%3ld.%ld b%2d pci%3d s%4.1f %s", (long)(c->khz / 1000),
				 (long)(c->khz % 1000 / 100), c->band, c->pci, c->signal_db / 10.0, c->verdict);
			if (first + i == s->sel) sel = n;
			n++;
		}
		if (m->ncells == 0) fmt_line(lines[n++], "(no cells: press s to scan)");
		break;
	}
	case UI_PAGE_DETAILS: {
		const struct ui_cell *c = sel_cell(m, s, &cell) ? &cell : NULL;

		if (!c) {
			fmt_line(lines[n++], "no cell selected");
			break;
		}
		fmt_line(lines[n++], "%ld.%ld MHz  band %d  pci %d", (long)(c->khz / 1000),
			 (long)(c->khz % 1000 / 100), c->band, c->pci);
		fmt_line(lines[n++], "width %d MHz  ports %d  sib1 %s", c->width_mhz, c->ports,
			 c->sib1 ? "yes" : "no");
		fmt_line(lines[n++], "signal %.1f dB  snr %.1f dB", c->signal_db / 10.0, c->snr_db / 10.0);
		if (c->sib1) {
			fmt_line(lines[n++], "plmn %s", c->plmn);
			fmt_line(lines[n++], "tac %u  cell %u%s", c->tac, c->cell_id, c->barred ? " barred" : "");
		} else {
			fmt_line(lines[n++], "%s", c->reason[0] ? c->reason : "no SIB1 details");
		}
		if (c->lte_set || c->legacy_set)
			fmt_line(lines[n++], "prio lte %u%s  legacy %u%s", c->lte_prio,
				 c->lte_set ? "" : " (unset)", c->legacy_prio, c->legacy_set ? "" : " (unset)");
		fmt_line(lines[n++], "verdict: %s", c->verdict[0] ? c->verdict : "clean");
		break;
	}
	case UI_PAGE_CAPTURE: {
		const struct ui_cell *c = sel_cell(m, s, &cell) ? &cell : NULL;

		fmt_line(lines[n++], "capture (DL chain): %s", c ? "selected cell" : "no cell");
		if (c) {
			fmt_line(lines[n++], "prach-ConfigIndex %d -> ra-rnti %s", c->prach_index,
				 c->ra_rnti[0] ? c->ra_rnti : "-");
			fmt_line(lines[n++], "null cipher: %s", c->null_cipher ? "EEA0 asked" : "no");
			fmt_line(lines[n++], "redirect: %s", c->redirect[0] ? c->redirect : "none");
			fmt_line(lines[n++], "imsi request: %s", c->imsi[0] ? c->imsi : "no");
			fmt_line(lines[n++], "sibs seen: %s", c->seen_sibs[0] ? c->seen_sibs : "-");
		}
		break;
	}
	case UI_PAGE_METER: {
		char bar[UI_COLS + 1];
		int nb = (m->signal_db + 1100) / 50;   /* dB x 10: -110 dB -> 0, -55 dB -> 11 bars... */

		fmt_line(lines[n++], "signal: %.1f dB   snr: %.1f dB", m->signal_db / 10.0, m->snr_db / 10.0);
		if (nb < 0) nb = 0;
		if (nb > UI_COLS) nb = UI_COLS;
		memset(bar, ' ', UI_COLS);
		for (int i = 0; i < nb; i++) bar[i] = '#';
		bar[UI_COLS] = '\0';
		fmt_line(lines[n++], "%s", bar);
		fmt_line(lines[n++], "enter: lock the strongest cell  <>: other pages");
		break;
	}
	case UI_PAGE_DIAG:
		fmt_line(lines[n++], "crystal: %d ppb (%s)", m->crystal_ppb,
			 m->crystal_stored ? "stored" : "not measured");
		fmt_line(lines[n++], "gain: %s  ppb: %d", s_gain[0] ? s_gain : "40", m->crystal_ppb);
		fmt_line(lines[n++], "heap: %s", s_heap[0] ? s_heap : "-");
		fmt_line(lines[n++], "build: %s", s_stamp[0] ? s_stamp : "cell_scan");
		fmt_line(lines[n++], "x xtal  r reset  s scan  d diag");
		break;
	default: break;
	}
	for (int i = 0; i < n && i < UI_CONTENT_ROWS; i++) lp[i] = lines[i];
	draw_screen(s, m, lp, n, sel);
}

void cardputer_ui_poll(struct ui_state *s, const struct ui_model *m)
{
	struct ui_event e;
	enum ui_action a;

	if (!s_ready || !s || !m) return;
	e = cp_kbd_poll();
	if (e.key == UI_KEY_NONE) return;
	a = ui_state_key(s, e, m);
	switch (a) {
	case UI_ACT_SCAN: if (s_actions.scan) s_actions.scan(); break;
	case UI_ACT_LOCK: if (s_actions.lock) s_actions.lock(); break;
	case UI_ACT_XTAL: if (s_actions.xtal) s_actions.xtal(); break;
	case UI_ACT_DIAG: if (s_actions.diag) s_actions.diag(); break;
	case UI_ACT_RESET: if (s_actions.reset) s_actions.reset(); break;
	default: break;
	}
	cardputer_ui_render(s, m);
}

int cardputer_ui_getc(int timeout_ms)
{
	const int64_t t0 = esp_timer_get_time();

	for (;;) {
		const struct ui_event e = cp_kbd_poll();

		if (e.key == UI_KEY_ASCII) return (unsigned char)e.ch;
		if (e.key == UI_KEY_ENTER) return '\r';
		if (timeout_ms >= 0 && (esp_timer_get_time() - t0) / 1000 >= timeout_ms) return -1;
		vTaskDelay(pdMS_TO_TICKS(5));
	}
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

void cardputer_ui_summary(const char *line)
{
	(void)snprintf(s_summary, sizeof(s_summary), "%s", line ? line : "");
}

int cardputer_ui_init(const struct ui_actions *actions)
{
	if (actions) s_actions = *actions;
	if (cp_display_init() != 0) return -1;
	(void)cp_kbd_init();
	(void)cp_batt_init();
	s_ready = true;
	return 0;
}
