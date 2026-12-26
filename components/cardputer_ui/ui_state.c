/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The Cardputer screen state machine and key routing. Pure C, host-testable:
 * left/right cycle the pages, up/down move the cells selection (0..nlist-1), enter acts on
 * the page (overview: scan, cells: open details, details: back to cells), esc returns to the
 * overview (or closes the help overlay), ? / h toggle help, and the letters are quick actions.
 * All of it also works while a scan or a lock runs (while_running). */
#include "ui_state.h"

#include <stddef.h>
#include <stdio.h>
#include <string.h>

/* The page ring. Details is not in it: it opens from Cells, and left and right leave it as they leave Cells. */
enum { RING = UI_PAGE_COUNT - 1 };
static const enum ui_page pagering[RING] = {
	UI_PAGE_OVERVIEW,
	UI_PAGE_CELLS,
	UI_PAGE_CAPTURE,
	UI_PAGE_METER,
	UI_PAGE_SETTINGS,
	UI_PAGE_DIAG,
	UI_PAGE_SERIAL,
};

static int ring_pos(enum ui_page p)
{
	int i;

	if (p == UI_PAGE_DETAILS) p = UI_PAGE_CELLS;
	for (i = 0; i < RING; i++)
		if (pagering[i] == p)
			return i;
	return 0;
}

static enum ui_page page_next(enum ui_page p, int step)
{
	int pos = ring_pos(p) + step;

	pos %= RING;
	if (pos < 0)
		pos += RING;
	return pagering[pos];
}

static int clamp_sel(int sel, int ncells)
{
	if (ncells <= 0)
		return 0;
	if (sel < 0)
		return 0;
	if (sel > ncells - 1)
		return ncells - 1;
	return sel;
}

enum ui_action ui_action_of(char ch)
{
	switch (ch) {
	case 's':
	case 'S':
		return UI_ACT_SCAN;
	case 'n':
	case 'N':
		return UI_ACT_NEW;
	case 'l':
	case 'L':
		return UI_ACT_LOCK;
	case 'x':
	case 'X':
		return UI_ACT_XTAL;
	case 'd':
	case 'D':
		return UI_ACT_DIAG;
	case 'r':
	case 'R':
		return UI_ACT_RESET;
	case 'c':
	case 'C':
		return UI_ACT_SHOT;
	case '?':
	case 'h':
	case 'H':
		return UI_ACT_HELP;
	default:
		return UI_ACT_NONE;
	}
}

/* What an action becomes while the radio is busy. enter: it came from Enter, not from its own letter. */
static enum ui_action while_running(struct ui_state *s, enum ui_action act, enum ui_run run, bool enter)
{
	switch (act) {
	case UI_ACT_SCAN:	/* Enter on the overview is too easy to hit while paging */
		return enter ? UI_ACT_NONE : UI_ACT_STOP;
	case UI_ACT_LOCK:
		return run == UI_RUN_LOCK ? UI_ACT_STOP : UI_ACT_NONE;
	case UI_ACT_NEW:
		return UI_ACT_NONE;
	case UI_ACT_XTAL:
		s->page = UI_PAGE_DIAG;
		return UI_ACT_NONE;
	default:
		return act;
	}
}

/* A key while a command is typed on the Serial page. The arrow keys are ; , . / there. */
static enum ui_action line_key(struct ui_state *s, struct ui_event e)
{
	const size_t n = strlen(s->text);

	if (e.key == UI_KEY_ESC) {
		s->edit = false;
	} else if (e.key == UI_KEY_ENTER) {
		return n > 0 ? UI_ACT_LINE : UI_ACT_NONE;
	} else if (e.ch == '\b') {
		if (n > 0) s->text[n - 1] = '\0';
	} else if (e.ch >= ' ' && e.ch <= '~' && n < UI_LINE_MAX) {
		s->text[n] = e.ch;
		s->text[n + 1] = '\0';
	}
	return UI_ACT_NONE;
}

/* A key while the folder's name is typed: letters, digits and -, which every FAT card takes. */
static enum ui_action edit_key(struct ui_state *s, struct ui_event e)
{
	const size_t n = strlen(s->text);

	if (e.key == UI_KEY_ESC) {
		s->edit = false;
	} else if (e.key == UI_KEY_ENTER && n > 0) {
		s->edit = false;
		return UI_ACT_SETTING;
	} else if (e.key == UI_KEY_ASCII && e.ch == '\b') {
		if (n > 0) s->text[n - 1] = '\0';
	} else if (e.key == UI_KEY_ASCII && n < UI_FOLDER_MAX &&
		   ((e.ch >= 'a' && e.ch <= 'z') || (e.ch >= 'A' && e.ch <= 'Z') || (e.ch >= '0' && e.ch <= '9') || e.ch == '-')) {
		s->text[n] = e.ch;
		s->text[n + 1] = '\0';
	}
	return UI_ACT_NONE;
}

enum ui_action ui_state_key(struct ui_state *s, struct ui_event e, const struct ui_model *m)
{
	int ncells = m ? m->nlist : 0;
	enum ui_action act = UI_ACT_NONE;

	if (!s)
		return UI_ACT_NONE;
	if (s->page < 0 || s->page >= UI_PAGE_COUNT)
		s->page = UI_PAGE_OVERVIEW;
	s->sel = clamp_sel(s->sel, ncells);

	if (e.key == UI_KEY_BUTTON) {
		s->edit = false;
		e = (struct ui_event){UI_KEY_ASCII, 's'};
	}
	if (s->edit) return s->page == UI_PAGE_SERIAL ? line_key(s, e) : edit_key(s, e);

	if (s->help) {		/* any key only closes the legend, but it can have its picture taken */
		if (e.key == UI_KEY_ASCII && ui_action_of(e.ch) == UI_ACT_SHOT) return UI_ACT_SHOT;
		s->help = false;
		return UI_ACT_NONE;
	}

	switch (e.key) {
	case UI_KEY_LEFT:
		s->page = page_next(s->page, -1);
		break;
	case UI_KEY_RIGHT:
		s->page = page_next(s->page, 1);
		break;
	case UI_KEY_UP:
		if (s->page == UI_PAGE_CELLS || s->page == UI_PAGE_DETAILS)
			s->sel = clamp_sel(s->sel - 1, ncells);
		else if (s->page == UI_PAGE_SETTINGS)
			s->set = clamp_sel(s->set - 1, UI_SET_COUNT);
		break;
	case UI_KEY_DOWN:
		if (s->page == UI_PAGE_CELLS || s->page == UI_PAGE_DETAILS)
			s->sel = clamp_sel(s->sel + 1, ncells);
		else if (s->page == UI_PAGE_SETTINGS)
			s->set = clamp_sel(s->set + 1, UI_SET_COUNT);
		break;
	case UI_KEY_ENTER:
		if (s->page == UI_PAGE_SERIAL || (s->page == UI_PAGE_SETTINGS && s->set == UI_SET_FOLDER)) {
			s->edit = true;
			s->text[0] = '\0';
		} else if (s->page == UI_PAGE_SETTINGS)
			act = UI_ACT_SETTING;
		else if (s->page == UI_PAGE_OVERVIEW)
			act = UI_ACT_SCAN;
		else if (s->page == UI_PAGE_CELLS && ncells > 0)
			s->page = UI_PAGE_DETAILS;
		else if (s->page == UI_PAGE_DETAILS)
			s->page = UI_PAGE_CELLS;
		else if (s->page == UI_PAGE_METER)
			act = UI_ACT_LOCK;
		break;
	case UI_KEY_ESC:
		s->page = UI_PAGE_OVERVIEW;
		break;
	case UI_KEY_ASCII:
		if (e.ch == '?' || e.ch == 'h' || e.ch == 'H') {
			s->help = true;
			act = UI_ACT_HELP;
		} else if (s->page == UI_PAGE_CELLS && (e.ch == 'o' || e.ch == 'O')) {
			s->sort = (enum ui_sort)((s->sort + 1) % UI_SORT_COUNT);
		} else {
			act = ui_action_of(e.ch);
		}
		break;
	case UI_KEY_NONE:
	default:
		break;
	}
	return m && m->run != UI_RUN_IDLE ? while_running(s, act, m->run, e.key == UI_KEY_ENTER) : act;
}

/* a before b: < 0 */
static int row_order(const struct ui_row *a, const struct ui_row *b, enum ui_sort by)
{
	int d = 0;

	if (by <= UI_SORT_SEEN_DOWN) d = (a->seen > b->seen) - (a->seen < b->seen);
	else if (by >= UI_SORT_CH_UP) d = (a->ch > b->ch) - (a->ch < b->ch);
	if (!d && by >= UI_SORT_MHZ_UP) d = (a->khz > b->khz) - (a->khz < b->khz);
	if (d) return by % 2 ? -d : d;
	return a->khz != b->khz ? (a->khz > b->khz) - (a->khz < b->khz) : a->pci - b->pci;
}

void ui_sort_rows(struct ui_row *r, int n, enum ui_sort by)
{
	for (int i = 1; i < n; i++) {
		const struct ui_row x = r[i];
		int k = i;

		for (; k > 0 && row_order(&x, &r[k - 1], by) < 0; k--) r[k] = r[k - 1];
		r[k] = x;
	}
}

int ui_find_row(const struct ui_row *r, int n, int32_t khz, int pci)
{
	for (int i = 0; i < n; i++)
		if (r[i].pci == pci && r[i].khz - khz <= 300 && khz - r[i].khz <= 300) return i;
	return -1;
}

enum ui_light ui_light_of(int64_t idle_s, int dim_s, int dark_s)
{
	if (dark_s > 0 && idle_s >= dark_s) return UI_LIGHT_OFF;
	return dim_s > 0 && idle_s >= dim_s ? UI_LIGHT_DIM : UI_LIGHT_FULL;
}

const uint16_t ui_light_times[UI_LIGHT_TIMES] = {0, 5, 10, 15, 20, 30, 60, 120, 180, 300};

/* A value typed on the console may not be in the list: the next larger one, then 0 again. */
int ui_time_next(const uint16_t *list, int n, int s)
{
	for (int i = 0; i < n; i++)
		if (list[i] > s) return list[i];
	return list[0];
}

void ui_time_text(char out[12], int s)
{
	if (s <= 0) (void)snprintf(out, 12, "off");
	else if (s % 3600 == 0) (void)snprintf(out, 12, "%d h", s / 3600 % 1000);
	else if (s % 60 == 0) (void)snprintf(out, 12, "%d min", s / 60 % 10000);
	else (void)snprintf(out, 12, "%d s", s % 1000000);
}

const char *ui_state_title(const struct ui_state *s)
{
	if (!s)
		return "Overview";
	switch (s->page) {
	case UI_PAGE_OVERVIEW:
		return "Overview";
	case UI_PAGE_CELLS: {
		static const char *const by[UI_SORT_COUNT] = {"Cells: last seen ^", "Cells: last seen v", "Cells: MHz ^",
							      "Cells: MHz v", "Cells: channel ^", "Cells: channel v"};
		return s->sort < UI_SORT_COUNT ? by[s->sort] : "Cells";
	}
	case UI_PAGE_DETAILS:
		return "Details";
	case UI_PAGE_CAPTURE:
		return "Capture";
	case UI_PAGE_METER:
		return "Meter";
	case UI_PAGE_SETTINGS:
		return "Settings";
	case UI_PAGE_DIAG:
		return "Diag";
	case UI_PAGE_SERIAL:
		return "Serial";
	default:
		return "Overview";
	}
}

const char *ui_state_hint(const struct ui_state *s, const struct ui_model *m)
{
	const enum ui_run run = m ? m->run : UI_RUN_IDLE;

	if (s && s->help)
		return "any key closes";
	switch (s ? s->page : UI_PAGE_OVERVIEW) {
	case UI_PAGE_OVERVIEW:
		if (run != UI_RUN_IDLE)
			return "G0 stop  < > pages  ? help";
		if (m && m->paused)
			return "G0 resume  n new  < > pages  ? help";
		return "G0 scan  < > pages  ? help";
	case UI_PAGE_CELLS:
		return "^ v select  enter open  o order  < >";
	case UI_PAGE_DETAILS:
		return "^ v next cell  enter list  < > pages";
	case UI_PAGE_CAPTURE:
		return "< > pages  esc overview  ? help";
	case UI_PAGE_METER:
		if (run == UI_RUN_LOCK)
			return "enter stop  < > pages  ? help";
		if (run == UI_RUN_SCAN)
			return "G0 stop scan  < > pages  ? help";
		return "enter follow strongest  < > pages";
	case UI_PAGE_SETTINGS:
		return s->edit ? "type a name  enter save  esc cancel" : "^ v select  enter change  < > pages";
	case UI_PAGE_SERIAL:
		return s->edit ? "enter send  esc stop typing" : "enter type a command  < > pages  ? help";
	case UI_PAGE_DIAG:
		return "r restart  < > pages  ? help";
	default:
		return "< > pages  ? help";
	}
}
