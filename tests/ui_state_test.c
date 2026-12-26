#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include "ui_layout.h"
#include "ui_state.h"

static int chk(int cond, const char *what, int fail)
{
	if (!cond) {
		printf("FAIL: %s\n", what);
		return fail + 1;
	}
	return fail;
}

static struct ui_event key(enum ui_key k)
{
	struct ui_event e = { k, 0 };

	return e;
}

static struct ui_event ch(char c)
{
	struct ui_event e = { UI_KEY_ASCII, c };

	return e;
}

int main(void)
{
	struct ui_model m;
	struct ui_state s;
	enum ui_action act;
	int fail = 0;

	memset(&m, 0, sizeof(m));
	memset(&s, 0, sizeof(s));
	m.ncells = 1, m.nlist = 2;
	m.sel = 0;
	m.batt_pct = 72;
	s.page = UI_PAGE_OVERVIEW;
	s.sel = 0;
	s.help = false;
	s.set = 0;

	/* left from overview wraps to the last page of the ring */
	act = ui_state_key(&s, key(UI_KEY_LEFT), &m);
	fail = chk(s.page == UI_PAGE_SERIAL && act == UI_ACT_NONE, "left from overview -> serial", fail);
	ui_state_key(&s, key(UI_KEY_RIGHT), &m);
	fail = chk(s.page == UI_PAGE_OVERVIEW, "right from serial wraps to overview", fail);
	/* Details opens from the list only */
	for (int i = 0; i < 2 * UI_PAGE_COUNT; i++) {
		ui_state_key(&s, key(i < UI_PAGE_COUNT ? UI_KEY_RIGHT : UI_KEY_LEFT), &m);
		fail = chk(s.page != UI_PAGE_DETAILS, "left and right never reach details", fail);
	}
	s.page = UI_PAGE_CELLS;
	ui_state_key(&s, key(UI_KEY_ENTER), &m);
	ui_state_key(&s, key(UI_KEY_DOWN), &m);
	fail = chk(s.page == UI_PAGE_DETAILS && s.sel == 1, "down in details: the next cell", fail);
	ui_state_key(&s, key(UI_KEY_DOWN), &m);
	fail = chk(s.sel == 1, "it stops at the last one", fail);
	ui_state_key(&s, key(UI_KEY_UP), &m);
	fail = chk(s.page == UI_PAGE_DETAILS && s.sel == 0, "up in details: the one before", fail);
	ui_state_key(&s, key(UI_KEY_RIGHT), &m);
	fail = chk(s.page == UI_PAGE_CAPTURE, "right leaves details as it leaves the list", fail);
	m.nlist = 0, s.page = UI_PAGE_CELLS;
	ui_state_key(&s, key(UI_KEY_ENTER), &m);
	fail = chk(s.page == UI_PAGE_CELLS, "an empty list opens nothing", fail);
	m.nlist = 2;

	/* o: the list's order, on its page only */
	for (int i = 1; i <= UI_SORT_COUNT; i++) {
		fail = chk(ui_state_key(&s, ch('o'), &m) == UI_ACT_NONE && (int)s.sort == i % UI_SORT_COUNT, "o: the next order", fail);
		fail = chk(strlen(ui_state_title(&s)) <= 19 && !strncmp(ui_state_title(&s), "Cells: ", 7), "the title says it, left of the icons", fail);
	}
	s.page = UI_PAGE_OVERVIEW;
	ui_state_key(&s, ch('o'), &m);
	fail = chk(s.sort == UI_SORT_SEEN_UP, "o does nothing elsewhere", fail);
	{
		/* band 1 has lower channels than band 3 at lower frequencies */
		const struct ui_row in[4] = {{50, 2680000, 3350, 60, 0}, {0, 1842500, 1575, 9, 1}, {90, 2150000, 400, 67, 2}, {90, 2150000, 400, 5, 3}};
		static const char *const want[UI_SORT_COUNT] = {"1032", "3201", "1320", "0321", "3210", "0132"};
		for (int by = 0; by < UI_SORT_COUNT; by++) {
			struct ui_row r[4];
			char got[5] = "";
			memcpy(r, in, sizeof(r));
			ui_sort_rows(r, 4, (enum ui_sort)by);
			for (int i = 0; i < 4; i++) got[i] = (char)('0' + r[i].at);
			if (strcmp(got, want[by])) printf("order %d: %s\n", by, got);
			fail = chk(!strcmp(got, want[by]), "the order", fail);
		}
		fail = chk(ui_find_row(in, 4, 2150200, 5) == 3 && ui_find_row(in, 4, 2150400, 5) == -1 && ui_find_row(in, 4, 2680000, 61) == -1, "a cell found again", fail);
	}
	ui_state_key(&s, key(UI_KEY_RIGHT), &m);
	fail = chk(s.page == UI_PAGE_CELLS, "right from overview -> cells", fail);

	/* up/down move the selection on the cells page and clamp at 0..ncells-1 */
	ui_state_key(&s, key(UI_KEY_DOWN), &m);
	fail = chk(s.sel == 1, "down once -> sel 1", fail);
	ui_state_key(&s, key(UI_KEY_DOWN), &m);
	fail = chk(s.sel == 1, "down clamps at the list's end", fail);
	ui_state_key(&s, key(UI_KEY_UP), &m);
	fail = chk(s.sel == 0, "up -> sel 0", fail);
	ui_state_key(&s, key(UI_KEY_UP), &m);
	fail = chk(s.sel == 0, "up clamps at 0", fail);
	/* a single cell: down stays 0 */
	m.nlist = 1;
	ui_state_key(&s, key(UI_KEY_DOWN), &m);
	fail = chk(s.sel == 0, "down with one cell stays 0", fail);
	m.ncells = 1, m.nlist = 2;

	/* enter: cells -> details, details -> cells, overview -> scan */
	act = ui_state_key(&s, key(UI_KEY_ENTER), &m);
	fail = chk(s.page == UI_PAGE_DETAILS && act == UI_ACT_NONE, "enter on cells -> details", fail);
	ui_state_key(&s, key(UI_KEY_ENTER), &m);
	fail = chk(s.page == UI_PAGE_CELLS, "enter on details -> cells", fail);
	s.page = UI_PAGE_OVERVIEW;
	act = ui_state_key(&s, key(UI_KEY_ENTER), &m);
	fail = chk(act == UI_ACT_SCAN && s.page == UI_PAGE_OVERVIEW, "enter on overview -> scan", fail);

	s.page = UI_PAGE_METER;
	act = ui_state_key(&s, key(UI_KEY_ENTER), &m);
	fail = chk(act == UI_ACT_LOCK && s.page == UI_PAGE_METER, "enter on meter -> lock", fail);
	/* the hints fit the row, whatever the radio does, and the arrows are not glued together */
	for (int p = 0; p < UI_PAGE_COUNT * 6; p++) {
		s.page = (enum ui_page)(p % UI_PAGE_COUNT);
		m.run = (enum ui_run)(p / UI_PAGE_COUNT % 3);
		m.paused = p / UI_PAGE_COUNT >= 3;
		fail = chk(strlen(ui_state_hint(&s, &m)) <= UI_COLS, "hint fits", fail);
		fail = chk(!strstr(ui_state_hint(&s, &m), "<>"), "space between < and >", fail);
	}
	m.run = UI_RUN_IDLE;
	m.paused = false;

	/* while a scan runs the pages work and only s stops it */
	m.run = UI_RUN_SCAN;
	s.page = UI_PAGE_OVERVIEW;
	for (int i = 0; i < UI_PAGE_COUNT - 1; i++) { /* Details is not on the way */
		fail = chk(ui_state_key(&s, key(UI_KEY_RIGHT), &m) == UI_ACT_NONE, "scan: right only changes page", fail);
		fail = chk(ui_state_key(&s, ch('s'), &m) == UI_ACT_STOP, "scan: s stops on any page", fail);
	}
	fail = chk(s.page == UI_PAGE_OVERVIEW, "scan: the pages go round", fail);
	fail = chk(ui_state_key(&s, key(UI_KEY_ENTER), &m) == UI_ACT_NONE, "scan: enter does not stop it", fail);
	s.page = UI_PAGE_CELLS;
	ui_state_key(&s, key(UI_KEY_DOWN), &m);
	fail = chk(s.sel == 1, "scan: down selects", fail);
	ui_state_key(&s, key(UI_KEY_UP), &m);
	fail = chk(ui_state_key(&s, key(UI_KEY_ENTER), &m) == UI_ACT_NONE && s.page == UI_PAGE_DETAILS, "scan: enter opens a cell", fail);
	fail = chk(ui_state_key(&s, ch('l'), &m) == UI_ACT_NONE, "scan: l waits", fail);
	fail = chk(ui_state_key(&s, ch('n'), &m) == UI_ACT_NONE, "scan: n waits", fail);
	fail = chk(ui_state_key(&s, ch('x'), &m) == UI_ACT_NONE && s.page == UI_PAGE_DIAG, "scan: x only shows Diag", fail);
	fail = chk(ui_state_key(&s, ch('r'), &m) == UI_ACT_RESET, "scan: r restarts", fail);
	s.page = UI_PAGE_METER;
	fail = chk(ui_state_key(&s, key(UI_KEY_ENTER), &m) == UI_ACT_NONE, "scan: enter on meter waits", fail);
	/* a lock: s, l and enter on its page stop it, the pages do not */
	m.run = UI_RUN_LOCK;
	fail = chk(ui_state_key(&s, key(UI_KEY_ENTER), &m) == UI_ACT_STOP, "lock: enter on meter stops", fail);
	fail = chk(ui_state_key(&s, ch('l'), &m) == UI_ACT_STOP && ui_state_key(&s, ch('s'), &m) == UI_ACT_STOP, "lock: l and s stop", fail);
	fail = chk(ui_state_key(&s, key(UI_KEY_LEFT), &m) == UI_ACT_NONE, "lock: left only changes page", fail);
	m.run = UI_RUN_IDLE;
	fail = chk(ui_state_key(&s, ch('n'), &m) == UI_ACT_NEW, "n -> new scan", fail);

	/* esc -> overview */
	s.page = UI_PAGE_DETAILS;
	act = ui_state_key(&s, key(UI_KEY_ESC), &m);
	fail = chk(s.page == UI_PAGE_OVERVIEW && act == UI_ACT_NONE, "esc -> overview", fail);

	/* quick-action letters */
	s.page = UI_PAGE_OVERVIEW;
	act = ui_state_key(&s, ch('s'), &m);
	fail = chk(act == UI_ACT_SCAN, "s -> scan", fail);
	act = ui_state_key(&s, ch('l'), &m);
	fail = chk(act == UI_ACT_LOCK, "l -> lock", fail);
	act = ui_state_key(&s, ch('x'), &m);
	fail = chk(act == UI_ACT_XTAL, "x -> xtal", fail);
	act = ui_state_key(&s, ch('d'), &m);
	fail = chk(act == UI_ACT_DIAG, "d -> diag", fail);
	act = ui_state_key(&s, ch('r'), &m);
	fail = chk(act == UI_ACT_RESET, "r -> reset", fail);
	act = ui_state_key(&s, ch('z'), &m);
	fail = chk(act == UI_ACT_NONE, "z -> no action", fail);

	/* ? sets help and the next key closes it without acting */
	s.page = UI_PAGE_OVERVIEW;
	s.help = false;
	act = ui_state_key(&s, ch('?'), &m);
	fail = chk(s.help && act == UI_ACT_HELP, "? opens help", fail);
	act = ui_state_key(&s, key(UI_KEY_RIGHT), &m);
	fail = chk(!s.help && act == UI_ACT_NONE && s.page == UI_PAGE_OVERVIEW, "next key closes help", fail);
	/* h opens help too; a letter closes it without firing its action */
	act = ui_state_key(&s, ch('h'), &m);
	fail = chk(s.help && act == UI_ACT_HELP, "h opens help", fail);
	act = ui_state_key(&s, ch('s'), &m);
	fail = chk(!s.help && act == UI_ACT_NONE, "s closes help, does not scan", fail);
	/* esc closes help and stays on the page */
	s.page = UI_PAGE_CELLS;
	ui_state_key(&s, ch('?'), &m);
	ui_state_key(&s, key(UI_KEY_ESC), &m);
	fail = chk(!s.help && s.page == UI_PAGE_CELLS, "esc closes help, keeps the page", fail);

	/* titles per page */
	s.page = UI_PAGE_OVERVIEW;
	fail = chk(strcmp(ui_state_title(&s), "Overview") == 0, "title overview", fail);
	s.page = UI_PAGE_CELLS;
	fail = chk(strcmp(ui_state_title(&s), "Cells: last seen ^") == 0, "title cells", fail);
	s.page = UI_PAGE_DETAILS;
	fail = chk(strcmp(ui_state_title(&s), "Details") == 0, "title details", fail);
	s.page = UI_PAGE_CAPTURE;
	fail = chk(strcmp(ui_state_title(&s), "Capture") == 0, "title capture", fail);
	s.page = UI_PAGE_METER;
	fail = chk(strcmp(ui_state_title(&s), "Meter") == 0, "title meter", fail);
	s.page = UI_PAGE_SETTINGS;
	fail = chk(strcmp(ui_state_title(&s), "Settings") == 0, "title settings", fail);
	s.set = 0;
	for (int i = 0; i <= UI_SET_COUNT; i++) ui_state_key(&s, key(UI_KEY_DOWN), &m);
	fail = chk(s.set == UI_SET_COUNT - 1, "down stops at the last setting", fail);
	m.run = UI_RUN_SCAN;
	fail = chk(ui_state_key(&s, key(UI_KEY_ENTER), &m) == UI_ACT_SETTING, "enter changes a setting, also in a scan", fail);
	m.run = UI_RUN_IDLE;
	/* the log folder's name */
	fail = chk(ui_light_of(1000, 0, 0) == UI_LIGHT_FULL && ui_light_of(9, 10, 30) == UI_LIGHT_FULL && ui_light_of(10, 10, 30) == UI_LIGHT_DIM &&
		   ui_light_of(30, 10, 30) == UI_LIGHT_OFF && ui_light_of(30, 60, 30) == UI_LIGHT_OFF && ui_light_of(1000, 5, 0) == UI_LIGHT_DIM,
		   "the screen dims, goes off, or never does", fail);
	{
		int v = 0, steps = 0;
		char t[3][12];
		do v = ui_time_next(ui_light_times, UI_LIGHT_TIMES, v), steps++; while (v && steps < 50);
		ui_time_text(t[0], 0), ui_time_text(t[1], 45), ui_time_text(t[2], 180);
		fail = chk(steps == UI_LIGHT_TIMES && ui_time_next(ui_light_times, UI_LIGHT_TIMES, 45) == 60 && ui_time_next(ui_light_times, UI_LIGHT_TIMES, 999) == 0,
			   "a time goes through the whole list, also from a value outside it", fail);
		fail = chk(!strcmp(t[0], "off") && !strcmp(t[1], "45 s") && !strcmp(t[2], "3 min"), "times as text", fail);
	}
	s.set = UI_SET_MONITOR;
	fail = chk(ui_state_key(&s, key(UI_KEY_ENTER), &m) == UI_ACT_SETTING && s.set == UI_SET_MONITOR, "enter switches the monitor", fail);
	s.set = UI_SET_FOLDER;
	act = ui_state_key(&s, key(UI_KEY_ENTER), &m);
	fail = chk(act == UI_ACT_NONE && s.edit && !s.text[0], "enter on the folder starts typing", fail);
	fail = chk(ui_state_key(&s, key(UI_KEY_ENTER), &m) == UI_ACT_NONE && s.edit, "an empty name is not taken", fail);
	for (const char *p = "sr/. l\\-1x"; *p; p++) fail = chk(ui_state_key(&s, ch(*p), &m) == UI_ACT_NONE, "typing fires nothing", fail);
	ui_state_key(&s, ch('\b'), &m);
	ui_state_key(&s, key(UI_KEY_RIGHT), &m);
	fail = chk(strcmp(s.text, "srl-1") == 0 && s.page == UI_PAGE_SETTINGS && !s.help, "only letters, digits and -", fail);
	fail = chk(ui_state_key(&s, key(UI_KEY_ENTER), &m) == UI_ACT_SETTING && !s.edit && s.set == UI_SET_FOLDER, "enter saves the name", fail);
	ui_state_key(&s, key(UI_KEY_ENTER), &m);
	for (int i = 0; i < UI_FOLDER_MAX + 5; i++) ui_state_key(&s, ch('a'), &m);
	fail = chk(strlen(s.text) == UI_FOLDER_MAX, "a long name is cut", fail);
	for (int i = 0; i < UI_FOLDER_MAX + 5; i++) ui_state_key(&s, ch('\b'), &m);
	fail = chk(!s.text[0] && s.edit, "delete stops at the start", fail);
	fail = chk(ui_state_key(&s, key(UI_KEY_ESC), &m) == UI_ACT_NONE && !s.edit && s.page == UI_PAGE_SETTINGS, "esc drops the name", fail);
	ui_state_key(&s, key(UI_KEY_ENTER), &m);
	fail = chk(ui_state_key(&s, key(UI_KEY_BUTTON), &m) == UI_ACT_SCAN && !s.edit, "G0 scans also while typing", fail);
	s.page = UI_PAGE_SERIAL;
	fail = chk(strcmp(ui_state_title(&s), "Serial") == 0, "title serial", fail);
	s.page = UI_PAGE_DIAG;
	fail = chk(strcmp(ui_state_title(&s), "Diag") == 0, "title diag", fail);
	s.page = UI_PAGE_OVERVIEW;
	fail = chk(ui_state_hint(&s, &m) != NULL && ui_state_hint(&s, NULL)[0] != 0, "hint non-empty", fail);

	{
		struct ui_state h = {.page = UI_PAGE_CELLS, .help = true};
		struct ui_model busy = {.run = UI_RUN_SCAN};
		fail = chk(ui_state_key(&h, ch('c'), &busy) == UI_ACT_SHOT && h.help && h.page == UI_PAGE_CELLS, "a screenshot of the help, also during a scan", fail);
		h.help = false;
		h.edit = true;
		h.text[0] = '\0';
		fail = chk(ui_state_key(&h, ch('c'), &busy) == UI_ACT_NONE && !strcmp(h.text, "c"), "c is a letter in a name", fail);
	}

	{
		struct ui_state t = {.page = UI_PAGE_SERIAL};
		struct ui_model busy = {.run = UI_RUN_SCAN};
		static const struct ui_event dot = {UI_KEY_DOWN, '.'}, fn_down = {UI_KEY_DOWN, 0};

		fail = chk(ui_state_key(&t, key(UI_KEY_ENTER), &busy) == UI_ACT_NONE && t.edit && !t.text[0], "enter starts a command, also during a scan", fail);
		fail = chk(ui_state_key(&t, key(UI_KEY_ENTER), &busy) == UI_ACT_NONE && t.edit, "an empty command is not sent", fail);
		for (const char *p = "lock 2152"; *p; p++) fail = chk(ui_state_key(&t, ch(*p), &busy) == UI_ACT_NONE, "typing a command fires nothing", fail);
		(void)ui_state_key(&t, dot, &busy);
		(void)ui_state_key(&t, fn_down, &busy);
		(void)ui_state_key(&t, ch('7'), &busy);
		(void)ui_state_key(&t, ch('\b'), &busy);
		(void)ui_state_key(&t, ch('5'), &busy);
		fail = chk(!strcmp(t.text, "lock 2152.5") && t.page == UI_PAGE_SERIAL, "the dot is typed, fn + arrow is not", fail);
		fail = chk(ui_state_key(&t, key(UI_KEY_ENTER), &busy) == UI_ACT_LINE && t.edit, "enter sends it and typing goes on", fail);
		for (int i = 0; i < UI_LINE_MAX + 9; i++) (void)ui_state_key(&t, ch('a'), &busy);
		fail = chk(strlen(t.text) == UI_LINE_MAX, "a long command is cut", fail);
		(void)ui_state_key(&t, key(UI_KEY_ESC), &busy);
		fail = chk(!t.edit && t.page == UI_PAGE_SERIAL, "esc stops typing", fail);
		(void)ui_state_key(&t, dot, &busy);
		(void)ui_state_key(&t, (struct ui_event){UI_KEY_RIGHT, '/'}, &busy);
		fail = chk(!t.edit && t.page != UI_PAGE_SERIAL, "then the arrows page again", fail);
	}

	/* the letter map */
	fail = chk(ui_action_of('s') == UI_ACT_SCAN && ui_action_of('l') == UI_ACT_LOCK
		   && ui_action_of('x') == UI_ACT_XTAL && ui_action_of('d') == UI_ACT_DIAG
		   && ui_action_of('r') == UI_ACT_RESET && ui_action_of('?') == UI_ACT_HELP
		   && ui_action_of('c') == UI_ACT_SHOT && ui_action_of('h') == UI_ACT_HELP && ui_action_of('z') == UI_ACT_NONE
		   && ui_action_of('S') == UI_ACT_SCAN && ui_action_of('n') == UI_ACT_NEW, "ui_action_of map", fail);

	printf(fail ? "%d FAILED\n" : "ui state ok\n", fail);
	return fail ? 1 : 0;
}
