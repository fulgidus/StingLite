/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Text layout for the 240x135 Cardputer screen: page maths for the content area, the top bar
 * (title + battery percent), the battery icon data and the hint bar. Pure C, host-testable. */
#include "ui_layout.h"

#include <stdio.h>
#include <string.h>

int ui_pages(int nlines)
{
	if (nlines <= 0)
		return 1;
	return (nlines + UI_CONTENT_ROWS - 1) / UI_CONTENT_ROWS;
}

int ui_page_lines(int nlines, int page, int *first)
{
	int f, n;

	if (nlines <= 0 || page < 0) {
		if (first)
			*first = -1;
		return 0;
	}
	f = page * UI_CONTENT_ROWS;
	if (f >= nlines) {
		if (first)
			*first = -1;
		return 0;
	}
	n = nlines - f;
	if (n > UI_CONTENT_ROWS)
		n = UI_CONTENT_ROWS;
	if (first)
		*first = f;
	return n;
}

int ui_top_row(const char *title, int batt_pct, bool charging, char out[UI_COLS + 1])
{
	char pct[8];
	int plen, room, tlen;

	if (!out)
		return -1;
	if (!title)
		title = "";
	if (batt_pct < 0)
		batt_pct = 0;
	if (batt_pct > 100)
		batt_pct = 100;
	plen = snprintf(pct, sizeof(pct), "%d%%%s", batt_pct, charging ? "+" : "");

	memset(out, ' ', UI_COLS);
	room = UI_COLS - plen - 1;	/* one space between the title and the percent */
	if (room < 0)
		room = 0;
	tlen = (int)strlen(title);
	if (tlen > room) {
		int keep = room;

		if (keep >= 2)	/* mark the cut with ".." */
			memcpy(out + keep - 2, "..", 2);
		tlen = keep > 2 ? keep - 2 : 0;
	}
	if (tlen > 0)
		memcpy(out, title, (size_t)tlen);
	memcpy(out + UI_COLS - plen, pct, (size_t)plen);
	out[UI_COLS] = '\0';
	return 0;
}

struct ui_batt ui_batt_icon(int batt_pct, bool charging)
{
	struct ui_batt b;

	b.bolt = charging && batt_pct >= 0;
	if (batt_pct < 0)
		b.cells = 0;
	else if (batt_pct > 75)
		b.cells = 3;
	else if (batt_pct > 50)
		b.cells = 2;
	else if (batt_pct > 20)
		b.cells = 1;
	else
		b.cells = 0;
	return b;
}

void ui_hint_row(const char *hint, char out[UI_COLS + 1])
{
	size_t len;

	if (!out)
		return;
	if (!hint)
		hint = "";
	len = strlen(hint);
	if (len > UI_COLS)
		len = UI_COLS;
	memset(out, ' ', UI_COLS);
	if (len > 0)
		memcpy(out, hint, len);
	out[UI_COLS] = '\0';
}

void batt_trend_add(struct batt_trend *t, int mv, int64_t now_s)
{
	enum { MEAN_S = 30, GAP_S = 10, STEP_MV = 12 };

	if (!t->last_s || now_s - t->last_s > GAP_S) {
		t->from_s = now_s + MEAN_S; /* the voltage settles after a load */
		t->sum = t->n = t->low = 0;
	}
	t->last_s = now_s;
	if (now_s < t->from_s) return;
	t->sum += mv;
	t->n++;
	if (now_s - t->from_s < MEAN_S) return;
	const int16_t mean = (int16_t)(t->sum / t->n);
	t->from_s = now_s;
	t->sum = t->n = 0;
	if (!t->low) t->low = t->high = mean;
	if (mean < t->low) t->low = mean;
	if (mean > t->high) t->high = mean;
	if (!t->rising && mean - t->low >= STEP_MV) {
		t->rising = true;
		t->high = mean;
	} else if (t->rising && t->high - mean >= STEP_MV) {
		t->rising = false;
		t->low = mean;
	}
}
