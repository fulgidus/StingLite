/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The splash logo is the web page's: every character of docs/flash/index.html against ui_logo.c. */
#include <stdio.h>
#include <string.h>
#include "ui_logo.h"

int main(void)
{
	static const struct { const char *utf8; char c; } map[] = {
		{"█", '#'}, {"═", '-'}, {"║", '|'}, {"╔", 'r'}, {"╗", '7'}, {"╚", 'L'}, {"╝", 'J'}, {" ", ' '},
	};
	static char page[65536];
	FILE *f = fopen("../docs/flash/index.html", "rb");
	int fail = 0;

	if (!f) { printf("FAIL: no page\n"); return 1; }
	page[fread(page, 1, sizeof(page) - 1, f)] = '\0';
	fclose(f);
	const char *p = strstr(page, "<pre class=\"logo\"");
	p = p ? strchr(p, '>') : NULL;
	if (!p) { printf("FAIL: no logo in the page\n"); return 1; }
	p++;
	for (int r = 0; r < UI_LOGO_ROWS; r++) {
		int c = 0;
		while (*p && *p != '\n' && *p != '<') {
			unsigned i = 0;
			while (i < sizeof(map) / sizeof(map[0]) && strncmp(p, map[i].utf8, strlen(map[i].utf8))) i++;
			if (i == sizeof(map) / sizeof(map[0]) || c >= UI_LOGO_COLS) { printf("FAIL: row %d col %d\n", r, c); return 1; }
			if (ui_logo[r][c] != map[i].c) { printf("FAIL: row %d col %d differs\n", r, c); fail++; }
			p += strlen(map[i].utf8);
			c++;
		}
		for (; c < UI_LOGO_COLS; c++) fail += ui_logo[r][c] != ' '; /* the page leaves out trailing spaces */
		if (*p == '\n') p++;
	}
	if (*p != '<') { printf("FAIL: the page has more rows\n"); fail++; }
	if (UI_LOGO_W > 238 || ui_logo_at(0, 0) != UI_LOGO_FACE || ui_logo_at(-1, 0) || ui_logo_at(UI_LOGO_W, 0) || ui_logo_at(0, UI_LOGO_H)) fail++;
	printf(fail ? "%d FAILED\n" : "ui logo ok\n", fail);
	return fail ? 1 : 0;
}
