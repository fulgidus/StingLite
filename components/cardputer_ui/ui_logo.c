/* SPDX-License-Identifier: AGPL-3.0-or-later */
#include "ui_logo.h"

#include <stdint.h>

const char ui_logo[UI_LOGO_ROWS][UI_LOGO_COLS + 1] = {
	"#######7########7##7###7   ##7 ######7 ##7     ##7########7#######7",
	"##r----JL--##r--J##|####7  ##|##r----J ##|     ##|L--##r--J##r----J",
	"#######7   ##|   ##|##r##7 ##|##|  ###7##|     ##|   ##|   #####7  ",
	"L----##|   ##|   ##|##|L##7##|##|   ##|##|     ##|   ##|   ##r--J  ",
	"#######|   ##|   ##|##| L####|L######rJ#######7##|   ##|   #######7",
	"L------J   L-J   L-JL-J  L---J L-----J L------JL-J   L-J   L------J",
};

/* The lines' cells, one byte per pixel row, bit 0 = left. */
static const struct { char c; uint8_t row[UI_LOGO_CH]; } lines[] = {
	{'-', {0, 7, 0, 0, 7, 0}}, {'|', {5, 5, 5, 5, 5, 5}},
	{'r', {0, 7, 1, 1, 5, 5}}, {'7', {0, 7, 4, 4, 5, 5}},
	{'L', {5, 5, 1, 1, 7, 0}}, {'J', {5, 5, 4, 4, 7, 0}},
};

enum ui_logo_px ui_logo_at(int x, int y)
{
	if (x < 0 || y < 0 || x >= UI_LOGO_W || y >= UI_LOGO_H) return UI_LOGO_NONE;
	const char c = ui_logo[y / UI_LOGO_CH][x / UI_LOGO_CW];

	if (c == '#') return UI_LOGO_FACE;
	for (unsigned i = 0; i < sizeof(lines) / sizeof(lines[0]); i++)
		if (lines[i].c == c) return (lines[i].row[y % UI_LOGO_CH] >> x % UI_LOGO_CW) & 1 ? UI_LOGO_LINE : UI_LOGO_NONE;
	return UI_LOGO_NONE;
}
