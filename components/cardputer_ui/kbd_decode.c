/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The Cardputer ADV's 4x14 keys sit on a 7x8 matrix: matrix row r holds the keyboard columns 2r (matrix columns
 * 0..3, top to bottom) and 2r + 1 (4..7), as in M5Stack's M5Cardputer library (TCA8418.cpp, remap()). */
#include "kbd_decode.h"

enum { K_FN = 1, K_SHIFT = 2 };		/* 0: a key without a use here (tab, ctrl, opt, alt) */

static const char keys[4][14] = {
	{'`', '1', '2', '3', '4', '5', '6', '7', '8', '9', '0', '-', '=', '\b'},
	{0, 'q', 'w', 'e', 'r', 't', 'y', 'u', 'i', 'o', 'p', '[', ']', '\\'},
	{K_FN, K_SHIFT, 'a', 's', 'd', 'f', 'g', 'h', 'j', 'k', 'l', ';', '\'', '\n'},
	{0, 0, 0, 'z', 'x', 'c', 'v', 'b', 'n', 'm', ',', '.', '/', ' '},
};

/* With Shift, as printed on the keys. */
static char shifted(char c)
{
	static const char from[] = "`1234567890-=[]\\;',./", to[] = "~!@#$%^&*()_+{}|:\"<>?";

	if (c >= 'a' && c <= 'z') return (char)(c - 'a' + 'A');
	for (int i = 0; from[i]; i++)
		if (from[i] == c) return to[i];
	return c;
}

struct ui_event kbd_decode(struct kbd_mods *mods, uint8_t ev)
{
	const struct ui_event none = {UI_KEY_NONE, 0};
	const bool press = (ev & 0x80) != 0;
	const int code = (ev & 0x7F) - 1;

	if (code < 0 || code / 10 > 6 || code % 10 > 7) return none;
	const char ch = keys[code % 10 % 4][code / 10 * 2 + (code % 10 > 3)];

	if (ch == K_FN) mods->fn = press;
	if (ch == K_SHIFT) mods->shift = press;
	if (!press || ch == 0 || ch == K_FN || ch == K_SHIFT) return none;
	const char text = mods->shift ? shifted(ch) : ch;
	const char sign = mods->fn ? 0 : text;
	/* The arrows are printed on these four keys. The screens take no text, so they work without Fn too; where a command
	 * is typed, only with it: the character comes along. */
	switch (ch) {
	case ';': return (struct ui_event){UI_KEY_UP, sign};
	case '.': return (struct ui_event){UI_KEY_DOWN, sign};
	case ',': return (struct ui_event){UI_KEY_LEFT, sign};
	case '/':
		if (mods->shift && !mods->fn) return (struct ui_event){UI_KEY_ASCII, '?'};
		return (struct ui_event){UI_KEY_RIGHT, sign};
	case '`': return (struct ui_event){UI_KEY_ESC, 0};
	case '\n': return (struct ui_event){UI_KEY_ENTER, 0};
	default: return (struct ui_event){UI_KEY_ASCII, text};
	}
}

/* A low level soon after the button was up is the contacts bouncing, on the way down or up. */
bool btn_edge(struct btn *b, uint32_t now_ms, bool down)
{
	enum { quiet_ms = 30 };

	if (!down) {
		if (b->down) b->up_ms = now_ms;
		b->down = false;
		return false;
	}
	const bool press = !b->down && now_ms - b->up_ms >= quiet_ms;
	b->down = true;
	return press;
}
