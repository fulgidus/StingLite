#include <stdio.h>
#include "kbd_decode.h"

/* The event byte of the key at keyboard row, col (4x14), from the matrix wiring. */
static uint8_t ev(int row, int col, bool press)
{
	return (uint8_t)((press ? 0x80 : 0) | (col / 2 * 10 + row + (col % 2 ? 4 : 0) + 1));
}

int main(void)
{
	struct kbd_mods m = {0};
	int fail = 0;
	static const struct { int row, col; enum ui_key key; char ch; const char *what; } v[] = {
		{0, 0, UI_KEY_ESC, 0, "esc"},		{1, 1, UI_KEY_ASCII, 'q', "q"},
		{1, 4, UI_KEY_ASCII, 'r', "r"},		{2, 3, UI_KEY_ASCII, 's', "s"},
		{2, 4, UI_KEY_ASCII, 'd', "d"},		{2, 7, UI_KEY_ASCII, 'h', "h"},
		{2, 10, UI_KEY_ASCII, 'l', "l"},	{3, 4, UI_KEY_ASCII, 'x', "x"},
		{2, 11, UI_KEY_UP, ';', "up"},		{3, 10, UI_KEY_LEFT, ',', "left"},
		{3, 11, UI_KEY_DOWN, '.', "down"},	{3, 12, UI_KEY_RIGHT, '/', "right"},
		{2, 13, UI_KEY_ENTER, 0, "enter"},	{1, 0, UI_KEY_NONE, 0, "tab"},
	};
#define CHECK(c, what) do { if (!(c)) { printf("FAIL: %s\n", what); fail++; } } while (0)

	for (unsigned i = 0; i < sizeof(v) / sizeof(v[0]); i++) {
		const struct ui_event e = kbd_decode(&m, ev(v[i].row, v[i].col, true));

		CHECK(e.key == v[i].key && e.ch == v[i].ch, v[i].what);
		CHECK(kbd_decode(&m, ev(v[i].row, v[i].col, false)).key == UI_KEY_NONE, "a release is no key");
	}
	/* Shift + / is ?, Fn + / the right arrow */
	CHECK(kbd_decode(&m, ev(2, 1, true)).key == UI_KEY_NONE && m.shift, "shift held");
	CHECK(kbd_decode(&m, ev(3, 12, true)).ch == '?', "shift + / is ?");
	CHECK(kbd_decode(&m, ev(2, 11, true)).ch == ':', "shift + ; is :");
	CHECK(kbd_decode(&m, ev(0, 12, true)).ch == '+', "shift + = is +");
	CHECK(kbd_decode(&m, ev(2, 3, true)).ch == 'S', "shift + s is S");
	CHECK(kbd_decode(&m, ev(0, 13, true)).ch == '\b', "shift + delete still deletes");
	(void)kbd_decode(&m, ev(2, 1, false));
	CHECK(!m.shift, "shift released");
	(void)kbd_decode(&m, ev(2, 0, true));
	CHECK(m.fn && kbd_decode(&m, ev(3, 12, true)).key == UI_KEY_RIGHT, "fn + / is right");
	CHECK(kbd_decode(&m, ev(3, 11, true)).ch == 0, "fn + . is no character");
	/* an empty queue, and codes outside the matrix (GPI events are 97 and up) */
	CHECK(kbd_decode(&m, 0).key == UI_KEY_NONE && kbd_decode(&m, 0x80).key == UI_KEY_NONE, "no event");
	CHECK(kbd_decode(&m, 0x80 | 71).key == UI_KEY_NONE && kbd_decode(&m, 0xFF).key == UI_KEY_NONE, "out of range");

	/* the G0 button: one press each, whatever the contacts do */
	struct btn b = {0};
	int hits = 0;
	static const struct { uint32_t ms; bool down; } edge[] = {
		{1000, true}, {1001, false}, {1002, true}, {1150, false}, {1151, true}, {1152, false}, /* bounces both ways */
		{1400, false}, {1401, true}, {1500, false},	/* the first edge read too late: already up again */
		{1700, true}, {1720, false},			/* a very short press */
	};
	for (unsigned i = 0; i < sizeof(edge) / sizeof(edge[0]); i++) hits += btn_edge(&b, edge[i].ms, edge[i].down);
	CHECK(hits == 3, "three presses of G0");

	printf(fail ? "%d FAILED\n" : "kbd decode ok\n", fail);
	return fail ? 1 : 0;
}
