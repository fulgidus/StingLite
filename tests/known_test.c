/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The known cells' list (known.c) and the clock it is dated by (wall_clock.c). */
#include <stdio.h>
#include <string.h>

#include "known.h"
#include "wall_clock.h"

extern int64_t wall_clock_test_now;
static int fail;
#define CHECK(x) do { if (!(x)) { printf("FAIL line %d: %s\n", __LINE__, #x); fail++; } } while (0)

static void scan(struct known *k, int32_t khz, int pci, int64_t now)
{
	known_begin(k, true);
	for (int i = 0; i < k->n; i++) known_visited(k, k->e[i].khz, true);
	if (pci >= 0) known_heard(k, khz, pci, now, true);
	known_end(k);
}

int main(void)
{
	static struct known k, r;
	char line[KNOWN_LINE], text[KNOWN_TEXT];
	const int64_t t0 = wall_clock_utc(2026, 12, 25, 10, 22, 0);

	CHECK(t0 == 1798194120);
	wall_clock_text(t0, line);
	CHECK(!strcmp(line, "2026-12-25 10:22:00"));
	for (int64_t t = 0; t < 4000000000LL; t += 86400 * 13 + 3661) {
		int y, m, d, h, mi, s;
		wall_clock_text(t, line);
		CHECK(sscanf(line, "%d-%d-%d %d:%d:%d", &y, &m, &d, &h, &mi, &s) == 6 && wall_clock_utc(y, m, d, h, mi, s) == t);
	}
	CHECK(wall_clock_utc(2027, 2, 29, 0, 0, 0) == -1 && wall_clock_utc(2028, 2, 29, 0, 0, 0) > 0);

	/* settime's words */
	CHECK(wall_clock_words((char *[]){"1798194120"}, 1) == t0);
	CHECK(wall_clock_words((char *[]){"2026-12-25", "10:22"}, 2) == t0);
	CHECK(wall_clock_words((char *[]){"2026-12-25", "11:22:00", "+1"}, 3) == t0);
	CHECK(wall_clock_words((char *[]){"2026-12-25", "04:52", "-5.5"}, 3) == t0);
	CHECK(wall_clock_words((char *[]){"2026-12-25", "10:22x"}, 2) == -1 && wall_clock_words((char *[]){"2026-13-25", "10:22"}, 2) == -1);
	CHECK(wall_clock_words((char *[]){"yesterday"}, 1) == -1 && wall_clock_words((char *[]){"12"}, 1) == -1);
	CHECK(wall_clock_words((char *[]){"2026-12-25", "10:22", "x"}, 3) == -1 && wall_clock_words(NULL, 0) == -1);

	/* one cell sets the clock but is not trusted; a second carrier that agrees makes it sure; the console wins */
	CHECK(wall_clock() == 0 && wall_clock_from() == WALL_CLOCK_NONE);
	CHECK(!wall_clock_cell(100, 2680000) && wall_clock() == 0); /* 1970 */
	CHECK(wall_clock_cell(t0, 2680000) && wall_clock() == t0 && wall_clock_from() == WALL_CLOCK_CELL && wall_clock_sure() == 0);
	CHECK(!wall_clock_cell(t0 + 5, 2680000) && wall_clock_sure() == 0); /* the same carrier says nothing new */
	CHECK(!wall_clock_cell(t0 + 90000, 1850000) && wall_clock_sure() == 0 && wall_clock() == t0);
	CHECK(!wall_clock_cell(t0 + 5, 1850000) && wall_clock_sure() == t0);
	wall_clock_set(t0 + 1000);
	CHECK(wall_clock_from() == WALL_CLOCK_USB && wall_clock_sure() == t0 + 1000);
	CHECK(!wall_clock_cell(t0 + 900000, 2680000) && wall_clock() == t0 + 1000);
	wall_clock_set(5);
	CHECK(wall_clock() == t0 + 1000);

	/* the list */
	known_heard(&k, 2680000, 60, t0, true);
	CHECK(k.n == 1 && k.changed && k.e[0].seen == (uint32_t)t0);
	CHECK(!known_add(&k, 1000000, 1));
	(void)known_add(&k, 2635000, -1);
	(void)known_add(&k, 2680000, -1); /* already there with its number */
	CHECK(k.n == 2 && k.e[0].khz == 2635000 && k.e[0].pci == -1);
	known_heard(&k, 2635000, 164, 0, true); /* the neighbour's number */
	CHECK(k.n == 2 && k.e[0].pci == 164 && !k.e[0].seen);
	known_heard(&k, 2680100, 60, t0 + 60, true); /* a raster point off: the same cell */
	CHECK(k.n == 2 && k.e[1].khz == 2680100 && k.e[1].seen == (uint32_t)t0 + 60);

	/* its file and its flash text */
	memset(&r, 0, sizeof(r));
	k.e[0].missed = 3;
	CHECK(known_read_line(&r, known_head) == -1 && known_read_line(&r, "\n") == -1 && known_read_line(&r, "2680.0,9") == -1);
	for (int i = 0; i < k.n; i++) {
		known_line(&k.e[i], line);
		CHECK(known_read_line(&r, line) == 0);
	}
	CHECK(r.n == 2 && r.e[0].khz == 2635000 && r.e[0].pci == 164 && r.e[0].missed == 3 && !r.e[0].seen && r.e[1].seen == k.e[1].seen);
	known_text(&k, text);
	CHECK(!strcmp(text, "26350/164/3,26801/60/0"));
	known_read_text(&r, text); /* adds nothing, spoils nothing */
	CHECK(r.n == 2 && r.e[1].seen == k.e[1].seen);
	memset(&r, 0, sizeof(r));
	known_read_text(&r, "26800,26350,garbage,1");
	CHECK(r.n == 2 && r.e[0].khz == 2680000 && r.e[0].pci == -1 && r.e[1].khz == 2635000);

	/* misses: only where the scan listened and got captures; a cell heard starts again from 0 */
	memset(&k, 0, sizeof(k));
	known_heard(&k, 2680000, 60, 0, true);
	known_heard(&k, 1850000, 7, 0, true);
	known_begin(&k, true);
	known_visited(&k, 2680000, true);
	known_visited(&k, 1850000, false);
	known_end(&k);
	CHECK(k.e[1].missed == 1 && k.e[0].missed == 0);
	scan(&k, 2680000, 60, 0);
	CHECK(k.e[1].missed == 0 && k.e[0].missed == 1);
	for (int i = 0; i < 8; i++) scan(&k, 2680000, 60, 0);
	CHECK(known_prune(&k, 0, 7, 10) == 0);
	scan(&k, 2680000, 60, 0);
	CHECK(known_prune(&k, 0, 7, 10) == 1 && k.n == 1 && k.e[0].pci == 60);
	known_begin(&k, false); /* a monitor's next pass: what was heard stays heard */
	CHECK(k.e[0].flags == (KNOWN_COVERED | KNOWN_HEARD));

	/* a date that can be trusted decides alone, one that cannot decides nothing */
	memset(&k, 0, sizeof(k));
	known_heard(&k, 2680000, 60, t0, true);
	k.e[0].missed = 30;
	CHECK(known_prune(&k, t0 + 6 * 86400, 7, 10) == 0);
	k.e[0].missed = 2;
	CHECK(known_prune(&k, 0, 7, 10) == 0);
	CHECK(known_prune(&k, t0 + 8 * 86400, 0, 10) == 0);
	CHECK(known_prune(&k, t0 - 90 * 86400, 7, 10) == 0); /* heard in the future: the misses count */
	CHECK(known_prune(&k, t0 + 8 * 86400, 7, 10) == 1 && k.n == 0);

	/* a date from one cell alone, right or wrong, never forgets it, also after a restart: its misses do */
	known_heard(&k, 2680000, 60, t0 - 300 * 86400, false);
	known_line(&k.e[0], line);
	CHECK(strchr(line, '?'));
	memset(&k, 0, sizeof(k));
	CHECK(known_read_line(&k, line) == 0 && known_prune(&k, t0, 7, 10) == 0);
	known_heard(&k, 2680000, 60, t0, true);
	CHECK(!(k.e[0].flags & KNOWN_DOUBT) && known_prune(&k, t0 + 8 * 86400, 7, 10) == 1);

	/* new or not, for the coin: by PCI, near its frequency; a neighbour's frequency is no cell yet */
	memset(&k, 0, sizeof(k));
	known_add(&k, 2650000, -1);
	known_heard(&k, 2680000, 60, 0, false);
	known_heard(&k, 2680000, 164, 0, false);
	CHECK(known_cell(&k, 2680000, 60) && known_cell(&k, 2680100, 164) && !known_cell(&k, 2635000, 60) && !known_cell(&k, 2650000, 7));

	/* full: the one missed most makes room */
	for (int i = 0; i < KNOWN_MAX; i++) known_heard(&k, 2620000 + i * 1000, i, t0 + i, true);
	k.e[5].missed = 1;
	const int gone = k.e[5].pci;
	known_heard(&k, 1850000, 400, t0, true);
	bool still = false;
	for (int i = 0; i < k.n; i++) still |= k.e[i].pci == gone;
	CHECK(k.n == KNOWN_MAX && k.e[0].pci == 400 && !still);
	for (int i = 0; i < k.n; i++) k.e[i].missed = 255, k.e[i].pci = (int16_t)(100 + i);
	known_text(&k, text);
	memset(&r, 0, sizeof(r));
	known_read_text(&r, text);
	CHECK(r.n == KNOWN_MAX && r.e[KNOWN_MAX - 1].missed == 255 && r.e[KNOWN_MAX - 1].pci == 100 + KNOWN_MAX - 1);

	if (!fail) printf("known cells and clock ok\n");
	return fail != 0;
}
