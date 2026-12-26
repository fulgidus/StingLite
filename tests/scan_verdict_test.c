/* Verdict table for the 2G-downgrade check (scan_verdict.c), host-side: no radio, no ESP-IDF.
 *
 * Build and run (from the repo root):
 *   cc -std=c11 -O0 -Wall -Wextra -I tests -I apps/cell_scan/main tests/scan_verdict_test.c \
 *      apps/cell_scan/main/scan_verdict.c -o /tmp/scan_verdict_test && /tmp/scan_verdict_test
 */
#include <stdbool.h>
#include <stdio.h>

#include "scan_verdict.h"

struct vec {
	const char *what;
	bool lte_set;
	unsigned lte;
	bool leg_set;
	unsigned leg;
	enum scan_downgrade want;
};

int main(void)
{
	static const struct vec vecs[] = {
		{ "no priorities", false, 0, false, 0, SCAN_DOWNGRADE_NONE },
		{ "lte only", true, 5, false, 0, SCAN_DOWNGRADE_NONE },
		{ "legacy only", false, 0, true, 7, SCAN_DOWNGRADE_LEGACY_ONLY },
		{ "lte 7, legacy 5", true, 7, true, 5, SCAN_DOWNGRADE_NONE },
		{ "lte 5, legacy 7", true, 5, true, 7, SCAN_DOWNGRADE_PREFERS_LEGACY },
		{ "equal (5, 5)", true, 5, true, 5, SCAN_DOWNGRADE_NONE },
		{ "legacy 0 (valid, not preferred)", true, 5, true, 0, SCAN_DOWNGRADE_NONE },
		{ "lte 0, legacy 1", true, 0, true, 1, SCAN_DOWNGRADE_PREFERS_LEGACY },
		{ "lte 7, legacy 7", true, 7, true, 7, SCAN_DOWNGRADE_NONE },
	};
	int fail = 0;
	for (size_t i = 0; i < sizeof(vecs) / sizeof(vecs[0]); i++) {
		const struct vec *v = &vecs[i];
		const enum scan_downgrade got =
			scan_downgrade_verdict(v->lte_set, v->lte, v->leg_set, v->leg);
		const bool ok = got == v->want;
		printf("%-38s %s (%s)\n", v->what, ok ? "ok  " : "FAIL", scan_downgrade_name(got));
		if (!ok) fail++;
	}
	static const struct { unsigned earfcn; int32_t khz; } f[] = { /* 36.101 5.7.3: the first and last of a band */
		{300, 2140000}, {600, 1930000}, {1575, 1842500}, {2749, 0}, {2750, 2620000}, {3350, 2680000}, {3449, 2689900},
		{3450, 0}, {6300, 0}, {8040, 1930000}, {9770, 2350000}, {65535, 0},
	};
	for (size_t i = 0; i < sizeof(f) / sizeof(f[0]); i++) {
		const bool ok = scan_khz_of_earfcn(f[i].earfcn) == f[i].khz && (!f[i].khz || f[i].earfcn == 8040 || scan_earfcn_of_khz(f[i].khz) == (int32_t)f[i].earfcn);
		printf("EARFCN %-31u %s\n", f[i].earfcn, ok ? "ok" : "FAIL");
		fail += !ok;
	}
	if (scan_earfcn_of_khz(2600000) != -1 || scan_earfcn_of_khz(2110000) != 0) fail++, printf("FAIL: channel\n");
	if (fail) printf("%d FAILED\n", fail);
	else printf("all %zu verdicts ok\n", sizeof(vecs) / sizeof(vecs[0]));
	return fail ? 1 : 0;
}
