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
	if (fail) printf("%d FAILED\n", fail);
	else printf("all %zu verdicts ok\n", sizeof(vecs) / sizeof(vecs[0]));
	return fail ? 1 : 0;
}
