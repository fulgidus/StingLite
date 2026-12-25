/* scan_mib_accept(): which MIB shapes the scanner can read details (SIB1, PLMN, priorities) for, and
 * the reason it prints for the others. The decision is host-buildable (scan_verdict.c) so every
 * out-of-reach cell is *named* with its reason instead of looking like "no SIB1 (weak?)":
 *   - 4-port (or 1-port) cells                     -> "details: 2-port cells only for now"
 *   - 1.4 / 3 / 5 / 15 / 20 MHz (nprb 6/15/25/75/100) -> "details: 10 MHz cells only for now"
 *   - extended CP                                     -> "extended CP: not supported"
 *   - TDD                                             -> "TDD: not supported"
 *   - no MIB at all                                   -> "no MIB (weak?)"
 *
 * Build and run (from the repo root, no ESP-IDF and no radio):
 *   cc -std=c11 -O0 -Wall -Wextra -I tests -I apps/cell_scan/main \
 *      tests/mib_accept_test.c apps/cell_scan/main/scan_verdict.c -o /tmp/mib_accept_test \
 *      && /tmp/mib_accept_test
 */
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "scan_verdict.h"

int main(void)
{
	int fail = 0;
	const struct {
		int nprb, ports;
		enum cs_layout layout;
		enum scan_details_reason want;
		const char *text;
		const char *what;
	} cases[] = {
		{ 50, 2, CS_FDD_NORMAL, SCAN_DETAILS_OK, "no SIB1 (weak?)", "10 MHz 2 ports normal CP" },
		{ 50, 4, CS_FDD_NORMAL, SCAN_DETAILS_OK, "no SIB1 (weak?)", "10 MHz 4 ports (upstream reads 4-port)" },
		{ 50, 1, CS_FDD_NORMAL, SCAN_DETAILS_PORTS, "details: 2- and 4-port cells only for now", "1 port" },
		{ 6, 2, CS_FDD_NORMAL, SCAN_DETAILS_WIDTH, "details: 10, 15 and 20 MHz cells only for now", "1.4 MHz" },
		{ 15, 2, CS_FDD_NORMAL, SCAN_DETAILS_WIDTH, "details: 10, 15 and 20 MHz cells only for now", "3 MHz" },
		{ 25, 2, CS_FDD_NORMAL, SCAN_DETAILS_WIDTH, "details: 10, 15 and 20 MHz cells only for now", "5 MHz" },
		{ 75, 2, CS_FDD_NORMAL, SCAN_DETAILS_OK, "no SIB1 (weak?)", "15 MHz (upstream reads it)" },
		{ 100, 2, CS_FDD_NORMAL, SCAN_DETAILS_OK, "no SIB1 (weak?)", "20 MHz (upstream reads it)" },
		{ 50, 2, CS_FDD_EXT, SCAN_DETAILS_EXT_CP, "extended CP: not supported", "extended CP" },
		{ 50, 2, CS_TDD_NORMAL, SCAN_DETAILS_TDD, "TDD: not supported", "TDD normal CP" },
		{ 50, 2, CS_TDD_EXT, SCAN_DETAILS_TDD, "TDD: not supported", "TDD extended CP" },
		{ 0, 2, CS_FDD_NORMAL, SCAN_DETAILS_NO_MIB, "no MIB (weak?)", "no MIB" },
		{ 4, 2, CS_FDD_EXT, SCAN_DETAILS_EXT_CP, "extended CP: not supported", "layout outranks width" },
		{ 4, 4, CS_FDD_NORMAL, SCAN_DETAILS_WIDTH, "details: 10, 15 and 20 MHz cells only for now",
		  "width outranks ports" },
	};

	for (size_t i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
		const enum scan_details_reason got = scan_mib_accept(cases[i].nprb, cases[i].ports, cases[i].layout);
		if (got != cases[i].want) {
			printf("FAIL: %s: reason %d, want %d\n", cases[i].what, got, cases[i].want);
			fail++;
		}
		const char *txt = scan_details_text(cases[i].want);
		if (strcmp(txt, cases[i].text) != 0) {
			printf("FAIL: %s: text \"%s\", want \"%s\"\n", cases[i].what, txt, cases[i].text);
			fail++;
		}
	}

	if (scan_mib_ok(50, 2, CS_FDD_NORMAL) != true || scan_mib_ok(50, 4, CS_FDD_NORMAL) != true ||
	    scan_mib_ok(100, 2, CS_FDD_NORMAL) != true || scan_mib_ok(1, 1, CS_FDD_NORMAL) != false) {
		printf("FAIL: scan_mib_ok\n");
		fail++;
	}

	if (fail) printf("%d FAILED\n", fail);
	else printf("mib accept ok\n");
	return fail ? 1 : 0;
}
