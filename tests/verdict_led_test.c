/* The verdict surface (verdict_led.c, scan_verdict.c): the LED colour for a scan result
 * (verdict_led_rgb) and the "flagged" rule (scan_cell_flagged). Host-side, no ESP-IDF and no radio:
 * verdict_led.c compiles the colour decision only (its ESP_PLATFORM block is off on the PC).
 *
 * Build and run (from the repo root, no ESP-IDF and no radio):
 *   cc -std=c11 -O0 -Wall -Wextra -I tests -I apps/cell_scan/main \
 *      tests/verdict_led_test.c apps/cell_scan/main/scan_verdict.c apps/cell_scan/main/verdict_led.c \
 *      -o /tmp/verdict_led_test && /tmp/verdict_led_test
 */
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#include "scan_verdict.h"
#include "verdict_led.h"

int main(void)
{
	int fail = 0;
	const struct {
		bool any, flag, pref;
		uint32_t want;
		const char *what;
	} cases[] = {
		{ false, false, false, 0x000000, "no cells -> off" },
		{ true, false, false, 0x00ff00, "clean scan -> green" },
		{ true, true, false, 0xffa000, "a soft hint -> amber" },
		{ true, true, true, 0xff0000, "prefers legacy beats the hint -> red" },
		{ true, false, true, 0xff0000, "prefers legacy -> red" },
		{ false, true, true, 0x000000, "no cells -> off even with a stale flag" },
	};
	for (size_t i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
		const uint32_t got = verdict_led_rgb(cases[i].any, cases[i].flag, cases[i].pref);
		const bool ok = got == cases[i].want;
		printf("%-44s %06x want %06x -> %s\n", cases[i].what, got, cases[i].want, ok ? "ok" : "FAIL");
		if (!ok) fail++;
	}

	/* the flagged rule: any single non-zero hint flags the cell, a clean cell does not */
	if (scan_cell_flagged(false, 0, 0, false, 0, 0)) {
		printf("FAIL: clean cell flagged\n");
		fail++;
	}
	if (!scan_cell_flagged(true, 0, 0, false, 0, 0) || !scan_cell_flagged(false, 1, 0, false, 0, 0) ||
	    !scan_cell_flagged(false, 0, 1, false, 0, 0) || !scan_cell_flagged(false, 0, 0, true, 0, 0) ||
	    !scan_cell_flagged(false, 0, 0, false, 1, 0) || !scan_cell_flagged(false, 0, 0, false, 0, 1)) {
		printf("FAIL: each single hint must flag\n");
		fail++;
	}

	if (fail) printf("%d FAILED\n", fail);
	else printf("verdict surface ok\n");
	return fail ? 1 : 0;
}
