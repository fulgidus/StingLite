/* The verdict surface (verdict_led.c, scan_verdict.c): the LED colour for a scan result
 * (verdict_led_rgb), the "flagged" rule (scan_cell_flagged) and the LED animation steps
 * (verdict_led_rainbow, verdict_led_plan). Host-side, no ESP-IDF and no radio: verdict_led.c
 * compiles the decisions only (its ESP_PLATFORM block is off on the PC).
 *
 * Build and run (from the repo root, no ESP-IDF and no radio):
 *   cc -std=c11 -O0 -Wall -Wextra -I tests -I apps/cell_scan/main \
 *      tests/verdict_led_test.c apps/cell_scan/main/scan_verdict.c apps/cell_scan/main/verdict_led.c \
 *      -o /tmp/verdict_led_test && /tmp/verdict_led_test
 */
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "scan_verdict.h"
#include "verdict_led.h"

int main(void)
{
	int fail = 0;
	const struct {
		enum scan_cell_verdict v;
		bool any;
		enum verdict_handshake hs;
		uint32_t want;
		const char *what;
	} cases[] = {
		{ SCAN_CELL_CLEAN, false, VERDICT_HS_NONE, 0x000000, "no cells -> off" },
		{ SCAN_CELL_CLEAN, true, VERDICT_HS_NONE, 0x00ff00, "clean scan -> green" },
		{ SCAN_CELL_NOT_READ, true, VERDICT_HS_NONE, 0x404040, "a cell not read, nothing odd -> white" },
		{ SCAN_CELL_HINT, true, VERDICT_HS_NONE, 0xffa000, "a soft hint -> amber" },
		{ SCAN_CELL_LEGACY_ONLY, true, VERDICT_HS_NONE, 0xffa000, "legacy only -> amber" },
		{ SCAN_CELL_DOWNGRADE, true, VERDICT_HS_NONE, 0xff0000, "downgrade -> red" },
		{ SCAN_CELL_REDIRECT, true, VERDICT_HS_NONE, 0xff0000, "redirect -> red" },
		{ SCAN_CELL_IDENTITY_ASKED, true, VERDICT_HS_NONE, 0xff0000, "identity asked -> red" },
		{ SCAN_CELL_CIPHER_STRIPPED, true, VERDICT_HS_NONE, 0xff0000, "cipher stripped -> red" },
		{ SCAN_CELL_CLEAN, false, VERDICT_HS_NONE, 0x000000, "no cells -> off even with a stale verdict" },
		{ SCAN_CELL_CLEAN, true, VERDICT_HS_CLEAN, 0x0000ff, "clean handshake -> blue" },
		{ SCAN_CELL_HINT, true, VERDICT_HS_CLEAN, 0xffa000, "amber outranks the blue pulse" },
		{ SCAN_CELL_DOWNGRADE, true, VERDICT_HS_CLEAN, 0xff0000, "downgrade stays red over blue" },
		{ SCAN_CELL_CLEAN, true, VERDICT_HS_NULL_CIPHER, 0xff0000, "null cipher -> red" },
		{ SCAN_CELL_CLEAN, false, VERDICT_HS_NULL_CIPHER, 0xff0000, "null cipher -> red even with no cells" },
	};
	for (size_t i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
		const uint32_t got = verdict_led_rgb(cases[i].v, cases[i].any, cases[i].hs);
		const bool ok = got == cases[i].want;
		printf("%-44s %06x want %06x -> %s\n", cases[i].what, got, cases[i].want, ok ? "ok" : "FAIL");
		if (!ok) fail++;
	}

	/* null cipher verdict: EEA0 with the algorithm set is the stripped cipher; anything else is not */
	if (!scan_null_cipher(true, 0) || scan_null_cipher(true, 2) || scan_null_cipher(false, 0)) {
		printf("FAIL: scan_null_cipher (eea_set, eea)\n");
		fail++;
	}

	/* connection redirect verdict: geran/utra-fdd/utra-tdd are downgrades, eutra is not */
	if (!scan_redirect_downgrade(2) || !scan_redirect_downgrade(3) || !scan_redirect_downgrade(4) ||
	    scan_redirect_downgrade(1) || scan_redirect_downgrade(0)) {
		printf("FAIL: scan_redirect_downgrade\n");
		fail++;
	}
	if (strcmp(scan_redirect_name(2), "geran") || strcmp(scan_redirect_name(0), "none") ||
	    strcmp(scan_redirect_name(3), "utra-fdd")) {
		printf("FAIL: scan_redirect_name\n");
		fail++;
	}

	/* the detection engine: one verdict per cell, worst finding first */
	const struct scan_signals all_clean = {0};
	if (scan_detect(NULL) != SCAN_CELL_CLEAN || scan_detect(&all_clean) != SCAN_CELL_CLEAN ||
	    strcmp(scan_cell_verdict_name(SCAN_CELL_CLEAN), "clean")) {
		printf("FAIL: an empty signal set is clean\n");
		fail++;
	}
	/* a cell whose SIB1 was not read: nothing found says nothing about it, so not "clean"; a finding still wins */
	if (scan_detect(&(struct scan_signals){ .unread = true }) != SCAN_CELL_NOT_READ ||
	    scan_detect(&(struct scan_signals){ .unread = true, .hint = true }) != SCAN_CELL_HINT ||
	    scan_detect(&(struct scan_signals){ .unread = true, .null_cipher = true }) != SCAN_CELL_CIPHER_STRIPPED) {
		printf("FAIL: an unread cell is not clean\n");
		fail++;
	}
	const struct scan_signals s_hint = { .hint = true };
	const struct scan_signals s_legacy = { .legacy_only = true };
	const struct scan_signals s_down = { .downgrade = true };
	const struct scan_signals s_redir = { .redirect_rat = 2 };	/* geran */
	const struct scan_signals s_imsi = { .imsi_high = true };
	const struct scan_signals s_null = { .null_cipher = true };
	const struct scan_signals s_all = { .hint = true, .legacy_only = true, .downgrade = true,
					    .redirect_rat = 3, .imsi_high = true, .null_cipher = true };
	if (scan_detect(&s_hint) != SCAN_CELL_HINT || scan_detect(&s_legacy) != SCAN_CELL_LEGACY_ONLY ||
	    scan_detect(&s_down) != SCAN_CELL_DOWNGRADE || scan_detect(&s_redir) != SCAN_CELL_REDIRECT ||
	    scan_detect(&s_imsi) != SCAN_CELL_IDENTITY_ASKED ||
	    scan_detect(&s_null) != SCAN_CELL_CIPHER_STRIPPED || scan_detect(&s_all) != SCAN_CELL_CIPHER_STRIPPED) {
		printf("FAIL: scan_detect precedence\n");
		fail++;
	}
	if (scan_detect(&(struct scan_signals){ .redirect_rat = 1 }) != SCAN_CELL_CLEAN) {
		printf("FAIL: a eutra redirect is not a downgrade\n");
		fail++;
	}
	const enum scan_cell_verdict vs[] = { SCAN_CELL_CLEAN, SCAN_CELL_HINT, SCAN_CELL_DOWNGRADE };
	if (scan_detect_worst(vs, 3) != SCAN_CELL_DOWNGRADE || scan_detect_worst(vs, 1) != SCAN_CELL_CLEAN) {
		printf("FAIL: scan_detect_worst\n");
		fail++;
	}
	/* one unread cell among clean ones: the scan is not clean; a finding outranks it */
	const enum scan_cell_verdict vu[] = { SCAN_CELL_CLEAN, SCAN_CELL_NOT_READ, SCAN_CELL_HINT };
	if (scan_detect_worst(vu, 2) != SCAN_CELL_NOT_READ || scan_detect_worst(vu, 3) != SCAN_CELL_HINT) {
		printf("FAIL: scan_detect_worst with an unread cell\n");
		fail++;
	}
	/* the summary's worst: a scan without cells has none, it is not "clean" */
	if (strcmp(scan_worst_name(vu, 0), "none") || strcmp(scan_worst_name(vu, 1), "clean") ||
	    strcmp(scan_worst_name(vu, 2), "not read")) {
		printf("FAIL: scan_worst_name\n");
		fail++;
	}
	const char *want_names[] = { "clean", "not read", "hint", "legacy only", "downgrade", "redirect",
				     "identity asked", "cipher stripped" };
	for (int i = 0; i < SCAN_CELL_VERDICTS; i++)
		if (strcmp(scan_cell_verdict_name((enum scan_cell_verdict)i), want_names[i])) {
			printf("FAIL: verdict name %d\n", i);
			fail++;
		}

	/* the flagged rule: any single non-zero hint flags the cell, a clean cell does not */
	if (scan_cell_flagged(false, 0, 0, false, 0, 0)) {
		printf("FAIL: clean cell flagged\n");
		fail++;
	}
	if (!scan_cell_flagged(true, 0, 0, false, 0, 0) || !scan_cell_flagged(false, SCAN_SIB1_ANOM_BARRED_SI, 0, false, 0, 0) ||
	    !scan_cell_flagged(false, 0, 1, false, 0, 0) || !scan_cell_flagged(false, 0, 0, true, 0, 0) ||
	    !scan_cell_flagged(false, 0, 0, false, 1, 0) || !scan_cell_flagged(false, 0, 0, false, 0, 1)) {
		printf("FAIL: each single hint must flag\n");
		fail++;
	}

	/* two operators on one cell share the network: no hint. A SIB missed on a weak cell: none either. */
	if (scan_cell_flagged(false, SCAN_SIB1_ANOM_MULTI_PLMN, 0, false, 0, 0) ||
	    !scan_cell_flagged(false, SCAN_SIB1_ANOM_MULTI_PLMN | SCAN_SIB1_ANOM_BARRED_SI, 0, false, 0, 0) ||
	    scan_si_unseen_counts(1U << 5, 0, 2.0f) || !scan_si_unseen_counts(1U << 5, 0, 15.0f) ||
	    scan_si_unseen_counts(1U << 5, 1U << 5, 15.0f)) {
		printf("FAIL: shared network or weak cell\n");
		fail++;
	}

	/* startup: a fast rainbow sweep, VERDICT_STEP_STARTUP steps, every step a distinct colour */
	uint32_t seen[VERDICT_STEP_STARTUP];
	for (int i = 0; i < VERDICT_STEP_STARTUP; i++) {
		const struct verdict_step s = verdict_led_rainbow(i);
		if (s.ms != VERDICT_STEP_MS) {
			printf("FAIL: rainbow step %d ms %u\n", i, s.ms);
			fail++;
		}
		if (s.rgb == VERDICT_LED_OFF) {
			printf("FAIL: rainbow step %d is off\n", i);
			fail++;
		}
		for (int j = 0; j < i; j++)
			if (seen[j] == s.rgb) {
				printf("FAIL: rainbow step %d repeats %d\n", i, j);
				fail++;
				break;
			}
		seen[i] = s.rgb;
	}

	/* plan: a clean scan is one steady step; a clean handshake adds the 5 s blue pulse then returns */
	struct verdict_step p[2];
	if (verdict_led_plan(SCAN_CELL_CLEAN, true, VERDICT_HS_NONE, p) != 1 || p[0].rgb != VERDICT_LED_GREEN ||
	    p[0].ms != 0) {
		printf("FAIL: clean scan -> one steady green step\n");
		fail++;
	}
	if (verdict_led_plan(SCAN_CELL_CLEAN, false, VERDICT_HS_NONE, p) != 1 || p[0].rgb != VERDICT_LED_OFF) {
		printf("FAIL: no cells -> one steady off step\n");
		fail++;
	}
	if (verdict_led_plan(SCAN_CELL_CLEAN, true, VERDICT_HS_CLEAN, p) != 2 ||
	    p[0].rgb != VERDICT_LED_BLUE || p[0].ms != VERDICT_STEP_BLUE_SECONDS * 1000 ||
	    p[1].rgb != VERDICT_LED_BLUE || p[1].ms != 0) {
		printf("FAIL: clean handshake -> 5 s blue then back to the verdict\n");
		fail++;
	}
	if (verdict_led_plan(SCAN_CELL_DOWNGRADE, true, VERDICT_HS_CLEAN, p) != 2 ||
	    p[0].rgb != VERDICT_LED_BLUE || p[1].rgb != VERDICT_LED_RED) {
		printf("FAIL: prefers legacy + clean handshake -> blue pulse then red\n");
		fail++;
	}
	if (verdict_led_plan(SCAN_CELL_CLEAN, true, VERDICT_HS_NULL_CIPHER, p) != 1 || p[0].rgb != VERDICT_LED_RED) {
		printf("FAIL: null cipher -> one steady red step\n");
		fail++;
	}

	if (fail) printf("%d FAILED\n", fail);
	else printf("verdict surface ok\n");
	return fail ? 1 : 0;
}
