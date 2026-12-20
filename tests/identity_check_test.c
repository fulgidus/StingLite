/* Cell identity checks (scan_verdict.c): band table (scan_band_of_khz) and
 * scan_cell_identity_anomalies(), host-side, no ESP-IDF and no radio.
 *
 * Band edges are the scanner's own FDD table (1840-2780 MHz, the S3 reaches): band 3 1805-1880,
 * band 2 1930-1990, band 25 1930-1995, band 70 1995-2020, band 1 2110-2170, band 4 2110-2155,
 * band 66 2110-2200, band 23 2180-2200, band 30 2350-2360, band 7 2620-2690 (MHz x 10 in the table).
 * The band mismatch uses the golden SIB1 (freqBandIndicator 1): at 2140 MHz it matches, at 2655
 * (band 7) it does not.
 *
 * Build and run (from the repo root, no ESP-IDF and no radio):
 *   cc -std=c11 -O0 -Wall -Wextra -I tests -I apps/cell_scan/main \
 *      tests/identity_check_test.c apps/cell_scan/main/scan_verdict.c -o /tmp/identity_check_test \
 *      && /tmp/identity_check_test
 */
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#include "scan_verdict.h"

struct band_vec {
	int32_t khz;
	int want;
	const char *what;
};

static const struct band_vec BANDS[] = {
	{ 2140000, 1, "2140 MHz -> band 1" },
	{ 2110000, 1, "2110 (start of band 1/4/66: 1 wins)" },
	{ 2170000, 1, "2170 (end of band 1)" },
	{ 2170100, 66, "2170.1 -> band 66 (still inside 2110-2200)" },
	{ 1805000, 3, "1805 (start of band 3)" },
	{ 1880000, 3, "1880 (end of band 3)" },
	{ 1840000, 3, "1840 (band 3)" },
	{ 1930000, 2, "1930 (band 2 before band 25)" },
	{ 1990000, 2, "1990 (band 2)" },
	{ 1990100, 25, "1990.1 -> band 25 (inside 1995)" },
	{ 1995000, 25, "1995 (top of band 25)" },
	{ 1995100, 70, "1995.1 -> band 70" },
	{ 2020000, 70, "2020 (band 70)" },
	{ 2350000, 30, "2350 (band 30)" },
	{ 2655000, 7, "2655 (band 7)" },
	{ 2690000, 7, "2690 (band 7)" },
	{ 2690100, 0, "2690.1: no band" },
	{ 700000, 0, "700 MHz: no band" },
	{ 0, 0, "0: no band" },
};

int main(void)
{
	int fail = 0;
	for (size_t i = 0; i < sizeof(BANDS) / sizeof(BANDS[0]); i++) {
		const struct band_vec *b = &BANDS[i];
		const int got = scan_band_of_khz(b->khz);
		const bool ok = got == b->want;
		printf("%-50s got %d want %d -> %s\n", b->what, got, b->want, ok ? "ok" : "FAIL");
		if (!ok) fail++;
	}

	/* identity anomalies on the golden SIB1 band (freqBandIndicator 1) */
	if (scan_cell_identity_anomalies(2140000, 1, 37) != SCAN_ID_ANOM_NONE) {
		printf("FAIL: 2140 MHz, band 1, pci 37 -> no anomaly\n");
		fail++;
	}
	if (scan_cell_identity_anomalies(2655000, 1, 37) != SCAN_ID_ANOM_BAND) {
		printf("FAIL: 2655 MHz (band 7) with SIB1 band 1 -> BAND\n");
		fail++;
	}
	if (scan_cell_identity_anomalies(2140000, 0, 37) != SCAN_ID_ANOM_NONE) {
		printf("FAIL: SIB1 band 0 (unknown) -> nothing to compare\n");
		fail++;
	}
	if (scan_cell_identity_anomalies(700000, 1, 37) != SCAN_ID_ANOM_NONE) {
		printf("FAIL: unlisted kHz (band 0) -> nothing to compare\n");
		fail++;
	}
	if (scan_cell_identity_anomalies(2140000, 1, 504) != SCAN_ID_ANOM_PCI ||
	    scan_cell_identity_anomalies(2140000, 1, 503) != SCAN_ID_ANOM_NONE ||
	    scan_cell_identity_anomalies(2140000, 1, -1) != SCAN_ID_ANOM_PCI) {
		printf("FAIL: PCI range 0..503\n");
		fail++;
	}
	if (scan_cell_identity_anomalies(2655000, 1, 504) != (SCAN_ID_ANOM_BAND | SCAN_ID_ANOM_PCI)) {
		printf("FAIL: both flags together\n");
		fail++;
	}

	if (fail) printf("%d FAILED\n", fail);
	else printf("identity checks ok\n");
	return fail ? 1 : 0;
}
