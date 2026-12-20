/* Golden vector for the cell_scan SIB1 parser (apps/cell_scan/main/sib1.c, sib1_cell()).
 *
 * Same payload as tests/sib1_golden_test.c (SIB1 SystemInformation, 2-bit BCCH-DL-SCH wrapper), checks the
 * app's own copy of the parser. Asserts the schedule mask now carries the SIB numbers (sibType3 -> 1<<3).
 *
 * Build/run (host, no ESP-IDF):
 *   gcc -std=c11 -I apps/cell_scan/main tests/sib1_app_golden_test.c apps/cell_scan/main/sib1.c -o /tmp/sib1_app
 *   /tmp/sib1_app
 */
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#include "scan.h"

static const char SIB1_HEX[] = "4048880310e100000008280000800000";
#define EXP_MCC 222
#define EXP_MNC 1
#define EXP_TAC 4321
#define EXP_BAND 1
#define EXP_MASK (1ULL << 3)	/* sib-MappingInfo lists sibType3 */

static int hex_to_bytes(const char *hex, uint8_t *out, size_t cap)
{
	size_t n = 0;
	while (hex[0] && hex[1] && n < cap) {
		unsigned v;
		if (sscanf(hex, "%2x", &v) != 1) return -1;
		out[n++] = (uint8_t)v;
		hex += 2;
	}
	return (int)n;
}

int main(void)
{
	uint8_t buf[128];
	int n = hex_to_bytes(SIB1_HEX, buf, sizeof(buf));
	struct sib1_info si;
	int rc = sib1_cell(buf, n, &si);
	int fail = 0;

#define CHECK(cond, msg) do { if (!(cond)) { printf("FAIL: %s\n", msg); fail++; } } while (0)
	CHECK(rc == 0, "sib1_cell rc");
	CHECK(si.nplmn == 1, "nplmn");
	CHECK(si.plmn[0].mcc == EXP_MCC, "mcc");
	CHECK(si.plmn[0].mnc == EXP_MNC, "mnc");
	CHECK(si.tac == EXP_TAC, "tac");
	CHECK(si.si_period_frames == 8, "si_period_frames (rf8)");
	CHECK(si.si_window_ms == 1, "si_window_ms (ms1)");
	CHECK(si.band == EXP_BAND, "band");
	CHECK(si.sib_schedule_mask == EXP_MASK, "schedule mask (sibType3 -> bit 3)");
	CHECK(si.n_sched == 1, "n_sched (one schedulingInfoList entry)");
#undef CHECK

	printf("sib1 app golden: rc=%d mcc=%d mnc=%d tac=%u band=%d mask=0x%llx -> %s\n",
	       rc, si.plmn[0].mcc, si.plmn[0].mnc, si.tac, si.band,
	       (unsigned long long)si.sib_schedule_mask, fail ? "FAIL" : "ok");
	return fail ? 1 : 0;
}
