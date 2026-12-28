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
	struct sib1_sched sched = {0};
	int rc = sib1_cell(buf, n, &si, &sched);
	int fail = 0;

#define CHECK(cond, msg) do { if (!(cond)) { printf("FAIL: %s\n", msg); fail++; } } while (0)
	CHECK(rc == 0, "sib1_cell rc");
	CHECK(si.nplmn == 1, "nplmn");
	CHECK(si.plmn[0].mcc == EXP_MCC, "mcc");
	CHECK(si.plmn[0].mnc == EXP_MNC, "mnc");
	CHECK(si.tac == EXP_TAC, "tac");
	CHECK(sched.si_period_frames == 8, "si_period_frames (rf8)");
	CHECK(sched.si_window_ms == 1, "si_window_ms (ms1)");
	CHECK(si.band == EXP_BAND, "band");
	CHECK(sched.sib_schedule_mask == EXP_MASK, "schedule mask (sibType3 -> bit 3)");
#undef CHECK

	printf("sib1 app golden: rc=%d mcc=%d mnc=%d tac=%u band=%d mask=0x%llx -> %s\n",
	       rc, si.plmn[0].mcc, si.plmn[0].mnc, si.tac, si.band,
	       (unsigned long long)sched.sib_schedule_mask, fail ? "FAIL" : "ok");

	/* Two schedulingInfoList entries: entry 0 rf8 + SIB3, entry 1 rf64 + SIB5 (a real cell's later
	 * window with its own period). Per-entry period and mask. */
	static const char SIB1_TWO_HEX[] = "4048880310e10000000828008081844c0000";
	n = hex_to_bytes(SIB1_TWO_HEX, buf, sizeof(buf));
	rc = sib1_cell(buf, n, &si, &sched);
#define CHECK2(cond, msg) do { if (!(cond)) { printf("FAIL(two): %s\n", msg); fail++; } } while (0)
	CHECK2(rc == 0, "sib1_cell rc");
	CHECK2(sched.n_sched == 2, "n_sched");
	CHECK2(sched.sched_period_frames[0] == 8 && sched.sched_period_frames[1] == 64, "per-entry periods rf8/rf64");
	CHECK2(sched.sched_mask[0] == (1ULL << 3) && sched.sched_mask[1] == (1ULL << 5), "per-entry masks SIB3/SIB5");
	CHECK2(sched.si_window_ms == 10, "si_window_ms (ms10)");
#undef CHECK2
	printf("sib1 two entries: rc=%d n_sched=%u p0=%u p1=%u m0=0x%llx m1=0x%llx -> %s\n", rc, sched.n_sched,
	       sched.sched_period_frames[0], sched.sched_period_frames[1], (unsigned long long)sched.sched_mask[0],
	       (unsigned long long)sched.sched_mask[1], fail ? "FAIL" : "ok");

	/* sib-MappingInfo lists sibType3 and an extension addition (sibType19: ext bit + normally-small
	 * whole number). The unknown SIB is skipped: the SIB1 is still read (PLMN, TAC, band). */
	static const char SIB1_SIB19_HEX[] = "4048880310e100000008280001021c0000";
	n = hex_to_bytes(SIB1_SIB19_HEX, buf, sizeof(buf));
	rc = sib1_cell(buf, n, &si, &sched);
#define CHECK3(cond, msg) do { if (!(cond)) { printf("FAIL(sib19): %s\n", msg); fail++; } } while (0)
	CHECK3(rc == 0, "sib1_cell rc (sib19)");
	CHECK3(si.nplmn == 1 && si.plmn[0].mcc == EXP_MCC && si.plmn[0].mnc == EXP_MNC, "PLMN kept (sib19)");
	CHECK3(si.tac == EXP_TAC && si.band == EXP_BAND, "TAC, band kept (sib19)");
	CHECK3(sched.sib_schedule_mask == EXP_MASK, "mask = sibType3 only (sib19 skipped)");
#undef CHECK3
	printf("sib1 sib19 skipped: rc=%d mcc=%d tac=%u mask=0x%llx -> %s\n", rc, si.plmn[0].mcc, si.tac,
	       (unsigned long long)sched.sib_schedule_mask, fail ? "FAIL" : "ok");
	return fail ? 1 : 0;
}
