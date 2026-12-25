/* SI schedule consistency (scan_verdict.c, scan_si_schedule_anomalies) and the announced-but-unseen
 * rule (scan_si_unseen), on golden SIB1 vectors.
 *
 * Payloads are EUTRA-RRC SystemInformationBlockType1 (TS 36.331, 3GPP V8.12.0) encoded with asn1tools
 * from tests/vectors/rrc_8_6_0.asn, with the 2-bit BCCH-DL-SCH wrapper (c1, SIB1):
 *   - five SI messages rf8, si-WindowLength ms20 : message 4 starts at x=80 and spills to 100 > 80 -> OVERFLOW
 *   - four SI messages rf8, si-WindowLength ms20 : the last ends at 80 == period -> no anomaly
 *   - two SI messages rf8, si-WindowLength ms10  : well inside the period -> no anomaly
 *
 * Build and run (from the repo root, no ESP-IDF and no radio):
 *   cc -std=c11 -O0 -Wall -Wextra -I tests -I apps/cell_scan/main \
 *      tests/si_schedule_test.c apps/cell_scan/main/sib1.c \
 *      apps/cell_scan/main/scan_verdict.c -o /tmp/si_schedule_test && /tmp/si_schedule_test
 */
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#include "scan.h"
#include "scan_verdict.h"

struct vec {
	const char *what;
	const char *hex;
	unsigned exp_n_sched;
	unsigned exp_window_ms;
	bool overflow;
};

static const struct vec VECS[] = {
	{ "five SI, w=20", "4048880310e100000008280200800400200100082800", 5, 20, true },
	{ "four SI, w=20", "4048880310e1000000082801808004002001050000", 4, 20, false },
	{ "two SI, w=10",  "4048880310e10000000828008080044c0000",      2, 10, false },
};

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
	int fail = 0;
	for (size_t i = 0; i < sizeof(VECS) / sizeof(VECS[0]); i++) {
		const struct vec *v = &VECS[i];
		uint8_t buf[128];
		int n = hex_to_bytes(v->hex, buf, sizeof(buf));
		struct sib1_info si;
		struct sib1_sched sched = {0};
		int rc = sib1_cell(buf, n, &si, &sched);
		unsigned got = scan_si_schedule_anomalies(sched.n_sched, sched.si_window_ms, sched.sched_period_frames);
		bool ov = (got & SCAN_SI_ANOM_WINDOW_OVERFLOW) != 0;
		bool ok = rc == 0 && sched.n_sched == v->exp_n_sched && sched.si_window_ms == v->exp_window_ms &&
			  ov == v->overflow;
		printf("%-16s rc=%d n_sched=%u window=%u overflow=%d (want %d) -> %s\n",
		       v->what, rc, sched.n_sched, sched.si_window_ms, (int)ov, (int)v->overflow, ok ? "ok" : "FAIL");
		if (!ok) fail++;
	}

	/* the rule itself: message i's window [i*w, i*w+w) must fit in its period (frames*10 subframes) */
	const unsigned p8[5] = { 8, 8, 8, 8, 8 };	/* 80 ms each */
	if (scan_si_schedule_anomalies(3, 20, p8) != 0 ||
	    scan_si_schedule_anomalies(4, 20, p8) != 0 ||	/* last ends at 80 == period */
	    scan_si_schedule_anomalies(5, 20, p8) == 0 ||	/* i=4 spills to 100 */
	    scan_si_schedule_anomalies(2, 40, (const unsigned[]){ 8, 8 }) != 0 ||	/* 40+40 == 80 */
	    scan_si_schedule_anomalies(2, 40, (const unsigned[]){ 8, 16 }) != 0 ||
	    scan_si_schedule_anomalies(3, 40, (const unsigned[]){ 8, 8, 8 }) == 0 ||	/* i=2: 80+40 > 80 */
	    scan_si_schedule_anomalies(2, 0, p8) != 0 || scan_si_schedule_anomalies(2, 20, NULL) != 0) {
		printf("FAIL: scan_si_schedule_anomalies on boundary values\n");
		fail++;
	}

	/* announced-but-unseen: only the SIBs we decode (3, 5, 6, 7) count */
	const uint64_t b3 = 1ULL << 3, b5 = 1ULL << 5, b6 = 1ULL << 6, b7 = 1ULL << 7, b4 = 1ULL << 4;
	if (scan_si_unseen(b3 | b5, b3 | b5) != 0 ||
	    scan_si_unseen(b3 | b5, b3) != b5 ||
	    scan_si_unseen(b3 | b4, b3) != 0 ||		/* SIB4 is not ours: never flagged */
	    scan_si_unseen(b6 | b7, 0) != (b6 | b7) ||
	    scan_si_unseen(0, 0) != 0) {
		printf("FAIL: scan_si_unseen boundary values\n");
		fail++;
	}

	if (fail) printf("%d FAILED\n", fail);
	else printf("si schedule ok\n");
	return fail ? 1 : 0;
}
