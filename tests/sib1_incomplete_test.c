/* Incomplete-SIB1 detection (scan_verdict.c, scan_sib1_incomplete) on two SIB1 golden vectors.
 *
 * The two payloads are EUTRA-RRC SystemInformationBlockType1 (TS 36.331, 3GPP V8.12.0) encoded with
 * asn1tools from tests/vectors/rrc_8_6_0.asn, with the 2-bit BCCH-DL-SCH wrapper (c1, SIB1):
 *   - "one SI message": schedulingInfoList = [sibType3]            -> 1 entry -> incomplete (flagged)
 *   - "two SI messages": schedulingInfoList = [sibType3, sibType5] -> 2 entries -> not flagged
 * The rule is Rayhunter's incomplete_sib: fewer than two scheduling entries is an informational hint.
 *
 * Build and run (from the repo root, no ESP-IDF and no radio):
 *   cc -std=c11 -O0 -Wall -Wextra -I tests -I apps/cell_scan/main \
 *      tests/sib1_incomplete_test.c apps/cell_scan/main/sib1.c \
 *      apps/cell_scan/main/scan_verdict.c -o /tmp/sib1_incomplete_test && /tmp/sib1_incomplete_test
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
	unsigned exp_mask;
	bool incomplete;
};

static const struct vec VECS[] = {
	{ "one SI message",  "4048880310e100000008280000800000", 1, (1ULL << 3), true },
	{ "two SI messages", "4048880310e1000000082800808084400000", 2, (1ULL << 3) | (1ULL << 5), false },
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
		bool got = scan_sib1_incomplete(sched.n_sched);
		bool ok = rc == 0 && sched.n_sched == v->exp_n_sched && sched.sib_schedule_mask == v->exp_mask &&
			  got == v->incomplete;
		printf("%-18s rc=%d n_sched=%u mask=0x%llx incomplete=%d (want %d) -> %s\n",
		       v->what, rc, sched.n_sched, (unsigned long long)sched.sib_schedule_mask,
		       (int)got, (int)v->incomplete, ok ? "ok" : "FAIL");
		if (!ok) fail++;
	}
	/* the rule itself, independent of the parser */
	if (!scan_sib1_incomplete(0) || !scan_sib1_incomplete(1) || scan_sib1_incomplete(2) ||
	    scan_sib1_incomplete(32)) {
		printf("FAIL: scan_sib1_incomplete on boundary values\n");
		fail++;
	}
	if (fail) printf("%d FAILED\n", fail);
	else printf("incomplete-sib1 ok\n");
	return fail ? 1 : 0;
}
