/* The weak-cell MIB combining rule (scan_verdict.c, scan_mib_combine), host-side, no ESP-IDF and no
 * radio: at least two frames must agree on the cell identity (nprb, ports, phich_res, phich_ext) for
 * a weak cell to be accepted; the SFN differs per frame and is taken from the agreeing attempt.
 *
 * Build and run (from the repo root, no ESP-IDF and no radio):
 *   cc -std=c11 -O0 -Wall -Wextra -I tests -I apps/cell_scan/main \
 *      tests/mib_combine_test.c apps/cell_scan/main/scan_verdict.c -o /tmp/mib_combine_test \
 *      && /tmp/mib_combine_test
 */
#include <stdbool.h>
#include <stdio.h>
#include <string.h>

#include "scan_verdict.h"

static struct scan_mib_vote vote(int nprb, int ports, int phich_res, int phich_ext, int sfn)
{
	struct scan_mib_vote v = { nprb, ports, phich_res, phich_ext, sfn };
	return v;
}

int main(void)
{
	int fail = 0;
	struct scan_mib_vote out;

	/* two frames agree -> accepted, the SFN comes from the second (agreeing) frame */
	struct scan_mib_vote v1[2] = { vote(50, 2, 1, 0, 100), vote(50, 2, 1, 0, 101) };
	if (!scan_mib_combine(v1, 2, 2, &out) || out.nprb != 50 || out.ports != 2 || out.sfn != 101) {
		printf("FAIL: two agreeing frames -> accepted with the latest SFN\n");
		fail++;
	}

	/* one valid frame only -> never accepted ("a single attempt is never enough") */
	struct scan_mib_vote v2[1] = { vote(50, 2, 1, 0, 100) };
	if (scan_mib_combine(v2, 1, 2, &out)) {
		printf("FAIL: a single frame must not confirm a weak cell\n");
		fail++;
	}

	/* two different identities -> no majority -> rejected */
	struct scan_mib_vote v3[2] = { vote(50, 2, 1, 0, 100), vote(25, 2, 1, 0, 101) };
	if (scan_mib_combine(v3, 2, 2, &out)) {
		printf("FAIL: disagreeing frames -> rejected\n");
		fail++;
	}

	/* 2 out of 3 agree, the odd one is a false decode -> accepted (majority) */
	struct scan_mib_vote v4[3] = { vote(50, 2, 1, 0, 100), vote(25, 2, 1, 0, 101), vote(50, 2, 1, 0, 102) };
	if (!scan_mib_combine(v4, 3, 2, &out) || out.nprb != 50 || out.sfn != 102) {
		printf("FAIL: 2 of 3 agree -> accepted\n");
		fail++;
	}

	/* ports 3 is not a valid MIB port count; nprb 0 is a failed decode */
	struct scan_mib_vote v5[3] = { vote(0, 2, 1, 0, 100), vote(50, 3, 1, 0, 101), vote(0, 0, 0, 0, 0) };
	if (scan_mib_combine(v5, 3, 2, &out)) {
		printf("FAIL: invalid candidates only -> rejected\n");
		fail++;
	}

	/* an invalid candidate does not count towards the agreement: 1 valid + 1 invalid -> rejected */
	struct scan_mib_vote v6[2] = { vote(50, 2, 1, 0, 100), vote(0, 2, 1, 0, 101) };
	if (scan_mib_combine(v6, 2, 2, &out)) {
		printf("FAIL: invalid attempts must not agree\n");
		fail++;
	}

	/* min_agree 0 means 2; three frames needed for a 3-vote agreement */
	struct scan_mib_vote v7[3] = { vote(50, 2, 1, 0, 100), vote(50, 2, 1, 0, 101), vote(25, 2, 1, 0, 102) };
	if (!scan_mib_combine(v7, 3, 0, &out) || out.nprb != 50) {
		printf("FAIL: min_agree 0 -> 2, two agree -> accepted\n");
		fail++;
	}
	if (scan_mib_combine(v7, 3, 3, &out)) {
		printf("FAIL: min_agree 3, only 2 agree -> rejected\n");
		fail++;
	}

	/* phich config differs -> not the same identity */
	struct scan_mib_vote v8[2] = { vote(50, 2, 1, 0, 100), vote(50, 2, 3, 0, 101) };
	if (scan_mib_combine(v8, 2, 2, &out)) {
		printf("FAIL: different phich_res is a different identity\n");
		fail++;
	}

	/* no votes at all */
	if (scan_mib_combine(NULL, 0, 2, &out)) {
		printf("FAIL: no votes -> rejected\n");
		fail++;
	}

	if (fail) printf("%d FAILED\n", fail);
	else printf("mib combine ok\n");
	return fail ? 1 : 0;
}
