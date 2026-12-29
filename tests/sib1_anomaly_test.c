/* SIB1 anomaly rules (scan_verdict.c, scan_sib1_anomalies) on golden SIB1 vectors.
 *
 * Payloads are EUTRA-RRC SystemInformationBlockType1 (TS 36.331, 3GPP V8.12.0) encoded with asn1tools
 * from tests/vectors/rrc_8_6_0.asn, with the 2-bit BCCH-DL-SCH wrapper (c1, SIB1):
 *   - base               : 1 PLMN, not barred, 1 SI message     -> no anomaly
 *   - two PLMN           : 2 PLMNs in PLMN-IdentityList        -> MULTI_PLMN
 *   - barred             : cellBarred=barred, 1 SI message     -> BARRED_SI
 *   - two PLMN, two SI   : 2 PLMNs, 2 SI messages              -> MULTI_PLMN only
 *
 * Build and run (from the repo root, no ESP-IDF and no radio):
 *   cc -std=c11 -O0 -Wall -Wextra -I tests -I apps/cell_scan/main \
 *      tests/sib1_anomaly_test.c apps/cell_scan/main/sib1.c \
 *      apps/cell_scan/main/scan_verdict.c -o /tmp/sib1_anomaly_test && /tmp/sib1_anomaly_test
 */
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#include "scan.h"
#include "scan_verdict.h"

struct vec {
	const char *what;
	const char *hex;
	unsigned exp_nplmn;
	bool exp_barred;
	unsigned exp_mask;
};

static const struct vec VECS[] = {
	{ "base",             "4048880310e100000008280000800000", 1, false, 0 },
	{ "two PLMN",         "40c8880391100a21c200000010500001000000", 2, false, SCAN_SIB1_ANOM_MULTI_PLMN },
	{ "barred",           "4048880310e100000000280000800000", 1, true,  SCAN_SIB1_ANOM_BARRED_SI },
	{ "two PLMN, two SI", "40c8880391100a21c20000001050010101088000", 2, false, SCAN_SIB1_ANOM_MULTI_PLMN },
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
		unsigned got = scan_sib1_anomalies(rc == 0, sched.n_sched, (unsigned)si.nplmn, si.barred, si.tac);
		bool ok = rc == 0 && si.nplmn == (int)v->exp_nplmn && si.barred == v->exp_barred &&
			  got == v->exp_mask;
		printf("%-18s rc=%d nplmn=%d barred=%d mask=0x%x (want 0x%x) -> %s\n",
		       v->what, rc, si.nplmn, (int)si.barred, got, v->exp_mask, ok ? "ok" : "FAIL");
		if (!ok) fail++;
	}
	/* the rule itself, independent of the parser */
	if (scan_sib1_anomalies(true, 2, 1, false, 4321) != 0 ||
	    scan_sib1_anomalies(true, 2, 2, false, 4321) != SCAN_SIB1_ANOM_MULTI_PLMN ||
	    scan_sib1_anomalies(true, 2, 1, true, 4321) != SCAN_SIB1_ANOM_BARRED_SI ||
	    scan_sib1_anomalies(true, 1, 2, true, 4321) != (SCAN_SIB1_ANOM_MULTI_PLMN | SCAN_SIB1_ANOM_BARRED_SI) ||
	    scan_sib1_anomalies(true, 0, 1, true, 4321) != 0 ||
	    scan_sib1_anomalies(true, 2, 1, false, 0) != SCAN_SIB1_ANOM_TAC ||
	    scan_sib1_anomalies(true, 2, 1, false, 0xffff) != SCAN_SIB1_ANOM_TAC ||
	    scan_sib1_anomalies(true, 2, 1, false, 1) != 0 ||
	    scan_sib1_anomalies(true, 2, 1, false, 0xfffe) != 0 ||
	    scan_sib1_anomalies(true, 2, 1, false, 4321) != 0 ||
	    scan_sib1_anomalies(false, 2, 1, false, 0) != 0 ||
	    scan_sib1_anomalies(false, 2, 1, false, 0xffff) != 0) {
		printf("FAIL: scan_sib1_anomalies on boundary values\n");
		fail++;
	}
	if (fail) printf("%d FAILED\n", fail);
	else printf("sib1 anomalies ok\n");
	return fail ? 1 : 0;
}
