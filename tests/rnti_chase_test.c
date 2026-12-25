/* The RNTI chase (scan_verdict.c): RA-RNTI formula (36.321 5.1.4), the T-CRNTI out of a RAR MAC PDU
 * (36.321 6.2.2) and the RA-RNTIs of a PRACH configuration (36.211 table 5.7.1-2, FDD format 0).
 * Host-side, no ESP-IDF and no radio: scan_verdict.c carries the pure functions, the PHY's own
 * esp_sdr_prach_format0_opportunity (components/common/lte_phy/system_info.c) cross-checks the PRACH table.
 *
 * The RAR PDU golden vector is encoded the way 36.321 6.2.2 lays it out:
 *   subheader 0xfa (E=1, T=1, RAPID=0x3a) -> RAR entry 1
 *   subheader 0x40 (E=0, T=1, RAPID=0x00) -> RAR entry 2
 *   payload 1: TA 0x0a0 -> payload[0]=0x0a, payload[1]=0x00; grant 0x000123; T-CRNTI 0x5f3e
 *              = 0x0a, 0x00, 0x01, 0x23, 0x5f, 0x3e
 *   payload 2: TA 0x021 -> payload[0]=0x02, payload[1]=0x10; grant 0x000456; T-CRNTI 0x0001
 *              = 0x02, 0x10, 0x04, 0x56, 0x00, 0x01
 *
 * Build and run (from the repo root, no ESP-IDF and no radio):
 *   cc -std=c11 -O0 -Wall -Wextra -I tests -I apps/cell_scan/main -I components/common/lte_phy/include \
 *      tests/rnti_chase_test.c apps/cell_scan/main/scan_verdict.c components/common/lte_phy/system_info.c \
 *      -o /tmp/rnti_chase_test && /tmp/rnti_chase_test
 */
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "scan_verdict.h"
#include <esp_sdr/dl_decode.h>

/* a RAR with two entries: RAPID 0x3a -> T-CRNTI 0x5f3e, RAPID 0x00 -> T-CRNTI 0x0001 */
static const uint8_t RAR[] = {
	0xfa, 0x40, 0x0a, 0x00, 0x01, 0x23, 0x5f, 0x3e, 0x02, 0x10, 0x04, 0x56, 0x00, 0x01,
};
/* a RAR with a backoff indicator header first (E=1, T=0, BI 0x03) and one entry RAPID 0x01, T-CRNTI 0x9abc */
static const uint8_t RAR_BI[] = { 0x83, 0x41, 0x04, 0x20, 0x00, 0x07, 0x9a, 0xbc };
/* one entry, RAPID 0x11, T-CRNTI 0x0100: TA 0x050 (0x05,0x00) grant 0x000010 T-CRNTI 0x0100 */
static const uint8_t RAR_ONE[] = { 0x51, 0x05, 0x00, 0x00, 0x10, 0x01, 0x00 };

int main(void)
{
	int fail = 0;

	/* RA-RNTI = 1 + t_id + 10*f_id, 36.321 5.1.4 */
	if (scan_rnti_ra_rnti(0, 0) != 1 || scan_rnti_ra_rnti(9, 0) != 10 || scan_rnti_ra_rnti(0, 1) != 11 ||
	    scan_rnti_ra_rnti(3, 2) != 24 || scan_rnti_ra_rnti(9, 5) != 60) {
		printf("FAIL: RA-RNTI formula\n");
		fail++;
	}
	if (scan_rnti_ra_rnti(10, 0) != 0 || scan_rnti_ra_rnti(0, 6) != 0) {
		printf("FAIL: RA-RNTI out of the t_id/f_id range must be 0\n");
		fail++;
	}

	/* T-CRNTI from the RAR: the matching RAPID picks its own entry; the other RAPID gets the other one */
	if (scan_rnti_rar_tcrnti(RAR, sizeof(RAR), 0x3a) != 0x5f3e ||
	    scan_rnti_rar_tcrnti(RAR, sizeof(RAR), 0x00) != 0x0001) {
		printf("FAIL: RAR T-CRNTI by RAPID\n");
		fail++;
	}
	if (scan_rnti_rar_tcrnti(RAR, sizeof(RAR), 0x15) != 0) {
		printf("FAIL: RAR with no matching RAPID -> 0\n");
		fail++;
	}
	if (scan_rnti_rar_tcrnti(RAR_BI, sizeof(RAR_BI), 0x01) != 0x9abc) {
		printf("FAIL: RAR behind a backoff indicator\n");
		fail++;
	}
	if (scan_rnti_rar_tcrnti(RAR_ONE, sizeof(RAR_ONE), 0x11) != 0x0100 ||
	    scan_rnti_rar_tcrnti(RAR_ONE, (size_t)4, 0x11) != 0) {
		printf("FAIL: single RAR / truncated PDU\n");
		fail++;
	}
	if (scan_rnti_rar_tcrnti(RAR_ONE, sizeof(RAR_ONE), 0x3f) != 0x0100) {
		printf("FAIL: wildcard RAPID 0x3f -> first entry\n");
		fail++;
	}
	if (scan_rnti_rar_tcrnti(NULL, 0, 0) != 0) {
		printf("FAIL: no PDU -> 0\n");
		fail++;
	}

	/* the RA-RNTIs of each PRACH index/parity match the PHY's own table (same 36.211 5.7.1-2 bits) */
	uint16_t list[10];
	for (unsigned idx = 0; idx < 16; idx++) {
		for (unsigned parity = 0; parity < 2; parity++) {
			unsigned want[10], nwant = 0;
			for (unsigned sf = 0; sf < 10; sf++)
				if (esp_sdr_prach_format0_opportunity(idx, parity, sf)) want[nwant++] = 1 + sf;
			const unsigned n = scan_rnti_ra_list(idx, parity, list, 10);
			if (n != nwant) {
				printf("FAIL: prach index %u parity %u: %u RA-RNTIs, want %u\n", idx, parity, n, nwant);
				fail++;
				continue;
			}
			for (unsigned k = 0; k < n; k++)
				if (list[k] != want[k]) {
					printf("FAIL: prach index %u parity %u entry %u: %u want %u\n",
					       idx, parity, k, list[k], want[k]);
					fail++;
				}
		}
	}
	if (scan_rnti_ra_list(2, 1, list, 10) != 0) {
		printf("FAIL: config 2 (even-frame-only, index < 3) at odd parity -> none\n");
		fail++;
	}
	if (scan_rnti_ra_list(13, 0, list, 2) != 2) {
		printf("FAIL: cap truncates the count\n");
		fail++;
	}
	if (scan_rnti_ra_list(16, 0, list, 10) != 0) {
		printf("FAIL: index out of range -> 0\n");
		fail++;
	}

	if (fail) printf("%d FAILED\n", fail);
	else printf("rnti chase ok\n");
	return fail ? 1 : 0;
}
