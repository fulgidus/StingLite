/* Soft priority hints (scan_verdict.c, scan_priority_hints) on golden SIB priority vectors.
 *
 * Payloads are EUTRA-RRC SystemInformation PDUs (TS 36.331, 3GPP V8.12.0) encoded with asn1tools from
 * tests/vectors/rrc_8_6_0.asn, with the 2-bit BCCH-DL-SCH wrapper (c1, SystemInformation):
 *   - sib5/sib6/sib7 with cellReselectionPriority 0: the priority is present and 0 -> LEGACY_ZERO for
 *     the legacy ones (6, 7); sib5 with 0 is an LTE priority of 0 (alone: no hint)
 *   - sib5/sib6/sib7 with normal priorities from the base vectors: no hint
 *
 * Build and run (from the repo root, no ESP-IDF and no radio):
 *   cc -std=c11 -O0 -Wall -Wextra -I tests -I components/common/lte_phy/include -I components/common/lte_phy \
 *      -I apps/cell_scan/main tests/priority_hint_test.c components/common/lte_phy/system_info.c \
 *      apps/cell_scan/main/scan_verdict.c -o /tmp/priority_hint_test && /tmp/priority_hint_test
 */
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "lte_phy_internal.h"
#include <esp_sdr/dl_decode.h>
#include "scan_verdict.h"

struct vec {
	const char *what;
	const char *kind;
	const char *hex;
	bool present;
	unsigned priority;
};

static const struct vec VECS[] = {
	/* base vectors (from tests/sib_golden_test.c) */
	{ "sib3 7",        "sib3", "000400f815c800",          true, 7 },
	{ "sib6 4",        "sib6", "0011010fa21045287100",    true, 4 },
	{ "sib7 6",        "sib7", "001490002406dfe5104000",  true, 6 },
	/* priority 0 variants generated with asn1tools */
	{ "sib5 0",        "sib5", "000c0403e81448211800",    true, 0 },
	{ "sib6 0",        "sib6", "0011010fa01045287100",    true, 0 },
	{ "sib7 0",        "sib7", "0014900024061fe5104000",  true, 0 },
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
		uint8_t buf[256];
		int n = hex_to_bytes(v->hex, buf, sizeof(buf));
		struct esp_sdr_sib_priority p = {0};
		int (*fn)(const uint8_t *, size_t, struct esp_sdr_sib_priority *) =
			!strcmp(v->kind, "sib3") ? esp_sdr_sib3_parse :
			!strcmp(v->kind, "sib5") ? esp_sdr_sib5_parse :
			!strcmp(v->kind, "sib6") ? esp_sdr_sib6_parse : esp_sdr_sib7_parse;
		int rc = fn(buf, (size_t)n, &p);
		bool ok = rc == 0 && p.present == v->present && p.priority == v->priority;
		printf("%-8s rc=%d present=%d priority=%u (want %u) -> %s\n",
		       v->what, rc, (int)p.present, p.priority, v->priority, ok ? "ok" : "FAIL");
		if (!ok) fail++;
	}

	/* the hint rule, on the decoded pair (lte from SIB3/5, legacy from SIB6/7) */
	if (scan_priority_hints(true, 5, true, 7) != SCAN_PRIO_HINT_NONE) {
		printf("FAIL: 5/7 should be no hint (it is the downgrade verdict)\n");
		fail++;
	}
	if (scan_priority_hints(true, 5, true, 0) != SCAN_PRIO_HINT_LEGACY_ZERO) {
		printf("FAIL: legacy 0 -> LEGACY_ZERO\n");
		fail++;
	}
	if (scan_priority_hints(true, 0, true, 7) != SCAN_PRIO_HINT_LTE_ZERO) {
		printf("FAIL: lte 0 + legacy 7 -> LTE_ZERO\n");
		fail++;
	}
	if (scan_priority_hints(true, 0, true, 0) != SCAN_PRIO_HINT_LEGACY_ZERO) {
		printf("FAIL: lte 0 + legacy 0 -> LEGACY_ZERO only (LTE_ZERO wants legacy > 0)\n");
		fail++;
	}
	if (scan_priority_hints(true, 5, false, 0) != SCAN_PRIO_HINT_NONE ||
	    scan_priority_hints(false, 0, false, 0) != SCAN_PRIO_HINT_NONE ||
	    scan_priority_hints(false, 0, true, 0) != SCAN_PRIO_HINT_LEGACY_ZERO) {
		printf("FAIL: scan_priority_hints boundary values\n");
		fail++;
	}

	if (fail) printf("%d FAILED\n", fail);
	else printf("priority hints ok\n");
	return fail ? 1 : 0;
}
