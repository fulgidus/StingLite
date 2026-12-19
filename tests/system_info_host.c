/* Host-side check of the SIB3/5/6/7 UPER parsers in lte_phy/system_info.c.
 *
 * Build (from the repo root):
 *   gcc -std=c11 -O0 -Wall -Wextra -fno-strict-aliasing -I tests \
 *       -I components/lte_phy/include -I components/lte_phy \
 *       tests/system_info_host.c components/lte_phy/system_info.c -o /tmp/sysinfo_host
 *
 * NOTE: the payloads below are hand-built from the parser's own field order, so this is a smoke test of the
 * bit-counts, not a validation against a real broadcast. A golden vector (a real SI payload with a known
 * expected priority) is still needed before trusting the decoders on a live cell.
 *
 * system_info.c includes <esp_sdr/dl_decode.h> (which includes sdkconfig.h) and lte_phy_internal.h (complex.h).
 * tests/sdkconfig.h is a host stub for that include; everything else is the same header the device uses.
 * Hermetic: no radio, no IDF.
 */
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "lte_phy_internal.h"
#include <esp_sdr/dl_decode.h>

/* Append `count` bits, MSB-first, into an array of bytes. */
struct bitw { uint8_t buf[256]; int pos; };
static void bw_init(struct bitw *w) { memset(w, 0, sizeof(*w)); w->pos = 0; }
static void bw_bits(struct bitw *w, unsigned v, int n)
{
	for (int i = n - 1; i >= 0; i--) {
		uint8_t bit = (uint8_t)((v >> i) & 1u);
		w->buf[w->pos / 8] |= (uint8_t)(bit << (7 - (w->pos % 8)));
		w->pos++;
	}
}

/* The SI message prefix shared by the SIB2 parser: criticalExtensions(3) = 0, nonCriticalExtension(1),
 * sib-TypeAndInfo length(5) = 0 (one entry), entry CHOICE ext(1) = 0, key(4). Then the SIB's own ext(1). */
static void si_prefix(struct bitw *w, unsigned entry_key, bool sib_ext)
{
	bw_bits(w, 0, 3);
	bw_bits(w, 0, 1);
	bw_bits(w, 0, 5);	/* one entry */
	bw_bits(w, 0, 1);	/* CHOICE ext marker */
	bw_bits(w, entry_key, 4);
	bw_bits(w, sib_ext ? 1 : 0, 1);
}

static int run_parse(const struct bitw *w, struct esp_sdr_sib_priority *out,
		     int (*fn)(const uint8_t *, size_t, struct esp_sdr_sib_priority *))
{
	return fn(w->buf, (size_t)(w->pos + 7) / 8, out);
}

/* ---- SIB3: entry key 1, q-Hyst(4), no speed, no s-NonIntraSearch, threshServingLow(5), priority(3) ---- */
static void test_sib3(void)
{
	struct bitw w; struct esp_sdr_sib_priority p;
	bw_init(&w);
	si_prefix(&w, 1, true);
	bw_bits(&w, 0, 4);	/* q-Hyst */
	bw_bits(&w, 0, 1);	/* speedStatePars present = 0 */
	bw_bits(&w, 0, 1);	/* s-NonIntraSearch present = 0 */
	bw_bits(&w, 3, 5);	/* threshServingLow */
	bw_bits(&w, 7, 3);	/* cellReselectionPriority */
	assert(run_parse(&w, &p, esp_sdr_sib3_parse) == 0);
	assert(p.present && p.priority == 7);
	/* wrong entry key -> rejected */
	bw_init(&w);
	si_prefix(&w, 2, true); /* Sib4 key */
	bw_bits(&w, 0, 16);
	assert(run_parse(&w, &p, esp_sdr_sib3_parse) == -ENOMSG);
	printf("sib3 ok\n");
}

/* ---- SIB5: entry key 3, one entry with priority 5 ---- */
static void test_sib5(void)
{
	struct bitw w; struct esp_sdr_sib_priority p;
	bw_init(&w);
	si_prefix(&w, 3, true);		/* SIB5 ext marker */
	bw_bits(&w, 0, 3);		/* 1 entry (count = 1) */
	bw_bits(&w, 0, 1);		/* InterFreqCarrierFreqInfo ext marker */
	bw_bits(&w, 2000, 16);		/* dl-CarrierFreq */
	bw_bits(&w, 0, 6);		/* q-RxLevMin */
	bw_bits(&w, 0, 1);		/* p-Max present = 0 */
	bw_bits(&w, 0, 3);		/* t-ReselectionEUTRA */
	bw_bits(&w, 0, 1);		/* speedStateScaleFactors present = 0 */
	bw_bits(&w, 4, 5);		/* threshX-High */
	bw_bits(&w, 2, 5);		/* threshX-Low */
	bw_bits(&w, 0, 3);		/* allowedMeasBandwidth (3-bit enum) */
	bw_bits(&w, 0, 1);		/* presenceAntennaPort1 */
	bw_bits(&w, 1, 1);		/* cellReselectionPriority present = 1 */
	bw_bits(&w, 5, 3);		/* priority 5 */
	bw_bits(&w, 0, 2);		/* neighCellConfig */
	bw_bits(&w, 0, 1);		/* q-OffsetFreq present = 0 */
	bw_bits(&w, 0, 1);		/* interFreqNeighCellList present = 0 */
	bw_bits(&w, 0, 1);		/* interFreqExcludedCellList present = 0 */
	assert(run_parse(&w, &p, esp_sdr_sib5_parse) == 0);
	assert(p.present && p.priority == 5);
	printf("sib5 ok\n");
}

/* ---- SIB6: entry key 4, UTRA-FDD with priority 4, no TDD ---- */
static void test_sib6(void)
{
	struct bitw w; struct esp_sdr_sib_priority p;
	bw_init(&w);
	si_prefix(&w, 4, true);
	bw_bits(&w, 1, 1);		/* utraFDD present = 1 */
	bw_bits(&w, 0, 4);		/* 1 entry */
	bw_bits(&w, 0, 1);		/* CarrierFreqUTRA-FDD ext */
	bw_bits(&w, 0, 14);		/* carrierFreq */
	bw_bits(&w, 1, 1);		/* priority present */
	bw_bits(&w, 4, 3);		/* priority 4 */
	bw_bits(&w, 0, 5);		/* threshX-High */
	bw_bits(&w, 0, 5);		/* threshX-Low */
	bw_bits(&w, 0, 6);		/* q-RxLevMin */
	bw_bits(&w, 0, 7);		/* p-MaxUTRA */
	bw_bits(&w, 0, 5);		/* q-QualMin */
	bw_bits(&w, 0, 1);		/* utraTDD present = 0 */
	assert(run_parse(&w, &p, esp_sdr_sib6_parse) == 0);
	assert(p.present && p.priority == 4);
	printf("sib6 ok\n");
}

/* ---- SIB7: entry key 5, one GERAN carrier with priority 6 ---- */
static void test_sib7(void)
{
	struct bitw w; struct esp_sdr_sib_priority p;
	bw_init(&w);
	si_prefix(&w, 5, true);
	bw_bits(&w, 3, 3);		/* t-ReselectionGERAN */
	bw_bits(&w, 0, 1);		/* speedStateScaleFactors present = 0 */
	bw_bits(&w, 1, 1);		/* carrierFreqsInfoList present = 1 */
	bw_bits(&w, 0, 4);		/* 1 entry */
	bw_bits(&w, 0, 1);		/* CarrierFreqsInfoGERAN ext */
	bw_bits(&w, 0, 10);		/* startingARFCN */
	bw_bits(&w, 0, 1);		/* bandIndicator */
	bw_bits(&w, 1, 2);		/* followingARFCNs = equallySpaced (1) */
	bw_bits(&w, 1, 3);		/* arfcn-Spacing (1..8 -> 3 bits) */
	bw_bits(&w, 0, 5);		/* numberOfFollowingARFCNs */
	bw_bits(&w, 1, 1);		/* commonInfo.cellReselectionPriority present */
	bw_bits(&w, 6, 3);		/* priority 6 */
	bw_bits(&w, 0, 8);		/* ncc-Permitted */
	bw_bits(&w, 0, 6);		/* q-RxLevMin */
	bw_bits(&w, 0, 1);		/* p-MaxGERAN present = 0 */
	bw_bits(&w, 0, 5);		/* threshX-High */
	bw_bits(&w, 0, 5);		/* threshX-Low */
	assert(run_parse(&w, &p, esp_sdr_sib7_parse) == 0);
	assert(p.present && p.priority == 6);
	printf("sib7 ok\n");
}

int main(void)
{
	test_sib3();
	test_sib5();
	test_sib6();
	test_sib7();
	printf("all sib parsers ok\n");
	return 0;
}
