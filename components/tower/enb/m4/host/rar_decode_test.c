/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Independent host verification of the tower RAR encoder (m4/enb_rar.c), TS 36.321 6.1.5 / 6.2.2-6.2.3 and
 * 36.213 6.2 (UL grant) / 7.1.6.3 (RIV).
 *
 * enb_rar_pdu packs bytes with hand-written shifts; this test decodes them back with a *generic MSB-first bit
 * reader* (read E/T/RAPID subheaders bit by bit, then 48-bit RARs = R(1)|TA(11)|UL-Grant(20)|TC-RNTI(16)) so a
 * swapped shift or a mis-sized field shows up. Field values are chosen with bits set at both ends. A second,
 * fully independent reference is the UE's own parser (lte_phy/mac_pdu.c esp_sdr_rar_parse_with_backoff). It also
 * checks enb_rar_ul_grant (RIV + field packing), enb_rar_tbs, enb_ra_rnti, and that enb_rar_prepare stores the
 * tower's DCI 1A grant (RA-RNTI 2, CCE 8 L8, CFI 3, PRBs 28..31).
 *
 * `rar_decode_test overflow` runs only the out-of-range-CCE case, for the ASan/UBSan build. */
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "enb_frame.h" /* ENB_PCI */
#include "enb_rar.h"

#define ENB_PHICH_RES 2
#define ENB_PHICH_EXT 0

/* UE RAR parser (lte_phy/mac_pdu.c); struct mirrors esp_sdr/dl_decode.h. */
struct esp_sdr_rar { uint32_t ul_grant; uint16_t timing_advance; uint16_t temp_crnti; uint8_t rapid; };
int esp_sdr_rar_parse_with_backoff(const uint8_t *pdu, size_t len, struct esp_sdr_rar *rars, size_t capacity,
				   unsigned *backoff_ms);

static int fails = 0;
#define CHECK(cond, ...) do { if (!(cond)) { printf("  FAIL: "); printf(__VA_ARGS__); printf("\n"); fails++; } } while (0)

/* ---- generic MSB-first bit reader -------------------------------------------------------------------------- */
struct br { const uint8_t *b; int pos; int nbits; };
static unsigned getbits(struct br *r, int n)
{
	unsigned v = 0;
	for (int i = 0; i < n; i++) {
		const int p = r->pos++;
		const unsigned bit = p < r->nbits ? (r->b[p / 8] >> (7 - p % 8)) & 1U : 0U;
		v = (v << 1) | bit;
	}
	return v;
}

/* Hand-decode a PDU: fill rapids/tas/grants/tcs for up to cap entries, return count; *bo = backoff (-1 none). */
static int decode_pdu(const uint8_t *pdu, int len, int cap, unsigned *rapids, unsigned *tas, uint32_t *grants,
		      uint16_t *tcs, int *bo)
{
	struct br r = {pdu, 0, len * 8};
	int n = 0;
	unsigned rap[8];
	*bo = -1;
	for (;;) {
		const unsigned e = getbits(&r, 1), t = getbits(&r, 1);
		if (t == 0) {                       /* backoff subheader: R R BI */
			getbits(&r, 2);
			*bo = (int)getbits(&r, 4);
		} else {                            /* RAPID subheader */
			if (n < 8) rap[n] = getbits(&r, 6);
			n++;
		}
		if (e == 0) break;
	}
	for (int i = 0; i < n && i < cap; i++) {
		const unsigned R = getbits(&r, 1);
		(void)R;
		if (rapids) rapids[i] = rap[i];
		if (tas) tas[i] = getbits(&r, 11); else getbits(&r, 11);
		if (grants) grants[i] = getbits(&r, 20); else getbits(&r, 20);
		if (tcs) tcs[i] = (uint16_t)getbits(&r, 16); else getbits(&r, 16);
	}
	return n;
}

/* ---- test: PDU byte layout -------------------------------------------------------------------------------- */
static void check_entry(const char *tag, const struct enb_rar_entry *in, int n, int bi)
{
	uint8_t out[64];
	const int len = enb_rar_pdu(in, n, bi, out, sizeof(out));
	const int exp_len = (bi >= 0 ? 1 : 0) + n + 6 * n;
	CHECK(len == exp_len, "%s: len %d != expected %d", tag, len, exp_len);
	if (len < 0) return;

	unsigned rapids[8], tas[8];
	uint32_t grants[8];
	uint16_t tcs[8];
	int bo = -1;
	const int dn = decode_pdu(out, len, 8, rapids, tas, grants, tcs, &bo);
	printf("    %s: len %d bytes, decoded %d entries, backoff %d:", tag, len, dn, bo);
	for (int i = 0; i < len; i++) printf(" %02x", out[i]);
	printf("\n");
	CHECK(dn == n, "%s: decoded %d entries, expected %d", tag, dn, n);
	CHECK(bo == bi, "%s: decoded backoff %d, expected %d", tag, bo, bi);
	for (int i = 0; i < n && i < dn; i++) {
		CHECK(rapids[i] == in[i].rapid, "%s[%d] rapid %u != %u", tag, i, rapids[i], in[i].rapid);
		CHECK(tas[i] == in[i].ta, "%s[%d] TA %u != %u", tag, i, tas[i], in[i].ta);
		CHECK(grants[i] == in[i].ul_grant, "%s[%d] grant 0x%05x != 0x%05x", tag, i, grants[i], in[i].ul_grant);
		CHECK(tcs[i] == in[i].tc_rnti, "%s[%d] TC-RNTI 0x%04x != 0x%04x", tag, i, tcs[i], in[i].tc_rnti);
	}
	/* zero padding beyond len up to cap */
	bool padok = true;
	for (int i = len; i < (int)sizeof(out); i++) if (out[i] != 0) padok = false;
	CHECK(padok, "%s: padding not zeroed", tag);

	/* independent second reference: the UE parser */
	struct esp_sdr_rar rars[8];
	unsigned bo_ms = 0;
	const int ue = esp_sdr_rar_parse_with_backoff(out, (size_t)len, rars, 8, &bo_ms);
	CHECK(ue == n, "%s: UE parser returned %d, expected %d", tag, ue, n);
	for (int i = 0; i < n && i < ue; i++) {
		CHECK(rars[i].rapid == in[i].rapid && rars[i].timing_advance == in[i].ta &&
			      rars[i].ul_grant == in[i].ul_grant && rars[i].temp_crnti == in[i].tc_rnti,
		      "%s[%d]: UE parser field mismatch (rapid %u ta %u grant 0x%05x tc 0x%04x)", tag, i,
		      rars[i].rapid, rars[i].timing_advance, rars[i].ul_grant, rars[i].temp_crnti);
	}
}

static void test_pdu(void)
{
	printf("[1] MAC RAR PDU byte layout (hand-decode + UE parser)\n");

	struct enb_rar_entry e1 = {.rapid = 23, .ta = 0x555, .ul_grant = 0x80001, .tc_rnti = 0x1234};
	check_entry("1 entry, bits at both ends", &e1, 1, -1);

	struct enb_rar_entry e3[3] = {
		{.rapid = 0, .ta = 0x7ff, .ul_grant = 0xfffff, .tc_rnti = 0x000b},
		{.rapid = 63, .ta = 0x001, .ul_grant = 0x00000, .tc_rnti = 0xfff3},
		{.rapid = 40, .ta = 0x3c5, .ul_grant = 0xa5a5a, .tc_rnti = 0x8001},
	};
	check_entry("3 entries (E chain + order)", e3, 3, -1);

	struct enb_rar_entry eb = {.rapid = 17, .ta = 0x2aa, .ul_grant = 0x12345, .tc_rnti = 0x4567};
	check_entry("1 entry + backoff bi=7", &eb, 1, 7);

	/* backoff-only PDU (n=0): first byte E=0,T=0,BI */
	{
		uint8_t out[8];
		const int len = enb_rar_pdu(NULL, 0, 5, out, sizeof(out));
		printf("    backoff-only bi=5: len %d, byte0 0x%02x\n", len, len > 0 ? out[0] : 0);
		CHECK(len == 1, "backoff-only len %d != 1", len);
		CHECK(len == 1 && out[0] == 0x05, "backoff-only byte0 0x%02x != 0x05", len > 0 ? out[0] : 0);
		struct esp_sdr_rar rr[1];
		unsigned bo_ms = 123;
		const int ue = esp_sdr_rar_parse_with_backoff(out, 1, rr, 1, &bo_ms);
		CHECK(ue == 0 && bo_ms == 60, "backoff-only: UE parser entries %d backoff_ms %u (want 0, 60)", ue, bo_ms);
	}

	/* E-bit chaining: in the 3-entry PDU the first two subheaders must have E=1, the last E=0 */
	{
		uint8_t out[64];
		const int len = enb_rar_pdu(e3, 3, -1, out, sizeof(out));
		(void)len;
		CHECK((out[0] & 0x80) && (out[1] & 0x80) && !(out[2] & 0x80), "E-bit chain wrong: %02x %02x %02x", out[0],
		      out[1], out[2]);
		CHECK((out[0] & 0x40) && (out[1] & 0x40) && (out[2] & 0x40), "T bits (RAPID subheaders) not all 1");
	}
}

static void test_errors(void)
{
	printf("[2] enb_rar_pdu error returns\n");
	uint8_t out[64];
	struct enb_rar_entry ok = {.rapid = 1, .ta = 1, .ul_grant = 1, .tc_rnti = 1};
	struct enb_rar_entry bad_rap = {.rapid = 64, .ta = 1, .ul_grant = 1, .tc_rnti = 1};
	struct enb_rar_entry bad_ta = {.rapid = 1, .ta = 2048, .ul_grant = 1, .tc_rnti = 1};
	struct enb_rar_entry bad_g = {.rapid = 1, .ta = 1, .ul_grant = 0x100000, .tc_rnti = 1};
	CHECK(enb_rar_pdu(&bad_rap, 1, -1, out, sizeof(out)) == -1, "rapid>63 not rejected");
	CHECK(enb_rar_pdu(&bad_ta, 1, -1, out, sizeof(out)) == -1, "ta>2047 not rejected");
	CHECK(enb_rar_pdu(&bad_g, 1, -1, out, sizeof(out)) == -1, "ul_grant>0xfffff not rejected");
	CHECK(enb_rar_pdu(NULL, 0, -1, out, sizeof(out)) == -1, "empty PDU (n=0,bi<0) not rejected");
	CHECK(enb_rar_pdu(&ok, 9, -1, out, sizeof(out)) == -1, "n>8 not rejected");
	CHECK(enb_rar_pdu(&ok, 1, 16, out, sizeof(out)) == -1, "bi>15 not rejected");
	CHECK(enb_rar_pdu(&ok, 1, -1, out, 6) == -1, "cap too small not rejected");  /* needs 7 */
	printf("    all error returns as expected\n");
}

/* ---- test: UL grant, RIV ---------------------------------------------------------------------------------- */
static int my_riv(int n, int rb_start, int len)   /* independent 36.213 RIV */
{
	if (len < 1 || rb_start < 0 || rb_start + len > n) return -1;
	return (len - 1) <= n / 2 ? n * (len - 1) + rb_start : n * (n - len + 1) + (n - 1 - rb_start);
}
static void test_ulgrant(void)
{
	printf("[3] UL grant (36.213 6.2) and RIV (36.213 7.1.6.3)\n");
	/* the tower's Msg3 default: 50 PRB UL, RB 12, 3 PRBs, MCS 0, TPC 3, no UL-delay, no CSI */
	const int32_t g = enb_rar_ul_grant(50, 12, 3, 0, 3, 0, 0);
	const int riv = my_riv(50, 12, 3);
	const uint32_t exp = ((uint32_t)riv << 9) | (0u << 5) | (3u << 2) | (0u << 1) | 0u;
	printf("    enb_rar_ul_grant(50,12,3,0,3,0,0) = 0x%05x (RIV %d), independent 0x%05x\n", (unsigned)g, riv,
	       exp);
	CHECK(riv == 112, "RIV(50,12,3) = %d != 112", riv);
	CHECK(g >= 0 && (uint32_t)g == exp, "grant 0x%x != independent 0x%x", (unsigned)g, exp);
	/* hand-decode fields back out */
	CHECK(((uint32_t)g >> 19 & 1) == 0, "hopping bit set");
	CHECK(((uint32_t)g >> 9 & 0x3ff) == 112, "RIV field wrong");
	CHECK(((uint32_t)g >> 5 & 0xf) == 0, "MCS field wrong");
	CHECK(((uint32_t)g >> 2 & 0x7) == 3, "TPC field wrong");

	/* error returns */
	CHECK(enb_rar_ul_grant(50, 48, 3, 0, 3, 0, 0) == -1, "rb_start+len>50 not rejected");
	CHECK(enb_rar_ul_grant(50, 12, 3, 16, 3, 0, 0) == -1, "mcs>15 not rejected");
	CHECK(enb_rar_ul_grant(50, 12, 3, 0, 8, 0, 0) == -1, "tpc>7 not rejected");
	CHECK(enb_rar_ul_grant(50, 12, 3, 0, 3, 2, 0) == -1, "ul_delay>1 not rejected");
	CHECK(enb_rar_ul_grant(50, 12, 3, 0, 3, 0, 2) == -1, "csi>1 not rejected");
	printf("    RIV(50,28,4) = %d (DCI 1A PDSCH grant, PRBs 28..31)\n", my_riv(50, 28, 4));
	CHECK(my_riv(50, 28, 4) == 178, "RIV(50,28,4) = %d != 178", my_riv(50, 28, 4));
}

/* ---- test: TBS selection, RA-RNTI ------------------------------------------------------------------------- */
static void test_tbs_rarnti(void)
{
	printf("[4] enb_rar_tbs and enb_ra_rnti\n");
	int tbs, itbs, n1a;
	CHECK(enb_rar_tbs(7, &tbs, &itbs, &n1a) == 0 && tbs == 56 && itbs == 1 && n1a == 2,
	      "enb_rar_tbs(7) = tbs %d itbs %d n1a %d (want 56,1,2)", tbs, itbs, n1a);
	printf("    7 bytes -> TBS %d, I_TBS %d, N_PRB^1A %d\n", tbs, itbs, n1a);
	CHECK(enb_rar_tbs(14, &tbs, &itbs, &n1a) == 0 && tbs == 120 && itbs == 4 && n1a == 2,
	      "enb_rar_tbs(14) = tbs %d itbs %d n1a %d (want 120,4,2)", tbs, itbs, n1a);
	printf("    14 bytes -> TBS %d, I_TBS %d, N_PRB^1A %d\n", tbs, itbs, n1a);

	CHECK(enb_ra_rnti(0) == 1, "enb_ra_rnti(0) != 1");
	CHECK(enb_ra_rnti(1) == 2, "enb_ra_rnti(1) != 2");
	CHECK(enb_ra_rnti(9) == 10, "enb_ra_rnti(9) != 10");
	printf("    RA-RNTI(prach_sf=1) = %u\n", enb_ra_rnti(1));
}

/* ---- test: enb_rar_prepare stores the tower's DCI 1A grant ------------------------------------------------ */
static void test_prepare(void)
{
	printf("[5] enb_rar_prepare DCI 1A grant (tower defaults)\n");
	struct enb_dl1a rar;
	struct enb_rar_entry e = {.rapid = 10, .ta = 42, .ul_grant = (uint32_t)enb_rar_ul_grant(50, 12, 3, 0, 3, 0, 0),
				  .tc_rnti = 0x0046};
	const int rc = enb_rar_prepare(&rar, ENB_PCI, ENB_PHICH_RES, ENB_PHICH_EXT, 5, enb_ra_rnti(1), &e, 1,
				       ENB_RAR_RB_START, ENB_RAR_NPRB, ENB_RAR_CCE, 0);
	CHECK(rc == 0, "enb_rar_prepare returned %d", rc);
	if (rc != 0) return;
	int tbs, itbs, n1a;
	enb_rar_tbs(7, &tbs, &itbs, &n1a);
	printf("    rnti %u, PRBs %d..%d, CCE %d L%d, CFI %d, I_TBS %d N1A %d, sf %d, pdsch_e %d\n", rar.g.rnti,
	       rar.g.rb_start, rar.g.rb_start + rar.g.nprb - 1, rar.g.cce, rar.g.agg, rar.g.cfi, rar.g.itbs,
	       rar.g.n1a, rar.sf, rar.pdsch_e);
	CHECK(rar.g.rnti == 2, "rnti %u != 2 (RA-RNTI)", rar.g.rnti);
	CHECK(rar.g.rb_start == 28 && rar.g.nprb == 4, "PDSCH PRBs %d..%d not 28..31", rar.g.rb_start,
	      rar.g.rb_start + rar.g.nprb - 1);
	CHECK(rar.g.cce == 8 && rar.g.agg == 8, "CCE/agg %d/%d not 8/8", rar.g.cce, rar.g.agg);
	CHECK(rar.g.cfi == ENB_SI_CFI, "CFI %d != %d", rar.g.cfi, ENB_SI_CFI);
	CHECK(rar.g.itbs == itbs && rar.g.n1a == n1a, "I_TBS/N1A %d/%d != %d/%d", rar.g.itbs, rar.g.n1a, itbs, n1a);
	CHECK(rar.sf == 5, "sf %d != 5", rar.sf);

	/* negative control: RA-RNTI out of 1..10 must fail */
	CHECK(enb_rar_prepare(&rar, ENB_PCI, ENB_PHICH_RES, ENB_PHICH_EXT, 5, 0, &e, 1, 28, 4, 8, 0) == -1,
	      "ra_rnti=0 accepted");
	CHECK(enb_rar_prepare(&rar, ENB_PCI, ENB_PHICH_RES, ENB_PHICH_EXT, 5, 11, &e, 1, 28, 4, 8, 0) == -1,
	      "ra_rnti=11 accepted");
	/* regression for the fixed overflow: cce+agg>16 must be rejected (see enb_rar.c cce+agg bound) */
	CHECK(enb_rar_prepare(&rar, ENB_PCI, ENB_PHICH_RES, ENB_PHICH_EXT, 5, enb_ra_rnti(1), &e, 1, 28, 4, 16,
			      0) == -1,
	      "cce=16 (cce+agg=24>16) accepted -- region[] overflow path reachable");
}

/* ---- ASan/UBSan probe for the out-of-range-CCE overflow (enb_rar.c:53) ------------------------------------
 * Before the fix this wrote past region[72*16] (ASan: stack-buffer-overflow). With the cce+agg<=16 guard it must
 * return -1 and ASan must stay silent. Returns 0 if the guard holds, 1 if the overflow path is still reachable. */
static int probe_overflow(void)
{
	printf("[overflow] enb_rar_prepare with cce=16, agg=8 (cce+agg=24 > 16): ");
	struct enb_dl1a rar;
	struct enb_rar_entry e = {.rapid = 10, .ta = 42, .ul_grant = (uint32_t)enb_rar_ul_grant(50, 12, 3, 0, 3, 0, 0),
				  .tc_rnti = 0x0046};
	const int rc = enb_rar_prepare(&rar, ENB_PCI, ENB_PHICH_RES, ENB_PHICH_EXT, 5, enb_ra_rnti(1), &e, 1,
				       ENB_RAR_RB_START, ENB_RAR_NPRB, 16, 0);
	if (rc == -1) {
		printf("rejected (returns -1) -- guard holds, no overflow\n");
		return 0;
	}
	printf("ACCEPTED (rc=%d) -- region[72*16] overflow path reachable!\n", rc);
	return 1;
}

int main(int argc, char **argv)
{
	if (argc > 1 && !strcmp(argv[1], "overflow"))
		return probe_overflow();
	test_pdu();
	test_errors();
	test_ulgrant();
	test_tbs_rarnti();
	test_prepare();
	printf("\n%s  (%d checks failed)\n", fails ? "RAR: FAIL" : "RAR: PASS", fails);
	return fails ? 1 : 0;
}
