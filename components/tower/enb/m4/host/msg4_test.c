/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Host verification of the tower's Msg4 (m4/enb_msg4.c, with the TC-RNTI DCI 1A of m4/enb_rar.c) against the S3
 * UE's real receive path:
 * rx_host.c's tower subframe, air and capture, then rach_handle_msg4's calls (esp_sdr_dl_refine_cp,
 * esp_sdr_msg4_from_capture, esp_sdr_msg4_matches_request, esp_sdr_msg4_setup_request).
 * Also: the RRC bits against a hand-written bit string, the three MAC padding layouts through the UE's parser, the
 * SR helper, the C-RNTI TBS table against the UE's (srsRAN) table, negatives (wrong identity, wrong RNTI, no Msg4),
 * and an SNR sweep. Prints `rrc:` / `pdu:` hex lines for run.sh's tshark check.
 * Then the PHICH ACK for the Msg3 (enb_phich_*) through the UE's esp_sdr_phich_ack.
 *   msg4_test         everything
 *   msg4_test quick   fewer seeds (for the ASan/UBSan build) */
#include "rx_host.h"
#include "cell_regs.h"

#include <errno.h>

static void hex(const char *tag, const uint8_t *b, int n)
{
	printf("%s", tag);
	for (int i = 0; i < n; i++) printf("%02x", b[i]);
	printf("\n");
}

static int dci_only(const void *ctx, int l, float *grid) { return l < ENB_SI_CFI && enb_dl1a_symbol(ctx, l, grid); }

/* Subframe 5 as enb_m4 sends it: SIB1 and Msg4's DCI stored 4-bit (enb_stream), Msg4's PDSCH (m4) mixed in from the
 * centre-band overlay (enb_live_*, the C reference of the PIE mix) when live, the last 2 symbols cut. */
static int build_live(int live)
{
	static struct enb_dl1a sim;
	static float gf[2 * ENB_FFT];
	static uint8_t nib[ENB_SF_OUT], work[ENB_LIVE_WORK];
	const int cut = 2 * ENB_ST_SYM_WORDS;
	if (enb_beacon_sib1(&sim, &cell) != 0) return -1;
	struct enb_beacon c = enb_beacon_ctx(&cell, 5, &sim, gf);
	c.more = dci_only;
	c.more_ctx = &m4;
	float pk = 0.0f;
	if (enb_build_window_cb(&cell, 5, 0, ENB_SF_OUT, enb_beacon_provider, &c, 0.0f, &pk, NULL) != 0) return -1;
	store(5, enb_beacon_provider, &c, 7.0f / pk, nib);
	int16_t lut[16];
	store_lut((float)cell.peak, lut);
	struct enb_pbch_live lv;
	if (enb_live_init(&lv, ENB_MSG4_LIVE_L0, ENB_MSG4_LIVE_N, ENB_MSG4_LIVE_MASK, ENB_PCI, (float)cell.peak / pk) != 0) return -1;
	const int rc = live ? enb_live_set(&lv, enb_dl1a_band, &m4, work) : 0;
	overlay(&lv, nib, lut, ENB_SF_OUT - cut);
	enb_pbch_live_free(&lv);
	return rc;
}

/* ---- the cases ----------------------------------------------------------------------------------------------- */

static void test_rrc(void)
{
	printf("[1] RRCConnectionSetup bits (hand-written bit string) and the SR helper\n");
	CHECK(enb_rrc_sr(12, 0, 10, 1, &rrc) == 0 && rrc.sr_resource == 11 && rrc.sr_index == 6,
	      "enb_rrc_sr(n1PUCCH-AN 12, ue 0, 10 ms, sf 1): resource %d index %d (want 11, 6)", rrc.sr_resource,
	      rrc.sr_index);
	struct enb_rrc_setup t;
	CHECK(enb_rrc_sr(12, 11, 5, 4, &t) == 0 && t.sr_resource == 0 && t.sr_index == 4, "5 ms offset 4");
	CHECK(enb_rrc_sr(12, 0, 80, 79, &t) == 0 && t.sr_index == 154, "80 ms offset 79");
	CHECK(enb_rrc_sr(12, 0, 20, 3, &t) == 0 && t.sr_index == 18, "20 ms offset 3");
	CHECK(enb_rrc_sr(12, 12, 10, 1, &t) < 0 && enb_rrc_sr(12, 0, 7, 1, &t) < 0 && enb_rrc_sr(12, 0, 10, 10, &t) < 0 &&
	      enb_rrc_sr(0, 0, 10, 1, &t) < 0, "enb_rrc_sr out-of-range arguments accepted");

	/* transaction 2, SR resource 11, I_SR 6, dsr-TransMax n64, field by field (36.331 r8 ASN.1) */
	static const char *const want =
		"0" "11"            /* DL-CCCH-MessageType c1, rrcConnectionSetup */
		"10"                /* rrc-TransactionIdentifier 2 */
		"0" "000" "0"       /* criticalExtensions c1, rrcConnectionSetup-r8, no nonCriticalExtension */
		"0" "100101"        /* RadioResourceConfigDedicated: ext, srb / drb / drb-rel / mac / sps / phys */
		"0" "0" "11" "0"    /* srb-ToAddModList size 1; SRB-ToAddMod ext, rlc + lch present, srb-Identity 1 */
		"1" "1"             /* rlc-Config defaultValue, logicalChannelConfig defaultValue */
		"1"                 /* mac-MainConfig defaultValue */
		"0" "0000000001"    /* PhysicalConfigDedicated: ext, only schedulingRequestConfig */
		"1" "00000001011" "00000110" "100"   /* setup, sr-PUCCH-ResourceIndex 11, sr-ConfigIndex 6, n64 */
		"00000";            /* octet padding */
	uint8_t msg[ENB_RRC_SETUP_BYTES], ref[ENB_RRC_SETUP_BYTES] = {0};
	for (int i = 0; want[i]; i++) ref[i / 8] |= (uint8_t)((want[i] - '0') << (7 - i % 8));
	const int n = enb_rrc_setup_message(&rrc, msg);
	CHECK(strlen(want) == 64 && n == ENB_RRC_SETUP_BYTES && !memcmp(msg, ref, sizeof(ref)),
	      "RRC bytes differ from the bit string (n %d)", n);
	hex("rrc: ", msg, n);
	struct enb_rrc_setup bad = rrc;
	bad.dsr_trans_max = 5;
	CHECK(enb_rrc_setup_message(&bad, msg) < 0, "dsr-TransMax 5 accepted");
	bad = rrc;
	bad.sr_index = 156;
	CHECK(enb_rrc_setup_message(&bad, msg) < 0, "sr-ConfigIndex 156 accepted");
}

static void test_pdu(void)
{
	printf("[2] MAC PDU layouts (exact, 1 / 2 padding subheaders first, padding last) through the UE's parser\n");
	uint8_t sdu[ENB_RRC_SETUP_BYTES], pdu[32];
	const int n = enb_rrc_setup_message(&rrc, sdu);
	static const int lens[] = {16, 17, 18, 19, 26, 32};
	for (unsigned i = 0; i < sizeof(lens) / sizeof(lens[0]); i++) {
		const int len = lens[i];
		CHECK(enb_msg4_pdu(ccch, sdu, n, pdu, len) == 0, "len %d: enb_msg4_pdu failed", len);
		struct esp_sdr_rrc_setup_sr sr = {0};
		const int m = esp_sdr_msg4_matches_request(pdu, (size_t)len, ccch);
		const int s = esp_sdr_msg4_setup_request(pdu, (size_t)len, ccch, &sr);
		printf("    %2d bytes: match %d setup %d SR %d/%u/%u transaction %u  ", len, m, s, sr.sr_present,
		       sr.resource, sr.index, sr.transaction);
		hex("pdu: ", pdu, len);
		CHECK(m == 1 && s == 1 && sr.sr_present && sr.resource == 11 && sr.index == 6 && sr.transaction == 2 &&
		      !sr.cqi_present && !sr.ri_present && !sr.ta_present, "len %d: UE parse wrong", len);
		uint8_t other[6];
		memcpy(other, ccch, 6);
		other[5] ^= 0x10;
		CHECK(esp_sdr_msg4_matches_request(pdu, (size_t)len, other) == 0, "len %d: wrong identity matched", len);
	}
	CHECK(enb_msg4_pdu(ccch, sdu, n, pdu, 15) < 0, "15-byte PDU accepted");
}

/* UE's TBS (srsRAN's table, lte_phy/ra.c) */
int srsran_ra_tbs_from_idx(uint32_t tbs_idx, uint32_t n_prb);

static void test_dci(void)
{
	printf("[3] C-RNTI DCI 1A: TBS table vs the UE's, argument checks, the stored grant\n");
	struct enb_dl1a_grant g = {.rnti = 0x0100};
	int bad = 0;
	for (g.itbs = 0; g.itbs <= 9; g.itbs++)
		for (g.nprb = 1; g.nprb <= 10; g.nprb++)
			bad += enb_dl1a_tbs(&g) != srsran_ra_tbs_from_idx((uint32_t)g.itbs, (uint32_t)g.nprb);
	CHECK(bad == 0, "%d C-RNTI TBS entries differ from srsRAN's", bad);
	g.itbs = 10;
	CHECK(enb_dl1a_tbs(&g) < 0, "C-RNTI I_MCS 10 (16QAM) accepted");
	g = (struct enb_dl1a_grant){.rnti = 2, .itbs = 5, .n1a = 3};
	CHECK(enb_dl1a_tbs(&g) == 224, "RA-RNTI I_TBS 5 N1A 3: %d (224)", enb_dl1a_tbs(&g));

	uint8_t msg[61] = {0};
	struct enb_dl1a_grant c = {.rnti = 0x0100, .rb_start = 32, .nprb = 4, .cce = 8, .agg = 8, .cfi = 3, .itbs = 1};
	CHECK(enb_dl1a_prepare(&m4, ENB_PCI, ENB_PHICH_RES, ENB_PHICH_EXT, 5, msg, 144, &c) == 0, "C-RNTI grant refused");
	CHECK(enb_dl1a_prepare(&m4, ENB_PCI, ENB_PHICH_RES, ENB_PHICH_EXT, 5, msg, 176, &c) < 0, "TBS mismatch accepted");
	c.rnti = 0xfff4;
	CHECK(enb_dl1a_prepare(&m4, ENB_PCI, ENB_PHICH_RES, ENB_PHICH_EXT, 5, msg, 144, &c) < 0, "RNTI 0xfff4 accepted");
	c.rnti = 0x0100;
	c.harq = 8;
	CHECK(enb_dl1a_prepare(&m4, ENB_PCI, ENB_PHICH_RES, ENB_PHICH_EXT, 5, msg, 144, &c) < 0, "HARQ 8 accepted");

	const int rc = msg4_prepare(ENB_MSG4_SF, 0x0100, ccch, ENB_MSG4_RB_START, ENB_MSG4_NPRB, ENB_MSG4_CCE, 0);
	printf("    msg4_prepare: rc %d, sf %d, TC-RNTI 0x%04x, CCE %d L%d, PRBs %d..%d, I_MCS %d (TBS %d), TPC %d, "
	       "E %d\n", rc, m4.sf, m4.g.rnti, m4.g.cce, m4.g.agg, m4.g.rb_start, m4.g.rb_start + m4.g.nprb - 1,
	       m4.g.itbs, enb_dl1a_tbs(&m4.g), m4.g.tpc, m4.pdsch_e);
	CHECK(rc == 0 && m4.g.itbs == 0 && enb_dl1a_tbs(&m4.g) == 152 && m4.g.cce == 8 && m4.g.agg == 8 &&
	      m4.g.cfi == 3 && m4.g.tpc == 1, "stored grant");
	CHECK(msg4_prepare(0, 0x0100, ccch, 24, 4, 8, 0) < 0, "Msg4 on the PBCH PRBs of subframe 0 accepted");
	CHECK(msg4_prepare(5, 0x0100, ccch, 32, 11, 8, 0) < 0, "11 PRBs accepted");
}

/* One end-to-end case: Msg4 for rnti in subframe sf (with its SI message if si, PCFICH from Msg4 if not), received by
 * the UE as want_rnti with identity id. Returns 1 when the UE accepts it with the SR config. */
static int e2e(int sf, int si, int q4, uint16_t rnti, uint16_t want_rnti, const uint8_t *id, int count,
	       struct rx *out)
{
	/* subframe 0: PRBs 32..37 (its centre PRBs carry the PBCH); q4 2: subframe 5 as enb_m4 sends it (build_live) */
	if (msg4_prepare(sf, rnti, ccch, sf ? ENB_MSG4_RB_START : 32, ENB_MSG4_NPRB, ENB_MSG4_CCE, !si) != 0 ||
	    (q4 == 2 ? build_live(1) : build_sf(sf, si, q4, &m4)) != 0)
		return -1;
	const struct rx o = ue_rx(sf, want_rnti, id, count);
	if (out) *out = o;
	return o.len == enb_dl1a_tbs(&m4.g) / 8 && o.cce == ENB_MSG4_CCE && o.match == 1 && o.setup == 1 && o.sr.sr_present &&
	       o.sr.resource == (unsigned)rrc.sr_resource && o.sr.index == (unsigned)rrc.sr_index &&
	       o.sr.transaction == (unsigned)rrc.transaction;
}

static void check_e2e(const char *name, int sf, int si, int q4, int count)
{
	struct rx o;
	const int ok = e2e(sf, si, q4, 0x0100, 0x0100, ccch, count, &o);
	printf("    %-48s %s: len %d CCE %d match %d setup %d SR %u/%u\n", name, ok == 1 ? "PASS" : "FAIL", o.len, o.cce,
	       o.match, o.setup, o.sr.resource, o.sr.index);
	CHECK(ok == 1, "%s", name);
}

static void test_e2e(int quick)
{
	printf("[4] end to end through the UE's decoder, 5 dB SNR (full capture %u words unless noted)\n",
	       ESP_SDR_SAMPLES_MAX);
	const int full = (int)ESP_SDR_SAMPLES_MAX;
	snr_db = 5.0;
	check_e2e("sf5 + SIB1", 5, 1, 0, full);
	check_e2e("sf5 + SIB1, 4-bit", 5, 1, 1, full);
	{   /* SIB1 still decodes from the same subframe (the CCE 0 DCI next to Msg4's) */
		uint8_t si[128];
		const int n = esp_sdr_si_from_capture(words, full, START_TOLD, 5, si, sizeof(si));
		printf("    SIB1 from the same capture: %d bytes\n", n);
		CHECK(n > 0, "SIB1 next to Msg4");
	}
	check_e2e("sf0 + SIB2 + MIB, 4-bit", 0, 1, 1, full);
	{
		uint8_t si[128];
		const int n = esp_sdr_si_from_capture(words, full, START_TOLD, 0, si, sizeof(si));
		printf("    SIB2 from the same capture: %d bytes\n", n);
		CHECK(n > 0, "SIB2 next to Msg4");
	}
	check_e2e("sf5 odd frame (no SIB1: Msg4 places the PCFICH)", 5, 0, 1, full);
	check_e2e("sf5 + SIB1, 4-bit, short capture (12000 words)", 5, 1, 1, 12000);
	cfo_hz = 2000.0;
	check_e2e("sf5 + SIB1, 4-bit, CFO +2000 Hz (told)", 5, 1, 1, full);
	cfo_hz = 0.0;
	cfo_err_hz = 150.0;
	check_e2e("sf5 + SIB1, 4-bit, CFO error +150 Hz (untold)", 5, 1, 1, full);
	cfo_err_hz = -150.0;
	check_e2e("sf5 + SIB1, 4-bit, CFO error -150 Hz (untold)", 5, 1, 1, full);
	cfo_err_hz = 0.0;
	for (uint16_t r = 0x0101; r <= 0x0103; r++) {   /* the other RAPIDs' TC-RNTIs (enb_m4) */
		const int ok = e2e(5, 1, 1, r, r, ccch, full, NULL);
		CHECK(ok == 1, "TC-RNTI 0x%04x", r);
	}
	printf("    TC-RNTI 0x0101..0x0103: done\n");
	check_e2e("sf5 + SIB1, stored DCI + live PDSCH overlay", 5, 1, 2, full);
	cfo_hz = 2000.0;
	check_e2e("live overlay, CFO +2000 Hz (told)", 5, 1, 2, full);
	cfo_hz = 0.0;
	cfo_err_hz = 150.0;
	check_e2e("live overlay, CFO error +150 Hz (untold)", 5, 1, 2, full);
	cfo_err_hz = 0.0;
	{   /* enb_m4's runtime path: the DCI prepared at setup for no UE, the PDSCH re-encoded for this one */
		static uint8_t work[ENB_DL1A_WORK];
		static const uint8_t none[6];
		struct rx o;
		const int ok = msg4_prepare(5, 0x0100, none, ENB_MSG4_RB_START, ENB_MSG4_NPRB, ENB_MSG4_CCE, 0) == 0 &&
			       enb_msg4_pdsch(&m4, ccch, &rrc, work) == 0 && build_live(1) == 0;
		o = ue_rx(5, 0x0100, ccch, full);
		printf("    live overlay, PDSCH re-encoded (enb_msg4_pdsch): len %d match %d setup %d\n", o.len, o.match,
		       o.setup);
		CHECK(ok && o.len == 19 && o.match == 1 && o.setup == 1, "enb_msg4_pdsch");
		uint8_t si[128];
		CHECK(esp_sdr_si_from_capture(words, full, START_TOLD, 5, si, sizeof(si)) > 0, "SIB1 next to the overlay");
		CHECK(build_live(0) == 0 && ue_rx(5, 0x0100, ccch, full).len <= 0, "the stored DCI alone decoded");
		printf("    stored DCI without the overlay: no Msg4 (as every frame without one)\n");
	}

	printf("[5] negatives\n");
	struct rx o;
	uint8_t other[6];
	memcpy(other, ccch, 6);
	other[0] ^= 0x01;
	e2e(5, 1, 1, 0x0100, 0x0100, other, full, &o);
	printf("    wrong identity: len %d match %d setup %d\n", o.len, o.match, o.setup);
	CHECK(o.len == 19 && o.match == 0 && esp_sdr_msg4_setup_request(o.pdu, (size_t)o.len, other, &o.sr) == 0,
	      "another UE's identity matched");
	e2e(5, 1, 1, 0x0100, 0x0101, ccch, full, &o);
	printf("    wrong RNTI (sent 0x0100, UE 0x0101): len %d CCE %d\n", o.len, o.cce);
	CHECK(o.len == 0 && o.cce < 0, "a Msg4 for 0x0100 decoded as 0x0101");
	int hits = 0;
	const int nn = quick ? 5 : 50;
	if (build_sf(5, 1, 1, NULL) != 0) fails++;
	for (int s = 1; s <= nn; s++) {   /* SIB1 subframe without Msg4 */
		seed = (unsigned)s;
		hits += ue_rx(5, 0x0100, ccch, full).len != 0;
	}
	seed = 1;
	printf("    no Msg4 in the subframe: %d of %d decoded\n", hits, nn);
	CHECK(hits == 0, "Msg4 decoded from a subframe without one");

	printf("[6] SNR sweep (sf5 + SIB1, 4-bit, %d seeds)\n", quick ? 3 : 20);
	const int ns = quick ? 3 : 20;
	static const double snrs[] = {-2, 0, 2, 5};
	for (unsigned k = 0; k < sizeof(snrs) / sizeof(snrs[0]); k++) {
		int ok = 0;
		snr_db = snrs[k];
		for (int s = 1; s <= ns; s++) {
			seed = (unsigned)s;
			ok += e2e(5, 1, 1, 0x0100, 0x0100, ccch, full, NULL) == 1;
		}
		int lv = 0;
		for (int s = 1; s <= ns; s++) {
			seed = (unsigned)s;
			lv += e2e(5, 1, 2, 0x0100, 0x0100, ccch, full, NULL) == 1;
		}
		printf("    %+3.0f dB: %d of %d, live overlay %d of %d\n", snrs[k], ok, ns, lv, ns);
		if (snrs[k] >= 5) CHECK(ok == ns && lv == ns, "5 dB sweep %d, %d of %d", ok, lv, ns);
	}
	snr_db = 5.0;
	seed = 1;
}

static void test_phich(void)
{
	printf("[7] PHICH for the Msg3 (PRB 4, n_DMRS 0) in subframe 0 next to SIB2 + MIB + Msg4, 4-bit, 5 dB\n");
	/* Both from srsRAN, Ng 1; another ENB_PCI needs another table */
	static const uint16_t want_own[7][3] = {{210, 414, 12}, {216, 420, 18}, {222, 426, 24}, {228, 432, 30},
						{234, 438, 36}, {240, 444, 42}, {246, 450, 48}};
	static const uint16_t srs1[7][3] = {{12, 210, 408}, {18, 216, 414}, {24, 222, 420}, {30, 228, 426},
					    {36, 234, 432}, {42, 240, 438}, {48, 246, 444}};   /* PCI 1 */
	uint16_t g_own[13][3], g1[13][3];
	struct lte_regs r_own = {.phich = g_own}, r1 = {.phich = g1};
	CHECK(lte_regs_make(ENB_PCI, 50, 2, false, &r_own) == 0 && r_own.phich_groups == 7 &&
	      !memcmp(g_own, want_own, sizeof(want_own)), "the PHICH REGs of ENB_PCI differ from this test's table");
	CHECK(lte_regs_make(1, 50, 2, false, &r1) == 0 && !memcmp(g1, srs1, sizeof(srs1)),
	      "PCI 1 PHICH REGs differ from srsRAN's");
	struct enb_phich ph;
	const int full = (int)ESP_SDR_SAMPLES_MAX;
	/* rb: the PHICH's PRB; read: the PRB the UE asks about; want: 1 ACK, 0 NACK, < 0 nothing for it */
	static const struct { int rb, ack, read, want; const char *name; } cases[] = {
		{4, 1, 4, 1, "ACK"}, {4, 0, 4, 0, "NACK"}, {-1, 0, 4, -ENOMSG, "no PHICH (DTX)"},
		{4, 1, 11, -ENOMSG, "UE asks for PRB 11 (same group, sequence 1)"},
		{4, 1, 5, -ENOMSG, "UE asks for PRB 5 (group 5)"}, {32, 1, 32, 1, "ACK, PRB 32 (sequence 4: w = j)"},
		{47, 0, 47, 0, "NACK, PRB 47 (sequence 6)"},
	};
	for (unsigned i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
		phich = NULL;
		if (cases[i].rb >= 0) {
			CHECK(enb_phich_prepare(&ph, ENB_PCI, ENB_PHICH_RES, 0, cases[i].rb, cases[i].ack) == 0, "prepare");
			phich = &ph;
		}
		struct rx o;
		const int ok = e2e(0, 1, 1, 0x0100, 0x0100, ccch, full, &o);   /* Msg4 still decodes next to it */
		float corr = 0.0f;
		const int start = esp_sdr_dl_refine_cp(words, full, START_TOLD);
		const int got = esp_sdr_phich_ack(words, full, start, 0, (unsigned)cases[i].read, &corr);
		printf("    %-46s esp_sdr_phich_ack %d (corr %+.2f), Msg4 %s\n", cases[i].name, got, (double)corr,
		       ok == 1 ? "ok" : "FAIL");
		CHECK(got == cases[i].want && ok == 1, "PHICH %s", cases[i].name);
	}
	phich = NULL;
	CHECK(enb_phich_prepare(&ph, ENB_PCI, ENB_PHICH_RES, 0, 50, 1) < 0, "PRB 50 accepted");
}

static void test_dci0(void)
{
	printf("[9] DCI 0 (UL grant to C-RNTI 0x0100) in subframe 2, control region only (silent from symbol 3), 4-bit,\n"
	       "    through the UE's esp_sdr_ul_grant_from_capture; subframe 2 is MBSFN, so CFI <= 2 (36.211 6.7-1)\n");
	static const struct { int rb, nprb, mcs, ndi, tpc, cce, agg, cfi; uint16_t ask; int want; } cases[] = {
		{4, 7, 10, 1, 1, 8, 8, 2, 0x0100, 1},   /* the on-air grant: CFI 2 (MBSFN), common SS CCE 8 L8 */
		{4, 7, 10, 0, 3, 0, 4, 1, 0x0100, 1},   /* CFI 1 (one control symbol), CCE 0 L4 */
		{4, 7, 10, 1, 1, 8, 8, 3, 0x0100, 1}, {4, 7, 10, 1, 1, 0, 4, 3, 0x0100, 1},
		{40, 2, 0, 1, 2, 12, 4, 3, 0x0100, 1}, {4, 7, 10, 1, 1, 8, 8, 2, 0x0101, 0},
	};
	const int full = (int)ESP_SDR_SAMPLES_MAX;
	for (unsigned i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
		const struct enb_dl1a_grant g = {.rnti = 0x0100, .rb_start = cases[i].rb, .nprb = cases[i].nprb,
						 .cce = cases[i].cce, .agg = cases[i].agg, .cfi = cases[i].cfi, .itbs = cases[i].mcs,
						 .pcfich = 1, .ndi = cases[i].ndi, .tpc = cases[i].tpc, .ul = 1};
		static struct enb_dl1a d0;
		struct esp_sdr_ul_grant got = {0};
		int rc = enb_dl1a_prepare(&d0, ENB_PCI, ENB_PHICH_RES, ENB_PHICH_EXT, 2, NULL, 0, &g) == 0 &&
			 build_sf(2, 0, 1, &d0) == 0 ? 0 : -1;
		/* On air from the subframe start through symbol 2 (silent): the UE's control FFTs need ~20 us past symbol 1
		 * (a cut right after it: 1 of 5 here). */
		const int ctrl = 8583;   /* (2208 + 2 x 2192) Ts at 40 MS/s */
		memset(iq + 2 * ctrl, 0, sizeof(int16_t) * 2 * (ENB_SF_OUT - ctrl));
		if (rc == 0) {
			capture(full);
			esp_sdr_dl_set_cfo((float)cfo_hz);
			rc = esp_sdr_ul_grant_from_capture(words, full, START_TOLD, 2, cases[i].ask, &got);
		}
		const int ok = cases[i].want ? rc == 1 && got.riv == enb_riv(50, cases[i].rb, cases[i].nprb) &&
						   got.mcs == cases[i].mcs && got.ndi == cases[i].ndi &&
						   got.tpc == cases[i].tpc && got.cce == cases[i].cce &&
						   (got.aggregation == cases[i].agg || got.aggregation == 8) && !got.dmrs	/* L4 beside empty CCEs passes as L8 now and then */ && !got.cqi && !got.hopping
					     : rc == 0;
		printf("    CFI %d PRBs %2d+%d I_MCS %2d NDI %d TPC %d CCE %2d L%d, UE asks 0x%04x: %d (riv %u mcs %u ndi %u "
		       "tpc %u cce %u L%u) %s\n", cases[i].cfi, cases[i].rb, cases[i].nprb, cases[i].mcs, cases[i].ndi,
		       cases[i].tpc, cases[i].cce, cases[i].agg, cases[i].ask, rc, got.riv, got.mcs, got.ndi, got.tpc, got.cce,
		       got.aggregation, ok ? "ok" : "FAIL");
		CHECK(ok, "DCI 0 case %u", i);
	}
}

/* SIB1 names the first card's PLMN (enb_m4_set_sub -> enb_beacon_set_plmn); run.sh reads the lines with tshark. */
static void test_sib1_plmn(void)
{
	static const uint8_t plmn[2][3] = {{0x99, 0xf9, 0x07}, {0x00, 0xf1, 0x10}};
	printf("[10] SIB1 with the card's PLMN\n");
	for (int i = 0; i < 2; i++) {
		uint8_t m[ENB_SIB1_TBS / 8];
		char tag[24];
		enb_beacon_set_plmn(plmn[i]);
		const int bits = enb_sib1_message(&enb_beacon_sib1_info, m);
		snprintf(tag, sizeof(tag), "sib1 %03d-%02d: ", enb_beacon_sib1_info.mcc, enb_beacon_sib1_info.mnc);
		hex(tag, m, (bits + 7) / 8);
		CHECK(bits > 0 && enb_beacon_sib1_info.mcc == (i ? 1 : 999) && enb_beacon_sib1_info.mnc == (i ? 1 : 70), "SIB1 PLMN %d", i);
	}
}

/* A block of user data: TBS 1224 on 12 PRBs, as enb_m4's make_block, next to SIB1; read by the phone's decoder. */
static void test_big(int quick)
{
	static uint8_t pdu[153], got[200], space[128 * 1024] __attribute__((aligned(16)));
	const struct enb_dl1a_grant g = {.rnti = 0x0100, .rb_start = 19, .nprb = 12, .cce = ENB_MSG4_CCE, .agg = 8,
					 .cfi = ENB_SI_CFI, .itbs = 6, .tpc = 1, .ndi = 1};
	const int ns = quick ? 3 : 20;
	printf("[9] 153 bytes on 12 PRBs\n");
	for (int snr = 4; snr <= 16; snr += 4) {
		int ok = 0;
		snr_db = snr;
		for (int k = 1; k <= ns; k++) {
			struct esp_sdr_dl_assignment a = {0};
			for (unsigned i = 0; i < sizeof(pdu); i++) pdu[i] = (uint8_t)(rand() >> 7);
			seed = (unsigned)k;
			if (enb_dl1a_prepare(&m4, ENB_PCI, ENB_PHICH_RES, ENB_PHICH_EXT, 5, pdu, 1224, &g) || build_live(1)) break;
			capture(RX_WORDS);
			esp_sdr_dl_set_cfo((float)cfo_hz);
			ok += esp_sdr_dl_crnti_decode(words, RX_WORDS, esp_sdr_dl_refine_cp(words, RX_WORDS, START_TOLD), 5, 0x0100, got,
						      sizeof(got), &a, space, sizeof(space)) == 153 && !memcmp(got, pdu, 153);
		}
		printf("    %+3d dB: %d of %d\n", snr, ok, ns);
		CHECK(snr < 12 || ok == ns, "%d dB: %d of %d", snr, ok, ns);
	}
	snr_db = 5.0;
	seed = 1;
}

int main(int argc, char **argv)
{
	const int quick = argc > 1 && !strcmp(argv[1], "quick");
	if (rx_init() != 0) return 1;
	/* The S3 UE's RRCConnectionRequest: randomValue identity, mo-Signalling (lte_phy mac_pdu.c). */
	esp_sdr_msg3_request(ccch, (const uint8_t[5]){0x1a, 0x2b, 0x3c, 0x4d, 0x5e});
	hex("msg3 ccch: ", ccch, 6);
	test_rrc();
	test_pdu();
	test_dci();
	test_e2e(quick);
	test_phich();
	test_dci0();
	test_big(quick);
	test_sib1_plmn();   /* last: leaves 001-01 */
	printf("\n%s  (%d checks failed)\n", fails ? "MSG4: FAIL" : "MSG4: PASS", fails);
	return fails ? 1 : 0;
}
