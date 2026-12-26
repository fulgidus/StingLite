/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The tower's downlink through the S3 phone's real decoder, at 5 dB SNR: MIB, SIB1, SIB2; the fill subframes; the live
 * PBCH (the SFN counts); the Random Access Response. Built with -m32, so that the decoder's memory is laid out as on
 * the S3, in the S3's 27 KB arena. */
#include "rx_host.h"
#include "enb_fill.h"
#include "enb_rar.h"
#include "scan.h"   /* apps/cell_scan: sib1_cell() */

#define START 312   /* cell_scan's capture: about 20 us before the subframe */

static void lte_scan_capture(void)
{
	rx_w0 = START * 25.0 / 24.0;
	capture(RX_WORDS);
	rx_w0 = 2760.0;
	esp_sdr_dl_set_cfo(0.0f);
}

/* The SFN of iq's MIB, -1 without one. */
static int sfn_of(struct esp_sdr_mib *m)
{
	lte_scan_capture();
	return esp_sdr_mib_decode(words, RX_WORDS, START, m) == 1 ? m->sfn : -1;
}

static void test_si(void)
{
	struct esp_sdr_mib m;
	struct sib1_info s1 = {0};
	struct esp_sdr_sib2_rach r = {0};
	uint8_t msg[128];
	CHECK(build_sf(0, 1, 1, NULL) == 0 && sfn_of(&m) == 0 && m.nprb == 50 && m.ports == 2 && m.phich_res == 2, "MIB");
	int n = esp_sdr_si_from_capture(words, RX_WORDS, START, 0, msg, sizeof(msg));
	CHECK(n > 0 && esp_sdr_sib2_parse(msg, (size_t)n, &r) == 0 && r.prach_index == 3 && r.root == 128 && r.zcz == 5 &&
	      r.prach_rb == 4 && r.n1pucch == 12, "SIB2, %d bytes", n);
	CHECK(build_sf(5, 1, 1, NULL) == 0, "subframe 5");
	lte_scan_capture();
	n = esp_sdr_si_from_capture(words, RX_WORDS, START, 5, msg, sizeof(msg));
	CHECK(n > 0 && sib1_cell(msg, n, &s1, NULL) == 0 && s1.band == 1 && s1.tac == 1, "SIB1, %d bytes", n);
	printf("system information: MIB, SIB1, SIB2\n");
}

/* Subframes 1..4, 6..9 at one gain: the CRS and the PCFICH are this subframe's; the MBSFN region is empty. */
static void test_fill(void)
{
	static uint8_t nib[ENB_SF_OUT];
	static const int cl[4] = {0, 4, 7, 11};
	struct enb_fill c;
	float top = 0.0f, pk, least = 1.0f, metric;
	for (int sf = 1; sf <= 9; sf++)
		if (enb_fill_ctx(&c, &cell, sf) == 0 &&
		    enb_build_window_cb(&cell, sf, 0, ENB_SF_OUT, enb_fill_provider, &c, 0.0f, &pk, NULL) == 0 && pk > top) top = pk;
	for (int sf = 1; sf <= 9; sf++) {
		if (enb_fill_ctx(&c, &cell, sf) != 0) continue;	/* 5 */
		store(sf, enb_fill_provider, &c, 7.0f / top, nib);
		unstore(nib, (float)cell.peak);
		lte_scan_capture();
		for (int k = 0; k < 4; k++) {
			const float own = crs_coherence(START, cl[k], sf);
			float other = -2.0f;
			for (int s = 0; s < 10; s++) if (s != sf) other = fmaxf(other, crs_coherence(START, cl[k], s));
			const bool there = k == 0 || sf == 4 || sf == 9;
			CHECK(there ? own > other && own >= 0.8f : own <= 0.3f, "sf %d CRS symbol %d: own %.3f, other %.3f", sf, cl[k],
			      own, other);
			if (there) least = fminf(least, own);
		}
		int cfi = 0;
		CHECK(esp_sdr_pcfich(words, RX_WORDS, START, sf, &cfi, &metric) == 0 && cfi == 1 && metric >= 0.8f, "sf %d PCFICH: %d %.3f",
		      sf, cfi, metric);
	}
	printf("fill subframes: 8, least CRS coherence %.3f\n", least);
}

/* Subframe 0 stored without its PBCH (sfn -1) plus the live PBCH, as enb_stream sends it. */
static void test_pbch(void)
{
	static uint8_t nib[ENB_SF_OUT];
	static float gf[2 * ENB_FFT];
	static const int sfns[] = {0, 1, 2, 3, 4, 5, 6, 7, 37, 254, 255, 256, 257, 511, 512, 1020, 1021, 1022, 1023, 777, 777, 777};
	const int count = sizeof(sfns) / sizeof(sfns[0]);
	struct enb_dl1a si;
	struct esp_sdr_mib m;
	struct enb_pbch_live lv;
	int16_t lut[16];
	float p0, p5, pk, base;
	int got;
	CHECK(enb_beacon_sib1(&si, &cell) == 0, "SIB1");
	struct enb_beacon c = enb_beacon_ctx(&cell, 0, NULL, gf), c5 = enb_beacon_ctx(&cell, 5, &si, gf);
	enb_build_window_cb(&cell, 0, 0, ENB_SF_OUT, enb_beacon_provider, &c, 0.0f, &p0, NULL);
	enb_build_window_cb(&cell, 5, 0, ENB_SF_OUT, enb_beacon_provider, &c5, 0.0f, &p5, NULL);
	for (int sfn = 0; sfn <= 517; sfn += 517) {	/* The whole subframe built at once */
		c.sfn = sfn;
		enb_build_window_cb(&cell, 0, 0, ENB_SF_OUT, enb_beacon_provider, &c, 0.0f, &pk, NULL);
		store(0, enb_beacon_provider, &c, 7.0f / pk, nib);
		unstore(nib, (float)cell.peak);
		CHECK((got = sfn_of(&m)) == sfn, "reference SFN %d: %d", sfn, got);
	}
	c.sfn = -1;
	enb_build_window_cb(&cell, 0, 0, ENB_SF_OUT, enb_beacon_provider, &c, 0.0f, &base, NULL);
	store(0, enb_beacon_provider, &c, 7.0f / base, nib);
	const float gain = (float)cell.peak / fmaxf(p0, p5);
	const struct enb_mib mib = {.nprb = 50, .phich_ext = ENB_PHICH_EXT, .phich_res = ENB_PHICH_RES, .ports = 2};
	store_lut(gain * base, lut);
	CHECK(enb_pbch_live_init(&lv, NULL, &mib, ENB_PCI, gain) == 0, "live PBCH");
	enb_pbch_live_mix_i16(&lv, 0, ENB_SF_OUT, nib, lut, 511, iq);
	CHECK((got = sfn_of(&m)) == -1, "the stored part alone has a MIB, SFN %d", got);
	for (int k = 0; k < count; k++) {
		seed = k < count - 3 ? 1 : (unsigned)(k - count + 5);
		CHECK(enb_pbch_live_set_sfn(&lv, sfns[k]) == 0, "SFN %d", sfns[k]);
		enb_pbch_live_mix_i16(&lv, 0, ENB_SF_OUT, nib, lut, 511, iq);
		CHECK((got = sfn_of(&m)) == sfns[k], "live SFN %d: %d", sfns[k], got);
	}
	seed = 1;
	enb_pbch_live_free(&lv);
	printf("live PBCH: %d SFNs, 2 references, none without it\n", count);
}

/* A RAR for RAPIDs 10.. (TA 3.., TC-RNTI 0x46..) as the UE captures and reads it (rach_capture_response, then
 * rach_schedule_msg3's checks): a short capture of subframe 5, a whole one of the others. In subframe 5 SIB1 decodes next
 * to it. */
static bool rar(int sf, int si, int q4, int rb, int nprb, int cce, int n, unsigned rapid)
{
	const int32_t grant = enb_rar_ul_grant(50, 12, 3, 0, 3, 0, 0);
	struct enb_rar_entry e[8];
	struct enb_dl1a dl;
	uint8_t pdu[ESP_SDR_RAR_CODEBLOCK_BYTES], msg[128];
	struct esp_sdr_rar got[ESP_SDR_RAR_MAX_RESPONSES];
	unsigned backoff = 0;
	for (int i = 0; i < n; i++)
		e[i] = (struct enb_rar_entry){.rapid = 10U + (unsigned)i, .ta = 3U + (unsigned)i, .ul_grant = (uint32_t)grant,
					      .tc_rnti = (uint16_t)(0x46 + i)};
	if (enb_rar_prepare(&dl, ENB_PCI, ENB_PHICH_RES, ENB_PHICH_EXT, sf, enb_ra_rnti(1), e, n, rb, nprb, cce, !si) != 0 ||
	    build_sf(sf, si, q4, &dl) != 0) return false;
	const int count = sf == 5 ? 16 * (80 + 100 + 440) : RX_WORDS;
	capture(count);
	esp_sdr_dl_set_cfo((float)cfo_hz);
	const int len = esp_sdr_rar_from_ra_capture(words, count, START_TOLD, sf, 2, pdu, sizeof(pdu));
	bool mine = false, ok = len > 0 && esp_sdr_rar_parse_with_backoff(pdu, (size_t)len, got, ESP_SDR_RAR_MAX_RESPONSES, &backoff) == n;
	for (int i = 0; ok && i < n; i++) {
		const unsigned k = got[i].rapid - 10U;
		ok = k < (unsigned)n && got[i].timing_advance == 3U + k && got[i].temp_crnti == 0x46U + k && got[i].ul_grant == (uint32_t)grant;
		mine = mine || got[i].rapid == rapid;
	}
	if (ok && si && sf == 5) {
		capture(RX_WORDS);
		ok = esp_sdr_si_from_capture(words, RX_WORDS, START_TOLD, 5, msg, sizeof(msg)) > 0;
	}
	return ok && mine;
}

static void test_rar(void)
{
	static const struct { const char *name; int sf, si, q4, rb, nprb, cce, n; double cfo, err; } c[] = {
		{"sf5 + SIB1", 5, 1, 0, 28, 4, 8, 1, 0, 0}, {"sf5 + SIB1, 4-bit", 5, 1, 1, 28, 4, 8, 1, 0, 0},
		{"sf6", 6, 0, 0, 28, 4, 8, 1, 0, 0}, {"sf6, 4-bit", 6, 0, 1, 28, 4, 8, 1, 0, 0},
		{"sf0 + SIB2, 4-bit (enb_m4)", 0, 1, 1, 28, 4, 8, 1, 0, 0}, {"sf6, 4 entries", 6, 0, 0, 28, 4, 8, 4, 0, 0},
		{"sf5 + SIB1, 4 entries on 8 PRBs", 5, 1, 0, 28, 8, 8, 4, 0, 0}, {"sf5, PRBs 4..7", 5, 1, 0, 4, 4, 8, 1, 0, 0},
		{"sf5 odd frame: no SIB1, CCE 0, PCFICH", 5, 0, 0, 28, 4, 0, 1, 0, 0},
		{"sf5, CFO +2000 Hz (told)", 5, 1, 0, 28, 4, 8, 1, 2000, 0},
		{"sf5, CFO error +150 Hz", 5, 1, 0, 28, 4, 8, 1, 0, 150}, {"sf5, CFO error -150 Hz", 5, 1, 0, 28, 4, 8, 1, 0, -150},
	};
	const int count = sizeof(c) / sizeof(c[0]);
	for (int i = 0; i < count; i++) {
		cfo_hz = c[i].cfo;
		cfo_err_hz = c[i].err;
		CHECK(rar(c[i].sf, c[i].si, c[i].q4, c[i].rb, c[i].nprb, c[i].cce, c[i].n, 10), "RAR %s", c[i].name);
	}
	cfo_hz = cfo_err_hz = 0.0;
	CHECK(!rar(5, 1, 0, 28, 4, 8, 1, 11), "RAR for RAPID 10 taken for 11");
	printf("RAR: %d cases, another RAPID's not taken\n", count);
}

int main(void)
{
	if (rx_init() != 0) return 2;
	snr_db = 5.0;
	test_si();
	test_fill();
	test_pbch();
	test_rar();
	printf("DL: %s (%d checks failed)\n", fails ? "FAIL" : "PASS", fails);
	return fails != 0;
}
