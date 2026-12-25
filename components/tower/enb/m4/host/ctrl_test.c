/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* enb_ctrl.c (a control region built at run time) against enb_build_window_cb's stored form and through the S3 UE's
 * decoder, on rx_host.c's tower and UE models.
 *   ctrl_test [dir]   all cases; with dir, also each clean subframe as dir/<name>.nib (4-bit samples) */
#include "rx_host.h"
#include "enb_ctrl.h"
#ifdef PIE_S   /* the -m32 build */
#include "pie_emu.h"
#endif

static uint8_t nib[ENB_SF_OUT], work[ENB_CTRL_WORK] __attribute__((aligned(16)));
static float gf[2 * ENB_FFT];
static struct enb_dl1a sib1, dci;
static const char *dir;

static int put_dci(const void *ctx, int l, float *grid) { (void)ctx; return l < dci.g.cfi && enb_dl1a_symbol(&dci, l, grid); }

/* Subframe sf into nib[] with the stored builder, the phone's DCI too when with; returns its gain (mult). */
static float stored(int sf, int with)
{
	struct enb_beacon b = enb_beacon_ctx(&cell, sf, sf == 5 ? &sib1 : NULL, gf);
	float pk = 0.0f;
	b.more = put_dci;   /* the peak always with it, as enb_stream's */
	enb_build_window_cb(&cell, sf, 0, ENB_SF_OUT, enb_beacon_provider, &b, 0.0f, &pk, NULL);
	b.more = with ? put_dci : NULL;
	store(sf, enb_beacon_provider, &b, 7.0f / pk, nib);
	return 7.0f / pk;
}

static void dump(const char *name)
{
	char path[200];
	snprintf(path, sizeof(path), "%s/%s.nib", dir ? dir : "", name);
	FILE *f = dir ? fopen(path, "wb") : NULL;
	if (f) fwrite(nib, 1, sizeof(nib), f), fclose(f);
}

/* The built region over the stored one; the share of samples equal to the stored builder's in *same. */
static int splice(int sf, const struct enb_dl1a_grant *g, int n, double *same)
{
	static uint8_t ref[ENB_SF_OUT];
	const int len = ENB_CTRL_LEN(g[0].cfi);
	int eq = 0;
	const float mult = stored(sf, 1);
	memcpy(ref, nib, sizeof(ref));
	stored(sf, 0);
	const int rc = enb_ctrl_build(ENB_PCI, sf, g, n, mult, nib, len, work);
	for (int j = 0; j < len; j++) eq += nib[j] == ref[j];
	*same = 100.0 * eq / len;
	return rc;
}

#ifdef PIE_S
/* enb_ctrl_pie.S in the interpreter of pie/host against the C reference: random jobs, saturating and not. */
static void test_resamp(void)
{
	static int16_t taps[125 * 8] __attribute__((aligned(16)));
	int bad = 0;
	struct pie_emu_stats st = {0};
	long words = 0;
	for (int t = 0; t < 2000; t++) {
		const int n = 1 + (int)((unsigned)random() % 125), sh = (int)((unsigned)random() % 10), off = (int)((unsigned)random() % 8);
		int16_t *x = malloc(sizeof(int16_t) * 2 * (size_t)(off + 48 + 24));   /* n * 48 / 125 + 8, and the load past them */
		uint8_t a[126], b[126];
		for (int i = 0; i < 2 * (off + 48 + 24); i++) x[i] = (int16_t)((int16_t)random() >> sh);
		for (int i = 0; i < 8 * n; i++) taps[i] = (int16_t)(unsigned)random();
		memset(a, 0x5a, sizeof(a));
		memset(b, 0x5a, sizeof(b));
		struct enb_ctrl_resamp_job job = {x + 2 * off, taps, a, (uint32_t)n, (int)((unsigned)random() % 125), 1 + (int)((unsigned)random() % 2000)};
		enb_ctrl_resamp_core(&job);
		job.dst = b;
		pie_emu_call("enb_ctrl_resamp_core", (uint32_t)(uintptr_t)&job, &st);
		bad += memcmp(a, b, sizeof(a)) != 0;
		words += n;
		free(x);
	}
	printf("resampler: 2000 jobs, %d differ %s; %.1f cycles an output\n", bad, bad ? "FAIL" : "OK", (double)st.cycles / words);
	CHECK(bad == 0, "the kernel differs from its C reference");
}
#endif

int main(int argc, char **argv)
{
	static const uint16_t rntis[2] = {0x0100, 0x0101};
	const int full = (int)ESP_SDR_SAMPLES_MAX;
#ifdef PIE_S
	if (pie_emu_load(PIE_S) != 0) return 2;
	test_resamp();
#endif
	dir = argc > 1 ? argv[1] : NULL;
	if (rx_init() != 0) return 2;
	esp_sdr_msg3_request(ccch, (const uint8_t[5]){0x1a, 0x2b, 0x3c, 0x4d, 0x5e});
	enb_rrc_sr(12, 0, 10, 1, &rrc);
	enb_beacon_sib1(&sib1, &cell);
	double same;

	printf("[1] subframe 2: DCI 0 at CCE 8 L8 and CCE 8 L4, CFI 2, 0 dB, the UE's decoder\n");
	static const struct { int rb, nprb, mcs; } ul[2] = {{20, 8, 10}, {40, 3, 5}};
	for (int k = 0; k < 32; k++) {   /* RNTI, NDI, size, TPC, aggregation */
		const struct enb_dl1a_grant g = {.rnti = rntis[k & 1], .rb_start = ul[k >> 2 & 1].rb, .nprb = ul[k >> 2 & 1].nprb,
						 .cce = 8, .agg = k & 16 ? 4 : 8, .cfi = 2, .itbs = ul[k >> 2 & 1].mcs, .pcfich = 1,
						 .ndi = k >> 1 & 1, .tpc = (k >> 3 & 1) * 3 ^ (k >> 1 & 1), .ul = 1};
		struct esp_sdr_ul_grant got = {0}, no = {0};
		CHECK(enb_dl1a_prepare(&dci, ENB_PCI, ENB_PHICH_RES, ENB_PHICH_EXT, 2, NULL, 0, &g) == 0 &&
		      splice(2, &g, 1, &same) == 0 && same > 97.0, "build %d: %.1f %% as stored", k, same);
		char name[60];
		snprintf(name, sizeof(name), "sf2_%04x_n%d_rb%d_%d_m%d_t%d_L%d", g.rnti, g.ndi, g.rb_start, g.nprb, g.itbs, g.tpc, g.agg);
		memset(nib + ENB_CTRL_LEN(2), 0, sizeof(nib) - ENB_CTRL_LEN(2));   /* silent after it, as enb_stream sends it */
		dump(name);
		unstore(nib, 280.0f);
		snr_db = 0.0;
		seed = (unsigned)k + 1;
		capture(full);
		const int rc = esp_sdr_ul_grant_from_capture(words, full, START_TOLD, 2, g.rnti, &got);
		const int other = esp_sdr_ul_grant_from_capture(words, full, START_TOLD, 2, rntis[~k & 1], &no);
		CHECK(rc == 1 && got.riv == enb_riv(50, g.rb_start, g.nprb) && got.mcs == g.itbs && got.ndi == g.ndi &&
		      got.tpc == g.tpc && got.cce == g.cce && other == 0,   /* the level is ambiguous: repetition */
		      "%s: rc %d, riv %u mcs %u ndi %u tpc %u CCE %u L%u, other RNTI %d", name, rc, got.riv, got.mcs, got.ndi, got.tpc, got.cce,
		      got.aggregation, other);
	}
	printf("    32 grants: 2 RNTIs x 2 NDIs x 2 sizes x 2 TPCs x 2 aggregations, last %.1f %% equal to the stored builder's\n", same);

	printf("[2] subframe 5: SIB1's DCI and the phone's DCI 1A (CFI 3) over the stored subframe, its PDSCH from the overlay\n");
	const struct enb_dl1a_grant si = sib1.g;
	for (int k = 0; k < 8; k++) {   /* RNTI, NDI, PDSCH size */
		CHECK(msg4_prepare(5, rntis[k & 1], ccch,
				       k & 4 ? 24 : ENB_MSG4_RB_START, k & 4 ? 4 : ENB_MSG4_NPRB, ENB_MSG4_CCE, 0) == 0, "Msg4");
		dci = m4;
		dci.g.ndi = k >> 1 & 1;
		dci.g.harq = k;
		const struct enb_dl1a_grant g[2] = {si, dci.g};
		enb_dl1a_pdcch(&dci.g, ENB_PCI, 5, dci.pcfich, dci.pdcch);
		CHECK(splice(5, g, 2, &same) == 0 && same > 97.0, "build %d: %.1f %% as stored", k, same);
		char name[60];
		snprintf(name, sizeof(name), "sf5_%04x_n%d_rb%d_%d_m%d_h%d", dci.g.rnti, dci.g.ndi, dci.g.rb_start, dci.g.nprb, dci.g.itbs,
			 dci.g.harq);
		dump(name);
		const float pk = 7.0f / stored(5, 1);   /* nib is rebuilt below */
		int ok[2] = {0, 0}, sib = 0;
		for (int with = 1; with >= 0; with--) {   /* the frame of a block, then an idle frame: the stored subframe alone */
			static float lw[2 * 512];
			struct enb_pbch_live lv;
			int16_t lut[16];
			store_lut((float)cell.peak, lut);
			if (with) splice(5, g, 2, &same);
			else stored(5, 0);
			CHECK(enb_live_init(&lv, ENB_MSG4_LIVE_L0, ENB_MSG4_LIVE_N, ENB_MSG4_LIVE_MASK, ENB_PCI, (float)cell.peak / pk) == 0 &&
			      enb_live_set(&lv, enb_dl1a_band, &m4, lw) == 0, "overlay");
			enb_pbch_live_mix_i16(&lv, 0, ENB_SF_OUT - 2 * ENB_ST_SYM_WORDS, nib, lut, 511, iq);
			memset(iq + 2 * (ENB_SF_OUT - 2 * ENB_ST_SYM_WORDS), 0, sizeof(int16_t) * 4 * ENB_ST_SYM_WORDS);
			enb_pbch_live_free(&lv);
			snr_db = 5.0;
			seed = (unsigned)k + 1;
			const struct rx o = ue_rx(5, rntis[k & 1], ccch, full);
			uint8_t msg[128];
			ok[with] = o.len > 0 && o.match == 1 && o.setup == 1 && o.cce == ENB_MSG4_CCE;
			sib += esp_sdr_si_from_capture(words, full, START_TOLD, 5, msg, sizeof(msg)) > 0;
			if (with) CHECK(ue_rx(5, rntis[~k & 1], ccch, full).len <= 0, "%s decoded by the other RNTI", name);
		}
		CHECK(ok[1] && !ok[0] && sib == 2, "%s: block %d, idle frame %d, SIB1 %d of 2", name, ok[1], ok[0], sib);
	}
	printf("    8 blocks: 2 RNTIs x 2 NDIs x 2 sizes; idle frames carry no DCI for the phone; SIB1 in all; last %.1f %% equal\n", same);

	struct enb_dl1a_grant two[2] = {si, si};
	two[1].cfi = 2;
	CHECK(enb_ctrl_build(ENB_PCI, 5, two, 2, 1.0f, nib, 100, work) < 0 && enb_ctrl_build(ENB_PCI, 5, two, 3, 1.0f, nib, 100, work) < 0 &&
	      enb_ctrl_build(ENB_PCI + 1, 5, two, 1, 1.0f, nib, 100, work) < 0, "bad arguments accepted");
	printf("CTRL: %s  (%d checks failed)\n", fails ? "FAIL" : "PASS", fails);
	return fails != 0;
}
