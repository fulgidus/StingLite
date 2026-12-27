/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Host check of the stream prototype's store and stager (enb_stream.c, #included for its statics), per mode:
 *  1. the runs hold every non-zero 4-bit sample of a fresh build of each subframe (nothing cut away);
 *  2. 60+ slots staged into three fake banks (garbage at start) equal, bank by bank, the subframe they carry;
 *  3. stored bytes, allocations, and the words zeroed / expanded per subframe, priced at scalar and PIE rates.
 * Build and run: ../../host/run.sh stream */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

/* Count the store's allocations (only enb_stream.c's calls go through these). */
static size_t live_bytes, live_blocks, est_heap;
static void *test_malloc(size_t n)
{
	size_t *p = (size_t *)malloc(n + sizeof(size_t));
	if (!p) return NULL;
	p[0] = n;
	live_bytes += n;
	live_blocks++;
	est_heap += ((n + 3U) & ~(size_t)3U) + 8U;   /* ESP-IDF TLSF: 4-byte granule, ~8 bytes a block */
	return p + 1;
}
static void test_free(void *v)
{
	if (!v) return;
	size_t *p = (size_t *)v - 1;
	live_bytes -= p[0];
	live_blocks--;
	est_heap -= ((p[0] + 3U) & ~(size_t)3U) + 8U;
	free(p);
}
#define malloc test_malloc
#define free test_free
#include "../enb_stream.c"
#include "../../enb_fill.c"
#undef malloc
#undef free

/* ---- stand-ins for the S3 pieces enb_stream.c links against ---------------------------------------------- */

uint64_t sdr_cycles64(void)
{
	struct timespec ts;
	clock_gettime(CLOCK_MONOTONIC, &ts);
	return (uint64_t)ts.tv_sec * 240000000ULL + (uint64_t)ts.tv_nsec * 240ULL / 1000ULL;
}
uint32_t sdr_cycles32(void) { return (uint32_t)sdr_cycles64(); }
void *sdr_malloc(size_t n) { return malloc(n); }
int sdr_console_printf(const char *fmt, ...)
{
	va_list ap;
	va_start(ap, fmt);
	int n = vprintf(fmt, ap);
	va_end(ap);
	return n;
}
int esp_sdr_tx_set_gain(int index) { (void)index; return 0; }
int32_t esp_sdr_get_freq_corr_ppb(void) { return 0; }
int esp_sdr_tx_loop_begin_on(enum esp_sdr_rate rate, uint32_t mhz) { (void)rate; (void)mhz; return -ENOSYS; }
uint32_t *esp_sdr_tx_loop_buf(int bank, size_t *words) { (void)bank; *words = 0; return NULL; }
void esp_sdr_tx_cpu_own(void) {}
void esp_sdr_tx_loop_end(void) {}
int esp_sdr_tx_fire_stream(const size_t counts[3], uint32_t target_cycle, esp_sdr_tx_slot_fn_t fn, void *user,
			   struct esp_sdr_tx_stream_stats *stats)
{
	(void)counts; (void)target_cycle; (void)fn; (void)user; (void)stats;
	return -ENOSYS;
}

/* ---- checks ------------------------------------------------------------------------------------------------ */

static uint32_t banks[3][16384];
static uint8_t dense[ENB_SF_OUT];

/* The subframe as stored: runs back to dense bytes (0 elsewhere). */
static void runs_dense(const struct st_sf *s, uint8_t *out)
{
	memset(out, 0, ENB_SF_OUT);
	for (int k = 0; k < s->n; k++) memcpy(out + s->run[k].first, s->run[k].data, s->run[k].count);
}

/* Fresh build of subframe sf at mult, compared with its runs: count of samples that differ. The store holds its
 * first np pieces (a CRS subframe's symbols 0 and 4) and nothing after. */
static int check_runs(const struct enb_cell *cell, int sf, enb_grid_fn fn, void *ctx, float mult, int np)
{
	int16_t iq[2 * ST_PIECE];
	int bad = 0;

	runs_dense(g_sf[sf], dense);
	for (int p = 0; p < ST_PIECES; p++) {
		if (enb_build_window_cb(cell, sf, p * ST_PIECE, ST_PIECE, fn, ctx, mult, NULL, iq) != 0) return -1;
		for (int j = 0; j < ST_PIECE; j++) {
			const uint8_t b = (uint8_t)(((unsigned)iq[2 * j] & 0xfU) | (((unsigned)iq[2 * j + 1] & 0xfU) << 4));
			bad += dense[p * ST_PIECE + j] != (p < np ? b : 0U);
		}
	}
	return bad;
}

/* A stand-in for enb_m4's RAR: one RE in the control region (symbol 0) and one in the PDSCH (symbol 5). */
static int test_more(const void *ctx, int l, float *grid)
{
	(void)ctx;
	if (l != 0 && l != 5) return 0;
	grid[2 * 40] += 0.7f;
	return 1;
}

/* enb_m4's DCIs: a block's (DCI 1A to the C-RNTI, subframe 5: in the store only for the cell's gain) and an uplink
 * grant (DCI 0, subframe 2, an MBSFN control region of 2 symbols); m4/host/ctrl_test.c proves that a UE decodes them. */
static struct enb_dl1a dci5, dci2;
static int test_dci5(const void *ctx, int l, float *grid) { (void)ctx; return l < dci5.g.cfi && enb_dl1a_symbol(&dci5, l, grid); }
static int test_dci2(const void *ctx, int l, float *grid) { (void)ctx; return l < dci2.g.cfi && enb_dl1a_symbol(&dci2, l, grid); }

/* The control region built at run time: sf's, of d, in the runs of s (g_sf5_data, g_sf2). As a fresh build of the
 * stored kind with the DCI at subframe 5's gain (but for a rounding step: 97 % of the samples, as ctrl_test), then
 * subframe 5's own runs (rest), or silence. */
static int check_ctrl(const struct enb_cell *cell, int sf, const struct enb_dl1a *d, enb_more_fn more, const struct st_sf *s,
		      const struct st_sf *rest, struct enb_dl1a *si)
{
	static uint8_t work[ENB_CTRL_WORK] __attribute__((aligned(16))), tail[ENB_SF_OUT];
	static float gf[2 * ENB_FFT];
	int16_t iq[2 * ST_PIECE];
	const int len = ENB_CTRL_LEN(d->g.cfi);
	int eq = 0, after = 0;
	struct enb_beacon c = enb_beacon_ctx(cell, sf, si, gf);
	c.more = more;
	struct st_ctrl *own = &g_ctrl[sf == 5 ? d->g.ndi : 2];   /* on the S3 enb_stream_sf5_live allocates these */
	if (!own->data) own->data = test_malloc((size_t)ENB_CTRL_LEN(ENB_SI_CFI));
	*(sf == 5 ? g_sf5_data : g_sf2)->run = (struct st_run){0, (uint16_t)len, own->data};
	if (enb_stream_ctrl(sf, &d->g, work) != 0) return 1;
	memset(tail, 0, sizeof(tail));
	if (rest) runs_dense(rest, tail);
	runs_dense(s, dense);
	for (int p = 0; p < ST_PIECES; p++) {
		if (p * ST_PIECE < len &&
		    enb_build_window_cb(cell, sf, p * ST_PIECE, ST_PIECE, enb_beacon_provider, &c, g_mult5, NULL, iq) != 0) return 1;
		for (int j = p * ST_PIECE; j < (p + 1) * ST_PIECE; j++)
			if (j < len)
				eq += dense[j] == (uint8_t)(((unsigned)iq[2 * (j % ST_PIECE)] & 0xfU) |
							    (((unsigned)iq[2 * (j % ST_PIECE) + 1] & 0xfU) << 4));
			else after += dense[j] != tail[j];
	}
	printf("sf%d control region at run time: %.1f %% as a fresh build, %d differ after it\n", sf, 100.0 * eq / len, after);
	return eq * 100 < len * 97 || after != 0;
}

static int run_mode(const char *name, unsigned mask)
{
	const struct enb_cell cell = {.pci = ENB_PCI, .peak = 300};
	int fails = 0;

	printf("== %s\n", name);
	if (enb_stream_build(&cell, mask, 0) != 0) {
		printf("build failed\n");
		return 1;
	}
	printf("store: %zu bytes in %zu blocks, ~%zu bytes of S3 heap\n", live_bytes, live_blocks, est_heap);
	for (int f = 0; f < 10; f++) printf("  sf%d: %u runs\n", f, (unsigned)g_sf[f]->n);

	/* 1. runs vs a fresh build (beacon content and CRS subframes). */
	{
		float gf[2 * ENB_FFT];
		struct enb_dl1a si, si2;
		if (enb_beacon_sib1(&si, &cell) != 0 || enb_beacon_sib2(&si2, &cell) != 0) return 1;
		struct enb_beacon c0 = enb_beacon_ctx(&cell, 0, &si2, gf), c5 = enb_beacon_ctx(&cell, 5, &si, gf);
		c0.more = g_more0;
		c5.more = g_more5;
		const float p0 = sf_peak(&cell, 0, enb_beacon_provider, &c0), p5 = sf_peak(&cell, 5, enb_beacon_provider, &c5);
		float pc = 1e-9f;
		for (int f = 1; f < 10; f++)
			if (f != 5 && g_own[f]) {
				struct enb_fill cf;
				if (enb_fill_ctx(&cf, &cell, f) != 0) return 1;
				const float pk = sf_peak(&cell, f, enb_fill_provider, &cf);
				if (pk > pc) pc = pk;
			}
		const struct st_sf *k0 = g_sf[0], *k5 = g_sf[5];
		g_sf[0] = g_own[0];
		g_sf[5] = g_own[5];
		if (g_ctrl[0].data) c5.more = NULL;   /* in the gain only */
		int b0 = check_runs(&cell, 0, enb_beacon_provider, &c0, ST_Q_PEAK / p0, ST_PIECES);
		int b5 = check_runs(&cell, 5, enb_beacon_provider, &c5, ST_Q_PEAK / p5, ST_PIECES);
		printf("runs vs fresh build: sf0 %d differ, sf5 %d differ", b0, b5);
		fails += b0 != 0 || b5 != 0;
		g_sf[0] = k0;
		g_sf[5] = k5;
		for (int f = 1; f < 10; f++)
			if (f != 5 && g_own[f]) {
				struct enb_fill cf;
				if (enb_fill_ctx(&cf, &cell, f) != 0) return 1;
				const struct st_sf *kf = g_sf[f];
				g_sf[f] = g_own[f];
				const int bf = check_runs(&cell, f, enb_fill_provider, &cf, ST_Q_PEAK / pc, ENB_STREAM_CRS_PIECES);
				g_sf[f] = kf;
				printf(", sf%d %d", f, bf);
				fails += bf != 0;
			}
		printf("\n");
		if (g_ctrl[0].data)
			fails += check_ctrl(&cell, 5, &dci5, test_dci5, g_sf5_data, g_own[5], &si) +
				 check_ctrl(&cell, 2, &dci2, test_dci2, g_sf2, NULL, NULL);
	}

	/* 2. stage 7 frames of slots into garbage banks; each bank must equal its subframe part. */
	uint32_t zero_sf[10] = {0}, exp_sf[10] = {0};
	int bad_slots = 0;
	for (int b = 0; b < 3; b++) {
		for (int j = 0; j < 16384; j++) banks[b][j] = 0xdeadbeefU;
		g_bank[b] = banks[b];
		g_bank_has[b] = &st_unknown;
	}
	for (uint32_t s = 0; s < 3U * 10U * 7U; s++) {
		const int b = (int)(s % 3U), f = (int)((s / 3U) % 10U);
		stage_slot(s);
		if (s >= 30U) {                            /* steady state: from the second frame on */
			zero_sf[f] += g_zero_words;
			exp_sf[f] += g_exp_words;
		}
		runs_dense(g_sf[f], dense);
		for (int j = 0; j < bank_hi[b] - bank_lo[b]; j++)
			if (banks[b][j] != (g_sf[f]->lut ? g_sf[f]->lut[dense[bank_lo[b] + j]] : 0U)) {
				bad_slots++;
				break;
			}
	}
	printf("staging: %d of %u slots differ from their subframe\n", bad_slots, 3U * 10U * 7U);
	fails += bad_slots != 0;

	/* 3. cost: scalar (expand 4.75, zero 1.0 cycles a word) and PIE (estimate: 2.5, 0.25), per subframe. */
	double frame_s = 0, frame_p = 0, max_s = 0;
	printf("per subframe (zero / expand words; scalar k cycles; PIE est k cycles):\n");
	for (int f = 0; f < 10; f++) {
		const double z = zero_sf[f] / 6.0, x = exp_sf[f] / 6.0;   /* 6 frames counted */
		const double cs = z * 1.0 + x * 4.75, cp = z * 0.25 + x * 2.5;
		frame_s += cs;
		frame_p += cp;
		if (cs > max_s) max_s = cs;
		printf("  sf%d %6.0f / %6.0f  %6.1f  %6.1f\n", f, z, x, cs / 1e3, cp / 1e3);
	}
	printf("core 0 duty: scalar %.0f%% (peak subframe %.0f%%), PIE %.0f%%\n", frame_s / 2.4e6 * 100.0,
	       max_s / 2.4e5 * 100.0, frame_p / 2.4e6 * 100.0);
	enb_stream_free();
	printf("after free: %zu bytes, %zu blocks\n", live_bytes, live_blocks);
	return fails;
}

int main(void)
{
	int fails = 0;
	fails += run_mode("subframes 0 and 5", 0);
	enb_stream_set_more(test_more, test_more, NULL);
	fails += run_mode("+ more0 (a RAR's stand-in), more5", 0);

	/* As enb_m4: subframe 5 dense for an overlay, a block's DCI 1A there and an uplink grant (DCI 0, 8 PRBs) in
	 * subframe 2 at run time, both to C-RNTI 0x0100. */
	const struct enb_dl1a_grant g5 = {.rnti = 0x0100, .rb_start = 22, .nprb = 6, .cce = 8, .agg = 8, .cfi = ENB_SI_CFI,
					  .itbs = 4, .ndi = 1, .tpc = 1},
				    g2 = {.rnti = 0x0100, .rb_start = 20, .nprb = 8, .cce = 8, .agg = 8, .cfi = 2, .itbs = 10,
					  .pcfich = 1, .ndi = 1, .tpc = 1, .ul = 1};
	static const uint8_t pdu[51];
	if (enb_dl1a_prepare(&dci5, ENB_PCI, ENB_PHICH_RES, ENB_PHICH_EXT, 5, pdu, 408, &g5) != 0 ||
	    enb_dl1a_prepare(&dci2, ENB_PCI, ENB_PHICH_RES, ENB_PHICH_EXT, 2, NULL, 0, &g2) != 0) {
		printf("DCI prepare FAIL\n");
		fails++;
	}
	enb_stream_set_more(test_more, test_dci5, NULL);
	enb_stream_set_sf5_live(3, 9, 0x1f3U);
	fails += run_mode("+ more0, an overlay in sf5, run-time control regions (a block's DCI 1A, an uplink grant)", 0);
	enb_stream_set_more(NULL, NULL, NULL);
	enb_stream_set_sf5_live(0, 0, 0);

	fails += run_mode("CRS (all eight)", 0x3deU);
	printf(fails ? "FAIL\n" : "PASS\n");
	return fails != 0;
}
