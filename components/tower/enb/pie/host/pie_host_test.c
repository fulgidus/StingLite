/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Host check of enb_pie.S (through the PIE interpreter pie_emu.c) and enb_pie.c against the C references:
 *   1. enb_pie_expand vs dst[k] = lut[src[k]]: every src/dst alignment, lengths 0..200, random tables;
 *   2. enb_pbch_live_mix_pie vs enb_pbch_live_mix: firmware LUTs (peak 300, 511) and a random full-range LUT,
 *      sat 511 / 300 / 32767, several SFNs and PCIs, the whole live span, enb_stream's bank splits, random
 *      ranges with every dst word alignment and odd nib alignments;
 *   3. cycles per word of the cores as counted by the pipeline model.
 * Run by host/run.sh (-m32, ASan + UBSan). Exit 0 when every word matches. */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "enb_frame.h"
#include "enb_pie.h"
#include "pie_emu.h"
#include "pie_core_check.h"

#define ENB_SF_OUT_HOST 40000   /* ENB_SF_OUT (enb_frame.h) */

static struct pie_emu_stats st_exp, st_mix;

void enb_pie_expand_core(const struct enb_pie_expand_job *job)
{
	pie_emu_call("enb_pie_expand_core", (uint32_t)(uintptr_t)job, &st_exp);
}

void enb_pie_mix_core(const struct enb_pie_mix_job *job)
{
	pie_emu_call("enb_pie_mix_core", (uint32_t)(uintptr_t)job, &st_mix);
}

void enb_pie_zip_core(const struct enb_pie_expand_job *job)
{
	pie_emu_call("enb_pie_zip_core", (uint32_t)(uintptr_t)job, &st_mix);
}

static void *aal(size_t n) { return aligned_alloc(16, (n + 15) & ~(size_t)15); }

static uint32_t rng = 12345;
static uint32_t rnd32(void)
{
	rng ^= rng << 13;
	rng ^= rng >> 17;
	rng ^= rng << 5;
	return rng;
}

static int test_expand(void)
{
	static uint32_t lut[256];
	int bad = 0, cases = 0;
	for (int t = 0; t < 3; t++) {
		for (int v = 0; v < 256; v++) lut[v] = rnd32();
		for (int sa = 0; sa < 16; sa++)
			for (int da = 0; da < 4; da++)
				for (int n = 0; n <= 200; n += (n < 40 ? 1 : 7)) {
					/* exact-size heap blocks: ASan flags any read past the run's aligned block */
					uint8_t *sbuf = malloc((size_t)(sa + n + 16));
					uint32_t *dbuf = malloc(sizeof(uint32_t) * (size_t)(da + n + 8));
					uint32_t *ref = malloc(sizeof(uint32_t) * (size_t)(n + 1));
					uint8_t *src = sbuf + sa;
					for (int k = 0; k < sa + n + 16; k++) sbuf[k] = (uint8_t)rnd32();
					for (int k = 0; k < da + n + 8; k++) dbuf[k] = 0xdeadbeefU;
					uint32_t *dst = dbuf + da;
					for (int k = 0; k < n; k++) ref[k] = lut[src[k]];
					enb_pie_expand(dst, src, n, lut);
					if (memcmp(dst, ref, sizeof(uint32_t) * (size_t)n)) bad++;
					for (int k = 0; k < da; k++) if (dbuf[k] != 0xdeadbeefU) bad++;
					for (int k = da + n; k < da + n + 8; k++) if (dbuf[k] != 0xdeadbeefU) bad++;
					cases++;
					free(sbuf);
					free(dbuf);
					free(ref);
				}
	}
	/* long run: the cost per word */
	{
		enum { N = 14278 };
		uint8_t *src = malloc(N + 3);
		uint32_t *dst = aal(sizeof(uint32_t) * (N + 4));
		for (int k = 0; k < N + 3; k++) src[k] = (uint8_t)rnd32();
		memset(&st_exp, 0, sizeof(st_exp));
		enb_pie_expand(dst, src + 3, N, lut);
		for (int k = 0; k < N; k++) if (dst[k] != lut[src[3 + k]]) { bad++; break; }
		printf("expand: %d cases, %s; core %.3f cycles/word (%llu stalls over %d words)\n", cases,
		       bad ? "MISMATCH FAIL" : "all words identical OK", (double)st_exp.cycles / (N & ~15),
		       (unsigned long long)st_exp.stalls, N & ~15);
		free(src);
		free(dst);
	}
	return bad != 0;
}

static const struct enb_mib cell_mib = {.nprb = 50, .phich_ext = 0, .phich_res = 2, .ports = 2};

/* One mix call both ways; dst offset by dw words from 16-byte alignment, nib by nb bytes. */
static int mix_case(const struct enb_pbch_live *s, const struct enb_pie_mix *m, const uint8_t *nibs, int off,
		    int len, int sat, int dw, int nb)
{
	uint8_t *nib = malloc((size_t)len + (size_t)nb + 1);
	uint32_t *a = aal(sizeof(uint32_t) * (size_t)(len + dw + 8));
	uint32_t *b = aal(sizeof(uint32_t) * (size_t)(len + dw + 8));
	memcpy(nib + nb, nibs + off, (size_t)len);
	enb_pbch_live_mix(s, off, len, nib + nb, m->lut16, sat, a + dw);
	for (int k = 0; k < len + dw + 8; k++) b[k] = 0x5a5a5a5aU;
	enb_pbch_live_mix_pie(s, off, len, nib + nb, m, sat, b + dw);
	int bad = memcmp(a + dw, b + dw, sizeof(uint32_t) * (size_t)len) != 0;
	for (int k = 0; k < dw; k++) bad |= b[k] != 0x5a5a5a5aU;
	for (int k = dw + len; k < dw + len + 8; k++) bad |= b[k] != 0x5a5a5a5aU;
	if (bad) {
		for (int k = 0; k < len; k++)
			if (a[dw + k] != b[dw + k]) {
				printf("  first mismatch at sample %d: C %05x PIE %05x\n", off + k, a[dw + k], b[dw + k]);
				break;
			}
	}
	free(nib);
	free(a);
	free(b);
	return bad;
}

static int rnd_band(const void *ctx, int l, float *band)
{
	(void)ctx;
	(void)l;
	for (int i = 0; i < 2 * 72; i++) band[i] = (rnd32() & 1) ? 1.0f : -1.0f;
	return 1;
}

static int test_mix(void)
{
	static uint8_t nibs[ENB_SF_OUT_HOST];
	static struct enb_pie_mix m;
	int16_t lut16[16];
	int bad = 0, cases = 0;
	static const int sfns[] = {0, 37, 813, 1023};
	static const int pcis[] = {ENB_PCI, 0, 503};
	for (int k = 0; k < ENB_SF_OUT_HOST; k++) nibs[k] = (uint8_t)rnd32();
	for (int lt = 0; lt < 3; lt++) {
		for (int n = -8; n < 8; n++)
			lut16[n & 15] = lt == 0 ? (int16_t)lroundf((float)n * 300.0f / 7.0f)
					: lt == 1 ? (int16_t)lroundf((float)n * 511.0f / 7.0f) : (int16_t)rnd32();
		enb_pie_mix_init(&m, lut16);
		for (int pi = 0; pi < 3; pi++)
			for (int si = 0; si < 4; si++) {
				struct enb_pbch_live s;
				if (enb_pbch_live_init(&s, NULL, &cell_mib, (uint32_t)pcis[pi], 6000.0f) != 0 ||
				    enb_pbch_live_set_sfn(&s, sfns[si]) != 0)
					return 1;
				const int sat = lt == 2 ? (si & 1 ? 32767 : 511) : (si == 3 ? 300 : 511);
				/* the whole live span (any dst alignment), and with margins */
				for (int dw = 0; dw < 4; dw++, cases++)
					bad += mix_case(&s, &m, nibs, ENB_PBCH_LIVE_J0, ENB_PBCH_LIVE_J1 - ENB_PBCH_LIVE_J0, sat, dw,
							dw);
				bad += mix_case(&s, &m, nibs, 14306, 28584 - 14306, sat, 0, 0), cases++;   /* bank 1 */
				bad += mix_case(&s, &m, nibs, 28598, ENB_SF_OUT_HOST - 28598, sat, 0, 0), cases++;   /* bank 2 */
				for (int r = 0; r < 24; r++, cases++) {
					const int o = ENB_PBCH_LIVE_J0 - 200 + (int)(rnd32() % 11800), l = 1 + (int)(rnd32() % 3000);
					bad += mix_case(&s, &m, nibs, o, o + l > ENB_SF_OUT_HOST ? ENB_SF_OUT_HOST - o : l, sat,
							(int)(rnd32() & 3), (int)(rnd32() & 15));
				}
				enb_pbch_live_free(&s);
			}
	}
	/* a centre-band overlay over symbols 3..11 with 5 and 6 silent (enb_m4's Msg4 PDSCH), random band content:
	 * the firmware's nfft 512, then 256 */
	for (int nfft = 512; nfft >= 256; nfft /= 2) {
		struct enb_pbch_live_cfg cfg = ENB_PBCH_LIVE_CFG_FW;
		cfg.nfft = nfft;
		struct enb_pbch_live s;
		static float work[2 * 512];
		int j0, j1;
		enb_live_span(3, 9, &j0, &j1);
		if (enb_live_init_cfg(&s, &cfg, 3, 9, 0x1f3U, ENB_PCI, 6000.0f) != 0 || enb_live_set(&s, rnd_band, NULL, work) != 0) return 1;
		for (int dw = 0; dw < 4; dw++, cases++) bad += mix_case(&s, &m, nibs, j0, j1 - j0, 511, dw, dw);
		for (int r = 0; r < 200; r++, cases++) {
			const int o = j0 - 100 + (int)(rnd32() % (unsigned)(j1 - j0)), l = 1 + (int)(rnd32() % 3000);
			bad += mix_case(&s, &m, nibs, o, o + l > ENB_SF_OUT_HOST ? ENB_SF_OUT_HOST - o : l, r & 1 ? 300 : 511,
					(int)(rnd32() & 3), (int)(rnd32() & 15));
		}
		memset(&st_mix, 0, sizeof(st_mix));
		bad += mix_case(&s, &m, nibs, 14306, 14278, 511, 0, 0), cases++;
		printf("overlay, nfft %d, bank 1: mix cores %.2f cycles/word, %s\n", nfft, (double)st_mix.cycles / 14278,
		       bad ? "FAIL" : "OK");
		for (int b = 0; b < 3; b++, cases++)   /* the stream's banks */
			bad += mix_case(&s, &m, nibs, (int[]){14, 14306, 28598}[b], (int[]){14278, 14278, 11402}[b], 511, 0, 0);
		enb_pbch_live_free(&s);
	}
	/* the interpolation core alone (pairs by scalar C), as the board test's localising check */
	{
		struct enb_pbch_live s;
		uint32_t *a = aal(4 * 3000), *b = aal(4 * 3000);
		enb_pbch_live_init(&s, NULL, &cell_mib, ENB_PCI, 6000.0f);
		enb_pbch_live_set_sfn(&s, 813);
		const int cb = pie_core_check(&s, &m, nibs + ENB_PBCH_LIVE_J0, a, b);
		printf("mix core alone (scalar pairs): %d mismatching words %s\n", cb, cb ? "FAIL" : "OK");
		bad += cb != 0;
		free(a);
		free(b);
		enb_pbch_live_free(&s);
	}
	/* sfn < 0 (no PBCH yet): the C path whole */
	{
		struct enb_pbch_live s;
		enb_pbch_live_init(&s, NULL, &cell_mib, ENB_PCI, 6000.0f);
		bad += mix_case(&s, &m, nibs, ENB_PBCH_LIVE_J0, 5000, 511, 1, 3), cases++;
		enb_pbch_live_free(&s);
	}
	/* cost of the core over the live span */
	{
		struct enb_pbch_live s;
		enb_pbch_live_init(&s, NULL, &cell_mib, ENB_PCI, 6000.0f);
		enb_pbch_live_set_sfn(&s, 37);
		const int len = ENB_PBCH_LIVE_J1 - ENB_PBCH_LIVE_J0;
		uint32_t *d = aal(sizeof(uint32_t) * (size_t)(len + 4));
		memset(&st_mix, 0, sizeof(st_mix));
		memset(&st_exp, 0, sizeof(st_exp));
		enb_pbch_live_mix_pie(&s, ENB_PBCH_LIVE_J0, len, nibs + ENB_PBCH_LIVE_J0, &m, 511, d);
		int flat = 0;
		for (int l = 0; l < 4; l++) flat += s.xf_j0[l + 1] - s.xf_j0[l] - ENB_PBCH_XF_N;
		printf("mix: %d cases, %s\n", cases, bad ? "MISMATCH FAIL" : "all words identical OK");
		printf("mix core: %.3f cycles/word over %d flat words (%llu stalls; + the pair gather %.3f cycles/word); "
		       "flat %d of the %d live samples\n",
		       (double)st_mix.cycles / flat, flat, (unsigned long long)st_mix.stalls, (double)st_exp.cycles / flat,
		       flat, len);
		free(d);
		enb_pbch_live_free(&s);
	}
	return bad != 0;
}

int main(int argc, char **argv)
{
	if (pie_emu_load(argc > 1 ? argv[1] : "enb_pie.S") != 0) {
		fprintf(stderr, "no enb_pie.S\n");
		return 2;
	}
	int fail = test_expand();
	fail |= test_mix();
	printf("%s\n", fail ? "FAIL" : "PASS");
	return fail;
}
