/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* enb_pie_test: the tower's PIE kernels (components/tower/enb/pie) on the board.
 *   1. enb_pie_expand vs enb_stream.c's scalar expand (copied below, -O2 as there): every word, every
 *      src/dst alignment, lengths 0..200; cycles per word over one bank (14278 words).
 *   2. enb_pbch_live_mix_pie vs enb_pbch_live_mix: firmware LUTs and a random one, several PCI/SFN/sat, the live
 *      span at every dst alignment, enb_stream's bank splits, random ranges; cycles per live sample both ways, and
 *      of the two cores alone (per flat word).
 *   3. both cores running the PIE mix at once (the stager on core 0 while another PIE user runs on core 1).
 * Ends with "enb_pie_test: PASS" or "FAIL". No radio. */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "esp_cpu.h"
#include "sdkconfig.h"
#include "esp_heap_caps.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include "enb_frame.h"
#include "enb_pie.h"
#include "pie_core_check.h"

#define SF_OUT 40000   /* ENB_SF_OUT */

static uint32_t rng = 12345;
static uint32_t rnd32(void)
{
	rng ^= rng << 13;
	rng ^= rng >> 17;
	rng ^= rng << 5;
	return rng;
}

static void *ialloc(size_t n) { return heap_caps_aligned_alloc(16, (n + 15) & ~(size_t)15, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT); }

/* enb_stream.c's expand(), unchanged: the scalar reference and baseline. */
__attribute__((optimize("O2"), noinline))
static void expand_c(uint32_t *restrict dst, const uint8_t *restrict s, int n, const uint32_t *restrict lut)
{
	while (n > 0 && ((uintptr_t)s & 3U) != 0U) {
		*dst++ = lut[*s++];
		n--;
	}
	const uint32_t *s4 = (const uint32_t *)s;
	for (int q = n >> 2; q > 0; q--) {
		const uint32_t v = *s4++;
		const uint32_t a = lut[v & 0xffU], b = lut[(v >> 8) & 0xffU], c = lut[(v >> 16) & 0xffU], d = lut[v >> 24];
		dst[0] = a;
		dst[1] = b;
		dst[2] = c;
		dst[3] = d;
		dst += 4;
	}
	s = (const uint8_t *)s4;
	for (n &= 3; n > 0; n--) *dst++ = lut[*s++];
}

static int test_expand(void)
{
	uint32_t *lut = ialloc(1024);
	uint8_t *src = ialloc(14278 + 64);
	uint32_t *a = ialloc(4 * (14278 + 16)), *b = ialloc(4 * (14278 + 16));
	int bad = 0, cases = 0;
	if (!lut || !src || !a || !b) { printf("expand: no memory\n"); return 1; }
	for (int v = 0; v < 256; v++) lut[v] = rnd32() & 0xfffffU;
	for (int k = 0; k < 14278 + 64; k++) src[k] = (uint8_t)rnd32();
	for (int sa = 0; sa < 16; sa++)
		for (int da = 0; da < 4; da++)
			for (int n = 0; n <= 200; n++, cases++) {
				for (int k = 0; k < n + 8; k++) b[da + k] = 0xdeadbeefU;
				expand_c(a + da, src + sa, n, lut);
				enb_pie_expand(b + da, src + sa, n, lut);
				if (memcmp(a + da, b + da, 4 * (size_t)n) || b[da + n] != 0xdeadbeefU) bad++;
			}
	uint32_t tc = UINT32_MAX, tp = UINT32_MAX, tk = UINT32_MAX;
	for (int r = 0; r < 5; r++) {
		uint32_t t0 = esp_cpu_get_cycle_count();
		expand_c(a + 2, src + 14, 14278, lut);
		uint32_t t1 = esp_cpu_get_cycle_count();
		enb_pie_expand(b + 2, src + 14, 14278, lut);
		uint32_t t2 = esp_cpu_get_cycle_count();
		const struct enb_pie_expand_job job = {src + 5, b, 14278 / 16 - 1, lut};
		uint32_t t3 = esp_cpu_get_cycle_count();
		enb_pie_expand_core(&job);
		uint32_t t4 = esp_cpu_get_cycle_count();
		if (t1 - t0 < tc) tc = t1 - t0;
		if (t2 - t1 < tp) tp = t2 - t1;
		if (t4 - t3 < tk) tk = t4 - t3;
	}
	expand_c(a + 2, src + 14, 14278, lut);
	enb_pie_expand(b + 2, src + 14, 14278, lut);
	bad += memcmp(a + 2, b + 2, 4 * 14278) != 0;
	printf("expand: %d cases %s; one bank (14278 words): C %.2f, PIE %.2f cycles/word (core alone %.2f; model 1.56)\n",
	       cases, bad ? "MISMATCH FAIL" : "identical OK", tc / 14278.0, tp / 14278.0, tk / (16.0 * (14278 / 16 - 1)));
	heap_caps_free(lut);
	heap_caps_free(src);
	heap_caps_free(a);
	heap_caps_free(b);
	return bad != 0;
}

static const struct enb_mib cell_mib = {.nprb = 50, .phich_ext = 0, .phich_res = 2, .ports = 2};
static uint8_t *nibs;
static struct enb_pie_mix mixes[3];

static int mix_case(const struct enb_pbch_live *s, const struct enb_pie_mix *m, int off, int len, int sat, int dw,
		    int nb, uint32_t *a, uint32_t *b, uint8_t *nib)
{
	memcpy(nib + nb, nibs + off, (size_t)len);
	enb_pbch_live_mix(s, off, len, nib + nb, m->lut16, sat, a + dw);
	for (int k = 0; k < len + 4; k++) b[dw + k] = 0x5a5a5a5aU;
	enb_pbch_live_mix_pie(s, off, len, nib + nb, m, sat, b + dw);
	int bad = memcmp(a + dw, b + dw, 4 * (size_t)len) != 0 || b[dw + len] != 0x5a5a5a5aU;
	if (bad)
		for (int k = 0; k < len; k++)
			if (a[dw + k] != b[dw + k]) {
				printf("  mismatch: off %d len %d sat %d dw %d nb %d, sample %d: C %05lx PIE %05lx\n", off, len, sat,
				       dw, nb, off + k, (unsigned long)a[dw + k], (unsigned long)b[dw + k]);
				break;
			}
	return bad;
}

static void lut_for(int lt, int16_t lut16[16])
{
	for (int n = -8; n < 8; n++)
		lut16[n & 15] = lt == 0 ? (int16_t)lroundf((float)n * 300.0f / 7.0f)
				: lt == 1 ? (int16_t)lroundf((float)n * 511.0f / 7.0f) : (int16_t)rnd32();
}

static int test_mix(void)
{
	static const int sfns[] = {0, 37, 813, 1023}, pcis[] = {ENB_PCI, 503};
	const int span = ENB_PBCH_LIVE_J1 - ENB_PBCH_LIVE_J0, cap = 14300;
	uint32_t *a = ialloc(4 * (size_t)(cap + 8)), *b = ialloc(4 * (size_t)(cap + 8));
	uint8_t *nib = ialloc((size_t)cap + 32);
	int bad = 0, cases = 0;
	if (!a || !b || !nib) { printf("mix: no memory\n"); return 1; }
	for (int lt = 0; lt < 3; lt++) {
		int16_t lut16[16];
		lut_for(lt, lut16);
		enb_pie_mix_init(&mixes[lt], lut16);
	}
	for (int lt = 0; lt < 3; lt++)
		for (int pi = 0; pi < 2; pi++)
			for (int si = 0; si < 4; si++) {
				struct enb_pbch_live s;
				if (enb_pbch_live_init(&s, NULL, &cell_mib, (uint32_t)pcis[pi], 6000.0f) != 0 ||
				    enb_pbch_live_set_sfn(&s, sfns[si]) != 0) {
					printf("mix: pbch init failed\n");
					return 1;
				}
				const int sat = lt == 2 ? (si & 1 ? 32767 : 511) : (si == 3 ? 300 : 511);
				for (int dw = 0; dw < 4; dw++, cases++)
					bad += mix_case(&s, &mixes[lt], ENB_PBCH_LIVE_J0, span, sat, dw, dw, a, b, nib);
				bad += mix_case(&s, &mixes[lt], 14306, 28584 - 14306, sat, 0, 0, a, b, nib), cases++;
				bad += mix_case(&s, &mixes[lt], 28598, SF_OUT - 28598, sat, 0, 0, a, b, nib), cases++;
				for (int r = 0; r < 16; r++, cases++) {
					const int o = ENB_PBCH_LIVE_J0 - 200 + (int)(rnd32() % 11800);
					int l = 1 + (int)(rnd32() % 3000);
					if (o + l > SF_OUT) l = SF_OUT - o;
					bad += mix_case(&s, &mixes[lt], o, l, sat, (int)(rnd32() & 3), (int)(rnd32() & 15), a, b, nib);
				}
				enb_pbch_live_free(&s);
			}
	/* the interpolation core alone, pairs by scalar C: tells the core from the EE.LDXQ.32 gather */
	{
		struct enb_pbch_live s;
		enb_pbch_live_init(&s, NULL, &cell_mib, ENB_PCI, 6000.0f);
		enb_pbch_live_set_sfn(&s, 813);
		const int cb = pie_core_check(&s, &mixes[0], nibs + ENB_PBCH_LIVE_J0, a, b);
		printf("mix core alone (scalar pairs, no LDXQ): %d mismatching words %s\n", cb, cb ? "FAIL" : "OK");
		bad += cb != 0;
		enb_pbch_live_free(&s);
	}
	/* timing: the live span, firmware LUT, sat 511 */
	struct enb_pbch_live s;
	enb_pbch_live_init(&s, NULL, &cell_mib, ENB_PCI, 6000.0f);
	enb_pbch_live_set_sfn(&s, 37);
	memcpy(nib, nibs + ENB_PBCH_LIVE_J0, (size_t)span);
	uint32_t tc = UINT32_MAX, tp = UINT32_MAX, te = UINT32_MAX, tm = UINT32_MAX;
	const int l1 = 1, j = s.xf_j0[l1] + ENB_PBCH_XF_N, ng = (s.xf_j0[l1 + 1] - j) / 4;   /* symbol 8's flat */
	for (int r = 0; r < 5; r++) {
		uint32_t t0 = esp_cpu_get_cycle_count();
		enb_pbch_live_mix(&s, ENB_PBCH_LIVE_J0, span, nib, mixes[0].lut16, 511, a);
		uint32_t t1 = esp_cpu_get_cycle_count();
		enb_pbch_live_mix_pie(&s, ENB_PBCH_LIVE_J0, span, nib, &mixes[0], 511, b);
		uint32_t t2 = esp_cpu_get_cycle_count();
		if (t1 - t0 < tc) tc = t1 - t0;
		if (t2 - t1 < tp) tp = t2 - t1;
		/* the two cores alone on symbol 8's flat (one job: up to 125 groups) */
		const int g = ng < ENB_PIE_ENTRIES ? ng : ENB_PIE_ENTRIES;
		const struct enb_pie_expand_job ej = {nib + 1, b, (uint32_t)g / 4, mixes[0].pair};
		const struct enb_pie_mix_job mj = {s.symq[l1] + 2, b, (uint32_t)g, enb_pie_coef[0][0], enb_pie_ctl,
						   mixes[0].rnd, mixes[0].k, 511, 0};
		uint32_t t3 = esp_cpu_get_cycle_count();
		enb_pie_expand_core(&ej);
		uint32_t t4 = esp_cpu_get_cycle_count();
		enb_pie_mix_core(&mj);
		uint32_t t5 = esp_cpu_get_cycle_count();
		if (t4 - t3 < te) te = t4 - t3;
		if (t5 - t4 < tm) tm = t5 - t4;
	}
	enb_pbch_live_mix(&s, ENB_PBCH_LIVE_J0, span, nib, mixes[0].lut16, 511, a);
	enb_pbch_live_mix_pie(&s, ENB_PBCH_LIVE_J0, span, nib, &mixes[0], 511, b);
	bad += memcmp(a, b, 4 * (size_t)span) != 0;
	const int g = ng < ENB_PIE_ENTRIES ? ng : ENB_PIE_ENTRIES;
	printf("mix: %d cases %s; live span (%d samples): C %.1f, PIE %.2f cycles/sample (%lu vs %lu cycles)\n", cases,
	       bad ? "MISMATCH FAIL" : "identical OK", span, (double)tc / span, (double)tp / span, (unsigned long)tc,
	       (unsigned long)tp);
	printf("mix cores alone: pair gather %.2f, interpolate+pack %.2f cycles/word (model 1.56, 4.75)\n",
	       (double)te / (16 * (g / 4)), (double)tm / (4 * g));
	enb_pbch_live_free(&s);
	heap_caps_free(a);
	heap_caps_free(b);
	heap_caps_free(nib);
	return bad != 0;
}

/* ---- both cores ---- */

struct dual {
	int core, iters, bad;
	uint32_t *ref;
	SemaphoreHandle_t done;
};

static struct enb_pbch_live dual_s;

static void dual_task(void *arg)
{
	struct dual *d = arg;
	const int span = ENB_PBCH_LIVE_J1 - ENB_PBCH_LIVE_J0;
	uint32_t *w = ialloc(4 * (size_t)span);
	uint32_t *e = ialloc(4 * 4096);
	uint8_t *ex = ialloc(4096);
	if (!w || !e || !ex) d->bad = -1;
	for (int i = 0; w && e && ex && i < d->iters; i++) {
		enb_pbch_live_mix_pie(&dual_s, ENB_PBCH_LIVE_J0, span, nibs + ENB_PBCH_LIVE_J0, &mixes[0], 511, w);
		d->bad += memcmp(w, d->ref, 4 * (size_t)span) != 0;
		memcpy(ex, nibs + 7, 4096);
		enb_pie_expand(e + 1, ex + 3, 4000, mixes[1].pair);
		for (int k = 0; k < 4000; k++)
			if (e[1 + k] != mixes[1].pair[ex[3 + k]]) { d->bad++; break; }
	}
	heap_caps_free(w);
	heap_caps_free(e);
	heap_caps_free(ex);
	xSemaphoreGive(d->done);
	vTaskDelete(NULL);
}

static int test_dual(void)
{
	const int span = ENB_PBCH_LIVE_J1 - ENB_PBCH_LIVE_J0;
	uint32_t *ref = ialloc(4 * (size_t)span);
	if (!ref || enb_pbch_live_init(&dual_s, NULL, &cell_mib, ENB_PCI, 6000.0f) != 0 || enb_pbch_live_set_sfn(&dual_s, 813)) {
		printf("dual: no memory\n");
		return 1;
	}
	enb_pbch_live_mix(&dual_s, ENB_PBCH_LIVE_J0, span, nibs + ENB_PBCH_LIVE_J0, mixes[0].lut16, 511, ref);
	struct dual d[2] = {{0, 200, 0, ref, xSemaphoreCreateBinary()}, {1, 200, 0, ref, xSemaphoreCreateBinary()}};
	for (int c = 0; c < 2; c++) xTaskCreatePinnedToCore(dual_task, c ? "pie1" : "pie0", 4096, &d[c], 5, NULL, c);
	for (int c = 0; c < 2; c++) xSemaphoreTake(d[c].done, portMAX_DELAY);
	const int bad = d[0].bad || d[1].bad;
	printf("both cores, 200 live spans + expands each: core 0 %d, core 1 %d bad %s\n", d[0].bad, d[1].bad,
	       bad ? "FAIL" : "OK");
	enb_pbch_live_free(&dual_s);
	heap_caps_free(ref);
	return bad;
}

void app_main(void)
{
	vTaskDelay(pdMS_TO_TICKS(1500));   /* the console attaches */
	printf("enb_pie_test: start (core %d, %lu MHz)\n", xPortGetCoreID(), (unsigned long)CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ);
	nibs = ialloc(SF_OUT);
	if (!nibs) { printf("enb_pie_test: no memory\nenb_pie_test: FAIL\n"); return; }
	for (int k = 0; k < SF_OUT; k++) nibs[k] = (uint8_t)rnd32();
	int fail = test_expand();
	fail |= test_mix();
	fail |= test_dual();
	printf("enb_pie_test: %s\n", fail ? "FAIL" : "PASS");
}
