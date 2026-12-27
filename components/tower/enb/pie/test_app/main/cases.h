/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The cases for enb_pie.S and enb_pie.c against their C references, on the chip (app_main.c) and in the PC's interpreter
 * (../../host/pie_host_test.c, under ASan):
 *   1. enb_pie_expand vs dst[k] = lut[src[k]]: every src/dst alignment, lengths 0..200, random tables;
 *   2. enb_pbch_live_mix_pie vs enb_pbch_live_mix: firmware LUTs (peak 300, 511) and a random full-range LUT,
 *      sat 511 / 300 / 32767, several SFNs and PCIs, the whole live span, enb_stream's bank splits, random
 *      ranges with every dst word alignment and odd nib alignments. */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "enb_frame.h"
#include "enb_pie.h"

#define SF_OUT 40000   /* ENB_SF_OUT (enb_frame.h) */
static uint8_t nibs[SF_OUT];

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
	printf("expand: %d cases, %s\n", cases, bad ? "MISMATCH FAIL" : "all words identical OK");
	return bad != 0;
}

static const struct enb_mib cell_mib = {.nprb = 50, .phich_ext = 0, .phich_res = 2, .ports = 2};

/* One mix call both ways; dst offset by dw words from 16-byte alignment, nib by nb bytes. */
static int mix_case(const struct enb_pbch_live *s, const struct enb_pie_mix *m, int off,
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
				printf("  first mismatch at sample %d: C %05lx PIE %05lx\n", off + k, (unsigned long)a[dw + k], (unsigned long)b[dw + k]);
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
	static struct enb_pie_mix m;
	int16_t lut16[16];
	int bad = 0, cases = 0;
	static const int sfns[] = {0, 37, 813, 1023};
	static const int pcis[] = {ENB_PCI, 0, 503};
	for (int k = 0; k < SF_OUT; k++) nibs[k] = (uint8_t)rnd32();
	for (int lt = 0; lt < 3; lt++) {
		for (int n = -8; n < 8; n++)
			lut16[n & 15] = lt == 0 ? (int16_t)lroundf((float)n * 300.0f / 7.0f)
					: lt == 1 ? (int16_t)lroundf((float)n * 511.0f / 7.0f) : (int16_t)rnd32();
		enb_pie_mix_init(&m, lut16);
		for (int pi = 0; pi < 3; pi++)
			for (int si = 0; si < 4; si++) {
				struct enb_pbch_live s;
				if (enb_pbch_live_init(&s, &cell_mib, (uint32_t)pcis[pi], 6000.0f) != 0 ||
				    enb_pbch_live_set_sfn(&s, sfns[si]) != 0)
					return 1;
				const int sat = lt == 2 ? (si & 1 ? 32767 : 511) : (si == 3 ? 300 : 511);
				/* the whole live span (any dst alignment), and with margins */
				for (int dw = 0; dw < 4; dw++, cases++)
					bad += mix_case(&s, &m, ENB_PBCH_LIVE_J0, ENB_PBCH_LIVE_J1 - ENB_PBCH_LIVE_J0, sat, dw,
							dw);
				bad += mix_case(&s, &m, 14306, 28584 - 14306, sat, 0, 0), cases++;   /* bank 1 */
				bad += mix_case(&s, &m, 28598, SF_OUT - 28598, sat, 0, 0), cases++;   /* bank 2 */
				for (int r = 0; r < 24; r++, cases++) {
					const int o = ENB_PBCH_LIVE_J0 - 200 + (int)(rnd32() % 11800), l = 1 + (int)(rnd32() % 3000);
					bad += mix_case(&s, &m, o, o + l > SF_OUT ? SF_OUT - o : l, sat,
							(int)(rnd32() & 3), (int)(rnd32() & 15));
				}
				enb_pbch_live_free(&s);
			}
	}
	/* a centre-band overlay over symbols 3..11 with 5 and 6 silent, random band content */
	{
		struct enb_pbch_live s;
		static uint8_t work[ENB_LIVE_WORK];
		int j0, j1;
		enb_live_span(3, 9, &j0, &j1);
		if (enb_live_init(&s, 3, 9, 0x1f3U, ENB_PCI, 6000.0f) != 0 || enb_live_set(&s, rnd_band, NULL, work) != 0) return 1;
		for (int dw = 0; dw < 4; dw++, cases++) bad += mix_case(&s, &m, j0, j1 - j0, 511, dw, dw);
		for (int r = 0; r < 200; r++, cases++) {
			const int o = j0 - 100 + (int)(rnd32() % (unsigned)(j1 - j0)), l = 1 + (int)(rnd32() % 3000);
			bad += mix_case(&s, &m, o, o + l > SF_OUT ? SF_OUT - o : l, r & 1 ? 300 : 511,
					(int)(rnd32() & 3), (int)(rnd32() & 15));
		}
		for (int b = 0; b < 3; b++, cases++)   /* the stream's banks */
			bad += mix_case(&s, &m, (int[]){14, 14306, 28598}[b], (int[]){14278, 14278, 11402}[b], 511, 0, 0);
		enb_pbch_live_free(&s);
	}
	/* sfn < 0 (no PBCH yet): the C path whole */
	{
		struct enb_pbch_live s;
		enb_pbch_live_init(&s, &cell_mib, ENB_PCI, 6000.0f);
		bad += mix_case(&s, &m, ENB_PBCH_LIVE_J0, 5000, 511, 1, 3), cases++;
		enb_pbch_live_free(&s);
	}
	printf("mix: %d cases, %s\n", cases, bad ? "MISMATCH FAIL" : "all words identical OK");
	return bad != 0;
}
