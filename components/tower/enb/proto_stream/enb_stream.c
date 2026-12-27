/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* See enb_stream.h.
 *
 * Content: each subframe is stored as runs of 4-bit I/Q (one byte a sample) where it is non-zero, cut from
 * 1000-sample build pieces at zero gaps of ST_ZGAP samples or more; everything else is zero (the empty symbols of
 * subframe 0 cost nothing). CRS-only subframes carry symbols 0 and 4 of
 * their 0, 4, 7, 11 (ENB_STREAM_CRS_PIECES; ~5.4 k samples). One gain for the whole cell: each LUT scales back by its group's peak over the cell's top peak.
 *
 * Staging (core 0): slot s plays bank s % 3 with part s % 3 of subframe (s / 3) % 10. When slot s - 2 has started,
 * bank s % 3 is free: the stager zeroes what the previous content left there (unless the same runs cover it) and
 * expands the new runs through the LUT. Handoff with atomics only (CCOUNT is per core): g_free (stage slots below
 * it), g_playing (the slot on air), both set by core 1; g_ready[b] (slot staged in bank b, -1 while writing).
 *
 * Firing (core 1): esp_sdr_tx_fire_stream() calls slot_fn after each slot starts; slot_fn publishes the start, wakes
 * the stager and spins until the next slot is staged or its deadline passes (then the slot stays silent and the
 * timeline is kept). Subframes off the TX mask end the stream; the gap function then has the radio until the next
 * transmitted subframe, which restarts the stream on the same timeline. Nothing on core 1 prints while streaming; a
 * low-priority reporter on core 0 does. */

#include "enb_stream.h"
#include "enb_fill.h"
#include "enb_pbch_live.h"

#include <errno.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "enb_beacon.h"
#include "enb_ctrl.h"
#include "esp_heap_caps.h"
#include "esp_sdr/esp_sdr.h"
#include "esp_sdr/esp_sdr_tx.h"
#include "sdr_os.h"
#ifdef ESP_PLATFORM
#include "enb_pie.h"
#define ST_EXPAND enb_pie_expand   /* bit-exact with expand(), ~1.6 cycles a word (3.25 scalar) */
#else
#define ST_EXPAND expand
#endif

#define ST_PIECE    1000            /* build piece, samples */
#define ST_PIECES   (ENB_SF_OUT / ST_PIECE)
#ifndef ENB_STREAM_CRS_PIECES
#define ENB_STREAM_CRS_PIECES 15    /* a CRS subframe's symbols 0 and 4 (bank 0, 5.4 KB); ST_PIECES: also 7 and 11, 11.6 KB */
#endif
#define ST_Q_PEAK   7
#define ST_ZGAP     32              /* zero samples that end a run */
#define ST_RUNS_MAX 220             /* runs a subframe may have (build scratch) */
#define ST_REPORT_S 5

struct st_run {
	uint16_t first, count;      /* subframe samples [first, first + count) */
	uint8_t *data;              /* I in bits 3:0, Q in 7:4 */
};

struct st_sf {
	const uint32_t *lut;        /* byte -> DAC word */
	uint16_t n;
	struct st_run run[];        /* ascending, disjoint */
};

static struct st_sf st_silent;                 /* no runs: all zero */
static struct st_sf st_unknown;                /* a bank whose content nobody knows */

static const struct st_sf *g_sf[10];
static struct st_sf *g_own[10];
static sdr_atomic_t g_sf0_more_frame;
/* The run-time control regions (enb_stream_ctrl): subframe 5's symbols 0..2 with a block's DCI, in g_sf5_data before
 * subframe 5's own runs (its PDSCH, where the overlay is mixed in), one for each NDI, since a connection's blocks
 * differ in nothing else and building one takes 4 ms; and subframe 2's, g_sf2. */
static struct st_ctrl { uint8_t *data; struct enb_dl1a_grant g; } g_ctrl[3];
static struct st_sf *g_sf5_data, *g_sf2;
static struct enb_dl1a_grant g_si_grant;   /* SIB1's DCI, in every subframe 5 */
static float g_mult5;
static uint32_t g_pci;
static uint32_t *g_lut[3];
static uint32_t g_pbch_out;              /* PBCH banks left out: the builder had not made this frame's (g_pbch_built) */
static uint32_t g_pbch_run_max;          /* the most frames in a row without it in one of its two banks */
#ifdef ESP_PLATFORM
static struct enb_pbch_live g_pbch;      /* subframe 0's PBCH, resynthesized per frame so the SFN counts */
static struct enb_pie_mix g_pie_mix;     /* PIE mix tables for the live span */
static int g_pbch_on;
static sdr_atomic_t g_pbch_frame;        /* the frame the builder task should synthesize next */
static sdr_atomic_t g_pbch_built;        /* the frame its PBCH is for, -1 while it builds: no other one is sent */
static SDR_SEM_DEFINE(g_pbch_wake, 0, 2);
static sdr_task_t pbch_task;
#define PBCH_PRIO    (SDR_TASK_PRIO_WORKER + 3)
#define PBCH_PRIO_UP (SDR_TASK_PRIO_WORKER + 1)
static struct enb_pbch_live *g_live5;    /* subframe 5's overlay (enb_stream_sf5_live: heap) */
static struct enb_pie_mix *g_pie_mix5;
static sdr_atomic_t g_live5_until;       /* mixed into the frames below this */
static float g_live5_gain;
static int16_t g_lut16_5[16];
#else
#define g_pbch_on 0
#endif
static sdr_atomic_t g_sf5_done;          /* the last frame whose subframe 5 the stager finished */
static int g_live5_l0, g_live5_n;        /* enb_stream_set_sf5_live */
static unsigned g_live5_mask;
static sdr_atomic_t g_sf2_frame;         /* the one frame subframe 2 is transmitted in, or -1 */
static int g_built;


/* ---- build ------------------------------------------------------------------------------------------------- */

static int nibble(unsigned v) { return (int)(v & 0xfU) - ((v & 0x8U) ? 16 : 0); }

static uint32_t *lut_new(float dac_peak)
{
	uint32_t *lut = (uint32_t *)malloc(256 * sizeof(uint32_t));
	if (!lut) return NULL;
	for (unsigned v = 0; v < 256; v++) {
		const int16_t i = (int16_t)lroundf((float)nibble(v) * dac_peak / (float)ST_Q_PEAK);
		const int16_t q = (int16_t)lroundf((float)nibble(v >> 4) * dac_peak / (float)ST_Q_PEAK);
		lut[v] = esp_sdr_tx_word(i, q);
	}
	return lut;
}

/* CRS only (subframes other than 0 and 5): no PSS/SSS, no PBCH (enb_grid_symbol adds it in subframe 0 only). */
static float sf_peak(const struct enb_cell *cell, int sf, enb_grid_fn fn, void *ctx)
{
	float peak = 1e-9f;
	for (int p = 0; p < ST_PIECES; p++) {
		float pk = 0.0f;
		if (enb_build_window_cb(cell, sf, p * ST_PIECE, ST_PIECE, fn, ctx, 0.0f, &pk, NULL) != 0) return -1.0f;
		if (pk > peak) peak = pk;
	}
	return peak;
}

struct st_scratch {
	int16_t *iq;                /* 2 * ST_PIECE */
	uint8_t *nib;               /* ST_PIECE */
	struct st_run *runs;        /* ST_RUNS_MAX */
};

static void runs_free(struct st_run *r, int n)
{
	for (int k = 0; k < n; k++) free(r[k].data);
}

/* A run's bytes. small (the CRS subframes, built last): from the heap's fragments, by holding every block of 4 KB or
 * more meanwhile -- those are the piece builds' now and the radio's and the PRACH detector's later. A heap without
 * such a fragment gives a part of a block. */
static bool st_small;
static uint8_t *run_alloc(size_t len)
{
	void *hold[8];
	int n = 0;
	for (size_t big; st_small && n < 8 && (big = heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL)) >= 4096U; n++)
		if (!(hold[n] = malloc(big))) break;
	uint8_t *d;
	while (!(d = (uint8_t *)malloc(len)) && n) free(hold[--n]);   /* no fragment fits: the smallest of the large */
	while (n) free(hold[--n]);
	return d ? d : (uint8_t *)malloc(len);
}

/* Build pieces [0, np) of subframe sf at gain mult (ST_Q_PEAK at the group peak) into runs; NULL when out of
 * memory (nothing kept) or when fewer than reserve bytes of internal heap would stay free. */
static struct st_sf *sf_build(const struct enb_cell *cell, int sf, enb_grid_fn fn, void *ctx, float mult,
			      const uint32_t *lut, const struct st_scratch *w, unsigned reserve, unsigned *bytes,
			      int dense_lo, int dense_hi, int np)
{
	int n = 0;

	*bytes = 0;
	for (int p = 0; p < np; p++) {
		if (enb_build_window_cb(cell, sf, p * ST_PIECE, ST_PIECE, fn, ctx, mult, NULL, w->iq) != 0) {
			sdr_console_printf("sf_build sf%d: piece %d (three 4 KB blocks)\n", sf, p); goto fail; }
		for (int j = 0; j < ST_PIECE; j++)
			w->nib[j] = (uint8_t)(((unsigned)w->iq[2 * j] & 0xfU) | (((unsigned)w->iq[2 * j + 1] & 0xfU) << 4));
		/* [dense_lo, dense_hi): keep stored even where zero, so the live PBCH has contiguous nibbles to mix. */
#define ST_DENSE(ABS) ((ABS) >= dense_lo && (ABS) < dense_hi)
		for (int j = 0; j < ST_PIECE;) {
			while (j < ST_PIECE && w->nib[j] == 0 && !ST_DENSE(p * ST_PIECE + j)) j++;
			if (j == ST_PIECE) break;
			const int start = j;
			int last = j;
			while (j < ST_PIECE && (j - last < ST_ZGAP || ST_DENSE(p * ST_PIECE + j))) {
				if (w->nib[j] != 0 || ST_DENSE(p * ST_PIECE + j)) last = j;
				j++;
			}
#undef ST_DENSE
			const int len = last + 1 - start;
			if (n == ST_RUNS_MAX) { sdr_console_printf("sf_build sf%d: ST_RUNS_MAX\n", sf); goto fail; }
			if (heap_caps_get_free_size(MALLOC_CAP_INTERNAL) < (size_t)reserve + (size_t)len + 64U) {
				sdr_console_printf("sf_build sf%d: reserve\n", sf); goto fail; }
			uint8_t *d = run_alloc((size_t)len);
			if (!d) { sdr_console_printf("sf_build sf%d: malloc %d\n", sf, len); goto fail; }
			memcpy(d, w->nib + start, (size_t)len);
			w->runs[n++] = (struct st_run){(uint16_t)(p * ST_PIECE + start), (uint16_t)len, d};
			*bytes += (unsigned)len;
			j = last + 1;
		}
	}
	struct st_sf *s = (struct st_sf *)malloc(sizeof(*s) + (size_t)n * sizeof(struct st_run));
	if (!s) { sdr_console_printf("sf_build sf%d: hdr malloc n=%d\n", sf, n); goto fail; }
	s->lut = lut;
	s->n = (uint16_t)n;
	memcpy(s->run, w->runs, (size_t)n * sizeof(struct st_run));
	return s;
fail:
	runs_free(w->runs, n);
	return NULL;
}

void enb_stream_free(void)
{
	for (int f = 0; f < 10; f++) {
		if (g_own[f]) {
			runs_free(g_own[f]->run, g_own[f]->n);
			free(g_own[f]);
			g_own[f] = NULL;
		}
		g_sf[f] = &st_silent;
	}
#ifdef ESP_PLATFORM
	if (g_pbch_on) enb_pbch_live_free(&g_pbch);
	if (g_live5) enb_pbch_live_free(g_live5);
	free(g_live5);
	free(g_pie_mix5);
	g_live5 = NULL;
	g_pie_mix5 = NULL;
	g_pbch_on = 0;
#endif
	for (int k = 0; k < 3; k++) {
		free(g_ctrl[k].data);
		g_ctrl[k] = (struct st_ctrl){0};
	}
	free(g_sf5_data);
	free(g_sf2);
	g_sf5_data = g_sf2 = NULL;
	sdr_atomic_set(&g_sf2_frame, -1);
	sdr_atomic_set(&g_sf0_more_frame, -1);
	for (int k = 0; k < 3; k++) {
		free(g_lut[k]);
		g_lut[k] = NULL;
	}
	g_built = 0;
}

static enb_more_fn g_more0, g_more5;
static const void *g_more_ctx;

void enb_stream_set_more(enb_more_fn more0, enb_more_fn more5, const void *ctx)
{
	g_more0 = more0;
	g_more5 = more5;
	g_more_ctx = ctx;
}

void enb_stream_set_sf5_live(int l0, int nsym, unsigned mask)
{
	g_live5_l0 = l0;
	g_live5_n = nsym;
	g_live5_mask = mask;
}

void enb_stream_sf2_frame(uint32_t frame) { sdr_atomic_set(&g_sf2_frame, (sdr_atomic_val_t)frame); }

int enb_stream_ctrl(int sf, const struct enb_dl1a_grant *g, void *work)
{
	const struct enb_dl1a_grant two[2] = {g_si_grant, *g};
	struct st_ctrl *c = &g_ctrl[sf == 5 ? g->ndi : 2];
	if (c->data && !memcmp(&c->g, g, sizeof(*g))) return 0;   /* it is there already */
	c->g = *g;
	if (c->data && (sf == 5 ? enb_ctrl_build(g_pci, 5, two, 2, g_mult5, c->data, ENB_CTRL_LEN(ENB_SI_CFI), work)
				: enb_ctrl_build(g_pci, sf, g, 1, g_mult5, c->data, g_sf2->run[0].count, work)) == 0)
		return 0;
	c->g.rnti = 0;
	sdr_console_printf("enb_stream: no control region for subframe %d\n", sf);
	return -1;
}

#ifdef ESP_PLATFORM
struct enb_pbch_live *enb_stream_sf5_live(void)
{
	if (g_live5 || !g_live5_n || !g_pbch_on) return g_live5;
	struct enb_pbch_live *s = malloc(sizeof(*s));
	g_pie_mix5 = heap_caps_aligned_alloc(16, sizeof(*g_pie_mix5), MALLOC_CAP_INTERNAL);
	g_ctrl[2].data = malloc((size_t)ENB_CTRL_LEN(2));
	g_ctrl[1].data = malloc((size_t)ENB_CTRL_LEN(ENB_SI_CFI));
	if (s && g_pie_mix5 && g_ctrl[1].data && g_ctrl[2].data &&
	    enb_live_init(s, g_live5_l0, g_live5_n, g_live5_mask, (uint32_t)g_pbch.pci, g_live5_gain) == 0) {
		enb_pie_mix_init(g_pie_mix5, g_lut16_5);
		g_sf2->run[0] = (struct st_run){0, (uint16_t)ENB_CTRL_LEN(2), g_ctrl[2].data};
		return g_live5 = s;
	}
	free(s);
	free(g_pie_mix5);
	g_pie_mix5 = NULL;
	return NULL;
}

void enb_stream_sf5_live_until(uint32_t frame, int ndi)
{
	g_sf5_data->run[0].data = g_ctrl[ndi].data;
	sdr_atomic_set(&g_live5_until, (sdr_atomic_val_t)frame);
}

bool enb_stream_sf5_free(void)
{
	return (int32_t)((uint32_t)sdr_atomic_get(&g_sf5_done) + 1U - (uint32_t)sdr_atomic_get(&g_live5_until)) >= 0;
}
#endif

void enb_stream_sf0_more(uint32_t frame) { sdr_atomic_set(&g_sf0_more_frame, (sdr_atomic_val_t)frame); }

int enb_stream_build(const struct enb_cell *cell, unsigned crs_mask, unsigned heap_reserve)
{
	static const int crs_order[8] = {4, 9, 1, 6, 2, 7, 3, 8};   /* never-MBSFN subframes 4 and 9 first */
	struct st_scratch w = {0};
	struct enb_dl1a *si = NULL, *si2 = NULL;
	float *gf = NULL;
	unsigned bytes, total = 0, built = 0;
	int rc = -1, live = 0;

	enb_stream_free();
	if (!cell || cell->peak <= 0 || cell->peak > 511) return -1;
	if (enb_frame_prepare() != 0) return -1;
	gf = (float *)malloc(sizeof(float) * 2 * ENB_FFT);
	w.iq = (int16_t *)malloc(sizeof(int16_t) * 2 * ST_PIECE);
	w.nib = (uint8_t *)malloc(ST_PIECE);
	w.runs = (struct st_run *)malloc(sizeof(struct st_run) * ST_RUNS_MAX);
	si = (struct enb_dl1a *)malloc(sizeof(*si));
	si2 = (struct enb_dl1a *)malloc(sizeof(*si2));
	if (!gf || !w.iq || !w.nib || !w.runs || !si || !si2 || enb_beacon_sib1(si, cell) != 0 ||
	    enb_beacon_sib2(si2, cell) != 0)
		goto out;

	_Static_assert(ENB_SIB2_SF == 0, "SIB2 rides subframe 0");
	struct enb_beacon c0 = enb_beacon_ctx(cell, 0, si2, gf), c5 = enb_beacon_ctx(cell, 5, si, gf);
	c0.more = g_more0;
	c5.more = g_more5;
	c0.more_ctx = c5.more_ctx = g_more_ctx;
	const float p0 = sf_peak(cell, 0, enb_beacon_provider, &c0), p5 = sf_peak(cell, 5, enb_beacon_provider, &c5);
	float pc = 1e-9f;
	if (p0 <= 0.0f || p5 <= 0.0f) goto out;
	for (int k = 0; k < 8; k++) {
		if (!(crs_mask & (1U << crs_order[k]))) continue;
		struct enb_fill cf;
		if (enb_fill_ctx(&cf, cell, crs_order[k]) != 0) goto out;
		const float pk = sf_peak(cell, crs_order[k], enb_fill_provider, &cf);
		if (pk > pc) pc = pk;
	}
	float top = p0 > p5 ? p0 : p5;
	if (pc > top) top = pc;
	g_lut[0] = lut_new((float)cell->peak * p0 / top);
	g_lut[1] = lut_new((float)cell->peak * p5 / top);
	if (crs_mask) g_lut[2] = lut_new((float)cell->peak * pc / top);
	if (!g_lut[0] || !g_lut[1] || (crs_mask && !g_lut[2])) goto out;

	int d0 = -1, d1 = -1;   /* subframe 5 dense over its overlay's span */
	if (g_live5_n) enb_live_span(g_live5_l0, g_live5_n, &d0, &d1);
	/* With an overlay, more5 (a block's DCI) only counts in the peak: it goes out at run time, in the frames of a
	 * block, with any NDI (enb_stream_ctrl), as does subframe 2's grant. The region's buffer now, while the heap has a
	 * block of its size; the three ~8 KB PRACH buffers must still fit next to it. */
	if (g_live5_n) c5.more = NULL;
	g_own[5] = sf_build(cell, 5, enb_beacon_provider, &c5, ST_Q_PEAK / p5, g_lut[1], &w, 0, &bytes, d0, d1, ST_PIECES);
	total += bytes;
	if (g_live5_n && g_own[5]) {
		const int len = ENB_CTRL_LEN(ENB_SI_CFI);
		int k = 0;
		while (k < g_own[5]->n && g_own[5]->run[k].first + g_own[5]->run[k].count <= len) k++;
		g_ctrl[0].data = (uint8_t *)malloc((size_t)len);
		g_sf5_data = (struct st_sf *)malloc(sizeof(*g_sf5_data) + (size_t)(1 + g_own[5]->n - k) * sizeof(struct st_run));
		g_sf2 = (struct st_sf *)malloc(sizeof(*g_sf2) + sizeof(struct st_run));
		if (!g_ctrl[0].data || !g_sf5_data || !g_sf2) {
			sdr_console_printf("enb_stream: no memory for the control region\n");
			goto out;
		}
		*g_sf5_data = (struct st_sf){g_lut[1], (uint16_t)(1 + g_own[5]->n - k)};
		*g_sf2 = (struct st_sf){g_lut[1], 1};
		g_sf5_data->run[0] = (struct st_run){0, (uint16_t)len, g_ctrl[0].data};
		for (struct st_run *r = g_sf5_data->run + 1; k < g_own[5]->n; k++, r++) {
			const int skip = g_own[5]->run[k].first < len ? len - g_own[5]->run[k].first : 0;
			*r = (struct st_run){(uint16_t)(g_own[5]->run[k].first + skip), (uint16_t)(g_own[5]->run[k].count - skip),
					     g_own[5]->run[k].data + skip};
		}
		g_sf[2] = g_sf2;
		g_si_grant = si->g;
		g_mult5 = ST_Q_PEAK / p5;
		g_pci = (uint32_t)cell->pci;
		total += (unsigned)len;
	}
	/* Store subframe 0 WITHOUT its PBCH (sfn < 0), dense over the live span: the live PBCH is mixed in per frame
	 * while staging, so the SFN counts. Build it with full heap FIRST; init the live PBCH (which grabs ~14 KB)
	 * AFTER, so enb_build_window_cb has room for its scratch. The gain is from the peak WITH the PBCH (p0). */
#ifdef ESP_PLATFORM
	c0.sfn = -1;
	live = 1;
#endif
	g_own[0] = sf_build(cell, 0, enb_beacon_provider, &c0, ST_Q_PEAK / p0, g_lut[0], &w, 0, &bytes,
			    live ? ENB_PBCH_LIVE_J0 : -1, live ? ENB_PBCH_LIVE_J1 : -1, ST_PIECES);
	total += bytes;
	if (!g_own[0] || !g_own[5]) {
		sdr_console_printf("enb_stream: no memory for subframes 0/5\n");
		goto out;
	}
#ifdef ESP_PLATFORM
	if (live) {
		int16_t lut16[16];
		for (unsigned v = 0; v < 16; v++)
			lut16[v] = (int16_t)lroundf((float)nibble(v) * (float)cell->peak * p0 / top / (float)ST_Q_PEAK);
		if (enb_pbch_live_init(&g_pbch, &c0.mib, (uint32_t)cell->pci, (float)cell->peak / top) != 0 ||
		    enb_pbch_live_set_sfn(&g_pbch, 0) != 0) {
			sdr_console_printf("enb_stream: no memory for the live PBCH\n");
			goto out;
		}
		enb_pie_mix_init(&g_pie_mix, lut16);
		g_pbch_on = 1;
		sdr_atomic_set(&g_pbch_built, 0);
		for (unsigned v = 0; v < 16; v++)   /* subframe 5's overlay: allocated later (enb_stream_sf5_live) */
			g_lut16_5[v] = (int16_t)lroundf((float)nibble(v) * (float)cell->peak * p5 / top / (float)ST_Q_PEAK);
		g_live5_gain = (float)cell->peak / top;
	}
#endif
	/* All the beacon builds and the live PBCH are done: free the grid scratch and the SI channels LAST (nothing below
	 * uses them). Freeing them after the live PBCH, not before, leaves their ~13 KB coalesced into a block that
	 * survives to TX, where the PRACH detector needs a second large contiguous buffer beside the stored content. */
	free(si2);
	free(si);
	free(gf);
	si2 = si = NULL;
	gf = NULL;
	g_sf[0] = g_own[0];
	g_sf[5] = g_own[5];
	sdr_console_printf("enb_stream: sf0 %u runs, sf5 %u runs, %u bytes\n", g_own[0]->n, g_own[5]->n, total);
	if (crs_mask) {   /* a piece's build takes three 4 KB blocks: the scratch out of the freed block's way first */
		free(w.runs);
		free(w.nib);
		free(w.iq);
		w.runs = (struct st_run *)malloc(sizeof(struct st_run) * ST_RUNS_MAX);
		w.nib = (uint8_t *)malloc(ST_PIECE);
		w.iq = (int16_t *)malloc(sizeof(int16_t) * 2 * ST_PIECE);
		if (!w.runs || !w.nib || !w.iq) goto out;
	}
	st_small = true;
	for (int k = 0; k < 8 && crs_mask; k++) {
		const int f = crs_order[k];
		if (!(crs_mask & (1U << f))) continue;
		struct enb_fill cf;
		if (enb_fill_ctx(&cf, cell, f) != 0) goto out;
		g_own[f] = sf_build(cell, f, enb_fill_provider, &cf, ST_Q_PEAK / pc, g_lut[2], &w, heap_reserve, &bytes,
				    -1, -1, ENB_STREAM_CRS_PIECES);
		if (!g_own[f]) {
			sdr_console_printf("enb_stream: no memory for CRS subframe %d (reserve %u)\n", f, heap_reserve);
			break;
		}
		g_sf[f] = g_own[f];
		built |= 1U << f;
		total += bytes;
		sdr_console_printf("enb_stream: CRS sf%d %u runs %u bytes\n", f, g_own[f]->n, bytes);
	}
	g_built = 1;
	rc = 0;
	sdr_console_printf("enb_stream: CRS mask 0x%03x built, %u bytes stored, heap_int_free=%u largest=%u\n",
			   built, total, (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
			   (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL));
out:
	st_small = false;
	free(si2);
	free(si);
	free(w.runs);
	free(w.nib);
	free(w.iq);
	free(gf);
	enb_frame_release();
	if (rc != 0) enb_stream_free();
	return rc;
}

/* ---- staging (core 0) -------------------------------------------------------------------------------------- */

static const uint16_t bank_lo[3] = {14, 14306, 28598};
static const uint16_t bank_hi[3] = {14292, 28584, ENB_SF_OUT};
_Static_assert(14292 - 14 == ENB_ST_BANK0 && 28584 - 14306 == ENB_ST_BANK1 && ENB_SF_OUT - 28598 == ENB_ST_BANK2,
	       "bank ranges");

static uint32_t *g_bank[3];
static const struct st_sf *g_bank_has[3];

/* 4 samples a source word: 19 instructions per 4 words at -O2 (4.75 cycles a word without stalls); the stock -Os
 * byte loop is 6 instructions with two load-use stalls a word (~7-8). */
__attribute__((optimize("O2")))
__attribute__((unused)) static void expand(uint32_t *restrict dst, const uint8_t *restrict s, int n, const uint32_t *restrict lut)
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

/* Run k of sf clipped to [lo, hi); false when it misses. */
static bool clip(const struct st_sf *sf, int k, int lo, int hi, int *a, int *e)
{
	*a = sf->run[k].first > lo ? sf->run[k].first : lo;
	*e = sf->run[k].first + sf->run[k].count < hi ? sf->run[k].first + sf->run[k].count : hi;
	return *a < *e;
}

/* The same clipped runs: the new content rewrites every word the old one set. */
static bool same_cover(const struct st_sf *x, const struct st_sf *y, int lo, int hi)
{
	int i = 0, j = 0;

	for (;;) {
		int xa = 0, xe = 0, ya = 0, ye = 0;
		while (i < x->n && !clip(x, i, lo, hi, &xa, &xe)) i++;
		while (j < y->n && !clip(y, j, lo, hi, &ya, &ye)) j++;
		if (i == x->n || j == y->n) return i == x->n && j == y->n;
		if (xa != ya || xe != ye) return false;
		i++;
		j++;
	}
}

#ifdef ESP_PLATFORM
/* Expand run bytes [a, e) of run r into the bank (lut), but mix the overlay lv (the live PBCH, subframe 5's) into
 * the part inside its span. */
static void expand_live(uint32_t *bank, int lo, const struct st_run *r, int a, int e, const struct enb_pbch_live *lv,
			const struct enb_pie_mix *mx, const uint32_t *lut)
{
	const int ms = a > lv->j0 ? a : lv->j0, me = e < lv->j1 ? e : lv->j1;   /* the mixed sub-range */
	if (ms >= me) {                                                          /* no overlap: plain expand */
		enb_pie_expand(bank + (a - lo), r->data + (a - r->first), e - a, lut);
		return;
	}
	if (a < ms) enb_pie_expand(bank + (a - lo), r->data + (a - r->first), ms - a, lut);
	enb_pbch_live_mix_pie(lv, ms, me - ms, r->data + (ms - r->first), mx, 511, bank + (ms - lo));
	if (me < e) enb_pie_expand(bank + (me - lo), r->data + (me - r->first), e - me, lut);
}
#endif

/* Words the last stage_slot zeroed and expanded. */
static uint32_t g_zero_words, g_exp_words;

static void stage_slot(uint32_t s)
{
	const int b = (int)(s % 3U), lo = bank_lo[b], hi = bank_hi[b];
	const struct st_sf *cur = g_sf[(s / 3U) % 10U], *prev = g_bank_has[b];
	uint32_t *bank = g_bank[b];
	int a, e;
	/* Subframe 0's banks 1 and 2 carry the PBCH, which changes every frame: always re-stage and mix; subframe 5
	 * carries its overlay in the frames enb_stream_sf5_live_until names. */
	const struct enb_pbch_live *lv = NULL;
	const struct enb_pie_mix *mx = NULL;
#ifdef ESP_PLATFORM
	if (g_pbch_on && (s / 3U) % 10U == 0U && b) {
		static uint32_t run;   /* frames in a row without it */
		static bool miss;      /* this frame's bank 1 went without it */
		const bool have = (uint32_t)sdr_atomic_get(&g_pbch_built) == (s / 30U & 1023U);
		if (have) {
			lv = &g_pbch;
			mx = &g_pie_mix;
		} else {   /* the next frame's goes first */
			g_pbch_out++;
			vTaskPrioritySet(pbch_task.handle, SDR_TASK_PRIO_BASE - PBCH_PRIO_UP);
		}
		if (b == 1) miss = !have;
		else if (!have || miss) {   /* a frame counts as without when either bank is */
			if (++run > g_pbch_run_max) g_pbch_run_max = run;
		} else run = 0;
	} else if (g_live5 && cur == g_own[5]) {
		/* A block's DCI and data in all of this subframe 5 or in none: as its first staged bank found it (the
		 * block may be set between two banks). Not before a Msg3 capture: no time. */
		static uint32_t sf5;
		static bool on;
		if (sf5 != s / 3U) {
			sf5 = s / 3U;
			on = (int32_t)((uint32_t)sdr_atomic_get(&g_live5_until) - s / 30U) > 0 &&
			     (uint32_t)sdr_atomic_get(&g_sf0_more_frame) != s / 30U;
		}
		if (on) {
			lv = g_live5;
			mx = g_pie_mix5;
			if (b == 0) cur = g_sf5_data;
		}
	}
#endif
	const int live = lv != NULL;
	(void)mx;

	g_zero_words = g_exp_words = 0;
	if (prev == cur && !live) return;               /* the bank already holds exactly this */
	if (prev == &st_unknown) {
		memset(bank, 0, (size_t)(hi - lo) * sizeof(uint32_t));
		g_zero_words += (uint32_t)(hi - lo);
	} else if (!same_cover(prev, cur, lo, hi)) {
		for (int k = 0; k < prev->n; k++)
			if (clip(prev, k, lo, hi, &a, &e)) {
				memset(bank + (a - lo), 0, (size_t)(e - a) * sizeof(uint32_t));
				g_zero_words += (uint32_t)(e - a);
			}
	}
	for (int k = 0; k < cur->n; k++)
		if (clip(cur, k, lo, hi, &a, &e)) {
#ifdef ESP_PLATFORM
			if (live) { expand_live(bank, lo, &cur->run[k], a, e, lv, mx, cur->lut); g_exp_words += (uint32_t)(e - a); continue; }
#endif
			ST_EXPAND(bank + (a - lo), cur->run[k].data + (a - cur->run[k].first), e - a, cur->lut);
			g_exp_words += (uint32_t)(e - a);
		}
	g_bank_has[b] = cur;
#ifdef ESP_PLATFORM
	/* After the last PBCH bank (bank 2) of subframe 0, ask the builder for the next frame's PBCH. */
	if (g_pbch_on && (s / 3U) % 10U == 0U && b == 2) {
		sdr_atomic_set(&g_pbch_frame, (sdr_atomic_val_t)((((s / 3U) / 10U) + 1U) & 1023U));
		sdr_sem_give(&g_pbch_wake);
	}
#endif
}

/* Slots are absolute: slot s is bank s % 3 of subframe s / 3 since the stream began (subframe 0 of frame 0); a
 * burst of transmitted subframes always starts on a bank 0. */
static sdr_atomic_t g_free, g_playing, g_ready[3], g_quit, g_stop;
static sdr_atomic_t g_hold;   /* the next burst's bank-0 slot while the gap function may capture into it, or -1 */
static SDR_SEM_DEFINE(g_wake, 0, 4);
static uint32_t g_next, g_seconds, g_a0, g_end;
static unsigned g_tx_mask = 0x3ffU;
static enb_stream_gap_fn g_gap_fn;
static void *g_gap_user;
static unsigned g_cut;

/* A subframe stored within bank 0 (a CRS subframe's symbols 0 and 4) before another transmitted one: it plays that
 * bank only, and banks 1 and 2 hold the next subframe's from the gap before, as if it began a gap itself (a bank
 * with the PBCH takes ~0.9 ms to stage, more than a slot). */
static unsigned g_short;
static bool sf_short(uint32_t sf) { return (g_short >> (sf % 10U)) & 1U; }

static bool sf_tx(uint32_t sf)
{
	if ((g_tx_mask >> (sf % 10U)) & 1U) return true;
	return sf % 10U == 2U && g_sf2 && (uint32_t)sdr_atomic_get(&g_sf2_frame) == sf / 10U;   /* a one-frame grant */
}

void enb_stream_stop(void) { sdr_atomic_set(&g_stop, 1); }

void enb_stream_gap_release(void)
{
	sdr_atomic_set(&g_free, (sdr_atomic_val_t)((uint32_t)sdr_atomic_get(&g_hold) + 3U));
	sdr_sem_give(&g_wake);
}

/* Core 0 stats (stager and reporter), core 1 stats (slot function, driver). */
static struct {
	uint32_t slots, resyncs, words, bank_max;
	uint64_t busy;
} g_w;
static volatile uint32_t g_slack_min, g_not_ready, g_missed;
static uint16_t g_missed_sf[10], g_missed_block;   /* bursts left out by subframe of the frame; those with a block */
static struct esp_sdr_tx_stream_stats g_ds;

/* Stage, in order, every slot of a transmitted subframe below g_free (core 1 raises it as banks finish); a slot
 * already playing is skipped. A held bank-0 slot (g_hold, during a gap) waits: its banks 1 and 2 go first. */
static void stager(void *arg)
{
	(void)arg;
	for (;;) {
		sdr_sem_take(&g_wake);
		if (sdr_atomic_get(&g_quit)) return;
		for (;;) {
			while (!sf_tx(g_next / 3U) || (g_next % 3U && sf_short(g_next / 3U))) g_next = (g_next / 3U + 1U) * 3U;
			const uint32_t playing = (uint32_t)sdr_atomic_get(&g_playing);
			if ((int32_t)(g_next - playing) <= 0) {          /* that slot has begun: too late for it */
				g_next = playing + 1U;
				g_w.resyncs++;
				continue;
			}
			/* A burst about to start (its first slot is due) that was passed above: a subframe 2 named for its frame
			 * after subframe 0 was staged (enb_stream_sf2_frame). Back to it. */
			const uint32_t due = (uint32_t)sdr_atomic_get(&g_free) - 3U;
			if ((int32_t)(g_next - due) > 0 && (int32_t)(due - playing) > 0 && (uint32_t)sdr_atomic_get(&g_ready[0]) != due)
				g_next = due;
			if ((int32_t)(g_next - (uint32_t)sdr_atomic_get(&g_free)) >= 0) break;
			uint32_t s = g_next;
			const bool held = s == (uint32_t)sdr_atomic_get(&g_hold);
			if (s % 3U == 0U && (held || sf_short(s / 3U))) {   /* banks 1 and 2 first (a short one: the next's) */
				const uint32_t o = sf_short(s / 3U) ? s + 3U : s;
				if ((uint32_t)sdr_atomic_get(&g_ready[2]) != o + 2U)
					s = o + ((uint32_t)sdr_atomic_get(&g_ready[1]) == o + 1U ? 2U : 1U);
				else if (held) break;                           /* done: wait for bank 0 */
			} else if (s % 3U && (uint32_t)sdr_atomic_get(&g_ready[s % 3U]) == s) {
				g_next++;                                  /* staged ahead during the gap */
				continue;
			}
			const uint32_t t0 = sdr_cycles32();
			sdr_atomic_set(&g_ready[s % 3U], -1);
			stage_slot(s);
			sdr_atomic_set(&g_ready[s % 3U], (sdr_atomic_val_t)s);
			const uint32_t s0 = s / 3U * 3U;
			if (s0 % 30U == 15U && (uint32_t)sdr_atomic_get(&g_ready[0]) == s0 && (uint32_t)sdr_atomic_get(&g_ready[1]) == s0 + 1U &&
			    (uint32_t)sdr_atomic_get(&g_ready[2]) == s0 + 2U) sdr_atomic_set(&g_sf5_done, (sdr_atomic_val_t)(s0 / 30U));
			const uint32_t dt = sdr_cycles32() - t0;
			g_w.busy += dt;
			g_w.words += g_zero_words + g_exp_words;
			if (dt > g_w.bank_max) g_w.bank_max = dt;
			g_w.slots++;
			if (s == g_next) g_next++;
		}
	}
}

/* ---- firing (core 1) --------------------------------------------------------------------------------------- */

static enum esp_sdr_tx_slot slot_fn(void *user, uint32_t k, uint32_t deadline)
{
	(void)user;
	const uint32_t a = g_a0 + k;
	sdr_atomic_set(&g_playing, (sdr_atomic_val_t)a);
	sdr_atomic_set(&g_free, (sdr_atomic_val_t)(a + 3U));
	sdr_sem_give(&g_wake);
	if (sdr_atomic_get(&g_stop) || (a % 3U == 0U && sf_short(a / 3U)) ||
	    ((a + 1U) % 3U == 0U && (g_cut || !sf_tx((a + 1U) / 3U)))) {
		g_end = a / 3U + 1U;
		return ESP_SDR_TX_SLOT_STOP;
	}
	while ((uint32_t)sdr_atomic_get(&g_ready[(a + 1U) % 3U]) != a + 1U) {
		if ((int32_t)(deadline - sdr_cycles32()) <= 0) {
			g_not_ready++;
			return ESP_SDR_TX_SLOT_SKIP;
		}
		for (volatile int i = 0; i < 16; i++) {          /* leave the SRAM to the stager */
		}
	}
	const uint32_t slack = deadline - sdr_cycles32();
	if (slack < g_slack_min) g_slack_min = slack;
	return ESP_SDR_TX_SLOT_PLAY;
}

void enb_stream_set_tx(unsigned tx_mask, enb_stream_gap_fn fn, void *user, unsigned cut)
{
	g_cut = cut < ENB_ST_BANK2 / 2U + 1024U ? cut : 0U;
	g_tx_mask = tx_mask & 0x3ffU;
	for (unsigned f = 0; f < 10U; f++)
		if (!g_own[f]) g_tx_mask &= ~(1U << f);   /* a subframe the build left out (heap) stays a gap */
	g_short = 0;
	for (unsigned f = 0; f < 10U && g_cut; f++) {
		const struct st_sf *o = g_own[f];
		if ((g_tx_mask >> f & 1U) && (g_tx_mask >> (f + 1U) % 10U & 1U) && o->n &&
		    o->run[o->n - 1].first + o->run[o->n - 1].count <= bank_hi[0] + 128U)   /* less symbol 4's filter tail */
			g_short |= 1U << f;
	}
	g_gap_fn = fn;
	g_gap_user = user;
}

/* ---- reporter (core 0, low priority) ----------------------------------------------------------------------- */


static void reporter(void *arg)
{
	uint32_t secs = 0, last = sdr_cycles32();
	uint64_t busy_last = 0;
	uint32_t words_last = 0;

	(void)arg;
	while (!sdr_atomic_get(&g_quit)) {
		sdr_sleep_ms(1000);
		secs++;
		if (g_seconds != 0U && secs >= g_seconds) sdr_atomic_set(&g_stop, 1);
		if (secs % ST_REPORT_S != 0U) continue;
		const uint32_t now = sdr_cycles32(), el = now - last;
		const uint64_t busy = g_w.busy - busy_last;
		const uint32_t words = g_w.words - words_last;
		last = now;
		busy_last = g_w.busy;
		words_last = g_w.words;
		sdr_console_printf("enb_stream: %lus played=%lu skipped=%lu late=%lu not_ready=%lu missed=%lu staged=%lu resync=%lu "
				   "slack_min=%luus bank_max=%luus core0=%lu%% %lu.%02lu cyc/word pbch_out=%lu run_max=%lu\n",
				   (unsigned long)secs, (unsigned long)g_ds.played, (unsigned long)g_ds.skipped,
				   (unsigned long)g_ds.late, (unsigned long)g_not_ready, (unsigned long)g_missed, (unsigned long)g_w.slots,
				   (unsigned long)g_w.resyncs, (unsigned long)(g_slack_min / SDR_CYCLES_PER_US),
				   (unsigned long)(g_w.bank_max / SDR_CYCLES_PER_US),
				   (unsigned long)(el ? busy * 100U / el : 0U),
				   (unsigned long)(words ? busy / words : 0U),
				   (unsigned long)(words ? (busy * 100U / words) % 100U : 0U), (unsigned long)g_pbch_out, (unsigned long)g_pbch_run_max);
		sdr_console_printf("enb_stream: left out by subframe %u %u %u %u %u %u %u %u %u %u, with a block %u\n", g_missed_sf[0],
				   g_missed_sf[1], g_missed_sf[2], g_missed_sf[3], g_missed_sf[4], g_missed_sf[5], g_missed_sf[6],
				   g_missed_sf[7], g_missed_sf[8], g_missed_sf[9], g_missed_block);
	}
}

/* Used at most, measured: stager 1216 bytes, reporter 1328, PBCH builder 3712. */
static SDR_TASK_STACK_DEFINE(stager_stack, 2560);
static SDR_TASK_STACK_DEFINE(reporter_stack, 2560);
static sdr_task_t stager_task, reporter_task;
#ifdef ESP_PLATFORM
/* Builder (core 0): synthesizes the next frame's PBCH so the stager only mixes it, about 3 ms of core 0 per frame.
 * It runs below the detect task (enb_m4.c), whose decodes and control regions take tens of ms per exchange, so a frame
 * can go without its PBCH (stage_slot); after one, it makes the next frame's above the detect task (PBCH_PRIO_UP). */
static SDR_TASK_STACK_DEFINE(pbch_stack, 4608);
static void pbch_builder(void *arg)
{
	(void)arg;
	for (;;) {
		sdr_sem_take(&g_pbch_wake);
		if (sdr_atomic_get(&g_quit)) return;
		const sdr_atomic_val_t f = sdr_atomic_get(&g_pbch_frame);
		sdr_atomic_set(&g_pbch_built, -1);
		if (enb_pbch_live_set_sfn(&g_pbch, (int)f) == 0) sdr_atomic_set(&g_pbch_built, f);
		if (sdr_atomic_get(&g_pbch_frame) == f) vTaskPrioritySet(NULL, SDR_TASK_PRIO_BASE - PBCH_PRIO);
	}
}
#endif

int enb_stream_run(unsigned mhz, int gain, uint32_t seconds)
{
	const size_t len[3] = {ENB_ST_BANK0, ENB_ST_BANK1, ENB_ST_BANK2 - g_cut};   /* a cut burst is one subframe */
	const uint32_t sf_cycles = (uint32_t)(ENB_ST_BANK0 + ENB_ST_BANK1 + ENB_ST_BANK2) * 6U + 3U * ESP_SDR_SEAM_CYCLES;
	size_t words;
	int rc;

	if (!g_built || !g_tx_mask) return -EINVAL;
	(void)esp_sdr_tx_set_gain(gain);
	rc = esp_sdr_tx_loop_begin_on(ESP_SDR_RATE_40MSPS, mhz);
	if (rc != 0) return rc;
	for (int b = 0; b < 3; b++) {
		g_bank[b] = esp_sdr_tx_loop_buf(b, &words);
		g_bank_has[b] = &st_unknown;
	}
	esp_sdr_tx_cpu_own();
	sdr_atomic_set(&g_playing, -1);
	sdr_atomic_set(&g_hold, -1);
	sdr_atomic_set(&g_free, 0);
	sdr_atomic_set(&g_quit, 0);
	sdr_atomic_set(&g_stop, 0);
	for (int b = 0; b < 3; b++) sdr_atomic_set(&g_ready[b], -1);
	g_next = 0;
	g_seconds = seconds;
	g_w.slots = g_w.resyncs = g_w.words = g_w.bank_max = 0;
	g_w.busy = 0;
	g_slack_min = UINT32_MAX;
	g_not_ready = g_missed = g_pbch_out = 0;
	g_ds = (struct esp_sdr_tx_stream_stats){0};
#ifdef ESP_PLATFORM
	if (g_pbch_on && sdr_task_start_pinned(&pbch_task, pbch_stack, sizeof(pbch_stack), pbch_builder,
					       PBCH_PRIO, 0, "enb_pbch") != 0) {
		esp_sdr_tx_loop_end();
		return -ENOMEM;
	}
#endif
	if (sdr_task_start_pinned(&stager_task, stager_stack, sizeof(stager_stack), stager, SDR_TASK_PRIO_WORKER, 0,
				  "enb_stage") != 0 ||
	    sdr_task_start_pinned(&reporter_task, reporter_stack, sizeof(reporter_stack), reporter, 20, 0,
				  "enb_report") != 0) {
		esp_sdr_tx_loop_end();
		return -ENOMEM;
	}
	sdr_console_printf("enb_stream: TX on %u MHz, gain %d, subframes 0x%03x, %lu s\n", mhz, gain, g_tx_mask,
			   (unsigned long)seconds);
	sdr_sleep_ms(20);   /* the console line out before the stream holds this core */

	/* Burst after burst: stage a burst's first subframe whole, stream until slot_fn stops before a subframe off
	 * the TX mask, hand the gap to g_gap_fn, then on to the next transmitted subframe. A burst starts on its
	 * subframe's true time, SF_T: the cycle counter and the DAC run on the crystal (ppb off, as the carrier
	 * before its correction), which the gaps take up (a UE would have to track the frame timing sliding). */
	const uint64_t t0 = sdr_cycles64() + sdr_us_to_cycles(3000);
	const int64_t slip = (int64_t)sf_cycles * esp_sdr_get_freq_corr_ppb() / 1000;   /* cycles per 1e6 subframes */
#define SF_T(n) (t0 + (uint64_t)((int64_t)(n) * sf_cycles + (int64_t)(n) * slip / 1000000))
	uint32_t sf = 0;
	while (!sf_tx(sf)) sf++;
	for (;;) {
		const uint64_t t = SF_T(sf);
		sdr_atomic_set(&g_free, (sdr_atomic_val_t)(3U * sf + 3U));
		sdr_sem_give(&g_wake);
		bool ready = true;
		const uint32_t need = sf_short(sf) || (sf && sf_tx(sf - 1U)) ? 1U : 3U;   /* back to back: bank 0 is enough */
		for (uint32_t k = 0; k < need && ready; k++)
			while ((uint32_t)sdr_atomic_get(&g_ready[k]) != 3U * sf + k)
				if ((int64_t)(t - sdr_us_to_cycles(ESP_SDR_TX_STREAM_LEAD_US + 5U) - sdr_cycles64()) <= 0) {
					ready = false;
					break;
				}
		struct esp_sdr_tx_stream_stats st = {0};
		g_a0 = 3U * sf;
		if (ready) rc = esp_sdr_tx_fire_stream(len, (uint32_t)t, slot_fn, NULL, &st);
		if (!ready || rc == -ETIME) {     /* too late for this burst start (staged in its last microseconds: the
						   * driver's word): the next transmitted subframe */
			g_missed++;
			g_missed_sf[sf % 10U]++;
#ifdef ESP_PLATFORM
			g_missed_block += sf % 10U == 5U && (int32_t)((uint32_t)sdr_atomic_get(&g_live5_until) - sf / 10U) > 0;
#endif
			do sf++; while (!sf_tx(sf));
			sdr_atomic_set(&g_playing, (sdr_atomic_val_t)(3U * sf - 1U));
			continue;
		}
		g_ds.played += st.played;
		g_ds.skipped += st.skipped;
		g_ds.late += st.late;
		if (rc != 0 || sdr_atomic_get(&g_stop)) break;
		uint32_t next = g_end;
		while (!sf_tx(next)) next++;
		if (g_gap_fn && next != g_end) {   /* it may capture into bank 0 only (enb_stream_gap_release) */
			sdr_atomic_set(&g_hold, (sdr_atomic_val_t)(3U * next));
			const unsigned dirty = g_gap_fn(g_gap_user, g_end, next, SF_T(g_end));
			if (dirty & 1U) g_bank_has[0] = &st_unknown;
			esp_sdr_tx_cpu_own();
			sdr_atomic_set(&g_hold, -1);
		}
		sf = next;
	}

	sdr_atomic_set(&g_quit, 1);
	sdr_sem_give(&g_wake);
#ifdef ESP_PLATFORM
	if (g_pbch_on) sdr_sem_give(&g_pbch_wake);
#endif
	esp_sdr_tx_loop_end();
	sdr_console_printf("enb_stream: stream rc=%d played=%lu skipped=%lu late=%lu not_ready=%lu resync=%lu missed=%lu\n",
			   rc, (unsigned long)g_ds.played, (unsigned long)g_ds.skipped, (unsigned long)g_ds.late,
			   (unsigned long)g_not_ready, (unsigned long)g_w.resyncs, (unsigned long)g_missed);
	sdr_sleep_ms(1100);  /* the reporter sees g_quit and returns */
	return rc;
}
