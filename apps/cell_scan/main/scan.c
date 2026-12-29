/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The scan: per 100 kHz raster point PSS rounds (cell_search.h), SSS for the cell id, then per new FDD cell the MIB
 * (width, ports, SFN) and for 10, 15 and 20 MHz cells SIB1 (PLMNs, TAC, cell identity, band). Receive only. */
#include <errno.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "esp_attr.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"

#include <esp_sdr/dl_decode.h>
#include <esp_sdr/esp_sdr.h>
#include <esp_sdr/esp_sdr_rx.h>

#include "lte_phy_internal.h"
#include "scan.h"
#include "scan_verdict.h"
#include "verdict_led.h"
#include "candidates.h"
#include "lte20.h"
#include "sdr_os.h"
#include "wall_clock.h"
#include "busy_line.h"

#define P sdr_console_printf

extern int32_t esp_sdr_fofs_khz; /* esp_sdr_priv.h: kHz on top of the whole-MHz tune */


enum { burst_n = ESP_SDR_SAMPLES_MAX, bursts = 6, raw_per_cs = CS_DEC, cyc_per_raw = 15 };
static const uint32_t cyc_ms = 240000U;
static const double cyc_per_dl = 240.0 / 15.36;	/* cycles per 15.36 MS/s sample (the decoder's grid) */
static const uint32_t pss_in_sf = 104000U;	/* the PSS's useful part 433.3 us into its subframe (FDD, normal CP) */
float *scan_work[2];
static float *g_refs; /* pss_init()'s p */
static float *g_x0, *g_x1;			/* a burst at 1 MS/s, both phases */
static const float raster_half_hz = 50000.0f;

int scan_band(int32_t khz) { return scan_band_of_khz(khz); } /* the band table lives in scan_verdict.c */

int scan_init(float *mem)
{
	/* The S3 FFT kernel's 64-bit loads drop the low address bits: its buffers must be 8-byte aligned (malloc: 4). */
	float *p = mem ? mem : aligned_alloc(16, sizeof(float) * CS_PSS_FLOATS);
	float *w = mem ? mem + CS_PSS_FLOATS : aligned_alloc(16, sizeof(float) * CS_PSS_FLOATS);
	g_x0 = mem ? mem + 2 * CS_PSS_FLOATS : aligned_alloc(16, sizeof(float) * 4 * 1024);
	if (!p || !w || !g_x0) return -ENOMEM;
	g_refs = p;
	scan_work[0] = w;
	scan_work[1] = g_x0;
	g_x1 = g_x0 + 2 * 1024;
	pss_init(p, w);
	return sdr_phy_worker_start_on(0); /* the SIB1 decoder hands FFTs to the other core */
}

int scan_diag;
bool scan_wide = true;
bool scan_prio = true;
void (*scan_progress)(int32_t khz, int n, int permille, struct cell *seen);
bool (*scan_poll)(void);

void (*scan_command)(char *line);

static struct busy_line g_typed;
static bool g_key; /* `stop`, or the board's stop key, came during a block; scan_stop() takes it */

/* Takes what was typed; true: stop. Often called, also while a cell is read. */
static bool stop_asked(void)
{
	for (int ch; !g_key && (ch = sdr_console_input_getc()) >= 0;) {
		const char c = (char)ch;
		if (ch >= 0x20 || ch == '\b') (void)sdr_console_write(ch == '\b' || ch == 0x7f ? "\b \b" : &c, ch == '\b' || ch == 0x7f ? 3 : 1);
		else if (ch == '\r') (void)sdr_console_write("\n", 1);
		g_key = busy_line_add(&g_typed, ch, (uint32_t)(esp_timer_get_time() / 1000));
	}
	return g_key;
}

/* Between captures, with nothing half read: a waiting command, then as stop_asked(). */
static bool stop_or_command(void)
{
	if (!stop_asked() && g_typed.wait[0]) {
		char line[BUSY_LINE];
		memcpy(line, g_typed.wait, sizeof(line));
		g_typed.wait[0] = '\0';
		if (scan_command) scan_command(line);
	}
	return g_key;
}


bool scan_wait(uint32_t ms)
{
	for (const int64_t end = esp_timer_get_time() + (int64_t)ms * 1000; esp_timer_get_time() < end; sdr_sleep_ms(20))
		if (stop_or_command()) {
			g_key = false;
			return true;
		}
	return false;
}

int scan_tune(int32_t khz)
{
	const int32_t mhz = (khz + 500) / 1000;
	esp_sdr_fofs_khz = khz - mhz * 1000;
	const int rc = esp_sdr_set_freq((uint32_t)mhz);
	sdr_sleep_ms(2);
	return rc;
}

int scan_capture(enum esp_sdr_rate rate, uint64_t at, uint32_t period_ms, int32_t ppb, struct esp_sdr_rx_burst *b,
		 uint64_t *t0)
{
	const uint32_t period = (uint32_t)((int64_t)(period_ms * cyc_ms) * (1000000000 + ppb) / 1000000000);
	while (at < sdr_cycles64() + 2U * cyc_ms) at += period;
	const int64_t lead_us = (int64_t)(at - sdr_cycles64()) / 240 - 1000;
	if (lead_us > 0) sdr_sleep_us((uint32_t)lead_us);
	return esp_sdr_rx_capture_at(rate, burst_n, b, at, 3000, t0);
}

static float hz_of(int32_t khz) { return (float)khz * 1000.0f; }

/* Offset (cell - LO, Hz) into the crystal value that nulls it. */
static int32_t ppb_for(int32_t ppb, float cfo_hz, int32_t khz)
{
	return ppb - (int32_t)lroundf(cfo_hz * 1e9f / hz_of(khz));
}

/* A cell too weak for one burst: its number read twice at one point, each time not sure enough, is as good as one
 * weak SSS (noise agrees with itself once in 2,000 pairs on the PC). The MIB still has to confirm it. */
static struct {
	int16_t pci;
	uint8_t layout;
} g_maybe[8];
static int g_nmaybe;
static float g_peak; /* the strongest PSS near this raster point, also below CS_PSS_MIN */

static void maybe_reset(void)
{
	g_nmaybe = 0;
	g_peak = 0;
}

static bool maybe_again(int pci, enum cs_layout layout)
{
	enum { room = sizeof(g_maybe) / sizeof(g_maybe[0]) };
	for (int i = 0; i < g_nmaybe && i < room; i++)
		if (g_maybe[i].pci == pci && g_maybe[i].layout == layout) return true;
	g_maybe[g_nmaybe % room].pci = (int16_t)pci;
	g_maybe[g_nmaybe % room].layout = (uint8_t)layout;
	g_nmaybe = g_nmaybe + 1 < 2 * room ? g_nmaybe + 1 : room;
	return false;
}

/* The cells of one burst (each root over CS_PSS_MIN, identified by its SSS) into found (by PCI, the best kept). */
static int burst_cells(const struct esp_sdr_rx_burst *b, uint64_t t0, int shifts, struct cell *found, int n,
		       int max)
{
	struct pss_hit h;
	const int n0 = cs_decimate(b->words, (int)b->count, 0, g_x0);
	int n1 = 0;
	pss_search(g_x0, n0, shifts, &h);
	if (scan_diag) { /* power as the probe's (dBFS, DC removed), the best candidate of each root */
		float s = 0;
		for (int k = 0; k < n0; k++) s += g_x0[2 * k] * g_x0[2 * k] + g_x0[2 * k + 1] * g_x0[2 * k + 1];
		int64_t si = 0, sq = 0, ss = 0;
		for (size_t k = 0; k < b->count; k++) {
			const int i = esp_sdr_rx_i(b->words[k]), q = esp_sdr_rx_q(b->words[k]);
			si += i, sq += q, ss += i * i + q * q;
		}
		const float nn = (float)b->count, mi = (float)si / nn, mq = (float)sq / nn;
		P("diag burst: power %.1f dBFS (1 MHz part %.1f) floor %.3f", 10.0f * log10f(((float)ss / nn - mi * mi - mq * mq) / 262144.0f + 1e-12f),
		  10.0f * log10f(s / (float)n0 / 262144.0f + 1e-12f), h.floor);
		for (int r = 0; r < 3; r++) P(" | nid2 %d %.3f %+.0f Hz", r, h.cand[r][0].metric, h.cand[r][0].cfo_hz);
		P("\n");
	}
	for (int r = 0; r < 3; r++) {
		if (fabsf(h.cand[r][0].cfo_hz) <= raster_half_hz) g_peak = fmaxf(g_peak, h.cand[r][0].metric);
		if (h.cand[r][0].metric < CS_PSS_MIN) continue;
		if (!n1) n1 = cs_decimate(b->words, (int)b->count, CS_DEC / 2, g_x1);
		struct cs_ident id;
		/* Beyond +-50 kHz the cell belongs to the next raster point (100 kHz away), where it is nearer 0. */
		int sure = cs_identify(g_x0, n0, g_x1, n1, h.cand[r], &id);
		if (!sure && fabsf(id.pss.cfo_hz) <= raster_half_hz && maybe_again(id.pci, id.sss.layout)) sure = 1;
		if (scan_diag)
			P("diag   nid2 %d: pss %.3f %+.0f Hz -> sss %.3f (second %.3f) PCI %d sf %d layout %d half %d: %s\n", r,
			  id.pss.metric, id.pss.cfo_hz, id.sss.metric, id.sss.second, id.pci, id.sss.sf, id.sss.layout,
			  id.half, !sure ? "rejected" : fabsf(id.pss.cfo_hz) > raster_half_hz ? "other raster point" :
			  sure == 2 ? "cell" : "weak (needs a MIB)");
		if (!sure || fabsf(id.pss.cfo_hz) > raster_half_hz) continue;
		const float *x = id.half ? g_x1 : g_x0;
		float e = 0;
		for (int m = 0; m < CS_PSS_LEN; m++) e += x[2 * (id.pss.pos + m)] * x[2 * (id.pss.pos + m)] +
							 x[2 * (id.pss.pos + m) + 1] * x[2 * (id.pss.pos + m) + 1];
		const float pss_power = id.pss.metric * e / CS_PSS_LEN, m = fminf(id.pss.metric, 0.999f);
		const int raw = (id.half ? CS_DEC / 2 : 0) + raw_per_cs * id.pss.pos + raw_per_cs - 1;
		struct cell c = {.pci = id.pci, .sf = id.sss.sf, .layout = id.sss.layout, .sss = id.sss.metric,
				 .signal_db = 10.0f * log10f(pss_power / 262144.0f + 1e-12f),
				 .snr_db = 10.0f * log10f(m / (1.0f - m)), .cfo_hz = id.pss.cfo_hz,
				 .t_pss = t0 + (uint64_t)raw * cyc_per_raw, .weak = sure == 1, .prach_index = -1};
		n = scan_keep(found, n, max, &c);
	}
	return n;
}

/* One round: 6 bursts (1.02 ms) 0.85 ms apart, modulo the PSS's 5 ms: every PSS lands with its SSS (138 us
 * together) whole in one burst. */
static int pss_round(int shifts, struct cell *found, int max)
{
	const uint64_t t_ref = sdr_cycles64();
	int n = 0, fails = 0;
	for (int k = 0; k < bursts; k++) {
		struct esp_sdr_rx_burst b;
		uint64_t t0;
		const int rc = scan_capture(ESP_SDR_RATE_16MSPS, t_ref + (uint64_t)k * 17U * cyc_ms / 20U, 5, 0, &b, &t0);
		if (rc != 0) {
			if (scan_diag) P("diag capture failed %d\n", rc);
			if (++fails > 3) return -EIO;
			k--; /* this phase again, 5 ms later */
			continue;
		}
		n = burst_cells(&b, t0, shifts, found, n, max);
	}
	return n;
}

/* Receive trigger bias, as phy10: 7.5 us trigger latency + 1.25 us into the CP. */
enum { rx_bias_cycles = 2100 };

/* A capture holding the subframe that starts at cycle `expected` (from 20 us before, as phy10's capture_si); *start:
 * its start on the decoder's grid. *observed (may be NULL) is the capture's cycle stamp. */
static int capture_sf(uint64_t expected, struct esp_sdr_rx_burst *b, int *start, uint64_t *observed_out)
{
	const uint64_t at = expected - 20U * 240U;
	const int64_t wait_us = ((int64_t)at - (int64_t)sdr_cycles64()) / 240;
	if (wait_us > 1800) sdr_sleep_us((uint32_t)(wait_us - 1200));
	if (sdr_cycles64() >= at) return -ETIME;
	uint64_t observed;
	const int rc = esp_sdr_rx_capture_at(ESP_SDR_RATE_16MSPS, burst_n, b, at, 5000, &observed);
	if (rc == 0) {
		const int nominal = (int)lround(((double)((int64_t)expected - (int64_t)observed) - (double)rx_bias_cycles) /
						cyc_per_dl);
		/* PSS timing on a weak cell can sit ~210 samples off: wider than the default +-224. */
		*start = esp_sdr_dl_refine_cp_status(b->words, (int)b->count, nominal, 400, false, NULL);
		if (observed_out) *observed_out = observed;
	}
	return rc;
}

/* Cycle of the subframe start that landed at sample `start` of a capture stamped `observed`. */
static uint64_t cycle_of_start(uint64_t observed, int start)
{
	return observed + (uint64_t)rx_bias_cycles + (uint64_t)llround((double)start * cyc_per_dl);
}

/* The next start of subframe `phase` of a `period` ms pattern from frame_start, at least 2 ms ahead. */
static uint64_t next_sf(uint64_t frame_start, unsigned period, unsigned phase)
{
	const uint64_t earliest = sdr_cycles64() + 2U * cyc_ms;
	uint64_t k = earliest > frame_start ? (earliest - frame_start + cyc_ms - 1) / cyc_ms : 0;
	k += (period + phase - k % period) % period;
	return frame_start + k * cyc_ms;
}

#if CONFIG_LTE_PHY_ANY_CELL
static bool g_lent; /* the search's memory is with the 15/20 MHz decoder, until wide_done() */

/* The 15/20 MHz decoder set for this cell (c->nprb; other widths: nothing to do). Without PSRAM it works in the
 * search's memory, which nothing uses while a cell is read. false: no memory for it. */
static bool wide_cell(const struct cell *c, int ports, int phich_res, bool phich_ext)
{
	if ((c->nprb != 75 && c->nprb != 100) || ports == 1 || !scan_wide) return true;
	if (heap_caps_get_total_size(MALLOC_CAP_SPIRAM) == 0) {
		_Static_assert(sizeof(float) * CS_PSS_FLOATS >= LTE20_LEND_A && sizeof(float) * CS_PSS_FLOATS >= LTE20_LEND_B &&
			       sizeof(float) * 4 * 1024 >= LTE20_LEND_C, "the search's memory holds the decoder's");
		lte20_lend(g_refs, scan_work[0], scan_work[1]);
		g_lent = true;
	}
	return lte20_cell_set(c->pci, ports, phich_res, phich_ext, c->nprb) == 0;
}

/* The search's memory back, its references made again. */
static void wide_done(void)
{
	if (!g_lent) return;
	lte20_give_back();
	pss_init(g_refs, scan_work[0]);
	g_lent = false;
}
#endif

/* Subframe 0 of the cell: the MIB, and the offset left (*cfo) when the CRS sync is sure of it (*precise: 50 PRB of
 * CRS, coherence >= 0.8 as phy10's read_mib; else the PSS's estimate stands). Subframe 0 from the CRS sync is tried
 * at that start even below 0.8: a 4-port cell often lands near 0.5-0.7, and the PSS time can sit ~210 samples off.
 * 1, 0 (none), or -errno. */
/* Subframe 0 of the cell: the MIB, and the offset left (*cfo) when the CRS sync is sure of it (*precise: 50 PRB of
 * CRS, coherence >= 0.8 as phy10's read_mib; else the PSS's estimate stands). Subframe 0 from the CRS sync is tried
 * at that start even below 0.8: a 4-port cell often lands near 0.5-0.7, and the PSS time can sit ~210 samples off.
 * A cell whose first frame decodes with the sure sync is taken at once (strong cells, the one-frame path);
 * otherwise the tries' decodes are combined (scan_mib_combine): at least two frames must agree on the cell
 * identity (nprb, ports, phich_res, phich_ext), not the SFN which differs per frame. 1, 0 (none), or -errno. */
static int read_mib(struct cell *c, uint64_t *frame_start, struct esp_sdr_rx_burst *b, float *cfo, bool *precise)
{
	enum { vote_room = 6 };
	struct scan_mib_vote votes[vote_room];
	uint64_t vote_at[vote_room];
	float vote_cfo[vote_room];
	int nvote = 0;
	/* near the noise one frame in four decodes, and two are needed */
	const int tries = c->weak || c->snr_db < 6.0f ? 20 : 8;
	for (int attempt = 0; attempt < tries && (attempt < 10 || nvote) && !stop_asked(); attempt++) {
		int start, fst, sf, start_cp;
		float coh;
		uint64_t observed = 0;
		const uint64_t at = next_sf(*frame_start, 10, 0);
		if (capture_sf(at, b, &start, &observed) != 0) continue;
		start_cp = start;
		esp_sdr_dl_set_cfo(0.0f);
		const bool synced = esp_sdr_dl_sync(b->words, (int)b->count, &fst, &sf, &coh, NULL) == 0;
		const float cfo_sync = synced ? esp_sdr_dl_get_cfo() : 0.0f;
		if (c->weak && synced && sf == 5 && coh >= 0.25f) { /* a weak SSS took the other half of the frame */
			*frame_start += 5U * (uint64_t)cyc_ms;
			if (scan_diag) P("diag   MIB try %d: subframe 5 here (coherence %.2f), half a frame on\n", attempt, coh);
			continue;
		}
		const bool crs_sf0 = synced && sf == 0 && coh >= 0.4f && fst >= 0 && fst + 160 < (int)b->count;
		*precise = crs_sf0 && coh >= 0.8f;
		if (crs_sf0) start = esp_sdr_dl_refine_cp_status(b->words, (int)b->count, fst, 400, false, NULL);
		else esp_sdr_dl_set_cfo(0.0f);
		struct esp_sdr_mib mib;
		int mrc = esp_sdr_mib_decode(b->words, (int)b->count, start, &mib);
		float cfo_try = esp_sdr_dl_get_cfo();
		const bool used_crs = crs_sf0 && mrc == 1;
		if (mrc != 1 && crs_sf0 && start_cp != start) {
			esp_sdr_dl_set_cfo(0.0f);
			mrc = esp_sdr_mib_decode(b->words, (int)b->count, start_cp, &mib);
			if (mrc == 1) {
				start = start_cp;
				*precise = false; /* the CRS start lost */
			}
		}
		/* A cell near the noise: the sync finds the same, right start again and again with a coherence of only
		 * 0.2-0.4, while the cyclic prefix gives a wrong one. The CRC and the second frame decide. */
		bool used_fst = false;
		for (int k = 0; k < 2 && mrc != 1 && synced && sf == 0 && coh >= 0.2f && fst >= 0 && fst + 160 < (int)b->count; k++) {
			esp_sdr_dl_set_cfo(k ? 0.0f : cfo_sync);
			mrc = esp_sdr_mib_decode(b->words, (int)b->count, fst, &mib);
			if (mrc != 1) continue;
			start = fst;
			cfo_try = esp_sdr_dl_get_cfo();
			*precise = false;
			used_fst = true;
		}
		if (scan_diag)
			P("diag   MIB try %d: sync %s (sf %d coherence %.2f, start %d vs %d), cfo %+.0f Hz, decode %d\n", attempt,
			  used_fst ? "weak crs" : used_crs || (crs_sf0 && mrc != 1) ? (*precise ? "precise" : "crs") : "not used", sf, coh, fst, start,
			  cfo_try, mrc);
		if (mrc != 1) continue;
		if (*precise) { /* the strong-cell fast path: the sure CRS sync confirmed this frame */
			*frame_start = cycle_of_start(observed, start);
			*cfo = esp_sdr_dl_get_cfo();
			c->nprb = mib.nprb;
			c->ports = mib.ports;
			c->sfn = mib.sfn;
#if CONFIG_LTE_PHY_ANY_CELL
			esp_sdr_dl_set_ports(mib.ports);
			if (mib.nprb == 50 && mib.ports != 1 &&
			    esp_sdr_cell_regs_build(c->pci, mib.phich_res, mib.phich_ext) != 0)
				return -EINVAL;
			if (!wide_cell(c, mib.ports, mib.phich_res, mib.phich_ext)) c->sib1_no_mem = true;
#endif
			return 1;
		}
		/* a weak cell: keep the decode as a vote and look for a second frame that agrees */
		if (nvote == vote_room) { /* none of them agree: the oldest goes */
			nvote--;
			memmove(&votes[0], &votes[1], sizeof(votes[0]) * (size_t)nvote);
			memmove(&vote_at[0], &vote_at[1], sizeof(vote_at[0]) * (size_t)nvote);
			memmove(&vote_cfo[0], &vote_cfo[1], sizeof(vote_cfo[0]) * (size_t)nvote);
		}
		votes[nvote].nprb = mib.nprb;
		votes[nvote].ports = mib.ports;
		votes[nvote].phich_res = mib.phich_res;
		votes[nvote].phich_ext = mib.phich_ext;
		votes[nvote].sfn = mib.sfn;
		vote_at[nvote] = cycle_of_start(observed, start);
		vote_cfo[nvote] = esp_sdr_dl_get_cfo();
		nvote++;
		struct scan_mib_vote out;
		if (scan_mib_combine(votes, nvote, 2, &out)) {
			int k = nvote - 1; /* the attempt that completed the agreement */
			*frame_start = vote_at[k];
			*cfo = vote_cfo[k];
			c->nprb = out.nprb;
			c->ports = out.ports;
			c->sfn = out.sfn;
#if CONFIG_LTE_PHY_ANY_CELL
			esp_sdr_dl_set_ports(out.ports);
			if (out.nprb == 50 && out.ports != 1 &&
			    esp_sdr_cell_regs_build(c->pci, out.phich_res, out.phich_ext) != 0)
				return -EINVAL;
			if (!wide_cell(c, out.ports, out.phich_res, out.phich_ext)) c->sib1_no_mem = true;
#endif
			return 1;
		}
	}
	return 0;
}

#if CONFIG_LTE_PHY_ANY_CELL /* else (apps/mhz20) up to the MIB: the 10 MHz SIB1 decoder is built for one cell */
/* SIB1: subframe 5 of even frames. */
static void keep_sched(struct cell *c, const struct sib1_sched *s)
{
	c->sib_schedule_mask = (uint16_t)s->sib_schedule_mask;
	c->n_sched = (uint8_t)s->n_sched;
	c->sib16 = false;
	for (unsigned k = 0; k < s->n_sched && k < 32; k++) c->sib16 |= (s->sched_mask[k] >> 16 & 1) != 0;
	c->si_overflow = (scan_si_schedule_anomalies(s->n_sched, s->si_window_ms, s->sched_period_frames) &
			  SCAN_SI_ANOM_WINDOW_OVERFLOW) != 0;
}

static const uint8_t si_rv_of[4] = {0, 2, 3, 1}; /* TS 36.321 5.3.1 */

static void read_sib1(struct cell *c, uint64_t frame_start, struct esp_sdr_rx_burst *b, struct sib1_sched *sched)
{
	const unsigned phase = (unsigned)(c->sfn % 2) * 10U + 5U;
	float best_coh = 0;
	esp_sdr_si_combine(true); /* SIB1 only: the other messages have the same RNTI */
	for (int attempt = 0; attempt < 16 && !c->sib1 && !stop_asked(); attempt++) {
		int start;
		const uint64_t at = next_sf(frame_start, 20, phase);
		if (capture_sf(at, b, &start, NULL) != 0) continue;
		esp_sdr_si_rv(si_rv_of[((unsigned)c->sfn + (unsigned)((at - frame_start) / (10U * cyc_ms))) / 2U % 4U]);
		const int start_cp = start;
		int fst = -1, sf = -1;
		float coh = 0;
		const float cfo_was = esp_sdr_dl_get_cfo();
		esp_sdr_dl_set_cfo(0.0f);
		const bool crs_sf5 = esp_sdr_dl_sync(b->words, (int)b->count, &fst, &sf, &coh, NULL) == 0 &&
				     sf == 5 && coh >= 0.4f && fst >= 0 && fst + 160 < (int)b->count;
		if (crs_sf5) start = esp_sdr_dl_refine_cp_status(b->words, (int)b->count, fst, 400, false, NULL);
		else esp_sdr_dl_set_cfo(cfo_was);
		if (sf == 5 && coh > best_coh) best_coh = coh;
		uint8_t payload[128];
		int len = esp_sdr_si_from_capture(b->words, (int)b->count, start, 5, payload, sizeof(payload));
		if (len == 0 && crs_sf5 && start != start_cp) {
			esp_sdr_dl_set_cfo(cfo_was);
			len = esp_sdr_si_from_capture(b->words, (int)b->count, start_cp, 5, payload, sizeof(payload));
		}
		const int parsed = len > 0 ? sib1_cell(payload, len, &c->si, sched) : -1;
		c->sib1_tries++;
		if (len || !c->sib1_rc) c->sib1_rc = (int16_t)(len ? len : -ENOMSG); /* how far it got (scan_sib1_why) */
		if (scan_diag)
			P("diag   SIB1 10 MHz try %d: %d (start %d, cfo %+.0f -> %+.0f Hz, sync sf %d start %d coh %.2f)\n", attempt, len, start,
			  cfo_was, esp_sdr_dl_get_cfo(), sf, fst, coh);
		c->sib1 = parsed == 0;
	}
	esp_sdr_si_combine(false);
	if (!c->sib1 && c->sib1_tries) /* a high coherence: the whole band is heard well, so the signal is not the reason */
		P("scan: PCI %d %s after %u tries (coherence over the band %.2f)\n", c->pci, scan_sib1_why(c), c->sib1_tries, best_coh);
}

static void read_other_sibs(struct cell *c, const struct sib1_sched *sched, uint64_t frame_start,
			    struct esp_sdr_rx_burst *b, struct lte20_cell *wide);

/* SIB1 of a 15 or 20 MHz cell: lte20's 40 MS/s subframe capture, timed from the MIB's frame (its first capture finds the
 * pipeline offset and the offset left), then its control region and PDSCH. */
static void read_sib1_20(struct cell *c, uint64_t frame_start, float cfo)
{
	struct lte20_cell cell = {
		.ref_cycle = frame_start, .sfn0 = (uint16_t)c->sfn, .cfo_hz = cfo, .synced = true,
		.rate_q16 = (int32_t)(((int64_t)esp_sdr_get_freq_corr_ppb() * (int64_t)LTE20_SF_CYCLES * 65536) / 1000000000),
	};
	const struct lte20_cell fresh = cell;
	bool timed = false; /* a grant was read: the timing is right */
	lte20_combine_si(true); /* SIB1 only: the other messages have the same RNTI */
	for (int attempt = 0; attempt < 16 && !c->sib1 && !stop_asked(); attempt++) {
		const uint32_t sf = lte20_rx_next(&cell, 20, (unsigned)(c->sfn % 2) * 10U + 5U, 2000);
		struct lte20_control control = {0};
		uint8_t payload[256];
		struct sib1_sched sched = {0};
		const int len = lte20_rx_block(&cell, sf, 0xffff, payload, sizeof(payload), &control);
		if (scan_diag)
			P("diag   SIB1 20 MHz try %d: %d (CFI %d, PCFICH %.2f, SNR %.1f dB)\n", attempt, len, control.cfi,
			  control.pcfich_quality, control.snr_db);
		c->sib1_tries++;
		if (!timed || len > 0 || len == -EBADMSG || len == -ENOMEM) c->sib1_rc = (int16_t)len; /* how far it got */
		c->sib1 = len > 0 && sib1_cell(payload, len, &c->si, &sched) == 0;
		if (c->sib1) {
			keep_sched(c, &sched);
			lte20_combine_si(false);
			if (scan_prio) read_other_sibs(c, &sched, frame_start, NULL, &cell);
		}
		if (len == -ENOMEM) {
			c->sib1_no_mem = true;
			break;
		}
		if (len > 0 || len == -EBADMSG) timed = true;
		else if (!timed && (len == -EIO || len == -ENOMSG)) cell = fresh; /* noise may have set the timing: from the start again */
	}
	lte20_combine_si(false);
}

/* SIB3/5/6/7 in the SI window after SIB1. Each schedulingInfoList entry is an SI message with its own
 * period and its own slot (k * window) in the cell's SI period (36.331 5.2.1.2); the payload's sib-TypeAndInfo
 * list is walked (esp_sdr_si_scan) so a message that bundles SIB2 + SIB3 still yields the priority.
 * Priorities only: SIB3/SIB5 give the LTE serving/neighbour cellReselectionPriority, SIB6/SIB7 the legacy
 * 3G/2G one. wide: a 15/20 MHz cell's clock (lte20's captures), NULL: a 10 MHz cell (b). */
#define SI_SWEEP_MAX 16 /* capture budget per cell: the sweep must not stall a scan for long */
static void read_other_sibs(struct cell *c, const struct sib1_sched *sched, uint64_t frame_start,
			    struct esp_sdr_rx_burst *b, struct lte20_cell *wide)
{
	/* Nothing left to learn: both priorities are already known. */
	const bool no_clock = wall_clock_from() != WALL_CLOCK_USB && !wall_clock_sure();
	if (c->lte_prio_set && c->legacy_prio_set && !no_clock) return;
	const unsigned window = sched->si_window_ms ? sched->si_window_ms : 1; /* ms -> try each subframe in it */
	const unsigned n = sched->n_sched ? sched->n_sched : 1;
	/* Which SIBs the schedule promises: the sweep can stop as soon as all of them were decoded. */
	uint64_t want = 0;
	for (unsigned k = 0; k < n && k < 32; k++) {
		const uint64_t mask = sched->sched_mask[k] ? sched->sched_mask[k] : (k == 0 ? sched->sib_schedule_mask : 0);
		want |= mask & ((1ULL << 3) | (1ULL << 5) | (1ULL << 6) | (1ULL << 7) | (no_clock ? 1ULL << 16 : 0));
	}
	if (scan_diag) {
		P("diag   SI window %u ms, %u messages:", window, n);
		for (unsigned k = 0; k < n && k < 32; k++)
			P(" [%u] T %u frames SIBs 0x%lx", k, sched->sched_period_frames[k], (unsigned long)sched->sched_mask[k]);
		P("\n");
	}
	if (!want) return;
	uint64_t seen = 0;
	unsigned attempts = 0;
	for (unsigned k = 0; k < n && k < 32 && attempts < SI_SWEEP_MAX; k++) {
		const uint64_t mask = sched->sched_mask[k] ? sched->sched_mask[k] : (k == 0 ? sched->sib_schedule_mask : 0);
		if (!mask || !(mask & (want & ~seen))) continue;
		const unsigned period = esp_sdr_si_period_ms(sched->sched_period_frames[k]
								? sched->sched_period_frames[k]
								: sched->si_period_frames);
		if (!period) continue; /* si-Periodicity 7: no sweep (next_sf divides by the period) */
		const unsigned slot = esp_sdr_si_slot_ms(k, window); /* the message's start in the SI period */
		/* Anchor the window on the SFN of the frame we are in (TS 36.331 5.2.1.2, the window for entry k
		 * starts at SFN floor(k*w/10), subframe k*w mod 10). */
		const unsigned phase = esp_sdr_si_slot_phase(c->sfn, period / 10U, slot);
		for (unsigned i = 0; i < window && attempts < SI_SWEEP_MAX; i++) {
			const unsigned sf = (phase + i) % period;
			if ((sf + 10U * (unsigned)(c->sfn % 2)) % 20 == 5) continue; /* SF5 of an even frame carries SIB1 */
			attempts++;
			if (stop_asked()) return;
			uint8_t payload[ESP_SDR_SI_MAX_BYTES];
			int len;
			struct lte20_control control = {0};
			if (wide) {
				len = lte20_rx_block(wide, lte20_rx_next(wide, period, sf, 2000), 0xffff, payload,
						     sizeof(payload), &control);
			} else {
				int start;
				if (capture_sf(next_sf(frame_start, period, sf), b, &start, NULL) != 0) continue;
				esp_sdr_si_rv(si_rv_of[i % 4U]);
				len = esp_sdr_si_from_capture(b->words, (int)b->count, start, (int)(sf % 10), payload,
							      sizeof(payload));
			}
			struct esp_sdr_si_priority si = {0};
			const int parsed = len > 0 ? esp_sdr_si_scan(payload, (size_t)len, &si) : 0;
			if (scan_diag) {
				P("diag   SI %u +%u ms: %d (SNR %.1f dB) parse %d seen 0x%lx", k, i, len, control.snr_db, parsed,
				  (unsigned long)si.seen_mask);
				for (int m = 0; m < len; m++) P("%s%02x", m ? "" : " ", payload[m]);
				P("\n");
			}
			if (len <= 0 || parsed == -ENOMSG) continue;
			/* SIB2: prach-ConfigIndex -> the RA-RNTIs the cell will answer (RNTI chase). */
			struct esp_sdr_sib2_rach rach;
			if (c->prach_index < 0 && esp_sdr_sib2_parse(payload, (size_t)len, &rach) == 0)
				c->prach_index = rach.prach_index;
			c->sib_seen_mask |= (uint16_t)si.seen_mask;
			for (unsigned f = 0; f < si.n_carriers; f++) (void)known_add(&scan_known, scan_khz_of_earfcn(si.carrier[f]), -1);
			if (si.utc_s && wall_clock_cell(si.utc_s, c->khz)) {
				char now[WALL_CLOCK_TEXT];
				wall_clock_text(si.utc_s, now);
				P("clock: %s UTC, from the cell at %ld.%ld MHz\n", now, (long)(c->khz / 1000), (long)(c->khz % 1000 / 100));
			}
			seen |= si.seen_mask; /* parsed -ENOTSUP: a SIB it cannot walk, after those in si */
			if (si.lte_set) { /* the highest of SIB3 and SIB5, which come in different messages */
				if (!c->lte_prio_set || si.lte > c->lte_prio) c->lte_prio = (uint8_t)si.lte;
				c->lte_prio_set = true;
			}
			if (si.legacy_set) { /* the highest of SIB6 and SIB7 */
				if (!c->legacy_prio_set || si.legacy > c->legacy_prio) c->legacy_prio = (uint8_t)si.legacy;
				c->legacy_prio_set = true;
			}
			if (!(want & ~seen)) return; /* all scheduled priority SIBs read: done */
			break; /* the rest of the window repeats this message */
		}
	}
}

/* Diagnostic: decode the MIB in several consecutive frames and print the SFN sequence (does the tower's SFN
 * advance? a live-PBCH tower counts; a pinned one repeats 0). frame_start is subframe 0 of some frame. */
static void read_sfn_diag(struct cell *c, uint64_t frame_start, struct esp_sdr_rx_burst *b)
{
	P("diag   SFN seq:");
	for (int i = 0; i < 12; i++) {
		int start;
		if (capture_sf(next_sf(frame_start + (uint64_t)i * 10U * cyc_ms, 10, 0), b, &start, NULL) != 0) { P(" x"); continue; }
		esp_sdr_dl_set_cfo(0.0f);
		struct esp_sdr_mib mib;
		if (esp_sdr_mib_decode(b->words, (int)b->count, start, &mib) == 1) P(" %d", mib.sfn);
		else P(" -");
	}
	P("\n");
	(void)c;
}

/* Diagnostic: the NoModem tower's SIB2 (subframe 0 of every frame; a real cell's SI window differs). */
static void read_sib2_diag(struct cell *c, uint64_t frame_start, struct esp_sdr_rx_burst *b)
{
	for (int attempt = 0; attempt < 4; attempt++) {
		int start;
		if (capture_sf(next_sf(frame_start, 10, 0), b, &start, NULL) != 0) continue;
		uint8_t payload[128];
		const int len = esp_sdr_si_from_capture(b->words, (int)b->count, start, 0, payload, sizeof(payload));
		struct esp_sdr_sib2_rach r;
		const int prc = len > 0 ? esp_sdr_sib2_parse(payload, (size_t)len, &r) : -1;
		P("diag   SIB2 try %d (sf 0): si %d, parse %d", attempt, len, prc);
		if (prc == 0)
			P(": prach_index %u root %u zcz %u prach_rb %u n1pucch %u", r.prach_index, r.root, r.zcz, r.prach_rb,
			  r.n1pucch);
		P("\n");
		if (prc == 0) break;
	}
	(void)c;
}
#endif

/* The capture at 16 MS/s folds everything k * 16 MHz from the LO onto it: a strong cell 16, 32 or 48 MHz away shows
 * here with its own PCI (the front end's filter is wider). At 40 MS/s that cell folds to -16, -8 or +8 MHz instead:
 * a short 40 MS/s capture on the cell's PSS keeps the real cell and drops the image. */
static float g_real; /* the best PSS real_cell() saw */
static bool real_cell(const struct cell *c)
{
	g_real = 0;
	for (int k = 0; k < (c->snr_db < 0.0f ? 12 : c->weak || c->snr_db < 6.0f ? 6 : 2); k++) { /* a weak one fades: more chances */
		struct esp_sdr_rx_burst b;
		uint64_t t0;
		/* The PSS 150 us into the 409 us capture. */
		const int rc = scan_capture(ESP_SDR_RATE_40MSPS, c->t_pss - 150U * cyc_ms / 1000U, 5, 0, &b, &t0);
		const float m = rc ? 0.0f : cs_pss_peak(g_x0, cs_decimate_by(b.words, (int)b.count, 40, 0, g_x0),
							c->pci % 3, c->cfo_hz);
		if (scan_diag) P("diag   PCI %d at 40 MS/s: capture %d, pss %.3f\n", c->pci, rc, m);
		g_real = fmaxf(g_real, m);
		if (m >= 0.25f) return true;
		static bool warned;
		if (rc && !warned) warned = true, P("scan: no 40 MS/s capture (%d): images 16-48 MHz away are not removed\n", rc);
		if (rc) return true;
	}
	return false;
}

/* A new cell found at the tuned point: null its offset (crystal), MIB, then SIB1 (10, 15 or 20 MHz, 2 or 4 ports). */
static void details(struct cell *c)
{
	if (c->layout != CS_FDD_NORMAL) return;
	const int32_t ppb_was = esp_sdr_get_freq_corr_ppb(), ppb = ppb_for(ppb_was, c->cfo_hz, c->khz);
	if (esp_sdr_set_freq_corr_ppb(ppb) != 0) goto out;
	sdr_sleep_ms(2);
	esp_sdr_dl_set_pci(c->pci);
	uint64_t frame_start = c->t_pss - pss_in_sf - (uint64_t)c->sf * cyc_ms;
	struct esp_sdr_rx_burst b;
	float cfo = 0;
	bool precise = false;
	const int rc = read_mib(c, &frame_start, &b, &cfo, &precise);
	if (scan_mib_result(c, rc, precise)) {
		c->ppb = ppb_for(ppb, cfo, c->khz);
		c->cfo_hz = (float)(ppb_was - c->ppb) * hz_of(c->khz) * 1e-9f; /* the precise offset at the scan's value */
		if (c->xtal_ok && esp_sdr_set_freq_corr_ppb(c->ppb) == 0) sdr_sleep_ms(2);
#if CONFIG_LTE_PHY_ANY_CELL
		if (c->nprb == 50 && c->ports != 1) {
			esp_sdr_dl_set_cfo(c->xtal_ok ? 0.0f : cfo);
			struct sib1_sched sched = {0};
			read_sib1(c, frame_start, &b, &sched);
			if (c->sib1) keep_sched(c, &sched);
			if (scan_diag && c->sib1) read_sib2_diag(c, frame_start, &b);
			if (c->sib1 && scan_prio) read_other_sibs(c, &sched, frame_start, &b, NULL); /* SIB3/5/6/7 (scan_prio) */
		} else if ((c->nprb == 75 || c->nprb == 100) && c->ports != 1 && !c->sib1_no_mem && scan_wide)
			read_sib1_20(c, frame_start, c->xtal_ok ? 0.0f : cfo);
		if (scan_diag) read_sfn_diag(c, frame_start, &b);
#endif
	}
out:
#if CONFIG_LTE_PHY_ANY_CELL
	wide_done();
#endif
	(void)esp_sdr_set_freq_corr_ppb(ppb_was);
}

static int by_khz(const void *a, const void *b)
{
	const struct cell *x = a, *y = b;
	return x->khz != y->khz ? (x->khz > y->khz) - (x->khz < y->khz) : x->pci - y->pci;
}

struct scan_stats scan_stats;
int scan_pass = 1;

/* The frequencies to listen to first. In RTC RAM: internal RAM is short. */
RTC_DATA_ATTR struct known scan_known;

/* Points of this scan worth more chances: a signal that gave no cell, or where an image says its cell is. */
static struct {
	int32_t khz;
	bool visited;
} g_hint[16];
static int g_hints;

static void hint_add(int32_t khz)
{
	for (int i = 0; i < g_hints; i++)
		if (labs(g_hint[i].khz - khz) <= 400) return; /* its skirt */
	if (g_hints == (int)(sizeof(g_hint) / sizeof(g_hint[0]))) return;
	g_hint[g_hints].khz = khz;
	g_hint[g_hints++].visited = false;
}

/* One scan. The points are heard in blocks: one capture (16 MHz) holds every raster point around its LO, so each point
 * is listened to twice for the price of the search alone. What may be a cell (a glimpse) is then tuned to and its
 * PSS slot summed until its SSS gives a number or nothing (listen). */
static struct {
	struct cell *out;
	int n, max, shifts, permille;
	uint8_t pass;
} g_run;
static struct {
	int32_t khz;
	int16_t pci;
} g_image[8]; /* dropped in this block: the points around an image show it too */
static int g_images;
static int32_t g_told_khz; /* the last signal without a number that was printed */
static int8_t g_blocks = -1; /* a cell off the LO reads as well as on it: 1 yes, 0 no, -1 not measured on this board */

enum { block_half = 45, room_glimpses = 40 };
struct glimpse {
	uint64_t at;	/* its capture's start, cycles */
	float peak, rank, cfo_hz; /* peak: the best single PSS */
	int32_t khz;
	int16_t pos;	/* the PSS in it (1 MS/s samples) */
	uint8_t root, slot;
};

/* A known cell this close, heard in this scan: its PSS leaks here, nothing to listen again for. */
static int32_t g_again_khz; /* read_again(): this one is listened to all the same */
static bool cell_near(int32_t khz)
{
	if (g_again_khz) return false;
	for (int i = 0; i < g_run.n; i++)
		if (labs(g_run.out[i].khz - khz) <= 500 && g_run.out[i].pass == g_run.pass) return true;
	return false;
}

static bool image_near(int32_t khz, int pci) /* pci -1: any */
{
	for (int i = 0; i < g_images && i < (int)(sizeof(g_image) / sizeof(g_image[0])); i++)
		if (labs(g_image[i].khz - khz) <= (pci < 0 ? 600 : 300) && (pci < 0 || g_image[i].pci == pci)) return true;
	return false;
}

int scan_found(int *permille)
{
	*permille = g_run.permille;
	return g_run.n;
}

/* On a full table, on `stop` or on the stop key: stop, and say so. */
static bool scan_stop(int32_t khz)
{
	if (g_run.n >= g_run.max) {
		P("scan: the cell table is full (%d cells): stopped at %ld.%ld MHz\n", g_run.max, (long)(khz / 1000),
		  (long)(khz % 1000 / 100));
		return true;
	}
	if (!stop_or_command()) return false;
	g_key = false;
	P("scan: stopped at %ld.%ld MHz\n", (long)(khz / 1000), (long)(khz % 1000 / 100));
	return true;
}

/* A monitor's table is full: the cell not heard for the longest time goes. */
static void make_room(void)
{
	int old = -1;
	if (g_run.n < g_run.max) return;
	for (int i = 0; i < g_run.n; i++)
		if (g_run.out[i].pass != g_run.pass && (old < 0 || g_run.out[i].heard_s < g_run.out[old].heard_s)) old = i;
	if (old < 0) return;
	g_run.n--;
	memmove(&g_run.out[old], &g_run.out[old + 1], sizeof(struct cell) * (size_t)(g_run.n - old));
}

/* Once per start, on the first cell with a MIB: its PSS with the LO on it and 3 MHz to either side. */
static void blocks_check(const struct cell *c)
{
	static const int8_t step[3] = {0, 30, -30};
	float sum[3] = {0};
	int got[3] = {0};
	for (int k = 0; k < 72 && !stop_asked(); k++) { /* a weak cell fades: many, in turn */
		const int i = k % 3;
		struct esp_sdr_rx_burst b;
		uint64_t t0;
		if (scan_tune(c->khz - 100 * step[i]) != 0 ||
		    scan_capture(ESP_SDR_RATE_16MSPS, c->t_pss - 500U * cyc_ms / 1000U, 5, esp_sdr_get_freq_corr_ppb(), &b, &t0) != 0) continue;
		sum[i] += cs_pss_peak(g_x0, cs_decimate_at(b.words, (int)b.count, step[i], 0, g_x0), c->pci % 3, c->cfo_hz);
		got[i]++;
	}
	(void)scan_tune(c->khz);
	if (got[0] < 12 || got[1] + got[2] < 24 || sum[0] < 0.3f * (float)got[0]) return; /* too weak to tell: the next cell */
	const float on = sum[0] / (float)got[0], off = (sum[1] + sum[2]) / (float)(got[1] + got[2]);
	g_blocks = off >= 0.6f * on;
	P("scan: PSS %.2f tuned to this cell, %.2f tuned 3 MHz off: %s\n", on, off,
	  g_blocks ? "many points per capture" : "one point per capture from here on");
}

/* A cell identified at khz, where the radio is tuned: checked, read, into the table. */
static void take(struct cell *f, int32_t khz)
{
	struct cell *const out = g_run.out;
	int j = 0;
	/* A cell far off the LO shows at two raster points: the one nearer its offset 0 stays. */
	while (j < g_run.n && !(out[j].pci == f->pci && labs(out[j].khz - khz) <= 300)) j++;
	if (j < g_run.n && out[j].pass == g_run.pass && !(g_again_khz && !out[j].sib1) && fabsf(out[j].cfo_hz) <= fabsf(f->cfo_hz)) return;
	if (image_near(khz, f->pci)) return;
	f->khz = khz;
	f->band = scan_band(khz);
	if (!real_cell(f)) {
		if (stop_asked()) return;
		const bool more = image_near(khz, -1); /* a wrong number read in its skirt */
		g_image[g_images % 8].khz = khz;
		g_image[g_images++ % 8].pci = (int16_t)f->pci;
		if (more) return;
		for (int32_t d = 16000; d <= 48000; d += 16000) { /* where the cell itself is, if this was its image */
			hint_add(khz + d);
			hint_add(khz - d);
		}
		scan_stats.images++;
		P("scan: PCI %d at %ld.%ld MHz dropped: PSS %.2f at 40 MS/s (the image of a cell 16-48 MHz away, or too weak)\n", f->pci,
		  (long)(khz / 1000), (long)(khz % 1000 / 100), g_real);
		return;
	}
	details(f);
	if (stop_asked()) return; /* half read: not kept */
	const bool have = j < g_run.n;
	if (f->weak && !f->nprb && !have) { /* not confirmed by a MIB */
		if (!cell_near(khz)) {
			scan_stats.weak++;
			hint_add(khz);
			P("scan: PCI %d perhaps at %ld.%ld MHz, too weak for its MIB (SNR %.1f dB, PSS %.2f)\n", f->pci, (long)(khz / 1000),
			  (long)(khz % 1000 / 100), f->snr_db, g_real);
		}
		return;
	}
	f->heard_s = (uint32_t)(esp_timer_get_time() / 1000000) + 1;
	f->pass = g_run.pass;
	if (have) {
		const bool other = scan_other_cell(&out[j], f);
		scan_merge(&out[j], f);
		if (other) P("scan: PCI %d at %ld.%ld MHz has another identity than before\n", f->pci, (long)(khz / 1000), (long)(khz % 1000 / 100));
	} else {
		make_room();
		if (g_run.n >= g_run.max) return;
		j = g_run.n++;
		out[j] = *f;
		out[j].known = known_cell(&scan_known, khz, f->pci);
	}
	/* A known cell heard again counts also when its MIB was not read this time. */
	if (f->nprb || known_cell(&scan_known, khz, f->pci)) known_heard(&scan_known, khz, f->pci, wall_clock(), wall_clock_sure() != 0);
	known_visited(&scan_known, khz, true);
	P("scan: cell at %ld.%ld MHz PCI %d%s\n", (long)(khz / 1000), (long)(khz % 1000 / 100), f->pci,
	  f->nprb ? "" : " (no MIB)");
	if (f->nprb && f->layout == CS_FDD_NORMAL && g_blocks < 0) blocks_check(f);
	/* Without the precise sync the MIB still puts the value within about 1 ppm. */
	if (f->nprb && labs(f->ppb) <= SCAN_XTAL_MAX_PPB && g_run.shifts > 3) { /* the crystal is known now: a narrower search */
		(void)esp_sdr_set_freq_corr_ppb(f->ppb);
		g_run.shifts = 3;
		P("scan: crystal %ld ppb from this cell; offset search now +-15 kHz\n", (long)f->ppb);
	}
	if (scan_progress) scan_progress(khz, g_run.n, g_run.permille, &out[j]);
}

/* 5 ms on the cell's clock, for a crystal ppb off. */
static double half_frame(int32_t ppb) { return 5.0 * (double)cyc_ms * (1.0 + (double)ppb * 1e-9); }

/* The PSS of a glimpse again and again at the tuned point, its SSS summed.
 * The capture is moved so that the PSS sits in its middle: at its start the SSS, one symbol earlier, would be cut off.
 * True: *c is a cell to try the MIB of; *best_id: the best number in any case. */
static bool listen(const struct glimpse *g, struct cell *c, float *mean, struct sss_hit *best_id)
{
	enum { first = 10, last = 20 };
	float sum[CS_SSS_SUM], metric = 0, cfo = 0, power = 0, best = 0;
	const int32_t corr = esp_sdr_get_freq_corr_ppb(); /* a known crystal is nearer than the 5 kHz steps of g's offset */
	const int32_t ppb = g_run.shifts <= 3 ? corr : ppb_for(corr, g->cfo_hz, g->khz);
	const double period = half_frame(ppb);
	enum { middle = 450 };
	uint64_t at = g->at + 5U * cyc_ms - (uint64_t)((int64_t)(middle - g->pos) * raw_per_cs * cyc_per_raw), start = 0, t_best = 0;
	const uint64_t ref = at;
	int expect = middle;
	int hits = 0, best_odd = 0;
	struct sss_hit id = {0};
	bool ok = false;
	memset(sum, 0, sizeof(sum));
	for (int k = 0, fails = 0; k < last && fails < 4 && !ok && !stop_asked(); k++) {
		struct esp_sdr_rx_burst b;
		uint64_t t0;
		if (scan_capture(ESP_SDR_RATE_16MSPS, at, 5, ppb, &b, &t0) != 0) {
			fails++;
			continue;
		}
		const double since = (double)(int64_t)(t0 - ref), halves = floor(since / period + 0.5);
		const int n0 = cs_decimate(b.words, (int)b.count, 0, g_x0), n1 = cs_decimate(b.words, (int)b.count, CS_DEC / 2, g_x1);
		struct pss_cand x = {.metric = 1, .cfo_hz = g->cfo_hz, .nid2 = g->root,
				     .pos = expect - (int)lround((since - halves * period) / (raw_per_cs * cyc_per_raw))}, y = x;
		const int was = x.pos;
		pss_refine(g_x0, n0, &x);
		pss_refine(g_x1, n1, &y);
		const bool half = y.metric > x.metric;
		const struct pss_cand *p = half ? &y : &x;
		const float *s = half ? g_x1 : g_x0;
		if (p->metric <= 0) continue;
		if (p->metric >= CS_PSS_MIN) expect += p->pos - was; /* it may drift */
		if (!hits) start = t0;
		const int odd = (int)(llround((double)(int64_t)(t0 - start) / period) & 1);
		sss_sum_add(s, half ? n1 : n0, p, odd, sum);
		hits++;
		float e = 0;
		for (int m = 2 * p->pos; m < 2 * (p->pos + CS_PSS_LEN); m++) e += s[m] * s[m];
		metric += p->metric;
		cfo += p->metric * p->cfo_hz;
		power += p->metric * e / CS_PSS_LEN;
		if (p->metric > best) {
			best = p->metric;
			best_odd = odd;
			t_best = t0 + (uint64_t)((half ? CS_DEC / 2 : 0) + raw_per_cs * p->pos + raw_per_cs - 1) * cyc_per_raw;
		}
		sss_sum_best(sum, hits, &id);
		ok = sss_sum_ok(&id, hits);
		const float h = (float)hits; /* go on past the first ones only when it may still get there */
		if (hits >= first && id.metric * h * 62.0f < 0.75f * (h + 4.5f * sqrtf(h) + 6.0f)) break;
	}
	/* Two cells in step on one frequency: neither number stands out, but the MIB can tell. */
	if (!ok && hits >= first && id.metric * (float)hits * 62.0f >= (float)hits + 4.5f * sqrtf((float)hits) + 6.0f) ok = true;
	*mean = hits ? metric / (float)hits : 0.0f;
	*best_id = id;
	if (scan_diag)
		P("diag   listened %d times, nid2 %d: pss mean %.3f best %.3f %+.0f Hz -> sss sum %.3f (second %.3f) PCI %d: %s\n", hits, g->root, *mean,
		  best, metric > 0 ? cfo / metric : 0.0f, id.metric, id.second, 3 * id.nid1 + g->root, ok ? "a cell, needs a MIB" : "nothing sure");
	if (!ok || fabsf(cfo / metric) > raster_half_hz) return false;
	const float m = fminf(*mean, 0.999f);
	*c = (struct cell){.pci = 3 * id.nid1 + g->root, .sf = id.sf ^ (best_odd ? 5 : 0), .layout = CS_FDD_NORMAL, .sss = id.metric,
			   .signal_db = 10.0f * log10f(power / (float)hits / 262144.0f + 1e-12f), .snr_db = 10.0f * log10f(m / (1.0f - m)),
			   .cfo_hz = cfo / metric, .t_pss = t_best, .weak = true, .prach_index = -1};
	return true;
}

/* Two for a point at most: the skirt of a strong cell must not push a weak one out. */
static int glimpse_add(struct glimpse *g, int n, const struct glimpse *c)
{
	int i = 0;
	while (i < n && !(g[i].khz == c->khz && g[i].root == c->root && g[i].slot == c->slot && abs(g[i].pos - c->pos) <= 2)) i++;
	if (i < n) { /* the same one again: out, to come back in its order */
		if (g[i].rank >= c->rank) return n;
		memmove(&g[i], &g[i + 1], sizeof(*g) * (size_t)(n - i - 1));
		n--;
	}
	int here = 0, low = 0;
	for (i = 0; i < n; i++)
		if (g[i].khz == c->khz) here++, low = i;
	if (here >= 2) {
		if (g[low].rank >= c->rank) return n;
		memmove(&g[low], &g[low + 1], sizeof(*g) * (size_t)(n - low - 1));
		n--;
	}
	i = n < room_glimpses ? n : room_glimpses;
	while (i > 0 && g[i - 1].rank < c->rank) i--;
	if (i == room_glimpses) return n;
	if (n == room_glimpses) n--;
	memmove(&g[i + 1], &g[i], sizeof(*g) * (size_t)(n - i));
	g[i] = *c;
	return n + 1;
}

/* A block's point heard by the search of every cell in one burst (pss_round) already. */
static uint32_t g_round_done[(2 * block_half + 32) / 32];

/* The glimpses of one slot: tuned to and listened to. False: a key. */
static bool follow(const struct glimpse *g, int n, int32_t first, int step)
{
	for (int i = 0; i < n && !stop_asked(); i++) {
		const int32_t khz = g[i].khz;
		const int p = (int)(khz - first) / step;
		const bool strong = g[i].peak >= CS_PSS_MIN;
		if (cell_near(khz) && (!strong || (g_round_done[p / 32] >> p % 32 & 1U))) continue;
		if (scan_tune(khz) != 0) {
			P("scan: a signal at %ld.%ld MHz, where the radio does not tune\n", (long)(khz / 1000), (long)(khz % 1000 / 100));
			continue;
		}
		struct cell c;
		struct sss_hit id;
		float mean = 0;
		if (!cell_near(khz)) { /* first, while its timing is fresh */
			scan_stats.again++;
			if (listen(&g[i], &c, &mean, &id)) take(&c, khz);
			else if (mean >= 0.2f && !stop_asked() && !image_near(khz, -1)) {
				hint_add(khz);
				if (labs(khz - g_told_khz) > 400) {
					g_told_khz = khz;
					scan_stats.at_limit++;
					P("scan: a signal at %ld.%ld MHz (PSS %.2f) without a cell number (best PCI %d, SSS %.3f, next %.3f)\n",
					  (long)(khz / 1000), (long)(khz % 1000 / 100), mean, 3 * id.nid1 + g[i].root, id.metric, id.second);
				}
			}
		}
		if (strong && !(g_round_done[p / 32] >> p % 32 & 1U) && !stop_asked()) { /* every cell that one burst identifies here */
			struct cell found[6];
			g_round_done[p / 32] |= 1U << p % 32;
			(void)scan_tune(khz);
			maybe_reset();
			const int k = pss_round(g_run.shifts, found, 6);
			for (int f = 0; f < k && !stop_asked(); f++) take(&found[f], khz);
		}
	}
	return !stop_asked();
}

/* count points from first on, all in captures at lo: 6 slots that cover the PSS's 5 ms, each heard twice (once with an
 * unknown crystal: that search is long), its glimpses followed before the next slot, best first: their timing drifts.
 * 0, -1: no capture, -2: a key, search them again. */
static int block_search(int32_t lo, int32_t first, int count, int step)
{
	static RTC_DATA_ATTR struct glimpse g[room_glimpses]; /* off the stack, which a cell's reading needs */
	struct heard { float m[3]; int16_t pos[3]; } *row = (struct heard *)g_x1;
	_Static_assert(sizeof(struct heard) * (2 * block_half + 1) <= 2 * 1024 * sizeof(float), "g_x1 holds a block's row");
	const uint64_t t_ref = sdr_cycles64();
	int fails = 0;
	for (int k = 0; k < bursts; k++) {
		const bool narrow = g_run.shifts <= 3; /* a cell of the slot before may have given the crystal */
		const int32_t ppb = esp_sdr_get_freq_corr_ppb();
		const double period = half_frame(ppb);
		uint64_t t_first = 0;
		int n = 0;
		if (k && scan_tune(lo) != 0) return -1;
		for (int r = 0; r < (narrow ? 2 : 1); r++) {
			struct esp_sdr_rx_burst b;
			uint64_t t0;
			while (scan_capture(ESP_SDR_RATE_16MSPS, r ? t_first : t_ref + (uint64_t)k * 17U * cyc_ms / 20U, 5, ppb, &b, &t0) != 0)
				if (++fails > 3) return -1;
			const double since = r ? (double)(int64_t)(t0 - t_first) : 0.0;
			const int moved = (int)lround((since - floor(since / period + 0.5) * period) / (raw_per_cs * cyc_per_raw));
			if (!r) t_first = t0;
			for (int p = 0; p < count; p++) {
				const int32_t khz = first + p * step;
				struct pss_hit h;
				if (p % 4 == 3 && stop_asked()) return -2;
				pss_search(g_x0, cs_decimate_at(b.words, (int)b.count, (int)(khz - lo) / 100, 0, g_x0), narrow ? 1 : g_run.shifts, &h);
				for (int q = 0; q < 3; q++) {
					const struct pss_cand *c = &h.cand[q][0];
					const float was = r ? row[p].m[q] : 0.0f;
					const bool pair = r && abs(c->pos - (row[p].pos[q] - moved)) <= 1 && was + c->metric >= CS_PSS_PAIR;
					if (scan_diag) P("diag slot %d.%d nid2 %d: pss %.3f %+.0f Hz at %d%s\n", k, r, q, c->metric, c->cfo_hz, c->pos, pair ? ", twice" : "");
					row[p].m[q] = c->metric;
					row[p].pos[q] = (int16_t)c->pos;
					if (fabsf(c->cfo_hz) > raster_half_hz || !(pair || c->metric >= CS_PSS_AGAIN)) continue;
					n = glimpse_add(g, n, &(struct glimpse){.at = t0, .peak = fmaxf(c->metric, pair ? was : 0.0f),
						.rank = c->metric + (pair ? was : 0.0f), .cfo_hz = c->cfo_hz, .khz = khz, .pos = (int16_t)c->pos,
						.root = (uint8_t)q, .slot = (uint8_t)k});
				}
			}
		}
		if (n && !follow(g, n, first, step)) return -2;
	}
	return 0;
}

/* The LO near lo that the radio locks to; 0: none. */
static int32_t tune_near(int32_t lo, int room)
{
	for (int d = 0; d <= room; d += 500) {
		if (scan_tune(lo + d) == 0) return lo + d;
		if (d && scan_tune(lo - d) == 0) return lo - d;
	}
	return 0;
}

/* count points from first on: searched, and each glimpse followed. False: stopped by a key, search them again. */
static bool block(int32_t first, int count, int step)
{
	const int32_t mid = first + count / 2 * step, lo = tune_near(mid, count > 1 ? 1500 : 0);
	if (!lo) {
		scan_stats.not_tunable += count;
		return true;
	}
	g_images = 0;
	memset(g_round_done, 0, sizeof(g_round_done));
	const int rc = block_search(lo, first, count, step);
	if (rc == -1) scan_stats.not_heard += count;
	return rc != -2 && !stop_asked();
}

/* The known frequencies in the ranges not listened to in this scan, and its hints, each up to 4 times; a known one that
 * several scans missed gets one. */
static bool visit_known(const int32_t (*ranges)[2], int nranges)
{
	int left = 2 * KNOWN_MAX; /* a full list could turn round for ever */
	for (int i = 0; i < scan_known.n && left > 0; i++) {
		const int32_t khz = scan_known.e[i].khz;
		const int times = scan_known.e[i].missed < 3 ? 4 : 1, lost = scan_stats.not_heard + scan_stats.not_tunable;
		bool in = false;
		for (int r = 0; r < nranges; r++) in |= khz >= ranges[r][0] && khz <= ranges[r][1];
		if (!in || (scan_known.e[i].flags & KNOWN_VISITED)) continue;
		if (scan_progress) scan_progress(khz, g_run.n, g_run.permille, NULL);
		for (int k = 0; k < times && !cell_near(khz); k++)
			if (!block(khz, 1, 100)) return false;
		known_visited(&scan_known, khz, scan_stats.not_heard + scan_stats.not_tunable == lost);
		left--;
		i = -1; /* a cell's SIB5 adds to the front */
	}
	for (int i = 0; i < g_hints; i++) { /* the list may grow here */
		const int32_t khz = g_hint[i].khz;
		bool in = false;
		for (int r = 0; r < nranges; r++) in |= khz >= ranges[r][0] && khz <= ranges[r][1];
		if (!in || g_hint[i].visited) continue;
		if (scan_progress) scan_progress(khz, g_run.n, g_run.permille, NULL);
		for (int k = 0; k < 4 && !cell_near(khz); k++)
			if (!block(khz, 1, 100)) return false;
		g_hint[i].visited = true;
	}
	return true;
}

#if CONFIG_LTE_PHY_ANY_CELL
/* The cells of this pass whose SIB1 could be read and was not: a weak one fades, now may be better. False: a key. */
static bool read_again(void)
{
	for (int i = 0; i < g_run.n; i++) {
		const struct cell *c = &g_run.out[i];
		if (c->sib1 || c->sib1_no_mem || !c->sib1_tries || c->pass != g_run.pass || c->ports == 1) continue;
		const int32_t khz = c->khz;
		P("scan: PCI %d at %ld.%ld MHz again, for its SIB1\n", c->pci, (long)(khz / 1000), (long)(khz % 1000 / 100));
		bool go = true;
		for (int k = 0; k < 3 && go && !g_run.out[i].sib1; k++) {
			g_again_khz = khz;
			go = block(khz, 1, 100);
			g_again_khz = 0;
		}
		if (!go) return false;
	}
	return true;
}
#endif

int scan_run(const int32_t (*ranges)[2], int nranges, int step, int shifts, struct cell *out, int max)
{
	int32_t next = 0;
	return scan_run_from(ranges, nranges, step, shifts, out, 0, max, &next);
}

int scan_run_from(const int32_t (*ranges)[2], int nranges, int step, int shifts, struct cell *out, int n, int max,
		  int32_t *next)
{
	const int64_t t = esp_timer_get_time();
	const int32_t from = *next;
	static uint8_t pass;
	int points = 0, total = 0, before = 0;
	bool stopped = false;
	if (++pass == 0) pass = 1;
	g_run.out = out, g_run.n = n, g_run.max = max, g_run.shifts = shifts, g_run.pass = pass;
	memset(&scan_stats, 0, sizeof(scan_stats));
	*next = 0;
	for (int r = 0; r < nranges; r++) total += (int)((ranges[r][1] - ranges[r][0]) / step) + 1;
	if (scan_pass <= 1) g_key = false; /* between passes it counts */
	/* One point: the caller wants that one. A stopped scan had its known ones. */
	known_begin(&scan_known, total > 1 && !from && scan_pass <= 1);
	g_hints = 0;
	g_told_khz = 0;
	g_run.permille = 0;
	if (from)
		for (int i = 0; i < scan_known.n; i++) scan_known.e[i].flags |= KNOWN_VISITED;
	else if (total > 1 && !visit_known(ranges, nranges) && (stopped = scan_stop(ranges[0][0])))
		*next = ranges[0][0];
	/* Blocks not proven on this board: a later pass listens in the plain way, in case they hear nothing here. Their edges
	 * move by half a block from pass to pass. */
	const int width = step == 100 && g_blocks != 0 && (g_blocks > 0 || scan_pass % 2) ? 2 * block_half + 1 : 1;
	for (int r = 0; r < nranges && !stopped; before += (int)((ranges[r][1] - ranges[r][0]) / step) + 1, r++) {
		if (from > ranges[r][1]) continue; /* done before the stop */
		const int32_t lo = from > ranges[r][0] ? from : ranges[r][0];
		P("scan: %ld.%ld - %ld.%ld MHz\n", (long)(lo / 1000), (long)(lo % 1000 / 100),
		  (long)(ranges[r][1] / 1000), (long)(ranges[r][1] % 1000 / 100));
		int count = scan_pass % 2 ? width : (width + 1) / 2;
		for (int32_t khz = lo; khz <= ranges[r][1]; khz += count * step, count = g_blocks == 0 ? 1 : width) {
			const int left = (int)((ranges[r][1] - khz) / step) + 1;
			if (count > left) count = left;
			g_run.permille = (before + (int)((khz - ranges[r][0]) / step)) * 1000 / total;
			if (scan_progress && (count > 1 || points % 5 == 0)) scan_progress(khz, g_run.n, g_run.permille, NULL);
			make_room();
			if ((stopped = scan_stop(khz))) {
				if (g_run.n < max) *next = khz;
				break;
			}
			if (!block(khz, count, step) && (stopped = scan_stop(khz))) {
				*next = khz;
				break;
			}
			if ((points + count) / 100 != points / 100) P("scan: %ld.%ld MHz, %d cells\n", (long)(khz / 1000), (long)(khz % 1000 / 100), g_run.n);
			points += count;
			if (total > 1 && !visit_known(ranges, nranges) && (stopped = scan_stop(khz + count * step))) {
				*next = khz + count * step;
				break;
			}
		}
	}
#if CONFIG_LTE_PHY_ANY_CELL
	if (!stopped && total > 1 && !read_again() && scan_stop(ranges[nranges - 1][1])) *next = ranges[nranges - 1][1];
#endif
	if (total > 1 && !from && scan_pass <= 1) known_end(&scan_known); /* a monitor is one scan */
	n = g_run.n;
	qsort(out, (size_t)n, sizeof(*out), by_khz);
	scan_stats.points = points;
	scan_stats.seconds = (int)((esp_timer_get_time() - t) / 1000000);
	P("scan: %d points (%d not tunable), %d cells, %d s\n", points, scan_stats.not_tunable, n, scan_stats.seconds);
	if (scan_stats.again || scan_stats.images || scan_stats.weak)
		P("scan: listened longer to %d traces: %d signals without a cell number, %d images, %d cells too weak for their MIB\n",
		  scan_stats.again, scan_stats.at_limit, scan_stats.images, scan_stats.weak);
	if (scan_stats.not_heard) P("scan: %d points not searched: the radio returned no capture there\n", scan_stats.not_heard);
	return n;
}

int scan_xtal_measure(const struct cell *cells, int n, int32_t *ppb, int *which)
{
	int best = -1;
	bool rough = false; /* only cells too weak for the precise sync: more readings, which have to agree */
	for (int pass = 0; pass < 2 && best < 0; pass++) {
		rough = pass > 0;
		for (int i = 0; i < n; i++)
			if ((rough ? cells[i].nprb != 0 : cells[i].xtal_ok) && (best < 0 || cells[i].signal_db > cells[best].signal_db)) best = i;
	}
	if (best < 0) return -1;
	*which = best;
	struct cell c = cells[best];
	if (scan_tune(c.khz) != 0) return -1;
	int32_t v[4];
	int got = 0;
	maybe_reset();
	for (int k = 0; k < (rough ? 24 : 6) && got < 4; k++) {
		struct cell f[6];
		const int m = pss_round(3, f, 6);
		for (int i = 0; i < m; i++) {
			if (f[i].pci != c.pci) continue;
			f[i].khz = c.khz;
			details(&f[i]);
			if (got < 4 && (f[i].xtal_ok || (rough && f[i].nprb))) v[got++] = f[i].ppb;
		}
	}
	if (got == 0) return -1;
	for (int i = 1; i < got; i++) /* the median */
		for (int j = i; j > 0 && v[j] < v[j - 1]; j--) {
			const int32_t s = v[j];
			v[j] = v[j - 1];
			v[j - 1] = s;
		}
	if (rough && (got < 2 || v[got - 1] - v[0] > 1500)) return -1;
	*ppb = v[got / 2];
	return 0;
}

void scan_lock(int32_t khz, int pci, int shifts)
{
	if (scan_tune(khz) != 0) {
		P("lock: %ld kHz is out of the radio's range\n", (long)khz);
		return;
	}
	P("lock: %ld.%ld MHz, a line about every second until `stop`\n", (long)(khz / 1000), (long)(khz % 1000 / 100));
	g_key = false;
	g_run.n = 0; /* no scan: `cells` has nothing new */
	maybe_reset();
	for (int s = 0; s < 600 && !stop_or_command(); s++) {
		const int64_t t = esp_timer_get_time();
		struct cell f[6];
		const int n = pss_round(shifts, f, 6);
		int b = -1;
		for (int i = 0; i < n; i++)
			if ((pci < 0 || f[i].pci == pci) && (b < 0 || f[i].signal_db > f[b].signal_db)) b = i;
		if (b < 0) {
			P("lock: no cell%s\n", pci < 0 ? "" : " with this PCI");
		} else if (!real_cell(&f[b])) {
			P("lock: PCI %3d here is an image of a cell 16, 32 or 48 MHz away\n", f[b].pci);
		} else {
			char bar[21];
			const int k = (int)fmaxf(0.0f, fminf(20.0f, f[b].snr_db));
			memset(bar, '#', (size_t)k);
			memset(bar + k, '.', (size_t)(20 - k));
			bar[20] = 0;
			P("lock: PCI %3d signal %6.1f dB (relative) SNR %5.1f dB [%s] offset %+6.0f Hz\n", f[b].pci,
			  f[b].signal_db, f[b].snr_db, bar, f[b].cfo_hz);
		}
		if (scan_progress) scan_progress(khz, -1, 0, b >= 0 && real_cell(&f[b]) ? &f[b] : &(struct cell){.pci = -1});
		for (int64_t left; (left = 1000000 - (esp_timer_get_time() - t)) > 0 && !stop_asked();)
			sdr_sleep_us(scan_poll && left > 50000 ? 50000U : (uint32_t)left);
	}
	g_key = false;
	P("lock: stopped\n");
}

/* SIB1's band, or the frequency's (no SIB1, or SIB1's 64: a band above 64). */
static int band_of(const struct cell *c) { return c->sib1 && c->si.band < 64 ? c->si.band : c->band; }

static void plmns(const struct cell *c, char *s, size_t size)
{
	size_t at = 0;
	s[0] = 0;
	for (int i = 0; i < c->si.nplmn && at + 12 < size; i++)
		at += (size_t)snprintf(s + at, size - at, "%s%03d/%0*d", i ? " " : "", c->si.plmn[i].mcc,
				       c->si.plmn[i].mnc_digits, c->si.plmn[i].mnc);
}

struct scan_signals scan_cell_signals(const struct cell *c)
{
	const enum scan_downgrade dv = scan_downgrade_verdict(c->lte_prio_set, c->lte_prio, c->legacy_prio_set,
							     c->legacy_prio);
	const unsigned ida = scan_cell_identity_anomalies(c->khz, (unsigned)c->si.band, c->pci);
	struct scan_signals sg = {
		.unread = !c->sib1,
		.hint = scan_cell_flagged(c->sib1 && scan_sib1_incomplete(c->n_sched),
					  scan_sib1_anomalies(c->sib1, c->n_sched, c->si.nplmn, c->si.barred, c->si.tac),
					  c->sib1 ? (c->si_overflow ? SCAN_SI_ANOM_WINDOW_OVERFLOW : SCAN_SI_ANOM_NONE) : 0,
					  c->sib1 && scan_si_unseen_counts(c->sib_schedule_mask, c->sib_seen_mask, c->snr_db),
					  scan_priority_hints(c->lte_prio_set, c->lte_prio, c->legacy_prio_set,
							      c->legacy_prio),
					  ida),
		.legacy_only = dv == SCAN_DOWNGRADE_LEGACY_ONLY,
		.downgrade = dv == SCAN_DOWNGRADE_PREFERS_LEGACY,
		.redirect_rat = c->redirect_rat,
		.imsi_high = c->imsi_verdict == SCAN_IMSI_HIGH,
		.null_cipher = c->null_cipher,
	};
	return sg;
}

void scan_print(const struct cell *c, int n)
{
	const struct cell *const base = c;
	P("\n   MHz   band  PCI  type  width   ports  signal (dB, relative)  SNR (dB)  details\n");
	for (int i = 0; i < n; i++, c++) {
		char details[256] = "";
		const enum scan_details_reason why = scan_mib_accept(c->nprb, c->ports, c->layout);
		if (why == SCAN_DETAILS_TDD) {
			/* TDD-Config from SIB1 (sa0..sa6, ssp0..ssp8), when decoded; the PHY path stays out. */
			if (c->sib1 && c->si.tdd && c->si.tdd_sa >= 0)
				snprintf(details, sizeof(details), "TDD: not supported (sa%d ssp%d)", c->si.tdd_sa,
					 c->si.tdd_ssp);
			else
				snprintf(details, sizeof(details), "TDD: not supported");
		} else if (c->sib1) {
			char p[64];
			plmns(c, p, sizeof(p));
			snprintf(details, sizeof(details), "PLMN %s TAC %u cell %u%s", p, c->si.tac, c->si.cell_id,
				 c->si.barred ? " barred" : "");
		} else if (why == SCAN_DETAILS_OK && c->sib1_no_mem) {
			snprintf(details, sizeof(details), "details: no memory to read this 15/20 MHz cell");
		} else {
			snprintf(details, sizeof(details), "%s", why == SCAN_DETAILS_OK ? scan_sib1_why(c) : scan_details_text(why));
		}
		/* cellReselectionPriority of the broadcast SIBs, when decoded (36.331): both numbers and the verdict
		 * (scan_verdict.c) — a higher legacy than LTE priority is the 2G-downgrade indicator. */
		if (c->sib1 && (c->lte_prio_set || c->legacy_prio_set)) {
			size_t at = strlen(details);
			snprintf(details + at, sizeof(details) - at, " | prio lte %u legacy %u (%s)",
				 c->lte_prio_set ? c->lte_prio : 0u, c->legacy_prio_set ? c->legacy_prio : 0u,
				 scan_downgrade_name(scan_downgrade_verdict(c->lte_prio_set, c->lte_prio,
									      c->legacy_prio_set, c->legacy_prio)));
			/* soft priority hints (scan_verdict.c): odd but legal combinations, never the verdict */
			const unsigned ph = scan_priority_hints(c->lte_prio_set, c->lte_prio,
								c->legacy_prio_set, c->legacy_prio);
			if (ph & SCAN_PRIO_HINT_LEGACY_ZERO) {
				at = strlen(details);
				snprintf(details + at, sizeof(details) - at, " | legacy prio 0");
			}
			if (ph & SCAN_PRIO_HINT_LTE_ZERO) {
				at = strlen(details);
				snprintf(details + at, sizeof(details) - at, " | lte prio 0 with legacy");
			}
		}
		/* Rayhunter's incomplete_sib: a SIB1 with a one-entry schedulingInfoList reads as incomplete. */
		if (c->sib1 && scan_sib1_incomplete(c->n_sched)) {
			size_t at = strlen(details);
			snprintf(details + at, sizeof(details) - at, " | sib1 incomplete");
		}
		/* SIB1 anomalies (scan_verdict.c): multiple PLMNs, barred while scheduling SI, or reserved-looking TAC. */
		const unsigned sib1_anom = scan_sib1_anomalies(c->sib1, c->n_sched, (unsigned)c->si.nplmn, c->si.barred,
							       c->si.tac);
		if (sib1_anom & SCAN_SIB1_ANOM_MULTI_PLMN) {
			size_t at = strlen(details);
			snprintf(details + at, sizeof(details) - at, " | multi-plmn");
		}
		if (sib1_anom & SCAN_SIB1_ANOM_BARRED_SI) {
			size_t at = strlen(details);
			snprintf(details + at, sizeof(details) - at, " | barred with SI");
		}
		if (sib1_anom & SCAN_SIB1_ANOM_TAC) {
			size_t at = strlen(details);
			snprintf(details + at, sizeof(details) - at, " | tac anomaly");
		}
		/* SI schedule consistency (scan_verdict.c): a window spilling past its period, and a SIB
		 * announced in the schedule that never decoded in the SI window sweep. */
		if (c->sib1) {
			const unsigned si_anom = (c->si_overflow ? SCAN_SI_ANOM_WINDOW_OVERFLOW : SCAN_SI_ANOM_NONE);
			if (si_anom & SCAN_SI_ANOM_WINDOW_OVERFLOW) {
				size_t at = strlen(details);
				snprintf(details + at, sizeof(details) - at, " | si window overlaps");
			}
			const uint64_t unseen = scan_si_unseen(c->sib_schedule_mask, c->sib_seen_mask);
			if (unseen) {
				size_t at = strlen(details);
				snprintf(details + at, sizeof(details) - at, " | announced SIB unseen");
			}
			if (c->sib16) {
				size_t at = strlen(details);
				snprintf(details + at, sizeof(details) - at, " | sends the time");
			}
		}
		/* cell identity checks (scan_verdict.c): the band the SIB1 names must match the frequency's,
		 * and PCI is 0..503. */
		if (c->sib1) {
			const unsigned ida = scan_cell_identity_anomalies(c->khz, (unsigned)c->si.band, c->pci);
			if (ida & SCAN_ID_ANOM_BAND) {
				size_t at = strlen(details);
				snprintf(details + at, sizeof(details) - at, " | band mismatch (SIB1 %u)",
					 (unsigned)c->si.band);
			}
			if (ida & SCAN_ID_ANOM_PCI) {
				size_t at = strlen(details);
				snprintf(details + at, sizeof(details) - at, " | pci out of range");
			}
		}
		if (c->null_cipher) {
			size_t at = strlen(details);
			snprintf(details + at, sizeof(details) - at, " | null cipher");
		}
		if (scan_redirect_downgrade(c->redirect_rat)) {
			size_t at = strlen(details);
			snprintf(details + at, sizeof(details) - at, " | redirect %s",
				 scan_redirect_name(c->redirect_rat));
		}
		if (c->imsi_verdict == SCAN_IMSI_HIGH) {
			size_t at = strlen(details);
			snprintf(details + at, sizeof(details) - at, " | imsi request");
		} else if (c->imsi_verdict == SCAN_IMSI_INFO) {
			size_t at = strlen(details);
			snprintf(details + at, sizeof(details) - at, " | imsi request (no auth)");
		}
		/* the RA-RNTIs the cell's PRACH configuration answers (SIB2 prach-ConfigIndex, FDD format 0):
		 * the RNTI chase starts here — an RA-RNTI the scanner heard on the PDCCH is one of these. */
		if (c->prach_index >= 0) {
			uint16_t ra[10], ra_odd[10];
			const unsigned n_e = scan_rnti_ra_list((unsigned)c->prach_index, 0, ra, 10);
			const unsigned n_o = scan_rnti_ra_list((unsigned)c->prach_index, 1, ra_odd, 10);
			if (n_e || n_o) {
				size_t at = strlen(details);
				at += (size_t)snprintf(details + at, sizeof(details) - at, " | ra-rnti");
				for (unsigned k = 0; k < n_e && at < sizeof(details) - 8; k++)
					at += (size_t)snprintf(details + at, sizeof(details) - at, "%s%u", k ? "," : " ", ra[k]);
				for (unsigned k = 0; k < n_o && at < sizeof(details) - 8; k++)
					at += (size_t)snprintf(details + at, sizeof(details) - at, "%s%u", k ? "," : " ", ra_odd[k]);
			}
		}
		char width[24] = "-";
		if (c->nprb) snprintf(width, sizeof(width), "%g MHz", c->nprb == 6 ? 1.4 : c->nprb / 5.0);
		P("%6ld.%ld %4d  %3d  %-4s  %-7s %5s  %21.1f  %8.1f  %s\n", (long)(c->khz / 1000),
		  (long)(c->khz % 1000 / 100), band_of(c), c->pci, c->layout >= CS_TDD_NORMAL ? "TDD" : "FDD",
		  width, c->nprb ? (char[2]){(char)('0' + c->ports), 0} : "-", c->signal_db, c->snr_db, details);
	}
	P("\n");
	for (int i = 0; i < n; i++) { /* one JSON line per cell */
		const struct cell *x = base + i;
		char p[96] = "";
		size_t at = 0;
		for (int j = 0; x->sib1 && j < x->si.nplmn; j++)
			at += (size_t)snprintf(p + at, sizeof(p) - at, "%s\"%03d-%0*d\"", j ? "," : "", x->si.plmn[j].mcc,
					       x->si.plmn[j].mnc_digits, x->si.plmn[j].mnc);
		P("JSON {\"mhz\":%ld.%ld,\"band\":%d,\"pci\":%d,\"duplex\":\"%s\",\"cp\":\"%s\",\"signal_db\":%.1f,"
		  "\"snr_db\":%.1f", (long)(x->khz / 1000), (long)(x->khz % 1000 / 100), band_of(x),
		  x->pci, x->layout >= CS_TDD_NORMAL ? "TDD" : "FDD", x->layout % 2 ? "extended" : "normal",
		  x->signal_db, x->snr_db);
		if (x->nprb) P(",\"prb\":%d,\"ports\":%d,\"offset_hz\":%.0f,\"xtal_ppb\":%ld", x->nprb, x->ports, x->cfo_hz,
			       (long)x->ppb);
		if (x->sib1) P(",\"plmn\":[%s],\"tac\":%u,\"cell_id\":%u,\"barred\":%s", p, x->si.tac, x->si.cell_id,
			       x->si.barred ? "true" : "false");
		if (x->sib1 && scan_sib1_incomplete(x->n_sched)) P(",\"sib1_incomplete\":true");
		if (x->sib1) {
			const unsigned a = scan_sib1_anomalies(true, x->n_sched, (unsigned)x->si.nplmn, x->si.barred,
							       x->si.tac);
			if (a & SCAN_SIB1_ANOM_MULTI_PLMN) P(",\"sib1_multi_plmn\":true");
			if (a & SCAN_SIB1_ANOM_BARRED_SI) P(",\"sib1_barred_si\":true");
			if (a & SCAN_SIB1_ANOM_TAC) P(",\"sib1_tac_anomaly\":true");
			if ((x->si_overflow ? SCAN_SI_ANOM_WINDOW_OVERFLOW : SCAN_SI_ANOM_NONE) &
			    SCAN_SI_ANOM_WINDOW_OVERFLOW) P(",\"si_window_overlap\":true");
			if (scan_si_unseen(x->sib_schedule_mask, x->sib_seen_mask) != 0)
				P(",\"si_unseen\":true");
			const unsigned ida = scan_cell_identity_anomalies(x->khz, (unsigned)x->si.band, x->pci);
			if (ida & SCAN_ID_ANOM_BAND) P(",\"band_mismatch\":true");
			if (ida & SCAN_ID_ANOM_PCI) P(",\"pci_out_of_range\":true");
		}
		if (x->prach_index >= 0) {
			uint16_t ra[10], ra_odd[10];
			unsigned n_e = scan_rnti_ra_list((unsigned)x->prach_index, 0, ra, 10);
			unsigned n_o = scan_rnti_ra_list((unsigned)x->prach_index, 1, ra_odd, 10);
			if (n_e + n_o > 16) n_e = 16 - n_o;
			P(",\"ra_rnti\":[");
			for (unsigned k = 0; k < n_e; k++) P("%s%u", k ? "," : "", ra[k]);
			for (unsigned k = 0; k < n_o; k++) P("%s%u", (k || n_e) ? "," : "", ra_odd[k]);
			P("]");
		}
		if (x->lte_prio_set) P(",\"lte_prio\":%u", x->lte_prio);
		if (x->legacy_prio_set) P(",\"legacy_prio\":%u", x->legacy_prio);
		if (x->null_cipher) P(",\"null_cipher\":true");
		if (scan_redirect_downgrade(x->redirect_rat)) P(",\"redirect\":\"%s\"", scan_redirect_name(x->redirect_rat));
		if (x->imsi_verdict == SCAN_IMSI_HIGH) P(",\"imsi_request\":\"high\"");
		else if (x->imsi_verdict == SCAN_IMSI_INFO) P(",\"imsi_request\":\"info\"");
		if (x->lte_prio_set || x->legacy_prio_set) {
			P(",\"downgrade\":\"%s\"", scan_downgrade_name(scan_downgrade_verdict(
				x->lte_prio_set, x->lte_prio, x->legacy_prio_set, x->legacy_prio)));
			const unsigned ph = scan_priority_hints(x->lte_prio_set, x->lte_prio,
								 x->legacy_prio_set, x->legacy_prio);
			if (ph & SCAN_PRIO_HINT_LEGACY_ZERO) P(",\"legacy_prio_zero\":true");
			if (ph & SCAN_PRIO_HINT_LTE_ZERO) P(",\"lte_prio_zero\":true");
		}
		{
			const struct scan_signals sg = scan_cell_signals(x);
			const enum scan_cell_verdict cv = scan_detect(&sg);
			if (cv != SCAN_CELL_CLEAN) P(",\"verdict\":\"%s\"", scan_cell_verdict_name(cv));
		}
		P("}\n");
	}
	/* the scan summary: one detection-engine verdict per cell (scan_verdict.c, scan_detect), the count
	 * of each kind and the worst one — the pocket LED (verdict_led.c) shows the same picture without a
	 * console. */
	enum scan_cell_verdict cvs[SCAN_CELLS_MAX];
	int count[SCAN_CELL_VERDICTS] = {0};
	bool null_cipher = false;
	for (int i = 0; i < n && i < SCAN_CELLS_MAX; i++) {
		const struct scan_signals sg = scan_cell_signals(base + i);
		cvs[i] = scan_detect(&sg);
		count[cvs[i]]++;
		null_cipher = null_cipher || base[i].null_cipher;
	}
	const int nv = n < SCAN_CELLS_MAX ? n : SCAN_CELLS_MAX;
	const enum scan_cell_verdict worst = nv > 0 ? scan_detect_worst(cvs, nv) : SCAN_CELL_CLEAN;
	P("verdict: %d cells, clean %d, not read %d, hint %d, legacy only %d, downgrade %d, redirect %d, "
	  "identity asked %d, cipher stripped %d (worst: %s)\n", n, count[SCAN_CELL_CLEAN],
	  count[SCAN_CELL_NOT_READ], count[SCAN_CELL_HINT], count[SCAN_CELL_LEGACY_ONLY],
	  count[SCAN_CELL_DOWNGRADE], count[SCAN_CELL_REDIRECT], count[SCAN_CELL_IDENTITY_ASKED], count[SCAN_CELL_CIPHER_STRIPPED], scan_worst_name(cvs, nv));
	verdict_led_run(worst, n > 0, null_cipher ? VERDICT_HS_NULL_CIPHER : VERDICT_HS_NONE);
}

void scan_selftest(void)
{
	uint32_t *w = esp_sdr_rx_burst_words(); /* the capture bank: no 64 KB from the heap */
	static const float cfos[5] = {-45000, -12300, 0, 17400, 45000}, snrs[2] = {10, -3};
	uint32_t seed = 7;
	int bad = 0, cases = 0;
	int64_t search_us = 0, ident_us = 0;
	for (int s = 0; s < 2; s++) {
		for (int i = 0; i < 15; i++, cases++) {
			const int pci = (int)((seed = seed * 1664525U + 1013904223U) >> 8) % 504, sf = i % 2 ? 5 : 0;
			const int at = 2000 + (int)((seed = seed * 1664525U + 1013904223U) >> 8) % 13000;
			const float cfo = cfos[i % 5], noise = 150.0f / sqrtf(2.0f) * powf(10.0f, -snrs[s] / 20.0f);
			cs_synth_words(w, burst_n, at, pci, sf, cfo, 150.0f, noise, &seed);
			const int64_t t0 = esp_timer_get_time();
			struct pss_hit h;
			const int n0 = cs_decimate(w, burst_n, 0, g_x0);
			pss_search(g_x0, n0, CS_SHIFTS_WIDE, &h);
			const int64_t t1 = esp_timer_get_time();
			const int n1 = cs_decimate(w, burst_n, CS_DEC / 2, g_x1);
			struct cs_ident id;
			const int ok = cs_identify(g_x0, n0, g_x1, n1, h.cand[h.best], &id);
			search_us += t1 - t0;
			ident_us += esp_timer_get_time() - t1;
			const bool good = ok && id.pci == pci && id.sss.sf == sf && fabsf(id.pss.cfo_hz - cfo) < 1500.0f;
			bad += !good;
			if (!good)
				P("selftest: SNR %+.0f dB PCI %d sf %d offset %+.0f -> PCI %d sf %d offset %+.0f pss %.2f sss %.2f BAD\n",
				  snrs[s], pci, sf, cfo, id.pci, id.sss.sf, id.pss.cfo_hz, id.pss.metric, id.sss.metric);
		}
	}
	int off_bad = 0;
	int64_t point_us = 0;
	for (int i = 0; i < 8; i++) { /* a point of a block: the carrier up to 4.5 MHz off the LO */
		static const int8_t steps[8] = {-45, -30, -13, -1, 1, 17, 30, 45};
		cs_synth_words(w, burst_n, 6000, 60, 0, (float)steps[i] * 1e5f + 900.0f, 100.0f, 100.0f, &seed);
		struct pss_hit h;
		const int64_t t0 = esp_timer_get_time();
		pss_search(g_x0, cs_decimate_at(w, burst_n, steps[i], 0, g_x0), 1, &h);
		point_us += esp_timer_get_time() - t0;
		off_bad += !(h.best == 0 && h.cand[0][0].metric >= 0.4f && abs(h.cand[0][0].pos - 374) <= 1);
	}
	P("selftest: off the LO: 8 points, %d wrong; per point %lld us\n", off_bad, (long long)(point_us / 8));
	int phantoms = 0;
	for (int i = 0; i < 10; i++) {
		cs_synth_words(w, burst_n, 0, 0, 0, 0, 0, 80.0f, &seed);
		struct pss_hit h;
		struct cs_ident id;
		const int n0 = cs_decimate(w, burst_n, 0, g_x0), n1 = cs_decimate(w, burst_n, CS_DEC / 2, g_x1);
		pss_search(g_x0, n0, CS_SHIFTS_WIDE, &h);
		phantoms += cs_identify(g_x0, n0, g_x1, n1, h.cand[h.best], &id) != 0;
	}
	P("selftest: %d cells, %d wrong; noise only: %d phantoms of 10; per burst: search %lld ms, identify %lld ms\n",
	  cases, bad, phantoms, (long long)(search_us / cases / 1000), (long long)(ident_us / cases / 1000));
}
