/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The radio below the phone's link loop (lte_ue_20.c), here on the 20 MHz receiver (lte20): the cell's clock, a look into
 * a subframe (its DCIs and PHICH for us), a block, the place of a PUSCH and of the SR, the sends, a new sync. The loop
 * names no receiver; another receiver gives these names in a header of its own. Included once, by the loop. */
#ifndef LTE_UE_RADIO_H_
#define LTE_UE_RADIO_H_

#include "lte20.h"

#define radio_request lte20_request   /* what a look searches (struct) */
#define radio_control lte20_control   /* what it found */
#define radio_ul_grant lte20_ul_grant
#define radio_dl_grant lte20_dl_grant
#define radio_lo_rest lte20_lo_rest   /* what the oscillators' steps leave of each frequency */
#define RADIO_WANT_DL LTE20_WANT_DL
#define RADIO_WANT_UL LTE20_WANT_UL
#define RADIO_WANT_PHICH LTE20_WANT_PHICH
#define RADIO_WANT_FAST LTE20_WANT_FAST
#define RADIO_PCI LTE20_PCI
#define radio_pmi_seen lte20_pmi_seen
#define radio_pmi_sent lte20_pmi_sent

enum {
	radio_grant_words = LTE20_CTRL2_SAMPLES, /* a capture for a look at our grant and the PHICH */
	radio_control_words = LTE20_CTRL_SAMPLES, /* for a whole control region */
	radio_block_words = LTE20_SF_CAPTURE,     /* for a subframe with its block */
	radio_nprb = LTE20_NPRB,
	radio_render_prb = LTE20_RENDER_PRB,       /* the width the PUSCH is rendered on */
	radio_render_offset = LTE20_RENDER_OFFSET, /* and where that grid starts in the cell's */
};

/* The cell's clock (lte20_rx_sync fills it). */
static struct lte20_cell cell;

/* The first subframe of the given period and phase that starts at least lead_us from now; a subframe's start on this
 * CPU's cycle counter; the frame number of subframe 0; the last subframe the clock was steered in. */
static inline uint32_t radio_next(unsigned period, unsigned phase, uint32_t lead_us) { return lte20_rx_next(&cell, period, phase, lead_us); }
static inline uint64_t radio_cycle(uint32_t sf) { return lte20_rx_cycle(&cell, sf); }
static inline unsigned radio_sfn0(void) { return cell.sfn0; }
static inline uint32_t radio_steered(void) { return cell.steered_sf; }
/* The uplink's CFO from the downlink one, which every look keeps tracking. */
static inline float radio_ul_cfo(const struct radio_lo_rest *rest) { return lte20_ul_cfo_hz(cell.cfo_hz, rest->dl_hz, rest->ul_hz); }

/* Capture `words` of subframe sf and read its control region for req. 0 with *c filled, or -errno. */
static inline int radio_look(uint32_t sf, unsigned words, const struct radio_request *req, struct esp_sdr_rx_span *span, int *start,
			     struct radio_control *c)
{
	const int ret = lte20_rx_capture(&cell, sf, words, span, start);

	return ret == 0 ? lte20_control(span, *start, sf % 10U, req, c) : ret;
}

/* The block of grant g from a look of radio_block_words: its length, or -errno. */
static inline int radio_block(const struct esp_sdr_rx_span *span, int start, uint32_t sf, const struct radio_control *c,
			      const struct radio_dl_grant *g, uint8_t *out, size_t cap)
{
	return lte20_pdsch(span, start, sf % 10U, c, g, out, cap);
}

/* Where to render a PUSCH of nprb at rb_start of the cell, and the shift after staging. */
static inline int radio_pusch_map(unsigned rb_start, unsigned nprb, unsigned *render, int *shift) { return lte20_pusch_map(rb_start, nprb, render, shift); }
static inline int radio_fire_pusch(uint32_t target) { return lte_fire_pusch(target, LTE20_UL_MHZ, LTE20_DL_MHZ); }

/* The scheduling request of subframe sf into the transmit banks; its send. */
static inline int radio_sr_stage(uint16_t resource, uint32_t sf, float cfo_hz, size_t counts[3]) { return lte20_pucch_stage(resource, sf % 10U, false, cfo_hz, counts); }
static inline int radio_fire_sr(const size_t counts[3], uint32_t target) { return lte_fire_pucch(counts, target, LTE20_UL_MHZ, LTE20_DL_MHZ, true); }

/* A new sync within a link: the steering takes small steps only and does not come back from a large error. The subframe
 * numbers go on. 0 and the samples the clock was off, or the sync's error with nothing changed. */
static inline int radio_resync(int *off)
{
	struct lte20_cell now;
	const int ret = lte20_rx_sync(&now);

	if (ret != 0) return ret;
	const uint32_t frames = (cell.ref_sf + (uint32_t)((now.ref_cycle - cell.ref_cycle) / LTE20_SF_CYCLES) + 5U) / 10U;

	now.ref_sf = 10U * frames;
	now.sfn0 = (uint16_t)((now.sfn0 - frames) % 1024U);
	*off = (int)((int64_t)(now.ref_cycle - lte20_rx_cycle(&cell, now.ref_sf)) / (int64_t)LTE20_CYCLES_PER_SAMPLE);
	now.steered_sf = cell.steered_sf;
	memcpy(now.cal, cell.cal, sizeof(now.cal));
	memcpy(now.cal_known, cell.cal_known, sizeof(now.cal_known));
	cell = now;
	return 0;
}

#endif /* LTE_UE_RADIO_H_ */
