// SPDX-License-Identifier: AGPL-3.0-or-later
/* phy10 receive side: capture timing, tune, Msg4 capture, UL control capture and its DCI 0 / PHICH decode; the
 * PRACH preamble is phy10_prach.c's. */
#include <math.h>
#include <string.h>

#include "lte_ue_priv.h"

/* Receive trigger bias in cycles: 7.5 us trigger latency + 1.25 us into the CP; 15.6 cycles = one sample. */
enum { rx_bias_cycles = 2100 };

int rach_fft_start(uint64_t expected, uint64_t observed)
{
	return (int)lround(((int64_t)(expected - observed) - rx_bias_cycles) / LTE_DL_CYCLES_PER_SAMPLE);
}

int rach_tune(struct lte_ue *ue, const char *phase, uint32_t mhz)
{
	int ret = esp_sdr_set_freq(mhz);

	if (ret == -ERANGE) {
		return 0;
	}
	if (ret != 0) {
		lte_error(ue, "rar_catch: %s tune %d", phase, ret);
	}
	return ret;
}

void rach_sleep_to(uint64_t at)
{
	const int64_t wait_us = (int64_t)(at - sdr_cycles64()) / cycles_per_us;
	if (wait_us > 5000) sdr_sleep_us((int32_t)(wait_us - 3500));
}

int rach_receive_msg4(const struct rar_capture *rar, unsigned delta, size_t words,
			     struct rar_capture *candidate)
{
	candidate->cycle = rar->cycle + delta * cycles_per_subframe;
	candidate->subframe = (rar->subframe + delta) % 10U;
	uint64_t when = candidate->cycle - msg4_capture_lead_us * cycles_per_us;
	uint64_t observed;
	if (sdr_cycles64() >= when) return -ETIME;
	rach_sleep_to(when);
	int ret = esp_sdr_rx_capture_at(ESP_SDR_RATE_16MSPS, words, &candidate->burst,
					when, 6000, &observed);
	if (ret == 0) candidate->start = rach_fft_start(candidate->cycle, observed);
	return ret;
}

int rach_capture_at(uint64_t expected, unsigned lead_us, size_t words, uint32_t max_us, struct esp_sdr_rx_burst *burst, int *start)
{
	const uint64_t at = expected - lead_us * cycles_per_us;
	uint64_t observed;
	if (sdr_cycles64() >= at) return -ETIME;
	const int ret = esp_sdr_rx_capture_at(ESP_SDR_RATE_16MSPS, words, burst, at, max_us, &observed);
	if (ret == 0) *start = rach_fft_start(expected, observed);
	return ret;
}

/* exact_only: skip the soft candidates (their deadline has passed; nearly all grants decode exact). */
bool rach_read_ul_grant_until(struct lte_ue *ue, const struct esp_sdr_rar *rar, unsigned msg4_subframe,
				     const struct ul_grant_capture *capture, struct ul_grant_decode *result,
				     bool exact_only)
{
	uint32_t started = sdr_cycles32();
	result->subframe = (msg4_subframe + capture->delta) % 10U;
	/* The refined start stays within -65..+57 samples: search +-24 around the last drift, then +-128. */
	result->start = esp_sdr_dl_refine_cp_tracked(capture->words, capture->count, capture->start,
						     &ue->ul_grant_cp_drift);
	result->status = esp_sdr_ul_grant_from_capture_until(capture->words, capture->count, result->start,
							    result->subframe, rar->temp_crnti, &result->grant,
							    exact_only ? started | 1U : 0U);
	if (result->status != 1) ue->ul_grant_cp_drift = 0;
	return result->status == 1;
}

bool rach_capture_ul_at(uint64_t msg4_cycle, unsigned delta, bool short_capture,
			       struct ul_grant_capture *capture)
{
	uint64_t expected = msg4_cycle + (uint64_t)delta * cycles_per_subframe;	/* hold links pass 17.9 s */
	uint64_t at = rach_ul_capture_at(expected, short_capture);
	unsigned words = short_capture ? ul_grant_short_words : ul_grant_words;
	if (sdr_cycles64() >= at) return false;
	rach_sleep_to(at);
	struct esp_sdr_rx_burst burst;
	int start;
	if (rach_capture_at(expected, short_capture ? ul_grant_short_lead_us : ul_grant_lead_us, words, 10000, &burst, &start) != 0 ||
	    burst.count != words) return false;

	*capture = (struct ul_grant_capture){
		.words = burst.words, .count = words, .delta = delta, .start = start,
	};
	return true;
}

/* The PHICH in a grant capture for the PUSCH at rb four subframes earlier; fills decoded's start and subframe.
 * Returns 1 NACK, 2 ACK, 3 unreadable. Not inlined: keeps the grant loop's frame small. */
SDR_NOINLINE unsigned rach_read_nar_phich(struct lte_ue *ue, const struct rach_setup_uplink *setup,
					       const struct ul_grant_capture *capture, unsigned rb,
					       unsigned dmrs, struct ul_grant_decode *decoded)
{
	decoded->subframe = (setup->msg4_subframe + capture->delta) % 10U;
	decoded->start = esp_sdr_dl_refine_cp_tracked(capture->words, capture->count, capture->start,
						      &ue->ul_grant_cp_drift);
	int phich_rb = setup_phich_rb(rb, dmrs);
	int ack = phich_rb < 0 ? -ENOTSUP :
		esp_sdr_phich_ack(capture->words, capture->count, decoded->start, decoded->subframe,
				  (unsigned)phich_rb, NULL);
	return ack == 0 ? 1U : ack == 1 ? 2U : 3U;
}
