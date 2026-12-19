/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The 10 MHz random access radio steps: system information, cell sync, PRACH occasion, preamble, RAR capture,
 * Msg3 encode. */
#include <errno.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include <esp_sdr/dl_decode.h>
#include <esp_sdr/esp_sdr.h>
#include <esp_sdr/esp_sdr_rx.h>
#include <esp_sdr/esp_sdr_tx.h>
#include <esp_sdr/msg3_real.h>

#include "lte_ue_priv.h"
#include "phy10_priv.h"
#include "s3_lte_nas.h"
#include "sdr_os.h"

static bool rach_fast_sync(struct lte_ue *ue, int64_t *frame_cycle, int *step)
{
	const int64_t ahead = (int64_t)sdr_cycles64() - (int64_t)ue->knock.base +
			      (dl_capture_lead_us + dl_capture_ahead_us) * cycles_per_us;
	const unsigned delta = ahead < 0 ? 1U : (unsigned)(ahead / cycles_per_subframe) + 1U;
	const uint64_t expected = ue->knock.base + (uint64_t)delta * cycles_per_subframe;
	struct esp_sdr_rx_burst burst;
	uint64_t observed;
	bool locked = false;
	if (esp_sdr_rx_capture_at(ESP_SDR_RATE_16MSPS, ESP_SDR_SAMPLES_MAX, &burst,
				  expected - dl_capture_lead_us * cycles_per_us, 3000, &observed) != 0) {
		return false;
	}
	const int nominal = rach_fft_start(expected, observed);
	const int start = esp_sdr_dl_refine_cp_status(burst.words, (int)burst.count, nominal,
						      ESP_SDR_DL_CP_WIDE_RADIUS, false, &locked);
	if (!locked) return false;
	*step = start - nominal;
	*frame_cycle = (int64_t)ue->knock.base + lround(*step * LTE_DL_CYCLES_PER_SAMPLE) -
		       (int64_t)ue->knock.base_subframe * cycles_per_subframe;
	return *step >= -fast_step_max && *step <= fast_step_max;
}

/* The last try's CFO, the reference a single MIB estimate is checked against (a wrong 2 kHz branch falls
 * outside the window). */
static float cfo_reference;
static bool cfo_referenced;
enum { prerach_cfo_window_hz = 300, prerach_anchor_age_ms = 1000 };
/* The cycle counter drifts by xtal_ppb x the anchor's age; the calibrated PRACH timing assumes an anchor this old,
 * so the PRACH moves its anchor to the same age. */
enum { prerach_calibrated_age_us = 275000 };

/* Cycles the anchor captured at `from` has drifted by at `to`, minus the calibrated anchor's drift. */
static int64_t prerach_drift(const struct lte_ue *ue, uint64_t from, uint64_t to)
{
	const int64_t span = (int64_t)(to - from) - (int64_t)prerach_calibrated_age_us * cycles_per_us;
	return (int64_t)llround((double)span * ue->config.xtal_ppb * 1e-9);
}

/* One sync: the SI read's anchor and CFO, when the CFO is within 300 Hz of the last 3-sync median. Not on a knock;
 * once per SI read. */
static bool rach_one_sync(struct lte_ue *ue, const struct rach_options *options, bool track)
{
	struct s3_lte_prerach *p = &s3_lte_prerach;
	const bool anchor = p->anchor;
	p->anchor = false;
	/* An abort retry always takes the full 3-sync path. */
	if (ue->abort_run.retries) return false;
	if (!anchor || ue->knock.trying || !options->frame_start) return false;
	if ((sdr_cycles64() - p->mib_cap) / cycles_per_subframe > prerach_anchor_age_ms) return false;
	if (!track) return true;
	return !cfo_referenced || fabsf(p->mib_cfo - cfo_reference) <= prerach_cfo_window_hz;
}

int rach_find_occasion(struct lte_ue *ue, struct rach_options *options, uint64_t *prach_cycle)
{
	int ret = rach_tune(ue, "DL", cell_dl_mhz);
	if (ret != 0) return ret;

	int64_t frame_cycle = 0;
	int step = 0;
	ue->knock.fast = ue->knock.fast && ue->knock.trying && rach_fast_sync(ue, &frame_cycle, &step);
	bool track = !ue->knock.fast;
	const bool one = rach_one_sync(ue, options, track);
	float estimates[3];
	/* A knock with a CFO reference takes one sync instead of three (saves ~0.4 s). */
	const bool knock1 = track && ue->knock.trying && cfo_referenced;
	unsigned count = 0, required = ue->knock.fast || one ? 0U : knock1 ? 1U : track ? ARRAY_SIZE(estimates) : 1U;
	int subframe = -1, start = 0;
	uint64_t synced_cycle = 0;
	for (unsigned attempt = 0; attempt < (ue->knock.fast || one ? 0U : 8U); attempt++) {
		struct esp_sdr_rx_burst burst;
		uint64_t observed;
		ret = esp_sdr_rx_capture_at(ESP_SDR_RATE_16MSPS, ESP_SDR_SAMPLES_MAX, &burst, 0, 0, &observed);
		if (ret != 0) return ret;
		int sf, sample;
		float confidence;
		if (esp_sdr_dl_sync(burst.words, burst.count, &sample, &sf, &confidence, NULL) != 0) continue;
		float cfo = esp_sdr_dl_get_cfo();
		if (sf < 0 || sf > 9 || confidence < 0.80f || fabsf(cfo) > (float)S3_LTE_SYNC_CFO_MAX_HZ) continue;
		if (knock1 && fabsf(cfo - cfo_reference) > prerach_cfo_window_hz) continue;
		start = sample;
		subframe = sf;
		synced_cycle = observed;
		estimates[count++] = cfo;
		if (count == required) break;
	}
	if (count != required) {
		lte_print(ue, "rar_catch: DL sync or CFO tracking incomplete (%u/%u)", count, required);
		return -ENOMSG;
	}
	float median = s3_lte_prerach.mib_cfo;
	if (knock1) {
		median = estimates[0];
	} else if (track && !one) {
		/* Three independent CRS estimates reject an occasional wrong 2 kHz branch. */
		float low = MIN(estimates[0], MIN(estimates[1], estimates[2]));
		float high = MAX(estimates[0], MAX(estimates[1], estimates[2]));
		median = estimates[0] + estimates[1] + estimates[2] - low - high;
	}
	if (track) {
		cfo_reference = median;
		cfo_referenced = true;
		/* The PLL takes whole kHz: the downlink CFO includes the DL LO's rest, the uplink LOs have their own (as
		 * lte20_ul_cfo_hz); without them the uplink would move by up to ~800 Hz with the crystal setting. */
		const float crystal = (median + (float)esp_sdr_lo_residual_at_hz(cell_dl_mhz)) * cell_ul_mhz / cell_dl_mhz;
		esp_sdr_dl_set_cfo(median);
		options->prach_cfo_hz = lroundf(crystal - (float)esp_sdr_lo_residual_at_hz(cell_prach_lo_mhz)) +
					cell_prach_tx_bias_hz;
		options->msg3_cfo_hz = lroundf(crystal - (float)esp_sdr_lo_residual_at_hz(cell_ul_mhz)) + cell_pusch_tx_bias_hz;
	}
	lte_print(ue, "lte: sync CFO=%d Hz", (int)esp_sdr_dl_get_cfo());
	if (one) {
		frame_cycle = (int64_t)options->frame_start;	/* the MIB sync's anchor */
	} else if (!ue->knock.fast) {
		frame_cycle = (int64_t)synced_cycle + (int64_t)(start * LTE_DL_CYCLES_PER_SAMPLE) -
			      subframe * cycles_per_subframe;
	}
	unsigned sfn = 0;
	if (!options->frame_start && prach_even_frames(options->common.prach_index)) {
		lte_print(ue, "rach: PRACH configuration %u needs the frame number", options->common.prach_index);
		return -EPROTO;
	}
	if (options->frame_start) {
		long elapsed = lround((frame_cycle - (int64_t)options->frame_start) /
				      (10.0 * cycles_per_subframe));
		sfn = (options->sfn + elapsed) & 1023U;
	}
	uint64_t now = sdr_cycles64();
	/* A knock takes the same lead as the first access (30 ms). */
	const unsigned prep_ms = 30U;
	uint32_t preparation = prep_ms * cycles_per_subframe;
	unsigned first = (now + preparation - frame_cycle + cycles_per_subframe - 1) / cycles_per_subframe;
	for (unsigned slot = first; slot < first + 20; slot++) {
		unsigned sf = slot % 10;
		if (!esp_sdr_prach_format0_opportunity(options->common.prach_index, sfn + slot / 10, sf)) continue;
		options->prach_subframe = sf;
		*prach_cycle = frame_cycle + slot * (uint64_t)cycles_per_subframe;
		if (one) {
			*prach_cycle += prerach_drift(ue, s3_lte_prerach.mib_cap, *prach_cycle);
		} else if (!ue->knock.trying) {
			/* The 3-sync fallback: its timing too at the calibrated age. */
			*prach_cycle += prerach_drift(ue, synced_cycle, *prach_cycle);
		}
		return 0;
	}
	return -ENOTSUP;
}

int rach_send_preamble(struct lte_ue *ue, const struct rach_options *options,
			      const struct lte_prach_fixture *preamble,
			      uint32_t target)
{
	int ret;

	/* PLL near the PRACH allocation; the opposite digital shift keeps the on-air allocation. */
	const uint32_t lo_mhz = cell_prach_lo_mhz;
	/* Translate the fixture to the PRACH frequency offset advertised in SIB2. */
	float shift_hz = options->prach_cfo_hz + (options->prach_rb - cell_prach_fixture_rb) * lte_rb_hz;
	shift_hz += (cell_ul_mhz - cell_prach_lo_mhz) * 1e6f;
	/* The hole at each bank seam in samples (14 on air with ESP_SDR_SEAM_CYCLES). */
	static const size_t bank_gap_samples[2] = {14, 14};
	size_t counts[3];
	ret = esp_sdr_tx_loop_begin_on(ESP_SDR_RATE_40MSPS, lo_mhz);
	if (ret != 0) {
		return ret;
	}
	ret = lte_stage_waveform(preamble->chunks, preamble->lengths, shift_hz,
				     bank_gap_samples, counts);
	if (ret == 0) {
		target += (uint32_t)(rach_prach_offset_us * cycles_per_us);
		ret = esp_sdr_tx_fire_frame(counts, target);
	}
	uint32_t settle = esp_sdr_retune_settle_us();
	esp_sdr_fastlock_set_settle(MIN(settle, 125U));
	int switched = esp_sdr_tx_loop_end_on((uint32_t)cell_dl_mhz);
	esp_sdr_fastlock_set_settle(settle);
	if (ret == 0) ret = switched;
	if (ret == 0) lte_note(ue, LTE_NOTE_PRACH);
	if (ret != 0) {
		lte_error(ue, "rar_catch: PRACH TX %d", ret);
	}
	return ret;
}

int rach_capture_response(struct lte_ue *ue, const struct rach_options *options,
				 uint64_t prach_cycle, unsigned subframe, bool shorten,
				 struct rar_capture *capture)
{
	/* Allow for the trigger latency and place the FFT within the cyclic prefix. */
	uint64_t rar_cycle = prach_cycle + (subframe - options->prach_subframe) * cycles_per_subframe;
	uint64_t at = rar_cycle - (rach_capture_lead_us + 100) * cycles_per_us;
	uint64_t before = sdr_cycles64();
	/* A late PLL turnaround can eat part of the lead: keep the capture if the trigger still reaches symbol 0. */
	if (before + 20U * cycles_per_us >= rar_cycle) return -ETIME;
	if (before > at) at = before;
	uint64_t observed;
	size_t count = ESP_SDR_SAMPLES_MAX;
	if (shorten) {
		/* The first six OFDM symbols cover control and the RAR's RV0 prefix on this cell. */
		count = MIN(count, 16U * (rach_capture_lead_us + 100U + 440U));
	}

	int ret = esp_sdr_rx_capture_at(ESP_SDR_RATE_16MSPS, count, &capture->burst,
					at, 6000U, &observed);
	if (ret != 0) {
		return ret;
	}
	capture->start = rach_fft_start(rar_cycle, observed);
	capture->cycle = rar_cycle;
	capture->subframe = subframe % 10U;
	return 0;
}

int rach_encode_request(const struct esp_sdr_rar *rar, const struct rach_options *options,
			       uint32_t rb, uint32_t length, uint32_t mcs, uint32_t slot, uint32_t rv)
{
	const struct esp_sdr_pusch_allocation grant = {
		.rnti = rar->temp_crnti, .rb_start = rb, .rb_count = length, .mcs = mcs,
		.slot = slot, .pci = ESP_SDR_DL_PCI, .bandwidth_prbs = 50, .rv = rv,
	};
	return msg3_real_encode_request(&grant, options->ccch);
}

int rach_apply_system_info(struct lte_ue *ue, struct rach_options *options)
{
	struct s3_lte_system_info info;
	int ret = rach_tune(ue, "DL", cell_dl_mhz);
	if (ret == 0) ret = s3_lte_read_system_info(ue, &info);
	if (ret != 0) return ret;
	if (info.lte_priority_set || info.legacy_priority_set) {
		lte_print(ue, "sib: priorities lte %u legacy %u",
			  info.lte_priority_set ? info.lte_priority : 0u,
			  info.legacy_priority_set ? info.legacy_priority : 0u);
	}
	/* Serving network id for K_ASME: the first (selected) PLMN of SIB1. */
	if (info.sib1.mcc >= 0) {
		(void)s3_softsim_set_serving_plmn((unsigned)info.sib1.mcc, (unsigned)info.sib1.mnc,
						  (unsigned)info.sib1.mnc_digits);
	}
	const struct esp_sdr_sib2_rach *cfg = &info.rach;
	/* Any root sequence and unrestricted zone; PRACH configurations 0-15 (format 0). */
	if (cfg->prach_index > 15 || cfg->high_speed || cfg->extended_ul_cp || cfg->prach_rb > 44 ||
	    cfg->pusch_ref_nondefault || rach_msg3_retry >= cfg->max_msg3_tx) {
		lte_print(ue, "rach: SIB2 not supported: PRACH config %u (0-15 only), high speed %u, extended UL CP %u, "
			  "PRACH RB %u, PUSCH reference %u, group A %u, Msg3 tries %u",
			  cfg->prach_index, cfg->high_speed, cfg->extended_ul_cp, cfg->prach_rb,
			  cfg->pusch_ref_nondefault, cfg->group_a_preambles, cfg->max_msg3_tx);
		return -ENOTSUP;
	}
	if (options->prach_rb >= 0 && options->prach_rb != cfg->prach_rb) {
		lte_print(ue, "rach_msg3: requested PRACH RB %ld differs from broadcast RB %u",
			    options->prach_rb, cfg->prach_rb);
		return -EINVAL;
	}
	options->rapid = MIN(options->rapid, (long)cfg->group_a_preambles - 1);
	ret = phy10_prach_prepare(ue, cfg->root, cfg->zcz, (unsigned)options->rapid);
	if (ret != 0) return ret;
	options->common = *cfg;
	options->prach_rb = cfg->prach_rb;
	options->frame_start = info.frame_start;
	options->sfn = info.sfn;
	s3_lte_prerach.anchor = true;
	s3_lte_prerach.mib_cap = info.sync_cycle;
	s3_lte_prerach.mib_cfo = info.cfo;
	return 0;
}
