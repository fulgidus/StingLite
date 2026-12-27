/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Random access: PRACH, RAR, Msg3 and its HARQ, Msg4, PUCCH ACK, SR, the attempt and run loop. */
#include <math.h>
#include <string.h>

#include "lte_ue_priv.h"

extern struct rach_session session;

int cycles_per_subframe = 1000 * cycles_per_us;

/* PRACH timing for preamble format 0, configurations 0-15 (FDD), from the subframe the preamble goes out in. */

/* The first of a try's two RAR captures, in subframes after the preamble's: the radio holds two subframes, the
 * response window (36.321 5.1.4) is 3 to 2 + window. known: where the last RAR came (0 none yet), misses: tries
 * since. The known place, else 4 and 5, where most eNodeBs answer, by turns with the next pair of the rest that is
 * not all MBSFN (bit n of mbsfn: subframe n). */
static unsigned prach_rar_first(unsigned prach_subframe, unsigned window, unsigned mbsfn, unsigned known, unsigned misses)
{
	if (known && misses < 4U) return known > 5U ? known - 1U : 4U;
	if (misses % 2U == 0 || window < 4U) return 4U;
	const unsigned pairs = (window - 2U) / 2U;
	unsigned turn = misses / 2U, first;
	do {
		first = 6U + 2U * (turn % pairs);
	} while ((mbsfn >> (prach_subframe + first) % 10U & mbsfn >> (prach_subframe + first + 1U) % 10U & 1U) &&
		 ++turn < misses / 2U + pairs);
	return first;
}

/* RA-RNTI = 1 + t_id + 10 f_id (36.321 5.1.4): t_id the subframe, f_id 0 in FDD. */
static unsigned prach_ra_rnti(unsigned prach_subframe)
{
	return 1U + prach_subframe;
}

/* The slot of Msg3's HARQ retry `retry` (8 subframes apart) when the RAR comes `rar` subframes after the preamble
 * with no delay (Msg3 6 subframes after it): the slot whose DMRS is made ahead. */
static unsigned prach_msg3_slot(unsigned prach_subframe, unsigned rar, unsigned retry)
{
	return 2U * ((prach_subframe + rar + 6U + 8U * retry) % 10U);
}

/* An SR (PUCCH format 1) at its resource's next occasion past the render lead: the Reconfiguration's (ded), else
 * Msg4's, which takes every other occasion of a 5 ms period. Returns its ms after Msg4 or an error. */
int rach_request_sr(struct lte_ue *ue, const struct rach_setup_uplink *setup, const struct s3_lte_ded *ded)
{
	const unsigned resource = ded ? ded->sr_resource : setup->sr.resource, index = ded ? ded->sr_index : setup->sr.index;
	if (!ded && !setup->sr.sr_present) return -ENOMSG;
	unsigned offset, period = lte_sr_period(index, &offset);
	if (!period || (!ded && index > 14U)) {
		lte_print(ue, "rach_msg3: SR config index %u needs a different timing pattern", index);
		lte_note(ue, LTE_NOTE_SETUP_UNSUPPORTED);
		return -ENOTSUP;
	}
	if (!ded) period = 10U;
	unsigned delta = (offset + period - (10U * setup->msg4_sfn + setup->msg4_subframe) % period) % period;
	uint64_t target = setup->msg4_cycle + (uint64_t)delta * cycles_per_subframe +
			  (int64_t)rach_uplink_offset_cycles(setup->rar->timing_advance);
	delta += period * s3_lte_sr_skip(&target, sdr_cycles64(), 9U * cycles_per_subframe, period * cycles_per_subframe);
	const int ret = rach_send_pucch(setup->options, resource, (setup->msg4_subframe + delta) % 10U, false, (uint32_t)target);
	if (ret != 0) lte_print(ue, "rach_msg3: SR resource=%u index=%u after_msg4=%u result=%d", resource, index, delta, ret);
	return ret == 0 ? (int)delta : ret;
}

static bool rach_handle_msg4(struct lte_ue *ue, const struct rar_capture *candidate,
			     const struct esp_sdr_rar *rar, const struct rach_options *options)
{
	const struct esp_sdr_rx_burst *burst = &candidate->burst;
	const unsigned subframe = candidate->subframe;
	const int start = esp_sdr_dl_refine_cp(burst->words, (int)burst->count, candidate->start);
	uint8_t pdu[ESP_SDR_MSG4_CODEBLOCK_BYTES];
	int grant_cce;
	const int length = esp_sdr_msg4_from_capture(burst->words, (int)burst->count, start, subframe, rar->temp_crnti,
						     pdu, sizeof(pdu), &grant_cce);
	if (grant_cce >= 0) ue->msg4_at = (uint8_t)(subframe + 1U);
	if (length <= 0 || esp_sdr_msg4_matches_request(pdu, length, options->ccch) != 1) return false;
	struct esp_sdr_rar updated = *rar;
	struct rach_setup_uplink setup = {
		.options = options, .rar = &updated, .msg4_cycle = candidate->cycle, .msg4_subframe = subframe,
	};
	const int config = esp_sdr_msg4_setup_request(pdu, length, options->ccch, &setup.sr);
	if (setup.sr.ta_present) {
		updated.timing_advance = CLAMP((int)rar->timing_advance + setup.sr.ta_command - 31, 0, 1282);
	}
	/* No repeat ACKs after a late one: they would delay the SetupComplete seed search. */
	const int ack = rach_send_pucch(options, options->common.n1pucch + (unsigned)grant_cce, (subframe + 4U) % 10U, true,
					(uint32_t)candidate->cycle + 4U * cycles_per_subframe +
						(uint32_t)rach_uplink_offset_cycles(rar->timing_advance));
	rach_probe_staged_setup(ue, &setup, config, ack);
	return true;
}

/* Msg4 repeats every 8 subframes: when both captures of the aimed pair come too late, aim 8 later
 * (msg4_aim_pairs in all); an empty decoded pair ends the aim. */
static bool rach_capture_msg4_candidate(struct lte_ue *ue, const struct rar_capture *capture,
				       uint32_t delta, const struct esp_sdr_rar *rar,
				       const struct rach_options *options)
{
	struct rar_capture first, second;
	bool caught = false;
	for (unsigned try = 0; try < msg4_aim_pairs; try++) {
		const unsigned at = delta + 8U * try;
		int ret = rach_receive_msg4(capture, at, 12000, &first);
		if (ret == 0) {
			size_t capacity;
			uint32_t *saved = esp_sdr_tx_loop_buf(2, &capacity);
			if (saved && capacity >= first.burst.count) {
				memcpy(saved, first.burst.words, first.burst.count * sizeof(*saved));
				first.burst.words = saved;
				int next = rach_receive_msg4(capture, at + 1, ESP_SDR_SAMPLES_MAX, &second);
				caught = rach_handle_msg4(ue, &first, rar, options) ||
					 (next == 0 && rach_handle_msg4(ue, &second, rar, options));
				break;
			}
		}
		if (ret != 0) {
			ret = rach_receive_msg4(capture, at + 1, ESP_SDR_SAMPLES_MAX, &first);
		}
		if (ret == 0) {
			caught = rach_handle_msg4(ue, &first, rar, options);
			break;
		}
	}
	return caught;
}

/* The rest of the contention window, one subframe at a time. A late eNodeB repeats Msg4 every frame: where it was last
 * met, else each subframe that can carry it once, then again. */
static void rach_scan_msg4(struct lte_ue *ue, const struct rar_capture *rar_capture,
			   unsigned first, unsigned end, const struct esp_sdr_rar *rar,
			   const struct rach_options *options)
{
	unsigned seen = options->common.mbsfn;
	const unsigned known = ue->msg4_at;
	ue->msg4_at = 0;
	for (unsigned delta = first; delta <= end; delta++) {
		struct rar_capture candidate;
		const unsigned sf = ((unsigned)rar_capture->subframe + delta) % 10U;
		if (rach_late(ue) && (known ? sf + 1U != known : seen >> sf & 1U)) continue;
		if (rach_receive_msg4(rar_capture, delta, ESP_SDR_SAMPLES_MAX, &candidate) != 0) continue;
		seen |= 1U << sf;
		if (seen == 0x3ffU) seen = options->common.mbsfn;
		if (rach_handle_msg4(ue, &candidate, rar, options)) return;
	}
}

static void rach_observe_tx_feedback(struct lte_ue *ue, const struct rar_capture *capture,
				     uint32_t tx_delta_sf, uint32_t rb, const struct esp_sdr_rar *rar,
				     const struct rach_options *options)
{
	uint32_t delta_sf = tx_delta_sf + 4;
	struct rar_capture feedback = {
		.cycle = capture->cycle + delta_sf * cycles_per_subframe,
		.subframe = (capture->subframe + delta_sf) % 10,
	};
	/* First Msg4 copy at RAR + 26..28: the three subframes are captured back to back before any decode (2-8 ms).
	 * The first two are short (12000 samples, symbols 0-5) kept in banks 1 and 2, the third in the capture bank. */
	if (rach_capture_at(feedback.cycle, msg4_capture_lead_us, 12000, 6000, &feedback.burst, &feedback.start) != 0) return;
	struct rar_capture look[3] = {feedback};
	unsigned looks = 1;
	while (looks < 3) {
		size_t capacity;
		uint32_t *saved = esp_sdr_tx_loop_buf((int)looks, &capacity);
		struct esp_sdr_rx_burst *last = &look[looks - 1].burst;
		if (!saved || capacity < last->count) break;
		memcpy(saved, last->words, last->count * sizeof(*saved));
		last->words = saved;
		if (rach_receive_msg4(capture, delta_sf + looks, looks == 2 ? ESP_SDR_SAMPLES_MAX : 12000,
				      &look[looks]) != 0) break;
		looks++;
	}
	feedback = look[0];
	int start = esp_sdr_dl_refine_cp(feedback.burst.words, feedback.burst.count, feedback.start);
	int ack = esp_sdr_phich_ack(feedback.burst.words, feedback.burst.count, start, feedback.subframe, rb, NULL);
	for (unsigned i = 0; i < looks; i++) {
		if (rach_handle_msg4(ue, &look[i], rar, options)) return;
	}
	if (ack == 1 && rach_capture_msg4_candidate(ue, capture, delta_sf + rach_msg4_after_phich, rar, options)) return;
	rach_scan_msg4(ue, capture, delta_sf + 1U, tx_delta_sf + options->common.contention_timer, rar, options);
}

/* Msg3 on its HARQ retransmission rach_msg3_retry (8 subframes apart, RV 0, 2, 3, 1): the first is too soon to encode. */
static int rach_send_msg3(struct lte_ue *ue, const struct esp_sdr_rar *rar, const struct rar_capture *capture,
			  const struct rach_options *options)
{
	const unsigned grant = rar->ul_grant;
	uint32_t rb, length;
	if ((grant & (BIT(19) | BIT(0))) != 0 || rar->temp_crnti < 0x000bU || rar->temp_crnti > 0xfff3U ||
	    rar->timing_advance > 1282U || riv_to_rb((grant >> 9) & 0x3ffU, 50, &rb, &length) != 0) {
		lte_print(ue, "rach_msg3: unsupported RAR uplink grant");
		return -ENOTSUP;
	}
	_Static_assert(rach_msg3_retry == 2, "RV");
	const uint32_t tx_delta_sf = 6U + ((grant >> 1) & 1U) + 8U * rach_msg3_retry;
	const struct esp_sdr_pusch_allocation allocation = {
		.rnti = rar->temp_crnti, .rb_start = rb, .rb_count = length, .mcs = (grant >> 5) & 15U,
		.slot = 2U * ((capture->subframe + tx_delta_sf) % 10U), .pci = (uint16_t)esp_sdr_dl_get_pci(),
		.bandwidth_prbs = 50, .rv = 3,
	};
	int ret = msg3_real_encode_request(&allocation, options->ccch);
	if (ret == 0) ret = msg3_real_stage_begin((float)options->msg3_cfo_hz);
	if (ret != 0) return ret;
	ret = msg3_real_stage_finish();

	const uint32_t target = (uint32_t)capture->cycle + tx_delta_sf * cycles_per_subframe +
				(uint32_t)rach_uplink_offset_cycles(rar->timing_advance);
	if (ret == 0 && (int32_t)(target - sdr_cycles32()) <= 0) ret = -ETIME;
	if (ret == 0) {
		uint32_t setup = target - (uint32_t)rach_msg3_tx_lead_us * cycles_per_us;
		while ((int32_t)(setup - sdr_cycles32()) > 0) {
		}
		ret = lte_fire_pusch(target, cell_ul_mhz, cell_dl_mhz);
	}
	if (ret == 0 && ue->knock.trying) {
		ue->knock.fired = true;
		ue->knock.msg3 = target;
	} else if (ret == 0) {
		lte_note(ue, LTE_NOTE_MSG3);
		rach_observe_tx_feedback(ue, capture, tx_delta_sf, rb, rar, options);
	}
	return ret;
}

static int rach_decode_and_send(struct lte_ue *ue, const struct rach_options *options,
				const struct rar_capture *capture, struct rach_response *response)
{
	uint8_t pdu[ESP_SDR_RAR_CODEBLOCK_BYTES];
	response->matched = false;

	int ret = esp_sdr_rar_from_ra_capture(capture->burst.words, capture->burst.count,
					     capture->start, capture->subframe, prach_ra_rnti(options->prach_subframe),
					     pdu, sizeof(pdu));
	if (ret <= 0) return ret < 0 ? ret : -ENOMSG;
	struct esp_sdr_rar rars[ESP_SDR_RAR_MAX_RESPONSES];
	int count = esp_sdr_rar_parse(pdu, (size_t)ret, rars, ARRAY_SIZE(rars));
	if (count < 0) return count;
	const struct esp_sdr_rar *selected = NULL;
	for (int i = 0; i < count; i++) {
		if (rars[i].rapid != (unsigned)options->rapid) continue;
		if (selected) return -EBADMSG;
		selected = &rars[i];
		response->matched = true;
	}
	if (!selected) return -ENOMSG;
	{
		lte_note(ue, LTE_NOTE_RAR);
		ue->rar.at = response->delay;
		ue->rar.misses = 0;
		ue->knock.ta = (uint16_t)selected->timing_advance;
		ue->knock.rar_cycle = capture->cycle;
		ue->knock.rar_subframe = (uint8_t)capture->subframe;
		ret = rach_send_msg3(ue, selected, capture, options);
		/* After the radio work: the RAR -> Msg3 gap has no room for console output. */
		if (!ue->knock.trying) {
			lte_print(ue, "lte: RAR rnti=0x%04x ta=%u", selected->temp_crnti, selected->timing_advance);
		}
	}
	return ret;
}

static int rach_receive_rar_pair(struct lte_ue *ue, const struct rach_options *options,
				 uint64_t prach_cycle)
{
	struct rar_capture first, second;
	const unsigned delay = prach_rar_first(options->prach_subframe, options->common.rar_window, options->common.mbsfn,
					       ue->rar.at, ue->rar.misses);
	const unsigned subframe = options->prach_subframe + delay;
	ue->rar.misses += ue->rar.misses < UINT8_MAX;	/* until the decode finds ours */
	/* A known late place: that subframe alone, its decode is not kept waiting. */
	int ret = rach_late(ue) && delay + 1U == ue->rar.at ? -EAGAIN :
		rach_capture_response(ue, options, prach_cycle, subframe, true, &first);
	bool have_first = ret == 0;
	if (have_first) {
		/* The ADC reuses bank 0: keep the first burst in a spare bank until the second capture is done. */
		size_t capacity;
		uint32_t *saved = esp_sdr_tx_loop_buf(2, &capacity);
		if (!saved || capacity < first.burst.count) return -ENOSPC;
		memcpy(saved, first.burst.words, first.burst.count * sizeof(*saved));
		first.burst.words = saved;
	}
	int next = rach_capture_response(ue, options, prach_cycle, subframe + 1U, false, &second);
	struct rach_response response = {.delay = (uint8_t)delay};
	if (have_first) {
		ret = rach_decode_and_send(ue, options, &first, &response);
		if (response.matched) return ret;
	}
	response.delay++;
	if (next == 0) return rach_decode_and_send(ue, options, &second, &response);
	return have_first ? ret : next;
}

/* Msg3's DMRS for the slot that follows a PRACH in options->prach_subframe, made ahead of the RAR. */
static int rach_prepare_dmrs(const struct lte_ue *ue, const struct rach_options *options)
{
	return msg3_real_prepare_dmrs(3, prach_msg3_slot(options->prach_subframe, MAX(ue->rar.at, 4U), rach_msg3_retry),
				      (unsigned)esp_sdr_dl_get_pci());
}

static int rach_attempt(struct lte_ue *ue, struct rach_options *options, const struct lte_prach_fixture *preamble)
{
	uint64_t prach_cycle;
	const unsigned prepared = options->prach_subframe;
	int ret = rach_find_occasion(ue, options, &prach_cycle);
	/* An occasion in another subframe (configurations other than 3): its Msg3 DMRS, before the timed part. */
	if (ret == 0 && options->prach_subframe != prepared) ret = rach_prepare_dmrs(ue, options);
	if (ret != 0) return ret;
	ret = rach_send_preamble(ue, options, preamble, (uint32_t)prach_cycle);
	if (ret != 0) {
		(void)rach_tune(ue, "DL", cell_dl_mhz);
		return ret;
	}
	if (esp_sdr_get_freq() != (uint32_t)cell_dl_mhz) {
		ret = rach_tune(ue, "DL", cell_dl_mhz);
		if (ret != 0) return ret;
	}
	return rach_receive_rar_pair(ue, options, prach_cycle);
}

int rach_run(struct lte_ue *ue, struct rach_options *options)
{
	/* A session ends with its attempt; a knock try keeps it. */
	if (!ue->knock.trying) session.s.started = 0;
	const struct lte_prach_fixture *preamble = lte_prach_preamble(ue);
	if (!preamble) return -EINVAL;
	lte_note(ue, LTE_NOTE_RADIO);
	int ret = msg3_real_prepare_rach_request(options->ccch);
	if (ret != 0) return ret;
	/* -ERANGE (a PLL setting outside its window) is not an error here. */
	ret = esp_sdr_set_freq_corr_ppb(ue->config.xtal_ppb);
	if (ret != 0 && ret != -ERANGE) {
		lte_error(ue, "rar_catch: cal %d", ret);
		return ret;
	}
	esp_sdr_fastlock_enable(1);
	lte_note(ue, LTE_NOTE_SYNC);
	if (!ue->knock.trying) {
		ret = rach_apply_system_info(ue, options);
		if (ret != 0) return ret;
	}
	ret = rach_prepare_dmrs(ue, options);	/* the cell's number is known now */
	/* Cache the corrected UL PLL profiles before the timed sequence. */
	if (ret == 0) ret = rach_tune(ue, "UL", cell_ul_mhz);
	if (ret == 0) ret = rach_tune(ue, "PRACH", cell_prach_lo_mhz);
	if (ret != 0) return ret;
	return rach_attempt(ue, options, preamble);
}
