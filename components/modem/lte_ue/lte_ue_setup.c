/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The staged setup: UL grant capture and seed, the NAR HARQ helpers, TA/ACK log, the setup send loop. */
#include <errno.h>
#include <math.h>
#include <string.h>

#include "lte_ue_priv.h"

static unsigned rach_capture_ul_control(uint64_t msg4_cycle, unsigned *delta, unsigned end,
				       struct ul_grant_capture captures[ul_saved_captures + 1])
{
	uint32_t *storage[2];
	for (unsigned i = 0; i < ARRAY_SIZE(storage); i++) {
		size_t capacity;
		storage[i] = esp_sdr_tx_loop_buf(1 + i, &capacity);
		if (!storage[i] || capacity < ul_captures_per_bank * ul_grant_words) return 0;
	}
	unsigned count = 0;
	for (; *delta <= end && count <= ul_saved_captures; (*delta)++) {
		struct ul_grant_capture *capture = &captures[count];
		if (!rach_capture_ul_at(msg4_cycle, *delta, false, capture)) continue;
		if (count < ul_saved_captures) {
			uint32_t *words = storage[count / ul_captures_per_bank] +
				(count % ul_captures_per_bank) * ul_grant_words;
			memcpy(words, capture->words, ul_grant_words * sizeof(*words));
			capture->words = words;
		}
		count++;
	}
	return count;
}

static bool setup_grant_supported(const struct esp_sdr_ul_grant *grant)
{
	return !grant->hopping && !grant->cqi && grant->mcs <= 10;
}

static bool setup_grant_has_tb(const struct esp_sdr_ul_grant *grant)
{
	uint32_t rb, width;
	if (riv_to_rb(grant->riv, setup_bandwidth_prbs, &rb, &width)) width = 0;
	return s3_lte_srb1_grant_has_tb(grant->mcs, grant->cqi, width);
}

static int setup_live_rb(const struct esp_sdr_ul_grant *predicted, const struct esp_sdr_ul_grant *live,
			 int staged_rb)
{
	if (!setup_grant_supported(live) || live->mcs != predicted->mcs) return -ENOTSUP;
	if (live->riv == predicted->riv) return staged_rb;

	uint32_t prior_rb, prior_width, rb, width;
	if (riv_to_rb(predicted->riv, setup_bandwidth_prbs, &prior_rb, &prior_width) ||
	    riv_to_rb(live->riv, setup_bandwidth_prbs, &rb, &width) || width != prior_width) {
		return -ENOTSUP;
	}
	return rb;
}

/* Non-adaptive retransmission (NAR) of a grant the S3 decoded but did not send on: before any PUSCH from us
 * the eNodeB answers the DTX with PHICH NACK and waits for the copies of 36.321 5.4.2.2 at d + 12, 20, 28, 36
 * (RV 2, 3, 1, 0). missed: index k >= 1 sent at d + 4 + 8k. */
static int setup_nar_rv(struct s3_lte_srb1_tb *block, unsigned missed)
{
	static const uint8_t rv_of_irv[] = {0, 2, 3, 1};
	if (missed == 0 || 1U + missed > S3_LTE_SRB1_MAX_HARQ_TX) return -ETIMEDOUT;
	block->rv = rv_of_irv[missed % 4U];
	block->irv = (uint8_t)((missed + 1U) % 4U);
	return 0;
}

/* After the launch: commit, then count the transmissions the eNodeB saw so later NARs continue the RV order. */
static void setup_nar_commit(struct s3_lte_srb1_tx *tx, unsigned process,
			     const struct s3_lte_srb1_tb *block, unsigned missed, unsigned base)
{
	s3_lte_srb1_transmitted(tx, process, block);
	tx->harq[process].transmissions = (uint8_t)(base + 1U + missed);
}

/* PHICH of a NAR-fired send: on the DRB a guessed copy at maxHARQ-Tx gets no credit and stays owed
 * (re-offered under its SN). Returns true when the block is owed. */
enum { setup_nar_dci, setup_nar_guessed, setup_nar_guessed_bearer };

static bool setup_nar_feedback(struct s3_lte_srb1_tx *tx, unsigned process, int ack, unsigned guess)
{
	struct s3_lte_srb1_tb *block = &tx->harq[process];
	/* On SRB1 after the bearer, a guessed copy with base 0 is owed too (NAR-only SRB1 PDUs are often NACKed). */
	if (ack == 1 && guess && !block->control && !block->acknowledged && block->bytes &&
	    (tx->lcid > 2 ? block->transmissions >= S3_LTE_SRB1_MAX_HARQ_TX : guess == setup_nar_guessed_bearer)) {
		/* Below maxHARQ-Tx the NDI stays, so a same-NDI DCI retransmits the stored block. */
		block->owed = true;
		if (block->transmissions >= S3_LTE_SRB1_MAX_HARQ_TX) block->ndi = S3_LTE_SRB1_NDI_FLUSHED;
		return true;
	}
	s3_lte_srb1_feedback(tx, process, ack);
	return false;
}

/* base for a DCI with ndi on process: a DCI with the stored block's NDI retransmits it. */
static unsigned setup_nar_base(const struct s3_lte_srb1_tx *tx, unsigned process, unsigned ndi)
{
	const struct s3_lte_srb1_tb *stored = &tx->harq[process];
	return stored->transmissions && stored->ndi == ndi ? stored->transmissions : 0U;
}

enum { setup_nar_phich_none, setup_nar_phich_nack, setup_nar_phich_ack, setup_nar_phich_unread };

/* The eNodeB answers a DTX with NACK and no DCI (NAR copies), or ACK + same-NDI DCI at I_MCS 0 (adaptive RV 0,
 * which the RV 2 frame cannot serve). The last answer picks NAR (false) or RV 0 (true) for the next due row. */
static bool setup_nar_mode(bool adaptive, unsigned phich, bool nar_row, bool captured, int dci_status,
			   bool same_ndi_dci)
{
	if (phich == setup_nar_phich_nack) return false;
	if (phich == setup_nar_phich_ack || same_ndi_dci) return true;
	if (!nar_row && captured && dci_status == 0) return false;
	return adaptive;
}

/* Keep the loop on its HARQ process without rescan while not fired yet and missed <= setup_stay. */
static bool setup_hold(unsigned missed, bool fired, bool usable, bool nar_sent, bool open)
{
	return !usable && !nar_sent && !fired && missed >= 1 && missed <= setup_stay && open;
}

/* After a final NACK (feedback 0, <0 not read) mark the SRB1 block owed, so a new block of any process carries
 * it (else later grants on other processes go unused). Returns true when marked. */
static bool setup_nack_owed(struct s3_lte_srb1_tx *tx, unsigned process, int feedback)
{
	struct s3_lte_srb1_tb *block = &tx->harq[process];
	if (feedback == 1 || tx->lcid > 2 || !block->transmissions || block->acknowledged || block->control ||
	    !block->bytes) return false;
	block->owed = true;
	if (block->transmissions >= S3_LTE_SRB1_MAX_HARQ_TX) block->ndi = S3_LTE_SRB1_NDI_FLUSHED;
	return true;
}

/* A NAR row's DCI fires the staged frame when it retransmits the origin block with exactly the staged RV. */
static bool setup_nar_live(unsigned mcs, bool plain, unsigned ndi, unsigned origin_mcs, unsigned origin_ndi,
			   unsigned staged_rv)
{
	return plain && ndi == origin_ndi && (mcs >= 29 || mcs == origin_mcs) &&
	       (unsigned)s3_lte_srb1_dci_rv(mcs) == staged_rv;
}

/* The eNodeB's DTX answers counted per retransmission k (kept across attempts): dci[k-1] RV 0 DCI, nack[k-1]
 * NACK. They depend on k, so the last answer alone is often wrong. Counts halve at 32. */
static void setup_nar_vote(uint8_t dci[4], uint8_t nack[4], unsigned k, unsigned phich, bool nar_row,
			   bool captured, int dci_status, bool rv0_dci)
{
	if (k < 1 || k > 4) return;
	uint8_t *d = &dci[k - 1], *n = &nack[k - 1];
	if (phich == setup_nar_phich_nack) (*n)++;
	else if (rv0_dci) (*d)++;
	else if (!nar_row && captured && dci_status == 0) (*n)++;
	if (*d + *n >= 32) {
		*d /= 2;
		*n /= 2;
	}
}

/* Retransmission k is a normal RV 0 row (true) or a NAR row: the majority, NAR on a tie. */
static bool setup_nar_rv0(const uint8_t dci[4], const uint8_t nack[4], unsigned k)
{
	return k >= 1 && k <= 4 && dci[k - 1] > nack[k - 1];
}

static unsigned ta_ack_next(const struct rach_setup_uplink *setup, unsigned from)
{
	unsigned t = 0;
	do {
		t = s3_lte_ta_aim(&setup->ta, MAX(from, t + 1U), S3_LTE_TA_COPY);
	} while (t && setup_uci_at(setup, t) == setup_uci_cqi);
	return t;
}

/* The row for the next target T >= first, 16 ms after the last fire: returns T when under 16 ms ahead, else
 * delta. Sets ta_ack.aim. */
static unsigned ta_ack_aim(struct lte_ue *ue, const struct rach_setup_uplink *setup, unsigned delta, unsigned first)
{
	ue->ta_ack.aim = 0;
	ue->ta_ack.staged = false;
	const unsigned t = ta_ack_next(setup, MAX(first, setup->last_tx + (unsigned)S3_LTE_TA_GAP));
	if (!t || t - delta >= S3_LTE_TA_GAP || t > setup->limit) return delta;
	ue->ta_ack.aim = (uint16_t)t;
	return t;
}

/* A send loop about to end before delta stays open when the next target is <= ta_ack_hold_ms ahead. */
static bool ta_ack_hold(struct rach_setup_uplink *setup, unsigned delta)
{
	if (setup->no_ta_hold) return false;
	const unsigned t = ta_ack_next(setup, MAX(delta, setup->last_tx + (unsigned)S3_LTE_TA_GAP));
	if (!t || t - delta > ta_ack_hold_ms) return false;
	setup->limit = MAX(setup->limit, t);
	return true;
}

/* A grant 30 ms past the deadline: the eNodeB took the last ACK, its timer runs from there. */
static void ta_ack_alive(struct rach_setup_uplink *setup, unsigned delta)
{
	struct s3_lte_ta *ta = &setup->ta;
	if (setup->ta_on && delta >= ta->deadline + 30U) ta->deadline = MAX(ta->deadline, ta->fired_at + 4U + S3_LTE_TA_TIMER);
}

static void ta_ack_row(struct lte_ue *ue, struct rach_setup_uplink *setup, unsigned delta, int tx)
{
	if (!ue->ta_ack.aim || ue->ta_ack.aim != delta) return;
	if (tx == 0 && ue->ta_ack.staged) setup->ta.fired_at = delta;
	ue->ta_ack.aim = 0;
}

/* retx: 0 a send on this subframe's DCI, -1 a non-adaptive retransmission, k > 0 NAR copy k of the DCI sent
 * at delta - 8k (maxHARQ-Tx checked by the caller). */
static int rach_stage_setup(struct lte_ue *ue, const struct rach_setup_uplink *setup,
			    const struct esp_sdr_ul_grant *grant, int retx, unsigned delta, int *rb,
			    struct s3_lte_srb1_tb *block)
{
	struct esp_sdr_pusch_allocation allocation = {
		.rnti = setup->rar->temp_crnti, .mcs = grant->mcs, .pci = (uint16_t)esp_sdr_dl_get_pci(),
		.bandwidth_prbs = setup_bandwidth_prbs,
		.slot = 2U * ((setup->msg4_subframe + delta + 4U) % 10U),
		.n_dmrs = grant->dmrs,
	};
	int ret = riv_to_rb(grant->riv, allocation.bandwidth_prbs, &allocation.rb_start,
			   &allocation.rb_count);
	if (ret != 0) return ret;
	/* HARQ-ACK for the TA CE only on the target row, never with a CQI. */
	if (setup->ta_on && delta == ue->ta_ack.aim) allocation.ack_len = 1;
	int size = esp_sdr_pusch_block_size(&allocation);
	uint8_t mac[176];	/* 8 PRB at MCS 10: 173 */
	if (size <= 0 || size > sizeof(mac)) return -EMSGSIZE;
	unsigned process = (delta + 4U) % S3_LTE_FDD_UL_HARQ_PROCESSES;
	int dci_rv = retx >= 0 ? s3_lte_srb1_dci_rv(grant->mcs) : S3_LTE_SRB1_RV_NONADAPTIVE;
	int consumed = s3_lte_srb1_prepare(&setup->tx, process, grant->ndi, dci_rv, mac, size, block);
	if (consumed < 0) return consumed;
	if (retx > 0) {
		ret = setup_nar_rv(block, (unsigned)retx);
		if (ret != 0) return ret;
	}
	allocation.rv = block->rv;
	ret = esp_sdr_pusch_encode_staged(&allocation, mac, size);
	if (ret == 0) ret = msg3_real_stage_begin((float)setup->options->msg3_cfo_hz);
	if (ret != 0) return ret;
	if (allocation.ack_len) ue->ta_ack.staged = true;
	*rb = allocation.rb_start;
	return consumed;
}

static void rach_clear_setup_stage(void)
{
	msg3_real_stage_cancel();
	/* The banks can be dumped over USB: erase staging data after a production profile. */
	for (int i = 0; i < 3; i++) {
		size_t words;
		uint32_t *bank = esp_sdr_tx_loop_buf(i, &words);
		if (bank) memset(bank, 0, words * sizeof(*bank));
	}
}

static void remember_setup_grant(struct rach_setup_uplink *setup, unsigned process,
				 const struct esp_sdr_ul_grant *grant)
{
	setup->grants[process] = *grant;
	setup->known_grants |= BIT(process);
}

/* Any grant settles an earlier PHICH ACK on its process. Returns whether the S3 can send on it. */
static bool setup_scan_grant(struct rach_setup_uplink *setup, unsigned delta,
			     const struct esp_sdr_ul_grant *found, struct esp_sdr_ul_grant *grant, unsigned *seed)
{
	if (setup_grant_has_tb(found)) {
		s3_lte_srb1_grant(&setup->tx, (delta + 4U) % S3_LTE_FDD_UL_HARQ_PROCESSES, found->ndi);
	}
	if (!setup_grant_supported(found)) return false;
	ta_ack_alive(setup, delta);
	*grant = *found;
	*seed = delta;
	return true;
}

/* Unphased scan, one capture at a time decoded at once (~2.2 ms a miss) so a grant is fresh enough for +8.
 * Strides 3 or 5 rotate the residues mod 8; checked[r]: last delta with that residue. Nothing is staged:
 * frames depend on the subframe. */
static SDR_NOINLINE bool rach_scan_setup_seed(struct lte_ue *ue, struct rach_setup_uplink *setup, unsigned first, unsigned end,
					    uint16_t checked[S3_LTE_FDD_UL_HARQ_PROCESSES],
					    struct esp_sdr_ul_grant *grant, unsigned *seed, unsigned *scans)
{
	const unsigned processes = S3_LTE_FDD_UL_HARQ_PROCESSES;
	unsigned last = 0;
	for (unsigned delta = first; delta <= end;) {
		int64_t ahead = (int64_t)sdr_cycles64() + (int64_t)(ul_grant_lead_us + 100U) * cycles_per_us -
				(int64_t)setup->msg4_cycle;
		if (ahead >= 0) delta = MAX(delta, (unsigned)(ahead / cycles_per_subframe) + 1U);
		if (last != 0) {
			unsigned a = last + 3U;
			while (a < delta) a += 2U;
			unsigned b = a + 2U;
			delta = !rach_late(ue) && checked[b % processes] < checked[a % processes] && b <= end ? b : a;
		}
		else if (rach_late(ue)) delta += sdr_cycles32() % 5U;	/* one grant per SR: not the same subframes each time */
		if (delta > end) break;
		struct ul_grant_capture capture;
		if (!rach_capture_ul_at(setup->msg4_cycle, delta, false, &capture)) {
			delta++;
			continue;
		}
		struct ul_grant_decode result;
		bool decoded = rach_read_ul_grant_until(ue, setup->rar, setup->msg4_subframe, &capture, &result, true);
		(*scans)++;
		checked[delta % processes] = (uint16_t)delta;
		if (decoded && setup_scan_grant(setup, delta, &result.grant, grant, seed)) return true;
		last = delta;
		delta++;
	}
	return false;
}

/* The SR answer comes 1-8 subframes after the SR: the first five are captured back to back and decoded
 * newest first; the rest is scanned singly. */
bool rach_find_setup_seed(struct lte_ue *ue, struct rach_setup_uplink *setup, unsigned first, unsigned end,
				 struct esp_sdr_ul_grant *grant, unsigned *seed)
{
	uint16_t checked[S3_LTE_FDD_UL_HARQ_PROCESSES] = {0};
	unsigned delta = first, scans = 0;
	bool found = false;
	struct ul_grant_capture captures[ul_saved_captures + 1];
	/* Not on a late eNodeB: its only grant would pass while these are decoded. */
	unsigned count = rach_late(ue) ? 0 : rach_capture_ul_control(setup->msg4_cycle, &delta,
								     MIN(first + ul_saved_captures, end), captures);
	while (count > 0 && !found) {
		const struct ul_grant_capture *capture = &captures[--count];
		struct ul_grant_decode result;
		scans++;
		checked[capture->delta % S3_LTE_FDD_UL_HARQ_PROCESSES] = (uint16_t)capture->delta;
		const bool decoded = rach_read_ul_grant_until(ue, setup->rar, setup->msg4_subframe, capture, &result, true);
		found = decoded && setup_scan_grant(setup, capture->delta, &result.grant, grant, seed);
	}
	if (!found) found = rach_scan_setup_seed(ue, setup, delta, end, checked, grant, seed, &scans);
	setup->step = S3_LTE_FDD_UL_HARQ_PROCESSES;
	setup->seed_scans = (uint8_t)MIN(scans, UINT8_MAX);
	if (found) {
		setup->last_grant = (uint16_t)*seed;
		rach_hold_sr_seed(*seed);
	}
	return found;
}

bool rach_find_sr_seed(struct lte_ue *ue, struct rach_setup_uplink *setup, unsigned sr,
		       struct esp_sdr_ul_grant *grant, unsigned *seed)
{
	if (!ue->raster.left) return rach_find_setup_seed(ue, setup, sr + 2U, sr + 42U, grant, seed);
	/* The loop's first row is the raster's first subframe after the SR. */
	setup->step = raster_ms;
	*grant = ue->raster.grant;
	*seed = sr - (setup->msg4_subframe + sr + 10U - ue->raster.subframe) % 10U;
	return true;
}

/* A PUSCH went out on the grant at delta: bookkeeping only. */
static inline void setup_sent(struct rach_setup_uplink *setup, unsigned delta,
			      const struct s3_lte_srb1_tb *block)
{
	setup->last_tx = (uint16_t)delta;
	if (block->new_rlc_pdu && block->transmissions == 1 && setup->tx.submitted == setup->tx.length) {
		setup->sn_done_tx = (uint16_t)delta;
	}
}

/* After a PUSCH at delta + 4: PHICH at delta + 8, and the retransmissions it asks for. The next DCI in the
 * same capture (PUSCH at delta + 12) is out of reach: staging needs ~2.8 of the ~2.85 ms left. */
static int rach_follow_setup_feedback(struct lte_ue *ue, struct rach_setup_uplink *setup,
				      struct esp_sdr_ul_grant sent_grant, unsigned delta, int rb, unsigned guess)
{
	const unsigned process = (delta + 4U) % S3_LTE_FDD_UL_HARQ_PROCESSES;
	setup->feedback_dci = false;
	for (;;) {
		delta += 8U;
		uint64_t expected = setup->msg4_cycle + delta * (uint64_t)cycles_per_subframe;
		uint64_t at = expected - feedback_lead_us * cycles_per_us;
		uint32_t target = (uint32_t)expected + 4U * cycles_per_subframe +
			(uint32_t)rach_uplink_offset_cycles(setup->rar->timing_advance);
		struct esp_sdr_rx_burst burst;
		uint64_t observed;
		int ret = sdr_cycles64() < at ?
			esp_sdr_rx_capture_at(ESP_SDR_RATE_16MSPS, feedback_capture_words, &burst,
					      at, 6000, &observed) : -ETIME;
		if (ret != 0) return ret;
		int start = esp_sdr_dl_refine_cp(burst.words, burst.count, rach_fft_start(expected, observed));
		unsigned subframe = (setup->msg4_subframe + delta) % 10U;
		/* The PHICH resource moves with the grant's n_DMRS. */
		int phich_rb = setup_phich_rb((unsigned)rb, sent_grant.dmrs);
		int ack = phich_rb < 0 ? -ENOTSUP :
			esp_sdr_phich_ack(burst.words, burst.count, start, subframe, (unsigned)phich_rb, NULL);
		(void)setup_nar_feedback(&setup->tx, process, ack, guess);
		struct esp_sdr_ul_grant grant;
		if (ack == 1 || delta > setup->limit) return ack;

		const int adaptive = esp_sdr_ul_grant_from_capture(burst.words, burst.count, start, subframe,
								   setup->rar->temp_crnti, &grant);
		if (adaptive == 1) setup->feedback_dci = true;
		if (adaptive == 1 && setup_grant_has_tb(&grant)) {
			const struct s3_lte_srb1_tb *sent = &setup->tx.harq[process];
			if (ack < 0 && sent->transmissions && grant.ndi != sent->ndi) {
				/* No PHICH: the DCI outranks it (36.321 5.4.2.1), a toggled NDI is a delivered block. */
				ack = 1;
				(void)setup_nar_feedback(&setup->tx, process, ack, guess);
			}
			s3_lte_srb1_grant(&setup->tx, process, grant.ndi);
			if (ack == 1) {
				if (setup_grant_supported(&grant)) remember_setup_grant(setup, process, &grant);
				return ack;
			}
		}
		if (adaptive == 1 && setup_grant_supported(&grant)) {
			remember_setup_grant(setup, process, &grant);
		} else if (adaptive == 0 && ack == 0) {
			grant = sent_grant; /* The eNodeB requested a nonadaptive retransmission. */
		} else {
			return ack;
		}

		if ((int32_t)(target - sdr_cycles32()) < (int32_t)sdr_us_to_cycles(setup->prepare_us)) return ack;
		if (setup_uci_at(setup, delta) == setup_uci_cqi) return ack;
		struct s3_lte_srb1_tb block;
		int next_rb;
		ret = rach_stage_setup(ue, setup, &grant, adaptive == 1 ? 0 : -1, delta, &next_rb, &block);
		if (ret < 0) return ack;
		ret = msg3_real_stage_finish();
		if (ret == 0) ret = rach_fire_msg3(target);
		if (ret == 0) {
			s3_lte_srb1_transmitted(&setup->tx, process, &block);
			setup_sent(setup, delta, &block);
		}
		if (ret != 0) {
			msg3_real_stage_cancel();
			return ack;
		}
		sent_grant = grant;
		rb = next_rb;
		if (adaptive == 1) guess = setup_nar_dci;	/* a DCI asked for it */
	}
}

/* 36.213 8.1.1 type 0 RIV of a localized allocation. */
static uint32_t setup_riv(uint32_t rb, uint32_t width)
{
	return width - 1U <= setup_bandwidth_prbs / 2U ? setup_bandwidth_prbs * (width - 1U) + rb :
		setup_bandwidth_prbs * (setup_bandwidth_prbs - width + 1U) +
		(setup_bandwidth_prbs - 1U - rb);
}

/* Count a grant's RB start; the mode moves on ties (most frequent, then most recent). */
static void setup_rb_vote(struct setup_rb_votes *votes, const struct esp_sdr_ul_grant *grant)
{
	uint32_t rb, width;
	if (riv_to_rb(grant->riv, setup_bandwidth_prbs, &rb, &width) || rb >= setup_bandwidth_prbs) return;
	if (votes->count[rb] < UINT8_MAX) votes->count[rb]++;
	if (votes->count[rb] >= votes->count[votes->mode]) votes->mode = (uint8_t)rb;
}

static void setup_rb_predict(const struct setup_rb_votes *votes, struct esp_sdr_ul_grant *predicted)
{
	uint32_t rb, width;
	if (riv_to_rb(predicted->riv, setup_bandwidth_prbs, &rb, &width) ||
	    votes->mode + width > setup_bandwidth_prbs) return;
	predicted->riv = setup_riv(votes->mode, width);
}

/* DRB bytes of the guessed copies (owed, not flushed). */
static size_t rach_guessed_bytes(const struct s3_lte_srb1_tx *tx)
{
	size_t bytes = 0;
	for (unsigned i = 0; tx->lcid > 2 && i < S3_LTE_FDD_UL_HARQ_PROCESSES; i++) {
		const struct s3_lte_srb1_tb *block = &tx->harq[i];
		if (block->owed && !block->acknowledged && !block->control) bytes += block->bytes;
	}
	return bytes;
}

/* Whether a send loop still has work. The DRB query (and SRB1 with an armed resend) is done once PHICH
 * ACKed every byte; else a toggled NDI confirms. */
static bool rach_setup_open(const struct rach_setup_uplink *setup)
{
	const struct s3_lte_srb1_tx *tx = &setup->tx;
	const bool acked = tx->lcid > 2 || (tx->retx && tx->retx->armed);
	/* Also while the tail STATUS is owed; guessed copies do not keep a query loop open. */
	if (!setup->status_only) {
		return (acked ? tx->acknowledged + rach_guessed_bytes(tx) : tx->confirmed) < tx->length ||
		       (tx->control_last && tx->control_pending);
	}
	if (tx->control_pending) return true;
	for (unsigned i = 0; i < S3_LTE_FDD_UL_HARQ_PROCESSES; i++) {
		const struct s3_lte_srb1_tb *block = &tx->harq[i];
		if (block->control && !block->pad && block->transmissions && !block->acknowledged &&
		    block->transmissions < S3_LTE_SRB1_MAX_HARQ_TX) return true;
	}
	return false;
}

/* Whether a row is within the loop's budget; a NAS reply still sending gets more (rach_setup_budget). */
static bool rach_setup_budget(struct rach_setup_uplink *setup, unsigned delta, unsigned first,
			      size_t *progress)
{
	const struct s3_lte_srb1_tx *tx = &setup->tx;
	if (delta <= setup->limit) return true;
	if (setup->catch_cut) return false;	/* The seed row only (lte_ue_session.c pin) */
	if (setup->status_only || tx->submitted >= tx->length || tx->submitted == *progress) return false;
	/* A NAS reply gets setup_reply_grants more, up to 3 budgets. */
	if (!setup->retime || setup->limit >= first + 3U * setup_reply_grants) return false;
	*progress = tx->submitted;
	setup->limit += setup_reply_grants;
	return true;
}

void rach_send_staged_setup(struct lte_ue *ue, struct rach_setup_uplink *setup,
				  struct esp_sdr_ul_grant prior, unsigned first)
{
	unsigned prepare_us = 8000;
	unsigned missed = 0, unsent = 0;
	bool fired = false;	/* a PUSCH of this loop went out (setup_stay) */
	unsigned silent = 0;	/* rows in a row with neither DCI nor PHICH */
	const bool raster = setup->step == raster_ms;
	ue->ul_grant_cp_drift = 0;
	/* Follow the seed's FDD HARQ process; the scan picks up a new one when grants move. */
	remember_setup_grant(setup, (first + 4U) % S3_LTE_FDD_UL_HARQ_PROCESSES, &prior);
	struct setup_rb_votes votes = {0};
	setup_rb_vote(&votes, &prior);
	/* delta of the newest usable DCI the eNodeB may still expect non-adaptively (0 none). */
	unsigned nar = first;
	unsigned nar_base = setup_nar_base(&setup->tx, (first + 4U) % S3_LTE_FDD_UL_HARQ_PROCESSES, prior.ndi);
	size_t progress = setup->tx.submitted;
	unsigned acked_since = 0, delta;
	for (delta = first + setup->step;
	     rach_setup_budget(setup, delta, first, &progress) || (setup->ta_on && ta_ack_hold(setup, delta));
	     delta += setup->step) {
		if (!rach_setup_open(setup) && !(setup->ta_on && ta_ack_hold(setup, delta))) break;
		/* A NAS reply is done once all of it stayed ACKed. After the bearer owed SRB1 bytes count as done (repaired
		 * before the query); before it they keep the loop open. */
		const struct s3_lte_srb1_tx *sent = &setup->tx;
		if (setup->retime && !setup->status_only &&
		    !sent->control_pending && sent->submitted >= sent->length &&
		    sent->acknowledged + (sent->lcid <= 2 && s3_softsim_bearer() ? s3_lte_srb1_owed_bytes(sent) : 0U) >=
		    sent->length) {
			if (!acked_since) acked_since = delta;
			if (delta - acked_since >= setup_srb1_acked && !(setup->ta_on && ta_ack_hold(setup, delta))) {
				break;
			}
		} else {
			acked_since = 0;
		}
		if (setup->retime && ue->ul_grant_cp_drift) {
			/* What the crystal setting leaves of the clock's drift: follow the last grant's CP lock, bounded steps. */
			int step = CLAMP(ue->ul_grant_cp_drift, -8, 8);
			setup->msg4_cycle += (int64_t)lround(step * LTE_DL_CYCLES_PER_SAMPLE);
			ue->ul_grant_cp_drift -= step;
		}
		uint64_t expected = setup->msg4_cycle + (uint64_t)delta * cycles_per_subframe;	/* hold links pass 17.9 s */
		int64_t lead = ((int64_t)expected - (int64_t)sdr_cycles64()) / cycles_per_us;
		/* A TA CE copy under 16 ms ahead moves the loop onto its residue; that row carries the ACK. */
		if (setup->ta_on) {
			const unsigned aim = ta_ack_aim(ue, setup, delta, lead >= setup_min_prepare_us ? delta :
							delta + (unsigned)((setup_min_prepare_us - lead + 999) / 1000));
			if (aim != delta) {
				if ((aim - delta) % 4U != 0) setup->known_grants = 0;
				delta = aim;
				missed = 0;
				unsent = 0;
				nar = 0;
				expected = setup->msg4_cycle + (uint64_t)delta * cycles_per_subframe;
				lead = ((int64_t)expected - (int64_t)sdr_cycles64()) / cycles_per_us;
			}
		}
		if (lead < setup_min_prepare_us) continue;
		bool short_capture = lead < prepare_us + ul_grant_lead_us + 600;
		bool deferred = short_capture && lead < prepare_us + ul_grant_short_lead_us + setup_save_rx_us;
		if (raster) {
			s3_lte_srb1_drop_acked(&setup->tx);
			/* Our STATUS before our data. Behind it links break sooner: with 15 % of the blocks lost 156 of 200 carried
			 * 200 packets, this way all 200 (phone10_sim). */
			setup->tx.control_last = false;
		}
		unsigned process = (delta + 4U) % S3_LTE_FDD_UL_HARQ_PROCESSES;
		const struct s3_lte_srb1_tb *previous = &setup->tx.harq[process];
		bool known = (setup->known_grants & BIT(process)) != 0;
		/* This row carries retransmission nar_k of the grant at nar. */
		unsigned nar_k = 0;
		if (nar && known && delta > nar && (delta - nar) % S3_LTE_FDD_UL_HARQ_PROCESSES == 0) {
			nar_k = (delta - nar) / S3_LTE_FDD_UL_HARQ_PROCESSES;
			if (nar_base + 1U + nar_k > S3_LTE_SRB1_MAX_HARQ_TX) nar = nar_k = 0;
		}
		/* nar_due: retransmission k the eNodeB may expect now. */
		const unsigned nar_due = nar_k;
		if (setup_nar_rv0(ue->nar_votes.dci, ue->nar_votes.nack, nar_due)) nar_k = 0;
		const unsigned origin_ndi = setup->grants[process].ndi;
		struct esp_sdr_ul_grant predicted = known ? setup->grants[process] : prior;
		if (!nar_k) {
			setup_rb_predict(&votes, &predicted);
			/* Pre-render the pilots for n_DMRS field 0; a live nonzero field patches them. */
			predicted.dmrs = 0;
			if (previous->transmissions && (!known || previous->acknowledged)) {
				/* & 1: a flushed block (NDI 2) takes either. */
				predicted.ndi = (previous->ndi ^ previous->acknowledged) & 1U;
			}
			if (previous->stale) predicted.ndi = !previous->ndi;
			if (raster) predicted.ndi = prior.ndi;	/* the same in every grant */
		}
		uint32_t started = sdr_cycles32();
		int rb = 0;
		struct s3_lte_srb1_tb block = {0};
		enum setup_uci uci = setup_uci_at(setup, delta);
		if (setup->ta_on) setup->tx.pad = delta == ue->ta_ack.aim;
		int consumed = uci == setup_uci_cqi ? -EAGAIN :
			rach_stage_setup(ue, setup, &predicted, (int)nar_k, delta, &rb, &block);
		if (setup->ta_on) setup->tx.pad = false;
		if (consumed >= 0 && deferred) {
			uint32_t at = (uint32_t)rach_ul_capture_at(expected, true);
			msg3_real_stage_until(at - 150U * cycles_per_us);
		} else if (consumed >= 0) {
			int ret = msg3_real_stage_finish();
			if (ret != 0) consumed = ret;
		}
		uint32_t prepared = sdr_cycles_to_us(sdr_cycles32() - started);
		if (consumed >= 0 && !deferred) setup->prepare_us = prepare_us = prepared;

		struct ul_grant_capture capture;
		struct ul_grant_decode decoded = {0};
		unsigned capture_words = short_capture ? ul_grant_short_words : ul_grant_words;
		int save = consumed >= 0 ? msg3_real_stage_save_rx(capture_words) : 0;
		/* Without a final prefix the stage is lost but the grant is still decoded; CPU1 stays out of bank 0. */
		if (save != 0) consumed = save;
		bool captured = rach_capture_ul_at(setup->msg4_cycle, delta, short_capture, &capture);
		if (save != 0) msg3_real_stage_cancel();
		/* CPU1 renders the rest of bank 0 while CPU0 decodes. */
		if (consumed >= 0 && captured) msg3_real_stage_capture_done(capture_words);
		if (consumed >= 0 && deferred) msg3_real_stage_until(sdr_cycles32());
		/* A NAR row reads only the PHICH: a NACK fires without the ~2.2 ms DCI decode. After an ACK or unreadable
		 * PHICH the DCI is decoded and setup_nar_mode() switches to RV 0 rows. */
		const unsigned nar_phich = nar_k && consumed >= 0 && captured ?
			rach_read_nar_phich(ue, setup, &capture, (unsigned)rb, predicted.dmrs, &decoded) : 0U;
		const bool nar_fire = nar_phich == setup_nar_phich_nack;	/* an unreadable PHICH counts as none */
		bool found = !nar_fire && captured &&
			rach_read_ul_grant_until(ue, setup->rar, setup->msg4_subframe, &capture, &decoded, nar_k != 0);
		if (nar_due) {
			const bool same_ndi = found && setup_grant_has_tb(&decoded.grant) &&
					      decoded.grant.ndi == origin_ndi;
			setup->nar_adaptive = setup_nar_mode(setup->nar_adaptive, nar_phich, nar_k != 0, captured,
							     found ? 1 : decoded.status, same_ndi);
			setup_nar_vote(ue->nar_votes.dci, ue->nar_votes.nack, nar_due, nar_phich, nar_k != 0, captured,
				       found ? 1 : decoded.status, same_ndi && decoded.grant.mcs < 29);
		}
		if (found && setup_grant_has_tb(&decoded.grant)) {
			s3_lte_srb1_grant(&setup->tx, process, decoded.grant.ndi);
		}
		int live_rb = nar_fire ? rb : -1;
		/* A NAR row's DCI asking for the staged RV fires the frame at its RB start and n_DMRS. */
		struct esp_sdr_ul_grant live = decoded.grant;
		const bool nar_live = nar_k && !nar_fire && consumed >= 0 && found &&
				      setup_grant_has_tb(&live) &&
				      setup_nar_live(live.mcs, !live.hopping && !live.cqi, live.ndi, predicted.mcs,
						     origin_ndi, block.rv);
		if (nar_live) {
			live.mcs = predicted.mcs;
			live_rb = setup_live_rb(&predicted, &live, rb);
		}
		if (!nar_k && consumed >= 0 && found && (!previous->transmissions || block.ndi == decoded.grant.ndi) &&
		    !(previous->stale && decoded.grant.ndi == previous->ndi)) {
			live_rb = setup_live_rb(&predicted, &decoded.grant, rb);
		}
		bool usable = found && setup_grant_supported(&decoded.grant);
		if (usable) ta_ack_alive(setup, delta);
		const unsigned row_base = usable ? setup_nar_base(&setup->tx, process, decoded.grant.ndi) : 0U;
		if (usable) {
			prior = decoded.grant;
			remember_setup_grant(setup, process, &decoded.grant);
			setup_rb_vote(&votes, &decoded.grant);
		}
		uint32_t target = (uint32_t)expected + 4U * cycles_per_subframe +
				  (uint32_t)rach_uplink_offset_cycles(setup->rar->timing_advance);
		int32_t margin = (int32_t)(target - sdr_cycles32()) / cycles_per_us;
		int tx = consumed < 0 ? consumed : -ENOMSG;
		int shift = live_rb < 0 ? 0 : live_rb - rb;
		/* Deferred staging renders the rest on both CPUs; skipped when it cannot make the TX. */
		int finish_steps = deferred && consumed >= 0 ? msg3_real_stage_finish_steps() : 0;
		int32_t finish_us = finish_steps ? setup_symbol_us * finish_steps + setup_finish_join_us : 0;
		/* A live n_DMRS other than field 0 re-renders symbols 3 and 10. */
		const bool repilot = live_rb >= 0 && !nar_fire && decoded.grant.dmrs != predicted.dmrs;
		int32_t need_us = finish_us + (shift == 0 ? setup_save_rx_us + setup_fire_min_us :
						setup_shift_lead_us) +
				  (repilot ? setup_dmrs_us : 0);
		bool rotated = false;
		if (live_rb >= 0) {
			if (!nar_fire) block.ndi = decoded.grant.ndi;
			tx = -ETIME;
			if (margin >= need_us) {
				msg3_real_stage_restore_rx(capture_words);
				tx = deferred ? msg3_real_stage_finish() : 0;
				if (tx == 0 && repilot) {
					/* After the restore (RX backup can hold CPU1's scratch), before the shift. */
					tx = msg3_real_stage_set_dmrs(decoded.grant.dmrs);
					if (tx == 0 && shift == 0 && (int32_t)(target - sdr_cycles32()) <
					    setup_fire_min_us * cycles_per_us) tx = -ETIME;
				}
				if (tx == 0 && shift != 0) {
					int32_t left = (int32_t)(target - sdr_cycles32());
					/* CPU1 rotates banks 1 and 2 while the burst plays. */
					rotated = left >= ((int32_t)setup_shift_lead_us - setup_save_rx_us) *
							  (int32_t)cycles_per_us;
					tx = rotated ? msg3_real_stage_shift_rb_deadline(shift, target) : -ETIME;
					if (tx == 0 && (int32_t)(target - sdr_cycles32()) <
					    setup_fire_min_us * cycles_per_us) tx = -ETIME;
				}
				if (tx == 0) tx = rach_fire_msg3(target);
				if (rotated) {
					if (tx != 0) msg3_real_stage_cancel();
					msg3_real_stage_shift_join();
				}
			}
		}
		if (setup->ta_on) ta_ack_row(ue, setup, delta, tx);

		int feedback = -ENOMSG;
		setup->feedback_dci = false;
		if (tx == 0) {
			if (nar_fire || nar_live) setup_nar_commit(&setup->tx, process, &block, nar_k, nar_base);
			else s3_lte_srb1_transmitted(&setup->tx, process, &block);
			setup_sent(setup, delta, &block);
			feedback = rach_follow_setup_feedback(ue, setup, nar_fire ? predicted : live, delta,
							      live_rb,
							      !nar_fire ? setup_nar_dci :
							      setup->tx.lcid <= 2 && nar_base == 0 && s3_softsim_bearer() ?
							      setup_nar_guessed_bearer : setup_nar_guessed);
			(void)setup_nack_owed(&setup->tx, process, feedback);
			if (raster && feedback != 1) {
				/* No PHICH, and all grants have one NDI, each on a process long flushed: the next one there is new. A
				 * STATUS or a bearer's block counts as heard (RLC repairs), SRB1's data is owed until the answer. */
				if (setup->tx.lcid > 2 || block.control) s3_lte_srb1_feedback(&setup->tx, process, 1);
				else setup->tx.harq[process].ndi = S3_LTE_SRB1_NDI_FLUSHED;
			}
		}
		msg3_real_stage_cancel();
		const bool nar_sent = (nar_fire || nar_live) && tx == 0;
		if (usable) {
			nar = delta;
			nar_base = row_base;
		}
		/* An ACK, unreadable PHICH or DCI ends the NAR sequence; a NACK whose retry did not fit keeps it. */
		if (tx == 0 && (feedback != 0 || setup->feedback_dci)) nar = 0;
		else if (nar_k && nar_phich == 2U && !usable && !nar_sent) nar = 0;
		/* A miss is expected after a usable grant not sent on (the eNodeB may retransmit non-adaptively), or a
		 * NAR row that fired or goes on. */
		const bool explained = found || nar_sent || (nar_due && nar != 0) ||
				       (unsent != 0 && unsent + S3_LTE_FDD_UL_HARQ_PROCESSES == delta);
		unsent = usable && tx != 0 ? delta : 0;
		missed = usable || nar_sent ? 0 : missed + 1;
		if (found) setup->last_grant = (uint16_t)delta;
		silent = !found && nar_phich == setup_nar_phich_unread ? silent + 1U : 0U;
		/* The scheduler often moves the C-RNTI to another process: rescan after the first unexplained miss (covers
		 * every residue in ~24 subframes), else fall back; before the first send stay on the process. */
		if (tx == 0) fired = true;
		if (raster) {
			if (usable) ue->raster.grant = decoded.grant;
			/* All out: no PHICH confirms it, the answer comes on the downlink (no more SR rounds). */
			const bool done = tx == 0 && !sent->control_pending &&
					  !(sent->retx && sent->retx->armed && sent->retx->queued) &&
					  (setup->status_only || sent->submitted >= sent->length);
			if (done) setup->stop_dry = false;
			/* One grant per SR, the next ones for what our BSR reports. */
			if (done || (found && tx != 0) || missed >= raster_rows) break;
			continue;
		}
		if (rach_late(ue) && !fired && silent >= 2U) {	/* not a word about our missing PUSCH: a raster */
			ue->raster.grant = prior;
			ue->raster.subframe = (uint8_t)((setup->msg4_subframe + first) % 10U);
			ue->raster.left = raster_silent;
			break;
		}
		const bool hold = setup_hold(missed, fired, usable, nar_sent, rach_setup_open(setup));
		if (!hold && !usable && !nar_sent && (missed >= 2 || !explained) && rach_setup_open(setup)) {
			uint16_t checked[S3_LTE_FDD_UL_HARQ_PROCESSES] = {0};
			checked[delta % S3_LTE_FDD_UL_HARQ_PROCESSES] = (uint16_t)delta;
			unsigned seed, end = MIN(delta + setup_rephase_span, setup->limit), count = 0;
			struct esp_sdr_ul_grant next;
			bool moved = rach_scan_setup_seed(ue, setup, delta + 1U, end, checked, &next, &seed, &count);
			/* In a session, or before the bearer with bytes un-ACKed (stop_dry), a stop ends the loop: the caller SRs. */
			if (!moved && missed >= 2 && !rach_session_on(ue) &&
			    !(setup->stop_dry && setup->tx.acknowledged < setup->tx.length)) {
				moved = rach_scan_setup_seed(ue, setup, end + 1U, setup->limit, checked, &next, &seed,
							     &count);
			}
			if (!moved && missed >= 2) break;
			if (moved) {
				prior = next;
				if ((seed - delta) % 4U != 0) setup->known_grants = 0;
				remember_setup_grant(setup, (seed + 4U) % S3_LTE_FDD_UL_HARQ_PROCESSES, &prior);
				setup_rb_vote(&votes, &prior);
				delta = seed;
				missed = 0;
				unsent = 0;
				nar = seed;
				nar_base = setup_nar_base(&setup->tx, (seed + 4U) % S3_LTE_FDD_UL_HARQ_PROCESSES,
							  next.ndi);
			}
		}
	}
	rach_clear_setup_stage();
	if (raster) ue->raster.left = setup->last_grant > first ? raster_silent : ue->raster.left - 1U;
	if (setup->ta_on) {
		/* Drop padding blocks, or an un-ACKed one makes s3_lte_srb1_queue() refuse the next PDU (-EBUSY). */
		s3_lte_srb1_drop_padding(&setup->tx);
	}
}

/* Another SR round is due: at most setup_retry_rounds, none after setup_retry_idle rounds without a new ACKed byte. */
bool rach_retry_due(bool on, unsigned rounds, unsigned idle, size_t acked, size_t length)
{
	return on && acked < length && rounds < setup_retry_rounds && idle < setup_retry_idle;
}

/* Send loop to limit; as a NAS reply (retime) it follows the CP drift and ends once all stayed ACKed. */
void rach_send_more(struct lte_ue *ue, struct rach_setup_uplink *setup, struct esp_sdr_ul_grant grant,
		    unsigned seed, unsigned limit)
{
	setup->known_grants = 0;
	setup->limit = limit;
	setup->retime = true;
	rach_send_staged_setup(ue, setup, grant, seed);
	setup->retime = false;
}

SDR_NOINLINE void rach_probe_staged_setup(struct lte_ue *ue, struct rach_setup_uplink *setup,
					      const uint8_t *msg4, size_t length, int ack_repeat)
{
	if (ue->knock.trying) return;	/* A knock try never nests a session (dl_state is in use). */
	memset(&ue->attempt, 0, sizeof(ue->attempt));
	lte_note(ue, LTE_NOTE_MSG4);
	struct esp_sdr_rrc_setup_sr sr;
	int rc = esp_sdr_msg4_setup_request(msg4, length, setup->options->ccch, &sr);
	if (rc != 1) {
		lte_print(ue, "rach_msg3: SRB1 setup config result=%d", rc);
		lte_note_sub(ue, LTE_NOTE_SETUP_UNSUPPORTED, rc);
		return;
	}
	int size = s3_softsim_prepare_attach(sr.transaction, true, setup->pdcp,
					     sizeof(setup->pdcp));
	if (size < 0) {
		lte_print(ue, "rach_msg3: staged PUSCH no SRB1 payload (%d)", size);
		lte_note_sub(ue, LTE_NOTE_NO_PAYLOAD, size);
		return;
	}
	setup->tx = (struct s3_lte_srb1_tx){
		.pdcp = setup->pdcp, .length = size, .report_buffer = true,
		.logical_channel_group = sr.srb1_lcg,
	};
	setup->cqi_present = sr.cqi_present;
	setup->cqi_pmi_index = sr.cqi_pmi_index;
	setup->ri_present = sr.ri_present;
	setup->ri_index = sr.ri_index;
	setup->msg4_sfn = -1;
	setup->limit = setup_grant_limit;
	if (setup->options->frame_start) {
		int64_t frame = (int64_t)setup->msg4_cycle -
				(int64_t)setup->msg4_subframe * cycles_per_subframe;
		long elapsed = lround((frame - (int64_t)setup->options->frame_start) /
				      (10.0 * cycles_per_subframe));
		setup->msg4_sfn = (int)((setup->options->sfn + elapsed) & 1023U);
	}
	struct esp_sdr_ul_grant grant;
	unsigned seed;
	bool sent = false;
	setup->stop_dry = sr.sr_present;
	if (ack_repeat >= 0 && !ue->raster.left) {
		unsigned first = (unsigned)ack_repeat + post_ack_first_grant;
		unsigned end = (unsigned)ack_repeat + post_ack_last_grant;
		if (rach_find_setup_seed(ue, setup, first, end, &grant, &seed)) {
			rach_send_staged_setup(ue, setup, grant, seed);
			sent = true;
		}
	}
	if (!sent && !ue->raster.left) {
		/* The eNodeB grants the C-RNTI from Msg4 + 1..7 without an SR; the only way when rach_request_sr() cannot. */
		const unsigned wait = rach_late(ue) ? 24U : sr.sr_present && sr.index <= 14U ? 64U : 128U;
		if (rach_find_setup_seed(ue, setup, 2U, wait, &grant, &seed)) {
			rach_send_staged_setup(ue, setup, grant, seed);
			sent = true;
		}
	}
	/* No usable grant yet, or SetupComplete not all PHICH-ACKed (the eNodeB's grants can run out mid-reply): SR. */
	for (unsigned rounds = 0, idle = 0;
	     rach_retry_due(setup->stop_dry, rounds, idle, setup->tx.acknowledged, setup->tx.length); rounds++) {
		const size_t acked = setup->tx.acknowledged;
		const int at = rach_request_sr(ue, setup->options, setup->rar, setup->msg4_subframe,
					       setup->msg4_cycle, msg4, length);
		if (at < 0) break;
		if (rach_find_sr_seed(ue, setup, (unsigned)at, &grant, &seed)) {
			rach_send_more(ue, setup, grant, seed, seed + setup_retry_grants);
			sent = true;
		}
		/* A late eNodeB grants once per SR, in a subframe not known yet: all the rounds to meet it. */
		if (sent || !rach_late(ue)) idle = setup->tx.acknowledged > acked ? 0 : idle + 1;
	}
	/* The rounds gave up with bytes un-ACKed: scan on to Msg4 + 500. */
	const bool gave_up = setup->stop_dry && sent && setup->tx.acknowledged < setup->tx.length;
	setup->stop_dry = false;
	const unsigned now = (unsigned)((sdr_cycles64() - setup->msg4_cycle) / cycles_per_subframe);
	if (gave_up && now + 2U < setup_grant_limit &&
	    rach_find_setup_seed(ue, setup, now + 2U, setup_grant_limit, &grant, &seed)) {
		rach_send_more(ue, setup, grant, seed, setup_grant_limit);
	}
	if (sent) {
		ue->facts.setup_submitted = (uint16_t)setup->tx.submitted;
		ue->facts.setup_acked = (uint16_t)setup->tx.acknowledged;
		ue->facts.setup_total = (uint16_t)setup->tx.length;
	}
	bool listen = sent && setup->tx.submitted > 0;
	if (listen) rach_dl_session(ue, setup, msg4, length);
	/* All output after the radio work: USB writes inside it cost grant slots. */
	if (!sent) {
		lte_print(ue, "lte: no uplink grant after Msg4");
		lte_note_sub(ue, LTE_NOTE_NO_SEED, setup->seed_scans);
	}
	const struct s3_lte_bearer *bearer = s3_softsim_bearer();
	if (listen && bearer) {
		lte_print(ue, "lte: bearer ip=%u.%u.%u.%u dns=%u.%u.%u.%u", bearer->ipv4[0], bearer->ipv4[1],
			  bearer->ipv4[2], bearer->ipv4[3], bearer->dns[0], bearer->dns[1], bearer->dns[2], bearer->dns[3]);
	}
	if (listen) lte_facts_session(ue);
	memset(ue->dl_state, 0, sizeof(*ue->dl_state));
}
