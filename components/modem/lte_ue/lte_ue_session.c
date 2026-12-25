/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The DL session: knock, DL record/status/resend/send/queue/reply/query, listen loop. */
#include <errno.h>
#include <math.h>
#include <string.h>

#include "lte_ue_priv.h"

/* SRB1's RLC resend record (DRAM: RTC slow memory is full); keeps one reply back in the unused store slot. */
static uint8_t srb1_prev[40];

struct rach_session session;
/* Hold mode: packet 0 is polled every dl_hold_poll_ms. */
static bool hold_poll;
enum { dl_hold_poll_ms = 20 };

static unsigned rach_after_msg4(uint64_t msg4_cycle)
{
	return (unsigned)((sdr_cycles64() - msg4_cycle) / cycles_per_subframe);
}

/* A session runs (queries > 1 and query 0 started). */
bool rach_session_on(struct lte_ue *ue)
{
	return session.s.started;
}

/* The listen end, ms after Msg4: the session's once it runs, else the caller's. */
static unsigned rach_session_end(struct lte_ue *ue, unsigned end)
{
	return rach_session_on(ue) ? s3_lte_session_end(&session.s) : end;
}

/* When the session's next query starts, 0 none: an SRB1 reply owed then goes before it. */
static unsigned rach_next_query(struct lte_ue *ue)
{
	return rach_session_on(ue) && session.s.due ? MAX(session.s.due, session.s.reply_to) : 0U;
}

/* A HARQ copy (same process, NDI, TBS within dl_copy_ms) of a block already decoded OK is skipped. */
static bool rach_dl_copy(const struct esp_sdr_dl_assignment *info)
{
	for (unsigned i = 0; i < ARRAY_SIZE(session.copy); i++) {
		const __typeof__(session.copy[0]) *c = &session.copy[i];
		if (c->delta && session.copy_at - c->delta <= dl_copy_ms && c->pid == info->harq_pid &&
		    c->ndi == info->ndi && c->tbs == info->tbs) return true;
	}
	return false;
}

/* Downlink catch (hold mode). Pins: after a send loop with our NACK STATUS the eNodeB resends the PDU 8 ms
 * after the loop's last row, 5 copies 8 ms apart; looks pinned at +16, +24, +33, +41, no send before them.
 * Window: after a send loop or a resume, catch_ms of looks (the least recently seen phase of the next 3
 * subframes) before any send; a DRB PDU decoded in it ends it and our STATUS goes at once. */
enum { catch_ms = 40, catch_dry = 2 };
static struct {
	uint16_t base;		/* the loop's last send row, ms after Msg4 */
	uint16_t until;		/* the window's end, 0: none */
	uint16_t last_tx;	/* setup->last_tx at the last loop end seen */
	uint8_t left;		/* pinned looks still ahead */
	bool lone;		/* in the window's own STATUS send */
	bool cut;		/* a send site resumed: its loop ends after the seed row */
	bool after;		/* the window of that resume opens at the loop's end */
	bool resumed;		/* a resume seen: resume_tx is valid */
	uint8_t dry;		/* resumes in a row with no row sent between */
	uint16_t resume_tx;	/* setup->last_tx at the last resume */
	uint16_t seen[8];	/* the last capture of each phase */
} pin;
static const uint8_t pin_ms[] = {41, 33, 24, 16};	/* by pin.left - 1 */

static void rach_pin(const struct rach_setup_uplink *setup)
{
	pin.base = (uint16_t)setup->last_tx;
	pin.left = ARRAY_SIZE(pin_ms);
	pin.until = 0;
}

static bool rach_pinned(unsigned now)
{
	while (pin.left && now > (unsigned)pin.base + pin_ms[pin.left - 1U]) pin.left--;
	return pin.left != 0;
}

static bool rach_window(unsigned now)
{
	if (pin.until && now >= pin.until) pin.until = 0;
	return pin.until != 0;
}

/* No send of ours starts at now: pins ahead, or the window open. */
static bool rach_quiet(unsigned now)
{
	return rach_pinned(now) || rach_window(now);
}

/* A send loop ended (resume false: only if it sent a row), or a re-access resumed: open the window. */
static void rach_catch_open(const struct rach_setup_uplink *setup, bool resume)
{
	if (s3_softsim_udp()->state == S3_LTE_UP_IDLE) return;
	const bool row = setup->last_tx != pin.last_tx, after = pin.after;
	pin.last_tx = setup->last_tx;
	if (resume) {
		pin.dry = pin.resumed && setup->last_tx == pin.resume_tx ? (uint8_t)MIN(pin.dry + 1U, UINT8_MAX) : 0U;
		pin.resumed = true;
		pin.resume_tx = setup->last_tx;
		if (pin.dry >= catch_dry) {	/* the bound: no window, the site sends on */
			return;
		}
	} else {
		pin.cut = pin.after = false;
	}
	const unsigned now = rach_after_msg4(setup->msg4_cycle);
	if (pin.lone || (!resume && !row && !after) || rach_pinned(now)) return;
	pin.until = (uint16_t)(now + catch_ms);
}

/* A send loop from its seed grant, at most budget subframes. A re-access grant with a
 * window owed: the seed row only. */
static void rach_send_loop(struct lte_ue *ue, struct rach_setup_uplink *setup, struct rach_dl_state *dl,
			   struct esp_sdr_ul_grant grant, unsigned seed, unsigned budget)
{
	setup->catch_cut = pin.cut;
	pin.cut = false;
	rach_send_more(ue, setup, grant, seed, setup->catch_cut ? seed : seed + budget);
	setup->catch_cut = false;
}

static unsigned rach_catch_step(unsigned delta)
{
	unsigned best = delta;
	for (unsigned t = delta + 1U; t < delta + 3U; t++) {
		if ((uint16_t)(delta - pin.seen[t & 7U]) > (uint16_t)(delta - pin.seen[best & 7U])) best = t;
	}
	return best;
}

/* Hold mode: SR and CQI follow the Reconfiguration's physicalConfigDedicated; after an SR without a seed
 * the next one uses the other config (Msg4 / Reconfiguration). */
static struct {
	uint8_t other;		/* the SR goes on the other config next */
	uint16_t last_at;	/* the last SR and whether it brought a seed */
	bool last_sent, last_seed;
} hold_sr;

static int rach_sr(struct lte_ue *ue, struct rach_setup_uplink *setup, const uint8_t *msg4, size_t length)
{
	const struct s3_lte_ded *d = s3_softsim_ded();
	if (d && d->cqi) {
		setup->cqi_present = true;
		setup->cqi_pmi_index = d->cqi_pmi_index;
		setup->ri_present = d->ri;
		setup->ri_index = d->ri_index;
	}
	const bool ded = d && d->sr && setup->msg4_sfn >= 0;
	if (ded && hold_sr.last_sent && !hold_sr.last_seed) hold_sr.other ^= 1U;
	const bool use = ded && !hold_sr.other;
	const uint16_t tti0 = (uint16_t)(setup->msg4_sfn >= 0 ? 10U * (unsigned)setup->msg4_sfn + setup->msg4_subframe : 0xffffU);
	const int sr = use ? rach_request_sr_ded(ue, setup->options, setup->rar, setup->msg4_subframe, tti0,
						 setup->msg4_cycle, d->sr_resource, d->sr_index) :
			     rach_request_sr(ue, setup->options, setup->rar, (int)setup->msg4_subframe, setup->msg4_cycle,
					     msg4, length);
	if (sr >= 0) {
		hold_sr.last_at = (uint16_t)sr;
		hold_sr.last_sent = true;
		hold_sr.last_seed = false;
	}
	return sr;
}

void rach_hold_sr_seed(unsigned seed)
{
	if (!hold_sr.last_sent || hold_sr.last_seed || seed < hold_sr.last_at + 2U ||
	    seed > hold_sr.last_at + 42U) {
		return;
	}
	hold_sr.last_seed = true;
}

/* Our DRB STATUS (up to 2 NACKs) on the DRB transmitter when the receiver has news: the query's tail, or
 * first on a resume (so the eNodeB's poll timer stops). */
static void rach_session_status(struct s3_lte_srb1_tx *tx, bool resume)
{
	const struct s3_lte_up_rlc_rx *rx = &s3_softsim_udp()->rx;
	const bool first = resume || (tx->control_pending && tx->tail_again);
	if (!rx->status_needed && !rx->partial && rx->high == rx->vr_r && (int)rx->vr_r == MAX(rx->sent_ack_sn, 0)) {
		return;
	}
	const int n = s3_softsim_udp_status(session.tail, dl_drb_status_bytes);
	if (n <= 0 || s3_lte_srb1_control(tx, session.tail, (size_t)n) != 0) return;
	session.tail_size = (uint8_t)n;
	if (first) tx->tail_again = true;
	else tx->control_last = true;
}

/* The current query fully sent: start the knock's answer timer and the session record. */
static void rach_query_done(const struct rach_setup_uplink *setup, struct rach_dl_state *dl,
			    const struct s3_lte_srb1_tx *tx)
{
	if (!tx->length || tx->submitted < tx->length) return;
	dl->query_sent = true;
	s3_lte_session_sent(&session.s, s3_softsim_udp()->query, rach_after_msg4(setup->msg4_cycle));
}

static struct dl_tx_event *rach_srb1_event(struct rach_dl_state *dl)
{
	for (unsigned i = dl->tx_count; i-- > 0;) {
		if (dl->tx[i].auth != S3_LTE_REPLY_UDP_DNS && dl->tx[i].queued == 0) return &dl->tx[i];
	}
	return NULL;
}

static unsigned rach_unacked(const struct s3_lte_srb1_tx *tx)
{
	return tx->length > tx->acknowledged ? (unsigned)(tx->length - tx->acknowledged) : 0U;
}

/* enum ac_gate: the Attach Complete is all submitted: the gate starts. */
static void rach_ac_start(struct lte_ue *ue, const struct rach_setup_uplink *setup, struct rach_dl_state *dl)
{
	if (ue->attach_gate.state != ac_none) return;
	const struct dl_tx_event *ev = rach_srb1_event(dl);
	const unsigned now = rach_after_msg4(setup->msg4_cycle);
	ue->attach_gate.state = ac_wait;
	ue->attach_gate.end = (uint16_t)(setup->tx.next_sequence & 1023U);
	ue->attach_gate.sends = ev ? ev->sends : 0;
	ue->attach_gate.t0 = (uint16_t)now;
	ue->attach_gate.until = (uint16_t)(now + ac_listen_ms);
}

static void rach_ac_status(struct lte_ue *ue, const struct s3_lte_srb1_rx_result *r)
{
	if (ue->attach_gate.state != ac_wait && ue->attach_gate.state != ac_capped && ue->attach_gate.state != ac_lost) return;
	ue->attach_gate.heard += ue->attach_gate.heard < UINT8_MAX;
	if (r->status.nacks || (((unsigned)r->status.ack_sn - ue->attach_gate.end) & 1023U) >= 512U) return;
	ue->attach_gate.state = ue->attach_gate.state == ac_wait ? ac_acked : ac_late;
}

/* ms after Msg4 (+ round cycles) of an event's low 32-bit cycle count; uses the 64-bit clock past the wrap. */
static unsigned rach_cycle_ms(uint64_t msg4_cycle, uint32_t event, unsigned round)
{
	const uint64_t now = sdr_cycles64();
	if (now - msg4_cycle < (uint64_t)17000U * cycles_per_subframe || event == (uint32_t)msg4_cycle) {
		return (event - (uint32_t)msg4_cycle + round) / cycles_per_subframe;
	}
	const uint64_t at = now - (uint32_t)((uint32_t)now - event);
	return (unsigned)((at - msg4_cycle + round) / cycles_per_subframe);
}

static SDR_NOINLINE int rach_knock_seed(struct lte_ue *ue, struct rach_setup_uplink *setup,
				      struct esp_sdr_ul_grant *grant, unsigned *seed)
{
	if (s3_lte_knock_anchor(&setup->msg4_cycle, setup->msg4_subframe, ue->knock.rar_cycle,
				ue->knock.rar_subframe, cycles_per_subframe) != 0) return -2;
	ue->ul_grant_cp_drift = 0;
	/* Rounded: the Msg3 target is TA (and the offsets) ahead of its subframe. */
	const unsigned msg3 = rach_cycle_ms(setup->msg4_cycle, ue->knock.msg3, cycles_per_subframe / 2U);
	const bool found = rach_find_setup_seed(ue, setup, msg3 + 3U, msg3 + knock_seed_ms, grant, seed);
	return found ? (int)(*seed - msg3) : -1;
}

/* A held link may knock up to hold_knock_stops times (the eNodeB drops our uplink ~1.92 s after each RACH) */
enum { hold_knock_stops = 16 };
static unsigned knock_stops(const struct lte_ue *ue)
{
	const unsigned n = ue->knock.stops;
	return n < hold_knock_stops ? MIN(n, S3_LTE_KNOCK_SESSION_STOPS - 1U) : n;
}

/* The timer started with the PUSCH at pusch; its own command is not answered. */
static struct s3_lte_ta ta_start(unsigned pusch, unsigned deadline)
{
	return (struct s3_lte_ta){.ref = pusch + 3U, .row_at = pusch + 3U + S3_LTE_TA_SPAN, .deadline = deadline};
}

/* One knock stop: a seed search (a grant means the eNodeB is alive), else up to dl_cfg.knock tries of
 * PRACH + Msg3 {C-RNTI CE, short BSR} with contention check. A grant resumes the session: time base
 * re-anchored, HARQ flushed with un-ACKed RLC data re-offered, the RAR's TA applied. Radio state needs no
 * restore. Returns true with grant and seed for the caller's pending send. */
static SDR_NOINLINE bool rach_knock_stop_run(struct lte_ue *ue, struct rach_setup_uplink *setup,
					   struct rach_dl_state *dl, unsigned live_from,
					   struct esp_sdr_ul_grant *grant, unsigned *seed)
{
	ue->knock.stops++;
	unsigned tries = 0;
	ue->knock.failed = true;
	struct s3_lte_up *up = s3_softsim_udp();
	/* A send site may hold the DRB's transmitter in setup->tx. */
	const bool swapped = setup->tx.lcid != 0;
	uint8_t bsr;
	(void)s3_lte_srb1_pending(&setup->tx, &bsr);	/* the knocking site's BSR, for the marker */
	dl->noseed_run = 0;
	if (rach_find_setup_seed(ue, setup, live_from, live_from + knock_seed_ms, grant, seed)) {
		ue->knock.failed = false;
		return true;
	}
	struct rach_options *options = ue->knock.options;
	if (!options) return false;
	uint8_t request[ESP_SDR_MSG3_CCCH_BYTES];
	memcpy(request, options->ccch, sizeof(request));
	const uint16_t rnti = setup->rar->temp_crnti;
	const uint8_t marker[ESP_SDR_MSG3_CCCH_BYTES] = {S3_LTE_KNOCK_MARKER, (uint8_t)(rnti >> 8),
							 (uint8_t)rnti, bsr};
	memcpy(options->ccch, marker, sizeof(marker));
	ue->knock.trying = true;
	int got = -1;
	unsigned msg3 = 0, first_msg3 = 0;
	while (got < 0 && tries < knock_tries) {
		const unsigned begin = rach_after_msg4(setup->msg4_cycle);
		/* No try starts past the session end (keeps the stop inside the 32-bit cycle span). */
		if (tries && rach_session_on(ue) && begin >= s3_lte_session_end(&session.s)) break;
		/* Try 1 of a session's stop syncs by one capture. */
		ue->knock.fast = rach_session_on(ue) && !tries;
		ue->knock.base = setup->msg4_cycle;
		ue->knock.base_subframe = (uint8_t)(setup->msg4_subframe % 10U);
		tries++;
		ue->knock.fired = false;
		(void)rach_run(ue, options);
		got = ue->knock.fired ? rach_knock_seed(ue, setup, grant, seed) : -1;
		if (ue->knock.fired) {
			msg3 = rach_cycle_ms(setup->msg4_cycle, ue->knock.msg3, cycles_per_subframe / 2U);
			if (!first_msg3) first_msg3 = msg3;
		}
	}
	ue->knock.trying = ue->knock.fast = false;
	memcpy(options->ccch, request, sizeof(request));
	if (got < 0) return false;
	ue->knock.failed = false;
	s3_lte_srb1_knocked(&setup->tx);
	s3_softsim_udp_knocked();	/* the other transmitter, swapped or not */
	struct s3_lte_srb1_tx *const drb_tx = swapped ? &setup->tx : &up->tx;
	if (rach_session_on(ue) && !(swapped && setup->status_only)) rach_session_status(drb_tx, true);
	/* The eNodeB resends its pending SRB1 PDU every 46 ms after the revival: our SRB1 STATUS goes first. */
	if (!swapped && (dl->rx.rlc.vr_r || dl->rx.rlc.vr_h)) {
		uint8_t pdu[S3_LTE_SRB1_CONTROL_BYTES];
		const int n = s3_lte_rlc_am_status(&dl->rx.rlc, pdu, sizeof(pdu));
		if (n > 0) (void)s3_lte_srb1_control(&setup->tx, pdu, (size_t)n);
	}
	ue->knock.rar_copy = *setup->rar;
	ue->knock.rar_copy.timing_advance = ue->knock.ta;
	setup->rar = &ue->knock.rar_copy;
	/* The TA timer restarts at the first Msg3 the eNodeB may have heard (early is the safe side). */
	if (setup->ta_on) setup->ta = ta_start(msg3, first_msg3 + S3_LTE_TA_TIMER);
	ue->knock.owed = true;
	return true;
}

static bool rach_knock_stop(struct lte_ue *ue, struct rach_setup_uplink *setup,
			    struct rach_dl_state *dl, unsigned live_from,
			    struct esp_sdr_ul_grant *grant, unsigned *seed)
{
	const bool resumed = rach_knock_stop_run(ue, setup, dl, live_from, grant, seed);
	if (resumed) rach_catch_open(setup, true);
	return resumed;
}

/* A knock stop can still come. */
static bool rach_knock_left(struct lte_ue *ue, const struct rach_setup_uplink *setup)
{
	return s3_lte_knock_left(knock_stops(ue), rach_after_msg4(setup->msg4_cycle), rach_session_end(ue, S3_LTE_WINDOW_MAX));
}

/* The hole wait applies only before the TA deadline less one full send. */
static bool rach_knock_hole(struct lte_ue *ue, const struct rach_setup_uplink *setup, unsigned now)
{
	return s3_lte_up_knock_held(s3_softsim_udp(), now, ue->g1.hole_at, setup->ta.deadline, ue->g1.send_max);
}

/* An SR of a send site brought no seed grant. 0: no knock due or gated; 1: seed grant (grant, seed) for the
 * site's send; -1: none (the site leaves its SR loop). */
static int rach_knock_miss(struct lte_ue *ue, struct rach_setup_uplink *setup,
			   struct rach_dl_state *dl, struct esp_sdr_ul_grant *grant, unsigned *seed)
{
	if (dl->noseed_run < UINT8_MAX && ++dl->noseed_run == 2 && dl->noseed2 < UINT8_MAX) dl->noseed2++;
	const unsigned now = rach_after_msg4(setup->msg4_cycle);
	if (!s3_lte_knock_due(knock_stops(ue), s3_softsim_bearer() != NULL, dl->noseed_run, now,
			      rach_session_end(ue, S3_LTE_WINDOW_MAX))) {
		return 0;
	}
	if (rach_knock_hole(ue, setup, now)) return 0;
	if (rach_knock_stop(ue, setup, dl, now + 2U, grant, seed)) {
		if (pin.until) {	/* The seed row first, the window at the loop's end */
			pin.until = 0;
			pin.cut = pin.after = true;
		}
		return 1;
	}
	return -1;
}

static void rach_dl_nas_event(struct rach_dl_state *dl, const struct s3_lte_nas_dl *msg,
			      uint8_t auth, int reply)
{
	if (dl->nas_count == dl_nas_events) return;
	struct dl_nas_event *ev = &dl->nas[dl->nas_count++];
	*ev = (struct dl_nas_event){
		.reply = (int16_t)CLAMP(reply, INT16_MIN, INT16_MAX), .type = msg->type, .auth = auth,
		.integrity = msg->integrity, .cause = msg->cause,
	};
}

/* Capture and decode C-RNTI subframes until after_msg4 end, or until a NAS PDU waits (stop_on_nas).
 * Each capture's CP lock corrects msg4_cycle. Nothing may be staged for transmission. */
static SDR_NOINLINE void rach_dl_status(struct lte_ue *ue, struct rach_setup_uplink *setup,
				      struct rach_dl_state *dl, const uint8_t *msg4, size_t length,
				      bool drb);
static void rach_dl_udp(struct lte_ue *ue, struct rach_setup_uplink *setup,
			struct rach_dl_state *dl, const uint8_t *msg4, size_t length);

/* rach_dl_status, then the catch window; drb: on the DRB's transmitter, swapped in for the send. */
static void rach_status_send(struct lte_ue *ue, struct rach_setup_uplink *setup, struct rach_dl_state *dl,
			     const uint8_t *msg4, size_t length, bool drb)
{
	const unsigned from = rach_after_msg4(setup->msg4_cycle), stops = ue->knock.stops;
	if (drb) s3_softsim_udp_swap(&setup->tx);
	rach_dl_status(ue, setup, dl, msg4, length, drb);
	if (drb) s3_softsim_udp_swap(&setup->tx);
	/* The longest one without a knock sets the knock release margin (rach_knock_hole). */
	const unsigned ms = rach_after_msg4(setup->msg4_cycle) - from;
	if (ue->knock.stops == stops && ms < 10000U) ue->g1.send_max = (uint16_t)MAX(ms, ue->g1.send_max);
	rach_catch_open(setup, false);
}

/* The AM entity owes a STATUS no NAS reply will carry; a gap younger than t-Reordering waits for HARQ copies.
 * Without our STATUS the eNodeB resends only the first byte of a missed PDU every ~51 ms. */
static unsigned rach_status_slots(void)
{
	return s3_softsim_udp()->watch ? dl_status_events : dl_status_events_before_query;
}

/* A session's DRB STATUS sends from query 1 on take no slot. */
static bool rach_status_spare(bool drb)
{
	return drb && s3_softsim_udp()->query > 0;
}

static bool rach_dl_status_due(struct lte_ue *ue, const struct rach_dl_state *dl, unsigned delta, bool drb)
{
	if (dl->status_count >= rach_status_slots() && !rach_status_spare(drb)) return false;
	const bool drb_due = s3_softsim_udp_status_due(delta);
	if (drb ? !drb_due : !dl->rx.rlc.status_needed && !dl->rx.rlc.held) return false;
	if (!drb && dl->rx.rlc.held &&
	    delta < dl->gap_since + (unsigned)dl_t_reordering_ms) {
		return false;
	}
	if (dl->rx.pdus && !(drb && s3_lte_up_hold(s3_softsim_udp(), delta, rach_next_query(ue)))) return false;
	return !dl->status_at || delta >= dl->status_at + (unsigned)setup_status_ms;
}

/* Aim the next slots captures at the eNodeB's HARQ grid of the DRB loop seeded at seed. */
static void rach_dl_aim(struct rach_dl_state *dl, int seed, unsigned slots)
{
	/* None in a session (5 ms capture grid instead). */
	if (seed < 0 || !s3_lte_up_watching(s3_softsim_udp())) return;
	dl->aim_base = (uint16_t)seed;
	dl->aim_left = (uint8_t)slots;
	dl->aim_round++;
}

/* Resend the NACKed AMD PDUs on the DRB transmitter: SR, seed grant, staged loop, P = 1 on the last; open until
 * PHICH ACK or the dl_resend_grants budget ends. */
static SDR_NOINLINE void rach_dl_resend(struct lte_ue *ue, struct rach_setup_uplink *setup,
				      struct rach_dl_state *dl, const uint8_t *msg4, size_t length)
{
	struct s3_lte_srb1_tx *tx = &setup->tx;
	int sr = -1, seed = -1;
	s3_softsim_udp_swap(tx);
	/* An ACKed block is done: a new grant whose NDI matches it must carry the resend. */
	s3_lte_srb1_drop_acked(tx);
	s3_lte_srb1_resend_arm(tx, true);
	setup->no_ta_hold = s3_lte_up_watching(s3_softsim_udp());
	for (unsigned attempt = 0; attempt < 2U; attempt++) {
		sr = rach_sr(ue, setup, msg4, length);
		if (sr < 0) break;
		struct esp_sdr_ul_grant grant;
		unsigned first;
		if (!rach_find_sr_seed(ue, setup, (unsigned)sr, &grant, &first)) {
			const int knocked = rach_knock_miss(ue, setup, dl, &grant, &first);
			if (knocked < 0) break;
			if (knocked == 0) continue;
		}
		dl->noseed_run = 0;
		seed = (int)first;
		rach_send_loop(ue, setup, dl, grant, first, dl_resend_grants);
		break;
	}
	setup->no_ta_hold = false;
	rach_query_done(setup, dl, tx);
	s3_lte_srb1_resend_arm(tx, false);
	s3_softsim_udp_swap(tx);
	s3_softsim_udp_resend_done();
	rach_dl_aim(dl, seed, dl->polled ? dl_aim_query : dl_aim_status);
	dl->polled = 0;
}

static void rach_dl_send(struct lte_ue *ue, struct rach_setup_uplink *setup,
			 struct rach_dl_state *dl, const uint8_t *msg4, size_t length,
			 struct dl_tx_event *ev);
static SDR_NOINLINE void rach_session_query(struct lte_ue *ue, struct rach_setup_uplink *setup,
					  struct rach_dl_state *dl, const uint8_t *msg4, size_t length,
					  bool next);

/* After a resume: SRB1 bytes not yet PHICH-ACKed go out on their reply's event. True when it sent. */
static SDR_NOINLINE bool rach_knock_owed(struct lte_ue *ue, struct rach_setup_uplink *setup,
				       struct rach_dl_state *dl, const uint8_t *msg4, size_t length)
{
	struct dl_tx_event *ev = rach_srb1_event(dl);
	if (!ev || !rach_unacked(&setup->tx)) return false;
	rach_dl_send(ue, setup, dl, msg4, length, ev);
	bool query = false;
	for (unsigned i = 0; i < dl->tx_count; i++) query |= dl->tx[i].auth == S3_LTE_REPLY_UDP_DNS;
	if (ev->auth == S3_LTE_REPLY_ATTACH_COMPLETE && ev->sent == ev->total && !query && !dl->udp_at) {
		dl->udp_at = (uint16_t)(rach_after_msg4(setup->msg4_cycle) + dl_udp_wait_ms);
		rach_ac_start(ue, setup, dl);
	}
	return true;
}

/* Before the bearer: resend the last SRB1 reply when bytes lack a PHICH ACK setup_retry_listen_ms after its
 * last send (at most setup_retry_listens times per attempt). */
static bool rach_retry_listen(struct lte_ue *ue, const struct rach_setup_uplink *setup, struct rach_dl_state *dl)
{
	if (s3_softsim_bearer() || !rach_srb1_event(dl) || !rach_unacked(&setup->tx) ||
	    dl->rx.pdus || ue->attempt.listens >= setup_retry_listens ||
	    rach_after_msg4(setup->msg4_cycle) < ue->attempt.retry_at) return false;
	ue->attempt.listens++;
	return true;
}

/* Before the DNS query: one repair pass when an SRB1 block is open or the record owes a resend. */
static void rach_repair(struct lte_ue *ue, struct rach_setup_uplink *setup, struct rach_dl_state *dl,
			const uint8_t *msg4, size_t length)
{
	struct s3_lte_srb1_tx *tx = &setup->tx;
	struct dl_tx_event *ev = rach_srb1_event(dl);
	if (!ev || tx->retx != &ue->srb1_retx) return;
	const unsigned bytes = s3_lte_srb1_requeue(tx, 1U);
	if (!bytes && !ue->srb1_retx.queued) return;
	s3_lte_srb1_drop_acked(tx);	/* a requeued block goes once, as the resend */
	s3_lte_srb1_resend_arm(tx, true);
	rach_dl_send(ue, setup, dl, msg4, length, ev);
	s3_lte_srb1_resend_arm(tx, false);
}

/* enum ac_gate: poll the Attach Complete (its last AMD PDU again with P = 1). False when no longer possible. */
static SDR_NOINLINE bool rach_ac_poll(struct lte_ue *ue, struct rach_setup_uplink *setup, struct rach_dl_state *dl,
				      const uint8_t *msg4, size_t length)
{
	struct s3_lte_srb1_tx *tx = &setup->tx;
	struct s3_lte_rlc_retx *r = &ue->srb1_retx;
	struct dl_tx_event *ev = rach_srb1_event(dl);
	const unsigned k = (ue->attach_gate.end - 1U - r->first_sn) & 1023U;
	if (!ev || tx->retx != r || k >= r->pdus || tx->submitted < tx->length) return false;
	ue->attach_gate.polls += ue->attach_gate.polls < UINT8_MAX;
	(void)s3_lte_srb1_requeue(tx, 1U);
	(void)s3_lte_rlc_retx_queue(r, (r->first_sn + k) & 1023U, k, 0, (unsigned)(r->start[k + 1] - r->start[k]), true);
	s3_lte_srb1_drop_acked(tx);
	s3_lte_srb1_resend_arm(tx, true);
	rach_dl_send(ue, setup, dl, msg4, length, ev);
	s3_lte_srb1_resend_arm(tx, false);
	ue->attach_gate.sends = ev->sends;
	ue->attach_gate.until = (uint16_t)(rach_after_msg4(setup->msg4_cycle) + ac_listen_ms);
	return true;
}

/* enum ac_gate while ac_wait: 1 listen on, 2 polled, 0 cap reached (link starts anyway), 3 dead link
 * (hold mode, no SRB1 STATUS ever heard: LTE_UE_ERR_NOT_CONFIRMED). */
static int rach_ac_gate(struct lte_ue *ue, struct rach_setup_uplink *setup, struct rach_dl_state *dl,
			const uint8_t *msg4, size_t length)
{
	const struct dl_tx_event *ev = rach_srb1_event(dl);
	const unsigned now = rach_after_msg4(setup->msg4_cycle);
	if (ev && ev->sends != ue->attach_gate.sends) {	/* a NACK's resend, a knock's owed bytes: listen from its end */
		ue->attach_gate.sends = ev->sends;
		ue->attach_gate.until = (uint16_t)(now + ac_listen_ms);
	}
	if (now < ue->attach_gate.until) return 1;
	const bool spent = ue->attach_gate.polls >= ac_polls || now - ue->attach_gate.t0 >= ac_cap_ms;
	if (!spent && rach_ac_poll(ue, setup, dl, msg4, length)) return 2;
	ue->attach_gate.state = !spent ? ac_lost : !ue->attach_gate.heard ? ac_dead : ac_capped;
	return ue->attach_gate.state == ac_dead ? 3 : 0;
}

/* Before the bearer, at the TA deadline D + abort_after_ms with nothing from the eNodeB since D: one live check
 * (SR, seed search). No grant: the try is dead and lte_ue_connect starts a new RACH. Once per D. */
static SDR_NOINLINE bool rach_abort_check(struct lte_ue *ue, struct rach_setup_uplink *setup, struct rach_dl_state *dl,
					  const uint8_t *msg4, size_t length)
{
	if (s3_softsim_bearer()) return false;
	const unsigned now = rach_after_msg4(setup->msg4_cycle);
	const unsigned d = setup->ta.deadline;
	if (!d || d == ue->attempt.checked) return false;
	if (now < d + abort_after_ms) return false;
	if (ue->attempt.alive >= d || setup->last_grant >= d || setup->last_tx >= d) return false;
	ue->attempt.checked = (uint16_t)d;
	const int sr = rach_sr(ue, setup, msg4, length);
	struct esp_sdr_ul_grant grant;
	unsigned seed;
	const unsigned from = sr >= 0 ? (unsigned)sr + 2U : now + 2U;
	if (rach_find_setup_seed(ue, setup, from, from + knock_seed_ms, &grant, &seed)) return false;
	ue->abort_run.dead = true;
	return true;
}

/* A link lasts as long as the eNodeB keeps it, its times are 16-bit ms after Msg4 (some int16_t): past link_ms_max
 * the origin moves on by link_ms_back, whole hyperframes, so every subframe, HARQ and SFN residue stays. The times
 * that still count move with it, the others become 0, none. An eNodeB heard since then gets all its knocks again. */
enum { link_ms_max = 25000, link_ms_back = 10240 };
static void rach_time_back(struct lte_ue *ue, struct rach_setup_uplink *setup, struct rach_dl_state *dl)
{
	struct s3_lte_up *up = s3_softsim_udp();
	uint32_t *const ta[] = {&setup->ta.ref, &setup->ta.seen_at, &setup->ta.fired_at, &setup->ta.row_at, &setup->ta.deadline};
	for (unsigned i = 0; i < ARRAY_SIZE(ta); i++) {
		*ta[i] = !setup->ta_on ? 0 : *ta[i] > link_ms_back ? *ta[i] - link_ms_back : *ta[i] != 0;
	}
	uint16_t *const at[] = {&session.s.t0, &session.s.due, &session.s.reply_to, &up->query_end};
	for (unsigned i = 0; i < ARRAY_SIZE(at); i++) *at[i] = *at[i] > link_ms_back ? *at[i] - link_ms_back : *at[i] != 0;
	memset(&pin, 0, sizeof(pin));
	memset(session.copy, 0, sizeof(session.copy));
	setup->last_tx = setup->last_grant = session.listen_to = ue->g1.hole_at = 0;
	dl->gap_since = dl->status_at = dl->status_count = dl->aim_left = 0;
	ue->srb1_retx.status_at = ue->srb1_retx.poll_at = up->retx.status_at = up->retx.poll_at = 0;
	up->rx.expect_at = up->rx.poll_at = up->rx.nack_at = up->rx.open_at = 0;
	if (ue->attempt.alive > link_ms_back) ue->knock.stops = 0;
	ue->attempt.alive = 0;
	setup->msg4_cycle += (uint64_t)link_ms_back * cycles_per_subframe;
}

static SDR_NOINLINE bool rach_dl_listen(struct lte_ue *ue, struct rach_setup_uplink *setup,
				      struct rach_dl_state *dl, unsigned end, bool stop_on_nas,
				      const uint8_t *msg4, size_t length)
{
	unsigned retry = 0, last_capture = 0;
	struct s3_lte_up *up = s3_softsim_udp();
	for (;;) {
		/* A packet lost to RLC for good, or the knocks used up: only a new link repairs that. */
		if (up->holes || ue->knock.stops >= hold_knock_stops) break;
		if (rach_session_on(ue) && rach_after_msg4(setup->msg4_cycle) > link_ms_max) {
			rach_time_back(ue, setup, dl);
			retry = last_capture = 0;
		}
		const bool wait = rach_session_on(ue) &&
				  s3_lte_up_hold(up, rach_after_msg4(setup->msg4_cycle), rach_next_query(ue));
		const bool pinned = rach_quiet(rach_after_msg4(setup->msg4_cycle));	/* No send of ours */
		/* An SRB1 NACK held in the hole wait goes once the wait ends. */
		const bool hole_now = s3_lte_up_hole_hold(up, rach_after_msg4(setup->msg4_cycle), ue->g1.hole_at);
		if (!pinned && ((rach_session_on(ue) && session.srb1_owed && !wait) ||
					 (ue->g1.srb1_owed && !hole_now && ue->srb1_retx.queued))) {
			session.srb1_owed = ue->g1.srb1_owed = false;
			s3_lte_srb1_resend_arm(&setup->tx, true);
			rach_dl_send(ue, setup, dl, msg4, length, rach_srb1_event(dl));
			s3_lte_srb1_resend_arm(&setup->tx, false);
			rach_catch_open(setup, false);
			continue;
		}
		if (!pinned && ue->knock.owed && !wait &&
		    !rach_knock_hole(ue, setup, rach_after_msg4(setup->msg4_cycle))) {
			ue->knock.owed = false;
			const bool sent = rach_knock_owed(ue, setup, dl, msg4, length);
			rach_catch_open(setup, false);
			if (sent) continue;
		}
		if (rach_retry_listen(ue, setup, dl)) {
			rach_dl_send(ue, setup, dl, msg4, length, rach_srb1_event(dl));
			continue;
		}
		if (dl->query_sent && !up->watch) (void)s3_lte_up_watch(up, rach_after_msg4(setup->msg4_cycle));
		if (rach_abort_check(ue, setup, dl, msg4, length)) return false;
		int64_t ahead = (int64_t)sdr_cycles64() - (int64_t)setup->msg4_cycle +
				(dl_capture_lead_us + dl_capture_ahead_us) * cycles_per_us;
		unsigned delta = ahead < 0 ? 1U : (unsigned)(ahead / cycles_per_subframe) + 1U;
		/* The hole wait: only our DRB NACK STATUS may send. */
		const bool hole = s3_lte_up_hole_hold(up, delta, ue->g1.hole_at);
		/* SRB1 PDUs wait while the DNS answer is pending (S3_LTE_UP_HOLD_MS, at most S3_LTE_UP_HOLD_MAX_MS). */
		const bool hold = s3_lte_up_hold(up, delta, rach_next_query(ue));
		if (stop_on_nas && dl->rx.pdus && !hold) return true;
		/* A failed block repeats 8 subframes later; in a session use a 5 ms grid (8 captures meet every phase of a
		 * 5-copy train). */
		const bool on = rach_session_on(ue);
		bool quiet = false;	/* A pinned look or a look of the window */
		if (ue->raster.left) delta = (delta + 9U) / 10U * 10U;	/* Msg4's subframe */
		else if (retry >= delta) delta = retry;
		else if (rach_pinned(delta)) delta = (unsigned)pin.base + pin_ms[--pin.left], quiet = true;
		else if (hole) delta = s3_lte_listen_next(delta, &ue->g1.covered);	/* Every HARQ phase */
		else if (ue->attach_gate.state == ac_wait) {	/* enum ac_gate: the STATUS train's two phases by turns */
			delta = s3_lte_up_next_aim(delta, setup->last_tx + 7U, ue->attach_gate.aim++, 0U);
		} else if (rach_window(delta)) {
			delta = rach_catch_step(delta);
			quiet = true;
		} else if (on && last_capture && delta > last_capture) {
			delta = last_capture + (delta - last_capture + 4U) / 5U * 5U;
		}
		retry = 0;
		const unsigned stop = rach_session_end(ue, end);
		if (delta > stop) break;
		if (rach_session_on(ue) && !s3_softsim_hold_keep()) break;	/* hold mode: the app is done (lte_ue_hold keep) */
		const struct s3_lte_srb1_tx *srb1 = &setup->tx;
		/* enum ac_gate: no first packet before the Attach Complete is acknowledged (or a cap). */
		if (dl->udp_at && ue->attach_gate.state == ac_wait) {
			const int gate = rach_ac_gate(ue, setup, dl, msg4, length);
			if (gate == 2) continue;
			if (gate == 3) return false;
		}
		if (!pinned && dl->udp_at && ue->attach_gate.state != ac_wait &&
		    (delta >= dl->udp_at || (!hold_poll && srb1->submitted == srb1->length &&
					     srb1->acknowledged + s3_lte_srb1_owed_bytes(srb1) >= srb1->length))) {
			dl->udp_at = 0;
			if (ue->attach_gate.state != ac_acked) rach_repair(ue, setup, dl, msg4, length);
			rach_dl_udp(ue, setup, dl, msg4, length);
			rach_catch_open(setup, false);
			continue;
		}
		const bool resend = s3_softsim_udp_resend_due();
		if (resend && !hole && !pinned) {
			rach_dl_resend(ue, setup, dl, msg4, length);
			rach_catch_open(setup, false);
			continue;
		}
		/* The next query once the previous one is sent and answered, or S3_LTE_SESSION_REPLY_MS after it. */
		if (!pinned && session.s.due && delta >= session.s.due) {
			const struct s3_lte_srb1_tx *q = &up->tx;
			const enum s3_lte_session_do act =
				s3_lte_session_next(&session.s, delta, q->submitted >= q->length ? S3_LTE_PREV_SENT :
						    q->submitted ? S3_LTE_PREV_PART : S3_LTE_PREV_NONE,
						    up->state == S3_LTE_UP_ANSWERED && !session.tail_nacked);
			if (act == S3_LTE_SESSION_QUERY || (act == S3_LTE_SESSION_FINISH && delta >= session.listen_to)) {
				rach_session_query(ue, setup, dl, msg4, length, act == S3_LTE_SESSION_QUERY);
				rach_catch_open(setup, false);
				continue;
			}
		}
		/* Between aimed rounds: the poll resend, else the DRB STATUS. */
		if (s3_lte_up_watching(up)) {
			if (!dl->aim_left || pinned || quiet) {
				if (!hole && !pinned && s3_lte_up_poll(up, delta) == 0) {
					dl->polled = 1;
					continue;
				}
				if (!pinned && rach_dl_status_due(ue, dl, delta, true)) {
					dl->last_delta = (uint16_t)delta;
					rach_status_send(ue, setup, dl, msg4, length, true);
					continue;
				}
			} else {
				delta = s3_lte_up_next_aim(delta, dl->aim_base, dl->aim_left, dl->aim_round);
				dl->aim_left--;
				if (delta > stop) break;
			}
		}
		dl->last_delta = (uint16_t)delta;
		uint64_t expected = setup->msg4_cycle + (uint64_t)delta * cycles_per_subframe;
		uint64_t at = expected - dl_capture_lead_us * cycles_per_us;
		int64_t wait_us = ((int64_t)at - (int64_t)sdr_cycles64()) / cycles_per_us;
		if (wait_us > 1500) sdr_sleep_us((int32_t)(wait_us - 1000));
		struct esp_sdr_rx_burst burst;
		uint64_t observed;
		int ret = sdr_cycles64() < at ?
			esp_sdr_rx_capture_at(ESP_SDR_RATE_16MSPS, ESP_SDR_SAMPLES_MAX, &burst, at, 3000,
					      &observed) : -ETIME;
		if (ret != 0) continue;
		pin.seen[delta & 7U] = (uint16_t)delta;
		last_capture = delta;
		int nominal = rach_fft_start(expected, observed);
		bool locked = false;
		int start = esp_sdr_dl_refine_cp_status(burst.words, (int)burst.count, nominal,
							ESP_SDR_DL_CP_WIDE_RADIUS, false, &locked);
		if (locked) {
			int32_t step = (int32_t)lround(CLAMP(start - nominal, -16, 16) *
						       LTE_DL_CYCLES_PER_SAMPLE);
			setup->msg4_cycle += step;
		}
		unsigned sf = (setup->msg4_subframe + delta) % 10U;
		if (locked && ue->raster.left) rach_track_cfo(ue, &burst, start, sf);
		struct esp_sdr_dl_assignment info;
		if (on) {
			session.copy_at = (uint16_t)delta;
			esp_sdr_dl_crnti_set_skip(rach_dl_copy);
		}
		const bool exact = quiet && !esp_sdr_dl_crnti_get_fast();
		if (exact) esp_sdr_dl_crnti_set_fast(ESP_SDR_DL_CRNTI_EXACT);
		int len = esp_sdr_dl_crnti_from_capture(burst.words, (int)burst.count, start, sf,
							setup->rar->temp_crnti, dl->tb, sizeof(dl->tb), &info);
		if (exact) esp_sdr_dl_crnti_set_fast(0);
		if (on) esp_sdr_dl_crnti_set_skip(NULL);
		if (len == -EALREADY) continue;	/* a HARQ copy of a block already decoded */
		if (info.format == 0) continue;	/* no DCI for us (or no control region) */
		ue->attempt.alive = (uint16_t)MIN(delta, UINT16_MAX);
		struct s3_lte_srb1_rx_result r = {.ta = -1};
		int demux = 0;
		bool piece = false;	/* DRB data decoded in the window */
		if (len > 0) {
			demux = s3_lte_srb1_rx_mac(&dl->rx, dl->tb, (size_t)len, &r);
			const unsigned heard = up->rx.pdus + up->status_pdus;
			const uint16_t pdus = up->rx.pdus;
			s3_softsim_udp_rx_mac(dl->tb, (size_t)len, delta); /* The DRB's LCID */
			if (up->rx.pdus != pdus && !s3_lte_up_hole(up)) pin.left = 0;	/* the re-sent PDU came whole */
			if (up->rx.pdus != pdus && rach_window(delta)) {
				piece = true;
				pin.until = 0;
			}
			if (up->rx.pdus + up->status_pdus != heard) dl->aim_left = 0; /* reply_watch */
			/* A DRB PDU with a hole in query 0's reply (re)starts the hole wait. */
			if (up->rx.pdus != pdus && s3_lte_up_watching(up) &&
			    s3_lte_up_hole(up)) {
				ue->g1.hole_at = (uint16_t)MIN(delta, up->query_end + (unsigned)(S3_LTE_UP_HOLE_CAP_MS -
											     S3_LTE_UP_HOLE_MS));
			}
			if (on) {
				session.copy[session.copy_next++ % ARRAY_SIZE(session.copy)] =
					(__typeof__(session.copy[0])){.delta = (uint16_t)delta, .tbs = info.tbs,
								      .pid = info.harq_pid, .ndi = info.ndi};
			}
			/* A TA-CE-only block re-phases the predictor. */
			if (setup->ta_on && demux == 0 && r.ta >= 0 && info.tbs <= 88) {
				s3_lte_ta_sighted(&setup->ta, delta, true);
			}
		} else {
			retry = delta + 8U;
		}
		if (ue->attach_gate.state != ac_none && (r.kind & S3_LTE_SRB1_RX_STATUS)) rach_ac_status(ue, &r);
		struct s3_lte_srb1_tx *tx = &setup->tx;
		if ((r.kind & S3_LTE_SRB1_RX_STATUS) && s3_lte_srb1_acked(tx, &r.status, delta) && r.status.nacks &&
		    rach_srb1_event(dl)) {
			/* A NACKed SRB1 AMD PDU is resent like the DRB's (rach_dl_resend). */
			if (hole) {	/* stays owed in the record; sent when the hole wait ends */
				ue->g1.srb1_owed = true;
				continue;
			}
			if (on && hold) {	/* After the query's listen (loop top) */
				session.srb1_owed = true;
				continue;
			}
			s3_lte_srb1_resend_arm(tx, true);
			rach_dl_send(ue, setup, dl, msg4, length, rach_srb1_event(dl));
			s3_lte_srb1_resend_arm(tx, false);
			rach_catch_open(setup, false);
			continue;
		}
		if (dl->rx.pdus && !(stop_on_nas && hold)) {
			if (stop_on_nas) return true;
			while (dl->rx.pdus) s3_lte_srb1_rx_pop(&dl->rx); /* Past dl_replies: not answered. */
		}
		/* A missed AMD PDU with a later one held: our STATUS goes alone. */
		if (!dl->rx.rlc.held) dl->gap_since = 0;
		else if (!dl->gap_since) dl->gap_since = (uint16_t)delta;
		if (piece && (dl->status_count < rach_status_slots() || rach_status_spare(true))) {
			dl->last_delta = (uint16_t)delta;
			pin.lone = true;
			rach_status_send(ue, setup, dl, msg4, length, true);
			pin.lone = false;
		} else if ((r.kind & S3_LTE_SRB1_RX_DATA) && !hold &&
			   rach_dl_status_due(ue, dl, delta, false)) {
			rach_status_send(ue, setup, dl, msg4, length, false);
		} else if (len > 0 && !dl->aim_left && !rach_quiet(delta) && rach_dl_status_due(ue, dl, delta, true)) {
			rach_status_send(ue, setup, dl, msg4, length, true);
		}
	}
	return false;
}

/* Send our RLC STATUS PDU alone: SR, seed grant, staged loop of at most setup_reply_grants subframes ending at
 * its PHICH ACK. drb: the DRB's STATUS, its transmitter swapped into setup->tx by the caller. */
static SDR_NOINLINE void rach_dl_status(struct lte_ue *ue, struct rach_setup_uplink *setup,
				      struct rach_dl_state *dl, const uint8_t *msg4, size_t length,
				      bool drb)
{
	const bool slot = !rach_status_spare(drb);
	const uint16_t before = dl->status_at;
	struct s3_lte_srb1_tx *tx = &setup->tx;
	bool asked = false;	/* an SR went out */
	int sent = -1;		/* the send loop's seed */
	dl->status_count += slot;
	dl->status_at = dl->last_delta;
	uint8_t pdu[S3_LTE_SRB1_CONTROL_BYTES];
	struct s3_lte_rlc_status status;
	/* DRB: at most a 7-byte grant (3 PRB MCS 0) holds, so a long NACK list is cut; with query bytes owed, one NACK. */
	uint8_t bsr;
	const unsigned owed = s3_lte_srb1_pending(tx, &bsr) - (tx->control_pending ? tx->control_size : 0U);
	const size_t cap = owed ? dl_drb_status_bsr_bytes : dl_drb_status_bytes;
	int n = drb ? s3_softsim_udp_status(pdu, cap) : s3_lte_rlc_am_status(&dl->rx.rlc, pdu, sizeof(pdu));
	if (n <= 0 || s3_lte_rlc_status_parse(pdu, (size_t)n, &status) != 0 ||
	    s3_lte_srb1_control(tx, pdu, (size_t)n) != 0) {
		return;
	}
	/* An ACKed block is done: a new grant whose NDI matches it carries the STATUS (the eNodeB toggles NDI). */
	s3_lte_srb1_drop_acked(tx);
	for (unsigned attempt = 0; attempt < 2U; attempt++) {
		int sr = rach_sr(ue, setup, msg4, length);
		if (sr < 0) break;
		asked = true;
		struct esp_sdr_ul_grant grant;
		unsigned seed;
		if (!rach_find_sr_seed(ue, setup, (unsigned)sr, &grant, &seed)) {
			const int knocked = rach_knock_miss(ue, setup, dl, &grant, &seed);
			if (knocked < 0) break;
			if (knocked == 0) continue;
		}
		dl->noseed_run = 0;
		sent = (int)seed;
		setup->status_only = true;
		setup->no_ta_hold = drb && s3_lte_up_watching(s3_softsim_udp());
		rach_send_loop(ue, setup, dl, grant, seed, setup_reply_grants);
		setup->no_ta_hold = false;
		setup->status_only = false;
		break;
	}
	if (drb) rach_query_done(setup, dl, tx);	/* as rach_dl_resend */
	if (!tx->control_pending && sent >= 0) {
		if (drb) s3_softsim_udp_status_sent(pdu, (size_t)n, (unsigned)sent);
		else dl->rx.rlc.status_needed = false;
		if (drb) rach_dl_aim(dl, sent, dl_aim_status);
		if (drb && status.nacks) rach_pin(setup);
	}
	/* A STATUS that did not go out is stale: drop it and its blocks, or the next reply is refused (-EBUSY). */
	tx->control_pending = false;
	for (unsigned i = 0; i < S3_LTE_FDD_UL_HARQ_PROCESSES; i++) {
		if (tx->harq[i].control) tx->harq[i] = (struct s3_lte_srb1_tb){0};
	}
	if (slot && asked && sent < 0 && rach_knock_left(ue, setup)) {	/* does not count */
		dl->status_count--;
		dl->status_at = before;
	}
}

/* SR, seed grant and the staged PUSCH loop for setup->tx; up to dl_reply_srs SRs. */
static void rach_dl_send(struct lte_ue *ue, struct rach_setup_uplink *setup,
			 struct rach_dl_state *dl, const uint8_t *msg4, size_t length,
			 struct dl_tx_event *ev)
{
	if (ev->sends < 127U) ev->sends++;
	const bool own = ev != &session.ev;	/* not a later packet of the session */
	/* SRB1 before the bearer: a loop that left bytes without PHICH ACK gets another SR round. */
	const bool retry = ue->raster.left || (!s3_softsim_bearer() && setup->tx.lcid <= 2);
	/* A repeated send gives up after two SRs without a seed (~110 ms deaf, not 220). */
	const unsigned srs = retry && ev->sends > 1 ? 2U : dl_reply_srs;
	unsigned rounds = 0, idle = 0;
	for (unsigned attempt = 0; attempt < srs + rounds; attempt++) {
		int sr = rach_sr(ue, setup, msg4, length);
		if (sr < 0) break;
		struct esp_sdr_ul_grant grant;
		unsigned seed;
		if (!rach_find_sr_seed(ue, setup, (unsigned)sr, &grant, &seed)) {
			const int knocked = rach_knock_miss(ue, setup, dl, &grant, &seed);
			if (knocked < 0) break;
			if (knocked == 0) continue;
		}
		dl->noseed_run = 0;
		const size_t acked = setup->tx.acknowledged;
		setup->stop_dry = retry;
		if (rounds || (retry && own && ev->sends > 1 && ev->seed >= 0)) {
			rach_send_more(ue, setup, grant, seed, seed + setup_retry_grants);
		} else {
			ev->seed = (int16_t)seed;
			rach_send_loop(ue, setup, dl, grant, seed, setup_reply_grants);
		}
		idle = setup->tx.acknowledged > acked ? 0 : idle + 1;
		if (!rach_retry_due(setup->stop_dry, ++rounds, idle, setup->tx.acknowledged, setup->tx.length)) break;
	}
	setup->stop_dry = false;
	if (retry) ue->attempt.retry_at = (uint16_t)(rach_after_msg4(setup->msg4_cycle) + setup_retry_listen_ms);
	ev->sent = (uint16_t)setup->tx.submitted;
	ev->acked = (uint16_t)setup->tx.acknowledged;
	ev->total = (uint16_t)setup->tx.length;
}

/* Queue a reply on setup->tx. SRB1: a copy in the unused store slot; blocks abandoned at maxHARQ-Tx are owed
 * as RLC resends. The DNS query keeps its own buffer and record. */
static int rach_dl_queue(struct lte_ue *ue, struct rach_setup_uplink *setup, struct rach_dl_state *dl, const uint8_t *pdu,
			 int size, uint8_t auth, bool force)
{
	if (auth == S3_LTE_REPLY_UDP_DNS) return s3_lte_srb1_queue(&setup->tx, pdu, (size_t)size);
	const int ret = s3_lte_srb1_queue_carry(&setup->tx, &ue->srb1_retx, (uint8_t *const[]){dl->sdu, srb1_prev}, pdu,
						(size_t)size, force);
	return MIN(ret, 0);
}

/* Queue the NAS reply with our STATUS, SR, and send it in the staged PUSCH loop; a previous reply still in
 * setup->tx (-EBUSY) goes first. */
static SDR_NOINLINE void rach_dl_reply(struct lte_ue *ue, struct rach_setup_uplink *setup,
				     struct rach_dl_state *dl, const uint8_t *msg4, size_t length,
				     const uint8_t *pdu, int reply_size, uint8_t auth, bool follow)
{
	if (dl->tx_count >= dl_replies) return;
	struct dl_tx_event *ev = &dl->tx[dl->tx_count++];
	*ev = (struct dl_tx_event){.auth = auth, .seed = -1};
	/* The request answers SetupComplete, so it arrived; a follow-up gets no credit. */
	if (!follow) (void)s3_lte_srb1_delivered(&setup->tx);
	ev->queued = (int16_t)rach_dl_queue(ue, setup, dl, pdu, reply_size, auth, follow);
	if (ev->queued == -EBUSY && dl->tx_count >= 2) {
		struct dl_tx_event *prev = &dl->tx[dl->tx_count - 2];
		rach_dl_send(ue, setup, dl, msg4, length, prev);
		/* The second try forces (never drop the reply). */
		ev->queued = (int16_t)rach_dl_queue(ue, setup, dl, pdu, reply_size, auth, true);
	}
	if (ev->queued == 0 && dl->rx.rlc.status_needed && auth != S3_LTE_REPLY_UDP_DNS) {
		uint8_t status[S3_LTE_SRB1_CONTROL_BYTES];
		int n = s3_lte_rlc_am_status(&dl->rx.rlc, status, sizeof(status));
		if (n > 0 && s3_lte_srb1_control(&setup->tx, status, (size_t)n) == 0) ev->status = (uint8_t)n;
	}
	if (ev->queued == 0) {
		rach_dl_send(ue, setup, dl, msg4, length, ev);
	} else {
		ev->total = (uint16_t)reply_size; /* This reply's size, not the one still queued. */
	}
	if (ev->status && !setup->tx.control_pending) dl->rx.rlc.status_needed = false;
}

/* A query's send loop ended: a part-sent loop asks once more; a fully sent one starts the reply watch. */
static void rach_dl_query_end(struct lte_ue *ue, struct rach_setup_uplink *setup,
			      struct rach_dl_state *dl, const uint8_t *msg4, size_t length,
			      struct dl_tx_event *ev)
{
	if (ev->queued == 0 && ev->sent < ev->total && s3_softsim_udp()->state == S3_LTE_UP_IDLE) {
		rach_dl_send(ue, setup, dl, msg4, length, ev);
	}
	{
		struct s3_lte_srb1_tx *tx = &setup->tx;
		const unsigned now = rach_after_msg4(setup->msg4_cycle);
		/* The tail STATUS sent or still owed stays pending for the DRB's next send; its blocks are dropped. */
		if (session.tail_size) {
			struct s3_lte_rlc_status st;
			if (!tx->control_pending) {
				s3_softsim_udp_status_sent(session.tail, session.tail_size, now);
				session.tail_nacked = !s3_lte_rlc_status_parse(session.tail, session.tail_size, &st) &&
						      st.nacks;
				if (session.tail_nacked) rach_pin(setup);
				session.tail_size = 0;
			}
			for (unsigned i = 0; i < S3_LTE_FDD_UL_HARQ_PROCESSES; i++) {
				if (tx->harq[i].control) tx->harq[i] = (struct s3_lte_srb1_tb){0};
			}
		}
		session.listen_to = (uint16_t)(now + dl_session_finish_ms);
	}
	s3_softsim_udp_swap(&setup->tx);
	if (ev->queued != 0 || ev->sent != ev->total) return;
	struct s3_lte_up *up = s3_softsim_udp();
	rach_query_done(setup, dl, &up->tx);
	const int64_t now = ((int64_t)sdr_cycles64() - (int64_t)setup->msg4_cycle) / cycles_per_subframe;
	(void)s3_lte_up_watch(up, (unsigned)MAX(now, 1));
	rach_dl_aim(dl, ev->seed, dl_aim_query);
}

/* UDP over the default bearer: one DNS query on the DRB's RLC AM entity, its transmitter swapped into
 * setup->tx for the send. The answer arrives in rach_dl_listen. */
static void rach_dl_udp(struct lte_ue *ue, struct rach_setup_uplink *setup,
			struct rach_dl_state *dl, const uint8_t *msg4, size_t length)
{
	const uint8_t *pdu;
	const int n = s3_softsim_hold_first(&pdu);
	if (n == -EAGAIN) {	/* hold mode: no packet yet (or the link-up just told): look again soon */
		hold_poll = true;
		dl->udp_at = (uint16_t)(rach_after_msg4(setup->msg4_cycle) + dl_hold_poll_ms);
		return;
	}
	hold_poll = false;
	if (n <= 0) return;
	s3_softsim_udp_resend_start();
	const unsigned t0 = rach_after_msg4(setup->msg4_cycle);
	s3_softsim_udp_swap(&setup->tx);
	rach_dl_reply(ue, setup, dl, msg4, length, pdu, n, S3_LTE_REPLY_UDP_DNS, false);
	struct dl_tx_event *ev = &dl->tx[dl->tx_count ? dl->tx_count - 1U : 0U];
	if (ev->auth != S3_LTE_REPLY_UDP_DNS) {	/* past dl_replies: not queued */
		s3_softsim_udp_swap(&setup->tx);
		return;
	}
	if (ev->queued == 0) {
		s3_lte_session_start(&session.s, S3_LTE_SESSION_MAX, t0);
		session.s.end = S3_LTE_HOLD_END_MS;	/* never reached (rach_time_back) */
	}
	rach_dl_query_end(ue, setup, dl, msg4, length, ev);
}

/* At a session tick: the next query or the rest of the current one, on the DRB's transmitter. */
static SDR_NOINLINE void rach_session_query(struct lte_ue *ue, struct rach_setup_uplink *setup,
					  struct rach_dl_state *dl, const uint8_t *msg4, size_t length,
					  bool next)
{
	struct s3_lte_up *up = s3_softsim_udp();
	struct dl_tx_event *ev = &session.ev;
	if (next) {
		const unsigned now = rach_after_msg4(setup->msg4_cycle);
		/* The record holds S3_LTE_SESSION_MAX packets: 4.. become 2.. again (even: the packet buffers alternate). */
		if (up->query >= 4U) {
			up->query -= 2U;
			up->answered = up->answered >> 2 | (up->answered & 1U);	/* bit 0: the first one's, for the outcome */
			session.s.started -= 2U;
			session.s.sent >>= 2;
			session.s.t0 += 2U * S3_LTE_SESSION_TICK_MS;
		}
		const int q = s3_softsim_hold_next(session.s.started - 1U);
		if (q < 0) {
			session.s.started--;
			/* Hold mode: no packet waiting: due again soon. */
			session.s.due = (q == -EAGAIN || q == -EBUSY) ? (uint16_t)(now + dl_hold_poll_ms) : 0U;
			return;
		}
		dl->query_sent = false;
		*ev = (struct dl_tx_event){.auth = S3_LTE_REPLY_UDP_DNS, .seed = -1};
	} else if (!up->query) {
		for (unsigned i = 0; i < dl->tx_count; i++) {
			if (dl->tx[i].auth == S3_LTE_REPLY_UDP_DNS) ev = &dl->tx[i];
		}
	}
	s3_softsim_udp_swap(&setup->tx);
	if (next) session.tail_nacked = false;
	rach_session_status(&setup->tx, false);
	rach_dl_send(ue, setup, dl, msg4, length, ev);
	rach_dl_query_end(ue, setup, dl, msg4, length, ev);
}

SDR_NOINLINE void rach_dl_session(struct lte_ue *ue, struct rach_setup_uplink *setup,
				       const uint8_t *msg4, size_t length)
{
	struct rach_dl_state *dl = ue->dl_state;
	memset(&session, 0, sizeof(session));
	memset(&ue->g1, 0, sizeof(ue->g1));
	memset(&ue->attach_gate, 0, sizeof(ue->attach_gate));
	hold_poll = false;
	memset(&pin, 0, sizeof(pin));
	hold_sr.other = 0;
	hold_sr.last_sent = false;
	/* The first TA deadline, latched before the replies' PDUs move sn_done_tx. */
	const unsigned done = setup->sn_done_tx + 4U;	/* its PUSCH */
	setup->ta = done > 4U ? ta_start(done, done + 4U + S3_LTE_TA_TIMER) : (struct s3_lte_ta){0};
	memset(&ue->ta_ack, 0, sizeof(ue->ta_ack));
	setup->ta_on = setup->sn_done_tx && !ue->raster.left;	/* a raster's rows cannot move onto a TA copy */
	/* Every SRB1 PDU goes whole to s3_softsim_answer_srb1() (PDCP COUNTs, AS security). */
	/* The SetupComplete loop's last grant measured the drift since Msg4. */
	setup->msg4_cycle += (int64_t)lround(CLAMP(ue->ul_grant_cp_drift, -128, 128) *
					     LTE_DL_CYCLES_PER_SAMPLE);
	ue->ul_grant_cp_drift = 0;
	unsigned end = S3_LTE_WINDOW_MAX, replies = 0;
	while (rach_dl_listen(ue, setup, dl, end, replies < dl_replies, msg4, length)) {
		struct s3_lte_nas_dl msg = {0};
		uint8_t auth = dl_auth_none;
		size_t size = 0;
		uint8_t *pdu = s3_lte_srb1_rx_peek(&dl->rx, &size);
		if (!pdu) continue;
		struct s3_lte_srb1_event scratch, *rev = &scratch;
		if (dl->rrc_count < dl_rrc_events) rev = &dl->rrc[dl->rrc_count++];
		int n = s3_softsim_answer_srb1(pdu, size, rev, &msg, &auth, dl->reply, sizeof(dl->reply));
		s3_lte_srb1_rx_pop(&dl->rx);
		if (rev->nas || n == -ENODATA) rach_dl_nas_event(dl, &msg, n > 0 ? auth : dl_auth_none, n);
		if (n <= 0) continue;
		rach_dl_reply(ue, setup, dl, msg4, length, dl->reply, n, rev->reply, false);
		memset(dl->reply, 0, sizeof(dl->reply)); /* RES */
		replies++;
		struct s3_lte_srb1_event follow;
		bool udp = false;
		int f = s3_softsim_srb1_followup(&follow, dl->reply, sizeof(dl->reply));
		if (f > 0 && replies < dl_replies) {
			unsigned at = dl->tx_count;
			rach_dl_reply(ue, setup, dl, msg4, length, dl->reply, f, follow.reply, true);
			memset(dl->reply, 0, sizeof(dl->reply));
			replies++;
			/* UDP once all of Attach Complete went out; the DRB transmitter starts without HARQ state so an open SRB1
			 * retransmission cannot carry DRB bytes. */
			struct dl_tx_event *done = &dl->tx[at];
			if (follow.reply == S3_LTE_REPLY_ATTACH_COMPLETE && at < dl->tx_count &&
			    done->queued == 0) {
				if (done->sent < done->total) rach_dl_send(ue, setup, dl, msg4, length, done);
				udp = done->sent == done->total;
			}
		}
		int64_t now = ((int64_t)sdr_cycles64() - (int64_t)setup->msg4_cycle) / cycles_per_subframe;
		/* Once per attach: a second Attach Complete must not restart the user plane. */
		if (udp && !s3_softsim_udp()->tried) {
			dl->udp_at = (uint16_t)MAX(now + dl_udp_wait_ms, 1);
			rach_ac_start(ue, setup, dl);
		}
		unsigned more = rev->reply == S3_LTE_REPLY_AUTH_FAILURE ? dl_retry_listen : dl_reply_listen;
		end = MAX(end, (unsigned)MAX(now, 0) + more);
	}
	setup->ta_on = false;
}
