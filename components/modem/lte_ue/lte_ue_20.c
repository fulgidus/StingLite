/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The phone on a 20 MHz cell (LTE_CELL_20MHZ): one sign-in and its link (ue20_sign_in), its packets from and to the hold
 * (lte_ue_hold). A DCI 0 is known too late to encode for n+4, so the PUSCH is staged first and shifted to the granted
 * PRBs. Never prints NAS bytes, keys or IMSI. */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "lte_ue_priv.h"
#include "lte_phy_internal.h"

#include "lte_ue_radio.h"
#include "board_xtal.h"
#include "cell_search.h"
#include "prach_gen.h"

#define con_print(...) lte_print(lte_ue_get(), __VA_ARGS__)

enum {
	save_words = radio_grant_words + 64U, /* the look's capture and a margin (three symbols do not fit the banks' ends) */
	stage_lead_us = 4000,                  /* encode + render of a PUSCH frame (~2.9 ms), and the look's own lead */
	grant_quiet_sf = 100,                  /* no DCI 0 for this long: ask with an SR */
	sr_gap_sf = 35,
	sr_near_sf = 16,  /* an SR only when its occasion is this close (the wait before it is deaf) */
	sr_answer_sf = 20, /* an SR with no DCI 0 for us this long after it: not answered */
	live_sf = 60,      /* before a knock: control looks this long for any DCI for us */
	clock_sf = 200,    /* a whole subframe at least this often keeps the clock (0.3 ppm: 2 samples) */
	silent_sf = 4000,  /* no DCI for us this long (a TA command comes every 928 ms), a quarter of it in the sign-in: a knock asks whether we still have a link */
	ta_tbs = 88,                           /* a block with only the command */
	ta_early_sf = 24,                      /* listen this long before the predicted copy */
	ta_wait_sf = 20,                       /* the longest step that may still run before a PUSCH on a copy */
	cfo_steer_hz = 800,
	burst_sf = 45,
	reuse_looks = 3,                       /* more looks with one staged frame, 10 ms apart */
	open_wait_sf = 40,
	harq_sf = 48, /* the eNB asks for a block at most five times, 8 ms apart */
	poll_ms = 200, poll_max = 24, /* unconfirmed bearer data: a poll this often; so many without a word from the cell end the link */
	there_sf = 2000, /* no two looks in a row with a good PCFICH (scrambled by the cell's number) this long: our cell is not heard */
	knock_max = 8, /* knocks in a row without a DCI for us: then a new sign-in; when: s3_lte_knock_due (as at 10 MHz) */
	gone_max = 3,  /* Msg3s in a row that a cell in reach (RARs read) leaves unanswered: it has let us go, the release was missed */
	sign_in_ms = 10000, /* from the Msg4 to the bearer at most */
	mac_max = 80,
	rapid = 10, /* our preamble: the one PRACH waveform in flash */
	/* While a packet's answer is due, captures walk our last PUSCH + 4, 5, 6 (mod 8), where the eNB mostly puts its
	 * first copy; after a DCI seen or a failed decode: that block's next copy, 8 ms on. */
	watch_phase = 4,
	watch_phases = 3,
	copy_sf = 8,
	cqi_wideband = 5, /* the CQI we report: QPSK (36.213 table 7.2.3-1), what the cable carries well */
	dl_turns_status = 6, /* captures before any other uplink after our DRB STATUS (its resend follows it) */
	dl_turns_query = 16, /* and from the packet fully sent (a DNS reply comes 34-150 ms after it) */
};

enum stage { st_none, st_prach, st_rar, st_msg3, st_msg4, st_complete, st_auth, st_security, st_bearer, st_message,
	     st_reply, st_count };
static const char *const stage_names[st_count] = {"none", "prach", "rar", "msg3", "msg4", "setup_complete", "auth",
						   "security", "bearer", "message", "reply"};

static struct {
	struct radio_lo_rest rest;
	uint32_t msg4_sf, ms0; /* ms0: where the link's 16-bit ms times start: the Msg4, moved on by time_back() */
	uint32_t last_grant, last_fire, last_sr, open_until, last_dl, burst_until, heard; /* heard: our last DCI */
	uint16_t rnti;
	uint8_t first_nprb; /* the size of the eNB's first grant after the Msg4 or an SR (1 or 3 PRB, MCS 0) */
	int ta;
	struct esp_sdr_rrc_setup_sr sr;
	uint32_t cq_at; /* the last grant for a CQI report alone (its DCI's subframe), 0 none; its size */
	uint8_t cq_nprb;
	uint8_t ded_n; /* Reconfigurations with SR or CQI places taken into sr */
	struct s3_lte_srb1_tx tx, *cur;
	uint8_t pdcp[40];
	/* SRB1 RLC: the last two replies' PDUs for the eNB's NACKs and our polls. */
	struct s3_lte_rlc_retx s1retx;
	uint8_t s1prev[40];
	uint8_t pred_nprb, pred_mcs;
	uint8_t turn;
	uint8_t again; /* bit p: the last grant of process p asked for its block again (same NDI) */
	uint32_t ul_sf[8]; /* the last grant seen for process p, and the transmitter it was for */
	const struct s3_lte_srb1_tx *ul_tx[8];
	uint16_t dl_tbs[8];
	uint32_t dl_tbs_sf[8]; /* when dl_tbs[] was seen: a retransmission DCI (MCS 29-31) takes it within 40 ms only */
	uint32_t dl_read[8]; /* the last block read in a subframe of this number mod 8, until its repeat is acknowledged; 0: none */
	uint8_t dl_ndi[8];
	uint16_t dl_ndi_ms[8]; /* ms of the last stored NDI, to bound the copy-skip */
	bool follow, released, up, over; /* up: the hold knows the address; over: the bearer has no use for us (no IPv4 or DNS server) */
	uint8_t stage;
	struct s3_lte_ta ta_cmd; /* timing advance commands; no deadline; seen_at 1: none, and ref is no early first copy */
	bool ta_grid;     /* ta_cmd.ref is known to be in step with copies 1 to 4 (ta_seen) */
	uint8_t home;     /* the subframe (mod 8) of the eNB's grants outside a burst; + 8 once seen, a guess before */
	uint8_t votes[8]; /* grants seen outside a burst per subframe mod 8 since the Msg4 or the last knock */
	uint8_t last_mcs, last_nprb; /* of the last grant seen (got_sf) */
	uint32_t got_sf;
	uint16_t knocks, revived; /* knocks sent, and those the eNB answered */
	uint32_t there;       /* the cell was heard: the second of two looks in a row with its PCFICH */
	bool ours;            /* the last look had it */
	uint8_t failed, gone; /* knocks since our last DCI, and those of them with a RAR */
	uint8_t noseed;  /* SRs in a row without a DCI 0 for us after them (the 10 MHz noseed_run) */
	/* SRB2: the eNB repeats a NAS message after the Attach Complete with a poll every 8 ms until an RLC STATUS ACKs
	 * it; only that STATUS goes back. srb2_next: the SN after the highest heard. */
	struct s3_lte_srb1_tx srb2;
	uint16_t srb2_next;
	bool srb2_heard, srb2_poll;
	uint32_t dl_aim;   /* a subframe to capture: a copy of a block whose DCI a control look saw */
	uint32_t order_at; /* a PDCCH order for us seen (the eNB lost our timing) */
	uint8_t dl_turns, w_phase;
	uint32_t poll_sf;  /* the last poll, and the polls since the cell last confirmed bearer data */
	uint16_t poll_acked;
	uint8_t polls;
	bool status_last;  /* the bearer's last block was a STATUS: waiting data goes before the next one */
	uint16_t q_end;    /* the packet fully sent (ms): the reply watch runs from here */
	bool idle;         /* it is answered, and nothing coming down is unfinished */
	uint16_t read, missed; /* downlink blocks, for the line at the link's end */
} a;
static unsigned data_bytes; /* since boot, for the SIM's data budget: packets out, DRB PDUs in (the eNB's RLC resends included) */

static const struct lte_prach_fixture *preamble; /* made on the chip for SIB2's root and zone (access20) */

#define UL_CFO radio_ul_cfo(&a.rest)
/* Crystal correction (ppb); the sync steers it for this sign-in and the next. */
static int32_t xtal_ppb = CONFIG_LTE_BOARD_XTAL_PPB;

/* The crystal correction, the receive gain and the fast lock; tunes to the downlink. */
static int radio_prepare(void)
{
#if CONFIG_LTE_BOARD_XTAL_PPB == 0 /* auto: the first attempt starts from the scanner's value, when the board has one */
	static bool stored;
	if (!stored) stored = board_xtal_load(&xtal_ppb) == 0; /* a first scan may store one later */
#endif
	/* Fast-lock PLL words are relearned after a new crystal correction. */
	if (esp_sdr_get_freq_corr_ppb() != xtal_ppb) esp_sdr_fastlock_reset();
	int ret = esp_sdr_set_freq_corr_ppb(xtal_ppb);

	if (ret != 0 && ret != -ERANGE) return ret;
	(void)esp_sdr_rx_set_gain(40);
	esp_sdr_fastlock_enable(1);
	return lte20_rx_tune();
}

/* The staged PUSCH frame. */
static struct {
	bool on;
	bool ack; /* its HARQ-ACK bit */
	uint8_t sf, nprb, mcs, pmi;
	uint16_t size;
	unsigned render;
	struct s3_lte_srb1_tb block;
	uint8_t mac[mac_max];
} st;

/* The first subframe that starts at least lead_us from now. */
static uint32_t sf_after(uint32_t lead_us)
{
	const uint64_t t = sdr_cycles64() + (uint64_t)lead_us * cycles_per_us;
	uint32_t n = radio_next(1, 0, lead_us);

	while (n > 0U && radio_cycle(n - 1U) >= t) n--;
	return n;
}

/* When an uplink subframe has to leave the antenna, on this CPU's cycle counter. */
static uint32_t uplink_at(uint32_t sf, int ta)
{
	return (uint32_t)radio_cycle(sf) - (uint32_t)(ta * 125);
}

/* The encoded block's samples, with the uplink's CFO. */
static int render_frame(void)
{
	const int ret = msg3_real_stage_begin(UL_CFO);

	return ret == 0 ? msg3_real_stage_finish() : ret;
}

static void unstage(void)
{
	st.on = false;
	msg3_real_stage_cancel();
}

/* One capture and what its control region holds. */
struct look {
	struct radio_control c;
	struct esp_sdr_rx_span span;
	int ret, start;
};

/* Look into subframe sf for req (our RNTI). With a frame staged its first words are saved; look_end() puts them back. */
static int look(struct look *l, uint32_t sf, unsigned samples, struct radio_request req)
{
	if (st.on && msg3_real_stage_save_rx(save_words) != 0) unstage();
	req.rnti = a.rnti;
	l->start = 0;
	l->ret = radio_look(sf, samples, &req, &l->span, &l->start, &l->c);

	const bool ours = l->ret == 0 && l->c.pcfich_quality >= 0.5f;

	if (ours && a.ours) a.there = sf;
	if (l->ret == 0 || l->ret == -EIO) a.ours = ours; /* else it did not come to the PCFICH */
	return l->ret;
}

static void look_end(void)
{
	if (st.on) msg3_real_stage_restore_rx(save_words);
}

/* TA commands every 928 ms: 88 bits, five copies 8 ms apart until acknowledged; the first 3-4 ms after the
 * SetupComplete's last PUSCH (or after a knock's Msg3); the eNB stops serving us 1920 ms after the last one
 * acknowledged. The ACK that counts is on a PUSCH granted on a copy, so a PUSCH is tried on copies 0, 2, 4.
 * (s3_lte_ta; ref: copy 0 of a command.) */

/* Listen from shortly before the predicted copy until a copy is seen. */
static bool ta_listen(uint32_t now)
{
	const uint32_t c = s3_lte_ta_near(&a.ta_cmd, now);

	return c != 0U && now + ta_early_sf >= c && now <= c + S3_LTE_TA_SPAN && a.ta_cmd.seen_at + S3_LTE_TA_SPAN < c;
}

/* ms of the link at subframe sf. */
static unsigned ms_of(uint32_t sf) { return sf - a.ms0; }

/* A timing command at sf, read (sure) or by its size: then only where one may be. The first copy is often 1 ms early: seen there, a known step of the later ones
 * stays; an unknown one is still to be found (ta_pin). */
static void ta_seen(uint32_t sf, bool sure)
{
	const uint32_t c = s3_lte_ta_near(&a.ta_cmd, sf);

	s3_lte_ta_sighted(&a.ta_cmd, sf, sure);
	if (a.ta_cmd.seen_at != sf) return;
	if (sf > c + 1U && sf <= c + S3_LTE_TA_SPAN) a.ta_grid = true;
	else if (a.ta_grid && sf + 1U == c) a.ta_cmd.ref = c;
	else a.ta_grid = false;
}

static void reach(enum stage s)
{
	static const uint16_t note[st_count] = {[st_prach] = LTE_NOTE_PRACH, [st_rar] = LTE_NOTE_RAR, [st_msg3] = LTE_NOTE_MSG3,
						[st_msg4] = LTE_NOTE_MSG4};

	lte_note(lte_ue_get(), note[s]);
	if (a.stage < s) a.stage = (uint8_t)s;
}

static unsigned pending(const struct s3_lte_srb1_tx *tx)
{
	uint8_t bsr;

	return s3_lte_srb1_pending(tx, &bsr);
}

static bool open_blocks(const struct s3_lte_srb1_tx *tx)
{
	for (unsigned i = 0; i < S3_LTE_FDD_UL_HARQ_PROCESSES; i++) {
		const struct s3_lte_srb1_tb *b = &tx->harq[i];

		if (b->transmissions && !b->acknowledged && !b->pad && b->transmissions < S3_LTE_SRB1_MAX_HARQ_TX) {
			return true;
		}
	}
	return false;
}

/* Bytes to send on tx: pending ones, and the RLC resends while armed. */
static unsigned owed(const struct s3_lte_srb1_tx *tx)
{
	return pending(tx) + (tx->retx != NULL && tx->retx->armed ? tx->retx->queued : 0U);
}

/* A block the eNB asked for again (same NDI) that has not gone out since. */
static bool again_wanted(const struct s3_lte_srb1_tx *tx)
{
	for (unsigned i = 0; i < S3_LTE_FDD_UL_HARQ_PROCESSES; i++) {
		const struct s3_lte_srb1_tb *b = &tx->harq[i];

		if ((a.again & (1U << i)) && b->transmissions && !b->acknowledged && b->transmissions < S3_LTE_SRB1_MAX_HARQ_TX) {
			return true;
		}
	}
	return false;
}

/* A PUSCH on a periodic CQI occasion would have to carry the report: not sent there. */
static bool cqi_occasion(uint32_t sf)
{
	return lte_uci_at(&a.sr, 10U * radio_sfn0() + sf) != setup_uci_none;
}

static struct esp_sdr_pusch_allocation pusch(uint32_t tx_sf, unsigned render, unsigned nprb, unsigned mcs)
{
	return (struct esp_sdr_pusch_allocation){.rnti = a.rnti, .rb_start = render, .rb_count = nprb, .mcs = mcs, .slot = 2U * (tx_sf % 10U),
						 .pci = RADIO_PCI, .bandwidth_prbs = radio_render_prb};
}

/* What would go out in subframe tx_sf on a grant of the predicted size: MAC PDU and HARQ entry, with the NDI the
 * eNB most likely sends (toggled, or the same when it asked for the block again). */
static int ul_plan(uint32_t tx_sf, unsigned *render, uint8_t *mac, struct s3_lte_srb1_tb *block)
{
	static struct s3_lte_srb1_tx scratch;
	const unsigned process = tx_sf % 8U;
	struct s3_lte_srb1_tb *prev = &a.cur->harq[process];

	/* A process long unused or used by another transmitter since: grants went by unseen, the old NDI says nothing. */
	if ((prev->acknowledged || prev->stale) && (a.ul_tx[process] != a.cur || tx_sf > a.ul_sf[process] + harq_sf)) {
		(void)s3_lte_srb1_grant(a.cur, process, !prev->ndi); /* the eNB has the block */
		*prev = (struct s3_lte_srb1_tb){0};
	}
	const bool again = prev->transmissions && !prev->acknowledged && (a.again & (1U << process)) != 0U;
	const unsigned ndi = again ? prev->ndi : !prev->ndi;
	int shift;

	if (radio_pusch_map(radio_nprb / 2U, a.pred_nprb, render, &shift) != 0) return -EINVAL;
	*render += (unsigned)shift; /* as placed for the centre of the cell: any start is then within +-49 */
	if (a.pred_mcs == 29U) return 0; /* a CQI report (cqi_row): no MAC PDU */
	const struct esp_sdr_pusch_allocation alloc = pusch(tx_sf, *render, a.pred_nprb, a.pred_mcs);
	const int size = esp_sdr_pusch_block_size(&alloc);

	if (size <= 0 || size > mac_max) return -EMSGSIZE;
	/* A grant too small for an RLC PDU (1 PRB, MCS 0: 2 bytes) carries the BSR alone. */
	a.cur->bsr_only = size < 4;
	scratch = *a.cur;
	if (!again) s3_lte_srb1_feedback(&scratch, process, 1);
	int n = s3_lte_srb1_prepare(&scratch, process, ndi & 1U, s3_lte_srb1_dci_rv(a.pred_mcs), mac, (size_t)size, block);

	/* A block made for a larger grant, owed since a knock: the BSR alone, which brings larger grants. */
	if ((n == -EMSGSIZE || n == -ENOSPC) && !again) {
		a.cur->bsr_only = scratch.bsr_only = true;
		n = s3_lte_srb1_prepare(&scratch, process, ndi & 1U, s3_lte_srb1_dci_rv(a.pred_mcs), mac, (size_t)size, block);
	}

	return n < 0 ? n : size;
}

/* The size to stage for a grant at sf: the last one's when that came just now and went unused (it did not fit), else this. */
static void predict(uint32_t sf, unsigned nprb, unsigned mcs)
{
	const bool unused = a.got_sf != 0U && a.got_sf + 40U > sf && a.last_fire <= a.got_sf;

	a.pred_nprb = (uint8_t)(unused ? a.last_nprb : nprb);
	a.pred_mcs = (uint8_t)(unused ? a.last_mcs : mcs);
}

/* Whether a PUSCH in tx_sf, whose frame is made before the block it answers is on air (tx_sf - 4), says ACK: for the repeat
 * of a block we have read (8 subframes apart, five copies) and on the row of a timing command. Else no bit at all: the cell
 * then repeats what may stand there as it was; after a NACK it would come without its size (MCS 29 to 31). */
static bool ack_bit(uint32_t tx_sf)
{
	const uint32_t n = tx_sf - 4U, read = a.dl_read[n % 8U];

	return a.cur->pad || (read != 0U && n > read && n <= read + 2U * copy_sf);
}

static int ul_stage(uint32_t tx_sf)
{
	int size = ul_plan(tx_sf, &st.render, st.mac, &st.block);

	st.on = false;
	if (size < 0) return size;
	struct esp_sdr_pusch_allocation alloc = pusch(tx_sf, st.render, a.pred_nprb, a.pred_mcs);

	if (a.pred_mcs == 29U) { /* mode 3-1 (36.212 table 5.2.2.6.2-2), rank 1: wideband CQI, 13 subbands the same, the PMI in use */
		alloc.cqi_len = 32;
		alloc.cqi_bits = (uint64_t)cqi_wideband << 28 | radio_pmi_seen;
		alloc.beta_cqi_index = a.sr.beta & 15U;
		alloc.ri_len = 1;
		alloc.beta_ri_index = (a.sr.beta >> 4) & 15U;
	} else {
		alloc.rv = st.block.rv;
		alloc.ack_len = st.ack = ack_bit(tx_sf);
	}
	int ret = esp_sdr_pusch_encode_staged(&alloc, st.mac, (size_t)size);

	if (ret == 0) ret = render_frame();
	st.on = ret == 0;
	st.sf = (uint8_t)(tx_sf % 10U);
	st.nprb = a.pred_nprb;
	st.mcs = a.pred_mcs;
	st.size = (uint16_t)size;
	st.pmi = radio_pmi_seen;
	return ret;
}

/* A DCI 0 for us in subframe sf: HARQ bookkeeping. A toggled NDI means the eNB has the block. */
static bool ul_seen(uint32_t sf, const struct radio_ul_grant *g)
{
	const unsigned process = (sf + 4U) % 8U;
	struct s3_lte_srb1_tb *b = &a.cur->harq[process];

	a.heard = sf;
	a.noseed = 0;
	if (sf >= a.burst_until && sf >= a.open_until && a.votes[sf % 8U] < UINT8_MAX) {
		/* A CQI request shows the home too; the most seen one wins (a lone early grant can be a neighbour). */
		a.votes[sf % 8U]++;
		if ((a.home & 8U) == 0U || a.votes[sf % 8U] > a.votes[a.home & 7U]) a.home = (uint8_t)(8U | sf % 8U);
	}
	if (!s3_lte_srb1_grant_has_tb(g->mcs, g->cqi != 0, g->nprb)) {
		a.cq_at = sf; /* asked again every 8 ms until answered */
		a.cq_nprb = g->nprb;
		return false;
	}
	a.last_grant = a.ul_sf[process] = sf;
	a.ul_tx[process] = a.cur;
	a.again &= (uint8_t)~(1U << process);
	if (b->transmissions && g->ndi != b->ndi) {
		s3_lte_srb1_feedback(a.cur, process, 1);
	} else if (b->transmissions && !b->confirmed && !b->acknowledged) {
		a.again |= (uint8_t)(1U << process);
		a.open_until = sf + open_wait_sf; /* the eNB asks again */
	}
	if (s3_lte_srb1_grant(a.cur, process, g->ndi) == 1) {
		/* The PHICH said ACK (it does for grants we never answered too) but the NDI stayed: the block again. */
		a.again |= (uint8_t)(1U << process);
		a.open_until = sf + open_wait_sf;
	}
	if (g->mcs < 29U && g->nprb <= 8U) {
		a.last_mcs = g->mcs;
		a.last_nprb = g->nprb;
		a.got_sf = sf;
	}
	return true;
}

/* A DCI for us in a look: the uplink one's bookkeeping, and that we were heard. */
static void look_heard(const struct look *l, uint32_t sf)
{
	if (l->c.ul_found) (void)ul_seen(sf, &l->c.ul);
	if (l->c.dl_found) a.heard = sf;
}

/* A downlink DCI in a control look: read at its next copy, whatever it is. The size of a timing command, in its place, already
 * tells when its copies come. (Other blocks have that size too: an RLC STATUS.) */
static void dl_seen(const struct look *l, uint32_t sf)
{
	if (l->c.dl.tbs == ta_tbs) ta_seen(sf, false);
	a.dl_aim = sf + copy_sf;
}

/* Look for the grant in subframe sf and send the staged frame on it. 1 sent, 0 not, or a negative errno. */
static int ul_look(uint32_t sf)
{
	struct look l;
	struct s3_lte_srb1_tb block;
	uint8_t mac[mac_max];
	const unsigned process = (sf + 4U) % 8U;
	int ret = look(&l, sf, radio_grant_words, (struct radio_request){.want = RADIO_WANT_UL | RADIO_WANT_FAST});

	const bool cqi = st.mcs == 29U; /* a CQI report is staged */

	if (ret != 0 || !l.c.ul_found || ul_seen(sf, &l.c.ul) == cqi) {
		look_end();
		return 0;
	}
	const struct radio_ul_grant grant = l.c.ul, *g = &grant;

	if (g->mcs == 0U && !g->cqi && g->nprb <= 3U && a.last_fire < MAX(a.msg4_sf, a.last_sr)) a.first_nprb = g->nprb;
	const int shift = (int)g->rb_start - radio_render_offset - (int)st.render;

	if (!st.on || st.sf != (sf + 4U) % 10U || g->nprb != st.nprb || g->mcs != st.mcs || g->dmrs != 0U || g->hopping ||
	    (g->cqi != 0U) != cqi || shift < -49 || shift > 49 ||
	    (!cqi && (s3_lte_srb1_prepare(a.cur, process, g->ndi, s3_lte_srb1_dci_rv(g->mcs), mac, st.size, &block) < 0 ||
		      block.rv != st.block.rv || memcmp(mac, st.mac, st.size) != 0))) {
		look_end();
		return 0;
	}
	look_end();
	/* The shift's tail runs on CPU1 under the retune (~0.3 ms saved). */
	if (shift != 0) ret = msg3_real_stage_shift_rb_async(shift);
	const uint32_t target = uplink_at(sf + 4U, a.ta);

	st.on = false;
	if (ret == 0) ret = radio_fire_pusch(target);
	if (ret != 0) {
		msg3_real_stage_cancel();
		return ret;
	}
	a.last_fire = sf + 4U;
	if (cqi) {
		radio_pmi_sent = st.pmi;
		a.cq_at = 0;
		return 1;
	}
	if (st.ack) a.dl_read[sf % 8U] = 0; /* what comes there next is another block */
	if (!block.control) a.status_last = false;
	if (block.control && a.cur == &s3_softsim_udp()->tx && a.q_end != 0U) {
		a.dl_turns = dl_turns_status; /* our DRB STATUS: the eNB's resend follows it (on the watch's phases) */
	}
	a.again &= (uint8_t)~(1U << process);
	s3_lte_srb1_transmitted(a.cur, process, &block);
	if (a.cur == &a.tx && a.tx.pdcp == a.pdcp && a.tx.submitted == a.tx.length && !block.control &&
	    a.ta_cmd.ref == 0U) {
		/* The first TA command comes 3-4 ms after the SetupComplete's last PUSCH. */
		a.ta_cmd.ref = sf + 4U + 3U; /* + 4 when the look below sees it */
	}
	/* The PHICH four subframes on is the one sure word on this block (the eNB moves on over unanswered grants). */
	sf += 8U;
	ret = look(&l, sf, radio_grant_words, (struct radio_request){.want = RADIO_WANT_UL | RADIO_WANT_DL | RADIO_WANT_FAST |
		   RADIO_WANT_PHICH, .phich_prb = g->rb_start, .phich_dmrs = g->dmrs});
	if (ret == 0 || (ret == -ENODATA && l.c.phich >= 0)) {
		if (l.c.phich == 1) s3_lte_srb1_feedback(a.cur, process, 1);
		if (l.c.phich == 0) a.again |= (uint8_t)(1U << process);
		if (ret == 0) look_heard(&l, sf);
		if (ret == 0 && l.c.dl_found) dl_seen(&l, sf); /* 4 ms after the PUSCH */
	}
	a.open_until = sf + open_wait_sf;
	/* A block with more behind carries our BSR: the eNB then grants 3 PRB, MCS 2 nearly every subframe for ~40 ms. */
	if (pending(a.cur) > 0U) a.burst_until = sf - 4U + burst_sf;
	return 1;
}

/* Is our cell there? Else nothing goes out that it has not just asked for. */
static bool cell_there(void) { return sf_after(0) <= a.there + there_sf; }

/* A scheduling request (PUCCH format 1) at the next occasion if it comes by subframe `latest`. */
static void sr_send(uint32_t latest)
{
	unsigned offset;
	const unsigned period = a.sr.sr_present ? lte_sr_period(a.sr.index, &offset) : 0U;

	if (period == 0U || !cell_there()) return;
	const uint32_t sf = radio_next(period, (offset + period - 10U * radio_sfn0() % period) % period, 8000);

	if (sf > latest) return;

	size_t counts[3];

	unstage();
	const int ret = radio_sr_stage(a.sr.resource, sf, UL_CFO, counts);

	if (ret == 0) {
		const uint32_t target = uplink_at(sf, a.ta);
		const int32_t wait = (int32_t)(target - sdr_cycles32()) / (int32_t)cycles_per_us - 1500;

		if (wait > 0) sdr_sleep_us((uint32_t)wait);
		(void)radio_fire_sr(counts, target);
	}
	a.last_sr = sf;
	a.noseed += a.noseed < UINT8_MAX;
}

/* One step with something to send: an SR when grants stopped, then stage for the next good subframe and look,
 * by subframe `last` at the latest. */
static void ul_step(uint32_t last)
{
	struct s3_lte_srb1_tb block;
	uint8_t mac[mac_max];
	unsigned render;
	uint32_t now = sf_after(0);

	if (now > a.last_grant + grant_quiet_sf && now > a.last_sr + sr_gap_sf) sr_send(now + sr_near_sf);
	const uint32_t from = sf_after(stage_lead_us);
	uint32_t pick = 0;
	/* Outside a burst the eNB grants us on one subframe mod 8 ("home", one HARQ process), 3 PRB, MCS 0 (or 2); the
	 * looks go there, the guess walks until a grant is seen. In a burst (our BSR) it grants nearly every subframe
	 * and regrants an unconfirmed block on its own process: the soonest subframe, and the same frame 10 ms on. */
	const bool burst = from < a.burst_until || from < a.open_until;

	/* The first grants after the Msg4 or an SR come 1 or 3 PRB, MCS 0, by the cell's mood, and again until
	 * answered: the size last seen there. */
	const uint32_t ask = MAX(a.msg4_sf, a.last_sr);
	const bool first = a.last_fire < ask && from < ask + 150U;

	predict(from, first && a.first_nprb ? a.first_nprb : 3U, first ? 0U : a.last_mcs);
	for (uint32_t sf = from; sf < from + 10U && sf <= last && pick == 0U; sf++) {
		if (!burst && sf % 8U != a.home % 8U) continue;
		if (!cqi_occasion(sf + 4U) && ul_plan(sf + 4U, &render, mac, &block) >= 0) pick = sf;
	}
	if (pick == 0) {
		sdr_sleep_ms(2);
		return;
	}
	if (ul_stage(pick + 4U) != 0) return;
	/* A look without a fire leaves the frame staged: it fits the same subframe number 10 ms on. */
	for (unsigned n = 0; ul_look(pick) == 0 && st.on && burst && n < reuse_looks; n++) {
		const uint32_t next = pick + 10U;

		if (next > last || next < sf_after(500) || cqi_occasion(next + 4U) || ack_bit(next + 4U) != st.ack ||
		    ul_plan(next + 4U, &render, mac, &block) != (int)st.size || render != st.render ||
		    block.rv != st.block.rv || memcmp(mac, st.mac, st.size) != 0) {
			break;
		}
		pick = next;
	}
	if (a.home < 8U) a.home = (uint8_t)((a.home + 3U) % 8U); /* not seen yet: another one */
}

/* The SR and CQI places of a Reconfiguration hold from then on instead of the Msg4's (36.331 5.3.10.6). */
static void ded_take(void)
{
	const struct s3_lte_ded *d = s3_softsim_ded();

	if (d == NULL || d->n == a.ded_n) return;
	a.ded_n = d->n;
	if (d->sr) {
		a.sr.sr_present = true;
		a.sr.resource = d->sr_resource;
		a.sr.index = d->sr_index;
	}
	if (d->cqi) {
		a.sr.cqi_present = true;
		a.sr.cqi_pmi_index = d->cqi_pmi_index;
		a.sr.ri_present = d->ri;
		a.sr.ri_index = d->ri_index;
	}
	if (d->aperiodic) a.sr.cqi_aperiodic = d->aperiodic;
	if (d->beta) a.sr.beta = d->beta;
}

/* A reply for the oldest received SRB1 PDU (or the follow-up of the last one), once the transmitter is free. */
static void answer(struct rach_dl_state *dl, uint32_t sf)
{
	struct s3_lte_srb1_event ev = {0};
	struct s3_lte_nas_dl msg = {0};
	uint8_t auth = 0;
	size_t size = 0;
	int n = 0;

	if (a.cur == &a.srb2 || a.tx.submitted < a.tx.length) return;
	if (a.follow) {
		if (open_blocks(&a.tx) && sf < a.open_until) return;
		n = s3_softsim_srb1_followup(&ev, dl->reply, sizeof(dl->reply));
		a.follow = false;
	} else {
		uint8_t *pdu = s3_lte_srb1_rx_peek(&dl->rx, &size);

		if (pdu == NULL) return;
		n = s3_softsim_answer_srb1(pdu, size, &ev, &msg, &auth, dl->reply, sizeof(dl->reply));
		s3_lte_srb1_rx_pop(&dl->rx);
		a.follow = n > 0 && ev.followup != S3_LTE_REPLY_NONE;
		a.released |= ev.rrc == S3_LTE_RRC_DL_CONNECTION_RELEASE;
		ded_take();
		if (ev.nas) rach_nas_facts(&lte_ue_get()->facts, &msg, auth, n);
		if (msg.type == S3_LTE_EMM_ATTACH_REJECT) con_print("a20: Attach Reject, cause %u", msg.cause);
	}
	if (n <= 0) return;
	/* Un-ACKed blocks of what we sent before are owed as RLC resends; its PDUs stay for the eNB's NACKs. */
	(void)s3_lte_srb1_queue_carry(&a.tx, &a.s1retx, (uint8_t *const[]){dl->sdu, a.s1prev}, dl->reply, (size_t)n,
				      true);
	memset(dl->reply, 0, sizeof(dl->reply));
	if (ev.reply == S3_LTE_REPLY_AUTH_RESPONSE) reach(st_auth);
	if (ev.reply == S3_LTE_REPLY_RRC_SMC_COMPLETE) reach(st_security);
	if (ev.reply == S3_LTE_REPLY_RECONFIG_COMPLETE) reach(st_bearer); /* the Attach Accept is in: address known */
}

/* One received transport block. True when it carries a timing advance command. */
static bool dl_mac(struct rach_dl_state *dl, uint32_t sf, int length)
{
	struct s3_lte_srb1_rx_result r = {.ta = -1};
	(void)s3_lte_srb1_rx_mac(&dl->rx, dl->tb, (size_t)length, &r);
	const int answered = s3_softsim_udp_rx_mac(dl->tb, (size_t)length, ms_of(sf));

	if (r.ta >= 0) a.ta += r.ta - 31;
	if (r.kind != S3_LTE_SRB1_RX_NONE) reach(st_complete); /* SRB1 traffic: the eNB has our SetupComplete */
	if (r.kind & S3_LTE_SRB1_RX_STATUS) (void)s3_lte_srb1_acked(&a.tx, &r.status, ms_of(sf));
	struct s3_lte_dl_mac mac;
	const int sdus = s3_lte_dl_mac_demux(dl->tb, (size_t)length, &mac);

	for (int i = 0; i < sdus; i++) {
		const struct s3_lte_dl_sdu *sdu = &mac.sdu[i];

		if (sdu->lcid > 2U && sdu->lcid <= 10U) data_bytes += sdu->size; /* a DRB */
		if (sdu->lcid != 2U || sdu->size < 2U || !(sdu->bytes[0] & 0x80U)) continue; /* an AMD PDU on SRB2 */
		const uint16_t sn = (uint16_t)((sdu->bytes[0] & 3U) << 8 | sdu->bytes[1]);

		if (!a.srb2_heard || ((sn + 1U - a.srb2_next) & 1023U) < 512U) a.srb2_next = (sn + 1U) & 1023U;
		a.srb2_heard = true;
		a.srb2_poll |= (sdu->bytes[0] & 0x20U) != 0U;
	}
	if (answered == 1) reach(st_reply);
	return r.ta >= 0;
}

/* The PUSCH on a TA command copy: pending data or padding, 3 PRB at the last grant's MCS, carrying the
 * HARQ-ACK. */
static void ta_row(uint32_t t)
{
	int ret;

	a.ta_cmd.row_at = t;
	predict(t, 3, 0); /* the grants on the copies: mostly MCS 0 */
	a.cur->pad = true;
	ret = ul_stage(t + 4U);
	if (ret == 0) ret = ul_look(t);
	a.cur->pad = false;
	s3_lte_srb1_drop_padding(a.cur);
	if (ret == 1) a.ta_cmd.fired_at = t;
}

/* The next grant for a CQI report, 0 none: repeated 8 ms apart, waited for 40 ms; mode 3-1 only. */
static uint32_t cqi_aim(uint32_t from)
{
	const uint32_t t = a.cq_at + (from - a.cq_at + 7U) / 8U * 8U;

	return a.cq_at != 0U && a.sr.cqi_aperiodic == 5U && t <= a.cq_at + 40U ? t : 0U;
}

static void cqi_row(uint32_t t)
{
	const uint32_t asked = a.cq_at;

	a.pred_nprb = a.cq_nprb;
	a.pred_mcs = 29;
	if (ul_stage(t + 4U) == 0) (void)ul_look(t);
	unstage();
	if (a.cq_at == asked && t >= asked + 32U) a.cq_at = 0;
}

static const struct radio_request any_dci = {.want = RADIO_WANT_DL | RADIO_WANT_UL | RADIO_WANT_FAST};

/* The next subframe to listen in, each one mod 8 in turn: a rhythm of ours could miss the eNB's for good. */
static uint32_t listen_sf(void)
{
	static uint8_t covered;

	return s3_lte_listen_next(sf_after(600), &covered);
}

/* A control look. Back to back they are 3-4 ms apart (copies 8 ms): in a TA command's window until a copy is seen, and on
 * a link that goes on. */
static void ta_step(uint32_t sf)
{
	struct look l;

	unstage();
	/* No frame is staged: three control symbols (a quarter of the subframes have them). */
	const bool found = look(&l, sf, radio_control_words, any_dci) == 0 && l.c.dl_found;

	if (l.ret == 0) look_heard(&l, sf);
	if (l.ret == 0 && l.c.order) a.order_at = sf;
	if (found) dl_seen(&l, sf);
}

static void dl_step(struct rach_dl_state *dl)
{
	struct look l;
	uint32_t sf = sf_after(1000);
	const bool watch = a.q_end != 0U && !a.idle;

	if (a.dl_aim >= sf && a.dl_aim < sf + copy_sf) {
		sf = a.dl_aim; /* a copy of a block a control look saw */
	} else if (watch) {
		const unsigned want = watch_phase + a.w_phase++ % watch_phases;

		sf += (want + 2U * copy_sf - (sf - a.last_fire) % copy_sf) % copy_sf;
		if (a.dl_turns != 0U) a.dl_turns--;
	} else if (((sf - a.last_dl) & 1U) == 0U && sf - a.last_dl < 16U) {
		sf++; /* the eNB repeats a block every 8 ms: an odd step between captures meets one of the copies */
	}
	a.dl_aim = 0;
	a.last_dl = sf;
	st.on = false;
	if (look(&l, sf, radio_block_words, (struct radio_request){.want = RADIO_WANT_DL | RADIO_WANT_UL}) != 0) return;
	look_heard(&l, sf);
	if (l.c.order) a.order_at = sf;
	if (!l.c.dl_found) return;
	struct radio_dl_grant g = l.c.dl;
	const unsigned h = g.harq & 7U;

	if (g.mcs >= 29U) {
		g.tbs = sf < a.dl_tbs_sf[h] + 40U ? a.dl_tbs[h] : 0U; /* an older size would make a decode that can only fail */
		g.modulation = (uint8_t)(2U * (g.mcs - 28U));
	} else {
		a.dl_tbs[h] = g.tbs;
		a.dl_tbs_sf[h] = sf;
	}
	if (a.dl_ndi[h] == g.ndi && ms_of(sf) - a.dl_ndi_ms[h] < 40U) { /* a fresh copy of a block we have */
		a.dl_read[sf % 8U] = sf;
		return;
	}
	const int length = g.unsupported || g.tbs == 0U ? -ENOTSUP :
			   radio_block(&l.span, l.start, sf, &l.c, &g, dl->tb, sizeof(dl->tb));

	if (length <= 0) {
		const uint32_t soon = sf_after(1000);

		a.missed++;

		/* The eNB resends the block 8 ms on (5 copies): the next copy that can still be captured. */
		for (uint32_t n = sf + copy_sf; n <= sf + 4U * copy_sf && a.dl_aim == 0U; n += copy_sf) {
			if (n >= soon) a.dl_aim = n;
		}
		if (g.tbs == ta_tbs && sf + S3_LTE_TA_SPAN >= s3_lte_ta_near(&a.ta_cmd, sf) &&
		    sf <= s3_lte_ta_near(&a.ta_cmd, sf) + S3_LTE_TA_SPAN) ta_seen(sf, false);
		return;
	}
	a.read++;
	a.dl_read[sf % 8U] = sf;
	a.dl_ndi[h] = g.ndi;
	a.dl_ndi_ms[h] = (uint16_t)ms_of(sf);
	/* No HARQ-ACK on the PUCCH: it cost ~30 ms of captures per block and drew 16QAM/64QAM blocks that fail in the
	 * cable's precoder null. */
	if (dl_mac(dl, sf, length)) ta_seen(sf, true);
}

/* A packet to send: its bytes are counted, the watch for the answer starts anew. */
static void packet_out(int n)
{
	data_bytes += (unsigned)n;
	a.q_end = a.dl_turns = 0;
	a.idle = false;
}

/* The link is up once the Attach Complete has gone: the first call tells the hold the address, the later ones ask it for
 * the first packet. */
static void link_start(uint32_t sf)
{
	const uint8_t *pdu = NULL;

	if (a.stage >= st_message || s3_softsim_bearer() == NULL || a.follow || a.cur == &a.srb2 || a.tx.submitted < a.tx.length ||
	    (open_blocks(&a.tx) && sf < a.open_until)) {
		return;
	}
	reach(st_bearer);
	const int n = s3_softsim_hold_first(&pdu);

	a.over = n == -ENODATA || n == -ENOTSUP;
	if (!a.up && !a.over) { /* what comes down before our first packet is acknowledged too */
		struct s3_lte_up *up = s3_softsim_udp();

		up->tx = (struct s3_lte_srb1_tx){.logical_channel_group = up->lcg, .lcid = up->lcid};
		up->state = S3_LTE_UP_ANSWERED; /* not idle: idle hears nothing */
		a.up = true;
	}
	if (n <= 0) return;
	packet_out(n);
	s3_lte_up_resend_start(s3_softsim_udp());
	a.cur = &s3_softsim_udp()->tx;
	(void)s3_lte_srb1_queue(a.cur, pdu, (size_t)n);
	reach(st_message);
}

/* The next packet, by the 10 MHz phone's rule: once the last one is answered, or S3_LTE_SESSION_REPLY_MS after it went. */
static void packet_next(struct s3_lte_up *up, unsigned ms)
{
	if (!s3_lte_up_room(up)) return;
	if (!(up->answered >> up->query & 1U) && (a.q_end == 0U || ms <= a.q_end + S3_LTE_SESSION_REPLY_MS)) return;
	if (up->query >= 4U) { /* its record holds S3_LTE_SESSION_MAX: 4.. become 2.. again (even: two packet buffers in turn) */
		up->query -= 2U;
		up->answered = up->answered >> 2 | (up->answered & 1U);
	}
	const int n = s3_softsim_hold_next(up->query + 1U);

	if (n > 0) packet_out(n);
}

/* Our RLC STATUS for the downlink, when the eNB polled. */
static void status(struct rach_dl_state *dl, uint32_t sf)
{
	uint8_t pdu[4]; /* one NACK: what the smallest grant holds beside a BSR (3 PRB, MCS 0: 7 bytes); a longer one never went */

	if (dl->rx.rlc.status_needed && !a.tx.control_pending) {
		const int n = s3_lte_rlc_am_status(&dl->rx.rlc, pdu, sizeof(pdu));

		if (n > 0 && s3_lte_srb1_control(&a.tx, pdu, (size_t)n) == 0) dl->rx.rlc.status_needed = false;
	}
	if (a.srb2_poll && !a.srb2.control_pending) {
		const struct s3_lte_rlc_status ack = {.ack_sn = a.srb2_next};
		const int n = s3_lte_rlc_status_encode(&ack, pdu, sizeof(pdu));

		if (n > 0 && s3_lte_srb1_control(&a.srb2, pdu, (size_t)n) == 0) a.srb2_poll = false;
	}
	/* The bearer's STATUS while its transmitter is on. */
	struct s3_lte_srb1_tx *drb = &s3_softsim_udp()->tx;

	const bool data = drb->submitted < drb->length || (drb->retx != NULL && drb->retx->queued != 0U);

	if (a.up && a.cur == drb && !drb->control_pending && !(data && a.status_last) && s3_lte_up_status_due(s3_softsim_udp(), ms_of(sf))) {
		const int n = s3_lte_up_status(s3_softsim_udp(), pdu, sizeof(pdu), ms_of(sf));

		if (n > 0 && s3_lte_srb1_control(drb, pdu, (size_t)n) == 0) {
			s3_lte_up_status_sent(s3_softsim_udp(), pdu, (size_t)n, ms_of(sf));
			a.status_last = true;
		}
	}
}

static int rach20(const uint8_t *ccch, uint8_t *block, size_t cap, struct esp_sdr_rar *rar,
		  uint32_t *msg3_sf);
static int si_read(unsigned subframes);

/* The 10 MHz reply watch (s3_lte_up_watch) from the packet fully sent: early NACK of the reply's SN, RLC resends
 * and polls; only the glue is here. The downlink goes first for dl_turns_query captures. */
static void reply_watch(uint32_t sf)
{
	struct s3_lte_up *up = s3_softsim_udp();
	struct s3_lte_srb1_tx *drb = &up->tx;
	const unsigned ms = ms_of(sf);

	if (a.stage < st_message) return;
	packet_next(up, ms);
	a.idle = (up->answered >> up->query & 1U) && !s3_lte_up_watching(up);
	if (a.idle) a.dl_turns = 0;
	if (!a.idle && a.q_end == 0U && drb->submitted == drb->length && !(open_blocks(drb) && sf < a.open_until)) {
		a.q_end = (uint16_t)ms;
		if (a.stage < st_reply) a.dl_turns = dl_turns_query;
		s3_lte_up_watch(up, ms);
	}
	/* Its poll here, its early NACK in status(), its resends below. */
	if (up->acked_sn != a.poll_acked || drb->submitted < drb->length) {
		a.poll_acked = up->acked_sn;
		a.polls = 0;
		a.poll_sf = sf;
	} else if (sf > a.poll_sf + poll_ms && s3_lte_up_poll_again(up) == 0) {
		a.poll_sf = sf;
		if (++a.polls >= poll_max) up->holes++; /* maxRetxThreshold: the bearer is lost (36.322 5.2.1) */
	}
	if (drb->retx != NULL && (drb->retx->queued != 0U) != drb->retx->armed) {
		s3_lte_srb1_resend_arm(drb, drb->retx->queued != 0U);
	}
}

/* A new sync within a link: the steering takes small steps only and does not come back from a large error. The subframe
 * numbers go on; without a sync nothing changes. */
static void resync(void)
{
	int off;
	const int ret = radio_resync(&off);

	if (ret != 0) con_print("a20: no new sync: %d", ret);
	else con_print("a20: new sync: the clock was off by %d samples", off);
}

/* The eNB stopped serving us (TA timer ran out; it sends PDCCH orders): a random access with our C-RNTI MAC CE
 * and a short BSR brings the connection back, as the 10 MHz knock. 0 when a DCI for us followed the Msg3. */
static int knock(struct rach_dl_state *dl)
{
	struct esp_sdr_rar rar = {0};
	struct look l;
	uint32_t msg3 = 0;
	uint8_t bsr;
	bool ta4 = false; /* the eNB's TA command seen at Msg3 + 4 (else it came at + 3) */

	(void)s3_lte_srb1_pending(a.cur, &bsr);
	const uint8_t marker[ESP_SDR_MSG3_CCCH_BYTES] = {S3_LTE_KNOCK_MARKER, (uint8_t)(a.rnti >> 8), (uint8_t)a.rnti, bsr};

	a.knocks++;
	a.failed++;
	unstage();
	int ret = cell_there() ? rach20(marker, dl->tb, sizeof(dl->tb), &rar, &msg3) : -ENOMSG;

	/* The answer mostly sits at Msg3 + 4: the first look there, then every subframe mod 8. */
	for (uint32_t sf = MAX(sf_after(600), msg3 + 4U); ret == 0 && sf < msg3 + 44U; sf = listen_sf()) {
		const bool found = look(&l, sf, radio_control_words, any_dci) == 0 && (l.c.ul_found || l.c.dl_found);

		if (!found) continue;
		look_heard(&l, sf);
		ta4 = l.c.dl_found && l.c.dl.tbs == ta_tbs && sf == msg3 + 4U;
		break;
	}
	if (ret == 0 && a.heard < msg3) ret = -ENOMSG;
	a.gone += ret != 0 && msg3 != 0U;
	if (msg3 == 0U) {
		resync();
		/* Still none after a new sync: the cell may have moved its preambles and PUCCH (SIB2, by SIB1's valueTag; 36.331 5.2.2). */
		if (a.failed == 2U) (void)si_read(24);
	}
	if (ret != 0) return ret;
	/* Back: the RAR's timing, both transmitters' HARQ flushed (un-ACKed RLC data offered again). */
	a.revived++;
	a.noseed = 0;
	a.home &= 7U; /* the eNB may serve the new access on another process: learn it again */
	memset(a.votes, 0, sizeof(a.votes));
	a.ta = rar.timing_advance;
	s3_lte_srb1_knocked(&a.tx);
	s3_lte_srb1_knocked(&a.srb2);
	s3_softsim_udp_knocked();
	a.again = 0;
	a.last_grant = a.heard;
	a.ta_cmd.ref = msg3 + (ta4 ? 4U : 3U); /* the command that comes with the answer */
	a.ta_cmd.seen_at = 1;
	a.ta_cmd.fired_at = 0;
	return 0;
}

/* Before a knock: true when a DCI for us came in the last live_sf, or a listen (control looks) finds one now. */
static bool alive(void)
{
	const uint32_t until = sf_after(0) + live_sf;

	if (a.heard + live_sf > sf_after(0)) return true;
	for (const uint32_t was = a.heard; a.heard == was && sf_after(0) < until;) ta_step(listen_sf());
	return a.heard + live_sf > until;
}

/* A long link: its ms times go back by link_ms_back before they outgrow 16 bits (as rach_time_back() at 10 MHz). */
static void time_back(void)
{
	struct s3_lte_up *up = s3_softsim_udp();
	uint16_t *const at[] = {&a.q_end, &up->query_end};

	for (unsigned i = 0; i < ARRAY_SIZE(at); i++) *at[i] = *at[i] > link_ms_back ? *at[i] - link_ms_back : *at[i] != 0;
	memset(a.dl_ndi_ms, 0, sizeof(a.dl_ndi_ms));
	a.s1retx.status_at = a.s1retx.poll_at = up->retx.status_at = up->retx.poll_at = 0;
	up->rx.expect_at = up->rx.poll_at = up->rx.nack_at = up->rx.open_at = 0;
	a.ms0 += link_ms_back;
}

/* From the Msg4 to the link's end: no bearer in time, the cell let us go, the hold is done with it, a packet is lost for
 * good, or the knocks are used up. */
static void session(struct rach_dl_state *dl)
{
	for (;;) {
		const uint32_t sf = sf_after(0);

		if (ms_of(sf) > link_ms_max) time_back();
		if (a.heard + live_sf > sf) a.failed = a.gone = 0;
		if (a.over || !s3_softsim_hold_keep()) break;
		if (a.up ? s3_softsim_udp()->holes || a.failed >= knock_max || a.gone >= gone_max :
			 ms_of(sf) >= sign_in_ms) break;
		answer(dl, sf);
		if (a.released) break; /* the keys are gone: nothing more on this link */
		link_start(sf);
		status(dl, sf);
		reply_watch(sf);
		(void)s3_lte_srb1_tick(&a.tx, ms_of(sf), a.sr.t_poll_ms);
		struct s3_lte_srb1_tx *drb = a.up ? &s3_softsim_udp()->tx : NULL;
		/* An SRB1 block the eNB asked for again keeps its HARQ process: no STATUS ahead of it. */
		const bool hold = again_wanted(&a.tx) && sf < a.open_until;

		a.cur = pending(&a.srb2) > 0U ? &a.srb2 : owed(&a.tx) > 0U || hold || drb == NULL ? &a.tx : drb;
		/* With uplink waiting, every second step still listens: the eNB drops the connection after ~0.5 s without an
		 * RLC STATUS. TA command first: a PUSCH on its copy, else listen in its window. */
		const uint32_t from = sf_after(stage_lead_us), target = s3_lte_ta_aim(&a.ta_cmd, from, S3_LTE_TA_GAP);

		/* Knock on a PDCCH order, or after two SRs without a DCI 0 or a long silence, and a listen with no DCI for us. */
		const bool order = a.order_at > a.heard, silent = sf > a.heard + (a.up ? silent_sf : silent_sf / 4U);
		const bool due = (a.stage >= st_complete || silent) && a.failed < knock_max && sf > a.last_sr + sr_answer_sf &&
				 s3_lte_knock_due(0, true, order || silent ? 2U : a.noseed, ms_of(sf), a.up ? S3_LTE_HOLD_END_MS : sign_in_ms);

		/* A link, but for its first packet and that one's watch: all phases count, and a copy once seen goes first. */
		const bool going = a.up && (a.stage != st_message || s3_softsim_udp()->query != 0U ||
					    (a.q_end != 0U && ms_of(sf) > a.q_end + (unsigned)S3_LTE_SESSION_REPLY_MS));

		/* A command is on air, not answered yet, and the step of its later copies not known: a look at the second one's
		 * later place. (Not the command right after the Msg4 or a knock: its place is only assumed.) */
		const uint32_t c = s3_lte_ta_near(&a.ta_cmd, sf), soon = sf_after(600);
		const uint32_t pin = !a.ta_grid && c > a.ta_cmd.ref && a.ta_cmd.fired_at < c && soon > c && soon <= c + 9U ? c + 9U : 0U;

		if (due && !order && alive()) {
			a.noseed = 0; /* alive: two more SRs before the next knock */
		} else if (due) {
			(void)knock(dl);
		} else if ((going || !a.up) && a.dl_aim >= sf_after(1000)) {
			dl_step(dl);
		} else if (pin != 0U) {
			ta_step(pin);
			a.ta_grid = true; /* no copy there: the others are in step with ref */
		} else if (target != 0U && target <= from + 2U && !cqi_occasion(target + 4U)) {
			ta_row(target);
		} else if (cqi_aim(from) != 0U && cqi_aim(from) <= from + 2U && (target == 0U || cqi_aim(from) + 19U < target)) {
			cqi_row(cqi_aim(from));
		} else if (target != 0U && target < from + 8U) {
			sdr_sleep_us(500); /* a look would pass the time to stage it */
		} else if ((target != 0U && target < from + ta_wait_sf) || ta_listen(sf)) {
			ta_step(sf_after(600));
		} else if (a.stage >= st_complete && sf > radio_steered() + clock_sf) {
			dl_step(dl);
		} else if (a.dl_turns == 0U && (owed(a.cur) > 0U || (again_wanted(a.cur) && sf < a.open_until)) &&
		    (sf < a.burst_until || sf < a.msg4_sf + 140U || (a.turn++ & 1U) == 0U)) {
			ul_step(target != 0U ? target - 19U : UINT32_MAX);
		} else if (going && a.dl_aim < sf_after(1000)) {
			if (a.dl_turns != 0U) a.dl_turns--;
			ta_step(listen_sf());
		} else {
			dl_step(dl);
		}
		if (a.stage < st_complete && a.tx.submitted == a.tx.length && a.tx.confirmed == a.tx.length) {
			reach(st_complete);
		}
	}
}

/* PRACH, RAR and the Msg3 (MAC PDU from ccch). 0 with *rar and the Msg3's subframe in *msg3_sf. */
static int rach20(const uint8_t *ccch, uint8_t *block, size_t cap, struct esp_sdr_rar *rar,
		  uint32_t *msg3_sf)
{
	static const uint8_t redundancy[] = {0, 2, 3, 1};
	struct lte20_control control = {0};
	struct esp_sdr_rar rars[4];
	const float prach_cfo = lte20_ul_cfo_hz(cell.cfo_hz, a.rest.dl_hz, a.rest.prach_hz);
	uint32_t prach_sf = lte20_rx_next(&cell, 1, 0, 70000);

	while (!esp_sdr_prach_format0_opportunity(lte20_sib2.prach_index, (cell.sfn0 + prach_sf / 10U) % 1024U,
						 prach_sf % 10U)) {
		prach_sf++;
	}
	/* The preamble is made for RB 7 of 50 PRB (phy10_prach.c). */
	const float shift_hz = prach_cfo + ((float)LTE20_PRACH_RB - LTE20_PRACH_FIXTURE_RB) * lte_rb_hz +
			       (LTE20_UL_MHZ - LTE20_PRACH_LO_MHZ) * 1e6f;
	int ret = lte_fire_prach(preamble, shift_hz, (uint32_t)lte20_rx_cycle(&cell, prach_sf), LTE20_PRACH_LO_MHZ, LTE20_DL_MHZ);

	if (ret != 0) return ret;
	const uint32_t rar_sf = prach_sf + 4U;
	/* RA-RNTI = 1 + the PRACH's subframe (FDD). */
	const int length = lte20_rx_block(&cell, rar_sf, (uint16_t)(1U + prach_sf % 10U), block, cap, &control);
	const int count = length > 0 ? esp_sdr_rar_parse(block, (size_t)length, rars, 4) : 0;
	int found = -1;

	for (int i = 0; i < count; i++) {
		if (rars[i].rapid == rapid) found = i;
	}
	if (found < 0) return -ENOMSG;
	*rar = rars[found];
	const unsigned riv = (rar->ul_grant >> 9) & 1023U, mcs = (rar->ul_grant >> 5) & 15U, delay = (rar->ul_grant >> 1) & 1U;
	uint32_t rb_start, rb_count;
	unsigned render_rb = 0, k;
	int shift = 0;
	uint32_t tx_sf = 0;

	ret = riv_to_rb(riv, LTE20_NPRB, &rb_start, &rb_count) ? -EINVAL : lte20_pusch_map(rb_start, rb_count, &render_rb, &shift);
	for (k = 0; ret == 0 && k < ARRAY_SIZE(redundancy); k++) {
		tx_sf = rar_sf + 6U + delay + 8U * k;
		if ((int64_t)(lte20_rx_cycle(&cell, tx_sf) - sdr_cycles64()) > 8400 * (int64_t)cycles_per_us) break;
	}
	if (ret == 0 && k == ARRAY_SIZE(redundancy)) ret = -ETIME;
	if (ret == 0) {
		struct esp_sdr_pusch_allocation grant = pusch(tx_sf, render_rb, rb_count, mcs);

		grant.rnti = rar->temp_crnti;
		grant.rv = redundancy[k];
		ret = msg3_real_encode_request(&grant, ccch);
		if (ret == 0) ret = render_frame();
		if (ret == 0 && shift != 0) ret = msg3_real_stage_shift_rb(shift);
	}
	if (ret == 0) ret = lte_fire_pusch(uplink_at(tx_sf, (int)rar->timing_advance), LTE20_UL_MHZ, LTE20_DL_MHZ);
	*msg3_sf = tx_sf;
	return ret;
}

/* PSS search without apps/cell_scan's FFT tables (48 KB): its 67 samples at 1 MS/s in four blocks, summed by power
 * (each block holds +-4 kHz). Its memory is transmit bank 2. */
enum { pss_len = CS_PSS_LEN, pss_blocks = 4, pss_block = (pss_len + pss_blocks - 1) / pss_blocks };
struct search {
	float x[2 * 1024];              /* the burst at 1 MS/s */
	float ref[3][pss_len][2];       /* roots_make() */
};

/* The roots' references (unit energy, through the decimator). */
static void roots_make(float ref[3][pss_len][2])
{
	memset(ref, 0, sizeof(float) * 3 * pss_len * 2);
	for (int q = 0; q < 3; q++) {
		float e = 0;

		for (int m = 0; m < pss_len; m++) {
			for (int k = 0; k < 62; k++) {
				float dr, di;

				cs_pss_value(q, k, &dr, &di);
				const float g = cs_cic(cs_tone_hz(k)), a = 2.0f * (float)M_PI * cs_tone_hz(k) * (float)m / CS_FS;
				ref[q][m][0] += g * (dr * cosf(a) - di * sinf(a));
				ref[q][m][1] += g * (dr * sinf(a) + di * cosf(a));
			}
			e += ref[q][m][0] * ref[q][m][0] + ref[q][m][1] * ref[q][m][1];
		}
		for (int m = 0; m < pss_len; m++) ref[q][m][0] /= sqrtf(e), ref[q][m][1] /= sqrtf(e);
	}
}

/* One reference turned by cfo_hz. */
static void pss_turn(const float ref[pss_len][2], float cfo_hz, float t[pss_len][2])
{
	for (int m = 0; m < pss_len; m++) {
		const float a = 2.0f * (float)M_PI * cfo_hz * (float)m / CS_FS, co = cosf(a), si = sinf(a);

		t[m][0] = ref[m][0] * co - ref[m][1] * si;
		t[m][1] = ref[m][0] * si + ref[m][1] * co;
	}
}

/* The block sums of y conj(t); returns their power. */
static float pss_sums(const float *y, const float t[pss_len][2], float s[pss_blocks][2])
{
	float p = 0;

	for (int b = 0; b < pss_blocks; b++) {
		s[b][0] = s[b][1] = 0;
		for (int m = b * pss_block; m < MIN(pss_len, (b + 1) * pss_block); m++) {
			s[b][0] += y[2 * m] * t[m][0] + y[2 * m + 1] * t[m][1];
			s[b][1] += y[2 * m + 1] * t[m][0] - y[2 * m] * t[m][1];
		}
		p += s[b][0] * s[b][0] + s[b][1] * s[b][1];
	}
	return p;
}

/* The PSS and SSS of a burst at 1 MS/s: 0 with *pci and *cfo_hz (cell - LO). Per root and offset (-16..16 kHz, 8 kHz
 * steps) the best lag; the best root's five (the true one and Zadoff-Chu aliases, offset traded for lag) get their
 * offset from the blocks' phase steps and an SSS (cell_scan's sss.c): the best SSS wins. */
static int pss_sss(const struct search *w, int n, int *pci, float *cfo_hz)
{
	const float *const x = w->x;
	struct pss_cand cand[3][5] = {0}, c;
	struct sss_hit h, best = {0};
	float t[pss_len][2], s[pss_blocks][2];
	int root = 0;
	float top = 0;

	for (int r = 0; r < 3; r++) {
		for (int i = 0; i < 5; i++) {
			float e = 0;

			pss_turn(w->ref[r], (float)(8000 * (i - 2)), t);
			for (int m = 0; m < pss_len - 1; m++) e += x[2 * m] * x[2 * m] + x[2 * m + 1] * x[2 * m + 1];
			for (int l = 0; l + pss_len <= n; l++) {
				const float *y = x + 2 * l;

				e += y[2 * pss_len - 2] * y[2 * pss_len - 2] + y[2 * pss_len - 1] * y[2 * pss_len - 1];
				const float v = e > 0.0f ? (float)pss_blocks * pss_sums(y, t, s) / e : 0.0f;

				e -= y[0] * y[0] + y[1] * y[1];
				if (v > cand[r][i].metric) cand[r][i] = (struct pss_cand){v, (float)(8000 * (i - 2)), r, l};
			}
			if (cand[r][i].metric > top) top = cand[r][i].metric, root = r;
		}
	}
	for (int i = 0; i < 5; i++) {
		c = cand[root][i];
		if (c.metric < CS_PSS_MIN) continue;
		for (int it = 0; it < 2; it++) { /* the offset left: the phase step from block to block */
			float re = 0, im = 0;

			pss_turn(w->ref[root], c.cfo_hz, t);
			(void)pss_sums(x + 2 * c.pos, t, s);
			for (int b = 1; b < pss_blocks; b++) {
				re += s[b][0] * s[b - 1][0] + s[b][1] * s[b - 1][1];
				im += s[b][1] * s[b - 1][0] - s[b][0] * s[b - 1][1];
			}
			c.cfo_hz += atan2f(im, re) * CS_FS / (2.0f * (float)M_PI * (float)pss_block);
		}
		sss_detect(x, n, &c, &h);
		if (h.metric > best.metric && h.layout == CS_FDD_NORMAL && fabsf(c.cfo_hz) < 20000.0f) {
			best = h;
			*pci = 3 * h.nid1 + root;
			*cfo_hz = c.cfo_hz;
		}
	}
	/* cell_scan's "weak" level: lte20_rx_sync()'s MIB checks the PCI. */
	return best.metric >= CS_SSS_WEAK && best.metric >= 2.0f * best.second ? 0 : -ENOMSG;
}

static unsigned only_pci; /* the one cell number wanted; above 503: any */

/* The cell's PCI and offset (cell - LO, Hz, within +-20 kHz) from its PSS and SSS at the carrier centre. Bursts
 * 5.85 ms apart: their phase walks 0.85 ms through the 5 ms of the PSS. */
static int cell_find(float *cfo_hz)
{
	size_t words;
	struct search *const w = (struct search *)esp_sdr_tx_loop_buf(2, &words);
	int pci = 0, ret = -ENOMSG;
	bool hidden = false; /* only a neighbour with the pinned cell's PSS root is seen */
	roots_make(w->ref);
	uint64_t at = sdr_cycles64();

	for (unsigned k = 0; k < 12U && ret == -ENOMSG; k++) {
		struct esp_sdr_rx_burst b;

		at += 1404000U;
		while (at < sdr_cycles64() + 480000U) at += 1200000U;
		sdr_sleep_us((uint32_t)((at - sdr_cycles64()) / cycles_per_us) - 1000U);
		if (esp_sdr_rx_capture_at(ESP_SDR_RATE_16MSPS, ESP_SDR_SAMPLES_MAX, &b, at, 3000, NULL) != 0) continue;
		ret = pss_sss(w, cs_decimate(b.words, (int)b.count, 0, w->x), &pci, cfo_hz);
		if (ret == 0 && only_pci < 504U && (unsigned)pci != only_pci) ret = -ENOMSG, hidden |= (unsigned)pci % 3U == only_pci % 3U;
	}
	/* The pinned cell behind it: the sync on its own pilots, its MIB and its SIB1 (all by its number) tell whether it is there. */
	if (ret != 0 && hidden) ret = 0, pci = (int)only_pci;
	if (ret == 0) LTE20_PCI = (uint16_t)pci;
	return ret;
}

/* Frame sync on the cell (radio tuned): its PCI, xtal_ppb steered to the cell (the PSS's offset, then the CRS's), cell
 * filled. 0 or an errno. */
static bool xtal_learned; /* a sync steered xtal_ppb to the cell: xtal_keep() stores it */

static int sync20(void)
{
	const int32_t base = xtal_ppb;
	float off = 0;
	int ret = cell_find(&off);

	/* The receiver removes CFO per symbol only (2 kHz costs ~5 dB CRS SNR), so the crystal correction follows the
	 * cell (PLL step 1.4 kHz at 2.6 GHz): by the PSS, then once more by the sync if that is still off. */
	for (int k = 0; ret == 0 && k < 2 && (k == 0 || fabsf(off) > cfo_steer_hz); k++) {
		if (fabsf(off) > cfo_steer_hz) {
			xtal_ppb -= (int32_t)lroundf(off * 1000.0f / LTE20_DL_MHZ);
			ret = radio_prepare();
		}
		if (ret == 0) ret = lte20_rx_sync(&cell);
		if (ret == -ENOTSUP && cell.nprb != LTE20_NPRB) (void)lte_wrong_width(cell.nprb);
		off = cell.cfo_hz;
	}
	if (ret == 0) xtal_learned = true;
	else xtal_ppb = base;
	return ret;
}

/* Keep the crystal value the cell taught (radio idle: flash writes stall the CPU), when it moved by more than
 * xtal_keep_ppb from the stored one, so the next boot starts there. */
static void xtal_keep(void)
{
	enum { xtal_keep_ppb = 500 };
	int32_t stored;

	if (!xtal_learned) return;
	xtal_learned = false;
	if (board_xtal_load(&stored) == 0 && labs((long)(stored - xtal_ppb)) <= xtal_keep_ppb) return;
	con_print("a20: crystal %d ppb learned from the cell: %s", (int)xtal_ppb,
		  board_xtal_store(xtal_ppb) == 0 ? "stored" : "store failed");
}

/* SI-RNTI blocks for up to `subframes` looks (synced): SIB1 (serving PLMN, uplink by its band, valueTag) and, when its
 * valueTag is new, SIB2's PRACH and PUCCH values (lte20_sib2), taken once read twice alike after that SIB1 (a block
 * can pass its CRC and still be wrong). 0 once both are known; -ERANGE: the uplink is out of the radio's reach. */
static bool sib2_known;
static unsigned si_tag = UINT32_MAX;

static int si_read(unsigned subframes)
{
	uint8_t *tb = lte_ue_get()->dl_state->tb;
	struct esp_sdr_sib1_cell c = {0};
	struct esp_sdr_sib2_rach r, seen = {0};
	bool sib1 = false, fresh = false, once = false; /* fresh: SIB2 read in this call; once: seen read once */

	for (unsigned k = 0, j = 0; k < subframes && (!sib1 || !sib2_known); k++, j += sib1) {
		struct lte20_control control = {0};
		uint32_t sf = lte20_rx_next(&cell, 1, 0, 1500);

		/* SIB1: subframe 5 of even frames. SIB2, in the first SI message (36.331 5.2.3): its window opens at subframe
		 * 0 of frames with SFN mod T = 0 for w ms; each of its subframes is tried twice, in turn. */
		for (const unsigned w = (j / 2U) % MAX(c.si_window_ms, 1U);; sf++) {
			const unsigned sfn = (cell.sfn0 + sf / 10U) % 1024U;

			if (!sib1 ? sf % 10U == 5U && sfn % 2U == 0U :
				    (sfn + 1024U - w / 10U) % c.si_period_frames == 0U && sf % 10U == w % 10U) {
				break;
			}
		}
		const int n = lte20_rx_block(&cell, sf, 0xFFFF, tb, 300, &control);

		if (n <= 0) continue;
		if (!sib1 && esp_sdr_sib1_parse(tb, n, &c) == 0) {
			sib1 = true;
			LTE20_UL_MHZ = (uint16_t)lte20_ul_mhz(c.band, LTE20_DL_MHZ);
			s3_lte_ue_band = (uint8_t)c.band;
			(void)s3_softsim_set_serving_plmn((unsigned)c.mcc, (unsigned)c.mnc, (unsigned)c.mnc_digits);
			if (c.si_value_tag != si_tag) {
				si_tag = c.si_value_tag;
				sib2_known = fresh;
				con_print("a20: SIB1 PLMN %03d-%0*d band %u uplink %u MHz valueTag %u PCI %u", c.mcc, c.mnc_digits, c.mnc,
					  c.band, LTE20_UL_MHZ, si_tag, LTE20_PCI);
			}
		} else if (sib1 && !sib2_known && (memset(&r, 0, sizeof(r)), esp_sdr_sib2_parse(tb, (size_t)n, &r) == 0)) {
			const bool again = once && !memcmp(&r, &seen, sizeof(r));

			seen = r;
			once = true;
			if (!again) continue;
			sib2_known = fresh = true;
			lte20_sib2 = r;
			con_print("a20: SIB2 root %u zone %u PRACH cfg %u rb %u, PUCCH n1 %u ds %u nRB-CQI %u nCS %u", r.root,
				  r.zcz, r.prach_index, r.prach_rb, r.n1pucch, r.pucch_delta_shift, r.pucch_cqi_prbs, r.pucch_cs);
		}
	}
	return !sib1 || !sib2_known ? -ENOMSG : LTE20_UL_MHZ != 0U ? 0 : -ERANGE;
}

/* Random access up to the Msg4. 0 with a.rnti, a.ta, a.msg4_sf and the setup's config. */
static int access20(uint8_t *block, size_t cap)
{
	struct lte20_control control = {0};
	struct esp_sdr_rar rar = {0};
	uint8_t ccch[ESP_SDR_MSG3_CCCH_BYTES], random_id[5];
	uint32_t tx_sf = 0;
	int length, ret = -ENOMSG;

	/* The cell's PSS and SSS fade for ~0.1 s at times (a wrong PCI, or none): a new search right away finds it. */
	for (unsigned k = 0; k < 3U && ret == -ENOMSG; k++) ret = sync20();

	if (ret == 0) {
		static uint32_t known; /* another cell: SIB2 is read again */
		const uint32_t now = (uint32_t)LTE20_PCI << 16 | LTE20_DL_MHZ;

		if (known != now) si_tag = UINT32_MAX;
		known = now;
		ret = si_read(24);
		if (ret == -ENOMSG) lte_note(lte_ue_get(), LTE_NOTE_SI_SIB1);
	}
	/* PRACH configurations 0-15 (format 0): the preamble for SIB2's root and zone, made once per change (flash
	 * write, -EAGAIN: the next attempt uses it). */
	if (ret == 0) ret = lte20_sib2.prach_index < 16U ? 0 : -ENOTSUP;
	preamble = lte_prach_preamble(lte_ue_get());
	if (ret == 0) ret = preamble ? phy10_prach_prepare(lte_ue_get(), lte20_sib2.root, lte20_sib2.zcz, rapid) : -ENODEV;
	if (ret == 0) ret = lte20_tune_all(&a.rest); /* the uplink is known now */
	if (ret != 0) return ret;
	uint32_t seed[2];

	sdr_random_fill(seed, sizeof(seed));
	memcpy(random_id, seed, sizeof(random_id));
	esp_sdr_msg3_request(ccch, random_id);
	reach(st_prach);
	ret = rach20(ccch, block, cap, &rar, &tx_sf);
	if (rar.temp_crnti == 0U) return ret != 0 ? ret : -ENOMSG;
	reach(st_rar);
	a.rnti = rar.temp_crnti;
	a.ta = rar.timing_advance;
	if (ret != 0) return ret;
	reach(st_msg3);
	/* The Msg4 comes 4 or 5 subframes after the Msg3, then 4 more copies 8 apart: the looks (5-9 ms each) go to the
	 * copies by turns, then a later start, then anywhere. */
	static const uint8_t msg4_at[] = {4, 13, 20, 29, 38};

	for (unsigned i = 0; i < 12U; i++) {
		const uint32_t at = MAX(i < ARRAY_SIZE(msg4_at) ? tx_sf + msg4_at[i] : 0U, sf_after(1000));

		length = lte20_rx_block(&cell, at, a.rnti, block, cap, &control);
		if (length > 0 && esp_sdr_msg4_setup_request(block, (size_t)length, ccch, &a.sr) == 1) {
			a.msg4_sf = a.ms0 = at;
			reach(st_msg4);
			/* No HARQ ACK: the Msg4 is decoded 15 ms late and the copies' DCIs move; the eNB grants ~84 ms on
			 * (1 PRB) without one. Nothing may delay the return: a 16 ms pause here (any PUCCH, or a sleep) lost
			 * the first grants for 0.1-2 s. */
			return 0;
		}
	}
	return -ENOMSG;
}

/* One row per sign-in (at its link's end). cal: the control capture's offset minus the subframe capture's (samples), the
 * check of the flash layout; heard: our last DCI after the Msg4 (ms); data: bytes since boot. */
static void report(int ret)
{
	static unsigned attempt;

	con_print("a20: attempt %u ret=%d stage=%s cfo=%d ppb=%d cal=%d heard=%d knocks=%u/%u rel=%d ta=%d data=%u gain=%d pci=%u", attempt++, ret,
		  stage_names[a.stage], (int)cell.cfo_hz, (int)xtal_ppb,
		  cell.cal_known[0] && cell.cal_known[1] ? cell.cal[0] - cell.cal[1] : 9999,
		  a.msg4_sf ? (int)(a.heard - a.msg4_sf) : -1, a.knocks, a.revived, a.released, a.ta, data_bytes,
		  lte_ue_get()->config.tx_gain, LTE20_PCI);
	if (a.up) {
		const struct s3_lte_up *up = s3_softsim_udp();

		con_print("a20: link of %u ms: blocks read %u, not read %u; bearer PDUs down %u, the cell's STATUS %u; up %s: SN %u confirmed, next %u; "
			  "down: next SN %u%s, our last STATUS up to %d", (unsigned)(sf_after(0) - a.msg4_sf), a.read, a.missed, up->rx.pdus,
			  up->status_pdus, up->tx.submitted < up->tx.length ? "not all sent" : up->acked_sn == up->tx.next_sequence ? "all confirmed" :
			  "open", up->acked_sn, up->tx.next_sequence, up->rx.vr_r, up->rx.seg_so || up->rx.sdu_open ? " (a packet open)" : "",
			  up->rx.sent_ack_sn);
	} else if (a.msg4_sf != 0U) {
		con_print("a20: sign-in failed: SRB1 %u of %u bytes sent, %u confirmed; the last grant %u PRB, MCS %u, ours %u PRB, MCS %u",
			  (unsigned)a.tx.submitted, (unsigned)a.tx.length, (unsigned)a.tx.confirmed, a.last_nprb, a.last_mcs, st.nprb, st.mcs);
	}
}

int ue20_sign_in(struct lte_ue *ue, int32_t khz, unsigned pci)
{
	struct rach_dl_state *dl = ue->dl_state;
	struct lte_facts *f = &ue->facts;
	const bool named = khz != 0;

	lte_note(ue, LTE_NOTE_RADIO | LTE_NOTE_SYNC);
	if (!named) khz = ue20_cell();
	if (khz == 0) return -ENOMSG; /* no cell we may join */
	ue20_carrier(khz);
	only_pci = pci;
	memset(&a, 0, sizeof(a));
	memset(&st, 0, sizeof(st));
	memset(&dl->rx, 0, sizeof(dl->rx));
	memset(a.dl_ndi, 0xff, sizeof(a.dl_ndi));
	a.cur = &a.tx;
	a.srb2.lcid = 2;
	a.ta_cmd.seen_at = 1;
	int ret = radio_prepare();

	if (ret == 0) ret = access20(dl->tb, sizeof(dl->tb));
	if (ret == 0) {
		const int size = s3_softsim_prepare_attach(a.sr.transaction, a.pdcp, sizeof(a.pdcp));

		ret = size < 0 ? size : 0;
		a.tx = (struct s3_lte_srb1_tx){.pdcp = a.pdcp, .length = (size_t)MAX(size, 0), .report_buffer = true,
					       .logical_channel_group = a.sr.srb1_lcg, .retx = &a.s1retx};
		a.srb2.logical_channel_group = a.sr.srb1_lcg;
		if (a.sr.ta_present) a.ta += (int)a.sr.ta_command - 31;
		a.last_grant = a.msg4_sf + 20U;
		a.heard = a.there = a.msg4_sf;
		a.home = (uint8_t)((a.msg4_sf + 5U) % 8U); /* a guess: Msg4 + 5; MCS 0 (last_mcs) as nearly all grants */
	}
	if (ret == 0) {
		/* The control captures' timing offset is learned on longer captures, before any frame is staged. */
		struct esp_sdr_rx_span span;
		int start;
		for (unsigned k = 0; k < 8U && !cell.cal_known[0]; k++) {
			(void)lte20_rx_capture(&cell, sf_after(400), LTE20_CTRL_SAMPLES, &span, &start);
		}
		ret = cell.cal_known[0] ? 0 : -ENOLCK;
	}
	if (ret == 0) session(dl);
	msg3_real_stage_cancel();
	(void)esp_sdr_tx_set_gain(0);
	f->session = ret == 0;
	f->setup_total = 1;
	f->setup_acked = a.stage >= st_complete;
	f->rrc_release = a.released;
	f->knock_failed = a.knocks > a.revived;
	f->bearer_ip = a.up;
	f->query_sent = a.stage >= st_message;
	f->answered = a.stage >= st_reply;
	report(ret);
	sdr_sleep_ms(300);
	xtal_keep();
	/* The uplink out of the radio's reach: once can be a SIB1 read wrong. */
	static unsigned unreachable;

	unreachable = ret == -ERANGE ? unreachable + 1U : 0U;
	if (unreachable >= 2U) ret = -ENOTSUP;
	if (named) return ret;
	ue20_cell_done(a.up, ret == -ENOTSUP);
	return ret == -ENOTSUP ? -ENOMSG : ret;
}
