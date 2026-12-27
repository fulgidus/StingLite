/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* lte_ue: the UE context, its output hook, and the types and functions shared by the lte_ue_*.c files. */
#ifndef LTE_UE_PRIV_H
#define LTE_UE_PRIV_H

#include <errno.h>

#include <esp_sdr/dl_decode.h>
#include <esp_sdr/esp_sdr.h>
#include <esp_sdr/esp_sdr_rx.h>
#include <esp_sdr/esp_sdr_tx.h>
#include <esp_sdr/msg3_real.h>

#include "lte_ue.h"
#include "s3_lte_up.h"
#include "sdr_os.h"

struct rach_options;
struct rach_dl_state;

struct dl_tx_event {
	int16_t queued, seed;
	uint16_t sent, acked, total;
	uint8_t auth, status;	/* enum s3_lte_srb_reply; the bytes of our RLC STATUS with it */
	uint8_t sends;		/* rach_dl_send calls for this reply (saturates at 127) */
};

enum { msg4_aim_pairs = 4 };

enum { LTE_OUT_NORMAL, LTE_OUT_ERROR };

/* The output hook: prints fmt (with its own "\n" when it ends a line) to arg's output. */
typedef void (*lte_out_fn)(void *arg, int level, const char *fmt, ...)
	__attribute__((format(printf, 3, 4)));

/* Send-loop settings: shift and DMRS leads (us), reply budget (subframes), own STATUS gap (ms), misses to stay. */
enum { setup_shift_lead_us = 800, setup_dmrs_us = 450, setup_reply_grants = 600, setup_status_ms = 50, setup_stay = 3 };

/* Note bits (lte_facts.notes), cleared before rach_run; never written by a knock's nested rach_run. */
enum lte_note {
	LTE_NOTE_RADIO = 1U << 0,
	LTE_NOTE_SYNC = 1U << 1,
	LTE_NOTE_SI_MIB = 1U << 2,	/* system information failed at the MIB, SIB1 or SIB2 */
	LTE_NOTE_SI_SIB1 = 2U << 2,
	LTE_NOTE_SI_SIB2 = 3U << 2,
	LTE_NOTE_SI_MASK = 3U << 2,
	LTE_NOTE_PRACH = 1U << 4,
	LTE_NOTE_RAR = 1U << 5,
	LTE_NOTE_MSG3 = 1U << 6,
	LTE_NOTE_MSG4 = 1U << 7,
	/* Setup refusals; they count only when no session ran. */
	LTE_NOTE_SETUP_UNSUPPORTED = 1U << 9,
	LTE_NOTE_NO_PAYLOAD = 1U << 10,		/* no Attach Request (no SIM) */
	LTE_NOTE_PREAMBLE = 1U << 12,		/* phy10_prach_prepare: "rach: preamble stored" (the try ends) */
};

/* One attempt's facts. The session part is used only with LTE_NOTE_MSG4. */
struct lte_facts {
	int16_t access_ret;	/* the return of rach_run: 0 = Msg3 fired */
	uint16_t notes;		/* enum lte_note bits */
	/* The SetupComplete's send loop. */
	uint16_t setup_submitted, setup_acked, setup_total;
	bool session;		/* the listen after it ran */
	bool auth, auth_failed;	/* Authentication Requests; the last one failed */
	bool smc, smc_failed;	/* NAS Security Mode Commands; the last one failed */
	bool rejected;		/* Attach, Authentication or PDN Connectivity Reject, Detach or Identity Request */
	bool rrc_release;
	bool attach_accepted;
	bool unacked;		/* the last reply has bytes without a PHICH ACK */
	bool bearer_ip;		/* a bearer with an address */
	bool query_sent, answered;	/* the first packet went out whole; something came back */
	bool knock_failed;	/* the last knock stop neither live nor resumed */
	bool noseed2;		/* two SRs in a row without a grant */
};

struct lte_ue {
	lte_out_fn out;
	void *out_arg;
	/* The eNodeB's answers to a DTX per retransmission k = 1..4, kept across attempts. */
	struct setup_nar_votes {
		uint8_t dci[4], nack[4];
	} nar_votes;
	/* Kept across attempts. rar: prach_rar_first(). msg4_at: the last Msg4 DCI's subframe + 1. raster: an eNodeB that
	 * grants once per SR, in one subframe of every frame, and leaves a missed grant unanswered: that grant, its
	 * subframe, the silent SRs left until it is forgotten (0: none). */
	struct {
		uint8_t at, misses;
	} rar;
	uint8_t msg4_at;
	struct {
		struct esp_sdr_ul_grant grant;
		uint8_t subframe, left;
	} raster;
	/* Per sign-in: new RACHes after the first, and whether the last try ended dead. */
	struct {
		uint8_t retries;
		bool dead;
	} abort_run;
	/* Per attempt: the listen loop's own sends (rach_retry_listen) and the live check (rach_abort_check). */
	struct {
		uint8_t listens;
		uint16_t retry_at, checked, alive;
	} attempt;
	struct rach_dl_state *dl_state;
	/* Per attempt: the current send-loop row when it is a TA target, else 0, and whether it carries the ACK. */
	struct {
		uint16_t aim;
		bool staged;
	} ta_ack;
	struct {
		struct rach_options *options;	/* the command's: a try's rach_run (calibration, CFO) */
		bool trying;	/* a knock's rach_run: no system information read, return after Msg3 */
		bool fast;	/* This try syncs by one CP-lock capture at the session base (rach_find_occasion) */
		bool fired;	/* the try's Msg3 went out */
		bool owed;	/* a resume happened: rach_dl_listen checks SRB1 once (rach_knock_owed) */
		uint8_t stops;
		uint16_t ta;	/* the try's RAR TA */
		uint32_t msg3;	/* cycle of the try's Msg3 */
		uint64_t rar_cycle;	/* the try's RAR capture (nominal cycle, subframe): rach_knock_seed */
		uint8_t rar_subframe, base_subframe;
		uint64_t base;	/* The session's msg4_cycle, msg4_subframe at the stop */
		struct esp_sdr_rar rar_copy;	/* the session's RAR with the knock's TA (resume) */
		bool failed;	/* the last stop brought no grant */
	} knock;
	/* Per attempt. hole_at: hole wait start; covered: HARQ phases met; send_max: longest STATUS send (ms);
	 * srb1_owed: an SRB1 NACK held in the hole wait. */
	struct {
		uint16_t hole_at, send_max;
		uint8_t covered;
		bool srb1_owed;
	} g1;
	struct s3_lte_rlc_retx srb1_retx;
	/* Refined minus predicted start (decoder samples) of the last CP lock; reset per setup run and after a miss. */
	int ul_grant_cp_drift;
	struct lte_ue_config config;
	uint8_t state;		/* enum lte_ue_state */
	bool busy;		/* a connect runs */
	struct lte_facts facts;	/* the running attempt's */
	struct lte_ue_status status;	/* how the last attempt ended */
	/* Attach Complete gate, per attempt. state: enum ac_gate; end: SRB1's next SN after it; until: listen end;
	 * sends, polls, heard (eNodeB SRB1 STATUS PDUs), aim: the counts so far. */
	struct {
		uint8_t state, polls, heard, sends, aim;
		uint16_t end, t0, until;
	} attach_gate;
};

struct lte_ue *lte_ue_get(void);
/* A cell of nprb blocks, not this build's width: a line that says which build it needs. Returns -ENOTSUP. */
int lte_wrong_width(int nprb);
/* One sign-in: runs the access chain (new RACH tries after a dead one), judges the facts into ue->status. */
lte_ue_err_t lte_ue_connect(lte_ue_t *ue, const struct lte_ue_tower *tower);

/* A note of the running attempt (enum lte_note); a knock try writes none. */
#define lte_note(ue, bit) do { if (!(ue)->knock.trying) (ue)->facts.notes |= (bit); } while (0)

#define lte_print(ue, fmt, ...)   (ue)->out((ue)->out_arg, LTE_OUT_NORMAL, fmt "\n", ##__VA_ARGS__)
#define lte_error(ue, fmt, ...)   (ue)->out((ue)->out_arg, LTE_OUT_ERROR, fmt "\n", ##__VA_ARGS__)

/* Shared types of the LTE procedures */

enum {
	/* The cell (menuconfig "LTE cell and board"); the PRACH LO 3 MHz under the uplink carrier. */
	cell_dl_mhz = CONFIG_LTE_CELL_DL_MHZ ? CONFIG_LTE_CELL_DL_MHZ : 1,	/* 0: a 20 MHz build, which uses none of these */
	cell_ul_mhz = CONFIG_LTE_CELL_UL_MHZ,
	cell_prach_lo_mhz = cell_ul_mhz - 3,
	cell_prach_fixture_rb = 7,
	lte_rb_hz = 180000,
	/* Transmit CFO bias on top of the uplink CFO scaled from the DL carrier error (board calibration). */
	cell_prach_tx_bias_hz = CONFIG_LTE_BOARD_PRACH_BIAS_HZ,
	cell_pusch_tx_bias_hz = CONFIG_LTE_BOARD_PUSCH_BIAS_HZ,
	cycles_per_us = SDR_CYCLES_PER_US,
};
/* One subframe of the cell on this board's cycle counter: 240,000 with the crystal's error (rach_run). */
extern int cycles_per_subframe;

/* Send loops (SetupComplete and NAS replies): CPU1 renders symbols 3-4 during the grant decode and rotates banks
 * 1-2 while bank 0 plays. The pre-render uses the most frequent RB start and n_DMRS field 0; a different live
 * field re-renders pilots 3 and 10 (PHICH uses n_DMRS, 36.213 9.1.2). NAR rows (setup_nar_rv) fire on a PHICH
 * NACK without a DCI decode. The SetupComplete seed is searched from Msg4 + 2 to + 64 (granted unasked).
 * A NAS reply's loop ends once every byte stayed ACKed for setup_srb1_acked subframes, a toggled NDI confirms
 * all, or at its budget. stay: misses kept on the seed's process before the first send (sparse grants). */
enum { setup_srb1_acked = 16 };
/* The live check runs this long after the TA deadline D with nothing to us since D; then at most abort_retries
 * new RACHes. */
enum { abort_after_ms = 150, abort_retries = 3 };

struct rach_setup_uplink {
	const struct rach_options *options;
	const struct esp_sdr_rar *rar;
	uint64_t msg4_cycle;
	unsigned msg4_subframe;
	unsigned limit;		/* Last grant subframe after Msg4 of a send loop. */
	bool retime;		/* Re-anchor msg4_cycle on each grant's CP lock (late sends). */
	uint8_t pdcp[40];
	struct s3_lte_srb1_tx tx;
	struct esp_sdr_ul_grant grants[S3_LTE_FDD_UL_HARQ_PROCESSES];
	unsigned known_grants;
	uint32_t prepare_us;
	unsigned msg4_sfn;
	struct esp_sdr_rrc_setup_sr sr;	/* the RRCConnectionSetup's; its CSI follows the Reconfiguration (rach_sr) */
	bool feedback_dci;
	/* Only tx.control (our RLC STATUS); ends once that block is ACKed or out of transmissions. */
	bool status_only;
	bool catch_cut;		/* The loop ends after its seed row (rach_setup_budget) */
	/* A loop whose grants dried up ends there; the caller asks again (SR). */
	bool stop_dry;
	uint8_t step;		/* The send loop's row distance: 8 (HARQ) or raster_ms */
	/* Subframes after Msg4: the PUSCH carrying the PDU's last RLC SN, the last PUSCH, the last UL grant decoded. */
	uint16_t sn_done_tx, last_tx, last_grant;
	/* TA-CE ACK on PUSCH (rach_dl_session seeds it; ta_ack_aim asks it per row). */
	bool ta_on;
	/* A DRB STATUS or resend loop while the answer is pending never stays open for a target. */
	bool no_ta_hold;
	struct s3_lte_ta ta;
};

/* lte_ue.raster: the row distance, rows after an SR or a block whose BSR asks for more, silent SRs. */
enum { raster_ms = 10, raster_rows = 5, raster_silent = 24 };
/* An eNodeB whose RAR comes later than + 5, as this project's S3 tower: only its grants may be a raster. */
static inline bool rach_late(const struct lte_ue *ue) { return ue->rar.at > 5U; }

enum {
	setup_grant_limit = 500,
	setup_bandwidth_prbs = 50,
	setup_min_prepare_us = 4900,
	/* SR rounds after a loop left bytes un-ACKed, idle rounds that end them, a round's loop budget, listen-loop
	 * sends per attempt and the listening between them. */
	setup_retry_rounds = 8, setup_retry_idle = 3, setup_retry_grants = 160,
	setup_retry_listens = 6, setup_retry_listen_ms = 150,
	/* Re-acquisition scan after a miss: about eight captures at a stride of 3. */
	setup_rephase_span = 24,
	setup_save_rx_us = 80,
	/* Shift lead: restore (80) + CPU0 symbol 0 (~85) + fire (460) + 40 = ~670 us. Fire lead: 388 us was late,
	 * 441 us worked. */
	setup_fire_min_us = 460,
	/* One symbol on one core; msg3_real_stage_finish() renders on both. */
	setup_symbol_us = 625,
	setup_finish_join_us = 80,
};

/* Send-loop rows aim at predicted TA CE copies; only the target row carries the HARQ-ACK. A loop about to end
 * stays open for a target at most ta_ack_hold_ms ahead. */
enum { ta_ack_hold_ms = 24 };
/* RB-start votes of one setup run. */
struct setup_rb_votes {
	uint8_t count[setup_bandwidth_prbs];
	uint8_t mode;
};

/* Downlink SRB1 after SetupComplete. The UL pipeline owns the radio until the SetupComplete loop returns. Each
 * listen pass captures one subframe (16380 words, overwriting DAC bank 0) and decodes it with
 * esp_sdr_dl_crnti_from_capture (borrows banks 2+1 and the CPU1 worker). */
enum {
	/* Auth Response, NAS SMC Complete, ESM Information Response, UECapabilityInformation, RRC SMC Complete,
	 * ReconfigurationComplete, Attach Complete, one repeat, the DNS query, two later ReconfigurationCompletes. */
	dl_replies = 11,
	dl_capture_lead_us = 12,	/* ~12 us of slack on both sides of the subframe */
	dl_capture_ahead_us = 60,
	dl_reply_listen = 300,		/* listening after a reply, for what follows */
	dl_reply_srs = 4,		/* SRs per reply while none brings a seed grant */
	/* The DNS query waits for the Attach Complete's ACK, or this long (past the last HARQ retransmission). */
	dl_udp_wait_ms = 60,
	dl_retry_listen = 600,		/* after an Authentication Failure, for the repeat */
	/* Standalone RLC STATUS sends per attempt: 8 until the DNS query is sent, then 12. */
	dl_status_events = 12, dl_status_events_before_query = 8,
	dl_aim_query = 4, dl_aim_status = 6,	/* reply_watch aimed captures after a DRB loop */
	/* t-Reordering of the SRB1 default config (36.331 9.2.1.1: ms35); 36.322 5.2.3, 5.1.3.2.4. */
	dl_t_reordering_ms = 35,
	dl_drb_status_bytes = 6,	/* DRB STATUS PDU capacity (s3_lte_up_status) */
	dl_drb_status_bsr_bytes = 4,	/* The same beside a BSR for query bytes owed: 1 NACK */
};

enum { knock_tries = 3 };	/* per stop */
/* 32-bit cycle times after Msg4 hold 17,895 ms: the latest session end plus a last knock stays below. */
_Static_assert((uint64_t)(S3_LTE_WINDOW_MAX + 4500) * 1000 * cycles_per_us <= UINT32_MAX, "32-bit cycle times wrap");
/* Hold mode runs past the 32-bit cycle wrap: those sites are 64-bit (its ms times: rach_time_back). */

/* Static (not on this call chain's stack); zeroed per attempt and wiped after printing. */
struct rach_dl_state {
	uint8_t tx_count;
	uint16_t last_delta;
	struct dl_tx_event tx[dl_replies];
	struct s3_lte_srb1_rx rx;
	uint8_t status_count;
	uint16_t status_at;	/* after_msg4 of the AMD PDU that called for our last STATUS, 0 none */
	uint16_t udp_at;	/* after_msg4 by which the DNS query goes (rach_dl_udp), 0 none */
	uint16_t gap_since;	/* after_msg4 when the current RLC gap (held PDUs) was first seen */
	/* The reply watch's aimed listen (s3_lte_up_next_aim); polled: an SRB1 poll seen. */
	uint16_t aim_base;
	uint8_t aim_left, aim_round, polled;
	uint8_t noseed_run;	/* SRs in a row without a seed grant */
	bool query_sent;	/* the packet fully sent */
	/* One code block (TBS <= 6120 bits): a reconfiguration may come in one large TB. */
	uint8_t tb[768];
	uint8_t reply[40];
	/* The SRB1 reply in setup->tx: all blocks and resends are built from here. */
	uint8_t sdu[40];
};

/* Knock: a stop runs inside the session (rach_knock_miss); the PRACH/RAR/Msg3 chain nested
 * there needs a 16 KB stack.
 * Attach Complete gate: this eNodeB's PHICH/NDI can say "received" for blocks it never decoded. In hold mode the
 * Attach Complete counts only on an SRB1 STATUS ACKing it; until then the first packet and the link-up wait
 * (rach_ac_gate), polling it (P = 1) every ac_listen_ms, capped by ac_polls / ac_cap_ms. No SRB1 STATUS ever
 * heard: the link is dead (LTE_UE_ERR_NOT_CONFIRMED); else it comes up anyway. */
enum ac_gate { ac_none, ac_wait, ac_acked, ac_capped, ac_lost, ac_late, ac_dead };
enum { ac_listen_ms = 48, ac_polls = 4, ac_cap_ms = 2000 };

/* The session of queries on the held link. Query 0 keeps its tx[] event; queries 1.. share ev. */
struct rach_session {
	struct s3_lte_session s;
	struct dl_tx_event ev;
	uint16_t listen_to;	/* after_msg4: no FINISH of a part-sent query before */
	/* Our DRB STATUS for the current query's end: its bytes, 0 none; whether the last one sent NACKed. */
	uint8_t tail[8], tail_size;
	bool tail_nacked;
	/* An SRB1 resend the session hold kept back; copies: the last CRC-good blocks (skip HARQ copies). */
	bool srb1_owed;
	uint8_t copy_next;
	uint16_t copy_at;
	struct { uint16_t delta, tbs; uint8_t pid, ndi; } copy[4];
};
enum { dl_copy_ms = 40 };	/* a DL block's 5 HARQ copies come 8 ms apart */
enum { dl_session_finish_ms = 40 };	/* 5 DL HARQ rounds after a part-sent query's loop */

/* Knock contention resolution (TS 36.321 5.1.5): a UL grant for the C-RNTI from Msg3 + 3 to + knock_seed_ms,
 * on the session timing re-anchored on this try's RAR. */
enum { knock_seed_ms = 64 };

/* RLC AM resend of the DRB's NACKed AMD PDUs: PHICH may have ACKed a PDU the eNodeB never decoded. */
enum { dl_resend_grants = 96 };	/* subframes a resend loop may run after its seed */

/* A session knock's try 1 times itself by one CP-lock capture at the session base; a step over fast_step_max
 * is taken as no lock. */
enum { fast_step_max = 24 };	/* samples at 16 Msps: 1.5 us (the base drifts ~1-3 us between updates) */

struct rach_response {
	uint8_t delay;	/* of the capture, in subframes after the preamble's */
	bool matched;
};

/* Functions called across the files of lte_ue and the console */

/* lte_ue_access.c */
int rach_request_sr(struct lte_ue *ue, const struct rach_setup_uplink *setup, const struct s3_lte_ded *ded);
int rach_run(struct lte_ue *ue, struct rach_options *options);

/* lte_ue_setup.c */
bool rach_find_setup_seed(struct lte_ue *ue, struct rach_setup_uplink *setup, unsigned first, unsigned end,
				 struct esp_sdr_ul_grant *grant, unsigned *seed);
/* The seed for the send after the SR at sr: found, or the known raster's (nothing captured). */
bool rach_find_sr_seed(struct lte_ue *ue, struct rach_setup_uplink *setup, unsigned sr,
		       struct esp_sdr_ul_grant *grant, unsigned *seed);
void rach_send_staged_setup(struct lte_ue *ue, struct rach_setup_uplink *setup,
				  struct esp_sdr_ul_grant prior, unsigned first);
/* One more send loop for setup->tx. */
void rach_send_more(struct lte_ue *ue, struct rach_setup_uplink *setup, struct esp_sdr_ul_grant grant,
		    unsigned seed, unsigned limit);
bool rach_retry_due(bool on, unsigned rounds, unsigned idle, size_t acked, size_t length);
/* A seed grant after the last SR: that SR config stays. */
void rach_hold_sr_seed(unsigned seed);
SDR_NOINLINE void rach_probe_staged_setup(struct lte_ue *ue, struct rach_setup_uplink *setup,
					      int config, int ack);

/* lte_ue_session.c */
/* A NAS message for the attempt's result; reply: our answer's bytes or an errno. */
void rach_nas_facts(struct lte_facts *f, const struct s3_lte_nas_dl *msg, uint8_t auth, int reply);
/* A long link's 16-bit ms times: past link_ms_max they go back by link_ms_back, whole hyperframes. */
enum { link_ms_max = 25000, link_ms_back = 10240 };
bool rach_session_on(struct lte_ue *ue);
SDR_NOINLINE void rach_dl_session(struct lte_ue *ue, struct rach_setup_uplink *setup);

/* The 20 MHz phone (lte_ue_20.c, lte_ue_20_find.c; built with LTE_CELL_20MHZ). ue20_sign_in: one sign-in and its link, the
 * facts for the outcome in ue->facts; khz 0: the cell of ue20_cell(). Returns 0 once the session ran, else -errno. */
int ue20_sign_in(struct lte_ue *ue, int32_t khz, unsigned pci);
/* The found cell whose turn it is (kHz), 0: none yet (one look per call). Then how it went: a link, or never one. */
int32_t ue20_cell(void);
void ue20_cell_done(bool good, bool never);
/* Every tune from now on is for the downlink khz. */
void ue20_carrier(int32_t khz);

/* System information read (phy10_si.c) */
/* A DL sync's CFO beyond this is a false lock (CP estimate covers +-7.5 kHz; the board drifts to ~+2.5 kHz). */
enum { S3_LTE_SYNC_CFO_MAX_HZ = 7000 };	/* the CP gives up to 7500; a warm board was 4750 off */
struct s3_lte_system_info {
	struct esp_sdr_sib1_cell sib1;
	struct esp_sdr_sib2_rach rach;
	uint64_t frame_start;
	unsigned sfn;
	float cfo;	/* the MIB sync's DL CFO estimate (Hz) */
/* cellReselectionPriority of the broadcast SIBs (phy10_si.c read_other_sibs): the LTE serving/neighbour
	 * priority (SIB3/SIB5) and the highest legacy 3G/2G neighbour priority (SIB6/SIB7), 0 when unset. */
	unsigned lte_priority, legacy_priority;
	bool lte_priority_set, legacy_priority_set;
};

int s3_lte_read_system_info(struct lte_ue *ue, struct s3_lte_system_info *info);
/* Opt-in for the priority SIB sweep in s3_lte_read_system_info: off by default (it adds a second
 * SI window sweep, extra captures, before every attach). */
void s3_lte_set_priority_read(bool on);

#include "phy10_priv.h"

#endif
