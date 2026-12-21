/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* lte_ue: the UE context, its output hook, and the types and functions shared by the lte_ue_*.c files. */
#ifndef LTE_UE_PRIV_H
#define LTE_UE_PRIV_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include <esp_sdr/dl_decode.h>
#include <esp_sdr/esp_sdr.h>
#include <esp_sdr/esp_sdr_rx.h>
#include <esp_sdr/esp_sdr_tx.h>
#include <esp_sdr/msg3_real.h>

#include "lte_ue.h"
#include "lte_ue_outcome.h"
#include "s3_lte_attach.h"
#include "s3_lte_dl.h"
#include "s3_lte_up.h"
#include "sdr_os.h"

struct rach_options;
struct rach_dl_state;

/* Types of the context's state */

struct dl_status_event {
	uint16_t delta;		/* after_msg4 of the AMD PDU that called for it */
	int16_t sr, seed;
	uint8_t result;
};

struct dl_tx_event {
	int16_t queued, sr, seed;
	uint16_t sent, acked, total;
	uint8_t auth, status, run;
	uint8_t sends;		/* rach_dl_send calls for this reply (saturates at 127) */
};

enum session_ms { ms_query, ms_knock, ms_status, ms_resend };

enum { msg4_aim_pairs = 4 };

/* The output hook */

enum { LTE_OUT_NORMAL, LTE_OUT_ERROR };

/* The output hook: prints fmt (with its own "\n" when it ends a line) to arg's output. */
typedef void (*lte_out_fn)(void *arg, int level, const char *fmt, ...)
	__attribute__((format(printf, 3, 4)));

/* Send-loop settings: shift and DMRS leads (us), reply budget (subframes), own STATUS gap (ms), misses to stay. */
enum { setup_shift_lead_us = 800, setup_dmrs_us = 450, setup_reply_grants = 600, setup_status_ms = 50, setup_stay = 3 };

struct lte_ue {
	lte_out_fn out;
	void *out_arg;
	/* The eNodeB's answers to a DTX per retransmission k = 1..4, kept across attempts. */
	struct setup_nar_votes {
		uint8_t dci[4], nack[4];
	} nar_votes;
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
		uint16_t answer_at;	/* answer timer: query end + S3_LTE_KNOCK_ANSWER_MS, UINT16_MAX used */
		uint32_t msg3;	/* cycle of the try's Msg3 */
		uint64_t rar_cycle;	/* the try's RAR capture (nominal cycle, subframe): rach_knock_seed */
		uint8_t rar_subframe, base_subframe;
		uint64_t base;	/* The session's msg4_cycle, msg4_subframe at the stop */
		struct esp_sdr_rar rar_copy;	/* the session's RAR with the knock's TA (resume) */
		struct {
			uint8_t live, resumed, tries;	/* live: a seed without a knock */
		} stop[S3_LTE_KNOCK_SESSION_STOPS];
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
	struct lte_facts facts;	/* the running attempt's facts (lte_note, lte_facts_session) */
	struct lte_ue_status status;	/* how the last attempt ended */
	uint16_t attempts;	/* judged attempts since boot (status.attempt) */
	/* Attach Complete gate, per attempt. state: enum ac_gate; end: SRB1's next SN after it; until: listen end;
	 * sends, polls, heard (eNodeB SRB1 STATUS PDUs), aim: the counts so far. */
	struct {
		uint8_t state, polls, heard, sends, aim;
		uint16_t end, t0, until;
	} attach_gate;
};

struct lte_ue *lte_ue_get(void);
/* One sign-in: runs the access chain (new RACH tries after a dead one), judges the facts into ue->status. */
lte_ue_err_t lte_ue_connect(lte_ue_t *ue, const struct lte_ue_tower *tower);

/* A note of the running attempt (lte_ue_outcome.h); a knock try writes none. */
#define lte_note(ue, bit) do { if (!(ue)->knock.trying) (ue)->facts.notes |= (bit); } while (0)
#define lte_note_sub(ue, bit, code) do { if (!(ue)->knock.trying) { \
		(ue)->facts.notes |= (bit); (ue)->facts.sub = (int16_t)(code); } } while (0)
/* The session's facts, once in rach_probe_staged_setup before dl_state is wiped. listen: the session ran. */
void lte_facts_session(struct lte_ue *ue, bool listen);

#define lte_print(ue, fmt, ...)   (ue)->out((ue)->out_arg, LTE_OUT_NORMAL, fmt "\n", ##__VA_ARGS__)
#define lte_error(ue, fmt, ...)   (ue)->out((ue)->out_arg, LTE_OUT_ERROR, fmt "\n", ##__VA_ARGS__)

/* Shared types of the LTE procedures */

enum {
	/* The cell (menuconfig "LTE cell and board"); the PRACH LO 3 MHz under the uplink carrier. */
	cell_dl_mhz = CONFIG_LTE_CELL_DL_MHZ,
	cell_ul_mhz = CONFIG_LTE_CELL_UL_MHZ,
	cell_prach_lo_mhz = cell_ul_mhz - 3,
	cell_prach_fixture_rb = 7,
	lte_rb_hz = 180000,
	/* Transmit CFO bias on top of the uplink CFO scaled from the DL carrier error (board calibration). */
	cell_prach_tx_bias_hz = CONFIG_LTE_BOARD_PRACH_BIAS_HZ,
	cell_pusch_tx_bias_hz = CONFIG_LTE_BOARD_PUSCH_BIAS_HZ,
	cycles_per_us = SDR_CYCLES_PER_US,
	cycles_per_subframe = 1000 * cycles_per_us,
};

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

struct setup_run;

struct rach_setup_uplink {
	const struct rach_options *options;
	const struct esp_sdr_rar *rar;
	struct setup_run *run;	/* where rach_send_staged_setup() leaves its loop's byte counts */
	uint64_t msg4_cycle;
	unsigned msg4_subframe;
	unsigned limit;		/* Last grant subframe after Msg4 of a send loop. */
	bool retime;		/* Re-anchor msg4_cycle on each grant's CP lock (late sends). */
	uint8_t pdcp[40];
	struct s3_lte_srb1_tx tx;
	struct esp_sdr_ul_grant grants[S3_LTE_FDD_UL_HARQ_PROCESSES];
	unsigned known_grants;
	uint32_t prepare_us;
	/* Periodic CSI from RRCConnectionSetup, for PUSCH collisions (36.213 7.2.2). */
	bool cqi_present, ri_present;
	uint16_t cqi_pmi_index, ri_index;
	int msg4_sfn;	/* SFN of the Msg4 subframe, -1 if the frame timing is unknown */
	uint8_t seed_scans;	/* captures decoded by the last rach_find_setup_seed() */
	bool feedback_dci;
	/* The eNodeB's last DTX answer was ACK with an adaptive DCI: its retransmissions come with a DCI at RV 0. */
	bool nar_adaptive;
	/* Only tx.control (our RLC STATUS); ends once that block is ACKed or out of transmissions. */
	bool status_only;
	bool catch_cut;		/* The loop ends after its seed row (rach_setup_budget) */
	/* A loop whose grants dried up ends there; the caller asks again (SR). */
	bool stop_dry;
	/* Subframes after Msg4: the PUSCH carrying the PDU's last RLC SN, the last PUSCH, the last UL grant decoded. */
	uint16_t sn_done_tx, last_tx, last_grant;
	/* TA-CE ACK on PUSCH (rach_dl_session seeds it; ta_ack_aim asks it per row). */
	bool ta_on;
	/* A DRB STATUS or resend loop while the answer is pending never stays open for a target. */
	bool no_ta_hold;
	struct s3_lte_ta_state ta;
};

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

/* A send loop's bytes when it ended: sent, PHICH-ACKed, all. */
struct setup_run {
	uint16_t submitted, acknowledged, total;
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
	dl_nas_events = 8,
	/* Auth Response, NAS SMC Complete, ESM Information Response, UECapabilityInformation, RRC SMC Complete,
	 * ReconfigurationComplete, Attach Complete, one repeat, the DNS query, two later ReconfigurationCompletes. */
	dl_replies = 11,
	dl_rrc_events = 10,		/* SRB1 PDUs answered through s3_softsim_answer_srb1() */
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
	dl_drb_status_bytes = 6,	/* DRB STATUS PDU capacity (s3_lte_up_status, 13.1) */
	dl_drb_status_bsr_bytes = 4,	/* The same beside a BSR for query bytes owed: 1 NACK */
	/* The eNodeB stops UL grants at its first TA CE + 1920 ms (timeAlignmentTimer) unless renewed; the CE's proxy is
	 * the PUSCH carrying SetupComplete's last RLC SN + this. */
	dl_ta_after_tx_ms = 8,
	dl_ta_timer_ms = 1920,
};

enum dl_status_result { dl_status_no_pdu, dl_status_no_sr, dl_status_no_seed, dl_status_unsent,
			dl_status_sent, dl_status_acked };
/* Knock tries per stop and query slots per session (one per uplink packet of a held link). */
#define knock_tries() 3U
#define session_queries() ((unsigned)LTE_UE_HOLD_PACKETS)
/* 32-bit cycle times after Msg4 hold 17,895 ms: the latest session end plus a last knock stays below. */
_Static_assert((uint64_t)(S3_LTE_SESSION_END_MAX + 2000) * cycles_per_subframe <= UINT32_MAX &&
	     S3_LTE_WINDOW_MAX + 4000 <= S3_LTE_SESSION_END_MAX + 2000, "32-bit cycle times wrap");
/* Hold mode runs past the 32-bit cycle wrap (those sites are 64-bit); its uint16_t ms times must not wrap. */
_Static_assert(S3_LTE_HOLD_END_MS + 2000 <= UINT16_MAX, "hold mode: 16-bit ms times wrap");

/* No secrets: RAND's first two bytes at most, never RES, keys or message bytes. */
struct dl_nas_event {
	int16_t reply;		/* PDCP bytes of our answer, or a negative errno */
	uint8_t type, auth;
	uint8_t integrity, cause;	/* NAS MAC check, reject cause */
};

enum { dl_auth_none = 0xfe };

/* Static (not on this call chain's stack); zeroed per attempt and wiped after printing. */
struct rach_dl_state {
	struct setup_run setup_run;	/* the SetupComplete's loops (the outcome); first: see rach_dl_session */
	struct setup_run scratch_run;	/* every later loop's */
	uint8_t run_count, nas_count, tx_count;
	uint16_t last_delta;
	struct dl_nas_event nas[dl_nas_events];
	struct dl_tx_event tx[dl_replies];
	uint8_t rrc_count;
	struct s3_lte_srb1_event rrc[dl_rrc_events];
	struct s3_lte_srb1_rx rx;
	uint8_t status_count;
	uint16_t udp_at;	/* after_msg4 by which the DNS query goes (rach_dl_udp), 0 none */
	uint16_t gap_since;	/* after_msg4 when the current RLC gap (held PDUs) was first seen */
	struct dl_status_event status_tx[dl_status_events];
	uint16_t ta_deadline;	/* after_msg4 of the first TA deadline, 0 unknown (rach_dl_session) */
	/* The reply watch's aimed listen (s3_lte_up_next_aim); polled: an SRB1 poll seen. */
	uint16_t aim_base;
	uint8_t aim_left, aim_round, polled;
	/* SRs in a row without a seed grant, times it reached 2, and the DNS query fully sent. */
	uint8_t noseed_run, noseed2;
	bool query_sent;
	/* One code block (TBS <= 6120 bits): a reconfiguration may come in one large TB. */
	uint8_t tb[768];
	uint8_t reply[40];
	/* The SRB1 reply in setup->tx: all blocks and resends are built from here. */
	uint8_t sdu[40];
};

/* Knock: a stop runs inside the session (rach_knock_miss, rach_knock_timer); the PRACH/RAR/Msg3 chain nested
 * there needs a 16 KB stack.
 * Attach Complete gate: this eNodeB's PHICH/NDI can say "received" for blocks it never decoded. In hold mode the
 * Attach Complete counts only on an SRB1 STATUS ACKing it; until then the first packet and the link-up wait
 * (rach_ac_gate), polling it (P = 1) every ac_listen_ms, capped by ac_polls / ac_cap_ms. No SRB1 STATUS ever
 * heard: the link is dead (LTE_UE_ERR_NOT_CONFIRMED); else it comes up anyway. */
enum ac_gate { ac_none, ac_wait, ac_acked, ac_capped, ac_lost, ac_late, ac_dead };
enum { ac_listen_ms = 48, ac_polls = 4, ac_cap_ms = 2000 };

/* What started a knock stop (pre: never passed, skips the fast sync). */
enum knock_by { knock_by_sr, knock_by_timer, knock_by_pre };

/* The session of queries on the held link. Query 0 keeps its tx[] event; queries 1.. share ev. */
struct rach_session {
	struct s3_lte_session s;
	struct dl_tx_event ev;
	struct dl_status_event status;
	uint16_t listen_to;	/* after_msg4: no FINISH of a part-sent query before */
	uint16_t knock_ms;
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
	unsigned backoff_ms;
	bool matched;
};

/* Functions called across the files of lte_ue and the console */

/* lte_ue_access.c */
int rach_request_sr(struct lte_ue *ue, const struct rach_options *options,
			   const struct esp_sdr_rar *rar, int subframe, uint64_t msg4_cycle,
			   const uint8_t *msg4, size_t size);
/* An SR on resource with I_SR index (36.213 table 10.1.5-1) at its first occasion past the render lead.
 * Returns its ms after Msg4 or an error. */
int rach_request_sr_ded(struct lte_ue *ue, const struct rach_options *options, const struct esp_sdr_rar *rar,
			unsigned subframe, unsigned tti0, uint64_t msg4_cycle, unsigned resource, unsigned index);
int rach_run(struct lte_ue *ue, struct rach_options *options);

/* lte_ue_setup.c */
bool rach_find_setup_seed(struct lte_ue *ue, struct rach_setup_uplink *setup, unsigned first, unsigned end,
				 struct esp_sdr_ul_grant *grant, unsigned *seed);
void rach_send_staged_setup(struct lte_ue *ue, struct rach_setup_uplink *setup,
				  struct esp_sdr_ul_grant prior, unsigned first);
/* One more send loop for setup->tx, its rows and counts added to setup->run. */
void rach_send_more(struct lte_ue *ue, struct rach_setup_uplink *setup, struct esp_sdr_ul_grant grant,
		    unsigned seed, unsigned limit);
bool rach_retry_due(bool on, unsigned rounds, unsigned idle, size_t acked, size_t length);
/* A seed grant after the last SR: that SR config stays. */
void rach_hold_sr_seed(unsigned seed);
SDR_NOINLINE void rach_probe_staged_setup(struct lte_ue *ue, struct rach_setup_uplink *setup,
					      const uint8_t *msg4, size_t length, int ack_repeat);

/* lte_ue_session.c */
bool rach_session_on(struct lte_ue *ue);
bool rach_answered(struct lte_ue *ue);
SDR_NOINLINE void rach_dl_session(struct lte_ue *ue, struct rach_setup_uplink *setup,
				       const uint8_t *msg4, size_t length);

/* System information read (phy10_si.c) */
/* A DL sync's CFO beyond this is a false lock (CP estimate covers +-7.5 kHz; the board drifts to ~+2.5 kHz). */
enum { S3_LTE_SYNC_CFO_MAX_HZ = 5000 };
struct s3_lte_system_info {
	struct esp_sdr_sib1_cell sib1;
	struct esp_sdr_sib2_rach rach;
	uint64_t frame_start;
	unsigned sfn;
	float cfo;	/* the MIB sync's DL CFO estimate (Hz) */
	uint64_t sync_cycle;	/* the MIB sync's capture start (cycles) */
	bool sib2_cached;	/* rach from the cache (SIB1 tag unchanged) */
	/* cellReselectionPriority of the broadcast SIBs (phy10_si.c read_other_sibs): the LTE serving/neighbour
	 * priority (SIB3/SIB5) and the highest legacy 3G/2G neighbour priority (SIB6/SIB7), 0 when unset. */
	unsigned lte_priority, legacy_priority;
	bool lte_priority_set, legacy_priority_set;
};

struct s3_lte_prerach {
	bool anchor;	/* this try's SI read left an anchor (frame_start + MIB CFO) not yet used by a sync */
	uint64_t mib_cap;	/* the MIB sync's capture start (cycles): the anchor's age counts from it */
	float mib_cfo;
};
extern struct s3_lte_prerach s3_lte_prerach;

int s3_lte_read_system_info(struct lte_ue *ue, struct s3_lte_system_info *info);
/* Opt-in for the priority SIB sweep in s3_lte_read_system_info: off by default (it adds a second
 * SI window sweep, extra captures, before every attach). */
void s3_lte_set_priority_read(bool on);

#include "phy10_priv.h"

#endif
