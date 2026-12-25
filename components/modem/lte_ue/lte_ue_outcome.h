/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* One attempt's facts in, one result out. Pure: no radio, no OS, no state. */
#ifndef LTE_UE_OUTCOME_H_
#define LTE_UE_OUTCOME_H_

#include <errno.h>
#include <stdbool.h>
#include <stdint.h>

#include "lte_ue.h"

/* Note bits (lte_facts.notes), cleared before rach_run; never written by a knock's nested rach_run. */
enum lte_note {
	LTE_NOTE_RADIO = 1U << 0,	/* rach_run: past the busy and option returns */
	LTE_NOTE_SYNC = 1U << 1,	/* rach_run: before rach_apply_system_info */
	LTE_NOTE_SI_MIB = 1U << 2,	/* system information failed at the MIB ("LTE MIB acquisition result") */
	LTE_NOTE_SI_SIB1 = 2U << 2,	/* ... at SIB1 ("LTE SIB1 acquisition result") */
	LTE_NOTE_SI_SIB2 = 3U << 2,	/* ... at SIB2 ("LTE SIB2 acquisition result") */
	LTE_NOTE_SI_MASK = 3U << 2,
	LTE_NOTE_PRACH = 1U << 4,	/* rach_send_preamble: beside "PRACH fired" */
	LTE_NOTE_RAR = 1U << 5,		/* rach_decode_and_send: beside ue->knock.rar = true */
	LTE_NOTE_MSG3 = 1U << 6,	/* rach_harq_retry: ret == 0 branch, before rach_observe_tx_feedback */
	LTE_NOTE_MSG4 = 1U << 7,	/* rach_probe_staged_setup: first statement after its knock test */
	LTE_NOTE_MSG4_OTHER = 1U << 8,	/* rach_handle_msg4: beside "Msg4 TC-RNTI=" when not matched */
	/* Setup refusals also store their raw code in lte_facts.sub (last wins); they count only when no session ran. */
	LTE_NOTE_SETUP_UNSUPPORTED = 1U << 9,	/* "SRB1 setup config result" (sub = rc), "SR config index ...
						 * needs" (sub = sr.index) */
	LTE_NOTE_NO_PAYLOAD = 1U << 10,		/* "staged PUSCH no SRB1 payload" (sub = size) */
	LTE_NOTE_NO_SEED = 1U << 11,		/* "staged PUSCH no supported seed grant" (sub = setup->seed_scans) */
	LTE_NOTE_PREAMBLE = 1U << 12,		/* phy10_prach_prepare: "rach: preamble stored" (the try ends) */
};

/* Detail numbers (lte_ue_status.sub_code) that are not an errno, a cause or a reply kind. */
enum lte_sub {
	LTE_SUB_OTHER_IDENTITY = 1,	/* ACCESS_LOST: a Msg4 for another identity was seen */
	LTE_SUB_RELEASE = 1,		/* LINK_LOST: RRC Connection Release received */
	LTE_SUB_KNOCK = 2,		/* LINK_LOST: the last knock stop neither live nor resumed */
	LTE_SUB_NO_GRANT = 3,		/* LINK_LOST: our bytes unacknowledged, SRs without a grant (noseed2) */
	LTE_SUB_NOT_SENT = 4,		/* LINK_LOST: the query was not fully sent */
	LTE_SUB_NO_BEARER = 1,		/* NO_BEARER: attach accepted, no bearer parsed */
	LTE_SUB_IP_ZERO = 2,		/* NO_BEARER: IP address 0.0.0.0 */
	LTE_SUB_DATA_ERROR = 3,		/* NO_BEARER: the query could not be built (up->error: DRB, DNS server) */
	LTE_SUB_SMC = 0x5d,		/* SIM_AUTH_FAILED: the NAS Security Mode Command failed (its type) */
	LTE_SUB_RECORD_FULL = 255,	/* NO_ANSWER, LINK_LOST: the NAS or RRC record was full */
};

/* One attempt's facts (dl = ue->dl_state, up = s3_softsim_udp()). The session part is zero unless it ran, and is
 * used only with LTE_NOTE_MSG4. */
struct lte_facts {
	int16_t access_ret;	/* the return of rach_run: 0 = Msg3 fired */
	uint16_t notes;		/* enum lte_note bits */
	int16_t sub;		/* the setup refusal's raw code (enum lte_note), else 0 */
	/* The SetupComplete's send loop: dl->runs[0] counts. Read only with LTE_NOTE_MSG4. */
	uint16_t setup_submitted, setup_acked, setup_total;
	bool session;		/* rach_probe_staged_setup's listen: the session ran */
	/* Session part. */
	bool auth;		/* a dl->nas[] event of type 0x52 (Authentication Request) */
	uint8_t auth_failed;	/* .auth of the last such event when not S3_LTE_NAS_AUTH_OK (20 MAC, 21 synch,
				 * 26 non-EPS, 0xfe crypto error), else 0 */
	bool smc;		/* a dl->nas[] event of type 0x5d (NAS Security Mode Command) */
	bool smc_failed;	/* the last such event: .integrity == S3_LTE_NAS_MAC_FAIL or .reply < 0 */
	uint8_t reject_type;	/* .type of the first dl->nas[] event of type 0x44 (Attach Reject), 0x54
				 * (Authentication Reject), 0x45 (Detach Request), 0x55 (Identity Request) or 0xd1
				 * (PDN Connectivity Reject); else 0 */
	uint8_t reject_cause;	/* that event's .cause */
	bool rrc_release;	/* a dl->rrc[] event with .rrc == S3_LTE_RRC_DL_CONNECTION_RELEASE */
	bool record_full;	/* dl->nas_count >= dl_nas_events || dl->rrc_count >= dl_rrc_events */
	bool attach_accepted;	/* a dl->nas[] event of type 0x42 (Attach Accept), or s3_softsim_bearer() != NULL */
	uint8_t replies;	/* dl->tx_count */
	uint8_t last_reply;	/* dl->tx[dl->tx_count - 1].auth (enum s3_lte_srb_reply), 0 if none */
	uint16_t last_acked, last_total;	/* that event's .acked and .total, 0 if none */
	bool bearer;		/* s3_softsim_bearer() != NULL */
	bool bearer_ip;		/* bearer and its ipv4 is not 0.0.0.0 */
	bool up_error;		/* up->error != 0 */
	bool query_tried;	/* up->tried && up->ul_size != 0 */
	bool query_sent;	/* dl->query_sent */
	bool answered;		/* (up->answered & 1) != 0 */
	bool knock_failed;	/* ue->knock.stops > 0 and its last stop has !live && !resumed */
	uint8_t noseed2;	/* dl->noseed2 */
};

/* One attempt's result: the error, how far it got, the detail number. */
struct lte_outcome {
	lte_ue_err_t error;
	lte_ue_stage_t stage;
	int16_t sub;
};

/* Classify one attempt: error OK and stage REPLY exactly when the reply arrived; BEARER and MESSAGE need an
 * address. */
struct lte_outcome lte_outcome(const struct lte_facts *facts);

#endif /* LTE_UE_OUTCOME_H_ */
