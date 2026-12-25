/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* One attempt's facts in, one result out (lte_ue_outcome.h); the error texts. Pure C, no state. */
#include "lte_ue_outcome.h"

static struct lte_outcome result(lte_ue_err_t error, lte_ue_stage_t stage, int sub)
{
	struct lte_outcome out = {error, stage, (int16_t)sub};
	return out;
}

/* How far the attempt got. The session part counts only when the session ran for this attempt. */
static lte_ue_stage_t reached(const struct lte_facts *f, bool session, bool ok)
{
	const unsigned si = f->notes & LTE_NOTE_SI_MASK;
	lte_ue_stage_t s = LTE_UE_STAGE_IDLE;
	if (f->notes & LTE_NOTE_RADIO) s = LTE_UE_STAGE_RADIO;
	if (f->notes & LTE_NOTE_SYNC) s = LTE_UE_STAGE_SYNC;
	if (si == LTE_NOTE_SI_SIB1 || si == LTE_NOTE_SI_SIB2) s = LTE_UE_STAGE_SYSTEM_INFO;
	if (f->notes & LTE_NOTE_PRACH) s = LTE_UE_STAGE_ACCESS;
	if (f->notes & LTE_NOTE_MSG4) s = LTE_UE_STAGE_SETUP;
	if (!session) return s;
	if (f->auth) s = LTE_UE_STAGE_AUTH;
	if (f->smc) s = LTE_UE_STAGE_SECURITY;
	if (f->attach_accepted) s = LTE_UE_STAGE_ATTACH;
	if (f->bearer_ip) s = LTE_UE_STAGE_BEARER;
	if (f->bearer_ip && f->query_sent) s = LTE_UE_STAGE_MESSAGE;
	if (ok) s = LTE_UE_STAGE_REPLY;
	return s;
}

/* Before Msg4: the access return code, read with the notes. */
static lte_ue_err_t access_error(const struct lte_facts *f)
{
	const int r = f->access_ret;
	const unsigned si = f->notes & LTE_NOTE_SI_MASK;
	if (f->notes & LTE_NOTE_PREAMBLE) return LTE_UE_ERR_PREAMBLE_MADE;
	if (r == -EBUSY) return LTE_UE_ERR_RADIO_BUSY;
	if (r == -EINVAL && !(f->notes & LTE_NOTE_PRACH)) return LTE_UE_ERR_INVALID_ARGUMENT;
	if (r == -ENOTSUP) return LTE_UE_ERR_TOWER_NOT_SUPPORTED;
	if (r == -ENOSPC) return LTE_UE_ERR_RADIO_FAILED;
	if (si == LTE_NOTE_SI_MIB) return LTE_UE_ERR_NO_TOWER;
	if (si) return LTE_UE_ERR_NO_SYSTEM_INFO;
	if (!(f->notes & LTE_NOTE_PRACH)) {
		return (f->notes & LTE_NOTE_SYNC) && r == -ENOMSG ? LTE_UE_ERR_NO_TOWER : LTE_UE_ERR_RADIO_FAILED;
	}
	if (!(f->notes & LTE_NOTE_RAR)) return LTE_UE_ERR_NO_ACCESS_RESPONSE;
	if (!(f->notes & LTE_NOTE_MSG3)) return r == -ETIME ? LTE_UE_ERR_ACCESS_LOST : LTE_UE_ERR_RADIO_FAILED;
	return LTE_UE_ERR_ACCESS_LOST;	/* Msg3 sent, no Msg4 for us */
}

struct lte_outcome lte_outcome(const struct lte_facts *f)
{
	const bool msg4 = (f->notes & LTE_NOTE_MSG4) != 0;
	const bool session = msg4 && f->session;
	const bool ok = session && f->query_tried && !f->up_error && f->answered;
	const lte_ue_stage_t stage = reached(f, session, ok);

	if (!msg4) {
		const lte_ue_err_t err = access_error(f);
		const bool other = err == LTE_UE_ERR_ACCESS_LOST && f->access_ret == 0 &&
				   (f->notes & LTE_NOTE_MSG4_OTHER);
		return result(err, stage, other ? LTE_SUB_OTHER_IDENTITY : f->access_ret);
	}
	if (!session) {	/* a setup refusal, or the SetupComplete never went out, or not listened */
		if (f->notes & LTE_NOTE_NO_PAYLOAD) return result(LTE_UE_ERR_NO_SIM, stage, f->sub);
		if (f->notes & LTE_NOTE_SETUP_UNSUPPORTED) {
			return result(LTE_UE_ERR_TOWER_NOT_SUPPORTED, stage, f->sub);
		}
		if (f->notes & LTE_NOTE_NO_SEED) return result(LTE_UE_ERR_NO_UPLINK_GRANT, stage, f->sub);
		if (!f->setup_submitted) return result(LTE_UE_ERR_NO_UPLINK_GRANT, stage, 0);
		return result(LTE_UE_ERR_NO_ANSWER, stage, 0);
	}
	if (ok) return result(LTE_UE_OK, stage, 0);

	const bool received = f->auth || f->reject_type || f->attach_accepted;
	if (f->setup_acked < f->setup_total && !received) {
		return result(LTE_UE_ERR_NO_UPLINK_GRANT, stage, f->setup_total - f->setup_acked);
	}
	if (f->auth && f->auth_failed) return result(LTE_UE_ERR_SIM_AUTH_FAILED, stage, f->auth_failed);
	if (f->smc_failed) return result(LTE_UE_ERR_SIM_AUTH_FAILED, stage, LTE_SUB_SMC);
	if (f->reject_type) {	/* sub: the network's cause, or the message type when it gave none */
		return result(LTE_UE_ERR_NETWORK_REJECTED, stage, f->reject_cause ? f->reject_cause : f->reject_type);
	}
	const bool unacked = f->replies ? f->last_acked < f->last_total : f->setup_acked < f->setup_total;
	const int lost = f->rrc_release ? LTE_SUB_RELEASE : f->knock_failed ? LTE_SUB_KNOCK : 0;
	if (!f->attach_accepted) {	/* no bearer: the network went quiet, or the link dropped */
		if (lost || (unacked && f->noseed2)) {
			return result(LTE_UE_ERR_LINK_LOST, stage,
				      f->record_full ? LTE_SUB_RECORD_FULL : lost ? lost : LTE_SUB_NO_GRANT);
		}
		return result(LTE_UE_ERR_NO_ANSWER, stage, f->record_full ? LTE_SUB_RECORD_FULL : f->last_reply);
	}
	if (!f->bearer) return result(LTE_UE_ERR_NO_BEARER, stage, LTE_SUB_NO_BEARER);
	if (!f->bearer_ip) return result(LTE_UE_ERR_NO_BEARER, stage, LTE_SUB_IP_ZERO);
	if (f->up_error) return result(LTE_UE_ERR_NO_BEARER, stage, LTE_SUB_DATA_ERROR);
	if (!f->query_sent) return result(LTE_UE_ERR_LINK_LOST, stage, LTE_SUB_NOT_SENT);
	if (lost) return result(LTE_UE_ERR_LINK_LOST, stage, lost);
	return result(LTE_UE_ERR_REPLY_TIMEOUT, stage, 0);
}

const char *lte_ue_err_text(lte_ue_err_t err)
{
	static const char *const text[] = {
		[LTE_UE_OK] = "ok",
		[LTE_UE_ERR_INVALID_ARGUMENT] = "bad argument, or radio not started",
		[LTE_UE_ERR_RADIO_BUSY] = "the radio is in use",
		[LTE_UE_ERR_RADIO_FAILED] = "radio or internal fault",
		[LTE_UE_ERR_NO_SIM] = "no SIM loaded",
		[LTE_UE_ERR_NO_TOWER] = "no tower found on this frequency",
		[LTE_UE_ERR_TOWER_NOT_SUPPORTED] = "this tower type is not supported",
		[LTE_UE_ERR_NO_SYSTEM_INFO] = "tower found, but its settings could not be read",
		[LTE_UE_ERR_NO_ACCESS_RESPONSE] = "the tower did not answer the access request",
		[LTE_UE_ERR_ACCESS_LOST] = "access not confirmed by the tower",
		[LTE_UE_ERR_NO_UPLINK_GRANT] = "the tower gave no uplink turn",
		[LTE_UE_ERR_SIM_AUTH_FAILED] = "the SIM keys were not accepted",
		[LTE_UE_ERR_NETWORK_REJECTED] = "the network refused the subscriber",
		[LTE_UE_ERR_NO_ANSWER] = "the network stopped answering",
		[LTE_UE_ERR_NO_BEARER] = "attached, but no data connection",
		[LTE_UE_ERR_REPLY_TIMEOUT] = "message sent, no reply",
		[LTE_UE_ERR_LINK_LOST] = "the link to the tower was lost",
		[LTE_UE_ERR_NOT_CONFIRMED] = "the tower did not confirm the sign-in",
		[LTE_UE_ERR_PREAMBLE_MADE] = "preamble made for the tower's settings; the next sign-in uses it",
	};
	const unsigned i = (unsigned)err;
	return i < sizeof(text) / sizeof(text[0]) && text[i] ? text[i] : "unknown error";
}
