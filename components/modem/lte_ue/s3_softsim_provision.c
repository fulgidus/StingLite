/* SPDX-License-Identifier: AGPL-3.0-or-later */

#include "lte_ue_priv.h"

#include <errno.h>
#include <stdlib.h>
#include <string.h>

#include "uicc/utils.h"

/* The loaded profile (RAM: a reset empties it); SQN state and session live in RTC memory. */
static struct s3_softsim_profile loaded_profile;

/* USIM SQN state (TS 33.102 C.2) in RTC slow memory; a tagged checksum tells it from power-on noise. */
#define SQN_STATE_MAGIC 0x53514e31U /* "SQN1" */
static SDR_RTC_NOINIT struct {
	uint32_t magic, check;
	struct s3_softsim_sequence sequence;
} sqn_state;

static uint32_t sqn_check(void)
{
	const uint8_t *bytes = (const uint8_t *)&sqn_state.sequence;
	uint32_t hash = 2166136261U;
	for (size_t i = 0; i < sizeof(sqn_state.sequence); i++) hash = (hash ^ bytes[i]) * 16777619U;
	return hash;
}

static void sqn_reset(void)
{
	ss_memzero(&sqn_state.sequence, sizeof(sqn_state.sequence));
	sqn_state.check = sqn_check();
	sqn_state.magic = SQN_STATE_MAGIC;
}

/* One attach's SRB1 session (NAS/AS security, PDCP COUNTs, bearer) in RTC slow memory; CK, IK, K_eNB never kept.
 * The serving network is SIB1's (s3_softsim_set_serving_plmn), read before every sign-in. */
#define SESSION_MAGIC 0x53524232U /* "SRB2" */
static SDR_RTC_NOINIT struct {
	uint32_t magic;
	struct s3_lte_srb1_session s;
} session_state;

static struct s3_lte_srb1_session *session(void)
{
	struct s3_lte_srb1_session *s = &session_state.s;
	if (session_state.magic != SESSION_MAGIC) {
		ss_memzero(&session_state, sizeof(session_state));
		s3_lte_srb1_session_start(s);
		session_state.magic = SESSION_MAGIC;
	}
	s->nas.ue_eea = S3_LTE_NAS_UE_EEA;
	s->nas.ue_eia = S3_LTE_NAS_UE_EIA;
	s->srb2_tx = false; /* The rach_msg3 UL path sends on LCID 1 only. */
	return s;
}

static struct s3_lte_nas_sec *nas_sec(void)
{
	return &session()->nas;
}

/* The default bearer's user plane, restarted every attach (K_UPenc stays in the AS context). */
static struct s3_lte_up up_state;

static struct s3_lte_up_store up_store;

int s3_softsim_udp_query(const uint8_t **pdu)
{
	struct s3_lte_srb1_session *s = session();
	struct s3_lte_up *up = &up_state;
	int rc = s3_lte_up_start(up, &s->bearer, &s->as);
	if (rc == 0) {
		uint32_t random[2];
		sdr_random_fill(random, sizeof(random));
		rc = s3_lte_up_dns_query(up, &s->as, S3_LTE_UP_DNS_NAME, (uint16_t)random[0],
					 (uint16_t)(49152U + (random[0] >> 16) % 16384U),
					 (uint16_t)random[1]);
	}
	if (rc < 0) {
		up->state = S3_LTE_UP_IDLE;
		up->ul_size = 0;
		up->error = (int8_t)MAX(rc, INT8_MIN);
	} else if (pdu) {
		*pdu = up->ul_pdu;
	}
	up->tried = 1;
	return rc;
}

/* Hold mode (lte_ue_hold in lte_ue.h) */

/* Two packet slots (PDCP header + IP), alternating; started: link up told. */
static uint8_t hold_slot[2][S3_LTE_PDCP_DRB_HEADER + LTE_UE_HOLD_MTU];
static bool hold_started;
static const struct lte_ue_hold *hold_hooks;

void s3_softsim_hold_set(const struct lte_ue_hold *hold)
{
	hold_hooks = hold;
}

bool s3_softsim_hold_keep(void)
{
	const struct lte_ue_hold *h = hold_hooks;
	return !h || !h->keep || h->keep(h->arg);
}

/* The next packet from the hold's source behind the PDCP header: its size, 0 none. */
static size_t hold_take(uint8_t *slot)
{
	const struct lte_ue_hold *h = hold_hooks;
	return h && h->next_ul ? h->next_ul(h->arg, slot + S3_LTE_PDCP_DRB_HEADER, LTE_UE_HOLD_MTU) : 0U;
}

int s3_softsim_hold_first(const uint8_t **pdu)
{
	struct s3_lte_srb1_session *s = session();
	struct s3_lte_up *up = &up_state;
	const struct lte_ue_hold *h = hold_hooks;
	if (!hold_started) {
		int rc = s3_lte_up_start(up, &s->bearer, &s->as);
		memset(&up_store, 0, sizeof(up_store));
		up->store = &up_store;
		up->tried = 1;
		if (rc < 0) {
			up->error = (int8_t)MAX(rc, INT8_MIN);
			return rc;
		}
		hold_started = true;
		up->held = true;	/* hold mode: the DL watch past the first reply, the open-SDU NACK */
		if (h && h->up) h->up(h->arg, up->ue_ip, up->dns_ip);
		return -EAGAIN;
	}
	const size_t n = hold_take(hold_slot[0]);
	if (!n) return -EAGAIN;
	const int rc = s3_lte_up_ip_first(up, &s->as, hold_slot[0], sizeof(hold_slot[0]),
					  hold_slot[0] + S3_LTE_PDCP_DRB_HEADER, n);
	if (rc < 0) up->error = (int8_t)MAX(rc, INT8_MIN);
	else if (pdu) *pdu = hold_slot[0];
	return rc;
}

int s3_softsim_hold_next(unsigned k)
{
	uint8_t *slot = hold_slot[k & 1U];
	const struct s3_lte_srb1_tx *tx = &up_state.tx;
	if (tx->submitted < tx->length) return -EBUSY;	/* before taking a packet off the source */
	const size_t n = hold_take(slot);
	if (!n) return -EAGAIN;
	return s3_lte_up_ip_next(&up_state, &session()->as, slot, sizeof(hold_slot[0]),
				 slot + S3_LTE_PDCP_DRB_HEADER, n, k);
}

int s3_softsim_udp_next(void)
{
	static uint8_t slot[2][S3_LTE_UP_UL_BYTES];

	return s3_lte_up_dns_next(&up_state, &session()->as, slot[up_state.query & 1U]);
}

void s3_softsim_udp_swap(struct s3_lte_srb1_tx *tx)
{
	s3_lte_up_swap_tx(&up_state, tx);
}

int s3_softsim_udp_rx_mac(const uint8_t *mac, size_t size, unsigned delta)
{
	if (up_state.state == S3_LTE_UP_IDLE) return 0;
	return s3_lte_up_rx_mac(&up_state, &session()->as, mac, size, delta);
}

bool s3_softsim_udp_status_due(unsigned delta)
{
	return up_state.state != S3_LTE_UP_IDLE &&
	       (up_state.rx.status_needed || s3_lte_up_nack_due(&up_state, delta));
}

int s3_softsim_udp_status(uint8_t *out, size_t capacity)
{
	if (up_state.state == S3_LTE_UP_IDLE) return 0;
	return s3_lte_up_status(&up_state, out, capacity);
}

struct s3_lte_up *s3_softsim_udp(void)
{
	return &up_state;
}

void s3_softsim_udp_status_sent(const uint8_t *pdu, size_t size, unsigned delta)
{
	s3_lte_up_status_sent(&up_state, pdu, size, delta);
}

void s3_softsim_udp_resend_start(void)
{
	if (up_state.state != S3_LTE_UP_IDLE) s3_lte_up_resend_start(&up_state);
}

static unsigned udp_resend_loops(void)
{
	return S3_SOFTSIM_UDP_RESEND_LOOPS + (up_state.watch ? S3_LTE_UP_POLLS + 1U : 0U);
}

bool s3_softsim_udp_resend_due(void)
{
	const struct s3_lte_rlc_retx *r = &up_state.retx;
	return up_state.state != S3_LTE_UP_IDLE && r->enabled && r->queued && r->loops < udp_resend_loops();
}

void s3_softsim_udp_knocked(void)
{
	s3_lte_srb1_knocked(&up_state.tx);
	struct s3_lte_rlc_retx *r = &up_state.retx;
	r->loops = (uint8_t)MIN(r->loops, udp_resend_loops() - 2U);
}

void s3_softsim_udp_resend_done(void)
{
	up_state.retx.loops++;
}

int s3_softsim_set_serving_plmn(unsigned mcc, unsigned mnc, unsigned mnc_digits)
{
	uint8_t sn_id[3];
	int rc = s3_lte_serving_network(mcc, mnc, mnc_digits, sn_id);
	if (rc == 0) memcpy(nas_sec()->sn_id, sn_id, sizeof(sn_id));
	return rc;
}

static void sqn_load(void)
{
	if (sqn_state.magic != SQN_STATE_MAGIC || sqn_state.check != sqn_check()) sqn_reset();
}

int s3_softsim_answer_srb1(uint8_t *pdcp, size_t size, struct s3_lte_srb1_event *ev,
			   struct s3_lte_nas_dl *msg, uint8_t *auth, uint8_t *out,
			   size_t capacity)
{
	if (!loaded_profile.imsi[0]) return -ENODATA;
	sqn_load();
	int rc = s3_lte_srb1_answer(session(), &loaded_profile, &sqn_state.sequence, pdcp, size,
				    ev, msg, auth, out, capacity);
	sqn_state.check = sqn_check();
	return rc;
}

int s3_softsim_srb1_followup(struct s3_lte_srb1_event *ev, uint8_t *out, size_t capacity)
{
	return s3_lte_srb1_followup(session(), ev, out, capacity);
}

const struct s3_lte_bearer *s3_softsim_bearer(void)
{
	const struct s3_lte_srb1_session *s = session();
	return (s->bearer.flags & S3_LTE_BEARER_ACCEPTED) ? &s->bearer : NULL;
}

const struct s3_lte_ded *s3_softsim_ded(void)
{
	const struct s3_lte_srb1_session *s = session();
	return s->ded.n ? &s->ded : NULL;
}

int s3_softsim_prepare_attach(uint8_t transaction, bool pdn_pco, uint8_t *out, size_t capacity)
{
	if (!loaded_profile.imsi[0]) return -ENODATA;
	/* A new attach: no security context, PDCP COUNTs from the start. */
	s3_lte_srb1_session_start(session());
	ss_memzero(&up_state, sizeof(up_state));
	hold_started = false;	/* hold mode: this try's bearer tells the link up again */
	const struct s3_lte_attach_request request = {
		.imsi = loaded_profile.imsi, .transaction = transaction, .plmn_index = 1,
		.eea_algorithms = S3_LTE_NAS_UE_EEA, .eia_algorithms = S3_LTE_NAS_UE_EIA,
		.pdn_pco = pdn_pco,
	};
	return s3_lte_attach_srb1(&request, out, capacity);
}

int s3_softsim_install(const char *hex, size_t len)
{
	struct s3_softsim_profile candidate;
	int rc = len > S3_SOFTSIM_HEX_MAX ? -EINVAL : s3_softsim_decode(hex, len, &candidate);

	if (rc == 0) s3_softsim_set(&candidate);
	s3_softsim_profile_clear(&candidate);
	return rc;
}

void s3_softsim_set(const struct s3_softsim_profile *profile)
{
	loaded_profile = *profile;
	sqn_reset();
	s3_lte_srb1_session_start(session());
	ss_memzero(&up_state, sizeof(up_state));
}

bool s3_softsim_loaded(void)
{
	return loaded_profile.imsi[0] != '\0';
}

void s3_softsim_clear(void)
{
	s3_softsim_profile_clear(&loaded_profile);
	sqn_reset();
	s3_lte_srb1_session_start(session());
	ss_memzero(&up_state, sizeof(up_state));
}
