/* SPDX-License-Identifier: AGPL-3.0-or-later */
#include "nr_ue.h"

#include <errno.h>
#include <string.h>

enum { session_id = 1, session_pti = 1, head = NR_NAS_HEADER };	/* one data session */
enum { cause_mac = 20, cause_synch = 21, cause_mismatch = 23, cause_security = 24, cause_no_5g_auth = 26 };

/* Uplink */

static int send_rrc(struct nr_ue *u, int n) { return nr_link_commit(&u->link, NR_SRB1, n); }

static int send_nas(struct nr_ue *u, uint8_t type, uint8_t *nas, size_t n)
{
	return nr_link_nas(&u->link, &u->nas, u->link.rb[NR_SRB2].cfg.lcid ? NR_SRB2 : NR_SRB1, type, 0, nas, n);
}

static int answer(struct nr_ue *u, uint8_t type, const uint8_t *msg, size_t n)
{
	uint8_t nas[head + 48];
	memcpy(nas + head, msg, n);
	return send_nas(u, type, nas, n);
}

static uint8_t *put(uint8_t *at, const void *from, size_t n) { return (uint8_t *)memcpy(at, from, n) + n; }

/* A Registration Request; all: with what may only go ciphered. */
static size_t registration(const struct nr_ue *u, bool all, uint8_t *p)
{
	uint8_t *at = put(p, (const uint8_t[]){NR_5GMM, 0, NR_REG_REQUEST, 0x79, 0}, 5);	/* no keys, initial, more follows */
	const size_t n = nr_suci(u->sim->imsi, u->mnc_digits, at + 1);
	*at = (uint8_t)n;
	at += 1 + n;
	if (all) at = put(at, (const uint8_t[]){0x10, 1, 0}, 3);		/* 5GMM capability: nothing */
	at = put(at, (const uint8_t[]){0x2e, 2, NR_EA0_EA2_BITS, NR_IA2_BIT}, 4);
	if (all && !u->no_texts) at = put(at, (const uint8_t[]){0x53, 1, 1}, 3);		/* text messages over NAS, please */
	return (size_t)(at - p);
}

/* IMEISV as a 5GS mobile identity (24.501 9.11.3.4). */
static uint8_t *imeisv(uint8_t *at)
{
	static const char digits[] = S3_LTE_NAS_IMEISV;
	*at++ = (uint8_t)((digits[0] & 15) << 4 | 5);
	return at + nr_bcd(at, digits + 1, 15);
}

/* The PDU session: IPv4, the DNS server's and the link's size asked for. */
static int ask_session(struct nr_ue *u)
{
	uint8_t nas[head + 48 + 32 + 16], *p = nas + head;
	static const uint8_t sm[] = {NR_5GSM, session_id, session_pti, NR_SESSION_REQUEST, 0xff, 0xff /* full rate with integrity */, 0x91 /* IPv4 */, 0xa1 /* SSC mode 1 */,
				     0x7b, 0, 7, 0x80, 0, 0x0d, 0, 0, 0x10, 0};
	uint8_t *at = put(p, (const uint8_t[]){NR_5GMM, 0, NR_UL_TRANSPORT, 1, 0, sizeof(sm)}, 6);
	at = put(at, sm, sizeof(sm));
	at = put(at, (const uint8_t[]){0x12, session_id, 0x81}, 3);		/* a new one */
	if (u->slice[0]) *at++ = 0x22, at = put(at, u->slice, 1U + u->slice[0]);
	const size_t name = u->dnn ? strlen(u->dnn) : 0;
	if (name && name <= 32) *at++ = 0x25, *at++ = (uint8_t)name, at = put(at, u->dnn, name);
	return send_nas(u, 2, nas, (size_t)(at - p));
}

/* The first NAS message of a connection, inside the RRCSetupComplete. */
static int first_message(struct nr_ue *u, unsigned transaction)
{
	uint8_t nas[head + 48], *p = nas + head;
	size_t room = 100;
	uint8_t *to = nr_link_room(&u->link, NR_SRB1, &room);
	if (!to) return -EAGAIN;
	if (!u->registered) return send_rrc(u, nr_rrc_setup_complete(transaction, u->network, p, registration(u, false, p), -1, to, room));
	/* Service Request: in the clear who asks, in the container the same and the session that wants its bearer. */
	uint8_t *at = put(p, (const uint8_t[]){NR_5GMM, 0, NR_SERVICE_REQUEST, (uint8_t)((u->paged ? 0x20 : 0x10) | u->nas.ksi), 0, 7, 0xf4}, 7);
	at = put(at, u->guti + 5, 6);
	const size_t clear = (size_t)(at - p);
	const uint8_t bearer[] = {0x40, 2, 1 << session_id, 0};
	const size_t inner = clear + (u->session ? sizeof(bearer) : 0);
	at = put(at, (const uint8_t[]){0x71, 0, (uint8_t)inner}, 3);
	memcpy(at, p, clear);
	if (u->session) memcpy(at + clear, bearer, sizeof(bearer));
	if (!u->nas.on || (u->nas.nea == S3_LTE_EEA2 && s3_lte_eea2(u->nas.k_enc, u->nas.tx, 1, 0, at, 8 * inner, at))) return -EPROTO;
	u->kgnb_count = u->nas.tx;
	u->paged = false;
	const int n = nr_nas_seal(&u->nas, false, 1, nas, clear + 3 + inner);
	const int part2 = (u->guti[5] << 8 | u->guti[6]) >> 7;
	return n < 0 ? n : send_rrc(u, nr_rrc_setup_complete(transaction, u->network, nas, (size_t)n, part2, to, room));
}

/* Downlink NAS */

static void forget(struct nr_ue *u)
{
	wipe(&u->nas, sizeof(u->nas)), wipe(u->proven, sizeof(u->proven));
	u->has_proven = false;
	u->registered = u->session = false;
}

/* msg: the whole refusal, its elements begin at p. */
static void note(struct nr_ue *u, const uint8_t *msg, size_t size, const uint8_t *p)
{
	uint8_t *to = u->refusal;
	memset(to, 0, sizeof(u->refusal));
	u->wait_s[0] = u->wait_s[1] = -1;
	*to++ = size > 255 ? 255 : (uint8_t)size, *to++ = msg[1];
	for (size_t left = (size_t)(msg + size - p), head, n; (n = nr_ie_size(p, left, &head)) > 0; p += n, left -= n) {
		const int unit = n == 3 ? p[2] >> 5 : 0, v = n == 3 ? p[2] & 31 : 0;	/* "GPRS timer 2", 24.008 10.5.7.4 */
		if ((p[0] == 0x5f || p[0] == 0x16) && n == 3) u->wait_s[p[0] == 0x16] = unit == 7 ? -2 : unit == 0 ? 2 * v : unit == 2 ? 360 * v : 60 * v;
		if (to < u->refusal + sizeof(u->refusal)) *to++ = p[0], *to++ = n - head > 255 ? 255 : (uint8_t)(n - head);
	}
}

static int refused(struct nr_ue *u, uint8_t cause)
{
	forget(u);
	u->cause = cause;
	u->state = NR_UE_REFUSED;
	return 0;
}

/* type: how the challenge came; its answer goes the same way. */
static int authenticate(struct nr_ue *u, uint8_t type, const uint8_t *p, size_t n)
{
	/* key set, ABBA, RAND, AUTN */
	const size_t at = n > 5 ? 5U + p[4] : n;
	if (n < at + 17 + 18 || p[4] < 2 || (p[3] & 15) > 6 || p[at] != 0x21 || p[at + 17] != 0x20 || p[at + 18] != 16) return -EBADMSG;
	const uint8_t *rand = p + at + 1, *autn = p + at + 19;
	struct s3_softsim_response r;
	uint8_t out[21] = {NR_5GMM, 0, NR_AUTH_FAILURE, cause_no_5g_auth};
	size_t size = 4;
	int rc = autn[6] & 0x80 ? s3_softsim_authenticate(u->sim, u->sequence, rand, autn, &r) : -ENOTSUP;
	if (rc == 0) {
		struct nr_chain k;
		nr_chain(r.ck, r.ik, rand, r.res, autn, u->sn_name, u->sim->imsi, p + 5, &k);
		memcpy(u->proven, k.kamf, 32);
		u->proven_ksi = p[3] & 7, u->has_proven = true;
		out[2] = NR_AUTH_RESPONSE, out[3] = 0x2d, out[4] = 16;
		memcpy(out + 5, k.res_star, 16);
		size = 21;
		wipe(&k, sizeof(k));
	} else if (rc == -EAGAIN) {
		out[3] = cause_synch, out[4] = 0x30, out[5] = 14;
		memcpy(out + 6, r.auts, 14);
		size = 20;
		u->resyncs++;
	} else if (rc == -EACCES) {
		out[3] = u->cause = cause_mac;		/* the cell does not have our card's key */
	} else if (rc == -ENOTSUP) {
		u->cause = cause_no_5g_auth;
	} else {
		return rc;
	}
	wipe(&r, sizeof(r));
	return answer(u, type ? 2 : 0, out, size);
}

/* The keys it names must be those of a challenge this card has just answered (24.501 5.4.2.3), or the ones in use: those are the only two sources of a
 * key here. All is tried on a copy: what does not prove itself changes nothing, and the counts of keys in use never go back. */
static int security_mode(struct nr_ue *u, uint8_t *msg, size_t size)
{
	const uint8_t *p = msg + head;
	const size_t n = size - head;
	if (n < 8 || p[5] < 2 || p[5] > 8 || n < 6U + p[5]) return -EBADMSG;
	const uint8_t nea = p[3] >> 4, ksi = p[4] & 15;
	const bool fresh = u->has_proven && ksi == u->proven_ksi;
	struct nr_nas_sec s = u->nas;
	size_t len;
	uint8_t cause = cause_security;
	if ((fresh || (u->nas.on && ksi == u->nas.ksi)) && (p[3] & 15) == S3_LTE_EIA2 && (nea == S3_LTE_EEA0 || nea == S3_LTE_EEA2)) {
		if (fresh) memcpy(s.kamf, u->proven, 32), s.ksi = ksi;
		nr_nas_sec_start(&s, nea);
		if (!fresh) s.tx = u->nas.tx, s.rx = u->nas.rx;
		const uint8_t *more = nr_ie(p + 6 + p[5], n - 6 - p[5], 0x36, &len);
		if (nr_nas_open(&s, true, msg, size) < 0 || (more && len && *more & 1)) cause = cause_security;		/* bit 1: another K_AMF from this one, not here */
		else cause = p[6] != NR_EA0_EA2_BITS || p[7] != NR_IA2_BIT ? cause_mismatch : 0;	/* somebody changed what we can */
	}
	if (!cause) u->nas = s, u->has_proven = false, wipe(u->proven, sizeof(u->proven));
	wipe(&s, sizeof(s));
	if (cause) {
		u->cause = cause;
		return answer(u, u->nas.on ? 2 : 0, (const uint8_t[]){NR_5GMM, 0, NR_SEC_REJECT, cause}, 4);
	}
	const uint8_t *want = nr_ie(p + 6 + p[5], n - 6 - p[5], 0xe0, &len);
	uint8_t nas[head + 80], *at = put(nas + head, (const uint8_t[]){NR_5GMM, 0, NR_SEC_COMPLETE}, 3);
	if (want && (*want & 7) == 1) at = imeisv(put(at, (const uint8_t[]){0x77, 0, 9}, 3));
	const size_t all = registration(u, true, at + 3);
	at = put(at, (const uint8_t[]){0x71, 0, (uint8_t)all}, 3) + all;
	u->kgnb_count = u->nas.tx;
	u->state = NR_UE_SECURE;
	return send_nas(u, 4, nas, (size_t)(at - nas) - head);
}

static int registered(struct nr_ue *u, const uint8_t *p, size_t n)
{
	size_t len;
	if (n < 5 || n < 4U + p[3]) return -EBADMSG;
	const uint8_t *ies = p + 4 + p[3], *guti = nr_ie(ies, n - 4 - p[3], 0x77, &len);
	u->sms = p[4] & 8;
	if (guti && len == 11) memcpy(u->guti, guti, 11);
	const bool named = guti && len == 11;
	const uint8_t *slices = nr_ie(ies, n - 4 - p[3], 0x15, &len);
	if (slices && len > slices[0] && slices[0] < sizeof(u->slice)) memcpy(u->slice, slices, 1U + slices[0]);
	u->registered = named;
	u->state = NR_UE_REGISTERED;
	int rc = named ? answer(u, 2, (const uint8_t[]){NR_5GMM, 0, NR_REG_COMPLETE}, 3) : 0;
	return rc ? rc : ask_session(u);
}

static void online(struct nr_ue *u)
{
	if (u->session && u->link.rb[NR_DRB].cfg.lcid) u->state = NR_UE_ONLINE;
}

static int session(struct nr_ue *u, const uint8_t *p, size_t n)
{
	if (n < 5 || p[0] != NR_5GSM || p[1] != session_id) return -EPROTO;
	if (p[3] == NR_SESSION_REJECT) return u->session_cause = p[4], 0;
	if (p[3] == NR_SESSION_RELEASE) {
		u->session = false;
		u->state = NR_UE_REGISTERED;
		u->session_cause = p[4];
		uint8_t nas[head + 16];
		memcpy(nas + head, (const uint8_t[]){NR_5GMM, 0, NR_UL_TRANSPORT, 1, 0, 4, NR_5GSM, session_id, p[2], NR_SESSION_RELEASED, 0x12, session_id}, 12);
		return send_nas(u, 2, nas, 12);
	}
	if (p[3] != NR_SESSION_ACCEPT || n < 7) return -ENOTSUP;
	size_t at = 7 + ((size_t)p[5] << 8 | p[6]), len;	/* QoS rules */
	if (at >= n) return -EBADMSG;
	at += 1U + p[at];					/* the session's rate */
	if (at > n) return -EBADMSG;
	const uint8_t *a = nr_ie(p + at, n - at, 0x29, &len);
	if (!a || len < 5 || (a[0] & 7) != 1) return -EBADMSG;	/* only IPv4 was asked for */
	memcpy(u->ip, a + 1, 4);
	bool dns = false;		/* the first of several counts */
	const uint8_t *o = nr_ie(p + at, n - at, 0x7b, &len);
	for (size_t i = 1; o && i + 3 <= len && i + 3 + o[i + 2] <= len; i += 3U + o[i + 2]) {
		if (!dns && o[i] == 0 && o[i + 1] == 0x0d && o[i + 2] == 4) memcpy(u->dns, o + i + 3, 4), dns = true;
		if (o[i] == 0 && o[i + 1] == 0x10 && o[i + 2] == 2) u->mtu = (uint16_t)(o[i + 3] << 8 | o[i + 4]);
	}
	u->session = true;
	online(u);
	return 0;
}

static int send_cp(struct nr_ue *u, const uint8_t *cp, size_t n)
{
	uint8_t nas[NR_NAS_BYTES];
	if (!n || n + head + 6 > sizeof(nas)) return -EMSGSIZE;
	memcpy(nas + head, (const uint8_t[]){NR_5GMM, 0, NR_UL_TRANSPORT, 2, 0, (uint8_t)n}, 6);
	memcpy(nas + head + 6, cp, n);
	return send_nas(u, 2, nas, 6 + n);
}

static int text(struct nr_ue *u, const uint8_t *cp, size_t n)
{
	struct nr_text t;
	uint8_t out[7];
	nr_text_read(true, cp, n, &t);
	if (t.kind == NR_TEXT_NONE) return -ENOTSUP;
	if (t.kind == NR_TEXT_CP_ACK) return 0;
	int rc = cp[1] == 1 ? send_cp(u, out, nr_text_answer(false, NR_TEXT_CP_ACK, t.ti, 0, 0, out)) : 0;
	if (t.kind != NR_TEXT_MESSAGE) return u->text_state = t.kind, rc;
	if (rc == 0) rc = send_cp(u, out, nr_text_answer(false, NR_TEXT_REPORT, t.ti, t.ref, 0, out));
	if (u->text_in) u->text_in(u->context, t.number, t.text);
	return rc;
}

static int nas_in(struct nr_ue *u, uint8_t *msg, size_t size)
{
	uint8_t *p = msg;
	size_t n = size;
	if (size < 3 || msg[0] != NR_5GMM) return -EBADMSG;
	const uint8_t type = msg[1] & 15;
	if (u->state == NR_UE_REFUSED || u->leaving) return -EACCES;	/* it is over */
	if (type) {
		if (size < head + 3) return -EBADMSG;
		p = msg + head;
		n = size - head;
		if (type == 3 && p[0] == NR_5GMM && p[2] == NR_SEC_COMMAND) return u->state != NR_UE_SIGN_IN ? -EPROTO : security_mode(u, msg, size);
		if (type > 2) return -EPROTO;			/* 3 and 4 belong to the security command and its answer */
		const int rc = nr_nas_open(&u->nas, true, msg, size);
		if (rc < 0) return rc;
	} else if (u->state != NR_UE_SIGN_IN) {
		return -EACCES;					/* 24.501 4.4.4.2: once this connection is secured, nothing unsigned */
	} else if (u->nas.on) {
		/* We have keys: a cell that lost them may say so, or challenge the card (24.501 asks for both). A false cell can say so too: then the phone
		 * signs in anew and names its card in the clear, as every new phone does without a key of its home network. */
		if (p[2] == NR_SERVICE_REJECT && n > 3 && (p[3] == 9 || p[3] == 10)) return forget(u), u->cause = p[3], 0;
		if (p[2] != NR_AUTH_REQUEST) return -EACCES;
	} else if (p[2] != NR_AUTH_REQUEST && p[2] != NR_AUTH_REJECT && p[2] != NR_IDENTITY_REQUEST &&
		   (p[2] != NR_REG_REJECT || (n > 3 && (p[3] == 76 || p[3] == 78 || p[3] == 81 || p[3] == 82)))) {
		return -EACCES;
	}
	if (p[0] != NR_5GMM) return -EPROTO;
	switch (p[2]) {
	case NR_AUTH_REQUEST: return authenticate(u, type, p, n);
	case NR_AUTH_REJECT: return note(u, msg, size, p + 3), refused(u, u->cause ? u->cause : 3);	/* what our card said before tells more */
	case NR_REG_REJECT: case NR_SERVICE_REJECT: return n > 3 ? note(u, msg, size, p + 4), refused(u, p[3]) : -EBADMSG;
	case NR_REG_ACCEPT: return u->state == NR_UE_SECURE ? registered(u, p, n) : -EPROTO;
	case NR_SERVICE_ACCEPT: u->state = NR_UE_REGISTERED; return online(u), 0;
	case NR_IDENTITY_REQUEST: {
		if (n < 4) return -EBADMSG;
		uint8_t out[24] = {NR_5GMM, 0, NR_IDENTITY_RESPONSE};
		const unsigned what = p[3] & 7;
		if (what != 1 && (what != 5 || !u->nas.on)) return -EACCES;	/* the device's number only to a network we trust */
		out[4] = (uint8_t)(what == 1 ? nr_suci(u->sim->imsi, u->mnc_digits, out + 5) : (size_t)(imeisv(out + 5) - out - 5));
		return answer(u, u->nas.on ? 2 : 0, out, 5U + out[4]);
	}
	case NR_CONFIG_UPDATE: {
		size_t len;
		const uint8_t *guti = nr_ie(p + 3, n - 3, 0x77, &len);
		if (guti && len == 11) memcpy(u->guti, guti, 11);
		const uint8_t *flags = nr_ie(p + 3, n - 3, 0xd0, &len);
		return flags && *flags & 1 ? answer(u, 2, (const uint8_t[]){NR_5GMM, 0, NR_CONFIG_COMPLETE}, 3) : 0;
	}
	case NR_DL_TRANSPORT: {
		if (n < 6 || n < 6 + ((size_t)p[4] << 8 | p[5])) return -EBADMSG;
		const size_t size_in = (size_t)p[4] << 8 | p[5];
		size_t len;
		if ((p[3] & 15) == 2) return u->no_texts ? -ENOTSUP : text(u, p + 6, size_in);
		const uint8_t *why = nr_ie(p + 6 + size_in, n - 6 - size_in, 0x58, &len);
		if (why) return u->session_cause = *why, 0;	/* our session request comes back undelivered */
		return (p[3] & 15) == 1 ? session(u, p + 6, size_in) : -ENOTSUP;
	}
	case NR_DEREG_REQUEST_NET: {
		const int rc = answer(u, 2, (const uint8_t[]){NR_5GMM, 0, NR_DEREG_ACCEPT_NET}, 3);
		u->registered = u->session = false;
		u->state = NR_UE_SIGN_IN;
		return rc;
	}
	default: return -ENOTSUP;
	}
}

/* Downlink RRC */

static int settings(struct nr_ue *u, const uint8_t *msg, const struct nr_rrc *r)
{
	if (r->group_size) u->ded_changes++;
	const int rc = nr_rrc_ded(msg, r, &u->ded);
	if (rc) return rc;
	/* One data bearer, not two. */
	const struct nr_rb *const data = &u->link.rb[NR_DRB];
	u->unable = r->drbs > 1 || (r->drbs && data->cfg.lcid && data->cfg.id != r->drb.id) || (u->can && u->ded.there && !u->can(u->context, &u->ded));
	return u->unable ? -ENOTSUP : 0;
}

static int rrc_security(struct nr_ue *u, const struct nr_rrc *r, uint8_t *sdu, size_t size)
{
	struct nr_link *l = &u->link;
	size_t room = 16;
	int rc = u->nas.on && !l->secure ? 0 : -EPROTO;		/* on: the network has proved itself with these keys */
	if (rc == 0 && (r->nia != S3_LTE_EIA2 || (r->nea != S3_LTE_EEA0 && r->nea != S3_LTE_EEA2))) rc = -ENOTSUP;
	if (rc == 0) nr_link_keys(l, u->nas.kamf, u->kgnb_count, r->nea), rc = nr_link_check(l, NR_SRB1, sdu, size);
	uint8_t *to = nr_link_room(l, NR_SRB1, &room);
	if (l->secure) return rc;
	if (rc) return to ? send_rrc(u, nr_rrc_simple(NR_RRC_SECURITY_FAILURE, r->transaction, to, room)), rc : rc;
	if (!to) return -EAGAIN;
	l->secure = true;
	rc = send_rrc(u, nr_rrc_simple(NR_RRC_SECURITY_COMPLETE, r->transaction, to, room));
	l->cipher_tx = l->cipher_rx = true;		/* from the next message on */
	return rc;
}

static int deliver(void *context, unsigned rb, uint8_t *sdu, size_t size)
{
	struct nr_ue *u = context;
	struct nr_link *l = &u->link;
	if (rb >= NR_DRB) {
		if (u->ip_in) u->ip_in(u->context, sdu, size);
		return 0;
	}
	struct nr_rrc r;
	size_t room = 40;
	uint8_t *to;
	int rc = nr_rrc_read(NR_DL_DCCH, sdu, size, &r);
	if (rc) return rc;
	switch (r.kind) {
	case NR_RRC_SECURITY_COMMAND: return rrc_security(u, &r, sdu, size);
	case NR_RRC_CAPABILITY_ENQUIRY:
		to = nr_link_room(l, NR_SRB1, &room);
		return to ? send_rrc(u, nr_rrc_capability(r.transaction, r.rats, 1, to, room)) : -EAGAIN;
	case NR_RRC_RELEASE:
		nr_ue_lost(u);
		u->released = true;
		u->release = r.release;
		return 0;
	case NR_RRC_RECONFIGURATION:
		if (!l->secure) return -EPROTO;
		if (r.full) nr_ded_init(&u->ded);
		rc = settings(u, sdu, &r);
		if (u->unable) nr_ue_lost(u);		/* no Complete (38.331 5.3.5.8.2): the network would go on with what we cannot hear */
		if (rc) return rc;
		if (r.srbs & 4) nr_link_bearer(l, NR_SRB2, &r.srb[1]);
		if (r.drbs) nr_link_bearer(l, NR_DRB, &r.drb);
		to = nr_link_room(l, NR_SRB1, &room);
		rc = to ? send_rrc(u, nr_rrc_simple(NR_RRC_RECONFIGURATION_COMPLETE, r.transaction, to, room)) : -EAGAIN;
		online(u);
		break;
	case NR_RRC_DL_INFORMATION: break;
	default: return -ENOTSUP;
	}
	for (unsigned i = 0; i < r.nas_count; i++) {
		uint8_t *nas = nr_rrc_nas(sdu, &r, i);
		const size_t n = r.nas[i].size, at = n > 1 && nas[1] & 15 ? head + 2U : 2;
		const int one = nas_in(u, nas, n);
		if (one) rc = one;
		if (n <= at || u->heard_n + 2U > sizeof(u->heard)) continue;
		u->heard[u->heard_n++] = (uint8_t)(nas[at] | (one ? 0x80 : 0));
		if (one) u->heard[u->heard_n++] = n > at + 1 ? nas[at + 1] : 0;
	}
	return rc;
}

/* The owner's calls */

void nr_ue_init(struct nr_ue *u, const struct s3_softsim_profile *sim, struct s3_softsim_sequence *sequence)
{
	wipe(&u->state, sizeof(*u) - offsetof(struct nr_ue, state));
	u->sim = sim;
	u->sequence = sequence;
	u->mtu = NR_SDU_BYTES - 8;
}

void nr_ue_cell(struct nr_ue *u, int mcc, int mnc, int mnc_digits)
{
	nr_sn_name(mcc, mnc, u->sn_name);
	int m = 0, n = 0;
	for (int i = 0; i < 3; i++) m = 10 * m + (u->sim->imsi[i] & 15);
	for (int i = 0; i < mnc_digits; i++) n = 10 * n + (u->sim->imsi[3 + i] & 15);
	u->mnc_digits = u->home_digits ? u->home_digits : m == mcc && n == mnc ? (uint8_t)mnc_digits : 2;
}

static int fill(uint8_t *mac, size_t size, uint8_t lcid, const uint8_t *body, size_t n)
{
	if (size < 1 + n) return -ENOSPC;
	mac[0] = lcid;
	memcpy(mac + 1, body, n);
	memset(mac + 1 + n, 0, size - 1 - n);
	if (size > 1 + n) mac[1 + n] = 63;		/* padding */
	return (int)size;
}

int nr_ue_msg3(struct nr_ue *u, const uint8_t random[5], uint8_t *mac, size_t size)
{
	uint64_t id = 0;
	nr_link_reset(&u->link, false);
	u->link.deliver = deliver;
	u->link.context = u;
	u->released = u->leaving = u->unable = false;
	u->release = u->refusal[0] = u->heard_n = 0;
	u->cause = u->resyncs = 0;
	u->has_proven = false;			/* a challenge counts in its own connection only */
	if (!u->registered) forget(u);
	/* The TMSI's last 39 bits, or a random number. */
	for (unsigned i = 0; i < 5; i++) id = id << 8 | (u->registered ? u->guti[6 + i] : random[i]);
	(void)nr_rrc_setup_request(u->registered, id, !u->registered ? NR_CAUSE_SIGNALLING : u->paged ? NR_CAUSE_MT : NR_CAUSE_DATA, u->request);
	u->state = NR_UE_SETUP;
	return fill(mac, size, 52, u->request, 6);
}

int nr_ue_crnti(uint8_t *mac, size_t size, uint16_t crnti)
{
	return fill(mac, size, 58, (const uint8_t[]){(uint8_t)(crnti >> 8), (uint8_t)crnti}, 2);
}

int nr_ue_msg4(struct nr_ue *u, const uint8_t *mac, size_t size, uint32_t now)
{
	struct nr_mac_in in;
	struct nr_rrc r;
	(void)now;
	int rc = nr_mac_read(true, mac, size, &in);
	if (rc) return rc;
	if (u->state != NR_UE_SETUP || !in.identity || memcmp(in.identity, u->request, 6)) return 0;
	rc = in.ccch ? nr_rrc_read(NR_DL_CCCH, in.ccch, in.ccch_size, &r) : -EBADMSG;
	if (rc) return rc;
	if (r.kind != NR_RRC_SETUP || !(r.srbs & 2)) return u->state = NR_UE_IDLE, -ECONNREFUSED;
	nr_ded_init(&u->ded);
	rc = settings(u, in.ccch, &r);
	if (rc) return u->state = NR_UE_IDLE, rc;
	nr_link_bearer(&u->link, NR_SRB1, &r.srb[0]);
	u->state = NR_UE_SIGN_IN;
	rc = first_message(u, r.transaction);
	return rc ? rc : 1;
}

int nr_ue_dl(struct nr_ue *u, const uint8_t *mac, size_t size, uint32_t now)
{
	struct nr_mac_in in;
	return u->state > NR_UE_SETUP ? nr_link_rx(&u->link, mac, size, now, &in) : -ENOTCONN;
}

int nr_ue_ul(struct nr_ue *u, uint8_t *mac, size_t size, uint32_t now)
{
	if (u->state > NR_UE_IDLE) return nr_link_tx(&u->link, mac, size, now);
	memset(mac, 0, size), mac[0] = 63;	/* released: only padding, whatever still waits */
	return 0;
}

void nr_ue_tick(struct nr_ue *u, uint32_t now)
{
	nr_link_tick(&u->link, now);
	if (u->link.failed || (u->leaving && !nr_link_busy(&u->link, NR_SRB1) && !nr_link_busy(&u->link, NR_SRB2))) nr_ue_lost(u);
}

int nr_ue_send_ip(struct nr_ue *u, const uint8_t *ip, size_t size)
{
	size_t room = size;
	if (u->state != NR_UE_ONLINE) return -ENOTCONN;
	if (size > u->mtu) return -EMSGSIZE;
	uint8_t *to = nr_link_room(&u->link, NR_DRB, &room);
	if (!to || room < size) return -EAGAIN;
	memcpy(to, ip, size);
	return nr_link_commit(&u->link, NR_DRB, (int)size);
}

unsigned nr_ue_id(const struct nr_ue *u) { return (u->guti[9] & 3U) << 8 | u->guti[10]; }

bool nr_ue_paged(struct nr_ue *u, const uint8_t *msg, size_t n)
{
	uint64_t id = 0;
	for (unsigned i = 5; i < 11; i++) id = id << 8 | u->guti[i];
	return u->paged = u->registered && u->state == NR_UE_IDLE && nr_rrc_paged(msg, n, id);
}

int nr_ue_send_text(struct nr_ue *u, const char *number, const char *text)
{
	uint8_t cp[NR_NAS_BYTES - head - 6];
	if (u->state < NR_UE_REGISTERED || u->state > NR_UE_ONLINE) return -ENOTCONN;
	if (!u->sms) return -EOPNOTSUPP;
	const size_t n = nr_text_write(false, 0, ++u->text_ref, "0", number, text, cp, sizeof(cp));
	const int rc = n ? send_cp(u, cp, n) : -EINVAL;
	if (rc == 0) u->text_state = NR_TEXT_MESSAGE;
	return rc;
}

int nr_ue_leave(struct nr_ue *u)
{
	if (u->state < NR_UE_REGISTERED || u->state > NR_UE_ONLINE) return -ENOTCONN;
	uint8_t out[17] = {NR_5GMM, 0, NR_DEREG_REQUEST, (uint8_t)(u->nas.ksi << 4 | 9), 0, 11};	/* switched off, 3GPP access */
	memcpy(out + 6, u->guti, 11);
	const int rc = answer(u, 2, out, sizeof(out));
	if (rc == 0) u->registered = u->session = false, u->leaving = true, u->state = NR_UE_SIGN_IN;
	return rc;
}

void nr_ue_lost(struct nr_ue *u)
{
	if (u->state != NR_UE_REFUSED) u->state = NR_UE_IDLE;
}
