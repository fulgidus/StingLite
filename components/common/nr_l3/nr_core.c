/* SPDX-License-Identifier: AGPL-3.0-or-later */
#include "nr_core.h"

#include <errno.h>
#include <string.h>
#include <strings.h>

#ifdef TOWER_HOST
#include "tower_host.h"
#endif

#pragma push_macro("__must_check")
#undef __must_check
#include "milenage/milenage.h"
#pragma pop_macro("__must_check")

enum { head = NR_NAS_HEADER, max_failures = 3, max_empty = 8, max_waiting = 320, ask_ahead = 600 };
/* Bytes that wait: a refusal of a packet goes only below max_waiting; the next packet is asked of the PC below ask_ahead, two blocks: its answer takes a while. */
enum { cause_unknown_ue = 9, cause_not_allowed = 11, cause_security = 23, cause_no_transport = 90, cause_session_type = 50, cause_no_such_net = 27 };

static struct nr_sub *sub(const struct nr_core *c) { return &c->subs[c->who]; }

/* The connection the card's phone is on and stays on, or NULL. */
static struct nr_core *there(const struct nr_core *c, unsigned who)
{
	struct nr_core *const at = c->subs[who].at;
	return at && at->who == who && at->state >= NR_CORE_AUTH && at->state <= NR_CORE_ACTIVE ? at : NULL;
}

/* The phone has proved itself here: any older connection of it is void. */
static void here(struct nr_core *c)
{
	struct nr_core *const old = sub(c)->at;
	if (old && old != c && old->who == c->who && nr_core_live(old)) old->state = NR_CORE_OVER;
	sub(c)->at = c, sub(c)->wanted = false, sub(c)->pages = 0;
}

/* A card's 5G-S-TMSI. Two apart: the last bits say in which frame a phone listens for its page, and even ones have the SSB there. */
static uint8_t *tmsi(const struct nr_core *c, unsigned who, uint8_t out[6])
{
	memcpy(out, c->net->mme + 1, 2), memcpy(out + 2, c->net->tmsi, 4);
	out[5] = (uint8_t)(out[5] + 2 * who);
	return out + 6;
}

static uint64_t number(const struct nr_core *c, unsigned who)
{
	uint8_t name[6];
	uint64_t id = 0;
	(void)tmsi(c, who, name);
	for (unsigned i = 0; i < 6; i++) id = id << 8 | name[i];
	return id;
}

/* Downlink */

static uint8_t next(struct nr_core *c) { return c->transaction = (c->transaction + 1) & 3; }

static int send_nas(struct nr_core *c, uint8_t type, uint8_t *nas, size_t n)
{
	/* To SRB2 once, and only when SRB1 is empty: a message that overtakes another makes the older one a replay for the phone. */
	if (c->set_up && !nr_link_busy(&c->link, NR_SRB1)) c->srb2 = true;
	return nr_link_nas(&c->link, &sub(c)->nas, c->srb2 ? NR_SRB2 : NR_SRB1, type, next(c), nas, n);
}

static int answer(struct nr_core *c, uint8_t type, const uint8_t *msg, size_t n)
{
	uint8_t nas[head + 64];
	memcpy(nas + head, msg, n);
	return send_nas(c, type, nas, n);
}

static uint8_t *put(uint8_t *at, const void *from, size_t n) { return (uint8_t *)memcpy(at, from, n) + n; }

void nr_core_release(struct nr_core *c)
{
	if (c->state > NR_CORE_MSG4 && c->state < NR_CORE_CLOSING) c->state = NR_CORE_CLOSING;
}

/* message with its cause, then the release. */
static int refuse(struct nr_core *c, uint8_t message, uint8_t cause)
{
	c->cause = cause;
	nr_core_release(c);
	return answer(c, 0, (const uint8_t[]){NR_5GMM, 0, message, cause}, message == NR_AUTH_REJECT ? 3 : 4);
}

/* A challenge for subs[who] (33.501 6.1.3.2). */
static int challenge(struct nr_core *c)
{
	struct nr_sub *s = sub(c);
	uint8_t sqn[6], ck[16], ik[16], res[8], out[42] = {NR_5GMM, 0, NR_AUTH_REQUEST, 0, 2, 0, 0, 0x21};
	size_t n = sizeof(res);
	char name[NR_SN_NAME];
	struct nr_chain k;
	const uint8_t *p = c->net->plmn;
	for (int i = 0; i < 6; i++) sqn[i] = (uint8_t)(s->card.sqn >> (40 - 8 * i));
	s->card.sqn++;
	memcpy(c->rand, c->fresh, 16);
	uint8_t *autn = out + 26;
	milenage_generate(s->card.opc, s->card.amf, s->card.key, sqn, c->rand, autn, ik, ck, res, &n);
	nr_sn_name((p[0] & 15) * 100 + (p[0] >> 4) * 10 + (p[1] & 15), (p[2] & 15) * 10 + (p[2] >> 4), name);
	nr_chain(ck, ik, c->rand, res, autn, name, s->card.imsi, out + 5, &k);
	memcpy(c->res_star, k.res_star, 16);
	memcpy(c->kamf, k.kamf, 32);
	wipe(&k, sizeof(k)), wipe(ck, 16), wipe(ik, 16), wipe(res, 8);
	out[3] = c->ksi = (uint8_t)((c->ksi + 1) % 7);
	memcpy(out + 8, c->rand, 16);
	out[24] = 0x20, out[25] = 16;
	c->state = NR_CORE_AUTH;
	return answer(c, 0, out, sizeof(out));
}

static int nas_security(struct nr_core *c)
{
	struct nr_sub *s = sub(c);
	here(c);
	s->registered = s->texts = false;
	s->session = s->calls = 0;
	s->nas.ksi = c->ksi;
	const uint8_t nea = c->net->cipher && c->caps[0] & 0x20 ? S3_LTE_EEA2 : S3_LTE_EEA0;
	uint8_t out[24] = {NR_5GMM, 0, NR_SEC_COMMAND, (uint8_t)(nea << 4 | S3_LTE_EIA2), s->nas.ksi, c->caps_size};
	uint8_t *at = put(out + 6, c->caps, c->caps_size);
	at = put(at, (const uint8_t[]){0xe1, 0x36, 1, 2}, 4);	/* IMEISV, and the whole Registration Request again */
	memcpy(s->nas.kamf, c->kamf, 32);
	wipe(c->kamf, 32);
	nr_nas_sec_start(&s->nas, nea);
	c->state = NR_CORE_NAS_SECURITY;
	return answer(c, 3, out, (size_t)(at - out));
}

static int rrc_security(struct nr_core *c)
{
	size_t room = 16;
	nr_link_keys(&c->link, sub(c)->nas.kamf, c->kgnb_count, sub(c)->nas.nea);
	c->link.secure = true;
	c->state = NR_CORE_RRC_SECURITY;
	uint8_t *to = nr_link_room(&c->link, NR_SRB1, &room);
	return to ? nr_link_commit(&c->link, NR_SRB1, nr_rrc_security_command(next(c), sub(c)->nas.nea, to, room)) : -EAGAIN;
}

static bool carries_calls(const struct nr_core *c) { return c->call_server && NR_RX_BYTES >= NR_RX_TWO; }

static int registration_accept(struct nr_core *c)
{
	const struct tower_net *net = c->net;
	uint8_t out[60], *at = put(out, (const uint8_t[]){NR_5GMM, 0, NR_REG_ACCEPT, 1, (uint8_t)(1 | (sub(c)->texts ? 8 : 0)) /* 3GPP access, text messages */, 0x77, 0, 11, 0xf2}, 9);
	at = tmsi(c, c->who, put(put(at, net->plmn, 3), net->mme, 1));
	at = put(at, (const uint8_t[]){0x54, 7, 0}, 3);
	at = put(put(at, net->plmn, 3), (const uint8_t[]){0, net->tac[0], net->tac[1], 0x15, 2, 1, 1 /* slice: broadband */}, 7);
	if (carries_calls(c)) at = put(at, (const uint8_t[]){0x21, 1, 1}, 3);	/* voice over IP: yes */
	at = put(at, (const uint8_t[]){0x5e, 1, 0xe0 /* no periodic one */}, 3);
	c->state = NR_CORE_ACCEPT;
	return answer(c, 2, out, (size_t)(at - out));
}

/* The reconfiguration with the data bearers the phone's sessions have not got yet, SRB2 with the first, and nas (n bytes behind room for the header). */
static int send_bearers(struct nr_core *c, uint8_t *nas, size_t n)
{
	const struct nr_sub *s = sub(c);
	const struct nr_rb *const rb = c->link.rb;
	const struct nr_bearers add = {!rb[NR_SRB2].cfg.lcid, c->relay, {rb[NR_DRB].cfg.lcid ? 0 : s->session, rb[NR_DRB2].cfg.lcid ? 0 : s->calls}};
	struct nr_rrc r;
	size_t room = 340;
	uint8_t *to = nr_link_room(&c->link, NR_SRB1, &room);
	if (!to || room < n + 130) return -EAGAIN;
	const int size = nr_nas_seal(&sub(c)->nas, true, 2, nas, n);
	if (size < 0) return size;
	const int m = nr_rrc_reconfiguration(next(c), &add, nas, (size_t)size, to, room);
	if (m > 0 && nr_rrc_read(NR_DL_DCCH, to, (size_t)m, &r) == 0) {	/* what we tell the phone is what we do */
		if (add.srb2) nr_link_bearer(&c->link, NR_SRB2, &r.srb[1]);
		if (add.session[0]) nr_link_bearer(&c->link, NR_DRB, &r.drb);
		if (add.session[1]) nr_link_bearer(&c->link, NR_DRB2, add.session[0] ? &r.drb2 : &r.drb);
	}
	return nr_link_commit(&c->link, NR_SRB1, m);
}

/* payload to the phone: a session's message, a text. bearers: with the session's bearer. */
static int send_transport(struct nr_core *c, uint8_t type, const uint8_t *payload, size_t n, uint8_t session, uint8_t cause, bool bearers)
{
	uint8_t nas[NR_NAS_BYTES], *at = put(nas + head, (const uint8_t[]){NR_5GMM, 0, NR_DL_TRANSPORT, type, 0, (uint8_t)n}, 6);
	if (n > sizeof(nas) - head - 10) return -EMSGSIZE;
	at = put(at, payload, n);
	if (session) *at++ = 0x12, *at++ = session;
	if (cause) *at++ = 0x58, *at++ = cause;
	n = (size_t)(at - nas) - head;
	return bearers ? send_bearers(c, nas, n) : send_nas(c, 2, nas, n);
}

static int refuse_session(struct nr_core *c, const uint8_t *sm, uint8_t cause)
{
	const uint8_t out[] = {NR_5GSM, sm[1], sm[2], NR_SESSION_REJECT, cause, 0x37, 1, 0xe0 /* for good: back-off timer "deactivated" */};
	return send_transport(c, 1, out, sizeof(out), sm[1], 0, false);
}

/* 24.501 8.3.1: a PDU Session Establishment Request becomes the accept: IPv4, one flow for everything, DNS and MTU; for calls the server's address. */
static int session(struct nr_core *c, const uint8_t *sm, size_t n, const uint8_t *dnn, size_t dnn_size)
{
	const struct tower_net *net = c->net;
	if (n < 4 || sm[0] != NR_5GSM) return -EBADMSG;
	struct nr_sub *const s = sub(c);
	if (sm[3] == NR_SESSION_RELEASED) {
		if (sm[1] == s->session) s->session = 0;
		if (sm[1] == s->calls) s->calls = 0;
		return 0;
	}
	if (sm[3] == 0xd1) {					/* release request: a command, normal */
		const uint8_t out[] = {NR_5GSM, sm[1], sm[2], NR_SESSION_RELEASE, 36};
		return send_transport(c, 1, out, sizeof(out), sm[1], 0, false);
	}
	if (sm[3] != NR_SESSION_REQUEST || n < 6) return -ENOTSUP;
	size_t len;
	const uint8_t *type = nr_ie(sm + 6, n - 6, 0x90, &len);
	const unsigned want = type ? *type & 7 : 1;
	const bool calls = dnn && dnn_size >= 4 && !strncasecmp((const char *)dnn, "\3ims", 4);
	uint8_t *const one = calls ? &s->calls : &s->session;
	if (calls) c->ims = (uint8_t)want;
	if ((*one && *one != sm[1]) || (calls && !carries_calls(c))) return refuse_session(c, sm, cause_no_such_net);	/* one of a kind */
	if (want != 1 && want != 3) return refuse_session(c, sm, cause_session_type);	/* IPv6 or Ethernet alone: only IPv4 here */
	uint8_t out[120], *at = put(out, (const uint8_t[]){NR_5GSM, sm[1], sm[2], NR_SESSION_ACCEPT, 0x11,
				    0, 9, 1, 0, 6, 0x31, 0x31, 1, 1, 255, 1 /* rule 1: new, default, any packet both ways, last, flow 1 */,
				    6, 1, 0, 100, 1, 0, 100 /* kbit/s each way */}, 23);
	if (want == 3) *at++ = 0x59, *at++ = cause_session_type;
	at = put(at, (const uint8_t[]){0x29, 5, 1}, 3);
	at = put(at, net->ue_ip, 4);
	at[-1] = (uint8_t)(at[-1] + c->who);
	at[-2] = (uint8_t)(at[-2] + calls);			/* another address: the third number is one higher */
	at = put(at, (const uint8_t[]){0x22, 1, 1, 0x79, 0, 6, 1, 0x20, 0x41, 1, 1, calls ? 5 : 9 /* flow 1: its 5QI */}, 12);
	at = put(at, (const uint8_t[]){0x7b, 0, calls ? 20 : 13, 0x80}, 4);
	if (calls) at = put(put(at, (const uint8_t[]){0, 0x0c, 4}, 3), c->call_server, 4);
	at = put(at, (const uint8_t[]){0, 0x0d, 4}, 3);
	at = put(put(at, net->ip, 4), (const uint8_t[]){0, 0x10, 2, (NR_SDU_BYTES - 32) >> 8, (NR_SDU_BYTES - 32) & 255}, 5);
	if (!dnn || dnn_size > 32) dnn = (const uint8_t *)net->apn, dnn_size = strlen(net->apn);
	*at++ = 0x25, *at++ = (uint8_t)dnn_size;
	at = put(at, dnn, dnn_size);
	*one = sm[1];
	return send_transport(c, 1, out, (size_t)(at - out), sm[1], 0, !c->link.rb[calls ? NR_DRB2 : NR_DRB].cfg.lcid);
}

/* Uplink NAS */

/* The card a 5G-S-TMSI (set, pointer, 4 bytes) of ours names, or count. */
static unsigned named(const struct nr_core *c, const uint8_t *name)
{
	uint8_t one[6];
	unsigned k = 0;
	while (k < c->count && (tmsi(c, k, one), memcmp(name, one, 6))) k++;
	return k;
}

/* Who is it? id: a 5GS mobile identity. Goes on with the challenge, or asks for the card's number, or refuses. */
static int identify(struct nr_core *c, const uint8_t *id, size_t n)
{
	if (!n) return -EBADMSG;
	char imsi[16] = "";
	unsigned who = c->count;
	const bool suci = nr_suci_imsi(id, n, imsi);
	if (n == 11 && (id[0] & 7) == 2 && !memcmp(id + 1, c->net->plmn, 3) && id[4] == c->net->mme[0]) who = named(c, id + 5);
	if (suci) for (who = 0; who < c->count && strcmp(imsi, c->subs[who].card.imsi) != 0; who++) {}
	wipe(imsi, sizeof(imsi));
	if (who < c->count) {
		c->who = (uint8_t)who;
		return challenge(c);
	}
	/* A stranger: "PLMN not allowed" keeps it away longest (24.501 5.3.20.2: 30 to 60 minutes, for good after 10 times at most) and spoils
	 * nothing for its own network. Only behind an unknown temporary number a card of ours can hide. */
	if ((id[0] & 7) != 2 || c->state == NR_CORE_IDENTITY) return c->strangers++, refuse(c, NR_REG_REJECT, cause_not_allowed);
	c->state = NR_CORE_IDENTITY;
	return answer(c, 0, (const uint8_t[]){NR_5GMM, 0, NR_IDENTITY_REQUEST, 1}, 4);
}

static int registration(struct nr_core *c, const uint8_t *p, size_t n)
{
	size_t len;
	if (n < 6 || n < 6 + ((size_t)p[4] << 8 | p[5])) return -EBADMSG;
	const size_t id = (size_t)p[4] << 8 | p[5];
	const uint8_t *caps = nr_ie(p + 6 + id, n - 6 - id, 0x2e, &len);
	if (!caps || len < 2 || len > sizeof(c->caps) || !(caps[1] & NR_IA2_BIT)) return refuse(c, NR_REG_REJECT, cause_security);	/* never without integrity */
	memcpy(c->caps, caps, c->caps_size = (uint8_t)len);
	c->ksi = p[3] >> 4 & 7;		/* the keys it has: another number for the new ones */
	return identify(c, p + 6, id);
}

/* A returning phone: the MAC of its Service Request proves the card (nas_in() has seen to it). */
static int first_nas(struct nr_core *c, uint8_t *msg, size_t size)
{
	uint8_t *p = msg;
	size_t n = size;
	if (size > head && msg[0] == NR_5GMM && msg[1] == 1) p += head, n -= head;	/* the MAC counts where we have the keys */
	if (n < 4 || p[0] != NR_5GMM) return nr_core_release(c), -EBADMSG;
	if (p[2] == NR_REG_REQUEST) return registration(c, p, n);
	if (p[2] == NR_SERVICE_REQUEST) {
		const unsigned who = p != msg && n >= 13 && (p[6] & 7) == 4 ? named(c, p + 7) : c->count;
		if (who < c->count) {
			c->who = (uint8_t)who;
			c->kgnb_count = s3_lte_nas_dl_count_estimate(sub(c)->nas.rx, msg[6]);
			if (sub(c)->registered && nr_nas_open(&sub(c)->nas, false, msg, size) > 0) {
				c->service = true;
				here(c);
				return rrc_security(c);
			}
		}
		return refuse(c, NR_SERVICE_REJECT, cause_unknown_ue);
	}
	nr_core_release(c);		/* a phone that leaves needs no answer without keys */
	return p[2] == NR_DEREG_REQUEST ? 0 : -ENOTSUP;
}

static int answer_text(struct nr_core *c, uint8_t kind, uint8_t ti, uint8_t ref, uint8_t cause)
{
	uint8_t cp[7];
	return send_transport(c, 2, cp, nr_text_answer(true, kind, ti, ref, cause, cp), 0, 0, false);
}

static bool same(const char *a, const char *b) { return a && b && *a && !strcmp(a + (a[0] == '+'), b + (b[0] == '+')); }

static struct nr_box *box(const struct nr_core *c, const char *number)
{
	for (unsigned i = 0; c->boxes && i < c->count; i++) if (same(c->boxes[i].number, number)) return c->subs[i].pages = 0, &c->boxes[i];
	return NULL;
}

/* A phone's text for one of our cards into its box, or to the cell itself. 0, or why not (24.011 8.2.5.4). */
static uint8_t post(struct nr_core *c, const struct nr_text *t)
{
	struct nr_box *const b = box(c, t->number);
	if (!b && !same(c->console, t->number)) return 1;		/* no such number */
	if (!b) return c->text_in ? c->text_in(c->context, c->who, t->number, t->text) : (void)0, 0;
	if (b->size) return 41;						/* one is there: later */
	b->size = (uint8_t)nr_text_forward(t, c->boxes[c->who].number, b->cp, sizeof(b->cp));
	return b->size ? 0 : 111;
}

static int transport(struct nr_core *c, const uint8_t *p, size_t n)
{
	const size_t size = n > 5 ? (size_t)p[4] << 8 | p[5] : n;
	if (n < 6 + size) return -EBADMSG;
	const uint8_t *const in = p + 6;
	if ((p[3] & 15) == 1) {
		size_t len = 0;
		const uint8_t *dnn = nr_ie(in + size, n - 6 - size, 0x25, &len);
		return session(c, in, size, dnn, len);
	}
	if ((p[3] & 15) != 2) return send_transport(c, p[3] & 15, in, size, 0, cause_no_transport, false);
	struct nr_text t;
	nr_text_read(false, in, size, &t);
	if (t.kind == NR_TEXT_NONE) return -ENOTSUP;
	if (t.kind == NR_TEXT_CP_ACK) return 0;
	const int rc = in[1] == 1 ? answer_text(c, NR_TEXT_CP_ACK, t.ti, 0, 0) : 0;
	if (t.kind == NR_TEXT_REPORT && c->texting) c->boxes[c->who].size = 0, c->texting = false;
	return rc || t.kind != NR_TEXT_MESSAGE ? rc : answer_text(c, NR_TEXT_REPORT, t.ti, t.ref, post(c, &t));
}

static int nas_in(struct nr_core *c, uint8_t *msg, size_t size)
{
	struct nr_sub *s = sub(c);
	if (size < 3 || msg[0] != NR_5GMM) return -EBADMSG;
	/* A phone with keys of an earlier sign-in that we do not have signs these with them; they count all the same (24.501 4.4.4.3). */
	if ((msg[1] & 15) == 1 && size >= head + 3 && (c->state <= NR_CORE_AUTH || (c->state == NR_CORE_NAS_SECURITY && msg[head + 2] == NR_SEC_REJECT))) msg += head, size -= head;
	if (c->state <= NR_CORE_AUTH) {
		uint8_t cause, diff = 0;
		if (msg[0] != NR_5GMM || msg[1] & 15) return -EPROTO;	/* no keys yet */
		if (c->state == NR_CORE_IDENTITY && msg[2] == NR_IDENTITY_RESPONSE && size > 5 && msg[4] <= size - 5) return identify(c, msg + 5, msg[4]);
		if (c->state != NR_CORE_AUTH) return -EPROTO;
		if (msg[2] == NR_AUTH_RESPONSE) {
			if (size < 21 || msg[3] != 0x2d || msg[4] != 16) return -EBADMSG;
			for (unsigned i = 0; i < 16; i++) diff |= msg[5 + i] ^ c->res_star[i];
			if (diff) return c->failures++, refuse(c, NR_AUTH_REJECT, 3);
			return nas_security(c);
		}
		if (msg[2] != NR_AUTH_FAILURE || size < 4) return -EPROTO;
		/* The rest of the message is LTE's: 07 5c cause, AUTS. */
		struct tower_av av;
		memcpy(av.rand, c->rand, 16);
		msg[1] = 0x07, msg[2] = 0x5c;
		const int again = tower_emm_auth_failure(&s->card, &av, msg + 1, size - 1, &cause);
		if (again < 0) return again;
		if (++c->failures >= max_failures || (!again && cause != 71)) return refuse(c, NR_AUTH_REJECT, cause);
		return challenge(c);				/* the count is right now, or another key set number */
	}
	if (!(msg[1] & 15)) {
		if (c->state != NR_CORE_NAS_SECURITY || msg[2] != NR_SEC_REJECT || size < 4) return -EACCES;
		c->cause = msg[3];
		s->nas.on = false;
		nr_core_release(c);
		return 0;
	}
	const uint32_t count = size > head ? s3_lte_nas_dl_count_estimate(s->nas.rx, msg[6]) : 0;
	if ((c->state == NR_CORE_NAS_SECURITY) != ((msg[1] & 15) == 4)) return -EPROTO;
	const int n = nr_nas_open(&s->nas, false, msg, size);
	if (n < 0) return n;
	const uint8_t *p = msg + head;
	if (p[0] != NR_5GMM) return -EPROTO;
	if (c->state == NR_CORE_NAS_SECURITY) {
		if (p[2] != NR_SEC_COMPLETE) return -EPROTO;
		c->kgnb_count = count;
		/* The whole Registration Request again, now with what it may not say in the clear. */
		size_t len, more;
		const uint8_t *all = nr_ie(p + 3, (size_t)n - 3, 0x71, &len);
		const size_t id = all && len > 6 ? 6 + ((size_t)all[4] << 8 | all[5]) : 0;
		const uint8_t *update = id && id < len ? nr_ie(all + id, len - id, 0x53, &more) : NULL;
		s->texts = update && more && *update & 1;
		return rrc_security(c);
	}
	switch (p[2]) {
	case NR_REG_COMPLETE:
		s->registered = true;
		c->state = NR_CORE_ACTIVE;
		return 0;
	case NR_UL_TRANSPORT: return transport(c, p, (size_t)n);
	case NR_DEREG_REQUEST: {
		s->registered = false;
		s->session = s->calls = 0;
		nr_core_release(c);
		if (n > 3 && !(p[3] & 8)) return answer(c, 2, (const uint8_t[]){NR_5GMM, 0, NR_DEREG_ACCEPT}, 3);
		c->let_go = c->off = true;	/* switched off: it only waits for this message's receipt */
		c->link.tx_used = c->link.repeats = 0;
		return 0;
	}
	case NR_REG_REQUEST: return registration_accept(c);	/* an update: all is as it was */
	default: return -ENOTSUP;
	}
}

/* Uplink RRC and packets */

/* n bytes onto a data bearer; if there is no room they are lost, like in any full router. */
static int send_packet(struct nr_core *c, unsigned rb, const uint8_t *packet, size_t n)
{
	size_t room = n;
	uint8_t *to = n ? nr_link_room(&c->link, rb, &room) : NULL;
	return to && room >= n ? memcpy(to, packet, n), nr_link_commit(&c->link, rb, (int)n) : 0;
}

#ifdef TOWER_HOST
static void put_sum(uint8_t *to, const uint8_t *p, size_t n, uint32_t s)
{
	to[0] = to[1] = 0;
	for (size_t i = 0; i < n; i++) s += i & 1 ? p[i] : (uint32_t)p[i] << 8;
	while (s >> 16) s = (s & 0xffff) + (s >> 16);
	to[0] = (uint8_t)(~s >> 8), to[1] = (uint8_t)~s;
}

/* In the call server's place while the PC has none: takes the phone's TCP connection and all it sends, and never says a word. The bearer keeps the
 * order, so each answer follows from the segment alone. The answer's size, in ip's place; 0: none. */
static size_t silent_server(const uint8_t server[4], uint8_t *ip, size_t size)
{
	uint8_t *const tcp = ip + 20, was[12];
	const size_t total = (size_t)(ip[2] << 8 | ip[3]);
	if (size < 40 || total > size || ip[9] != 6 || memcmp(ip + 16, server, 4) || (ip[6] & 0x3f) || ip[7]) return 0;
	const size_t before = 20U + (tcp[12] >> 4) * 4U;
	const unsigned syn = tcp[13] >> 1 & 1, fin = tcp[13] & 1;
	if (before < 40 || before > total || (tcp[13] & 4)) return 0;
	const uint32_t n = (uint32_t)(total - before) + syn + fin;
	const uint32_t next = ((uint32_t)tcp[4] << 24 | (uint32_t)tcp[5] << 16 | (uint32_t)tcp[6] << 8 | tcp[7]) + n;
	if (!n) return 0;					/* only an acknowledgement */
	memcpy(was, tcp, 12);
	memcpy(ip + 16, ip + 12, 4), memcpy(ip + 12, server, 4);
	memcpy(ip, (const uint8_t[]){0x45, 0, 0, 40, 0, 0, 0x40, 0, 64, 6}, 10);
	memcpy(tcp, was + 2, 2), memcpy(tcp + 2, was, 2);
	if (syn) memset(tcp + 4, 0, 4);				/* our first number is 0, the next ones are what the phone waits for */
	else memcpy(tcp + 4, was + 8, 4);
	memcpy(tcp + 8, (const uint8_t[]){(uint8_t)(next >> 24), (uint8_t)(next >> 16), (uint8_t)(next >> 8), (uint8_t)next, 0x50, (uint8_t)(0x10 | syn << 1 | fin), 1072 >> 8, 1072 & 255, 0, 0, 0, 0}, 12);
	put_sum(ip + 10, ip, 20, 0);
	put_sum(tcp + 16, ip + 12, 28, 6 + 20);
	return 40;
}
#endif

static int packet(struct nr_core *c, unsigned rb, uint8_t *ip, size_t size)
{
	const uint8_t *const first = c->net->ue_ip;
	if (c->state >= NR_CORE_CLOSING) return 0;		/* let go: no answer any more */
#ifdef TOWER_HOST
	if (rb == NR_DRB2) {	/* the session "ims": all from its address to the PC, whether its program runs or a log is all there is */
		const uint8_t own[4] = {first[0], first[1], (uint8_t)(first[2] + 1), (uint8_t)(first[3] + c->who)};
		if (size < 20 || ip[0] != 0x45 || memcmp(ip + 12, own, 4)) return 0;
		tower_host_up(ip, size);
		return tower_host_on() || !c->call_server ? 0 : send_packet(c, rb, ip, silent_server(c->call_server, ip, size));
	}
#endif
	const bool call = size && ip[0] >> 4 == 0xa;		/* nr_call.h: the other phone's number, no IP */
	const unsigned card = call ? (ip[0] - first[3]) & 15U : size < 20 ? c->count : (unsigned)(ip[19] - first[3]);
	if (call) ip[0] = (uint8_t)(0xa0 | ((first[3] + c->who) & 15));
	if (c->relay && card < c->count && card != c->who && (call || !memcmp(ip + 16, first, 3))) {	/* to another phone of ours */
		struct nr_core *const other = there(c, card);
		if (other) return nr_link_waiting(&other->link) > max_waiting ? 0 : send_packet(other, NR_DRB, ip, size);
		if (!c->subs[card].wanted) c->subs[card].wanted = true, c->subs[card].pages = 0;	/* asleep: this packet is lost, the next ones find it */
		return 0;
	}
	const size_t n = call ? 0 : tower_answer_ip(c->net, c->who, ip, size, NR_SDU_BYTES - 8);
	const bool refusal = n && ip[9] == 1 && ip[20] == 3;
	return refusal && nr_link_waiting(&c->link) > max_waiting ? 0 : send_packet(c, rb, ip, n);
}

static int deliver(void *context, unsigned rb, uint8_t *sdu, size_t size)
{
	struct nr_core *c = context;
	struct nr_rrc r;
	if (rb >= NR_DRB) return packet(c, rb, sdu, size);
	const int rc = nr_rrc_read(NR_UL_DCCH, sdu, size, &r);
	if (rc) return rc;
	switch (r.kind) {
	case NR_RRC_SETUP_COMPLETE:
		if (c->state != NR_CORE_SETUP || r.nas_count != 1) return -EPROTO;
		return first_nas(c, nr_rrc_nas(sdu, &r, 0), r.nas[0].size);
	case NR_RRC_UL_INFORMATION:
		if (r.nas_count != 1 || c->state < NR_CORE_IDENTITY || c->state == NR_CORE_RRC_SECURITY || c->state > NR_CORE_ACTIVE) return -EPROTO;
		return nas_in(c, nr_rrc_nas(sdu, &r, 0), r.nas[0].size);
	case NR_RRC_SECURITY_COMPLETE:
		if (c->state != NR_CORE_RRC_SECURITY || r.transaction != c->transaction) return -EPROTO;
		c->link.cipher_tx = c->link.cipher_rx = true;
		if (!c->service) return registration_accept(c);
		c->state = NR_CORE_ACTIVE;
		const unsigned some = sub(c)->session | sub(c)->calls, bit = (1U << sub(c)->session | 1U << sub(c)->calls) & ~1U;	/* these sessions are there */
		uint8_t nas[head + 8] = {[head] = NR_5GMM, 0, NR_SERVICE_ACCEPT, 0x50, 2, (uint8_t)bit, (uint8_t)(bit >> 8)};
		return some ? send_bearers(c, nas, 7) : send_nas(c, 2, nas, 3);
	case NR_RRC_RECONFIGURATION_COMPLETE:
		if (!c->link.rb[NR_SRB2].cfg.lcid) return -EPROTO;
		c->set_up = true;
		return 0;
	default: return -ENOTSUP;
	}
}

/* The owner's calls */

int nr_net_init(struct tower_net *net, int mcc, int mnc)
{
	*net = (struct tower_net){.ue_ip = {10, 45, 0, 2}, .ip = {10, 45, 0, 1}, .tac = {0, 1}, .mme = {1, 0, 0x41}, .tmsi = {0xc0, 0, 0, 1},
				  .cipher = true, .apn = "\3lab", .host = "\5tower\3lab"};
	return mcc == 1 || mcc == 999 ? s3_lte_serving_network((unsigned)mcc, (unsigned)mnc, 2, net->plmn) : -EACCES;
}

void nr_core_init(struct nr_core *c, const struct tower_net *net, struct nr_sub *subs, unsigned count)
{
	wipe(&c->state, sizeof(*c) - offsetof(struct nr_core, state));
	c->net = net;
	c->subs = subs;
	c->count = (uint8_t)count;
}

/* Whether connection k is the place for a new phone: 0: its place of a moment ago, it did not hear Msg4; 1: a free one, or that of a phone that
 * asked and never came; 2: all are taken: that of the card it names, whose radio link broke. */
static bool fits(const struct nr_core *k, unsigned way, const struct nr_mac_in *in, const struct nr_rrc *r, uint32_t now)
{
	const bool early = k->state == NR_CORE_MSG4 || k->state == NR_CORE_SETUP;
	return way == 0 ? early && !memcmp(k->request, in->ccch, 6) : way == 1 ? !nr_core_live(k) || (early && now - k->since > 2000) :
	       r->by_tmsi && k->state >= NR_CORE_AUTH && r->identity == (number(k, k->who) & 0x7fffffffffULL);
}

int nr_core_access(struct nr_core *cores, unsigned n, const uint8_t *mac, size_t size, uint16_t tc_rnti, uint32_t now, struct nr_core **which)
{
	struct nr_mac_in in;
	struct nr_rrc r;
	const uint8_t *p = cores->net->plmn;
	const int rc = nr_mac_read(false, mac, size, &in);
	if (rc) return rc;
	for (struct nr_core *k = cores; k < cores + n; k++) if (nr_core_live(k) && k->crnti == in.crnti) return *which = k, k->more = true, k->heard = now, NR_MSG3_CRNTI;
	if (!in.ccch || in.ccch_size != 6 || nr_rrc_read(NR_UL_CCCH, in.ccch, 6, &r)) return 0;
	/* Only our own test network codes, whatever the owner's settings say. */
	if (!((p[0] == 0x00 && (p[1] & 15) == 1) || (p[0] == 0x99 && (p[1] & 15) == 9))) return -EACCES;
	for (unsigned i = 0; i < 3 * n; i++) {
		struct nr_core *const c = *which = &cores[i % n];
		if (!fits(c, i / n, &in, &r, now)) continue;
		nr_link_reset(&c->link, true);
		c->link.deliver = deliver;
		c->link.context = c;
		memcpy(c->request, in.ccch, 6);
		c->crnti = tc_rnti;
		c->state = NR_CORE_MSG4;
		c->cause = c->failures = c->transaction = c->empty = c->ims = 0;
		c->set_up = c->srb2 = c->more = c->service = c->let_go = c->off = c->texting = false;
		c->heard = c->since = now;
		return NR_MSG3_REQUEST;
	}
	return 0;
}

int nr_core_msg4(struct nr_core *c, uint8_t *mac, size_t size)
{
	struct nr_rrc r;
	uint8_t *const rrc = c->link.work;	/* idle before the first message */
	const int n = nr_rrc_setup(c->transaction, c->group, c->shift, rrc, 255);
	const size_t all = 7 + 2 + (size_t)n;
	if (!mac) return (int)all;
	if (c->state != NR_CORE_MSG4) return -EPROTO;
	if (size < all) return -ENOSPC;
	(void)nr_rrc_read(NR_DL_CCCH, rrc, (size_t)n, &r);
	nr_link_bearer(&c->link, NR_SRB1, &r.srb[0]);
	mac[0] = 62;				/* contention resolution: the phone's own message */
	memcpy(mac + 1, c->request, 6);
	mac[7] = 0, mac[8] = (uint8_t)n;
	memcpy(mac + 9, rrc, (size_t)n);
	memset(mac + all, 0, size - all);
	if (size > all) mac[all] = 63;
	c->state = NR_CORE_SETUP;
	return (int)size;
}

int nr_core_ul(struct nr_core *c, const uint8_t *mac, size_t size, uint32_t now, const uint8_t fresh[16])
{
	struct nr_mac_in in;
	if (c->state < NR_CORE_SETUP || c->state == NR_CORE_OVER) return -ENOTCONN;
	memcpy(c->fresh, fresh, 16);
	const int rc = nr_link_rx(&c->link, mac, size, now, &in);
	if (in.data) c->heard = now;
	if (in.data && c->off) c->since = now;
	c->empty = in.data ? 0 : (uint8_t)(c->empty + (c->empty < max_empty));
	c->more = in.report > 0;
	return rc;
}

int nr_core_dl(struct nr_core *c, uint8_t *mac, size_t size, uint32_t now)
{
	if (c->state < NR_CORE_SETUP || c->state == NR_CORE_OVER) return 0;
	if (c->state == NR_CORE_CLOSING && !c->let_go) {
		size_t room = 16;
		uint8_t *to = nr_link_room(&c->link, NR_SRB1, &room);
		if (to && nr_link_commit(&c->link, NR_SRB1, nr_rrc_simple(NR_RRC_RELEASE, next(c), to, room)) == 0) c->let_go = true, c->since = now;
	}
	if (!nr_link_tx(&c->link, mac, size, now)) return 0;
	c->empty = 0;
	return (int)size;
}

size_t nr_core_waiting(const struct nr_core *c) { return nr_link_waiting(&c->link) + (c->state == NR_CORE_CLOSING && !c->let_go ? 9 : 0); }

bool nr_core_grant(const struct nr_core *c)
{
	if (c->state < NR_CORE_SETUP || c->state == NR_CORE_OVER) return false;
	bool polled = false;
	for (unsigned rb = 0; rb < NR_BEARERS; rb++) polled |= c->link.rb[rb].polled;
	return c->more || polled || (c->state < NR_CORE_ACTIVE && c->empty < max_empty);
}

#ifdef TOWER_HOST	/* internet through the PC (tower_host.h): its next packet for this phone, when little else waits */
static void from_host(struct nr_core *c)
{
	for (unsigned rb = NR_DRB; rb <= NR_DRB2; rb++) {
		const uint8_t *first = c->net->ue_ip, ue[4] = {first[0], first[1], (uint8_t)(first[2] + (rb == NR_DRB2)), (uint8_t)(first[3] + c->who)};
		size_t room = TOWER_HOST_MTU;
		uint8_t *const to = c->state == NR_CORE_ACTIVE && nr_link_waiting(&c->link) <= ask_ahead ? nr_link_room(&c->link, rb, &room) : NULL;
		const size_t n = to && room >= TOWER_HOST_MTU ? tower_host_down(ue, to, room) : 0;
		if (n) (void)nr_link_commit(&c->link, rb, (int)n);
	}
}
#endif

void nr_core_tick(struct nr_core *c, uint32_t now)
{
#ifdef TOWER_HOST
	_Static_assert(NR_SDU_BYTES >= TOWER_HOST_MTU + 32 && NR_RX_BYTES >= NR_SDU_BYTES + 544 && NR_TX_BYTES >= NR_SDU_BYTES + 544, "too small for the internet's packets");
	from_host(c);
#endif
	if (!nr_core_live(c)) return;
	/* The end: the phone has the release. One that is off or was silent before gets what there is to send once: every repeat keeps the cell from hearing others. */
	const bool once = c->off || now - c->heard > NR_CORE_IDLE_MS;
	if (c->let_go && ((once ? !nr_link_waiting(&c->link) : !c->link.tx_used) || now - c->since > 1000)) {
		c->state = NR_CORE_OVER;
		return;
	}
	nr_link_tick(&c->link, now);
	if (c->link.failed) c->state = NR_CORE_OVER;
	else if (c->state < NR_CORE_ACTIVE && now - c->since > NR_CORE_SIGN_IN_MS) c->state = c->state == NR_CORE_MSG4 ? NR_CORE_OVER : NR_CORE_CLOSING;
	else if (c->state == NR_CORE_ACTIVE && now - c->heard > NR_CORE_IDLE_MS) nr_core_release(c);
	else if (c->state == NR_CORE_ACTIVE && c->boxes && c->boxes[c->who].size && sub(c)->texts && !c->texting) {
		struct nr_box *b = &c->boxes[c->who];
		b->cp[4] = ++sub(c)->text_ref;
		c->texting = send_transport(c, 2, b->cp, b->size, 0, 0, false) == 0;
	}
}

int nr_core_text(struct nr_core *c, const char *to, const char *from, const char *text)
{
	struct nr_box *const b = box(c, to);
	if (!b) return -ENOENT;
	if (b->size) return -EBUSY;
	b->size = (uint8_t)nr_text_write(true, 0, 0, "0", from, text, b->cp, sizeof(b->cp));
	return b->size ? 0 : -EINVAL;
}

int nr_core_page(struct nr_core *c, uint32_t frame, uint8_t out[8])
{
	for (unsigned i = 0; i < c->count; i++) {
		struct nr_sub *s = &c->subs[i];
		if (!s->registered || s->pages >= NR_CORE_PAGES || there(c, i) || !(s->wanted || (c->boxes && c->boxes[i].size && s->texts))) continue;
		const uint64_t id = number(c, i);
		if ((id - frame) & 127) continue;		/* 38.304 7.1 */
		if (++s->pages == NR_CORE_PAGES) s->wanted = false;
		return nr_rrc_paging(id, out, 8);
	}
	return 0;
}
