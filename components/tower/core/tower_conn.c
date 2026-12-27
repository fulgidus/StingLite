/* SPDX-License-Identifier: AGPL-3.0-or-later */
#include "tower_conn.h"
#include "tower_dl.h"

#include <errno.h>
#include <string.h>

enum { conn_idle, conn_setup, conn_auth, conn_link, conn_over };	/* setup: a piece of the SetupComplete is here */
enum { nas_header = 6 };	/* A protected NAS message: security header type + MAC (4) + sequence number, then the inner */

/* SRB1's receiver is the link's from the start: tower_attach goes on with it. */
static struct s3_lte_rlc_am_rx *srb1(const struct tower_conn *c) { return &c->link->rb[0].rx; }

void tower_conn_start(struct tower_conn *c)
{
	c->phase = conn_idle;
	c->k = c->failed = c->who = c->polls = c->probes = c->last_cause = 0;
	c->request = c->more = false;
	wipe(&c->av, sizeof(c->av));
	wipe(c->req, sizeof(c->req));
	tower_attach_init(c->link, c->net, 0, 0, 0, 0);
}

bool tower_conn_live(const struct tower_conn *c) { return c->phase != conn_idle && c->phase != conn_over; }

/* The plain message inside an integrity protected one (0x17), which a UE that kept its security context sends even
 * before the exchange is secured (TS 24.301 4.4.5). The MAC is not checked here: the RES proves the SIM. */
static const uint8_t *inner(const uint8_t *nas, size_t *n)
{
	if (nas[0] != 0x17 || *n <= nas_header) return nas;
	*n -= nas_header;
	return nas + nas_header;
}

/* Of a message that ends the connection only this stays: headers, type, size. */
static void note(struct tower_conn *c, const uint8_t *nas, size_t n)
{
	c->bad_hdr = nas[0];
	c->bad_len = (uint8_t)n;
	const uint8_t *m = inner(nas, &n);
	c->bad_m0 = m[0];
	c->bad_m1 = n > 1 ? m[1] : 0;
}

const char *tower_conn_refusal(const struct tower_conn *c)
{
	const uint8_t cause = c->link->cause;
	switch (c->bad_m0 == 0x07 ? c->bad_m1 : c->bad_m0 >> 4 == 12 ? 0x4c : 0) {
	case 0x41: return cause == 11 ? "Attach Request, its IMSI is not configured: reject 11" :
			  cause ? "Attach Request, no key fits or no readable identity: reject 9" :
				  "Attach Request, too many challenges: release";
	case 0x45: return "Detach Request, the UE leaves: release";
	case 0x48: return "Tracking Area Update, no context: reject 9, the UE attaches next";
	case 0x4c: return "Service Request, no context: reject 9, the UE attaches next";
	default: return "unknown message: release";
	}
}

/* A fresh vector for subs[who]: its Authentication Request is owed. */
static bool challenge(struct tower_conn *c, int who, uint8_t ksi, const uint8_t rand16[16])
{
	if (who < 0 || tower_hss_vector(&c->subs[who], ksi, rand16, c->net->plmn, &c->av)) return false;
	c->who = (uint8_t)who;
	c->request = true;
	c->phase = conn_auth;
	return true;
}

/* The link is at SRB1's counts after k challenges. The next subscriber to challenge, as the first or second request;
 * else the link has the refusal, or only the release. */
static enum tower_conn_event choose(struct tower_conn *c, const uint8_t rand16[16])
{
	uint8_t ksi = 0;
	const int who = tower_attach_initial(c->link, c->subs, c->count, c->failed, c->req, c->req_size, &ksi);
	if (c->k < 2 && challenge(c, who, ksi, rand16)) return TOWER_CONN_CHALLENGE;
	if (who >= 0) tower_attach_release(c->link);
	note(c, c->req, c->req_size);
	wipe(c->req, sizeof(c->req));
	c->phase = conn_link;
	return TOWER_CONN_REFUSED;
}

/* One SRB1 message before security (PDCP: SN, the RRC message, four MAC-I octets): its NAS message, the Attach
 * Request into its place. */
struct heard {
	struct tower_conn *c;
	uint8_t nas[40];
	int n;
};

static void deliver(void *context, const uint8_t *pdcp, size_t size)
{
	struct heard *h = context;
	if (size < 6 || h->n > 0) return;
	h->n = h->c->phase < conn_auth ? tower_rrc_setup_complete_nas(pdcp + 1, size - 5, h->c->req, sizeof(h->c->req)) :
					 tower_rrc_ul_information_nas(pdcp + 1, size - 5, h->nas, sizeof(h->nas));
}

int tower_conn_msg3(const uint8_t *mac, size_t size, uint16_t rnti)
{
	const uint8_t *p;
	size_t n;
	if (size >= 7 && mac[0] == 0) return (mac[1] & 0xc0U) == 0x40U ? TOWER_MSG3_REQUEST : 0;
	return tower_mac_ul_sdu(mac, size, 27, &p, &n) == 0 && n == 2 && (p[0] << 8 | p[1]) == rnti ? TOWER_MSG3_CRNTI : 0;
}

enum tower_conn_event tower_conn_ul(struct tower_conn *c, uint32_t frame, const uint8_t *mac, size_t size,
				    const uint8_t rand16[16])
{
	struct s3_lte_rlc_am_rx *rx = srb1(c);
	struct heard h = {.c = c};
	const uint8_t *nas = h.nas, *pdu;
	size_t n;
	uint8_t cause = 0;
	const unsigned wants = tower_mac_ul_wants(mac, size);
	c->more = wants & TOWER_UL_MORE;
	if (c->phase == conn_over || !(wants & TOWER_UL_DATA)) return TOWER_CONN_NONE;	/* Padding is no activity */
	if (!c->probes) c->ul_frame = frame;	/* Nor is the answer to a probe */
	c->heard = frame;
	c->polls = c->probes = 0;
	if (c->phase == conn_link) {
		const uint8_t before = c->link->state;
		c->ul_rc = (int16_t)tower_attach_ul(c->link, mac, size);
		return before != TOWER_ATTACH_ACTIVE && c->link->state == TOWER_ATTACH_ACTIVE ? TOWER_CONN_ATTACHED :
											       TOWER_CONN_NONE;
	}
	/* The message that is due, whole or its last piece (a long SetupComplete comes in two or three AMD PDUs). An
	 * old one again with a poll: our STATUS for it was lost, the receiver asks for it again. */
	const bool first = c->phase < conn_auth;
	if (tower_mac_ul_sdu(mac, size, 1, &pdu, &n) || s3_lte_rlc_am_rx_pdu(rx, pdu, n, deliver, &h) < 0) return TOWER_CONN_NONE;
	if (first) c->phase = conn_setup;
	if (h.n < 2 || (!first && c->request)) return TOWER_CONN_NONE;
	n = (size_t)h.n;
	tower_attach_init(c->link, c->net, rx->vr_r, c->k, 1U + c->k, c->k);	/* Wipes the receiver, too */
	rx->status_needed = true;		/* The UE polls with every message */
	if (first) {
		c->req_size = (uint8_t)n;
		c->dl_frame = frame;
		return choose(c, rand16);
	}
	size_t mlen = n;
	const uint8_t *m = inner(nas, &mlen);
	if (m[0] == 0x07 && m[1] == 0x5c) {	/* Authentication Failure */
		/* Synch failure: the SQN is right now, the same subscriber once more, as the second request or as the
		 * third after a MAC failure. Any other failure: the next subscriber. */
		const int rv = tower_emm_auth_failure(&c->subs[c->who], &c->av, m, mlen, &cause);
		c->last_cause = cause;		/* so a following refusal can say which failure led to it */
		if (rv == 1 && c->k < 2U + c->failed && challenge(c, c->who, c->av.ksi, rand16)) return TOWER_CONN_RESYNC;
		c->failed++;
		return choose(c, rand16);
	}
	enum tower_conn_event ev = TOWER_CONN_NONE;
	int rc = -EPROTO;			/* Anything but the right RES: only the release */
	if (m[0] == 0x07 && m[1] == 0x53) {
		ev = tower_emm_verify_auth_response(&c->av, m, mlen) == 1 ? TOWER_CONN_RES_OK : TOWER_CONN_RES_BAD;
		c->link->who = c->who;
		if (ev == TOWER_CONN_RES_OK) rc = tower_attach_begin(c->link, c->req, c->req_size, &c->av);
	} else {
		ev = TOWER_CONN_BADMSG;		/* Not an Authentication Response or Failure: the caller logs the bytes */
		note(c, nas, n);
	}
	if (rc == -ENOTSUP) tower_attach_reject(c->link, 15);
	else if (rc) tower_attach_release(c->link);
	c->phase = conn_link;
	wipe(&c->av, sizeof(c->av));
	wipe(c->req, sizeof(c->req));
	return ev;
}

int tower_conn_dl(struct tower_conn *c, uint32_t frame, uint8_t *mac)
{
	struct s3_lte_rlc_am_rx *rx = srb1(c);
	uint8_t nas[40], rrc[64], pdcp[80], amd[90];
	const bool data = c->link->state == TOWER_ATTACH_ACTIVE && c->link->tx.size;	/* a packet waits for its ACK */
	const bool due = (int32_t)(frame - c->dl_frame) >= (data ? TOWER_CONN_POLL_DATA : TOWER_CONN_POLL);
	int n = 0, rlc = 0;			/* The MAC PDU's size, or an RLC PDU in amd for it */
	if (!tower_conn_live(c)) return 0;
	if (c->phase == conn_link) {
		const bool up = c->link->state == TOWER_ATTACH_ACTIVE;
		const bool late = (int32_t)(frame - c->heard) >= TOWER_CONN_PROBE;
		const uint16_t oldest = c->link->tx.size ? c->link->tx.first : 0xffff;
		if (oldest != c->oldest || oldest == 0xffff || (int32_t)(frame - c->heard) > 2 * TOWER_CONN_SPREAD * TOWER_CONN_POLL)
			c->moved = frame;
		c->oldest = oldest;
		/* An attach that does not go on, a UE that is silent for long or does not answer: the release. */
		if ((int32_t)(frame - c->ul_frame) >= (up ? TOWER_CONN_IDLE : TOWER_CONN_PROBE) ||
		    (int32_t)(frame - c->moved) >= TOWER_CONN_STUCK ||
		    (late && due && c->probes == TOWER_CONN_POLLS)) tower_attach_release(c->link);
		n = tower_attach_dl(c->link, mac, up ? TOWER_CONN_BIG : TOWER_CONN_TBS);
		/* Nothing new: a PDU that waits for its ACK goes again, with a limit. With none a released link is over,
		 * and an attached UE that is silent gets a probe: SRB1's last PDU number again with a poll, which a UE
		 * that is there drops and answers with its STATUS (TS 36.322 5.2.3). */
		if (n == 0 && due && c->link->tx.size) {
			/* Before ATTACH a few quick tries then give up; attached, hold through a multi-second fade
			 * (the UE's random access returns in it, resetting heard) and spread the resends out. */
			const bool give_up = up ? (int32_t)(frame - c->heard) >= TOWER_CONN_HOLD : c->polls >= TOWER_CONN_POLLS;
			const bool send = !up || c->polls < TOWER_CONN_SPREAD || c->polls % TOWER_CONN_SPREAD == 0;
			c->polls++;
			if (give_up) n = -ETIMEDOUT;
			else if (send && tower_attach_retry(c->link)) n = tower_attach_dl(c->link, mac, up ? TOWER_CONN_BIG : TOWER_CONN_TBS);
			else c->dl_frame = frame;	/* A poll time left out: the next one counts from here */
		} else if (n == 0 && due && c->link->state == TOWER_ATTACH_RELEASED) {
			n = -ECONNRESET;
		} else if (n == 0 && due && up && late) {
			c->probes++;
			rlc = tower_rlc_amd((c->link->rb[0].tx_sn - 1U) & 1023U, true, (const uint8_t *)"", 1, amd, sizeof(amd));
		}
	} else if (rx->status_needed) {
		rx->status_needed = false;
		rlc = s3_lte_rlc_am_status(rx, amd, sizeof(amd));
	} else if (c->phase == conn_setup) {
		/* The rest of the SetupComplete does not come */
		if ((int32_t)(frame - c->ul_frame) >= TOWER_CONN_POLL * TOWER_CONN_POLLS) n = -ETIMEDOUT;
	} else if (c->request || due) {
		/* The Authentication Request; with no answer the same PDU again (RLC SN, PDCP COUNT) as a new block: to
		 * the UE's NAS that is still one request. */
		rlc = !c->request && c->polls++ >= TOWER_CONN_POLLS ? -ETIMEDOUT : tower_emm_auth_request(&c->av, nas, sizeof(nas));
		c->k += c->request;
		c->request = false;
		rlc = rlc < 0 ? rlc : tower_rrc_dl_information_transfer(0, nas, (size_t)rlc, rrc, sizeof(rrc));
		rlc = rlc < 0 ? rlc : tower_pdcp_srb1_dl((uint8_t)(c->k - 1U), rrc, (size_t)rlc, pdcp, sizeof(pdcp));
		rlc = rlc < 0 ? rlc : tower_rlc_amd(c->k - 1U, true, pdcp, (size_t)rlc, amd, sizeof(amd));
	}
	if (rlc) n = rlc < 0 ? rlc : tower_mac_dl_srb1(amd, (size_t)rlc, TOWER_CONN_TBS, mac);
	if (n > 0 && tower_conn_polls(mac)) c->dl_frame = frame;	/* t-PollRetransmit: a STATUS in between leaves it alone */
	if (n < 0) c->phase = conn_over;
	return n > 0 ? n : 0;
}
