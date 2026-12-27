/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Host test of the SRB1 uplink's RLC repair (20 MHz): the login's six replies go out on small grants through
 * the calls lte_ue_20.c makes (s3_lte_srb1_queue_carry, s3_lte_srb1_acked, s3_lte_srb1_tick, prepare/transmitted)
 * to an eNB that is the RLC AM receiver of s3_lte_dl.c. Each AMD PDU is lost in turn (the PHICH said ACK, the eNB
 * never had it), then two in a row, the eNB's STATUS lost too, and a STATUS one reply late; the login must end
 * without the MME's repeat. Then the repeated Authentication Request: the same RAND gets the stored RES (TS 24.301 5.4.2.4). */
#include <errno.h>
#include <stdio.h>
#include <string.h>

#include "s3_lte_attach.h"
#include "s3_lte_dl.h"
#include "s3_lte_nas.h"
#include "s3_lte_up.h"
#include "tower_core.h"

#define MIN(a, b) ((a) < (b) ? (a) : (b))

enum { replies = 6, t_poll = 45, mme_repeat_ms = 6000, end_ms = 20000 };
/* PDCP sizes of the AuthResp, NAS SMC Complete, RRC SMC Complete, UECap, ReconfCompl and Attach Complete */
static const uint8_t sizes[replies] = {16, 27, 6, 20, 6, 22};
static uint8_t body[replies][40];
static int failures;

static struct {
	struct s3_lte_srb1_tx tx;
	struct s3_lte_rlc_retx rec;
	uint8_t store[2][40];
	unsigned blocks;
} ue;
static struct s3_lte_rlc_am_rx enb;
static unsigned got;			/* replies the eNB has, in order */
static unsigned pdus;			/* new AMD PDUs of the last login */

static void check(bool ok, const char *what)
{
	printf("  %-78s %s\n", what, ok ? "ok" : "FAIL");
	failures += !ok;
}

static void deliver(void *context, const uint8_t *sdu, size_t size)
{
	(void)context;
	if (got < replies && size == sizes[got] && !memcmp(sdu, body[got], size)) got++;
}

/* The eNB's MAC: the SRB1 SDU of an UL MAC PDU (short BSR and padding around it), or NULL. */
static const uint8_t *ul_srb1(const uint8_t *mac, size_t size, size_t *n)
{
	size_t at = 0, len[4], k = 0;
	uint8_t lcid[4], head;
	do {
		head = mac[at++];
		lcid[k] = head & 31U;
		len[k] = lcid[k] == 29 ? 1 : lcid[k] == 31 ? 0 : SIZE_MAX;
		if (len[k] == SIZE_MAX && (head & 0x20U)) len[k] = mac[at++];
		k++;
	} while ((head & 0x20U) && k < 4);
	for (size_t i = 0; i < k; i++) {
		const size_t l = len[i] == SIZE_MAX ? size - at : len[i];
		if (lcid[i] == 1) return *n = l, mac + at;
		at += l;
	}
	return NULL;
}

/* One login. drop: bit i loses the i-th new AMD PDU; status_drop: bit j loses the j-th STATUS; late: the STATUS
 * comes this many ms after the poll. Returns the ms when the eNB had all replies, 0 never; *repeats: the MME's. */
static unsigned login(unsigned grant, uint64_t drop, unsigned status_drop, unsigned late, unsigned *repeats)
{
	static uint8_t setup[20];
	memset(&ue, 0, sizeof(ue));
	ue.rec = (struct s3_lte_rlc_retx){.first_sn = 1};	/* the SetupComplete's PDUs too */
	ue.tx = (struct s3_lte_srb1_tx){.pdcp = setup, .length = sizeof(setup), .next_sequence = 1, .report_buffer = true,
					.retx = &ue.rec};
	enb = (struct s3_lte_rlc_am_rx){.vr_r = 1};
	got = pdus = *repeats = 0;
	unsigned asked = 0, answered = 0, asked_at = 0, status_at = 0, statuses = 0;
	for (unsigned t = 1; t < end_ms; t++) {
		/* The MME: the next request 20 ms after the eNB has a reply (the Attach Complete follows the ReconfCompl
		 * at once, its PDUs behind any lost one of it); the same one again after 6 s. */
		const bool follow = asked == replies - 1 && answered == asked;
		if (asked < replies && (asked == got || follow) && (asked == 0 || t >= asked_at)) asked++, asked_at = t + 20;
		if (asked && got < asked && t >= asked_at + mme_repeat_ms) answered = asked - 1, asked_at = t, ++*repeats;
		/* lte_ue_20.c answer(): a request in and the transmitter free */
		if (answered < asked && t >= asked_at && ue.tx.submitted == ue.tx.length) {
			const uint8_t *r = body[answered];
			(void)s3_lte_srb1_queue_carry(&ue.tx, &ue.rec, (uint8_t *const[]){ue.store[0], ue.store[1]}, r,
						      sizes[answered], true);
			answered++;
		}
		(void)s3_lte_srb1_tick(&ue.tx, t, t_poll);
		/* The eNB's STATUS on our poll */
		if (status_at && t >= status_at) {
			uint8_t st[16];
			const int n = s3_lte_rlc_am_status(&enb, st, sizeof(st));
			status_at = 0;
			struct s3_lte_rlc_status status;
			if (n > 0 && !(status_drop >> statuses++ & 1U) && !s3_lte_rlc_status_parse(st, (size_t)n, &status)) {
				(void)s3_lte_srb1_acked(&ue.tx, &status, t);
			}
		}
		/* A grant every 2 ms while anything is owed; the PHICH says ACK */
		const bool owed = ue.tx.submitted < ue.tx.length || (ue.tx.retx && ue.tx.retx->armed && ue.tx.retx->queued);
		if (!owed || t % 2U) continue;
		struct s3_lte_srb1_tb block;
		uint8_t mac[64];
		const unsigned process = ue.blocks % 8U, ndi = ue.blocks / 8U & 1U;
		if (s3_lte_srb1_prepare(&ue.tx, process, ndi, 0, mac, grant, &block) < 0) continue;
		s3_lte_srb1_transmitted(&ue.tx, process, &block);
		s3_lte_srb1_feedback(&ue.tx, process, 1);
		ue.blocks++;
		size_t n;
		const uint8_t *rlc = ul_srb1(mac, grant, &n);
		if (!rlc || block.control || (!block.resend && (drop >> pdus++ & 1U))) continue;
		(void)s3_lte_rlc_am_rx_pdu(&enb, rlc, n, deliver, NULL);
		if (enb.status_needed && !status_at) enb.status_needed = false, status_at = t + late;
		if (got == replies) return t;
	}
	return 0;
}

static void losses(void)
{
	static const uint8_t grants[] = {7, 11, 18};
	unsigned repeats;
	for (unsigned g = 0; g < sizeof(grants); g++) {
		const unsigned grant = grants[g];
		const unsigned clean = login(grant, 0, 0, 10, &repeats);
		const unsigned n = pdus;
		unsigned worst = 0, ok = 0, rep = 0;
		for (unsigned i = 0; i < n; i++) {
			const unsigned t = login(grant, 1ULL << i, 0, 10, &repeats);
			ok += t != 0 && repeats == 0;
			rep += repeats;
			if (t > worst) worst = t;
		}
		char line[120];
		snprintf(line, sizeof(line), "grant %2u B: each of %u AMD PDUs lost: %u logins whole, slowest %u ms",
			 grant, n, ok, worst);
		check(clean && n > 10 && ok == n && rep == 0 && worst < 2000, line);
		unsigned two = 0, late_ok = 0, lost_status = 0;
		for (unsigned i = 0; i + 1 < n; i++) {
			two += login(grant, 3ULL << i, 0, 10, &repeats) != 0 && !repeats;
			late_ok += login(grant, 1ULL << i, 0, 60, &repeats) != 0 && !repeats;
			lost_status += login(grant, 1ULL << i, 1, 10, &repeats) != 0 && !repeats;
		}
		snprintf(line, sizeof(line), "grant %2u B: two in a row %u/%u, STATUS 60 ms late %u/%u, first STATUS lost %u/%u",
			 grant, two, n - 1, late_ok, n - 1, lost_status, n - 1);
		check(two == n - 1 && late_ok == n - 1 && lost_status == n - 1, line);
	}
}

static void same_rand(void)
{
	struct tower_sub sub = {.amf = {0x80, 0}, .sqn = 32, .imsi = "001010000000001"};
	struct s3_softsim_profile sim = {.imsi = "001010000000001"};
	struct s3_softsim_sequence seq = {0};
	struct s3_lte_nas_sec sec = {.sn_id = {0x00, 0xf1, 0x10}};
	struct tower_av av;
	struct s3_lte_nas_dl msg;
	uint8_t rnd[16] = {1, 2, 3}, nas[40], first[40], again[40], kasme[32], auth;
	for (unsigned i = 0; i < 16; i++) sub.key[i] = sim.key[i] = (uint8_t)(0x46 + 7 * i), sub.opc[i] = sim.opc[i] = (uint8_t)(0xcd ^ i);
	const int n = tower_hss_vector(&sub, 1, rnd, sec.sn_id, &av) ? -1 : tower_emm_auth_request(&av, nas, sizeof(nas));
	const int a = s3_lte_nas_answer_sec(nas, (size_t)n, &sim, &seq, &sec, NULL, &msg, &auth, first, sizeof(first));
	memcpy(kasme, sec.kasme, sizeof(kasme));
	const int b = s3_lte_nas_answer_sec(nas, (size_t)n, &sim, &seq, &sec, NULL, &msg, &auth, again, sizeof(again));
	check(a > 0 && tower_emm_verify_auth_response(&av, first, (size_t)a) == 1, "Authentication Response, RES right");
	check(b == a && !memcmp(first, again, (size_t)a) && !memcmp(kasme, sec.kasme, sizeof(kasme)) &&
	      sec.state == S3_LTE_NAS_SEC_PENDING, "the same request again: the same RES, K_ASME kept (no synch failure)");
	s3_lte_nas_sec_clear(&sec);
	const int c = s3_lte_nas_answer_sec(nas, (size_t)n, &sim, &seq, &sec, NULL, &msg, &auth, again, sizeof(again));
	check(c > 1 && again[1] == S3_LTE_EMM_AUTHENTICATION_FAILURE, "after the keys are gone: to the USIM (SQN replay)");
}

/* A STATUS queued as the tail (control_last) behind data that fits the grant with room: the block must carry the
 * data, the BSR that reports the tail when it fits, and padding. Every grant size, every length. */
static void tail_status(void)
{
	static const uint8_t status[4] = {0x00, 0x06, 0x00, 0x00};
	unsigned tried = 0, built = 0;
	for (size_t length = 1; length <= 40; length++) {
		for (size_t size = 4; size <= 64; size++) {
			struct s3_lte_srb1_tx tx = {.report_buffer = true};
			struct s3_lte_srb1_tb block;
			uint8_t mac[64];
			size_t n = 0;
			if (s3_lte_srb1_queue(&tx, body[0], length) || s3_lte_srb1_control(&tx, status, sizeof(status))) {
				continue;
			}
			tx.control_last = true;
			tried++;
			const int r = s3_lte_srb1_prepare(&tx, 0, 1, 0, mac, size, &block);
			const uint8_t *sdu = r >= 0 ? ul_srb1(mac, size, &n) : NULL;
			const size_t data = MIN(length, size - 3U - (block.buffer_status ? 2U : 0U));
			built += sdu && n == 2U + data && (size_t)r == data && !memcmp(sdu + 2, body[0], data) &&
				 (data < length || block.buffer_status != 0 || size < length + 5U);
		}
	}
	char line[96];
	snprintf(line, sizeof(line), "tail STATUS behind data shorter than the grant: built %u of %u", built, tried);
	check(tried > 0 && built == tried, line);
}

/* Every SRB1 SDU of one MAC PDU counts: a STATUS and an AMD PDU in both orders, two AMD PDUs, and all three. */
static void two_sdus(void)
{
	static const uint8_t sdus[3][10] = {{0x00, 0x04}, {0x80, 0, 0, 0x24, 1, 2, 3, 4, 5, 6}, {0x80, 1, 1, 0x24, 1, 2, 3, 4, 5, 6}};
	static const uint8_t size[3] = {2, 10, 10}, order[4][3] = {{0, 1, 3}, {1, 0, 3}, {1, 2, 3}, {1, 0, 2}};
	bool ok = true;
	for (unsigned k = 0; k < 4; k++) {
		static struct s3_lte_srb1_rx rx;
		struct s3_lte_srb1_rx_result r;
		uint8_t mac[40];
		size_t at = 0;
		unsigned kind = 0, data = 0;
		memset(&rx, 0, sizeof(rx));
		for (unsigned i = 0; i < 3 && order[k][i] < 3; i++) mac[at++] = 0x21, mac[at++] = size[order[k][i]];
		mac[at++] = 0x1f;	/* padding */
		for (unsigned i = 0; i < 3 && order[k][i] < 3; i++) {
			memcpy(mac + at, sdus[order[k][i]], size[order[k][i]]);
			at += size[order[k][i]];
			data += order[k][i] > 0;
			kind |= order[k][i] ? S3_LTE_SRB1_RX_DATA : S3_LTE_SRB1_RX_STATUS;
		}
		s3_lte_srb1_rx_mac(&rx, mac, at, &r);
		ok = ok && r.kind == kind && r.rlc == (int)data && rx.pdus == data &&
		     (!(kind & S3_LTE_SRB1_RX_STATUS) || r.status.ack_sn == 1);
	}
	check(ok, "a STATUS and data, or two PDUs, in one transport block: all taken");
}

static unsigned bearer_got;
static void bearer_sink(void *arg, const uint8_t *ip, size_t size)
{
	(void)arg;
	bearer_got += size == 98 && ip[0] == bearer_got;
}

/* The bearer's downlink from a cell like srsRAN 4G: resends before new PDUs, and a STATUS that names a PDU never sent is
 * dropped whole. Packets of 100 bytes in PDUs of 40: one is open most of the time. Every lost-th STATUS is lost. */
static bool bearer_status(unsigned lost)
{
	enum { packets = 12, piece = 40, last = packets * 100 / piece };
	static struct s3_lte_up up;
	static struct s3_lte_up_store store;
	const struct s3_lte_as_sec as = {.state = S3_LTE_AS_SEC_ACTIVE, .eia = S3_LTE_EIA2};
	uint8_t flow[packets * 100] = {0};
	unsigned sent = 0, acked = 0, asked_at = 0, statuses = 0;
	for (unsigned k = 0; k < packets; k++) flow[k * 100] = 0x80, flow[k * 100 + 1] = flow[k * 100 + 2] = (uint8_t)k;
	memset(&up, 0, sizeof(up));
	memset(&store, 0, sizeof(store));
	up.store = &store;
	up.held = true;
	up.watch = 1;
	up.state = S3_LTE_UP_ANSWERED;
	up.rx.sent_ack_sn = -1;
	bearer_got = 0;
	s3_lte_up_set_sink(bearer_sink, NULL);
	for (unsigned t = 1; t < 5000 && acked < last; t++) {
		const bool again = acked < sent && t >= asked_at + 60;
		if (t % 20 == 0 && (again || (sent < last && acked == sent))) {
			const unsigned sn = again ? acked : sent++, at = sn * piece;
			uint8_t pdu[2 + piece] = {(uint8_t)(0xa0U | (at % 100 != 0) << 4 | ((at + piece) % 100 != 0) << 3), (uint8_t)sn};
			if (at / 100 != (at + piece - 1) / 100) {	/* it ends one packet and starts the next: a length first */
				uint8_t two[4 + piece] = {(uint8_t)(pdu[0] | 4U), pdu[1], (uint8_t)((100 - at % 100) >> 4), (uint8_t)((100 - at % 100) << 4)};
				memcpy(two + 4, flow + at, piece);
				(void)s3_lte_up_rx_rlc(&up, &as, two, sizeof(two), t);
			} else {
				memcpy(pdu + 2, flow + at, piece);
				(void)s3_lte_up_rx_rlc(&up, &as, pdu, sizeof(pdu), t);
			}
			asked_at = t;
		}
		uint8_t out[8];
		struct s3_lte_rlc_status st;
		if (t % 8 || !s3_lte_up_status_due(&up, t)) continue;
		const int n = s3_lte_up_status(&up, out, sizeof(out), t);
		if (n <= 0) continue;
		s3_lte_up_status_sent(&up, out, (size_t)n, t);
		if (++statuses % lost == 0 || s3_lte_rlc_status_parse(out, (size_t)n, &st) || st.ack_sn > sent) continue;
		acked = st.nacks ? st.nack_sn[0] : st.ack_sn;
	}
	s3_lte_up_set_sink(NULL, NULL);
	return acked == last && bearer_got == packets;
}

/* The first piece of a PDU, sent again every 20 ms with a poll as cells do; the rest is lost. Each poll has its answer (and only polls have), but the hole is
 * named a few times a second only: a cell counts that, and gives the bearer up (maxRetxThreshold). */
static bool hole_named(void)
{
	static struct s3_lte_up up;
	static struct s3_lte_up_store store;
	const struct s3_lte_as_sec as = {.state = S3_LTE_AS_SEC_ACTIVE, .eia = S3_LTE_EIA2};
	const uint8_t piece[24] = {0xe8, 0, 0, 0, 0x80};	/* RF = 1, P = 1, more follows; SN 0, LSF = 0, SO 0 */
	unsigned named = 0, answers = 0;
	memset(&up, 0, sizeof(up));
	up.store = &store;
	up.held = true;
	up.watch = 1;
	up.state = S3_LTE_UP_ANSWERED;
	for (unsigned t = 20; t < 1020; t += 4) {
		uint8_t out[4];
		struct s3_lte_rlc_status st;
		if (t % 20 == 0) (void)s3_lte_up_rx_rlc(&up, &as, piece, sizeof(piece), t);
		if (!s3_lte_up_status_due(&up, t)) continue;
		const int n = s3_lte_up_status(&up, out, sizeof(out), t);
		if (n <= 0 || s3_lte_rlc_status_parse(out, (size_t)n, &st)) return false;
		s3_lte_up_status_sent(&up, out, (size_t)n, t);
		answers++;
		named += st.nacks;
	}
	printf("  %u answers in a second, %u of them name the hole\n", answers, named);
	return answers >= 20 && answers <= 60 && named >= 3 && named <= 6;
}

static unsigned down;
static void count_down(void *arg, const uint8_t *ip, size_t size) { (void)arg; (void)ip; (void)size; down++; }

/* A link with keys of its own and its bearer, as after a sign-in. */
static void link_up(struct s3_lte_srb1_session *s, struct s3_lte_up *up, uint8_t key)
{
	uint8_t kasme[32];
	memset(kasme, key, sizeof(kasme));
	s3_lte_srb1_session_start(s);
	s3_lte_as_sec_derive(&s->as, kasme, 0, S3_LTE_EEA2, S3_LTE_EIA2);
	s->as.state = S3_LTE_AS_SEC_ACTIVE;
	s->as.dl_cipher = s->as.ul_cipher = true;
	s->bearer.flags = S3_LTE_BEARER_ACCEPTED | S3_LTE_BEARER_IPV4 | S3_LTE_BEARER_DNS;
	s->bearer.drb = (struct s3_lte_drb){.parsed = 1, .drb_id = 1, .lcid = 3, .rlc_mode = S3_LTE_RLC_AM, .pdcp_sn_bits = S3_LTE_PDCP_DRB_SN_BITS};
	check(s3_lte_up_start(up, &s->bearer, &s->as) == 0, "  a link and its bearer are up");
}

/* One RRC message on SRB1 from the cell, protected with the keys in as (NULL: in clear), to the phone. Returns the answer's size. */
static int srb1_down(struct s3_lte_srb1_session *s, const struct s3_lte_as_sec *as, unsigned count, const uint8_t *rrc, size_t n, int8_t *what)
{
	static struct s3_softsim_profile profile;
	static struct s3_softsim_sequence sequence;
	struct s3_lte_srb1_event ev;
	struct s3_lte_nas_dl msg;
	uint8_t pdu[40] = {(uint8_t)count}, auth, out[64];
	memcpy(pdu + 1, rrc, n);
	if (as) {
		s3_lte_eia2(as->k_rrc_int, count, S3_LTE_SRB1_BEARER, S3_LTE_NAS_DIR_DL, pdu, 8 * (n + 1), pdu + n + 1);
		s3_lte_eea2(as->k_rrc_enc, count, S3_LTE_SRB1_BEARER, S3_LTE_NAS_DIR_DL, pdu + 1, 8 * (n + 4), pdu + 1);
	}
	const int size = s3_lte_srb1_answer(s, &profile, &sequence, pdu, n + 5, &ev, &msg, &auth, out, sizeof(out));
	*what = ev.rrc;
	return size;
}

/* The cell releases a link while a packet waits: the keys are gone, and nothing is sent or taken with them or in clear. */
static void after_release(void)
{
	static struct s3_lte_srb1_session s;
	static struct s3_lte_up up;
	static const uint8_t release[] = {0x28, 0x02}, enquiry[] = {0x38, 0x01, 0x00}, none[sizeof(s.as.k_up_enc)];
	uint8_t slot[82] = {0, 0, 0x45, 1, 2, 3}, was[82], first[82];
	int8_t what;
	s3_lte_up_set_sink(count_down, NULL);
	link_up(&s, &up, 0x11);
	const struct s3_lte_as_sec keys = s.as;
	check(s3_lte_up_ip_first(&up, &s.as, slot, sizeof(slot), slot + 2, 40) == 42 && slot[2] != 0x45, "its first packet goes out ciphered");
	memcpy(first, slot, sizeof(first));
	up.tx.submitted = up.tx.length;
	uint8_t reply[44] = {0xa0, 0};
	memset(reply + 4, 0x45, 40);
	(void)s3_lte_pdcp_drb_protect(&keys, up.bearer, S3_LTE_NAS_DIR_DL, 0, reply + 2, 42);
	(void)s3_lte_up_rx_rlc(&up, &s.as, reply, sizeof(reply), 10);
	check(down == 1, "and the cell's packet arrives");
	check(srb1_down(&s, &keys, 0, enquiry, sizeof(enquiry), &what) > 0 && what == S3_LTE_RRC_DL_UE_CAPABILITY_ENQUIRY, "a protected message is answered");
	check(srb1_down(&s, &keys, 1, release, sizeof(release), &what) == 0 && what == S3_LTE_RRC_DL_CONNECTION_RELEASE, "the cell releases the link");
	check(!memcmp(s.as.k_up_enc, none, sizeof(none)) && s.as.state == S3_LTE_AS_SEC_ENDED, "its keys are wiped");

	memset(slot, 0x45, sizeof(slot));
	memcpy(was, slot, sizeof(was));
	const uint32_t count = up.ul_count;
	check(s3_lte_up_ip_next(&up, &s.as, slot, sizeof(slot), slot + 2, 40, 1) == -EKEYREJECTED && up.tx.submitted == up.tx.length &&
	      up.ul_count == count && !memcmp(slot, was, sizeof(was)), "the packet that waits does not leave");
	reply[1] = 1;
	memset(reply + 4, 0x45, 40);
	reply[2] = 0x80, reply[3] = 1;
	(void)s3_lte_up_rx_rlc(&up, &s.as, reply, sizeof(reply), 20);
	check(down == 1, "a packet from the cell is not taken");
	check(srb1_down(&s, NULL, 2, enquiry, sizeof(enquiry), &what) < 0, "a message in clear gets no answer");
	check(srb1_down(&s, &s.as, 2, enquiry, sizeof(enquiry), &what) < 0, "nor one under the wiped key");
	check(s3_lte_up_start(&up, &s.bearer, &s.as) < 0, "no bearer starts on it");

	link_up(&s, &up, 0x22);
	check(memcmp(s.as.k_up_enc, keys.k_up_enc, 16) && s.dl_count == 0 && s.ul_count[0] == 1 && up.ul_count == 0 && up.dl_count == 0,
	      "the next link has its own keys, and counts from the start");
	memset(slot, 0, sizeof(slot));
	memcpy(slot + 2, (const uint8_t[]){0x45, 1, 2, 3}, 4);
	check(s3_lte_up_ip_first(&up, &s.as, slot, sizeof(slot), slot + 2, 40) == 42 && slot[1] == 0 && memcmp(slot + 2, first + 2, 40),
	      "the same first packet, another cipher text");

	/* A security mode the phone refuses: no keys, so no bearer; the answer goes in clear, as before (36.331 5.3.4.3). */
	s3_lte_as_sec_clear(&s.as);
	check(s3_lte_pdcp_drb_protect(&s.as, 0, S3_LTE_NAS_DIR_UL, 0, slot, 42) == -EKEYREJECTED && s3_lte_up_start(&up, &s.bearer, &s.as) < 0,
	      "without a security mode: no bearer, no packet");
	s3_lte_up_set_sink(NULL, NULL);
}

int main(void)
{
	for (unsigned k = 0; k < replies; k++) {
		for (unsigned i = 0; i < sizes[k]; i++) body[k][i] = (uint8_t)(k * 41U + i * 7U + 1U);
	}
	printf("--- SRB1 uplink losses (RLC NACK resend, t-PollRetransmit %u ms)\n", t_poll);
	losses();
	printf("--- Tail STATUS behind short data\n");
	tail_status();
	two_sdus();
	printf("--- Repeated Authentication Request\n");
	same_rand();
	printf("--- After a release\n");
	after_release();
	printf("--- The bearer's STATUS\n");
	bool whole = true;
	for (unsigned lost = 2; lost < 9; lost++) whole &= bearer_status(lost);
	check(whole, "bearer down, a cell that drops a STATUS naming a PDU never sent");
	check(hole_named(), "a hole that stays is named to the cell now and then, not at each chance");
	printf("\nsrb1_loss: %s (%d checks failed)\n", failures ? "FAIL" : "PASS", failures);
	return failures != 0;
}
