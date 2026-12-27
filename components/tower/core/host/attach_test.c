/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Host peer test of tower_attach (who may attach, the attach after authentication, detach, release) against the phone side: the UE's MAC, RLC,
 * PDCP, RRC, NAS, soft SIM and user plane from components/modem/lte_ue, unchanged. Every MAC PDU also goes to
 * attach_<run>.txt for an independent tshark decode (attach_test.sh). Keys: TS 35.208 Test Set 1 (published). */
#include "tower_attach.h"
#include "tower_dl.h"
#include "s3_lte_up.h"

#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int failures;
static void check(int ok, const char *name)
{
	printf("  %-62s %s\n", name, ok ? "ok" : "FAIL");
	if (!ok) failures++;
}

static void hex(const char *s, uint8_t *out, size_t n)
{
	for (size_t i = 0; i < n; i++) {
		unsigned v = 0;
		sscanf(s + 2 * i, "%2x", &v);
		out[i] = (uint8_t)v;
	}
}

static const struct tower_net net_eea2 = {
	.plmn = {0x00, 0xf1, 0x10},	/* 001-01 */
	.ue_ip = {10, 45, 0, 2}, .ip = {10, 45, 0, 1}, .tac = {0, 1}, .mme = {0, 1, 1}, .tmsi = {0xc0, 0, 0, 1},
	.t3412 = 0xe0, .cipher = true, .apn = "\3lab", .host = "\5tower\3lab",
};
static struct tower_net net_eea0, net_999;	/* net_999: PLMN 999-70 */

/* The S3 phone's Attach Request (s3_lte_attach.c): EEA0/EEA2, EIA2, ESM information transfer flag. */
static const uint8_t s3_request[] = {
	0x07, 0x41, 0x71, 8, 0x09, 0x10, 0x10, 0, 0, 0, 0, 0x10, 2, 0xa0, 0x20,
	0, 5, 0x02, 0x01, 0xd0, 0x11, 0xd1,
};
/* A request as commercial modems send: integrity protected, our GUTI, combined attach, IPv4v6 with a PCO, UMTS and
 * GSM algorithms, MS network capability behind other optional elements. */
static const uint8_t modem_request[] = {
	0x17, 1, 2, 3, 4, 9,
	0x07, 0x41, 0x02, 11, 0xf6, 0x00, 0xf1, 0x10, 0, 1, 1, 0xc0, 0, 0, 1, 5, 0xe0, 0xe0, 0xc0, 0xc0, 0x40,
	0, 12, 0x02, 0x07, 0xd0, 0x31, 0x27, 6, 0x80, 0, 0x0d, 0, 0, 0x0a,
	0x52, 0x00, 0xf1, 0x10, 0, 1, 0x5c, 0x0a, 0x00, 0x31, 3, 0xe5, 0xe0, 0x34, 0x90, 0x11, 3, 0x57, 0x58, 0xa6,
};

/* s3_request with our GUTI and KSI 1, as after an attach here. */
static const uint8_t guti_request[] = {
	0x07, 0x41, 0x11, 11, 0xf6, 0x00, 0xf1, 0x10, 0, 1, 1, 0xc0, 0, 0, 1, 2, 0xa0, 0x20,
	0, 5, 0x02, 0x01, 0xd0, 0x11, 0xd1,
};

static struct tower_link t;
static struct {
	struct s3_softsim_profile sim;
	struct s3_softsim_sequence seq;
	struct s3_lte_srb1_session s;
	struct s3_lte_srb1_rx rx, rx2;	/* SRB1, SRB2 */
	struct s3_lte_srb1_tx tx[2];
	uint8_t store[2][S3_LTE_SRB_FOLLOWUP_BYTES];
	struct s3_lte_up up;
	unsigned blocks;		/* UL transport blocks sent */
	uint8_t reply, cause, auth;	/* The last reply's kind, NAS cause */
	int8_t rrc;			/* The last DL RRC message */
	uint8_t nas[32];		/* The last DL NAS message on SRB2, deciphered */
	int nas_size;
	uint32_t srb2_count;		/* DL PDCP */
	uint8_t mac[128];		/* The last UL MAC PDU */
	size_t mac_size;
} ue;

static size_t tbs = 51;
static unsigned drop;			/* Bit k: the k-th DL PDU from now is lost */
static bool hold;			/* The tower gets no DL chance */
static bool srb1_wrap;			/* Send the UE's Authentication Response/Failure integrity protected (header 0x17) */
static unsigned dl_pdus;
static int ul_rc;			/* First error tower_attach_ul returned */
static FILE *log_file;
static bool show;

static void log_mac(bool dl, const uint8_t *mac, size_t n)
{
	if (!log_file) return;
	fprintf(log_file, "0000 01 %02x 03 02 01 00 03 00 01 01", dl);	/* FDD, C-RNTI 0x100, UE 1 */
	for (size_t i = 0; i < n; i++) fprintf(log_file, " %02x", mac[i]);
	fprintf(log_file, "\n");
}

static void ue_send(struct s3_lte_srb1_tx *tx, size_t grant)
{
	struct s3_lte_srb1_tb block;
	const unsigned process = ue.blocks % 8, ndi = ue.blocks / 8 & 1U;
	int n = s3_lte_srb1_prepare(tx, process, ndi, 0, ue.mac, grant, &block);
	if (n < 0) { printf("  UE prepare %d\n", n); failures++; return; }
	s3_lte_srb1_transmitted(tx, process, &block);
	s3_lte_srb1_feedback(tx, process, 1);
	ue.blocks++;
	ue.mac_size = grant;
	log_mac(false, ue.mac, grant);
	int rc = tower_attach_ul(&t, ue.mac, grant);
	if (rc && !ul_rc) ul_rc = rc;
}

/* What the UE has queued on tx, in blocks of 100 bytes. */
static void ue_flush(struct s3_lte_srb1_tx *tx)
{
	while (tx->control_pending || tx->submitted < tx->length) ue_send(tx, 100);
}

static void ue_queue(unsigned srb, const uint8_t *pdcp, size_t n)
{
	struct s3_lte_srb1_tx *tx = &ue.tx[srb - 1];
	memcpy(ue.store[srb - 1], pdcp, n);
	if (s3_lte_srb1_queue(tx, ue.store[srb - 1], n)) { printf("  UE queue\n"); failures++; }
	ue_flush(tx);
}

static void ue_status(struct s3_lte_srb1_tx *tx, const uint8_t *pdu, int n)
{
	if (n <= 0 || s3_lte_srb1_control(tx, pdu, (size_t)n)) { printf("  UE status %d\n", n); failures++; return; }
	ue_flush(tx);
}

/* SRB2, which s3_lte_srb1_rx_mac does not read: the same receiver on the LCID rewritten, then PDCP, RRC, NAS. */
static void ue_hear_srb2(const uint8_t *mac, size_t n)
{
	uint8_t copy[256], st[8], *pdcp;
	struct s3_lte_srb1_rx_result r;
	struct s3_lte_rrc_dl h;
	size_t size;
	memcpy(copy, mac, n);
	copy[0] = (copy[0] & 0xe0U) | 1;
	s3_lte_srb1_rx_mac(&ue.rx2, copy, n, &r);
	if (ue.rx2.rlc.status_needed) {
		ue.rx2.rlc.status_needed = false;
		ue_status(&ue.tx[1], st, s3_lte_rlc_am_status(&ue.rx2.rlc, st, sizeof(st)));
	}
	while ((pdcp = s3_lte_srb1_rx_peek(&ue.rx2, &size))) {
		uint8_t nas[64];
		int k = s3_lte_pdcp_srb_unprotect(&ue.s.as, S3_LTE_SRB2_BEARER, ue.srb2_count++, true, pdcp, size);
		if (k == 0) k = s3_lte_rrc_dl_dcch(pdcp + 1, size - 5, &h, nas, sizeof(nas));
		if (k > 0) k = s3_lte_nas_unprotect(&ue.s.nas, nas, (size_t)k, ue.nas, sizeof(ue.nas));
		if (k <= 0) { printf("  UE SRB2 %d\n", k); failures++; }
		ue.nas_size = k;
		s3_lte_srb1_rx_pop(&ue.rx2);
	}
}

/* The UE hears one DL MAC PDU and answers. */
static void ue_hear(const uint8_t *mac, size_t n)
{
	struct s3_lte_srb1_rx_result r;
	uint8_t st[8];
	if ((mac[0] & 0x1fU) == 2) {
		ue_hear_srb2(mac, n);
		return;
	}
	if (s3_lte_srb1_rx_mac(&ue.rx, mac, n, &r) < 0) { printf("  UE MAC demux\n"); failures++; }
	if (ue.up.lcid) s3_lte_up_rx_mac(&ue.up, &ue.s.as, mac, n, 0);
	if (ue.rx.rlc.status_needed) {
		ue.rx.rlc.status_needed = false;
		ue_status(&ue.tx[0], st, s3_lte_rlc_am_status(&ue.rx.rlc, st, sizeof(st)));
	}
	if (ue.up.lcid && ue.up.rx.status_needed) {
		int k = s3_lte_up_status(&ue.up, st, sizeof(st), 0);
		s3_lte_up_status_sent(&ue.up, st, (size_t)k, 0);
		ue.up.rx.poll_at = 0;
		ue_status(&ue.up.tx, st, k);
	}
	size_t size;
	uint8_t *pdcp;
	while ((pdcp = s3_lte_srb1_rx_peek(&ue.rx, &size))) {
		struct s3_lte_srb1_event ev;
		struct s3_lte_nas_dl msg;
		uint8_t out[64];
		int k = s3_lte_srb1_answer(&ue.s, &ue.sim, &ue.seq, pdcp, size, &ev, &msg, &ue.auth, out, sizeof(out));
		ue.reply = ev.reply;
		ue.rrc = ev.rrc;
		if (msg.cause) ue.cause = msg.cause;
		s3_lte_srb1_rx_pop(&ue.rx);
		/* A phone that kept an EPS security context sends its Authentication Response and Failure integrity
		 * protected: when srb1_wrap is set, prepend the 6-byte header (type 1, a dummy MAC and sequence) so the
		 * tower's conn_test exercises that path (24.301 4.4.5). The RES/AUTS inside is unchanged. */
		if (srb1_wrap && k > 0 && ev.srb == 1 && out[0] == 0x07 && (out[1] == 0x53 || out[1] == 0x5c) &&
		    (size_t)k + 6 <= sizeof(out)) {
			memmove(out + 6, out, (size_t)k);
			out[0] = 0x17;
			out[1] = out[2] = out[3] = out[4] = 0xAB;	/* MAC-I placeholder, not checked here */
			out[5] = 0x01;					/* sequence number */
			k += 6;
		}
		if (k > 0) ue_queue(ev.srb, out, (size_t)k);
		k = s3_lte_srb1_followup(&ue.s, &ev, out, sizeof(out));
		if (k > 0) ue_queue(ev.srb, out, (size_t)k);
	}
}

/* Send DL blocks (at most max) until the tower has nothing to say. */
static void pump(unsigned max)
{
	uint8_t mac[256];
	while (max-- && !hold) {
		static const char *const name[] = {
			"plain NAS", "NAS SecurityModeCommand", "RRC SecurityModeCommand", "ESM Information Request",
			"Reconfiguration + Attach Accept", "NAS answer on SRB2", "last NAS answer", "RRCConnectionRelease"};
		const unsigned built = t.tx.size ? t.tx.pdus : 0;
		int n = tower_attach_dl(&t, mac, tbs);
		if (show && n > 0 && t.tx.size && !built && t.tx.pdus == 1 && (mac[0] & 0x1fU) == t.tx.lcid && (mac[2 + 1] & 0x80U)) {
			const unsigned overhead = t.tx.lcid == 3 ? 2 : 5, room = (unsigned)tbs - 5;
			printf("    DL %-33s %s %3u, PDCP %3u, RLC PDUs %u, with RLC+MAC headers %u\n",
			       t.tx.lcid == 3 ? "answer on the DRB" : name[t.state],
			       t.tx.lcid == 3 ? "IP " : "RRC", t.tx.size - overhead, t.tx.size,
			       (t.tx.size + room - 1) / room, t.tx.size + 5 * ((t.tx.size + room - 1) / room));
		}
		if (n <= 0) { if (n) { printf("  tower_attach_dl %d\n", n); failures++; } return; }
		dl_pdus++;
		const bool lost = drop & 1U;
		drop >>= 1;
		if (lost) continue;
		log_mac(true, mac, (size_t)n);
		ue_hear(mac, (size_t)n);
	}
}

/* A new RRC connection: the SetupComplete is through, UL SN 0. The UE's NAS context is gone (session_start). */
static struct tower_sub sub = {.amf = {0x80, 0}, .sqn = 32, .imsi = "001010000000001"};
static struct tower_av av;
static unsigned challenges;	/* Authentication Requests on this connection */

static void connect(const struct tower_net *net)
{
	memset(&ue.rx, 0, sizeof(ue.rx));
	memset(&ue.rx2, 0, sizeof(ue.rx2));
	memset(ue.tx, 0, sizeof(ue.tx));
	memset(&ue.up, 0, sizeof(ue.up));
	ue.blocks = ue.srb2_count = 0;
	ue.rrc = -1;
	ue.cause = 0;
	ue.nas_size = 0;
	ul_rc = 0;
	drop = dl_pdus = challenges = 0;
	memcpy(ue.s.nas.sn_id, net->plmn, 3);	/* The PLMN the UE read in SIB1 */
	ue.s.nas.ue_eea = 0xa0;
	ue.s.nas.ue_eia = 0x20;
	s3_lte_srb1_session_start(&ue.s);
	ue.tx[0].next_sequence = 1;
	ue.tx[1].lcid = 2;
	tower_attach_init(&t, net, 1, 0, 1, 0);
}

/* One challenge over the tower's existing SRB1 build, RAND and SQN fresh each time. Returns 0 when RES is right,
 * else the cause of the UE's Authentication Failure (21: sub is resynchronised). */
static int challenge(struct tower_sub *who, uint8_t ksi)
{
	uint8_t rnd[16], nas[40], rrc[64], pdcp[80], amd[90], mac[63], out[64];
	for (unsigned i = 0; i < 16; i++) rnd[i] = (uint8_t)rand();
	int n = tower_hss_vector(who, ksi, rnd, ue.s.nas.sn_id, &av);
	n = n ? n : tower_emm_auth_request(&av, nas, sizeof(nas));
	n = tower_rrc_dl_information_transfer(0, nas, (size_t)n, rrc, sizeof(rrc));
	n = tower_pdcp_srb1_dl((uint8_t)challenges, rrc, (size_t)n, pdcp, sizeof(pdcp));
	n = tower_rlc_amd(challenges++, true, pdcp, (size_t)n, amd, sizeof(amd));
	n = tower_mac_dl_srb1(amd, (size_t)n, 51, mac);
	struct s3_lte_srb1_rx_result r;
	struct s3_lte_srb1_event ev;
	struct s3_lte_nas_dl msg;
	size_t size = 0;
	s3_lte_srb1_rx_mac(&ue.rx, mac, (size_t)n, &r);
	uint8_t *p = s3_lte_srb1_rx_peek(&ue.rx, &size);
	n = p ? s3_lte_srb1_answer(&ue.s, &ue.sim, &ue.seq, p, size, &ev, &msg, &ue.auth, out, sizeof(out)) : -1;
	s3_lte_srb1_rx_pop(&ue.rx);
	ue.rx.rlc.status_needed = false;
	uint8_t res[32], cause = 0;
	int m = n > 0 ? s3_lte_uper_octets(out + 1, (size_t)n - 5, 11, res, sizeof(res)) : -1;
	ue.tx[0].next_sequence = (uint16_t)(1 + challenges);
	tower_attach_init(&t, t.net, (uint16_t)(1 + challenges), (uint16_t)challenges, 1 + challenges, challenges);
	if (m > 0 && tower_emm_verify_auth_response(&av, res, (size_t)m) == 1) return 0;
	if (m < 0 || tower_emm_auth_failure(who, &av, res, (size_t)m, &cause) < 0) { printf("  authentication\n"); failures++; }
	return cause;
}

static void connect_and_authenticate(const struct tower_net *net)
{
	connect(net);
	uint8_t ksi;
	if (tower_attach_initial(&t, &sub, 1, 0, s3_request, sizeof(s3_request), &ksi) || ksi != 1 || challenge(&sub, ksi)) {
		printf("  first message\n");
		failures++;
	}
}

/* An UL NAS message of the attached UE, on SRB2. */
static void ue_nas(const uint8_t *plain, size_t n)
{
	uint8_t nas[64], pdu[80];
	int k = s3_lte_nas_protect(&ue.s.nas, 2, plain, n, nas, sizeof(nas));
	if (k > 0) k = s3_lte_rrc_ul_information_transfer(nas, (size_t)k, pdu + 1, sizeof(pdu) - 5);
	const uint32_t count = ue.s.ul_count[1]++;
	pdu[0] = count & 31U;
	if (k < 0 || s3_lte_pdcp_srb_protect(&ue.s.as, S3_LTE_SRB2_BEARER, count, ue.s.as.ul_cipher, pdu, (size_t)k + 5)) {
		printf("  UE NAS\n");
		failures++;
		return;
	}
	ue.nas_size = 0;
	ue_queue(2, pdu, (size_t)k + 5);
	pump(20);
}

static bool heard_nas(const uint8_t *want, size_t n) { return ue.nas_size == (int)n && !memcmp(ue.nas, want, n); }

static const uint8_t pdn_request[] = {0x02, 9, 0xd0, 0x11, 0x28, 4, 3, 'i', 'm', 's'};
static const uint8_t pdn_reject[] = {0x02, 9, 0xd1, 27, 0x37, 1, 0xe0};
static const uint8_t tau_request[] = {0x07, 0x48, 0x10, 11, 0xf6, 0x00, 0xf1, 0x10, 0, 1, 1, 0xc0, 0, 0, 1};
static const uint8_t tau_accept[] = {0x07, 0x49, 0}, tau_combined[] = {0x07, 0x49, 1};
static const uint8_t call_request[] = {0x07, 0x4c, 0x10, 5, 0xf4, 0xc0, 0, 0, 1};
static const uint8_t call_reject[] = {0x07, 0x4e, 39, 0x5b, 0x3e};
static const uint8_t detach_request[] = {0x07, 0x45, 0x11, 11, 0xf6, 0x00, 0xf1, 0x10, 0, 1, 1, 0xc0, 0, 0, 1};
static const uint8_t detach_accept[] = {0x07, 0x46};

static int begin(void) { return tower_attach_begin(&t, s3_request, sizeof(s3_request), &av); }

/* User plane helpers */

static uint8_t heard[256];
static size_t heard_size;
static unsigned heard_count;
static void sink(void *arg, const uint8_t *ip, size_t size)
{
	(void)arg;
	heard_size = size < sizeof(heard) ? size : sizeof(heard);
	heard_count++;
	memcpy(heard, ip, heard_size);
}

static size_t make_ping(uint8_t *ip, const uint8_t src[4], const uint8_t dst[4], size_t data)
{
	size_t total = 28 + data;
	memset(ip, 0, total);
	ip[0] = 0x45; ip[3] = (uint8_t)total; ip[8] = 5; ip[9] = 1;
	memcpy(ip + 12, src, 4);
	memcpy(ip + 16, dst, 4);
	uint16_t c = s3_lte_inet_checksum(ip, 20, 0);
	ip[10] = (uint8_t)(c >> 8); ip[11] = (uint8_t)c;
	ip[20] = 8; ip[25] = 7; ip[27] = 1;
	for (size_t i = 0; i < data; i++) ip[28 + i] = (uint8_t)i;
	c = s3_lte_inet_checksum(ip + 20, total - 20, 0);
	ip[22] = (uint8_t)(c >> 8); ip[23] = (uint8_t)c;
	return total;
}

/* Any protocol: its first octets at head, zeros up to data octets. */
static size_t make_ip(uint8_t *ip, uint8_t proto, const uint8_t src[4], const uint8_t dst[4], const uint8_t *head,
		      size_t head_size, size_t data)
{
	const size_t total = 20 + data;
	memset(ip, 0, total);
	ip[0] = 0x45; ip[2] = (uint8_t)(total >> 8); ip[3] = (uint8_t)total; ip[5] = 7; ip[6] = 0x40; ip[8] = 64; ip[9] = proto;
	memcpy(ip + 12, src, 4);
	memcpy(ip + 16, dst, 4);
	uint16_t c = s3_lte_inet_checksum(ip, 20, 0);
	ip[10] = (uint8_t)(c >> 8); ip[11] = (uint8_t)c;
	memcpy(ip + 20, head, head_size);
	const uint32_t pseudo = (uint32_t)(src[0] << 8 | src[1]) + (src[2] << 8 | src[3]) + (dst[0] << 8 | dst[1]) +
				(dst[2] << 8 | dst[3]) + proto + data;
	const unsigned at = proto == 6 ? 36 : 26;
	c = s3_lte_inet_checksum(ip + 20, data, pseudo);
	ip[at] = (uint8_t)(c >> 8); ip[at + 1] = (uint8_t)c;
	return total;
}

/* Is what the UE heard this answer: whole, checksums right, from src to it? */
static bool heard_ip(size_t total, uint8_t proto, const uint8_t src[4])
{
	const uint8_t *h = heard;
	const uint32_t pseudo = proto == 1 ? 0 : (h[12] << 8 | h[13]) + (h[14] << 8 | h[15]) + (h[16] << 8 | h[17]) +
						 (h[18] << 8 | h[19]) + proto + (uint32_t)total - 20U;
	return heard_size == total && h[9] == proto && (h[2] << 8 | h[3]) == (int)total && !memcmp(h + 12, src, 4) &&
	       !memcmp(h + 16, t.net->ue_ip, 3) && h[19] == t.net->ue_ip[3] + t.who && !s3_lte_inet_checksum(h, 20, 0) &&
	       !s3_lte_inet_checksum(h + 20, total - 20, pseudo);
}

static void ue_ip(const uint8_t *ip, size_t n)
{
	static uint8_t pdu[256];
	heard_size = 0;
	int size = s3_lte_up_ip_first(&ue.up, &ue.s.as, pdu, sizeof(pdu), ip, n);
	if (size < 0 || s3_lte_srb1_queue(&ue.up.tx, pdu, (size_t)size)) { printf("  UE IP %d\n", size); failures++; return; }
	ue_flush(&ue.up.tx);
	pump(20);
}

/* A DNS query for the address of a name, as labels ("\5tower\3lab"). */
static size_t make_dns(uint8_t *ip, const char *labels, uint16_t id)
{
	uint8_t q[80] = {0xc3, 53, 0, 53, 0, 0, 0, 0, /* DNS */ (uint8_t)(id >> 8), (uint8_t)id, 1, 0, 0, 1};
	const size_t name = strlen(labels) + 1;
	memcpy(q + 20, labels, name);
	q[20 + name + 1] = q[20 + name + 3] = 1;
	q[5] = (uint8_t)(20 + name + 4);
	return make_ip(ip, 17, t.net->ue_ip, t.net->ip, q, 20 + name + 4, 20 + name + 4);
}

/* What the UE heard answers the query id with this address; NULL: with none. */
static bool heard_dns(uint16_t id, const uint8_t address[4])
{
	const uint8_t *h = heard + 28;
	return heard_size > 40 && heard_ip(heard_size, 17, t.net->ip) && (h[0] << 8 | h[1]) == id && (h[2] & 0x80U) && !h[6] && h[7] == !!address &&
	       (!address || !memcmp(heard + heard_size - 4, address, 4));
}

/* The AS keys (from the published test K), so that tshark can check and decipher. */
static void write_keys(const char *run)
{
	char path[64];
	snprintf(path, sizeof(path), "attach_%s.keys", run);
	FILE *f = fopen(path, "w");
	const uint8_t *key[3] = {t.as.k_rrc_enc, t.as.k_up_enc, t.as.k_rrc_int};
	fprintf(f, "\"1\"");
	for (unsigned k = 0; k < 3; k++) {
		fprintf(f, ",\"");
		for (unsigned i = 0; i < 16; i++) fprintf(f, "%02x", key[k][i]);
		fprintf(f, "\"");
	}
	fclose(f);
	snprintf(path, sizeof(path), "attach_%s.kasme", run);
	f = fopen(path, "w");
	for (unsigned i = 0; i < 32; i++) fprintf(f, "%02x", av.kasme[i]);
	fclose(f);
}

static void close_log(void)
{
	if (log_file) fclose(log_file);
	log_file = NULL;
	show = false;
}

/* The full sequence; run names the log file, NULL for none. */
static void full(const char *run, const struct tower_net *net, bool srb2)
{
	char path[64];
	tbs = 51;
	connect_and_authenticate(net);
	ue.s.srb2_tx = srb2;
	snprintf(path, sizeof(path), "attach_%s.txt", run);
	log_file = fopen(path, "w");
	show = true;
	check(begin() == 0 && t.state == TOWER_ATTACH_NAS_SMC, "NAS Security Mode Command queued");
	pump(100);
	show = false;
	const struct s3_lte_bearer *b = &ue.s.bearer;
	check(ul_rc == 0 && t.state == TOWER_ATTACH_ACTIVE, "attached: every step answered, no error");
	check(ue.s.nas.eea == (net->cipher ? 2 : 0) && ue.s.nas.eia == 2 && ue.s.as.eia == 2 && ue.s.as.eea == ue.s.nas.eea,
	      "both sides use EIA2 and the configured cipher");
	check((b->flags & 0x0fU) == 0x0fU && b->ebi == 5 && !memcmp(b->ipv4, net->ue_ip, 4) && !memcmp(b->dns, net->ip, 4),
	      "UE has SRB2, bearer 5, its IPv4 address and the DNS server");
	check(b->drb.parsed && b->drb.drb_id == 1 && b->drb.lcid == 3 && b->drb.rlc_mode == S3_LTE_RLC_AM &&
	      b->drb.pdcp_sn_bits == 12 && b->drb.lcg == 3, "UE has DRB 1: LCID 3, RLC AM, 12-bit SN, LCG 3");
	uint8_t zero[32] = {0};
	check(!memcmp(t.kasme, zero, 32) && t.tx.size == 0, "K_ASME wiped, every DL message acknowledged");
	write_keys(run);
	uint8_t ip[256];
	show = true;
	check(s3_lte_up_start(&ue.up, b, &ue.s.as) == 0, "UE user plane starts");
	s3_lte_up_set_sink(sink, NULL);
	ue_ip(ip, make_dns(ip, "\5tower\3lab", 77));
	check(heard_dns(77, net->ip), "DNS: tower.lab is the tower");
	ue_ip(ip, make_dns(ip, "\7example\3com", 78));
	check(heard_dns(78, NULL), "DNS: another name gets no address");
	size_t n = make_ping(ip, net->ue_ip, net->ip, 56);
	ue_ip(ip, n);
	check(heard_size == n && heard[20] == 0 && !memcmp(heard + 24, ip + 24, n - 24) &&
	      !memcmp(heard + 12, ip + 16, 4) && !memcmp(heard + 16, ip + 12, 4) &&
	      !s3_lte_inet_checksum(heard, 20, 0) && !s3_lte_inet_checksum(heard + 20, n - 20, 0),
	      "ping of 56 bytes answered, checksums right");

	/* Refusals, also for tshark: DNS over TLS at the tower, a SYN and a UDP datagram for somebody else. */
	static const uint8_t other[4] = {8, 8, 8, 8};
	static const uint8_t dot[20] = {0x9c, 0x40, 3, 0x55, 0x11, 0x22, 0x33, 0x44, 0, 0, 0, 0, 0x50, 2, 0xff, 0xff};
	static const uint8_t quic[8] = {0x9c, 0x41, 1, 0xbb, 0, 60};
	ue_ip(ip, make_ip(ip, 6, net->ue_ip, net->ip, dot, sizeof(dot), 20));
	check(heard_ip(40, 6, net->ip) && !memcmp(heard + 20, "\x03\x55\x9c\x40\0\0\0\0\x11\x22\x33\x45\x50\x14\0\0", 16),
	      "DNS over TLS at the tower (TCP 853): RST, acknowledging the SYN");
	ue_ip(ip, make_ip(ip, 6, net->ue_ip, other, dot, sizeof(dot), 40));
	check(heard_ip(40, 6, other), "TCP to another address: RST from there");
	size_t u = make_ip(ip, 17, net->ue_ip, other, quic, sizeof(quic), 60);
	ue_ip(ip, u);
	check(heard_ip(56, 1, net->ip) && heard[20] == 3 && heard[21] == 3 && !memcmp(heard + 28, ip, 28),
	      "UDP to another address: port unreachable from the tower, with its header");

	/* A second PDN connection while a ping answer is on its way; the first bearer goes on. */
	make_ping(ip, net->ue_ip, net->ip, 56);
	hold = true;
	ue_ip(ip, n);
	hold = false;
	ue_nas(pdn_request, sizeof(pdn_request));
	check(heard_nas(pdn_reject, sizeof(pdn_reject)) && heard_size == n, "second PDN connection rejected, ping answer intact");
	ue_ip(ip, n);
	check(heard_size == n && t.state == TOWER_ATTACH_ACTIVE, "the first bearer still answers");
	ue_nas(tau_request, sizeof(tau_request));
	check(heard_nas(tau_accept, sizeof(tau_accept)), "tracking area update accepted");
	uint8_t combined[sizeof(tau_request)];
	memcpy(combined, tau_request, sizeof(combined));
	combined[2] = 0x12;
	ue_nas(combined, sizeof(combined));
	check(heard_nas(tau_combined, sizeof(tau_combined)), "combined one accepted as combined");
	/* Two requests while the tower gets no DL chance: a phone that asks for IMS and updates its area at once. */
	hold = true;
	ue_nas(pdn_request, sizeof(pdn_request));
	ue_nas(tau_request, sizeof(tau_request));
	hold = false;
	for (unsigned i = 0; i < 9 && !ue.nas_size; i++) pump(1);
	const bool first = heard_nas(pdn_reject, sizeof(pdn_reject));
	pump(20);
	check(first && heard_nas(tau_accept, sizeof(tau_accept)), "two requests before the first answer leaves: both answered, in order");
	ue_nas(call_request, sizeof(call_request));
	check(heard_nas(call_reject, sizeof(call_reject)), "a call (CS fallback) refused for 30 minutes, cause 39");
	uint8_t imsi_detach[sizeof(detach_request)];
	memcpy(imsi_detach, detach_request, sizeof(imsi_detach));
	imsi_detach[2] = 0x12;
	ue_nas(imsi_detach, sizeof(imsi_detach));
	ue_ip(ip, n);
	check(heard_nas(detach_accept, sizeof(detach_accept)) && heard_size == n && t.state == TOWER_ATTACH_ACTIVE,
	      "IMSI detach accepted, the bearer still answers");
	ue_nas(detach_request, sizeof(detach_request));
	check(heard_nas(detach_accept, sizeof(detach_accept)), "detach accepted");
	check(ue.rrc == S3_LTE_RRC_DL_CONNECTION_RELEASE && t.state == TOWER_ATTACH_RELEASED && !tower_attach_retry(&t) &&
	      ul_rc == 0, "then the connection is released");
	close_log();
}

static void bad_data(void)
{
	printf("\n--- Refused data, other ends of a connection\n");
	const struct tower_net *net = &net_eea2;
	uint8_t ip[256];
	static const uint8_t other[4] = {8, 8, 8, 8};
	static const uint8_t dot[20] = {0x9c, 0x40, 3, 0x55, 0x11, 0x22, 0x33, 0x44, 0, 0, 0, 0, 0x50, 2, 0xff, 0xff};
	connect_and_authenticate(net);
	begin();
	pump(100);
	s3_lte_up_start(&ue.up, &ue.s.bearer, &ue.s.as);
	ue_ip(ip, make_ping(ip, net->ue_ip, other, 56));
	check(heard_ip(56, 1, net->ip) && heard[20] == 3, "ping to another address: unreachable, nothing forwarded");
	ue_ip(ip, make_ping(ip, other, net->ip, 56));
	check(heard_size == 0, "ping from another address: no answer");
	size_t n = make_ping(ip, net->ue_ip, net->ip, 56);
	ip[23] ^= 1;
	ue_ip(ip, n);
	check(heard_size == 0, "damaged ping: no answer");
	/* TCP segments: with ACK the RST takes its number, FIN and data count, an RST gets nothing. */
	static const uint8_t seg[20] = {0x9c, 0x40, 1, 0xbb, 0xff, 0xff, 0xff, 0xfe, 5, 6, 7, 8, 0x80, 0x11, 1, 0};
	uint8_t fin[20], rst[20];
	ue_ip(ip, make_ip(ip, 6, net->ue_ip, other, seg, 20, 42));
	check(heard_ip(40, 6, other) && !memcmp(heard + 24, "\5\6\7\x8\0\0\0\0\x50\4", 10), "TCP segment with ACK: RST at its number");
	memcpy(fin, seg, 20);
	fin[13] = 1;			/* 42 - 32 octets of data, FIN: 0xfffffffe + 11 */
	ue_ip(ip, make_ip(ip, 6, net->ue_ip, other, fin, 20, 42));
	check(heard_ip(40, 6, other) && !memcmp(heard + 24, "\0\0\0\0\0\0\0\x9\x50\x14", 10), "without ACK: RST acknowledges data and FIN");
	memcpy(rst, seg, 20);
	rst[13] = 0x14;
	ue_ip(ip, make_ip(ip, 6, net->ue_ip, other, rst, 20, 32));
	check(heard_size == 0, "RST: no answer");
	static const uint8_t mdns[4] = {224, 0, 0, 251}, udp[8] = {0x14, 0xe9, 0x14, 0xe9, 0, 40}, error[8] = {3, 3};
	ue_ip(ip, make_ip(ip, 17, net->ue_ip, mdns, udp, 8, 40));
	check(heard_size == 0, "multicast: no answer");
	ue_ip(ip, make_ip(ip, 1, net->ue_ip, other, error, 8, 36));
	check(heard_size == 0, "an ICMP error: no answer");
	uint8_t six[60] = {0x60, 0, 0, 0, 0, 20, 58, 255};
	ue_ip(six, sizeof(six));
	check(heard_size == 0, "IPv6: no answer");

	/* A long UDP datagram: refused by its head, once, before its end is sent. In blocks of 170 bytes, or the first piece
	 * so short that its head comes with the second. */
	static const uint8_t quic[8] = {0x9c, 0x41, 1, 0xbb, 4, 0xce};
	static uint8_t sdu[1252], mac[180];
	for (unsigned i = 0; i < 96; i++) {
		const unsigned j = i / 2, len = j < 23 ? 1250 - 45 * j : j < 36 ? 227 + j : 246 + j;	/* 250..262, 282..293 */
		const size_t head = i & 1U ? 41 : 170, seen = i & 1U ? 211 : 170;
		const size_t size = 2 + make_ip(sdu + 2, 17, net->ue_ip, other, quic, 8, len - 20);
		s3_lte_pdcp_drb_protect(&ue.s.as, 0, 0, ue.up.ul_count++, sdu, size);
		heard_count = 0;
		size_t when = 0;
		for (size_t at = 0; at < size;) {
			const size_t most = at ? 170 : head, piece = size - at < most ? size - at : most;
			const unsigned sn = ue.up.tx.next_sequence;
			mac[0] = 3;
			mac[1] = (uint8_t)(0x80 | (at ? 0x10 : 0) | (at + piece < size ? 8 : 0x20) | sn >> 8);
			mac[2] = (uint8_t)sn;
			memcpy(mac + 3, sdu + at, piece);
			ue.up.tx.next_sequence = (sn + 1) & 1023;
			if (tower_attach_ul(&t, mac, 3 + piece)) { printf("  long packet\n"); failures++; }
			pump(20);
			at += piece;
			if (heard_count && !when) when = at;
		}
		if (heard_count != 1 || !heard_ip(56, 1, net->ip) || when != (len > 254 ? seen : size)) {
			printf("  %u bytes: %u answers, after %zu\n", len, heard_count, when);
			failures++;
		}
	}
	ue_ip(ip, make_ping(ip, net->ue_ip, net->ip, 56));
	check(heard_ip(84, 1, net->ip) && ul_rc == 0, "UDP of 250 to 1250 bytes, 255 and 287 among them: one refusal, from 255 on by the head; then ping");

	/* hold[]: a PDU ahead of a lost one that just fits, and one octet more. */
	static struct s3_lte_rlc_am_rx rx;
	bool fits = true;
	for (unsigned more = 0; more < 2; more++) {
		uint8_t pdu[S3_LTE_RLC_HOLD_BYTES] = {0x80, 1};
		memset(&rx, 0, sizeof(rx));
		fits &= s3_lte_rlc_am_rx_pdu(&rx, pdu, sizeof(pdu) - 2 + more, NULL, NULL) == 0 && rx.held == (more ? 0 : 2);
		pdu[1] = 0;
		fits &= s3_lte_rlc_am_rx_pdu(&rx, pdu, 10, NULL, NULL) == (more ? 1 : 2) && rx.vr_r == (more ? 1 : 2);
	}
	check(fits, "a PDU that fills hold[] is kept, one octet more is left out and comes again");

	/* The phone's burst while the downlink is busy: what goes first. */
	hold = true;
	ue_ip(ip, make_ping(ip, net->ue_ip, net->ip, 90));		/* On its way when the rest comes */
	hold = false;
	pump(2);			/* A STATUS, its first block */
	hold = true;
	for (unsigned i = 0; i < 12; i++) ue_ip(ip, make_ip(ip, 6, net->ue_ip, other, dot, sizeof(dot), 40));
	ue_ip(ip, make_ping(ip, net->ue_ip, net->ip, 56));
	const unsigned waits = t.waiting;
	hold = false;
	heard_count = 0;
	uint8_t order[16], count = 0;
	while (count < sizeof(order)) {
		const unsigned was = heard_count;
		pump(1);
		if (heard_count > was) order[count++] = heard[9] == 6 ? 'R' : heard_size == 84 ? 'p' : 'P';
		else if (!t.tx.size && !t.waiting) break;
	}
	order[count < 15 ? count : 15] = 0;
	printf("    waiting: %u bytes; heard in order: %s\n", waits, order);
	check(!strcmp((const char *)order, "PpRRR"), "12 refusals and a ping wait: the ping goes first, three refusals are kept");

	const uint32_t next = t.rb[2].ul_count;
	ue.up.ul_count = 0;
	ue_ip(ip, make_ping(ip, net->ue_ip, net->ip, 8));
	check(ul_rc == -EACCES && heard_size == 0 && t.rb[2].ul_count == next, "replayed DRB COUNT refused");

	uint8_t off[sizeof(detach_request)];
	memcpy(off, detach_request, sizeof(off));
	off[2] |= 8;
	ue_nas(off, sizeof(off));
	check(ue.nas_size == 0 && ue.rrc == S3_LTE_RRC_DL_CONNECTION_RELEASE && t.state == TOWER_ATTACH_RELEASED,
	      "switch-off detach: no NAS answer, only the release");

	connect_and_authenticate(net);
	begin();
	pump(100);
	tower_attach_release(&t);
	pump(20);
	check(ue.rrc == S3_LTE_RRC_DL_CONNECTION_RELEASE && ue.nas_size == 0 && t.state == TOWER_ATTACH_RELEASED && !t.tx.size,
	      "inactivity: released, acknowledged");
}

/* A first message that must be answered with the EMM message and cause 9 or 15, then the release. */
static void refused(const uint8_t *nas, size_t n, uint8_t cause, const char *what)
{
	uint8_t ksi;
	connect(&net_eea2);
	int rc = tower_attach_initial(&t, &sub, 1, 0, nas, n, &ksi);
	pump(20);
	check(rc == -ECONNREFUSED && ue.rrc == S3_LTE_RRC_DL_CONNECTION_RELEASE && t.state == TOWER_ATTACH_RELEASED &&
	      !t.tx.size && t.cause == cause, what);
}

/* The frozen call sequence of tower_attach.h for one Attach Request. causes: the UE's failures in order, two digits
 * each. Returns the final state. */
static int attach_as(struct tower_sub *subs, unsigned count, const uint8_t *req, size_t n, unsigned *causes)
{
	unsigned failed = 0;
	int who, cause;
	uint8_t ksi;
	*causes = 0;
	connect(&net_eea2);
	while ((who = tower_attach_initial(&t, subs, count, failed, req, n, &ksi)) >= 0) {
		while ((cause = challenge(&subs[who], ksi)) == 21) *causes = *causes * 100 + 21;
		if (!cause) {
			if (tower_attach_begin(&t, req, n, &av)) return -1;
			break;
		}
		*causes = *causes * 100 + (unsigned)cause;
		failed++;
	}
	pump(100);
	return ul_rc ? ul_rc : t.state;
}

static void second_attach(void)
{
	printf("\n--- The first message of a connection\n");
	struct tower_sub wrong = sub, subs[3];
	unsigned causes;
	uint8_t req[64], bad[64];
	wrong.key[0] ^= 1;
	strcpy(wrong.imsi, "001010000000009");

	/* Our GUTI under the UE's last context, as it comes over the cable. */
	connect_and_authenticate(&net_eea2);
	begin();
	pump(100);
	int k = s3_lte_nas_protect(&ue.s.nas, 1, guti_request, sizeof(guti_request), req, sizeof(req));
	const size_t n = k > 0 ? (size_t)k : 1;
	memset(&t, 0xa5, sizeof(t));		/* The tower restarted: nothing is kept */
	check(attach_as(&sub, 1, req, n, &causes) == TOWER_ATTACH_ACTIVE && causes == 0 && av.ksi == 2 && ue.s.nas.ksi == 2,
	      "our GUTI: attached with new keys, KSI 2, not the UE's 1");
	req[2] ^= 1;
	check(attach_as(&sub, 1, req, n, &causes) == TOWER_ATTACH_ACTIVE && causes == 0, "the same with a bad MAC");
	memcpy(bad, guti_request, sizeof(guti_request));
	bad[14] ^= 1;
	bad[6] ^= 0x20;
	check(attach_as(&sub, 1, bad, sizeof(guti_request), &causes) == TOWER_ATTACH_ACTIVE && causes == 0,
	      "another network's GUTI, our card: attached");
	subs[0] = wrong; subs[1] = sub; subs[2] = sub;
	check(attach_as(subs, 3, bad, sizeof(guti_request), &causes) == TOWER_ATTACH_ACTIVE && causes == 20 && challenges == 2,
	      "the card is the second subscriber: one MAC failure, attached");
	subs[1].sqn = 32;
	check(attach_as(subs, 3, bad, sizeof(guti_request), &causes) == TOWER_ATTACH_ACTIVE && causes == 2021 && challenges == 3,
	      "and its SQN is old: MAC failure, synch failure, attached");
	sub.sqn = subs[1].sqn;
	subs[1] = wrong; subs[2] = sub;
	check(attach_as(subs, 3, bad, sizeof(guti_request), &causes) == TOWER_ATTACH_RELEASED && causes == 2020 &&
	      challenges == 2 && t.cause == 9 && ue.cause == 9 && ue.rrc == S3_LTE_RRC_DL_CONNECTION_RELEASE,
	      "no card of ours: two challenges, never a third, reject 9, release");
	check(attach_as(subs, 1, bad, sizeof(guti_request), &causes) == TOWER_ATTACH_RELEASED && challenges == 1 && t.cause == 9,
	      "one subscriber configured: one challenge, reject 9");
	check(attach_as(&subs[1], 2, s3_request, sizeof(s3_request), &causes) == TOWER_ATTACH_ACTIVE && causes == 0,
	      "an IMSI picks its subscriber, no challenge for the other");
	sub.sqn = subs[2].sqn;
	strcpy(wrong.imsi, sub.imsi);
	check(attach_as(&wrong, 1, s3_request, sizeof(s3_request), &causes) == TOWER_ATTACH_RELEASED && causes == 20 &&
	      challenges == 1 && t.cause == 9, "our IMSI, wrong key: one challenge, reject 9");
	memcpy(bad, s3_request, sizeof(s3_request));
	bad[4] = (bad[4] & 0xf8U) | 3;
	refused(bad, sizeof(s3_request), 9, "an IMEI as identity: no challenge, reject 9");
	refused(guti_request, 14, 9, "a GUTI cut short: no challenge, reject 9");

	static const uint8_t service[] = {0xc7, 0x21, 0x12, 0x34};
	log_file = fopen("attach_first.txt", "w");
	refused(service, sizeof(service), 9, "Service Request: Service Reject 9, release");
	refused(tau_request, sizeof(tau_request), 9, "tracking area update: reject 9, release");
	refused(detach_request, sizeof(detach_request), 0, "detach: accept, release");
	refused(detach_request, 1, 0, "one octet: only the release");
	close_log();
	memset(bad, 0xff, sizeof(bad));
	refused(bad, sizeof(bad), 0, "noise: only the release");
}

/* Two phones with their own cards: one link and one UE each, used in turn. */
static struct party { struct tower_link t; __typeof__(ue) ue; } party[2];
static unsigned now;

static void turn(unsigned k)
{
	if (k == now) return;
	party[now].t = t;
	party[now].ue = ue;
	t = party[k].t;
	ue = party[k].ue;
	now = k;
}

static void two_phones(void)
{
	printf("\n--- Two phones\n");
	struct tower_sub subs[2] = {sub, sub};
	const __typeof__(ue.sim) first = ue.sim;
	uint8_t req[2][sizeof(s3_request)], ksi, ip[128], guti[sizeof(guti_request)];
	bool ok = true;
	strcpy(subs[1].imsi, "001010000000002");
	for (unsigned i = 0; i < 16; i++) subs[1].key[i] ^= 0x5a;
	subs[1].sqn = 32;
	party[1].ue = ue;
	strcpy(party[1].ue.sim.imsi, subs[1].imsi);
	memcpy(party[1].ue.sim.key, subs[1].key, 16);
	memset(&party[1].ue.seq, 0, sizeof(ue.seq));
	for (unsigned k = 0; k < 2; k++) {
		turn(k);
		memcpy(req[k], s3_request, sizeof(s3_request));
		req[k][11] = (uint8_t)(0x10 * (k + 1));
		connect(&net_eea0);
		ok &= tower_attach_initial(&t, subs, 2, 0, req[k], sizeof(s3_request), &ksi) == (int)k && !challenge(&subs[k], ksi);
		t.who = (uint8_t)k;
		ok &= tower_attach_begin(&t, req[k], sizeof(s3_request), &av) == 0;
	}
	check(ok, "each IMSI picks its card, both authenticated");
	log_file = fopen("attach_second.txt", "w");
	FILE *const log = log_file;
	for (unsigned i = 0; i < 60; i++) {	/* One downlink block for each in turn */
		turn(i & 1U);
		log_file = now ? log : NULL;
		pump(1);
	}
	log_file = log;
	turn(1);
	write_keys("second");
	close_log();
	s3_lte_up_set_sink(sink, NULL);
	uint8_t address[2][4];
	for (unsigned k = 0; k < 2; k++) {
		turn(k);
		ok &= t.state == TOWER_ATTACH_ACTIVE && s3_lte_up_start(&ue.up, &ue.s.bearer, &ue.s.as) == 0;
		memcpy(address[k], ue.s.bearer.ipv4, 4);
	}
	check(ok && ul_rc == 0 && address[0][3] == 2 && address[1][3] == 3, "attached side by side: 10.45.0.2 and 10.45.0.3");
	for (unsigned i = 0; i < 6; i++) {
		turn(i & 1U);
		ue_ip(ip, make_ping(ip, address[now], t.net->ip, 40 + i));
		ok &= heard_ip(68 + i, 1, t.net->ip);
	}
	check(ok, "both ping the tower in turn");
	ue_ip(ip, make_ping(ip, address[0], t.net->ip, 40));
	check(heard_size == 0, "the second with the first one's address: no answer");
	ue_nas(detach_request, sizeof(detach_request));
	turn(0);
	ue_ip(ip, make_ping(ip, address[0], t.net->ip, 40));
	ok = heard_ip(68, 1, t.net->ip);
	turn(1);
	check(ok && t.state == TOWER_ATTACH_RELEASED && party[0].t.state == TOWER_ATTACH_ACTIVE, "the second leaves, the first stays");
	memcpy(guti, guti_request, sizeof(guti));
	for (unsigned k = 0; k < 2; k++) {
		guti[14] = (uint8_t)(1 + k);
		connect(&net_eea0);
		ok &= tower_attach_initial(&t, subs, 2, 0, guti, sizeof(guti), &ksi) == (int)k;
		connect(&net_eea0);
		ok &= tower_attach_initial(&t, subs, 2, 1, guti, sizeof(guti), &ksi) == (int)(1 - k);
		connect(&net_eea0);
		ok &= tower_attach_initial(&t, subs, 2, 2, guti, sizeof(guti), &ksi) == -ECONNREFUSED;
	}
	guti[14] = 3;
	connect(&net_eea0);
	ok &= tower_attach_initial(&t, subs, 2, 0, guti, sizeof(guti), &ksi) == 0;
	connect(&net_eea0);
	ok &= tower_attach_initial(&t, subs, 1, 1, guti, sizeof(guti), &ksi) == -ECONNREFUSED;
	check(ok, "a GUTI of ours names its card, the other one comes second, never a third; an unknown one: the first");
	turn(0);
	ue_ip(ip, make_ping(ip, address[0], t.net->ip, 40));
	check(heard_ip(68, 1, t.net->ip), "the first still answers after all that");
	sub.sqn = subs[0].sqn;
	ue.sim = first;
}

static void authenticated_and_begun(void)
{
	connect_and_authenticate(&net_eea2);
	begin();
}

static void negative(void)
{
	printf("\n--- Negative cases\n");
	uint8_t mac[128], out[64];

	/* Damaged MACs. */
	authenticated_and_begun();
	int n = tower_attach_dl(&t, mac, 51);
	struct s3_lte_srb1_rx_result r;
	struct s3_lte_srb1_event ev;
	struct s3_lte_nas_dl msg;
	size_t size;
	s3_lte_srb1_rx_mac(&ue.rx, mac, (size_t)n, &r);
	uint8_t *p = s3_lte_srb1_rx_peek(&ue.rx, &size);
	n = s3_lte_srb1_answer(&ue.s, &ue.sim, &ue.seq, p, size, &ev, &msg, &ue.auth, out, sizeof(out));
	s3_lte_srb1_rx_pop(&ue.rx);
	out[4] ^= 1;	/* Inside the NAS MAC */
	const size_t complete = (size_t)n;
	ue_queue(1, out, complete);
	check(ul_rc == -EACCES && t.state == TOWER_ATTACH_NAS_SMC && !t.nas_on, "Security Mode Complete with a bad NAS MAC refused");
	out[4] ^= 1;
	out[0]++;
	ul_rc = 0;
	ue_queue(1, out, complete);
	check(ul_rc == 0 && t.state == TOWER_ATTACH_RRC_SMC, "the right one is still accepted");
	size = ue.mac_size;
	memcpy(mac, ue.mac, size);
	n = tower_attach_ul(&t, mac, size);
	check(n == 0 && t.state == TOWER_ATTACH_RRC_SMC && t.rb[0].ul_count == 4, "the same MAC PDU again: an RLC duplicate, dropped");
	out[0]++;
	ue_queue(1, out, complete);
	check(ul_rc == -EACCES && t.state == TOWER_ATTACH_RRC_SMC, "a message without MAC-I after the security mode refused");

	authenticated_and_begun();
	pump(1);
	check(t.state == TOWER_ATTACH_RRC_SMC, "NAS security on, RRC SecurityModeCommand queued");
	while (!(p = s3_lte_srb1_rx_peek(&ue.rx, &size)) && (n = tower_attach_dl(&t, mac, 51)) > 0) {
		s3_lte_srb1_rx_mac(&ue.rx, mac, (size_t)n, &r);
	}
	n = s3_lte_srb1_answer(&ue.s, &ue.sim, &ue.seq, p, size, &ev, &msg, &ue.auth, out, sizeof(out));
	out[n - 1] ^= 1;
	ue_queue(1, out, (size_t)n);
	check(ev.reply == S3_LTE_REPLY_RRC_SMC_COMPLETE && ul_rc == -EACCES && t.state == TOWER_ATTACH_RRC_SMC,
	      "SecurityModeComplete with a bad MAC-I refused");

	/* Replayed COUNTs: PDCP (a used SN), then NAS inside a fresh PDCP PDU. */
	authenticated_and_begun();
	while (t.state != TOWER_ATTACH_RECONF && dl_pdus < 20) pump(1);
	ue.s.ul_count[0]--;
	pump(20);
	check(ul_rc == -EACCES && t.state == TOWER_ATTACH_RECONF && !(t.done & 1), "replayed PDCP COUNT refused");
	authenticated_and_begun();
	while (t.state != TOWER_ATTACH_ESM_INFO && dl_pdus < 20) pump(1);
	ue.s.nas.ul_count--;
	pump(20);
	check(ul_rc == -EACCES && t.state == TOWER_ATTACH_ESM_INFO, "replayed NAS COUNT refused");

	/* Algorithms. */
	uint8_t req[sizeof(s3_request)];
	memcpy(req, s3_request, sizeof(req));
	req[14] = 0xc0;		/* EIA0 and EIA1 only */
	connect_and_authenticate(&net_eea2);
	check(tower_attach_begin(&t, req, sizeof(req), &av) == -ENOTSUP && t.state == TOWER_ATTACH_IDLE,
	      "UE without EIA2: not served (never EIA0)");
	memcpy(req, s3_request, sizeof(req));
	req[13] = 0x80;
	check(tower_attach_begin(&t, req, sizeof(req), &av) == 0 && t.eea == 0, "UE without EEA2: EEA0, still EIA2");
	pump(20);
	check(t.state == TOWER_ATTACH_RELEASED && t.cause == 23, "changed UE capabilities: UE rejects, cause 23");
	authenticated_and_begun();
	t.tx.sdu[12] ^= 0x01;	/* Somewhere in the protected NAS message */
	pump(20);
	check(t.state == TOWER_ATTACH_RELEASED && t.cause == 24, "damaged Security Mode Command: UE rejects, cause 24");
	authenticated_and_begun();
	pump(1);
	t.tx.sdu[2] ^= 0x08;	/* Another algorithm in the RRC message */
	pump(20);
	check(ue.reply == S3_LTE_REPLY_RRC_SMC_FAILURE && ul_rc == -EACCES && t.state == TOWER_ATTACH_RRC_SMC,
	      "wrong algorithm in the RRC command: UE refuses, tower stops");

	/* An identity that is not ours: rejected before authentication, nothing kept. */
	memcpy(req, s3_request, sizeof(req));
	req[11] = 0x20;
	log_file = fopen("attach_reject.txt", "w");
	show = true;
	refused(req, sizeof(req), 11, "unknown IMSI: Attach Reject 11, release");
	close_log();
	check(ue.cause == 11, "UE reads the Attach Reject, cause 11");
	bool kept = false;
	for (size_t i = 0; i + 8 <= sizeof(t); i++) {
		kept |= !memcmp((uint8_t *)&t + i, req + 4, 8) || !memcmp((uint8_t *)&t + i, "00101000", 8);
	}
	check(!kept, "the identity is nowhere in the link state");
}

static void losses(void)
{
	printf("\n--- Losses and block sizes\n");
	int bad = 0;
	for (size_t block = 19; block <= 130; block++) {
		for (unsigned mask = 0; mask < 64; mask++) {
			tbs = block;
			connect_and_authenticate(mask & 1U ? &net_eea0 : &net_eea2);
			ue.s.srb2_tx = mask & 2U;
			begin();
			drop = mask * 0x5U;	/* Loses up to eight of the first blocks */
			unsigned tries = 0;
			do pump(200); while (t.state != TOWER_ATTACH_ACTIVE && tower_attach_retry(&t) && ++tries < 20);
			bad += t.state != TOWER_ATTACH_ACTIVE || ul_rc != 0;
			/* And out again: each of the three messages can lose its first blocks. */
			drop = mask;
			ue_nas(mask & 4U ? tau_request : pdn_request, mask & 4U ? sizeof(tau_request) : sizeof(pdn_request));
			for (tries = 0; tower_attach_retry(&t) && ++tries < 20;) pump(200);
			bad += ue.nas_size != (mask & 4U ? 3 : 7);
			drop = mask >> 2;
			ue_nas(detach_request, sizeof(detach_request));
			for (tries = 0; (tower_attach_retry(&t) || t.state != TOWER_ATTACH_RELEASED) && ++tries < 20;) pump(200);
			bad += t.state != TOWER_ATTACH_RELEASED || ue.rrc != S3_LTE_RRC_DL_CONNECTION_RELEASE || !heard_nas(detach_accept, 2);
		}
	}
	check(bad == 0, "7168 attaches and detaches, blocks of 19..130, lost DL blocks");

	/* An old STATUS before the first block of a new message. */
	tbs = 51;
	connect_and_authenticate(&net_eea2);
	begin();
	const uint8_t mac[8] = {0x21, 2, 0x1f, 0x00, 0x04};
	check(tower_attach_ul(&t, mac, sizeof(mac)) == 0 && t.tx.size, "a STATUS that comes before the message's first block");
}

static void modem(void)
{
	printf("\n--- A commercial modem's Attach Request\n");
	connect_and_authenticate(&net_eea2);
	check(tower_attach_begin(&t, modem_request, sizeof(modem_request), &av) == 0, "integrity-protected request with a GUTI parsed");
	const uint8_t want[] = {0x07, 0x5d, 0x22, 0x01, 5, 0xe0, 0xe0, 0xc0, 0x40, 0x70};
	uint8_t nas[32];
	struct s3_lte_rrc_dl h;
	int n = s3_lte_rrc_dl_dcch(t.tx.sdu + 1, t.tx.size - 5U, &h, nas, sizeof(nas));
	check(n == 16 && !memcmp(nas + 6, want, sizeof(want)), "all five capability octets replayed (EEA EIA UEA UIA GEA)");
	check(t.pti == 7 && t.pdn_type == 3 && t.combined && !t.esm_info, "PTI 7, IPv4v6, combined attach, no ESM flag");
	log_file = fopen("attach_caps.txt", "w");
	uint8_t mac[51];
	log_mac(true, mac, (size_t)tower_attach_dl(&t, mac, sizeof(mac)));
	fclose(log_file);
	/* A phone's request in the S3 phone's security capabilities: combined, IPv4v6, its own APN. Its Attach Accept is
	 * for tshark, NAS in the clear. */
	static const uint8_t phone_request[] = {
		0x07, 0x41, 0x72, 8, 0x09, 0x10, 0x10, 0, 0, 0, 0, 0x10, 2, 0xa0, 0x20,
		0, 17, 0x02, 0x07, 0xd0, 0x31, 0x28, 11, 4, 't', 'e', 's', 't', 5, 'p', 'h', 'o', 'n', 'e',
	};
	connect_and_authenticate(&net_eea0);
	check(tower_attach_begin(&t, s3_request, sizeof(s3_request), &av) == 0 && !memcmp(t.apn, "\4\3lab", 5),
	      "no APN in the request: ours");
	connect_and_authenticate(&net_eea0);
	tower_attach_begin(&t, phone_request, sizeof(phone_request), &av);
	log_file = fopen("attach_modem.txt", "w");
	show = true;
	pump(100);
	close_log();
	write_keys("modem");
	check(t.state == TOWER_ATTACH_ACTIVE && ul_rc == 0, "attached without the ESM Information Request");
}

static void fuzz(void)
{
	printf("\n--- Random and damaged uplink\n");
	uint8_t mac[128];
	unsigned wrong = 0;
	for (unsigned round = 0; round < 3000; round++) {
		connect_and_authenticate(&net_eea2);
		begin();
		pump(round % 7);
		const uint8_t state = t.state;
		for (unsigned i = 0; i < 40; i++) {
			size_t n = 1 + (size_t)rand() % sizeof(mac);
			for (size_t k = 0; k < n; k++) mac[k] = (uint8_t)rand();
			if (i % 2 && ue.mac_size) {
				n = ue.mac_size;
				memcpy(mac, ue.mac, n);
				mac[(size_t)rand() % n] ^= (uint8_t)(1U << rand() % 8);
			} else if (i % 4) {
				mac[0] = (uint8_t)(1 + rand() % 3);	/* One SDU */
				if (n > 1) mac[1] |= 0x80U;
			}
			uint8_t *exact = memcpy(malloc(n), mac, n);	/* A read past the block shows */
			tower_attach_ul(&t, exact, n);
			free(exact);
			uint8_t dl[64];
			tower_attach_dl(&t, dl, sizeof(dl));
		}
		wrong += t.state != state && !(state == TOWER_ATTACH_NAS_SMC && t.state >= TOWER_ATTACH_CLOSING);
		/* Damaged first messages: never a third challenge, no read past the end. */
		struct tower_link next = t;
		for (unsigned i = 0; i < 20; i++) {
			size_t n = (size_t)rand() % (i % 2 ? sizeof(modem_request) : sizeof(guti_request)) + 1;
			uint8_t *exact = malloc(n), ksi = 0;
			memcpy(exact, i % 2 ? modem_request : guti_request, n);
			exact[(size_t)rand() % n] ^= (uint8_t)(1U << rand() % 8);
			const struct tower_sub three[3] = {sub, sub, sub};
			const unsigned failed = i % 4;
			int who = tower_attach_initial(&next, three, 3, failed, exact, n, &ksi);
			wrong += who >= 0 && (failed >= 2 || ksi > 6);
			tower_attach_begin(&next, exact, n, &av);
			free(exact);
		}
		/* Random IP packets, past PDCP. */
		if (t.done & 1U) for (unsigned i = 0; i < 40; i++) {
			size_t n = 1 + (size_t)rand() % 200;
			t.tx.size = 0;
			uint32_t c = t.rb[2].ul_count;
			mac[0] = 3; mac[1] = 0x80U | (t.rb[2].rx.vr_r >> 8); mac[2] = (uint8_t)t.rb[2].rx.vr_r;
			n = n % 100 + 30;
			size_t len = make_ping(mac + 5, net_eea2.ue_ip, net_eea2.ip, n - 28);
			if (i % 3) { /* DNS with a random body */
				uint8_t body[128];
				for (size_t k = 0; k < sizeof(body); k++) body[k] = (uint8_t)(rand() % 6);
				if (n > 34) { body[10] = 1; body[12] = 0; body[13] = 1; }
				const uint8_t udp[8] = {0, 9, 0, 53, 0, (uint8_t)(n - 20)};
				memcpy(body, udp, 8);
				len = make_ip(mac + 5, 17, net_eea2.ue_ip, net_eea2.ip, body, n - 20, n - 20);
			}
			if (len > 120) len = 120;
			struct s3_lte_as_sec phone = t.as;
			phone.state = S3_LTE_AS_SEC_ACTIVE;
			s3_lte_pdcp_drb_protect(&phone, 0, 0, c, mac + 3, len + 2);
			tower_attach_ul(&t, mac, len + 5);
		}
	}
	check(wrong == 0, "120000 blocks: no crash, no state reached without a valid MAC");
}

int main(int argc, char **argv)
{
	hex("465b5ce8b199b49faa5f0a2ee238a6bc", sub.key, 16);
	hex("cd63cb71954a9f4e48a5994e37a02baf", sub.opc, 16);
	strcpy(ue.sim.imsi, sub.imsi);
	memcpy(ue.sim.key, sub.key, 16);
	memcpy(ue.sim.opc, sub.opc, 16);
	net_eea0 = net_eea2;
	net_eea0.cipher = false;
	setvbuf(stdout, NULL, _IOLBF, 0);
	srand(1);
	if (argc > 1) printf("%s\n", argv[1]);
	printf("struct tower_link: %zu bytes (three RLC receivers of %zu)\n", sizeof(t), sizeof(struct s3_lte_rlc_am_rx));
	printf("--- Full sequence, EEA2, Attach Complete on SRB2, TBS 408\n");
	full("eea2", &net_eea2, true);
	printf("\n--- Full sequence, EEA0, everything on SRB1, TBS 408\n");
	full("eea0", &net_eea0, false);
	net_999 = net_eea0;
	check(tower_plmn("999700000000001", net_999.plmn) == 0, "a card of PLMN 999-70");
	printf("\n--- Full sequence on PLMN 999-70 (EEA0)\n");
	full("p999", &net_999, false);
	bad_data();
	second_attach();
	modem();
	two_phones();
	negative();
	losses();
	fuzz();
	printf("\n%s (%d checks failed)\n", failures ? "tower_attach: FAIL" : "tower_attach: PASS", failures);
	return failures != 0;
}
