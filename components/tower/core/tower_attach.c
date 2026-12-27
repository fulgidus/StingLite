/* SPDX-License-Identifier: AGPL-3.0-or-later */
#include "tower_attach.h"
#include "tower_dl.h"

#include <errno.h>
#include <string.h>
#include <strings.h>

enum {
	nas_header = 6,			/* Security header type, MAC, sequence number */
	nas_bytes = 128,		/* Largest DL NAS message with its header, + 1 */
	hdr_integrity = 0x17, hdr_integrity_new = 0x37, hdr_ciphered = 0x27, hdr_ciphered_new = 0x47,
	eia2_bit = 0x20, eea2_bit = 0x20,
	srb1 = 1, srb2 = 2,
	max_challenges = 2,	/* A third failure in a row bars the cell for the UE (TS 24.301 5.4.2.7) */
	done_reconf = 1, done_attach = 2,
	ul_reconf_complete = 2, ul_smc_complete = 5, ul_information = 9,
};

enum {
	cause_unknown_ue = 9,		/* EMM: UE identity cannot be derived by the network */
	cause_not_allowed = 11,		/* EMM: PLMN not allowed: a phone that is not ours does not try this one again */
	cause_no_cs_now = 39,		/* EMM: CS service temporarily not available */
	cause_unknown_apn = 27,		/* ESM */
};

static unsigned be16(const uint8_t *p) { return (unsigned)p[0] << 8 | p[1]; }
static void put16(uint8_t *p, unsigned v) { p[0] = (uint8_t)(v >> 8); p[1] = (uint8_t)v; }
/* An uplink SDU, a downlink RLC PDU: built behind the packets that wait. */
static uint8_t *work(struct tower_link *t) { return t->queue + t->waiting; }

/* EIA2 of msg against mac (check) or into it. 0, -EACCES or -EIO. */
static int integrity(const uint8_t key[16], uint32_t count, uint8_t bearer, bool check, const uint8_t *msg,
		     size_t size, uint8_t *mac)
{
	uint8_t x[4] = {0}, diff = 0;
	int rc = s3_lte_eia2(key, count, bearer, check ? S3_LTE_NAS_DIR_UL : S3_LTE_NAS_DIR_DL, msg, 8 * size, x);
	for (unsigned i = 0; i < 4; i++) diff |= x[i] ^ mac[i];
	if (check) return rc ? rc : diff ? -EACCES : 0;
	memcpy(mac, x, 4);
	return rc;
}

static int cipher(const struct tower_link *t, const uint8_t key[16], uint32_t count, uint8_t bearer,
		  uint8_t direction, uint8_t *data, size_t size)
{
	if (key != t->k_enc && t->as.state != S3_LTE_AS_SEC_ACTIVE) return -EACCES;	/* no AS keys (yet, or any more) */
	return t->eea == S3_LTE_EEA2 ? s3_lte_eea2(key, count, bearer, direction, data, 8 * size, data) : 0;
}

/* Downlink */

/* The PDCP PDU of size bytes in tx.sdu is next on lcid. An SRB message replaces one whose ACK is late: the UE's
 * answer to it already came. */
static int tx_start(struct tower_link *t, uint8_t lcid, size_t size)
{
	t->tx.lcid = lcid;
	t->tx.size = (uint16_t)size;
	t->tx.first = t->rb[lcid - 1].tx_sn;
	t->tx.pdus = 0;
	t->tx.resend = 0;
	return 0;
}

/* The RRC message of n bytes at tx.sdu + 1 (or its errno) goes on lcid, SRB1 or SRB2. */
static int send_rrc(struct tower_link *t, uint8_t lcid, int n, bool ciphered)
{
	uint8_t *pdu = t->tx.sdu;
	if (n < 0) return n;
	const uint32_t count = t->rb[lcid - 1].dl_count++;
	const uint8_t bearer = lcid - 1U;
	pdu[0] = count & 31U;
	memset(pdu + 1 + n, 0, 4);
	int rc = 0;
	if (t->as.state == S3_LTE_AS_SEC_ACTIVE) {
		rc = integrity(t->as.k_rrc_int, count, bearer, false, pdu, 1U + n, pdu + 1 + n);
		if (rc == 0 && ciphered) {
			rc = cipher(t, t->as.k_rrc_enc, count, bearer, S3_LTE_NAS_DIR_DL, pdu + 1, 4U + n);
		}
	}
	return rc ? rc : tx_start(t, lcid, 5U + n);
}

static uint8_t next_txn(struct tower_link *t) { return t->txn = (t->txn + 1U) & 3U; }

/* A new DL-DCCH message at tx.sdu + 1, written up to its transaction identifier. Returns the bit position. */
static size_t start_rrc(struct tower_link *t, uint8_t message)
{
	size_t pos = 0;
	memset(t->tx.sdu, 0, sizeof(t->tx.sdu));
	write_bits(t->tx.sdu + 1, &pos, message, 5);
	write_bits(t->tx.sdu + 1, &pos, next_txn(t), 2);
	return pos;
}

/* NAS security header (0: plain) in front of the n bytes at nas + nas_header. Returns the message's size. */
static int protect_nas(struct tower_link *t, uint8_t header, uint8_t *nas, size_t n)
{
	const uint32_t count = t->nas_dl++;
	nas[0] = header;
	nas[5] = (uint8_t)count;
	int rc = header == hdr_integrity_new ? 0 :
		 cipher(t, t->k_enc, count, S3_LTE_NAS_BEARER, S3_LTE_NAS_DIR_DL, nas + nas_header, n);
	if (rc == 0) rc = integrity(t->k_int, count, S3_LTE_NAS_BEARER, false, nas + 5, n + 1, nas + 1);
	return rc ? rc : (int)n + nas_header;
}

/* DLInformationTransfer: on SRB2 once it exists (TS 36.331 4.2.2). */
static int send_nas(struct tower_link *t, uint8_t header, uint8_t *nas, size_t n)
{
	int size = header ? protect_nas(t, header, nas, n) : (int)n;
	if (size < 0) return size;
	return send_rrc(t, t->done & done_reconf ? srb2 : srb1,
			tower_rrc_dl_information_transfer(next_txn(t), header ? nas : nas + nas_header, (size_t)size,
							  t->tx.sdu + 1, TOWER_SDU_BYTES - 5), true);
}

/* A short NAS answer for tower_attach_dl() to send once the current SDU is through and those before it. No room: the UE
 * asks again on its timer. */
static void answer(struct tower_link *t, const uint8_t *nas, size_t n)
{
	if (t->next_size + 1U + n > sizeof(t->next)) return;
	t->next[t->next_size++] = (uint8_t)n;
	memcpy(t->next + t->next_size, nas, n);
	t->next_size = (uint8_t)(t->next_size + n);
}

static void refuse(struct tower_link *t, uint8_t message, uint8_t cause)
{
	answer(t, (const uint8_t[]){0x07, message, cause}, 3);
	t->cause = cause;
	t->state = TOWER_ATTACH_CLOSING;
}

void tower_attach_reject(struct tower_link *t, uint8_t cause) { refuse(t, 0x44, cause); }

void tower_attach_release(struct tower_link *t)
{
	if (t->state < TOWER_ATTACH_CLOSING) t->state = TOWER_ATTACH_CLOSING;
}

/* A ping reply goes before a DNS answer, both before a refusal. */
static unsigned rank(const uint8_t *ip) { return ip[9] == 1 && ip[20] == 0 ? 0 : ip[9] == 17 ? 1 : 2; }

/* Take a packet out of the queue into to (behind its length, NULL: gone): the first of the best rank, or the last of
 * the worst. Returns its size with the length field. */
static size_t take(struct tower_link *t, bool worst, uint8_t *to)
{
	size_t pick = 0;
	for (size_t at = 0; at < t->waiting; at += 2 + be16(t->queue + at)) {
		const unsigned r = rank(t->queue + at + 2), p = rank(t->queue + pick + 2);
		if (worst ? r >= p : r < p) pick = at;
	}
	const size_t n = 2 + be16(t->queue + pick);
	if (to) memcpy(to, t->queue + pick, n);
	t->waiting = (uint16_t)(t->waiting - n);
	memmove(t->queue + pick, t->queue + pick + n, t->waiting - pick);
	return n;
}

/* The next packet goes on the DRB; its length field becomes the PDCP header. */
static int send_packet(struct tower_link *t)
{
	const size_t n = take(t, false, t->tx.sdu);
	const uint32_t count = t->rb[TOWER_DRB_LCID - 1].dl_count++;
	put16(t->tx.sdu, 0x8000U | (count & 0xfffU));
	int rc = cipher(t, t->as.k_up_enc, count, 0, S3_LTE_NAS_DIR_DL, t->tx.sdu + 2, n - 2);
	return rc ? rc : tx_start(t, TOWER_DRB_LCID, n);
}

/* Nothing is on its way: the waiting NAS answers, then on a closing link the RRCConnectionRelease, else a packet. */
static int send_next(struct tower_link *t)
{
	if (t->next_size) {
		uint8_t nas[nas_header + sizeof(t->next)];
		const size_t n = t->next[0];
		memcpy(nas + nas_header, t->next + 1, n);
		t->next_size = (uint8_t)(t->next_size - 1U - n);
		memmove(t->next, t->next + 1 + n, t->next_size);
		return send_nas(t, t->nas_on ? hdr_ciphered : 0, nas, n);
	}
	if (t->state != TOWER_ATTACH_CLOSING) return t->waiting && t->state < TOWER_ATTACH_CLOSING ? send_packet(t) : 0;
	size_t pos = start_rrc(t, S3_LTE_RRC_DL_CONNECTION_RELEASE);
	write_bits(t->tx.sdu + 1, &pos, 1, 1 + 2 + 3 + 2);	/* c1, r8, no optional field, cause other */
	t->state = TOWER_ATTACH_RELEASED;
	return send_rrc(t, srb1, 2, true);
}

static int send_rrc_smc(struct tower_link *t)
{
	size_t pos = start_rrc(t, S3_LTE_RRC_DL_SECURITY_MODE_COMMAND);
	write_bits(t->tx.sdu + 1, &pos, 0, 1 + 2 + 1 + 1);	/* c1, r8; no extension of it or of SecurityConfigSMC */
	write_bits(t->tx.sdu + 1, &pos, t->eea, 1 + 3);
	write_bits(t->tx.sdu + 1, &pos, S3_LTE_EIA2, 1 + 3);
	return send_rrc(t, srb1, 3, false);
}

static uint8_t *put(uint8_t *at, const uint8_t *from, size_t n) { return (uint8_t *)memcpy(at, from, n) + n; }

/* The APN the UE asks for (its IE, or NULL) instead of net->apn: phones are set up to get the one they name. */
static void take_apn(struct tower_link *t, const uint8_t *ie)
{
	if (ie && ie[1] && ie[1] < sizeof(t->apn)) memcpy(t->apn, ie + 1, 1U + ie[1]);
}

/* The UE's address: the first card's, the last octet counts on. */
static void ue_address(const struct tower_net *net, unsigned who, uint8_t ip[4])
{
	memcpy(ip, net->ue_ip, 4);
	ip[3] = (uint8_t)(ip[3] + who);
}

/* Attach Accept with the Activate Default EPS Bearer Context Request (TS 24.301 8.2.1, 8.3.6) at p. A combined
 * attach gets the combined result: with "EPS only" and cause 18 a voice-centric phone leaves LTE (5.5.1.3.4.3).
 * No EPS network feature support: no IMS voice, so that it does not ask for an IMS connection again and again. */
static size_t attach_accept(const struct tower_link *t, uint8_t *p)
{
	const struct tower_net *net = t->net;
	const uint8_t *plmn = net->plmn;
	const uint8_t head[] = {0x07, 0x42, t->combined ? 2 : 1, net->t3412, 6, 0x00 /* one TAI */,
				plmn[0], plmn[1], plmn[2], net->tac[0], net->tac[1], 0, 0 /* ESM size */,
				TOWER_EBI << 4 | 2, t->pti, 0xc1, 1, 9 /* QCI */};
	uint8_t pdn[] = {5, 1 /* IPv4 */, 0, 0, 0, 0, 0x58, 50 /* ESM cause: IPv4 only */};
	ue_address(net, t->who, pdn + 2);
#ifdef TOWER_HOST	/* ... and the IPv4 link MTU (container 0x0010, TS 24.008 10.5.6.3) */
	const uint8_t pco[] = {0x27, 13, 0x80, 0x00, 0x0d, 4, net->ip[0], net->ip[1], net->ip[2], net->ip[3],
			       0x00, 0x10, 2, TOWER_HOST_MTU >> 8, TOWER_HOST_MTU & 0xff};
#else
	const uint8_t pco[] = {0x27, 8, 0x80, 0x00, 0x0d, 4, net->ip[0], net->ip[1], net->ip[2], net->ip[3]};
#endif
	const uint8_t tail[] = {0x50, 11, 0xf6 /* GUTI */, plmn[0], plmn[1], plmn[2], net->mme[0], net->mme[1],
				net->mme[2], net->tmsi[0], net->tmsi[1], net->tmsi[2],
				(uint8_t)(net->tmsi[3] + t->who)};
	uint8_t *at = put(p, head, sizeof(head));
	at = put(at, t->apn, 1U + t->apn[0]);
	at = put(at, pdn, sizeof(pdn) - (t->pdn_type == 1 ? 2 : 0));
	at = put(at, pco, sizeof(pco));
	put16(p + 11, (unsigned)(at - p) - 13U);
	return (size_t)(put(at, tail, sizeof(tail)) - p);
}

/* RLC-Config am for a slow tower: t-PollRetransmit 200 ms, no poll but the last PDU's (pollPDU pInfinity,
 * pollByte kBinfinity), maxRetxThreshold t32, t-Reordering 35 ms, t-StatusProhibit 0. {value, bits} */
#define RLC_AM {0, 3}, {39, 6}, {7, 3}, {14, 4}, {7, 3}, {7, 5}, {0, 6}
static const uint8_t rrcd[][2] = {		/* RadioResourceConfigDedicated */
	{0x30, 1 + 6},				/* srb-ToAddModList, drb-ToAddModList */
	{0, 1}, {3, 1 + 2}, {1, 1},		/* One SRB: rlc-Config, logicalChannelConfig; srb-Identity 2 */
	{0, 1}, RLC_AM, {1, 1},			/* rlc-Config explicitValue, logicalChannelConfig defaultValue */
	{0, 4}, {0x1f, 1 + 5},			/* One DRB with every optional field */
	{TOWER_EBI, 4}, {0, 5},			/* eps-BearerIdentity, drb-Identity 1 */
	{6, 1 + 3}, {7, 3}, {0, 1 + 1},		/* PDCP: discardTimer infinity, no status report, no ROHC */
	RLC_AM, {TOWER_DRB_LCID - 3, 3},
	{3, 1 + 2}, {13 - 1, 4}, {1, 4}, {1, 3}, {3, 2},	/* priority 13, kBps8, ms100, logicalChannelGroup 3 */
};

static int send_reconfiguration(struct tower_link *t)
{
	uint8_t nas[nas_bytes], *rrc = t->tx.sdu + 1;
	int n = protect_nas(t, hdr_ciphered, nas, attach_accept(t, nas + nas_header));
	if (n < 0) return n;
	size_t pos = start_rrc(t, S3_LTE_RRC_DL_CONNECTION_RECONFIGURATION);
	write_bits(rrc, &pos, 0x0c, 1 + 3 + 6);	/* c1, r8; dedicatedInfoNASList, radioResourceConfigDedicated */
	write_bits(rrc, &pos, (unsigned)n, 4 + 8);	/* One NAS PDU, its length */
	for (int i = 0; i < n; i++) write_bits(rrc, &pos, nas[i], 8);
	for (size_t i = 0; i < sizeof(rrcd) / sizeof(rrcd[0]); i++) write_bits(rrc, &pos, rrcd[i][0], rrcd[i][1]);
	t->state = TOWER_ATTACH_RECONF;
	return send_rrc(t, srb1, (int)(pos + 7) / 8, true);
}

/* Uplink NAS */

/* The IE iei among the optional ones of an uplink EMM or ESM message, or NULL. */
static const uint8_t *find_ie(const uint8_t *p, size_t left, uint8_t iei)
{
	while (left) {
		size_t n;
		if (p[0] & 0x80U) n = 1;				/* Type 1 or 2 */
		else if (p[0] == 0x19) n = 4;				/* P-TMSI signature */
		else if (p[0] == 0x5c) n = 3;				/* DRX parameter */
		else if (p[0] == 0x52 || p[0] == 0x13) n = 6;		/* Last TAI, old LAI */
		else if ((p[0] & 0xf8U) == 0x78) n = left > 2 ? 3 + be16(p + 1) : 0;
		else n = left > 1 ? 2U + p[1] : 0;
		if (n == 0 || n > left) break;
		if (p[0] == iei) return p;
		p += n;
		left -= n;
	}
	return NULL;
}

/* TS 24.301 5.5.2.2.2: switch off gets no answer; after an IMSI detach (type 2) the UE stays attached. */
static void detach(struct tower_link *t, const uint8_t *nas)
{
	if (!(nas[2] & 8U)) answer(t, (const uint8_t[]){0x07, 0x46}, 2);
	if ((nas[2] & 7U) != 2) t->state = TOWER_ATTACH_CLOSING;
}

/* The card a GUTI (its value, 11 octets) of ours names, 0 for any other. */
static unsigned named(const struct tower_net *net, const uint8_t *guti, unsigned count)
{
	const uint8_t k = (uint8_t)(guti[10] - net->tmsi[3]);
	const bool ours = !memcmp(guti + 1, net->plmn, 3) && !memcmp(guti + 4, net->mme, 3) && !memcmp(guti + 7, net->tmsi, 3);
	return ours && k < count ? k : 0;
}

int tower_attach_initial(struct tower_link *t, const struct tower_sub *subs, unsigned count, unsigned failed,
			 const uint8_t *nas, size_t size, uint8_t *ksi)
{
	if (!t || !t->net || !subs || !nas || !ksi) return -EINVAL;
	const size_t header = size > nas_header && nas[0] == hdr_integrity ? nas_header : 0;
	const uint8_t *p = nas + header;
	const uint8_t type = size - header >= 4 && p[0] == 0x07 ? p[1] : 0;
	t->state = TOWER_ATTACH_CLOSING;			/* Anything else: only the release */
	if (type == 0x41) {					/* Attach Request */
		struct tower_attach att;
		const bool valid = tower_emm_parse_attach(p, size - header, &att) == 0, imsi = att.imsi_identity;
		const bool guti = valid && !imsi && p[3] == 11 && (p[4] & 7U) == 6;
		/* The IMSI names the subscriber, and so does a GUTI of ours; behind another, or when that card does not
		 * answer right, can be any of ours: the SIM tells which. */
		unsigned who = 0;
		if (guti && failed < count) who = (named(t->net, p + 4, count) + failed) % count;
		while (imsi && who < count && !tower_sub_match(&subs[who], &att)) who++;
		wipe(&att, sizeof(att));
		if (valid && who < count && failed < (imsi ? 1 : guti ? count < max_challenges ? count : max_challenges : 0)) {
			t->state = TOWER_ATTACH_IDLE;
			*ksi = ((p[2] >> 4 & 7) + 1) % 7;	/* One the UE does not use (5.4.2.2) */
			return (int)who;
		}
		refuse(t, 0x44, imsi && !failed ? cause_not_allowed : cause_unknown_ue);
	} else if (type == 0x45) {
		detach(t, p);
	} else if (type == 0x48) {				/* TAU: with cause 9 the UE attaches again itself */
		refuse(t, 0x4b, cause_unknown_ue);
	} else if (type == 0x4c || (size && nas[0] >> 4 == 12)) {	/* (Extended) Service Request: the same */
		refuse(t, 0x4e, cause_unknown_ue);
	}
	return -ECONNREFUSED;
}

int tower_attach_begin(struct tower_link *t, const uint8_t *req, size_t size, const struct tower_av *av)
{
	if (!t || !t->net || !req || !av) return -EINVAL;
	if (size > nas_header && req[0] == hdr_integrity) { req += nas_header; size -= nas_header; }
	if (size < 4 || req[0] != 0x07 || req[1] != 0x41) return -EBADMSG;
	size_t at = 4U + req[3];				/* EPS mobile identity (LV) */
	if (at >= size) return -EBADMSG;
	const uint8_t *cap = req + at;				/* UE network capability (LV) */
	at += 1U + cap[0];
	if (cap[0] < 2 || at + 2 > size) return -EBADMSG;
	const uint8_t *esm = req + at + 2;			/* PDN Connectivity Request (LV-E) */
	const size_t esm_size = be16(req + at);
	at += 2 + esm_size;
	if (esm_size < 4 || at > size || (esm[0] & 0x0fU) != 2 || esm[2] != 0xd0) return -EBADMSG;
	if (!(cap[2] & eia2_bit)) return -ENOTSUP;		/* Never EIA0 */
	t->combined = (req[2] & 7U) == 2;
	t->pti = esm[1];
	t->pdn_type = esm[3] >> 4 & 7U;
	t->esm_info = find_ie(esm + 4, esm_size - 4, 0xd1) != NULL;
	t->apn[0] = (uint8_t)strlen(t->net->apn);
	if (t->apn[0] >= sizeof(t->apn)) return -EINVAL;
	memcpy(t->apn + 1, t->net->apn, t->apn[0]);
	take_apn(t, find_ie(esm + 4, esm_size - 4, 0x28));

	/* UE security capability (TS 24.301 9.9.3.36): EEA, EIA, UEA, UIA; GEA from the MS network capability. */
	uint8_t nas[nas_header + 10] = {[nas_header] = 0x07, 0x5d, 0, av->ksi & 7U, 2, cap[1], cap[2]};
	uint8_t *caps = nas + nas_header + 5;
	const uint8_t *ms = find_ie(req + at, size - at, 0x31);
	if (cap[0] >= 4) { caps[2] = cap[3]; caps[3] = cap[4] & 0x7fU; }
	if (ms && ms[1]) caps[4] = (ms[2] & 0x80U) >> 1 | (ms[1] > 1 ? ms[3] >> 1 & 0x3fU : 0);
	if (caps[2] | caps[3]) caps[-1] = 4;
	if (caps[4]) caps[-1] = 5;

	t->eea = t->net->cipher && (cap[1] & eea2_bit) ? S3_LTE_EEA2 : S3_LTE_EEA0;
	caps[-3] = (uint8_t)(t->eea << 4 | S3_LTE_EIA2);
	memcpy(t->kasme, av->kasme, sizeof(t->kasme));
	s3_lte_nas_key(t->kasme, S3_LTE_ALG_NAS_INT, S3_LTE_EIA2, t->k_int);
	s3_lte_nas_key(t->kasme, S3_LTE_ALG_NAS_ENC, t->eea, t->k_enc);
	t->nas_dl = t->nas_ul = 0;
	t->nas_on = false;
	t->done = 0;
	t->state = TOWER_ATTACH_NAS_SMC;
	return send_nas(t, hdr_integrity_new, nas, 5U + caps[-1]);
}

static int ul_nas(struct tower_link *t, uint8_t *nas, size_t size)
{
	const bool first = t->state == TOWER_ATTACH_NAS_SMC;
	if (first && size >= 3 && nas[0] == 0x07 && nas[1] == 0x5f) {	/* Security Mode Reject */
		t->cause = nas[2];
		t->state = TOWER_ATTACH_CLOSING;
		return 0;
	}
	if (size < nas_header + 2) return -EBADMSG;
	if (!(first || t->nas_on) || t->state >= TOWER_ATTACH_CLOSING || nas[0] != (first ? hdr_ciphered_new : hdr_ciphered)) return -EPROTO;
	/* An old sequence number reads as the next 256 COUNTs: its MAC fails. */
	const uint32_t count = s3_lte_nas_dl_count_estimate(t->nas_ul, nas[5]);
	int rc = integrity(t->k_int, count, S3_LTE_NAS_BEARER, true, nas + 5, size - 5, nas + 1);
	uint8_t *p = nas + nas_header;
	size -= nas_header;
	if (rc == 0) rc = cipher(t, t->k_enc, count, S3_LTE_NAS_BEARER, S3_LTE_NAS_DIR_UL, p, size);
	if (rc) return rc;
	t->nas_ul = count + 1U;

	const bool emm = p[0] == 0x07;
	if (first && emm && p[1] == 0x5e) {				/* Security Mode Complete */
		t->nas_on = true;
		/* K_eNB from this message's COUNT: AS security comes first, so no later one can be meant. */
		s3_lte_as_sec_derive(&t->as, t->kasme, count, t->eea, S3_LTE_EIA2);
		t->as.state = S3_LTE_AS_SEC_ACTIVE;
		wipe(t->kasme, sizeof(t->kasme));
		t->state = TOWER_ATTACH_RRC_SMC;
		return send_rrc_smc(t);
	}
	if (size < 3) return -EPROTO;
	if (t->state == TOWER_ATTACH_ESM_INFO && (p[0] & 0x0fU) == 2 && p[1] == t->pti && p[2] == 0xda) {
		take_apn(t, find_ie(p + 3, size - 3, 0x28));
		return send_reconfiguration(t);
	}
	if (t->state == TOWER_ATTACH_RECONF && size >= 7 && emm && p[1] == 0x43 &&
	    p[4] == (TOWER_EBI << 4 | 2) && p[6] == 0xc2) {
		t->done |= done_attach;
		return 0;
	}
	if (emm && p[1] == 0x45) {
		detach(t, p);
		return 0;
	}
	if (!(t->done & done_reconf)) return -EPROTO;
	if (emm && p[1] == 0x48) {	/* TAU Request -> Accept: updated, combined for types 1 and 2 */
		const uint8_t type = p[2] & 7U;
		answer(t, (const uint8_t[]){0x07, 0x49, type == 1 || type == 2}, 3);
		return 0;
	}
	if (emm && p[1] == 0x4c) {	/* Extended Service Request, a call: not now, T3442 30 minutes; stays attached */
		answer(t, (const uint8_t[]){0x07, 0x4e, cause_no_cs_now, 0x5b, 0x3e}, 5);
		return 0;
	}
	if ((p[0] & 0x0fU) == 2 && p[2] == 0xd0) {
		/* Another PDN connection: back-off timer "deactivated", not again before a power cycle (6.5.1.4.3). */
		answer(t, (const uint8_t[]){0x02, p[1], 0xd1, cause_unknown_apn, 0x37, 1, 0xe0}, 7);
		return 0;
	}
	return -EPROTO;
}

/* Uplink RRC */

/* A PDCP PDU of an SRB, deciphered in place. */
static int ul_srb(struct tower_link *t, uint8_t lcid, uint8_t *pdu, size_t size)
{
	struct tower_bearer *rb = &t->rb[lcid - 1];
	const uint8_t bearer = lcid - 1U;
	if (size < 5 + 2) return -EBADMSG;
	const uint32_t count = s3_lte_pdcp_count_estimate(rb->ul_count, pdu[0] & 31U, 5);
	if (t->as.state == S3_LTE_AS_SEC_ACTIVE) {
		/* Ciphered from the message after the SecurityModeComplete on. */
		int rc = t->state == TOWER_ATTACH_RRC_SMC ? 0 :
			 cipher(t, t->as.k_rrc_enc, count, bearer, S3_LTE_NAS_DIR_UL, pdu + 1, size - 1);
		if (rc == 0) rc = integrity(t->as.k_rrc_int, count, bearer, true, pdu, size - 4, pdu + size - 4);
		if (rc) return rc;
	} else if (lcid != srb1) {
		return -EPROTO;
	}
	rb->ul_count = count + 1U;

	uint8_t *rrc = pdu + 1;
	const unsigned message = rrc[0] >> 3;		/* c1 and its index */
	size -= 5;
	if (message == ul_information) {
		if ((rrc[0] & 7U) || (rrc[1] & 0x60U)) return -EPROTO;	/* r8, dedicatedInfoNAS */
		/* In place: each octet is read at least one byte ahead of where it goes. */
		int n = s3_lte_uper_octets(rrc, size, 11, rrc, size);
		return n < 0 ? n : ul_nas(t, rrc, (size_t)n);
	}
	if ((rrc[0] & 7U) != 2U * t->txn) return -EPROTO;	/* Our transaction, r8 */
	if (message == ul_smc_complete && t->state == TOWER_ATTACH_RRC_SMC) {
		if (!t->esm_info) return send_reconfiguration(t);
		uint8_t nas[nas_header + 3] = {[nas_header] = 0x02, t->pti, 0xd9};	/* ESM Information Request */
		t->state = TOWER_ATTACH_ESM_INFO;
		return send_nas(t, hdr_ciphered, nas, 3);
	}
	if (message == ul_reconf_complete && t->state == TOWER_ATTACH_RECONF) {
		t->done |= done_reconf;
		t->tx.size = 0;				/* It has the whole message, whatever its STATUS says later */
		return 0;
	}
	return -EPROTO;
}

/* Data bearer: ICMP echo and DNS at the tower's own address; everything else is refused at once, never forwarded */

static unsigned checksum(const uint8_t *p, size_t size, uint32_t sum)
{
	for (; size > 1; p += 2, size -= 2) sum += be16(p);
	if (size) sum += (uint32_t)p[0] << 8;
	while (sum >> 16) sum = (sum & 0xffffU) + (sum >> 16);
	return ~sum & 0xffffU;
}

/* Turn the query of size bytes into its answer: net->host is the tower, no other name exists. NXDOMAIN with an SOA
 * (RFC 2308), not REFUSED: Android takes REFUSED for a failed try, asks again and caches nothing (DnsResolver
 * res_send.cpp, res_cache.cpp), iOS avoids the server (mDNSResponder uDNS.c); a negative answer both keep for the
 * SOA's 10 minutes. Returns the answer's size, 0 for none. */
static size_t answer_dns(const struct tower_net *net, uint8_t *q, size_t size, size_t capacity)
{
	enum { header = 12, a_size = 16, soa_size = 33 };
	if (size < header + 5 || (q[2] & 0xf8U) || be16(q + 4) != 1) return 0;
	size_t at = header;
	while (at < size && q[at]) at += 1U + q[at];
	const size_t name = at - header, end = at + 5;
	if (end > size || end + soa_size > capacity) return 0;
	const bool ours = name == strlen(net->host) && !strncasecmp((const char *)q + header, net->host, name);
	const bool a = ours && be16(q + at + 1) == 1 && be16(q + at + 3) == 1;
	q[2] = 0x84 | (q[2] & 1U);	/* Response, authoritative, RD copied */
	q[3] = ours ? 0 : 3;		/* NXDOMAIN */
	memset(q + 6, 0, 6);
	q[a ? 7 : 9] = 1;
	/* The question's name, A, IN, TTL 0, the tower's address; or the root's SOA, TTL and minimum 600 s. */
	const uint8_t rr[a_size] = {0xc0, header, 0, 1, 0, 1, 0, 0, 0, 0, 0, 4,
				    net->ip[0], net->ip[1], net->ip[2], net->ip[3]};
	static const uint8_t soa[soa_size] = {0, 0, 6, 0, 1, 0, 0, 2, 0x58, 0, 22, [31] = 2, 0x58};
	memcpy(q + end, a ? rr : soa, a ? a_size : soa_size);
	return end + (a ? a_size : soa_size);
}

/* Turn a TCP segment into the RST its sender expects (RFC 9293 3.10.7.1). Returns its size, 0 for none. */
static size_t reset(uint8_t *tcp, size_t segment, uint32_t pseudo)
{
	enum { header = 20, fin = 1, syn = 2, rst = 4, ack = 16 };
	const uint8_t flags = tcp[13], offset = tcp[12] >> 4;
	if (segment < header || offset < 5 || (flags & rst)) return 0;
	uint32_t next = (uint32_t)be16(tcp + 4) << 16 | be16(tcp + 6);
	next += (uint32_t)(segment - 4U * offset) + (flags & fin) + !!(flags & syn);
	memcpy(tcp + 4, tcp + 8, 4);				/* SEQ: what it acknowledged */
	memset(tcp + 8, 0, header - 8);
	if (!(flags & ack)) {
		memset(tcp + 4, 0, 4);
		put16(tcp + 8, next >> 16);
		put16(tcp + 10, next & 0xffffU);
	}
	tcp[12] = 5 << 4;
	tcp[13] = flags & ack ? rst : rst | ack;
	put16(tcp + 16, checksum(tcp, header, pseudo - (uint32_t)segment + header));
	return header;
}

/* Turn an IPv4 packet from the UE into the answer: ping and DNS at the tower, else a refusal, for which the head of a
 * longer packet is enough. Returns its size, 0 for none. IPv6 gets none: the UE has no such address. */
size_t tower_answer_ip(const struct tower_net *net, unsigned who, uint8_t *ip, size_t size, size_t capacity)
{
	enum { header = 20, icmp = 1, tcp = 6, udp = 17 };
	const size_t total = be16(ip + 2);
	uint8_t ue[4];
	ue_address(net, who, ue);
	if (size < header + 20 && size < total) return 0;
	if (size < header + 8 || ip[0] != 0x45 || total < header + 8 || (be16(ip + 6) & 0x3fffU) ||
	    checksum(ip, header, 0) || memcmp(ip + 12, ue, 4) || ip[16] >= 224 /* multicast, broadcast */) {
		return 0;
	}
	uint8_t *body = ip + header, was[4], port[2];
	const uint8_t *from = was;
	size_t n = total - header;
	const bool whole = total <= size, us = !memcmp(ip + 16, net->ip, 4);
	const uint32_t pseudo = be16(ip + 12) + be16(ip + 14) + be16(ip + 16) + be16(ip + 18) + ip[9] + (uint32_t)n;
	memcpy(was, ip + 16, 4);
	memcpy(port, body, 2);
#ifdef TOWER_HOST
	/* Internet through the PC, while its program runs (tower_host.h): a whole packet that is for neither the cell
	 * nor its subnet goes there, and so does a DNS question to the cell about another name than its own. */
	bool asks = us && whole && ip[9] == udp && total > 40 && be16(body + 2) == 53;
	size_t dot = 40;	/* behind the IP, UDP and DNS headers: the name */
	while (asks && dot < total && ip[dot]) dot += 1U + ip[dot];
	asks = asks && dot < total && !(dot - 40 == strlen(net->host) && !strncasecmp((const char *)ip + 40, net->host, dot - 40));
	if (tower_host_on() && whole && (asks || memcmp(ip + 16, net->ip, 3))) {
		tower_host_up(ip, total);
		return 0;
	}
#endif
	if (us && ip[9] == icmp && body[0] == 8) {
		if (!whole || body[1] || checksum(body, n, 0)) return 0;
		body[0] = 0;
		put16(body + 2, 0);
		put16(body + 2, checksum(body, n, 0));
	} else if (us && ip[9] == udp && be16(body + 2) == 53) {
		if (!whole || be16(body + 4) != n || (be16(body + 6) && checksum(body, n, pseudo))) return 0;
		const size_t query = n;
		n = answer_dns(net, body + 8, n - 8, capacity - header - 8);
		if (!n) return 0;
		n += 8;
		memcpy(body, body + 2, 2);
		memcpy(body + 2, port, 2);
		put16(body + 4, (unsigned)n);
		put16(body + 6, 0);
		const unsigned sum = checksum(body, n, pseudo - (uint32_t)query + (uint32_t)n);
		put16(body + 6, sum ? sum : 0xffffU);
	} else if (ip[9] == tcp) {
		memcpy(body, body + 2, 2);
		memcpy(body + 2, port, 2);
		n = reset(body, n, pseudo);
		if (!n) return 0;
	} else {
		/* Destination unreachable, port: the code that ends a Linux (Android) UDP socket's wait; it ignores
		 * "net unreachable" (net/ipv4/icmp.c icmp_err_convert, udp.c). Of ICMP only an echo gets it (RFC 1122). */
		if (ip[9] == icmp && body[0] != 8) return 0;
		n = 8 + header + 8;
		memcpy(body + 8, ip, header + 8);
		memset(body, 0, 8);
		body[0] = body[1] = 3;
		put16(body + 2, checksum(body, n, 0));
		ip[9] = icmp;
		from = net->ip;
	}
	put16(ip + 2, (unsigned)(header + n));
	ip[8] = 64;
	memcpy(ip + 16, ip + 12, 4);
	memcpy(ip + 12, from, 4);
	put16(ip + 10, 0);
	put16(ip + 10, checksum(ip, header, 0));
	return header + n;
}

/* A PDCP PDU of the DRB at work(), or the head of one. Its answer waits there for the downlink: refusals while
 * little waits only; when the queue is full the worst ones go, the newest first. -EAGAIN: a head whose packet still can come whole. */
static int ul_drb(struct tower_link *t, uint8_t *pdu, size_t size)
{
	struct tower_bearer *rb = &t->rb[TOWER_DRB_LCID - 1];
	if (!(t->done & done_reconf) || t->state >= TOWER_ATTACH_CLOSING) return -EPROTO;
	if (size < 3 || !(pdu[0] & 0x80U)) return -EBADMSG;	/* PDCP control: nothing for us */
	const uint32_t count = s3_lte_pdcp_count_estimate(rb->ul_count, be16(pdu), 12);
	if (count - rb->ul_count >= 2048) return -EACCES;	/* An old SN (TS 36.323 5.1.2.1.2) */
	uint8_t *ip = pdu + 2;
	int rc = cipher(t, t->as.k_up_enc, count, 0, S3_LTE_NAS_DIR_UL, ip, size - 2);
	if (rc) return rc;
	if (size >= 6 && ip[0] == 0x45 && be16(ip + 2) > size - 2 && be16(ip + 2) <= TOWER_SDU_BYTES - 2) return -EAGAIN;
	rb->ul_count = count + 1U;
	const size_t n = tower_answer_ip(t->net, t->who, ip, size - 2, TOWER_SDU_BYTES - 2), all = t->waiting + 2 + n;
	if (!n) return 0;
	if (rank(ip) == 2 && all > TOWER_REFUSAL_BYTES) return 0;
	put16(pdu, (unsigned)n);
	t->waiting = (uint16_t)all;
	while (t->waiting > TOWER_QUEUE_BYTES) (void)take(t, true, NULL);
	return 0;
}

/* RLC and MAC */

struct delivery {
	struct tower_link *t;
	uint8_t lcid;
	int rc;
};

static void deliver(void *context, const uint8_t *sdu, size_t size)
{
	struct delivery *d = context;
	struct tower_link *t = d->t;
	uint8_t *pdu = work(t);
	if (size > TOWER_SDU_BYTES) {
		d->rc = -EMSGSIZE;
		return;
	}
	memcpy(pdu, sdu, size);
	d->rc = d->lcid == TOWER_DRB_LCID ? ul_drb(t, pdu, size) : ul_srb(t, d->lcid, pdu, size);
	if (t->state == TOWER_ATTACH_RECONF && t->done == (done_reconf | done_attach)) t->state = TOWER_ATTACH_ACTIVE;
	if (d->lcid != TOWER_DRB_LCID) wipe(pdu, size);
}

static int ul_rlc(struct tower_link *t, uint8_t lcid, const uint8_t *pdu, size_t size)
{
	if (lcid < srb1 || lcid > TOWER_DRB_LCID || size == 0) return -EPROTO;
	if (s3_lte_rlc_is_data(pdu, size)) {
		struct delivery d = {.t = t, .lcid = lcid};
		struct s3_lte_rlc_am_rx *rx = &t->rb[lcid - 1].rx;
		int rc = s3_lte_rlc_am_rx_pdu(rx, pdu, size, deliver, &d);
		/* Uplink blocks come in order, so a PDU ahead of VR(R) shows a loss: the STATUS goes at once, not at the next
		 * poll, and names what is missing below that PDU even when there was no room to keep it. */
		const unsigned ahead = size >= 2 ? (be16(pdu) - rx->vr_r) & 1023U : 0;
		if (rc >= 0 && ahead && ahead < 512) {
			if (ahead >= rx->vr_h) rx->vr_h = ahead < S3_LTE_RLC_RX_WINDOW ? (uint8_t)(ahead + 1) : S3_LTE_RLC_RX_WINDOW;
			rx->status_needed = true;
		}
		if (rc < 0 || d.rc) return rc < 0 ? rc : d.rc;
		/* The start of a long packet, one that is never kept whole: refused by its head, the rest is dropped. */
		if (lcid == TOWER_DRB_LCID && rx->sdu_open && rx->sdu_size >= 2 + 40) {
			deliver(&d, rx->sdu, rx->sdu_size < TOWER_SDU_BYTES ? rx->sdu_size : TOWER_SDU_BYTES);
			rx->sdu_open = d.rc == -EAGAIN;
		}
		return d.rc == -EAGAIN ? 0 : d.rc;
	}
	struct s3_lte_rlc_status st;
	int rc = s3_lte_rlc_status_parse(pdu, size, &st);
	if (rc || lcid != t->tx.lcid || !t->tx.size || !t->tx.pdus) return rc;
	const unsigned acked = (st.ack_sn - t->tx.first) & 1023U;
	if (!st.nacks && acked == t->tx.pdus && t->tx.end[t->tx.pdus - 1U] == t->tx.size) {
		wipe(t->tx.sdu, t->tx.size);
		t->tx.size = 0;
	}
	for (unsigned i = 0; i < st.nacks; i++) {
		const unsigned k = (st.nack_sn[i] - t->tx.first) & 1023U;
		if (k < t->tx.pdus) t->tx.resend |= (uint16_t)(1U << k);
	}
	return 0;
}

int tower_attach_ul(struct tower_link *t, const uint8_t *mac, size_t size)
{
	/* PHR, C-RNTI, truncated, short and long BSR, padding (TS 36.321 6.1.3). */
	static const uint8_t control[6] = {1, 2, 1, 1, 3, 0};
	struct { uint8_t lcid; size_t n; } sub[12];
	unsigned count = 0;
	size_t at = 0;
	uint8_t head;
	if (!t || !t->net || !mac) return -EINVAL;
	do {
		if (at == size || count == 12) return -EBADMSG;
		head = mac[at++];
		const uint8_t lcid = head & 0x1fU;
		size_t n = SIZE_MAX;				/* The last SDU: to the end */
		if (lcid >= 26) n = control[lcid - 26];
		else if (lcid > 10) return -EBADMSG;
		else if (head & 0x20U) {
			if (at + 2 > size) return -EBADMSG;
			n = mac[at++];
			if (n & 0x80U) n = (n & 0x7fU) << 8 | mac[at++];
		}
		sub[count].lcid = lcid;
		sub[count++].n = n;
	} while (head & 0x20U);
	int rc = 0;
	for (unsigned i = 0; i < count; i++) {
		const size_t n = sub[i].n == SIZE_MAX ? size - at : sub[i].n;
		if (n > size - at) return -EBADMSG;
		int one = sub[i].lcid <= 10 ? ul_rlc(t, sub[i].lcid, mac + at, n) : 0;
		if (one) rc = one;
		at += n;
	}
	return rc;
}

int tower_attach_dl(struct tower_link *t, uint8_t *mac, size_t size)
{
	enum { am = 2 };
	if (!t || !mac || size < 16) return -EINVAL;
#ifdef TOWER_HOST	/* The PC's next packet for this phone, when nothing else waits */
	if (!t->waiting && !t->tx.size && t->state == TOWER_ATTACH_ACTIVE) {
		uint8_t ue[4];
		ue_address(t->net, t->who, ue);
		const size_t n = tower_host_down(ue, t->queue + 2, TOWER_SDU_BYTES - 2);
		put16(t->queue, (unsigned)n);
		t->waiting = n ? (uint16_t)(2 + n) : 0;
	}
#endif
	uint8_t *rlc = work(t), lcid = 0;
	size_t room = size - (size > 130 ? 4 : 3);		/* tower_mac_dl_srb1's subheaders */
	if (room > TOWER_SDU_BYTES) room = TOWER_SDU_BYTES;
	int n = 0;
	while (lcid < TOWER_DRB_LCID && !n) {
		struct s3_lte_rlc_am_rx *rx = &t->rb[lcid++].rx;
		if (rx->status_needed) n = s3_lte_rlc_am_status(rx, rlc, room);
		if (n > 0) rx->status_needed = false;
	}
	if (!n && !t->tx.size) n = send_next(t);
	if (n < 0) return n;
	if (!n && t->tx.size) {
		/* A NACKed PDU as it was, else the next piece of the SDU. */
		unsigned k = 0;
		while (k < t->tx.pdus && !(t->tx.resend >> k & 1U)) k++;
		const size_t from = k ? t->tx.end[k - 1] : 0;
		size_t to = from + room - am;
		if (to > t->tx.size) to = t->tx.size;
		if (from == t->tx.size) return 0;
		if (k == TOWER_TX_PDUS || (k < t->tx.pdus && to < t->tx.end[k])) return -ENOSPC;
		lcid = t->tx.lcid;
		if (k == t->tx.pdus) {
			t->tx.end[t->tx.pdus++] = (uint16_t)to;
			t->rb[lcid - 1].tx_sn = (t->rb[lcid - 1].tx_sn + 1U) & 1023U;
		}
		to = t->tx.end[k];
		t->tx.resend &= (uint16_t)~(1U << k);
		/* Poll on whatever empties the buffers (TS 36.322 5.2.2). */
		n = tower_rlc_amd((t->tx.first + k) & 1023U, !t->tx.resend && t->tx.end[t->tx.pdus - 1U] == t->tx.size, t->tx.sdu + from, to - from, rlc, room);
		rlc[0] |= (from ? 0x10U : 0) | (to < t->tx.size ? 0x08U : 0);	/* FI */
	}
	if (n <= 0) return n;
	n = tower_mac_dl_srb1(rlc, (size_t)n, size, mac);
	mac[0] = 0x20U | lcid;
	return n;
}

bool tower_attach_retry(struct tower_link *t)
{
	if (!t || !t->tx.size) return false;
	if (t->tx.pdus && t->tx.end[t->tx.pdus - 1U] == t->tx.size) t->tx.resend |= (uint16_t)(1U << (t->tx.pdus - 1U));
	return true;
}

void tower_attach_init(struct tower_link *t, const struct tower_net *net, uint16_t ul_sn, uint16_t dl_sn,
		       uint32_t ul_count, uint32_t dl_count)
{
	wipe(t, sizeof(*t));
	t->net = net;
	t->rb[0] = (struct tower_bearer){.rx.vr_r = ul_sn, .tx_sn = dl_sn, .ul_count = ul_count, .dl_count = dl_count};
}
