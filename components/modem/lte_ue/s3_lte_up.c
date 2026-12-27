/* SPDX-License-Identifier: AGPL-3.0-or-later */
#include "s3_lte_up.h"

#include <errno.h>
#include <limits.h>
#include <string.h>

_Static_assert(offsetof(struct s3_lte_udp, dst) == offsetof(struct s3_lte_udp, src) + 4, "src, dst");

static __attribute__((noinline)) uint16_t get16(const uint8_t *p)
{
	return (uint16_t)(p[0] << 8 | p[1]);
}

static __attribute__((noinline)) void put16(uint8_t *p, unsigned v)
{
	p[0] = (uint8_t)(v >> 8);
	p[1] = (uint8_t)v;
}

/* IPv4 / UDP */

static uint32_t inet_sum(const uint8_t *data, size_t size, uint32_t sum)
{
	for (size_t i = 0; i + 1 < size; i += 2) sum += get16(data + i);
	if (size & 1U) sum += (uint32_t)data[size - 1] << 8;
	return sum;
}

uint16_t s3_lte_inet_checksum(const uint8_t *data, size_t size, uint32_t initial)
{
	uint32_t sum = inet_sum(data, size, initial);
	while (sum >> 16) sum = (sum & 0xffffU) + (sum >> 16);
	return (uint16_t)~sum;
}

/* UDP pseudo-header (RFC 768). */
static uint32_t pseudo_sum(const uint8_t src[4], const uint8_t dst[4], size_t udp_size)
{
	return get16(src) + get16(src + 2) + get16(dst) + get16(dst + 2) + S3_LTE_IP_PROTO_UDP +
	       (uint32_t)udp_size;
}

int s3_lte_udp_build(const uint8_t src[4], const uint8_t dst[4], uint16_t sport, uint16_t dport,
		     uint16_t ip_id, size_t payload_size, uint8_t *out, size_t capacity)
{
	enum { headers = S3_LTE_IPV4_HEADER + S3_LTE_UDP_HEADER };
	if (capacity < headers + payload_size) return -ENOSPC;
	size_t total = headers + payload_size, udp_size = S3_LTE_UDP_HEADER + payload_size;

	static const uint8_t ipv4[12] = {0x45, 0, 0, 0, 0, 0, 0x40, 0, 64, S3_LTE_IP_PROTO_UDP};
	uint8_t *ip = out;
	memcpy(ip, ipv4, sizeof(ipv4));
	put16(ip + 2, (unsigned)total);
	put16(ip + 4, ip_id);
	memcpy(ip + 12, src, 4);
	memcpy(ip + 16, dst, 4);
	put16(ip + 10, s3_lte_inet_checksum(ip, S3_LTE_IPV4_HEADER, 0));

	uint8_t *udp = ip + S3_LTE_IPV4_HEADER;
	put16(udp, sport);
	put16(udp + 2, dport);
	put16(udp + 4, (unsigned)udp_size);
	put16(udp + 6, 0);
	uint16_t check = s3_lte_inet_checksum(udp, udp_size, pseudo_sum(src, dst, udp_size));
	put16(udp + 6, check ? check : 0xffffU);	/* 0 means "no checksum" */
	return (int)total;
}

int s3_lte_udp_parse(const uint8_t *ip, size_t size, struct s3_lte_udp *out)
{
	*out = (struct s3_lte_udp){0};
	if (size < 1 || (ip[0] >> 4) != 4) return -EPROTONOSUPPORT;
	size_t ihl = (size_t)(ip[0] & 0x0fU) * 4U;
	size_t total = size >= S3_LTE_IPV4_HEADER ? get16(ip + 2) : 0;
	if (ihl < S3_LTE_IPV4_HEADER || total < ihl || total > size ||
	    s3_lte_inet_checksum(ip, ihl, 0) != 0) {
		return -EBADMSG;
	}
	if (ip[9] != S3_LTE_IP_PROTO_UDP) return -EPROTONOSUPPORT;
	if (get16(ip + 6) & 0x3fffU) return -ENOTSUP;	/* MF or a fragment offset */
	memcpy(out->src, ip + 12, 8);	/* Source and destination */

	const uint8_t *udp = ip + ihl;
	size_t length = total - ihl >= S3_LTE_UDP_HEADER ? get16(udp + 4) : 0;
	if (length < S3_LTE_UDP_HEADER || length > total - ihl) return -EBADMSG;
	if (get16(udp + 6) != 0) {
		if (s3_lte_inet_checksum(udp, length, pseudo_sum(out->src, out->dst, length)) != 0) return -EBADMSG;
	}
	out->sport = get16(udp);
	out->dport = get16(udp + 2);
	out->payload = udp + S3_LTE_UDP_HEADER;
	out->size = (uint16_t)(length - S3_LTE_UDP_HEADER);
	return 0;
}

/* DNS */

int s3_lte_dns_query(uint16_t id, const char *name, uint16_t qtype, uint8_t *out,
		     size_t capacity)
{
	size_t length = strlen(name);
	/* Labels plus length octets and the root: length + 2 octets, at most 255. */
	if (length == 0 || length > 253) return -EINVAL;
	size_t total = S3_LTE_DNS_HEADER + length + 2 + 4;
	if (capacity < total) return -ENOSPC;

	put16(out, id);
	put16(out + 2, 0x0100);	/* QR 0, opcode 0 (query), RD */
	put16(out + 4, 1);	/* QDCOUNT */
	memset(out + 6, 0, 6);	/* ANCOUNT, NSCOUNT, ARCOUNT */
	uint8_t *at = out + S3_LTE_DNS_HEADER;
	const char *label = name;
	for (;;) {
		const char *dot = strchr(label, '.');
		size_t n = dot ? (size_t)(dot - label) : strlen(label);
		if (n == 0 || n > 63) return -EINVAL;
		*at++ = (uint8_t)n;
		memcpy(at, label, n);
		at += n;
		if (!dot) break;
		label = dot + 1;
	}
	*at++ = 0;
	put16(at, qtype);
	put16(at + 2, S3_LTE_DNS_CLASS_IN);
	return (int)total;
}

static int dns_skip_name(const uint8_t *msg, size_t size, size_t *at)
{
	size_t pos = *at;
	for (unsigned labels = 0; labels < 128; labels++) {
		if (pos >= size) return -EBADMSG;
		uint8_t n = msg[pos];
		if ((n & 0xc0U) == 0xc0U) {	/* Pointer: the name ends here. */
			if (pos + 2 > size) return -EBADMSG;
			*at = pos + 2;
			return 0;
		}
		if (n & 0xc0U) return -EBADMSG;	/* Extended label types */
		pos += 1U + n;
		if (n == 0) {
			*at = pos;
			return 0;
		}
	}
	return -EBADMSG;
}

int s3_lte_dns_parse(const uint8_t *msg, size_t size, struct s3_lte_dns_reply *out)
{
	*out = (struct s3_lte_dns_reply){0};
	if (size < S3_LTE_DNS_HEADER || !(msg[2] & 0x80U)) return -EBADMSG;
	out->id = get16(msg);
	out->answers = get16(msg + 6);
	size_t at = S3_LTE_DNS_HEADER;
	for (unsigned i = get16(msg + 4); i > 0; i--) {
		if (dns_skip_name(msg, size, &at) || at + 4 > size) return -EBADMSG;
		at += 4;
	}
	for (unsigned i = 0; i < out->answers; i++) {
		if (dns_skip_name(msg, size, &at) || at + 10 > size) return -ENODATA;
		uint16_t type = get16(msg + at), class = get16(msg + at + 2);
		size_t rdlength = get16(msg + at + 8);
		at += 10;
		if (at + rdlength > size) return -ENODATA;
		if (out->a_count < S3_LTE_DNS_MAX_A && type == S3_LTE_DNS_TYPE_A &&
		    class == S3_LTE_DNS_CLASS_IN && rdlength == 4) {
			memcpy(out->a[out->a_count++], msg + at, 4);
		}
		at += rdlength;
	}
	return 0;
}

/* PDCP */

int s3_lte_pdcp_drb_protect(const struct s3_lte_as_sec *as, uint8_t bearer, uint8_t direction,
			    uint32_t count, uint8_t *pdu, size_t size)
{
	if (as->state != S3_LTE_AS_SEC_ACTIVE) return -EKEYREJECTED;	/* never with wiped keys, nor in clear */
	pdu[0] = (uint8_t)(0x80U | ((count >> 8) & 0x0fU));	/* D/C = data, R R R, SN */
	pdu[1] = (uint8_t)count;
	if (as->eea != S3_LTE_EEA2) return 0;
	return s3_lte_eea2(as->k_up_enc, count, bearer, direction, pdu + S3_LTE_PDCP_DRB_HEADER,
			   (size - S3_LTE_PDCP_DRB_HEADER) * 8U, pdu + S3_LTE_PDCP_DRB_HEADER);
}

/* One DNS round trip */

int s3_lte_up_start(struct s3_lte_up *up, const struct s3_lte_bearer *bearer,
		    const struct s3_lte_as_sec *as)
{
	memset(up, 0, sizeof(*up));
	up->rx.sent_ack_sn = -1;
	const uint8_t need = S3_LTE_BEARER_ACCEPTED | S3_LTE_BEARER_IPV4 | S3_LTE_BEARER_DNS;
	const struct s3_lte_drb *drb = &bearer->drb;
	if ((bearer->flags & need) != need || drb->parsed != 1 || drb->drb_id < 1 ||
	    drb->drb_id > 32 || drb->lcid < 3 || drb->lcid > 10) {
		return -ENODATA;
	}
	if (drb->rlc_mode != S3_LTE_RLC_AM || drb->pdcp_sn_bits != S3_LTE_PDCP_DRB_SN_BITS) return -ENOTSUP;
	if (as->state != S3_LTE_AS_SEC_ACTIVE || (as->eea != S3_LTE_EEA0 && as->eea != S3_LTE_EEA2)) return -ENOTSUP;
	up->lcid = drb->lcid;
	/* An LCID outside every LCG is reported under LCG 0. */
	up->lcg = drb->lcg <= 3 ? drb->lcg : 0;
	up->bearer = (uint8_t)(drb->drb_id - 1U);
	memcpy(up->ue_ip, bearer->ipv4, 4);
	memcpy(up->dns_ip, bearer->dns, 4);
	return 0;
}

/* The IP packet of a DNS query (S3_LTE_UP_UL_BYTES - 2 at most) into ip. Returns its length or -errno. */
static int up_dns(struct s3_lte_up *up, const char *name, uint16_t id, uint16_t ip_id, uint8_t *ip)
{
	enum { dns_at = S3_LTE_IPV4_HEADER + S3_LTE_UDP_HEADER, capacity = S3_LTE_UP_UL_BYTES - S3_LTE_PDCP_DRB_HEADER };
	const int dns = s3_lte_dns_query(id, name, S3_LTE_DNS_TYPE_A, ip + dns_at, capacity - dns_at);
	return dns < 0 ? dns : s3_lte_udp_build(up->ue_ip, up->dns_ip, up->sport, S3_LTE_DNS_PORT, ip_id, (size_t)dns, ip, capacity);
}

int s3_lte_up_dns_query(struct s3_lte_up *up, const struct s3_lte_as_sec *as, const char *name,
			uint16_t id, uint16_t sport, uint16_t ip_id)
{
	uint8_t *const ip = up->ul_pdu + S3_LTE_PDCP_DRB_HEADER;
	up->dns_id = id;
	up->sport = sport;
	const int n = up_dns(up, name, id, ip_id, ip);
	return n < 0 ? n : s3_lte_up_ip_first(up, as, up->ul_pdu, sizeof(up->ul_pdu), ip, (size_t)n);
}

int s3_lte_up_dns_next(struct s3_lte_up *up, const struct s3_lte_as_sec *as, uint8_t *slot)
{
	uint8_t *const ip = slot + S3_LTE_PDCP_DRB_HEADER;
	const unsigned k = up->query + 1U;
	const int n = up_dns(up, S3_LTE_UP_DNS_NAME, (uint16_t)(up->dns_id + k), (uint16_t)(up->ul_count * 7919U), ip);
	return n < 0 ? n : s3_lte_up_ip_next(up, as, slot, S3_LTE_UP_UL_BYTES, ip, (size_t)n, k);
}

/* The resend record of packet k keeps packet k - 1's PDUs, drops packet k - 2's; start[] and base are uint8_t. */
_Static_assert(2 * S3_LTE_UP_UL_BYTES < 256, "two query SDUs exceed retx offsets");

static int up_ip_build(struct s3_lte_up *up, const struct s3_lte_as_sec *as, uint8_t *pdu, size_t capacity,
		       const uint8_t *ip, size_t size);

int s3_lte_up_ip_next(struct s3_lte_up *up, const struct s3_lte_as_sec *as, uint8_t *slot, size_t capacity,
		      const uint8_t *ip, size_t size, unsigned k)
{
	struct s3_lte_srb1_tx *tx = &up->tx;
	if (up->state == S3_LTE_UP_IDLE || k != up->query + 1U || k >= S3_LTE_UP_QUERIES_MAX || tx->lcid != up->lcid) return -EINVAL;
	if (tx->submitted < tx->length) return -EBUSY;
	const int n = up_ip_build(up, as, slot, capacity, ip, size);
	if (n < 0) return n;
	(void)s3_lte_srb1_requeue(tx, 1U);	/* open blocks go to RLC retransmission */
	if (up->retx.enabled) s3_lte_rlc_retx_carry(&up->retx, tx->next_sequence, tx->pdcp, (unsigned)tx->length);
	s3_lte_srb1_load(tx, slot, (size_t)n);
	up->query = (uint8_t)k;
	up->state = S3_LTE_UP_QUERY;
	up->watch = up->polls = 0;
	up->query_end = 0;
	up->rx.expect = false;
	up->rx.expect_n = 0;
	up->heard_pdus = up->rx.pdus;
	up->heard_status = up->status_pdus;
	return n;
}

void s3_lte_up_resend_start(struct s3_lte_up *up)
{
	up->retx = (struct s3_lte_rlc_retx){.enabled = true, .first_sn = up->tx.next_sequence};
	up->tx.retx = &up->retx;
}

void s3_lte_up_watch(struct s3_lte_up *up, unsigned query_end)
{
	up->watch = 1;
	up->query_end = (uint16_t)query_end;
	if (up->tx.submitted >= up->tx.length) (void)s3_lte_srb1_requeue(&up->tx, 1U);
}

bool s3_lte_up_hold(const struct s3_lte_up *up, unsigned delta, unsigned next)
{
	const struct s3_lte_up_rlc_rx *rx = &up->rx;
	const unsigned end = up->query_end;
	if (!s3_lte_up_watching(up) || (next && delta >= next)) return false;
	if (up->query) return delta < end + (unsigned)S3_LTE_SESSION_REPLY_MS;
	if (delta >= end + (unsigned)S3_LTE_UP_HOLD_MAX_MS) return false;
	return delta < end + (unsigned)S3_LTE_UP_HOLD_MS || rx->partial || rx->high != rx->vr_r ||
	       (rx->nack_at && delta < rx->nack_at + (unsigned)S3_LTE_UP_HOLD_NACK_MS);
}

bool s3_lte_up_hole_hold(const struct s3_lte_up *up, unsigned delta, unsigned hole_at)
{
	return hole_at && !up->query && s3_lte_up_watching(up) && s3_lte_up_hole(up) &&
	       delta < hole_at + (unsigned)S3_LTE_UP_HOLE_MS;
}

bool s3_lte_up_knock_held(const struct s3_lte_up *up, unsigned delta, unsigned hole_at, unsigned ta_deadline,
			  unsigned send_ms)
{
	const unsigned margin = send_ms > (unsigned)S3_LTE_UP_TA_MARGIN_MS ? send_ms : (unsigned)S3_LTE_UP_TA_MARGIN_MS;
	return s3_lte_up_hole_hold(up, delta, hole_at) && (!ta_deadline || delta + margin < ta_deadline);
}

/* A hole was named a moment ago (S3_LTE_UP_NACK_MS): not again yet. A cell counts the NACKs of a PDU, and after some (maxRetxThreshold)
 * it gives the whole bearer up, both ways, while signalling goes on. */
static bool up_told(const struct s3_lte_up_rlc_rx *rx, unsigned delta)
{
	return rx->nack_at && delta < rx->nack_at + (unsigned)S3_LTE_UP_NACK_MS;
}

bool s3_lte_up_status_due(const struct s3_lte_up *up, unsigned delta)
{
	const struct s3_lte_up_rlc_rx *rx = &up->rx;
	return rx->status_needed ||
	       (s3_lte_up_watching(up) && !up_told(rx, delta) &&
		(rx->partial || (rx->expect && delta >= rx->expect_at + (unsigned)S3_LTE_UP_EXPECT_MS) ||
		 (up->held && rx->sdu_open && delta >= rx->open_at + (unsigned)S3_LTE_UP_OPEN_MS)));
}

int s3_lte_up_poll(struct s3_lte_up *up, unsigned delta)
{
	struct s3_lte_rlc_retx *r = &up->retx;
	if (!s3_lte_up_watching(up) || !r->enabled || !r->pdus || r->queued || up->status_pdus != up->heard_status ||
	    up->rx.pdus != up->heard_pdus || up->polls >= S3_LTE_UP_POLLS ||
	    delta < up->query_end + S3_LTE_UP_POLL_MS + up->polls * (unsigned)S3_LTE_UP_POLL_EVERY_MS) {
		return -EALREADY;
	}
	const unsigned k = r->pdus - 1U;
	if (s3_lte_rlc_retx_queue(r, (r->first_sn + k) & 1023U, k, 0, r->start[k + 1] - r->start[k], true) <= 0) return -EALREADY;
	up->polls++;
	return 0;
}

int s3_lte_up_poll_again(struct s3_lte_up *up)
{
	struct s3_lte_rlc_retx *r = &up->retx;
	if (!r->pdus || r->queued || up->tx.submitted < up->tx.length || up->acked_sn == up->tx.next_sequence) return -EALREADY;
	const unsigned open = (up->acked_sn - r->first_sn) & 1023U, k = open < r->pdus ? open : r->pdus - 1U;
	return s3_lte_rlc_retx_queue(r, (r->first_sn + k) & 1023U, k, 0, r->start[k + 1] - r->start[k], true) > 0 ? 0 : -EALREADY;
}

bool s3_lte_up_room(const struct s3_lte_up *up)
{
	const struct s3_lte_rlc_retx *r = &up->retx;
	unsigned k = 0;
	while (k < r->pdus && r->start[k] < r->base) k++;	/* the last packet's first PDU */
	return ((up->acked_sn - r->first_sn - k) & 1023U) < S3_LTE_RLC_SN_MOD / 2U;
}

void s3_lte_up_swap_tx(struct s3_lte_up *up, struct s3_lte_srb1_tx *tx)
{
	uint8_t *a = (uint8_t *)&up->tx, *b = (uint8_t *)tx;
	for (size_t i = 0; i < sizeof(*tx); i++) {
		uint8_t t = a[i];
		a[i] = b[i];
		b[i] = t;
	}
}

/* Hold mode: any IP packet each way */

static s3_lte_up_sink_fn up_sink;
static void *up_sink_arg;

void s3_lte_up_set_sink(s3_lte_up_sink_fn sink, void *arg)
{
	up_sink = sink;
	up_sink_arg = arg;
}

/* Every DL IP packet goes to the sink; the first after packet k marks k answered. Returns 1 when it answered. */
static int up_sink_take(struct s3_lte_up *up, const uint8_t *ip, size_t size)
{
	up_sink(up_sink_arg, ip, size);
	if (up->state != S3_LTE_UP_QUERY) return 0;
	up->state = S3_LTE_UP_ANSWERED;
	up->answered |= 1UL << up->query;
	return 1;
}

static int up_ip_build(struct s3_lte_up *up, const struct s3_lte_as_sec *as, uint8_t *pdu, size_t capacity,
		       const uint8_t *ip, size_t size)
{
	if (!size || size + S3_LTE_PDCP_DRB_HEADER > capacity || size + S3_LTE_PDCP_DRB_HEADER > UINT8_MAX) {
		return -EMSGSIZE;
	}
	if (pdu + S3_LTE_PDCP_DRB_HEADER != ip) memmove(pdu + S3_LTE_PDCP_DRB_HEADER, ip, size);
	size += S3_LTE_PDCP_DRB_HEADER;
	int rc = s3_lte_pdcp_drb_protect(as, up->bearer, S3_LTE_NAS_DIR_UL, up->ul_count, pdu, size);
	if (rc) return rc;
	up->ul_count++;
	return (int)size;
}

int s3_lte_up_ip_first(struct s3_lte_up *up, const struct s3_lte_as_sec *as, uint8_t *pdu, size_t capacity,
		       const uint8_t *ip, size_t size)
{
	if (!up->lcid) return -EINVAL;
	const int n = up_ip_build(up, as, pdu, capacity, ip, size);
	if (n < 0) return n;

	up->state = S3_LTE_UP_QUERY;
	const uint16_t sequence = up->tx.next_sequence;
	up->tx = (struct s3_lte_srb1_tx){
		.next_sequence = sequence, .logical_channel_group = up->lcg, .lcid = up->lcid,
	};
	return n;
}

/* A complete PDCP SDU in up->sdu. */
static int up_deliver(struct s3_lte_up *up, const struct s3_lte_as_sec *as, size_t full_size)
{
	enum { ip_at = S3_LTE_PDCP_DRB_HEADER };
	/* Longer than the buffer, too short, or a PDCP control PDU (status report) */
	if (full_size > sizeof(up->sdu) || full_size <= ip_at || !(up->sdu[0] & 0x80U)) return 0;
	unsigned sn = (up->sdu[0] & 0x0fU) << 8 | up->sdu[1];
	uint32_t count = s3_lte_pdcp_count_estimate(up->dl_count, sn, S3_LTE_PDCP_DRB_SN_BITS);
	if (s3_lte_pdcp_drb_protect(as, up->bearer, S3_LTE_NAS_DIR_DL, count, up->sdu, full_size)) return 0;
	up->dl_count = count + 1U;
	uint8_t *ip = up->sdu + ip_at;
	size_t ip_size = full_size - ip_at;
	if (up_sink) return up_sink_take(up, ip, ip_size);
	struct s3_lte_udp udp;
	struct s3_lte_dns_reply dns;
	if (s3_lte_udp_parse(ip, ip_size, &udp) || udp.sport != S3_LTE_DNS_PORT || udp.dport != up->sport ||
	    memcmp(udp.dst, up->ue_ip, 4) != 0 || s3_lte_dns_parse(udp.payload, udp.size, &dns)) return 0;
	/* Query k's answer (DNS ID of query 0 + k): bit k of answered. */
	const unsigned k = (uint16_t)(dns.id - up->dns_id);
	if (k > up->query) return 0;
	if (k == up->query ? up->state == S3_LTE_UP_ANSWERED : (up->answered >> k) & 1U) return 0;
	up->answered |= 1UL << k;
	if (k == up->query) up->state = S3_LTE_UP_ANSWERED;
	if (k) return 1;	/* up->reply stays query 0's */
	memcpy(up->reply.src, udp.src, 4);
	up->reply.dns = dns;
	return 1;
}

/* SN VR(R), whole or a segment: its bytes in order from seg_so. Returns 1 when it completed our answer. */
static int up_rx_in_order(struct s3_lte_up *up, const struct s3_lte_as_sec *as, struct s3_lte_rlc_amd *amd,
			  unsigned delta)
{
	struct s3_lte_up_rlc_rx *rx = &up->rx;
	size_t end = amd->so + amd->size;
	if (amd->so > rx->seg_so || end <= rx->seg_so) return 0;
	s3_lte_rlc_amd_trim(amd, rx->seg_so - amd->so);
	if (amd->lsf) {
		const bool heard = rx->high != rx->vr_r;	/* an SN ahead of VR(R) was heard */
		rx->vr_r = (amd->sn + 1U) % S3_LTE_RLC_SN_MOD;
		rx->seg_so = 0;
		rx->partial = up->store && heard && rx->high == rx->vr_r;
		if (((rx->high - rx->vr_r) & 1023U) >= S3_LTE_RLC_SN_MOD / 2U) rx->high = rx->vr_r;
	} else {
		rx->seg_so = (uint16_t)end;
	}

	const uint8_t *data = amd->data;
	size_t left = amd->size;
	int answered = 0;
	for (unsigned i = 0; i <= amd->lis; i++) {
		size_t length = i < amd->lis ? amd->li[i] : left;
		bool starts = i > 0 || !(amd->fi & 2U);
		bool ends = i < amd->lis || !(amd->fi & 1U);
		if (starts) {
			rx->sdu_open = true;
			rx->sdu_size = 0;
		}
		if (rx->sdu_open) {
			size_t room = rx->sdu_size < sizeof(up->sdu) ? sizeof(up->sdu) - rx->sdu_size : 0;
			memcpy(up->sdu + rx->sdu_size, data, length < room ? length : room);
			rx->sdu_size = (uint16_t)(rx->sdu_size + length);
			if (ends) {
				rx->sdu_open = false;
				if (up_deliver(up, as, rx->sdu_size) == 1) answered = 1;
			}
		}
		data += length;
		left -= length;
	}
	if (rx->sdu_open) rx->open_at = (uint16_t)delta;
	return answered;
}

/* The DL receive store: piece records and a packed byte pool */

static void up_free(struct s3_lte_up_store *s, struct s3_lte_up_held *h)
{
	const unsigned at = h->at, n = h->size;
	memmove(s->pool + at, s->pool + at + n, s->used - at - n);
	s->used = (uint16_t)(s->used - n);
	h->size = 0;
	for (unsigned i = 0; i < S3_LTE_UP_HELD; i++) {
		struct s3_lte_up_held *o = &s->slot[i];
		if (o->size && o->at > at) o->at = (uint16_t)(o->at - n);
	}
}

/* The first byte of SN sn at or after pos no held piece has; *last: held pieces reach the PDU's end. */
static unsigned up_have_to(const struct s3_lte_up *up, unsigned sn, unsigned pos, bool *last)
{
	*last = false;
	for (unsigned i = 0; up->store && i < S3_LTE_UP_HELD; i++) {
		const struct s3_lte_up_held *h = &up->store->slot[i];
		if (!h->size || h->sn != sn || h->so > pos || h->end <= pos) continue;
		pos = h->end;
		if (h->lsf) {
			*last = true;
			break;
		}
		i = UINT_MAX;	/* Further: look at every piece again. */
	}
	return pos;
}

/* The next missing byte range of SN sn from *pos (*end S3_LTE_RLC_SO_END: to the PDU's end). false: none. */
static bool up_missing(const struct s3_lte_up *up, unsigned sn, unsigned *pos, unsigned *first, unsigned *end)
{
	bool last;
	if (*pos > S3_LTE_RLC_SO_END) return false;
	unsigned next = S3_LTE_RLC_SO_END + 1U;
	*first = up_have_to(up, sn, *pos, &last);
	if (last) return false;
	for (unsigned i = 0; up->store && i < S3_LTE_UP_HELD; i++) {
		const struct s3_lte_up_held *h = &up->store->slot[i];
		if (h->size && h->sn == sn && h->so > *first && h->so < next) next = h->so;
	}
	*end = next - 1U;
	*pos = next;
	return true;
}

/* Keep a PDU or segment ahead of VR(R) (or past a byte gap) when there is room. */
static void up_keep(struct s3_lte_up *up, const struct s3_lte_rlc_amd *amd, const uint8_t *pdu, size_t size)
{
	struct s3_lte_up_store *s = up->store;
	const unsigned so = amd->so, end = so + (unsigned)amd->size;
	bool last;
	if (!s) return;
	if (up_have_to(up, amd->sn, so, &last) >= end ? last || !amd->lsf : last) return;
	unsigned records = 0, bytes = s->used;
	for (unsigned i = 0; i < S3_LTE_UP_HELD; i++) {
		const struct s3_lte_up_held *h = &s->slot[i];
		if (!h->size) continue;
		if (h->sn == amd->sn && h->so >= so && h->end <= end && (amd->lsf || !h->lsf)) bytes -= h->size;
		else records++;
	}
	if (records >= S3_LTE_UP_HELD || bytes + size > sizeof(s->pool)) return;
	struct s3_lte_up_held *to = NULL;
	for (unsigned i = S3_LTE_UP_HELD; i-- > 0;) {
		struct s3_lte_up_held *h = &s->slot[i];
		if (h->size && h->sn == amd->sn && h->so >= so && h->end <= end && (amd->lsf || !h->lsf)) up_free(s, h);
		if (!h->size) to = h;
	}
	*to = (struct s3_lte_up_held){.sn = amd->sn, .size = (uint16_t)size, .at = s->used, .so = (uint16_t)so,
				      .end = (uint16_t)end, .lsf = amd->lsf};
	memcpy(s->pool + s->used, pdu, size);
	s->used = (uint16_t)(s->used + size);
}

/* Deliver held pieces VR(R) has reached, in order; free pieces behind. Returns 1 when one completed our answer. */
static int up_drain(struct s3_lte_up *up, const struct s3_lte_as_sec *as, unsigned delta)
{
	struct s3_lte_up_store *s = up->store;
	const struct s3_lte_up_rlc_rx *rx = &up->rx;
	int answered = 0;
	for (unsigned i = 0; s && i < S3_LTE_UP_HELD; i++) {
		struct s3_lte_up_held *h = &s->slot[i];
		if (!h->size) continue;
		const bool now = h->sn == rx->vr_r;
		if (now ? h->end <= rx->seg_so : ((h->sn - rx->vr_r) & 1023U) >= S3_LTE_RLC_SN_MOD / 2U) {
			up_free(s, h);
			continue;
		}
		if (!now || h->so > rx->seg_so) continue;
		struct s3_lte_rlc_amd amd;
		if (s3_lte_rlc_amd_parse(s->pool + h->at, h->size, &amd) == 0) answered |= up_rx_in_order(up, as, &amd, delta);
		up_free(s, h);
		i = UINT_MAX;	/* VR(R) or seg_so moved: look at every piece again. */
	}
	return answered;
}

int s3_lte_up_rx_rlc(struct s3_lte_up *up, const struct s3_lte_as_sec *as, const uint8_t *pdu,
		     size_t size, unsigned delta)
{
	if (!s3_lte_rlc_is_data(pdu, size)) {
		struct s3_lte_rlc_status status;
		up->status_pdus++;
		if (s3_lte_rlc_status_parse(pdu, size, &status)) return 0;
		up->acked_sn = status.nacks ? status.nack_sn[0] : status.ack_sn;
		struct s3_lte_up_rlc_rx *rx = &up->rx;
		if (up->watch && !rx->expect && rx->expect_n < S3_LTE_UP_EXPECT_NACKS && rx->pdus == up->heard_pdus &&
		    !status.nacks &&
		    status.ack_sn == up->tx.next_sequence && up->tx.submitted >= up->tx.length) {
			rx->expect = true;
			rx->expect_at = (uint16_t)delta;
		}
		const unsigned at = up->retx.status_at;
		const bool copy = at && delta + 1U != at && delta + 1U < at + S3_LTE_RLC_RETX_HOLDOFF_MS;
		if (up->retx.enabled) s3_lte_rlc_retx_status(&up->retx, &status, delta);
		/* Holes: a NACK of a query no longer kept, or of a PDU whose resends are spent. */
		const struct s3_lte_rlc_retx *r = &up->retx;
		for (unsigned i = 0; i < status.nacks; i++) {
			const unsigned sn = status.nack_sn[i], behind = (r->first_sn - sn) & 1023U,
				       k = (sn - r->first_sn) & 1023U;
			const bool dropped = up->query && behind && behind < S3_LTE_RLC_SN_MOD / 2U;
			bool spent = !copy && r->enabled && k < r->pdus && r->count[k] >= S3_LTE_RLC_MAX_RETX;
			for (unsigned q = 0; q < r->queued; q++) spent &= r->queue[q].sn != sn;	/* the last one waits */
			if (!(dropped || spent) || (up->holes && sn == up->hole_sn)) continue;
			up->hole_sn = (uint16_t)sn;	/* distinct SNs: its repeats are not counted */
			if (up->holes < UINT8_MAX) up->holes++;
		}
		return 0;
	}
	struct s3_lte_rlc_amd amd;
	if (s3_lte_rlc_amd_parse(pdu, size, &amd)) return 0;
	struct s3_lte_up_rlc_rx *rx = &up->rx;
	rx->pdus++;
	rx->expect = false;
	if (amd.poll && !(rx->poll_at && amd.sn == rx->poll_sn && amd.so == rx->poll_so &&
			  delta < rx->poll_at + (unsigned)S3_LTE_UP_POLL_COPY_MS)) {
		rx->status_needed = true;
		rx->poll_sn = amd.sn;
		rx->poll_so = amd.so;
		rx->poll_at = (uint16_t)delta;
	}
	unsigned offset = (amd.sn + S3_LTE_RLC_SN_MOD - rx->vr_r) % S3_LTE_RLC_SN_MOD;
	if (offset >= S3_LTE_RLC_SN_MOD / 2U) return 0;
	/* Ahead of VR(R): the STATUS NACKs VR(R) up to the highest heard; the store may keep the PDU. */
	rx->partial = true;
	if (offset || (up->store && amd.so > rx->seg_so)) {
		if (offset > ((rx->high - rx->vr_r) & 1023U)) rx->high = amd.sn;
		if (offset < S3_LTE_RLC_RX_WINDOW) up_keep(up, &amd, pdu, size);
		return 0;
	}
	const int answered = up_rx_in_order(up, as, &amd, delta);
	return answered | up_drain(up, as, delta);
}

/* Append the NACKs of SN sn to st: missing byte ranges (exact) or the SN whole. false: does not fit. */
static bool up_nack(const struct s3_lte_up *up, struct s3_lte_rlc_status *st, unsigned sn, bool exact)
{
	unsigned pos = sn == up->rx.vr_r ? up->rx.seg_so : 0U, first, end;
	while (up_missing(up, sn, &pos, &first, &end)) {
		if (st->nacks == S3_LTE_RLC_MAX_NACKS) return false;
		const unsigned i = st->nacks++;
		st->nack_sn[i] = (uint16_t)sn;
		if (!exact) break;
		st->segment[i] = first || end != S3_LTE_RLC_SO_END;
		st->so_start[i] = (uint16_t)first;
		st->so_end[i] = (uint16_t)end;
	}
	return true;
}

int s3_lte_up_status(const struct s3_lte_up *up, uint8_t *out, size_t capacity, unsigned delta)
{
	const struct s3_lte_up_rlc_rx *rx = &up->rx;
	struct s3_lte_rlc_status status = {0};
	unsigned span = ((rx->high - rx->vr_r) & 1023U) + 1U, m = 0, n, first, end;
	/* An early NACK of a PDU perhaps never sent: not in the answer to a poll, a cell may drop such a STATUS whole. */
	if (span == 1U && !rx->partial && (rx->status_needed || (!rx->expect && !(up->held && rx->sdu_open)))) span = 0;
	if (up_told(rx, delta)) span = 0;	/* ACK_SN = VR(R) alone */
	uint16_t miss[S3_LTE_RLC_MAX_NACKS + 1];
	for (unsigned i = 0; i < span && m <= S3_LTE_RLC_MAX_NACKS; i++) {
		const unsigned sn = (rx->vr_r + i) & 1023U;
		unsigned pos = i ? 0U : rx->seg_so;
		if (up_missing(up, sn, &pos, &first, &end)) miss[m++] = (uint16_t)sn;
	}
	int len;
	for (n = m < S3_LTE_RLC_MAX_NACKS ? m : S3_LTE_RLC_MAX_NACKS;; n--) {
		status.nacks = (uint8_t)n;
		memcpy(status.nack_sn, miss, n * sizeof(miss[0]));
		status.ack_sn = n < m ? miss[n] : (uint16_t)((rx->vr_r + (m ? span : 0U)) & 1023U);
		len = s3_lte_rlc_status_encode(&status, out, capacity);
		if (len != -ENOSPC || n <= 1U) break;
	}
	if (len <= 0 || !up->store) return len;
	/* Store: missing byte ranges instead of whole SNs while that fits. */
	for (unsigned exact = 0, k = 0; k < n; k++) {
		struct s3_lte_rlc_status st = {.ack_sn = status.ack_sn};
		bool fits = true;
		for (unsigned i = 0; i < n && fits; i++) fits = up_nack(up, &st, miss[i], ((exact | 1U << k) >> i) & 1U);
		const int exact_len = fits ? s3_lte_rlc_status_encode(&st, out, capacity) : -ENOSPC;
		if (exact_len <= 0) continue;
		len = exact_len;
		exact |= 1U << k;
	}
	return len;
}

void s3_lte_up_status_sent(struct s3_lte_up *up, const uint8_t *pdu, size_t size, unsigned delta)
{
	struct s3_lte_rlc_status status;
	if (s3_lte_rlc_status_parse(pdu, size, &status)) return;
	struct s3_lte_up_rlc_rx *rx = &up->rx;
	rx->status_needed = false;
	rx->sent_ack_sn = (int16_t)status.ack_sn;
	if (!status.nacks) return;
	rx->nack_at = rx->open_at = (uint16_t)delta;
	if (rx->expect) {
		rx->expect = false;
		rx->expect_n++;
	}
}

int s3_lte_up_rx_mac(struct s3_lte_up *up, const struct s3_lte_as_sec *as, const uint8_t *mac,
		     size_t size, unsigned delta)
{
	if (up->state == S3_LTE_UP_IDLE || !up->lcid) return 0;
	struct s3_lte_dl_mac demux;
	int sdus = s3_lte_dl_mac_demux(mac, size, &demux);
	if (sdus < 0) return sdus;
	int answered = 0;
	for (int i = 0; i < sdus; i++) {
		const struct s3_lte_dl_sdu *sdu = &demux.sdu[i];
		if (sdu->lcid != up->lcid || sdu->size == 0) continue;
		if (s3_lte_up_rx_rlc(up, as, sdu->bytes, sdu->size, delta) == 1) answered = 1;
	}
	return answered;
}
