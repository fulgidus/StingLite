/* SPDX-License-Identifier: AGPL-3.0-or-later */
#include "nr_link.h"

#include <errno.h>
#include <string.h>

enum { ccch48 = 52, crnti = 58, bsr_some = 59, bsr = 61, ta = 61, contention = 62, padding = 63 };	/* logical channel numbers */
enum { mac_i = 4, max_tries = 32, end_ms = 100 };

/* MAC (38.321 6.1.2) */

/* The next part of a block at *at. 1, 0: the end, -EBADMSG. */
static int mac_next(bool down, const uint8_t *mac, size_t size, size_t *at, unsigned *lcid, const uint8_t **sdu, size_t *n)
{
	/* Control elements of a fixed size, 0xff: with a length (tables 6.2.1-1, -2). From 47 on down, 52 on up. */
	static const uint8_t down_size[16] = {2, 2, 3, 0xff, 2, 2, 0xff, 0xff, 0xff, 1, 4, 1, 0, 0, 1, 6};
	static const uint8_t up_size[11] = {6, 2, 0xff, 0, 0xff, 2, 2, 1, 0xff, 1, 0xff};
	if (*at >= size) return 0;
	const uint8_t head = mac[(*at)++];
	unsigned fixed = 0xff;
	*lcid = head & 63;
	if (*lcid == padding) return 0;
	if (down && *lcid >= 47) fixed = down_size[*lcid - 47];
	if (!down && *lcid >= 52) fixed = up_size[*lcid - 52];
	if (!down && *lcid == 0) fixed = 8;
	if (fixed == 0xff) {
		if (*at + (head & 0x40 ? 2 : 1) > size) return -EBADMSG;
		fixed = mac[(*at)++];
		if (head & 0x40) fixed = fixed << 8 | mac[(*at)++];
	}
	if (fixed > size - *at) return -EBADMSG;
	*sdu = mac + *at;
	*n = fixed;
	*at += fixed;
	return 1;
}

/* Buffer sizes of the 5 bit report (table 6.1.3.1-1). */
static const uint16_t report_bytes[20] = {0, 10, 14, 20, 28, 38, 53, 74, 102, 142, 198, 276, 384, 535, 745, 1038, 1446, 2014, 2806, 3909};

static void mac_element(bool down, unsigned lcid, const uint8_t *sdu, size_t n, struct nr_mac_in *in)
{
	if (down && lcid == ta) in->ta = sdu[0] & 63;
	if (down && lcid == contention) in->identity = sdu;
	if (down ? lcid == 0 : lcid == 0 || lcid == ccch48) in->ccch = sdu, in->ccch_size = n;
	if (!down && lcid == crnti) in->crnti = sdu[0] << 8 | sdu[1];
	if (!down && (lcid == bsr || lcid == bsr_some)) in->report = (sdu[0] & 31) < 20 ? report_bytes[sdu[0] & 31] : 5446;
	if (!down && (lcid == 60 || lcid == 62)) in->report = n > 1 ? 1000 : 0;	/* the long ones: something */
}

int nr_mac_read(bool downlink, const uint8_t *mac, size_t size, struct nr_mac_in *in)
{
	unsigned lcid;
	const uint8_t *sdu;
	size_t at = 0, n;
	int rc;
	*in = (struct nr_mac_in){.ta = -1, .crnti = -1, .report = -1};
	while ((rc = mac_next(downlink, mac, size, &at, &lcid, &sdu, &n)) > 0) mac_element(downlink, lcid, sdu, n, in);
	return rc;
}

/* The stores: pieces one behind the other */

struct __attribute__((may_alias)) piece {
	uint16_t size;		/* bytes behind this head */
	uint8_t rb;
	bool last;		/* rx: ends its message. tx: the status at hand misses some of it */
	uint32_t sn;
	uint16_t from;		/* rx: its place in the message */
	uint16_t sent;		/* tx: bytes sent so far */
};
enum { head_size = sizeof(struct piece) };
static uint8_t *bytes(struct piece *p) { return (uint8_t *)(p + 1); }
static size_t span(size_t size) { return head_size + ((size + 3) & ~(size_t)3); }
#define EACH(p, store, used) struct piece *p = (struct piece *)(store); (uint8_t *)p < (store) + (used); p = (struct piece *)((uint8_t *)p + span(p->size))

static void drop(uint8_t *store, uint16_t *used, struct piece *p)
{
	const size_t n = span(p->size);
	uint8_t *at = (uint8_t *)p;
	memmove(at, at + n, (size_t)(store + *used - at) - n);
	*used = (uint16_t)(*used - n);
}

static uint32_t mask(const struct nr_rb *b, bool tx) { return (1UL << (tx ? b->cfg.rlc_tx : b->cfg.rlc_rx)) - 1; }

/* PDCP */

static unsigned clear_bytes(const struct nr_rb *b, unsigned rb, bool tx)	/* the PDCP and SDAP headers */
{
	return ((tx ? b->cfg.pdcp_tx : b->cfg.pdcp_rx) == 18 ? 3 : 2) + (rb >= NR_DRB && (tx ? b->cfg.sdap_tx : b->cfg.sdap_rx));
}

static unsigned mac_bytes(const struct nr_rb *b, unsigned rb) { return rb < NR_DRB || b->cfg.integrity ? mac_i : 0; }

uint8_t *nr_link_room(struct nr_link *l, unsigned rb, size_t *size)
{
	const struct nr_rb *b = &l->rb[rb];
	const size_t extra = head_size + clear_bytes(b, rb, true) + mac_bytes(b, rb) + 3 + (rb >= NR_DRB ? NR_SRB_ROOM : 0);
	if (!b->cfg.lcid || l->tx_used + extra >= NR_TX_BYTES) return NULL;
	size_t n = NR_TX_BYTES - l->tx_used - extra;
	if (n > NR_SDU_BYTES - 8) n = NR_SDU_BYTES - 8;
	if (*size > n) *size = n;
	return l->tx + l->tx_used + head_size + clear_bytes(b, rb, true);
}

int nr_link_commit(struct nr_link *l, unsigned rb, int size)
{
	if (size <= 0) return size;
	struct nr_rb *b = &l->rb[rb];
	const unsigned clear = clear_bytes(b, rb, true), id = b->cfg.id - 1U, dir = l->net, mi = mac_bytes(b, rb);
	const uint32_t count = b->tx_count, sn = count & ((1UL << b->cfg.pdcp_tx) - 1);
	struct piece *p = (struct piece *)(l->tx + l->tx_used);
	uint8_t *pdu = bytes(p);
	unsigned at = 0;
	if (b->cfg.pdcp_tx == 18) pdu[at++] = (uint8_t)(sn >> 16);
	pdu[at++] = (uint8_t)(sn >> 8);
	pdu[at++] = (uint8_t)sn;
	if (rb >= NR_DRB) pdu[0] |= 0x80;
	if (at < clear) pdu[at] = (uint8_t)((l->net ? 0 : 0x80) | b->cfg.qfi);	/* SDAP: data, the flow */
	const bool enc = l->secure && l->cipher_tx && l->nea == S3_LTE_EEA2;
	int rc = 0;
	if (rb != NR_SRB1 && !l->secure) return -EPROTO;	/* no keys: only what comes before security, never zeros in their place */
	if (mi && l->secure) {
		rc = nr_seal(rb >= NR_DRB ? l->k_up_int : l->k_rrc_int, enc ? rb >= NR_DRB ? l->k_up_enc : l->k_rrc_enc : NULL, count, (uint8_t)id, (uint8_t)dir, pdu, clear, (size_t)size);
	} else if (mi) {
		memset(pdu + clear + size, 0, mac_i);
	} else if (enc) {
		rc = s3_lte_eea2(l->k_up_enc, count, (uint8_t)id, (uint8_t)dir, pdu + clear, 8 * (size_t)size, pdu + clear);
	}
	if (rc) return rc;
	*p = (struct piece){.size = (uint16_t)(clear + (unsigned)size + mi), .rb = (uint8_t)rb, .sn = b->tx_sn};
	if (!b->cfg.um) b->tx_sn = (b->tx_sn + 1) & mask(b, true);
	b->tx_count++;
	l->tx_used = (uint16_t)(l->tx_used + span(p->size));
	return 0;
}

/* A whole message in l->work: checked, deciphered, handed on. */
static int pdcp_rx(struct nr_link *l, unsigned rb, size_t size)
{
	struct nr_rb *b = &l->rb[rb];
	uint8_t *pdu = l->work;
	const unsigned clear = clear_bytes(b, rb, false), id = b->cfg.id - 1U, dir = !l->net, mi = mac_bytes(b, rb);
	if (size > NR_SDU_BYTES) return -EMSGSIZE;
	if (rb >= NR_DRB && size && !(pdu[0] & 0x80)) return 0;	/* PDCP control: nothing for us */
	if (size <= clear + mi) return -EBADMSG;
	const unsigned sn = b->cfg.pdcp_rx == 18 ? (pdu[0] & 3U) << 16 | (unsigned)pdu[1] << 8 | pdu[2] : (pdu[0] & 15U) << 8 | pdu[1];
	const uint32_t count = s3_lte_pdcp_count_estimate(b->rx_count, sn, b->cfg.pdcp_rx);
	if (count - b->rx_count >= 1UL << (b->cfg.pdcp_rx - 1)) return -EACCES;	/* an old number */
	const size_t body = size - clear - mi;
	const bool dec = l->cipher_rx && l->nea == S3_LTE_EEA2;
	int rc = 0;
	if (rb != NR_SRB1 && !l->secure) return -EPROTO;
	if (mi && l->secure) {
		rc = nr_open(rb >= NR_DRB ? l->k_up_int : l->k_rrc_int, dec ? rb >= NR_DRB ? l->k_up_enc : l->k_rrc_enc : NULL, count, (uint8_t)id, (uint8_t)dir, pdu, clear, body);
	} else if (!mi && dec) {
		rc = s3_lte_eea2(l->k_up_enc, count, (uint8_t)id, (uint8_t)dir, pdu + clear, 8 * body, pdu + clear);
	}
	if (rc) return rc;
	b->rx_count = count + 1;
	return l->deliver(l->context, rb, pdu + clear, body);
}

int nr_link_check(const struct nr_link *l, unsigned rb, uint8_t *sdu, size_t size)
{
	const struct nr_rb *b = &l->rb[rb];
	const unsigned clear = clear_bytes(b, rb, false);
	return nr_open(l->k_rrc_int, NULL, b->rx_count - 1, (uint8_t)(b->cfg.id - 1), !l->net, sdu - clear, clear, size);
}

int nr_link_nas(struct nr_link *l, struct nr_nas_sec *sec, unsigned rb, uint8_t type, unsigned transaction, uint8_t *nas, size_t n)
{
	size_t room = n + 32;
	uint8_t *to = nr_link_room(l, rb, &room);
	if (!to || room < n + NR_NAS_HEADER + 4) return -EAGAIN;	/* before the count moves */
	const int size = type ? nr_nas_seal(sec, l->net, type, nas, n) : (int)n;
	return size < 0 ? size : nr_link_commit(l, rb, nr_rrc_information(!l->net, transaction, type ? nas : nas + NR_NAS_HEADER, (size_t)size, to, room));
}

/* RLC */

/* How far message sn is here without a gap, from byte `at` on; *next: where the next piece behind the gap begins (0xffff: none), *end: all is here. */
static unsigned reach(struct nr_link *l, unsigned rb, uint32_t sn, unsigned at, unsigned *next, bool *end)
{
	if (sn == l->rb[rb].rx_next && at < l->rb[rb].skip) at = l->rb[rb].skip;
	*end = false;
	for (bool on = true; on && !*end;) {
		on = false;
		*next = 0xffff;
		for (EACH(p, l->rx, l->rx_used)) {
			if (p->rb != rb || p->sn != sn) continue;
			if (p->from > at) *next = p->from < *next ? p->from : *next;
			else if (p->from + p->size >= (int)at) *end |= p->last, on |= p->from + p->size > (int)at, at = p->from + p->size > (int)at ? p->from + p->size : at;
		}
	}
	return at;
}

/* The pieces of message sn from byte `from` on go. */
static void forget(struct nr_link *l, unsigned rb, uint32_t sn, unsigned from)
{
	for (struct piece *p = (struct piece *)l->rx; (uint8_t *)p < l->rx + l->rx_used;) {
		if (p->rb == rb && p->sn == sn && p->from >= from) drop(l->rx, &l->rx_used, p);
		else p = (struct piece *)((uint8_t *)p + span(p->size));
	}
}

/* A piece of message sn into the store. No room: left out, the status asks again. The lowest message can always go on from its start: all
 * else, on the other data bearer too, leaves room for the rest of it, and data leaves some to the signalling. */
static void keep(struct nr_link *l, unsigned rb, uint32_t sn, unsigned from, const uint8_t *data, unsigned n, bool last)
{
	const size_t limit = NR_RX_BYTES - (rb < NR_DRB ? rb : NR_DRB) * NR_SRB_ROOM / 2;	/* SRB1 may have all */
	bool end;
	unsigned next;
	const unsigned here = reach(l, rb, sn, 0, &next, &end);
	const bool front = sn == l->rb[rb].rx_next && from <= here;
	if (end || from + n <= here) return;
	if (front) data += here - from, n -= here - from, from = here;
	size_t need = l->rx_used + span(n);
	for (unsigned k = rb < NR_DRB ? rb : NR_DRB; k < (rb < NR_DRB ? rb + 1 : NR_BEARERS); k++)
		if (l->rb[k].cfg.lcid && !(k == rb && front)) need += NR_SDU_BYTES + 2 * head_size - reach(l, k, l->rb[k].rx_next, 0, &next, &end) % NR_SDU_BYTES;
	struct piece *p = NULL;		/* the one this goes on from */
	for (EACH(q, l->rx, l->rx_used)) {
		if (q->rb != rb || q->sn != sn) continue;
		if (q->from <= from && q->from + q->size >= (int)(from + n)) return;	/* here already */
		if (q->from + q->size == (int)from) p = q;
	}
	if (need > limit) return;
	if (p) {
		uint8_t *const after = (uint8_t *)p + span(p->size);
		const size_t more = span(p->size + n) - span(p->size);
		memmove(after + more, after, (size_t)(l->rx + l->rx_used - after));
		l->rx_used = (uint16_t)(l->rx_used + more);
	} else {
		p = (struct piece *)(l->rx + l->rx_used);
		*p = (struct piece){.rb = (uint8_t)rb, .sn = sn, .from = (uint16_t)from};
		l->rx_used = (uint16_t)(l->rx_used + span(n));
	}
	memcpy(bytes(p) + p->size, data, n);
	p->size = (uint16_t)(p->size + n);
	p->last = last;
}

static int hand_on(struct nr_link *l, unsigned rb, uint32_t sn)
{
	size_t size = 0;
	for (EACH(p, l->rx, l->rx_used)) {
		if (p->rb != rb || p->sn != sn) continue;
		memcpy(l->work + p->from, bytes(p), p->size);
		if (p->from + p->size > (int)size) size = p->from + p->size;
	}
	forget(l, rb, sn, 0);
	return pdcp_rx(l, rb, size);
}

static void overdue(struct nr_rb *b, uint32_t now)
{
	if (b->gap && (int32_t)(now - b->gap_at) >= 0) b->status = true, b->tail |= b->gap == 2;
}

static int rlc_data(struct nr_link *l, unsigned rb, const uint8_t *pdu, size_t size, uint32_t now)
{
	struct nr_rb *b = &l->rb[rb];
	const bool um = b->cfg.um;
	const unsigned si = um ? pdu[0] >> 6 : pdu[0] >> 4 & 3;
	unsigned at = um && !si ? 1 : b->cfg.rlc_rx == 18 ? 3 : 2;
	if (size < at + (si & 2 ? 2 : 0) + 1U) return -EBADMSG;
	const uint32_t sn = at == 1 ? 0 : at == 3 ? (pdu[0] & 3UL) << 16 | (unsigned)pdu[1] << 8 | pdu[2] : (pdu[0] & 15U) << 8 | pdu[1];
	unsigned so = 0;
	if (si & 2) so = (unsigned)pdu[at] << 8 | pdu[at + 1], at += 2;	/* neither the first piece nor the whole */
	const bool last = !(si & 1);
	const uint32_t m = mask(b, false), ahead = um ? 0 : (sn - b->rx_next) & m;
	const uint16_t used = l->rx_used;
	size -= at;
	if (um) {
		if (so + size > NR_SDU_BYTES) return -EMSGSIZE;
		if (!si) return memcpy(l->work, pdu + at, size), pdcp_rx(l, rb, size);
		if (sn != b->rx_next) forget(l, rb, b->rx_next, 0), b->rx_next = sn;	/* a newer message: the old one stays unfinished */
	} else {
		if (pdu[0] & 0x40) b->status = true;
		if (ahead > m / 2) return 0;	/* here already */
		if (ahead >= ((b->rx_high - b->rx_next) & m)) b->rx_high = (sn + 1) & m;
	}
	bool end;
	unsigned next;
	if (so + size <= NR_SDU_BYTES) {
		keep(l, rb, sn, so, pdu + at, (unsigned)size, last);
	} else if (rb < NR_DRB) {
		l->failed = true;	/* signalling we cannot hold: to acknowledge it would leave the other end waiting for an answer */
		return -EMSGSIZE;
	} else if (l->secure && !ahead && reach(l, rb, sn, 0, &next, &end) >= so) {
		/* Longer than we can hold, from a phone that does not keep to our size: taken in order and dropped, or it would repeat it until the
		 * connection breaks. Nobody checked it, so nothing above hears of it. */
		forget(l, rb, sn, 0);
		if (so + size > b->skip) b->skip = (uint16_t)(so + size), b->gap = 0;
		if (last) b->skip = 0, b->rx_next = (sn + 1) & m;
	}
	int rc = 0;
	while (reach(l, rb, b->rx_next, 0, &next, &end), end) {
		const uint32_t whole = b->rx_next;
		b->rx_next = (whole + 1) & m;
		const int one = hand_on(l, rb, whole);
		if (one) rc = one;
	}
	if (um) return rc;
	/* A hole stays: say so after t-Reassembly (0 on our own cell, where blocks come in order). The end of the highest message may still be
	 * on its way: it counts as lost when nothing new came for a while. */
	const uint8_t gap = b->rx_next == b->rx_high ? 0 : ((b->rx_next + 1) & m) != b->rx_high || next != 0xffff ? 1 : 2;
	if (gap != b->gap || (gap == 2 && l->rx_used != used)) b->gap_at = now + (gap == 1 || b->cfg.reassembly_ms > end_ms ? b->cfg.reassembly_ms : end_ms);
	b->gap = gap;
	overdue(b, now);
	return rc;
}

/* 38.322 6.2.2.5: what is missing below the highest number seen, as far as it fits. */
static size_t rlc_status(struct nr_link *l, unsigned rb, uint8_t *out, size_t room)
{
	struct nr_rb *b = &l->rb[rb];
	const bool wide = b->cfg.rlc_rx == 18;
	const uint32_t m = mask(b, false);
	const uint8_t more = wide ? 0x20 : 8, part = wide ? 0x10 : 4;
	size_t n = 3;
	uint8_t *flags = NULL;	/* of the entry before */
	uint32_t sn = b->rx_next;
	for (; sn != b->rx_high; sn = (sn + 1) & m) {
		const size_t before = n;
		unsigned next = 0;
		bool end;
		while (next != 0xffff) {
			const unsigned at = reach(l, rb, sn, next, &next, &end);
			if (end) break;
			if (next == 0xffff && ((sn + 1) & m) == b->rx_high && b->gap == 2 && !b->tail) goto full;	/* the highest: its end may still come */
			if (n + 7 > room) {	/* the last hole that fits stands for the rest of the message */
				if (n > before) out[n - 2] = out[n - 1] = 0xff, sn = (sn + 1) & m;
				goto full;
			}
			const unsigned to = next == 0xffff ? 0xffff : next - 1;
			const bool whole = !at && to == 0xffff;		/* named without its bytes: srsRAN wants it so */
			if (flags) *flags |= more;
			if (wide) out[n++] = (uint8_t)(sn >> 10);
			out[n++] = (uint8_t)(wide ? sn >> 2 : sn >> 4), out[n++] = (uint8_t)((wide ? sn << 6 : sn << 4) | (whole ? 0 : part));
			flags = out + n - 1;
			if (whole) break;
			out[n++] = (uint8_t)(at >> 8), out[n++] = (uint8_t)at, out[n++] = (uint8_t)(to >> 8), out[n++] = (uint8_t)to;
		}
	}
full:
	if (wide) out[0] = (uint8_t)(sn >> 14), out[1] = (uint8_t)(sn >> 6), out[2] = (uint8_t)(sn << 2 | (n > 3 ? 2 : 0));
	else out[0] = (uint8_t)(sn >> 8), out[1] = (uint8_t)sn, out[2] = n > 3 ? 0x80 : 0;
	if (b->gap == 1 || b->tail) b->gap = 0;	/* told */
	b->status = b->tail = false;
	return n;
}

/* Bytes from..to of p once more. False: no room to note it, the next status asks again. */
static bool again(struct nr_link *l, const struct piece *p, unsigned from, unsigned to)
{
	if (from >= to || l->repeats == sizeof(l->again) / sizeof(l->again[0])) return false;
	l->again[l->repeats].sn = p->sn;
	l->again[l->repeats].from = (uint16_t)from;
	l->again[l->repeats].to = (uint16_t)to;
	l->again[l->repeats++].rb = p->rb;
	return true;
}

/* The other end's status: what it has goes, what it misses goes again. */
static int rlc_acked(struct nr_link *l, unsigned rb, const uint8_t *pdu, size_t size, uint32_t now)
{
	struct nr_rb *b = &l->rb[rb];
	const bool wide = b->cfg.rlc_tx == 18;
	const unsigned one = wide ? 3 : 2;
	const uint32_t m = mask(b, true);
	if (size < 3 || pdu[0] & 0x70) return -EBADMSG;
	const uint32_t ack = wide ? (pdu[0] & 15UL) << 14 | (unsigned)pdu[1] << 6 | pdu[2] >> 2 : (pdu[0] & 15U) << 8 | pdu[1];
	bool more = wide ? pdu[2] & 2 : pdu[2] & 0x80;
	if (((b->tx_sn - ack) & m) > m / 2) return -EBADMSG;	/* it acknowledges what was never sent */
	for (unsigned i = l->repeats; i--;) if (l->again[i].rb == rb) l->again[i] = l->again[--l->repeats];
	for (size_t at = 3; more;) {
		if (at + one > size) return -EBADMSG;
		const uint32_t v = wide ? (uint32_t)pdu[at] << 16 | (unsigned)pdu[at + 1] << 8 | pdu[at + 2] : (uint32_t)pdu[at] << 8 | pdu[at + 1];
		const uint32_t sn = wide ? v >> 6 : v >> 4;
		const unsigned flags = wide ? v >> 2 & 15 : v & 15;
		unsigned from = 0, to = 0xffff, count = 1;
		at += one;
		more = flags & 8;
		if (at + (flags & 4 ? 4 : 0) + (flags & 2 ? 1 : 0) > size) return -EBADMSG;
		if (flags & 4) from = (unsigned)pdu[at] << 8 | pdu[at + 1], to = (unsigned)pdu[at + 2] << 8 | pdu[at + 3], at += 4;
		if (flags & 2) count = pdu[at++];
		for (EACH(p, l->tx, l->tx_used)) {	/* a range: from the first's byte to the last's */
			const uint32_t k = (p->sn - sn) & m;
			if (p->rb != rb || k >= count || !p->sent) continue;
			p->last = true;
			(void)again(l, p, k ? 0 : from, k + 1 < count || to >= p->sent ? p->sent : to + 1);
		}
	}
	b->polled = false;
	for (struct piece *p = (struct piece *)l->tx; (uint8_t *)p < l->tx + l->tx_used;) {
		const bool gone = p->rb == rb && !p->last && p->sent == p->size && ((ack - p->sn - 1) & m) <= m / 2;
		if (gone) {
			drop(l->tx, &l->tx_used, p);
			continue;
		}
		if (p->rb == rb && p->sent) b->polled = true;	/* something is still open: the timer goes on */
		p->last = false;
		p = (struct piece *)((uint8_t *)p + span(p->size));
	}
	b->poll_at = now + b->cfg.poll_ms;
	b->tries = 0;
	return 0;
}

/* One RLC PDU of bytes from..to of p into room bytes, behind its MAC subheader. Returns the bytes used, *to: where it ended. */
static size_t rlc_pdu(struct nr_link *l, struct piece *p, unsigned from, unsigned *to, uint8_t *out, size_t room, bool *polls)
{
	struct nr_rb *b = &l->rb[p->rb];
	const bool um = b->cfg.um, wide = b->cfg.rlc_tx == 18, whole = um && !from && room >= 3U + p->size + (p->size > 254);
	const unsigned head = (whole ? 1 : wide ? 3 : 2) + (from ? 2 : 0);
	const unsigned sub = room > 2 + 255 && *to - from + head > 255 ? 3 : 2;
	if (room < sub + head + 1) return 0;
	if (*to - from > room - sub - head) *to = from + (unsigned)(room - sub - head);
	if (um && !whole && !from) p->sn = b->tx_sn, b->tx_sn = (b->tx_sn + 1) & mask(b, true);	/* only messages in pieces have a number */
	const unsigned n = head + *to - from, si = (from ? 2 : 0) | (*to < p->size ? 1 : 0);
	*out++ = (uint8_t)((sub == 3 ? 0x40 : 0) | b->cfg.lcid);
	if (sub == 3) *out++ = (uint8_t)(n >> 8);
	*out++ = (uint8_t)n;
	*polls = !um;
	if (um) {
		out[0] = (uint8_t)(si << 6);
		if (si) out[0] |= p->sn >> 8 & 15, out[1] = (uint8_t)p->sn;
	} else {
		if (wide) out[0] = (uint8_t)(p->sn >> 16), out[1] = (uint8_t)(p->sn >> 8), out[2] = (uint8_t)p->sn;
		else out[0] = (uint8_t)(p->sn >> 8), out[1] = (uint8_t)p->sn;
		out[0] |= (uint8_t)(0x80 | si << 4);
	}
	if (from) out[head - 2] = (uint8_t)(from >> 8), out[head - 1] = (uint8_t)from;
	memcpy(out + head, bytes(p) + from, *to - from);
	b->part_sn = p->sn, b->part_from = (uint16_t)from, b->part_to = (uint16_t)*to;
	return sub + n;
}

static size_t waiting(const struct nr_link *l, unsigned rb)
{
	size_t n = 0;
	for (EACH(p, (uint8_t *)l->tx, l->tx_used)) {
		if (p->rb != rb) continue;
		if (p->sent < p->size) n += p->size - p->sent + 7U;
	}
	for (unsigned i = 0; i < l->repeats; i++) if (l->again[i].rb == rb) n += l->again[i].to - l->again[i].from + 7U;
	return n;
}

bool nr_link_busy(const struct nr_link *l, unsigned rb)
{
	bool any = false;
	for (EACH(p, l->tx, l->tx_used)) any |= p->rb == rb;
	return any;
}

size_t nr_link_waiting(const struct nr_link *l)
{
	size_t n = 0;
	for (unsigned rb = 0; rb < NR_BEARERS; rb++) n += waiting(l, rb) + (l->rb[rb].status ? 5 : 0);
	return n;
}

int nr_link_tx(struct nr_link *l, uint8_t *mac, size_t size, uint32_t now)
{
	const size_t end = l->net ? size : size - 2;	/* the phone's buffer report */
	size_t at = 0;
	for (unsigned rb = 0; rb < NR_BEARERS; rb++) {
		struct nr_rb *b = &l->rb[rb];
		if (!b->cfg.lcid || !b->status || end - at < 5 || now - b->status_at < b->cfg.prohibit_ms) continue;
		const size_t n = rlc_status(l, rb, mac + at + 2, end - at - 2 > 255 ? 255 : end - at - 2);
		mac[at] = b->cfg.lcid, mac[at + 1] = (uint8_t)n;
		at += 2 + n;
		b->status_at = now;
	}
	for (unsigned rb = 0; rb < NR_BEARERS; rb++) {
		struct nr_rb *b = &l->rb[rb];
		uint8_t *last = NULL;		/* the header of the bearer's last PDU here */
		bool polls;
		if (!b->cfg.lcid) continue;
		for (unsigned i = 0; i < l->repeats;) {
			struct piece *p = (struct piece *)l->tx;
			while ((uint8_t *)p < l->tx + l->tx_used && (p->rb != rb || p->sn != l->again[i].sn)) p = (struct piece *)((uint8_t *)p + span(p->size));
			if (l->again[i].rb != rb || (uint8_t *)p == l->tx + l->tx_used) {
				i++;
				continue;
			}
			unsigned to = l->again[i].to;
			const size_t n = rlc_pdu(l, p, l->again[i].from, &to, mac + at, end - at, &polls);
			if (!n) goto full;
			last = mac + at + (mac[at] & 0x40 ? 3 : 2);
			at += n;
			l->again[i].from = (uint16_t)to;
			if (to == l->again[i].to) memmove(l->again + i, l->again + i + 1, (size_t)(--l->repeats - i) * sizeof(l->again[0]));
		}
		for (struct piece *p = (struct piece *)l->tx; (uint8_t *)p < l->tx + l->tx_used;) {
			if (p->rb != rb || p->sent == p->size) {
				p = (struct piece *)((uint8_t *)p + span(p->size));
				continue;
			}
			unsigned to = p->size;
			const size_t n = rlc_pdu(l, p, p->sent, &to, mac + at, end - at, &polls);
			if (!n) goto full;
			last = polls ? mac + at + (mac[at] & 0x40 ? 3 : 2) : NULL;
			at += n;
			p->sent = (uint16_t)to;
			if (b->cfg.um && to == p->size) drop(l->tx, &l->tx_used, p);	/* the next one is here now */
		}
full:
		if (last && !waiting(l, rb)) {		/* the bearer has nothing more: ask for the status */
			*last |= 0x40;
			b->polled = true;
			b->poll_at = now + b->cfg.poll_ms;
		}
	}
	const int used = (int)at;
	if (!l->net && size - at >= 2) {
		const size_t srb = waiting(l, NR_SRB1) + waiting(l, NR_SRB2), drb = waiting(l, NR_DRB) + waiting(l, NR_DRB2), n = srb && l->rb[NR_DRB].cfg.lcg ? srb : srb + drb;
		unsigned k = 0;
		while (k < 19 && report_bytes[k] < n) k++;
		mac[at++] = n < srb + drb ? bsr_some : bsr;
		mac[at++] = (uint8_t)((srb ? 0 : l->rb[NR_DRB].cfg.lcg) << 5 | k);
	}
	if (at < size) mac[at++] = padding;
	memset(mac + at, 0, size - at);
	return used;
}

void nr_link_tick(struct nr_link *l, uint32_t now)
{
	for (unsigned rb = 0; rb < NR_BEARERS; rb++) {
		struct nr_rb *b = &l->rb[rb];
		overdue(b, now);
		if (!b->polled || (int32_t)(now - b->poll_at) < 0) continue;
		const struct piece *part = NULL;
		for (EACH(p, l->tx, l->tx_used)) if (p->rb == rb && p->sent && (!part || p->sn == b->part_sn)) part = p;
		b->polled = false;
		if (!part) continue;
		if (++b->tries > max_tries) l->failed = true;
		/* 38.322 5.3.3.4: something that is not acknowledged once more, with a poll. */
		const bool known = part->sn == b->part_sn;
		if (!waiting(l, rb)) b->polled = !again(l, part, known ? b->part_from : 0, known ? b->part_to : part->sent);
	}
}

int nr_link_rx(struct nr_link *l, const uint8_t *mac, size_t size, uint32_t now, struct nr_mac_in *in)
{
	unsigned lcid;
	const uint8_t *sdu;
	size_t at = 0, n;
	int rc = 0, one;
	*in = (struct nr_mac_in){.ta = -1, .crnti = -1, .report = -1};
	while ((one = mac_next(!l->net, mac, size, &at, &lcid, &sdu, &n)) > 0) {
		if (lcid == 0 || lcid > 32) {
			mac_element(!l->net, lcid, sdu, n, in);
			continue;
		}
		unsigned rb = 0;
		while (rb < NR_BEARERS && l->rb[rb].cfg.lcid != lcid) rb++;
		if (rb == NR_BEARERS || n < 2) {
			rc = -EPROTO;
			continue;
		}
		in->data = true;
		one = l->rb[rb].cfg.um || sdu[0] & 0x80 ? rlc_data(l, rb, sdu, n, now) : rlc_acked(l, rb, sdu, n, now);
		if (one) rc = one;
	}
	return one ? one : rc;
}

void nr_link_reset(struct nr_link *l, bool net)
{
	wipe(l->k_rrc_int, sizeof(l->k_rrc_int) * 4);
	wipe(l->tx, sizeof(l->tx));
	wipe(l->rx, sizeof(l->rx));
	wipe(l->work, sizeof(l->work));
	memset(l->rb, 0, sizeof(l->rb));
	l->tx_used = l->rx_used = l->repeats = 0;
	l->secure = l->cipher_tx = l->cipher_rx = l->failed = false;
	l->nea = 0;
	l->net = net;
}

void nr_link_bearer(struct nr_link *l, unsigned rb, const struct nr_bearer_cfg *cfg)
{
	struct nr_bearer_cfg c = *cfg;
	if (l->net) {
		c.rlc_tx = cfg->rlc_rx, c.rlc_rx = cfg->rlc_tx, c.pdcp_tx = cfg->pdcp_rx, c.pdcp_rx = cfg->pdcp_tx;
		c.sdap_tx = cfg->sdap_rx, c.sdap_rx = cfg->sdap_tx;
	}
	l->rb[rb].cfg = c;
}

void nr_link_keys(struct nr_link *l, const uint8_t kamf[32], uint32_t count, uint8_t nea)
{
	uint8_t k[32];
	nr_kgnb(kamf, count, k);
	nr_alg_key(k, NR_KEY_RRC_INT, S3_LTE_EIA2, l->k_rrc_int);
	nr_alg_key(k, NR_KEY_RRC_ENC, nea, l->k_rrc_enc);
	nr_alg_key(k, NR_KEY_UP_INT, S3_LTE_EIA2, l->k_up_int);
	nr_alg_key(k, NR_KEY_UP_ENC, nea, l->k_up_enc);
	wipe(k, sizeof(k));
	l->nea = nea;
}
