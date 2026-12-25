/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Host test of the tower's whole connection -- tower_conn.c: subscriber choice, authentication, tower_attach up to
 * the release, the same code the tower's detect task runs -- against the phone side (components/modem/lte_ue), over a
 * model of the tower's air schedule, frame by frame:
 *   subframe 5  one DCI in every frame with the NDI of the last block (held); a block's PDSCH rides
 *               TOWER_CONN_COPIES frames, from the frame after it was made. The UE's HARQ process (36.321 5.3.2.2)
 *               takes a toggled NDI as a new block and decodes a block once;
 *   subframe 1  the UE's SR, heard in frames without the overlay, without a grant and not kept for preambles;
 *   subframes 2, 6  the grant, then the UE's block, decoded two frames later; the downlink waits for it.
 * Lost: whole DL blocks (the PDSCH, or the DCIs so that the UE's NDI is left behind), single copies, UL blocks.
 * The UL HARQ is not modelled: a lost UL block is sent again on a later grant (the fixed NDI of the grant is covered by
 * the process check in grant()). The phone side is attach_test.c's, its blocks taken off before they reach the link.
 * A smartphone's long Attach Request is made by hand (big). */
#include "tower_conn.h"

static int air_ul(struct tower_link *link, const uint8_t *mac, size_t size);
#define tower_attach_ul air_ul
#define main attach_main
#include "attach_test.c"
#undef main
#undef tower_attach_ul

enum { none = 0xffffffffU, decode_frames = 2, queue = 16 };

static struct tower_conn conn;
static struct {
	uint32_t frame;
	/* Subframe 5 */
	uint8_t block[TOWER_CONN_TBS];
	uint32_t from, until;		/* The block's PDSCH rides these frames */
	uint8_t variant;		/* The NDI of the last block made */
	int8_t ue_ndi;			/* The UE's HARQ process: the last NDI it saw, -1 none yet; that block decoded */
	bool ue_has;
	/* Uplink */
	uint8_t ul[queue][256];		/* The UE's blocks that wait for a grant */
	uint16_t ul_size[queue];
	unsigned head, count;
	uint32_t grant, last_grant, decoded;	/* The frame of the grant; of the decode's end */
	int8_t rx;			/* The block in the decoder, -1 no CRC */
	/* Losses */
	int lose_dl, lose_ul;		/* This DL block (every copy), this UL transmission, -1 none */
	bool lose_dci;			/* The DL block's DCIs too, not only its PDSCH */
	unsigned lose_copies;		/* Bit j: copy j of every DL block */
	unsigned percent;		/* Each DL copy and UL block at random */
	bool gone;			/* The UE hears and sends nothing any more */
	/* Counts */
	unsigned blocks, heard, empty_new, sent, grants, events;
	unsigned acks, nacks;		/* Bit n: the UE heard a STATUS on SRB1 with ACK_SN n; STATUS PDUs with a NACK */
} air;

/* The SetupComplete's Attach Request has size bytes (0: the S3 phone's own) and comes in pieces AMD PDUs, a block
 * each, in this order. */
static struct {
	size_t size;
	unsigned pieces;
	const char *order;
} big;

static int air_ul(struct tower_link *link, const uint8_t *mac, size_t size)
{
	(void)link;
	if (air.count == queue || size > sizeof(air.ul[0])) { printf("  UE blocks\n"); failures++; return 0; }
	const unsigned at = (air.head + air.count++) % queue;
	memcpy(air.ul[at], mac, size);
	air.ul_size[at] = (uint16_t)size;
	return 0;
}

/* A phone's own data on the DRB: IP packets in its queue, cut and packed into full blocks of the grant's 173 bytes as a
 * modem does (36.322 6.2.1.4), one SN each; polls when the queue runs empty; sends again what a STATUS NACKs, and its
 * last PDU 20 frames (t-PollRetransmit) after a poll without an answer. A lost block is gone, only RLC brings it back. */
enum { grant_bytes = 173, sdus = 160 };
static struct {
	uint8_t sdu[sdus][1300];
	uint16_t size[sdus];
	unsigned first, end, offset;	/* The queue; bytes of its first packet already sent */
	struct { uint8_t mac[grant_bytes], size, state; } pdu[1024];	/* By SN; 1 sent, 2 NACKed */
	unsigned next, unacked, poll_sn;	/* SNs */
	uint32_t polled, count;		/* Frame of the last poll, 0 none open; PDCP COUNT */
	unsigned lose, sent, resent, dropped;	/* Per cent of the blocks lost; blocks */
	uint32_t ping_sent[64], ping_up[64], ping_back[64];	/* Frames, by sequence number */
	uint32_t made[71], up[71], back[71];	/* The burst's packets by IP identification: queued, all sent, refused */
	unsigned refusals, names, in_blocks[4];	/* Heard, DNS answers too; DL blocks of: refusals, pings, DNS answers, STATUS and others */
} phone;

static void phone_send(const uint8_t *ip, size_t n)
{
	uint8_t *sdu = phone.sdu[phone.end % sdus];
	memcpy(sdu + 2, ip, n);
	s3_lte_pdcp_drb_protect(ue.s.as.eea ? ue.s.as.k_up_enc : NULL, 0, S3_LTE_NAS_DIR_UL, phone.count++, sdu, n + 2);
	phone.size[phone.end++ % sdus] = (uint16_t)(n + 2);
	if (phone.end - phone.first > sdus) { printf("  phone queue\n"); failures++; }
}

static int phone_again(void)
{
	for (unsigned sn = phone.unacked; sn != phone.next; sn = (sn + 1) & 1023) if (phone.pdu[sn].state == 2) return (int)sn;
	if (phone.polled && air.frame - phone.polled > 20 && phone.first == phone.end && phone.unacked != phone.next) {
		return (int)((phone.next - 1) & 1023);
	}
	return -1;
}

static bool phone_wants(void) { return phone.first != phone.end || phone_again() >= 0; }

/* The next block of the phone into the air's queue, behind the STATUS PDU that waits there (a modem puts both into one
 * block). */
static void phone_block(void)
{
	uint8_t status[8];
	const uint8_t *pdu;
	size_t s = 0;
	if (air.count && !tower_mac_ul_sdu(air.ul[air.head], air.ul_size[air.head], 3, &pdu, &s) && !(pdu[0] & 0x80U) && s <= 8) {
		memcpy(status, pdu, s);
		air.head = (air.head + 1U) % queue;
		air.count--;
	} else {
		s = 0;
	}
	const size_t block = grant_bytes - (s ? s + 2 : 0);
	const int again = phone_again();
	const unsigned sn = again >= 0 ? (unsigned)again : phone.next;
	uint8_t *mac = phone.pdu[sn].mac;
	if (again < 0) {
		uint8_t data[grant_bytes];
		uint16_t li[8];
		unsigned lis = 0;
		size_t n = 0, room;
		const bool middle = phone.offset;
		bool cut = false;
		memset(mac, 0, grant_bytes);
		while (phone.first != phone.end && (room = block - 1 - 2 - (3 * lis + 1) / 2) > n + 2) {
			const unsigned i = phone.first % sdus;
			const size_t left = phone.size[i] - phone.offset, take = left < room - n ? left : room - n;
			memcpy(data + n, phone.sdu[i] + phone.offset, take);
			n += take;
			cut = take < left;
			phone.offset = cut ? phone.offset + (unsigned)take : 0;
			if (cut) break;
			if (phone.sdu[i][0] == 0) break;
			const uint8_t seq = phone.sdu[i][1299], id = phone.sdu[i][1298];
			if (seq) phone.ping_up[seq - 1] = air.frame;
			if (id) phone.up[id - 1] = air.frame;
			phone.sdu[i][1299] = phone.sdu[i][1298] = 0;
			phone.first++;
			li[lis++] = (uint16_t)take;
		}
		if (!cut) lis--;		/* The last SDU ends with the PDU */
		const size_t head = 2 + (3 * lis + 1) / 2, rlc = head + n;
		const bool poll = phone.first == phone.end;
		uint8_t *p = mac;
		if (rlc == block - 1) *p++ = 0x03;
		else if (rlc + 4 > block) { *p++ = 0x3f; if (rlc + 2 < block) *p++ = 0x3f; *p++ = 0x03; }
		else {
			*p++ = 0x23;
			if (rlc > 127) *p++ = 0x80;
			*p++ = (uint8_t)rlc;
			*p++ = 0x1f;
		}
		p[0] = (uint8_t)(0x80 | (poll ? 0x20 : 0) | (middle ? 0x10 : 0) | (cut ? 8 : 0) | (lis ? 4 : 0) | sn >> 8);
		p[1] = (uint8_t)sn;
		size_t pos = 16;
		for (unsigned i = 0; i < lis; i++) write_bits(p, &pos, (i + 1 < lis ? 0x800U : 0) | li[i], 12);
		memcpy(p + head, data, n);
		phone.next = (phone.next + 1) & 1023;
		phone.pdu[sn].size = (uint8_t)block;
		if (poll) phone.polled = air.frame;
		phone.poll_sn = sn;
	} else {
		mac[mac[0] == 3 ? 1 : mac[1] == 0x80 ? 4 : mac[0] == 0x23 ? 3 : mac[1] == 3 ? 2 : 3] |= 0x20;
		phone.polled = air.frame;	/* POLL_SN stays the newest PDU's (36.322 5.2.2.1) */
		phone.resent++;
	}
	phone.pdu[sn].state = 1;
	phone.sent++;
	if ((unsigned)rand() % 100U < phone.lose) phone.dropped++;
	else if (!s) air_ul(NULL, mac, phone.pdu[sn].size);
	else {
		uint8_t both[grant_bytes + 10];		/* A PDU sent again keeps its size: the block may be longer here */
		both[0] = 0x23;
		both[1] = (uint8_t)s;
		const size_t head = mac[0] == 0x23 ? mac[1] == 0x80 ? 4 : 3 : mac[0] == 0x3f ? mac[1] == 0x3f ? 3 : 2 : 1;
		memcpy(both + 2, mac, head);
		memcpy(both + 2 + head, status, s);
		memcpy(both + 2 + head + s, mac + head, phone.pdu[sn].size - head);
		air_ul(NULL, both, phone.pdu[sn].size + 2 + s);
	}
}

static void phone_status(const uint8_t *rlc, size_t n)
{
	struct s3_lte_rlc_status st;
	if (s3_lte_rlc_status_parse(rlc, n, &st)) return;
	if (((st.ack_sn - phone.poll_sn - 1U) & 1023U) < 512U) phone.polled = 0;	/* It covers the polled PDU */
	for (unsigned sn = phone.unacked; sn != st.ack_sn && sn != phone.next; sn = (sn + 1) & 1023) phone.pdu[sn].state = 0;
	for (unsigned i = 0; i < st.nacks; i++) phone.pdu[st.nack_sn[i]].state = 2;
	while (phone.unacked != phone.next && !phone.pdu[phone.unacked].state) phone.unacked = (phone.unacked + 1) & 1023;
}

static void phone_hears(void *arg, const uint8_t *ip, size_t size)
{
	(void)arg;
	(void)size;
	if (ip[9] == 1 && ip[20] == 0 && ip[27] < 64) phone.ping_back[ip[27]] = air.frame;
	else if (ip[9] == 17) phone.names++;
	else {
		phone.refusals++;
		if (ip[5] && ip[5] <= 71 && !phone.back[ip[5] - 1]) phone.back[ip[5] - 1] = air.frame;
	}
}

static void phone_ping(unsigned seq, size_t data)
{
	uint8_t ip[256];
	const size_t n = make_ping(ip, net_eea2.ue_ip, net_eea2.ip, data);
	ip[27] = (uint8_t)seq;
	ip[22] = ip[23] = 0;
	const uint16_t c = s3_lte_inet_checksum(ip + 20, n - 20, 0);
	ip[22] = (uint8_t)(c >> 8); ip[23] = (uint8_t)c;
	phone.sdu[phone.end % sdus][1299] = (uint8_t)(seq + 1);
	phone.ping_sent[seq] = air.frame;
	phone_send(ip, n);
}

static bool lost(void) { return air.gone || (unsigned)rand() % 100U < air.percent; }

/* As schedule_grant() of enb_m4.c: one at a time. */
static void grant(void)
{
	if (air.grant != none) return;
	uint32_t at = air.frame + TOWER_CONN_GRANT_LEAD;
	if ((int32_t)(at - air.until) < 0) at = air.until;	/* Never in a frame with the overlay */
	air.grant = air.last_grant = tower_conn_grant_frame(at, air.last_grant);
	air.grants++;
}

/* The phone's uplink HARQ (36.321 5.4.2), one process per frame mod 4. A block granted in subframe 2 goes out in
 * subframe 6 and stays in the process' buffer for max_tx transmission times, 8 ms apart; the last one flushes it. The
 * PHICH for PRBs 20.. carries nothing: read as NACK the phone sends the block again each time (subframes 4, 2, 0, 8,
 * and with more than 5 times subframe 6 of the same process, 40 ms on), read as ACK it only keeps it. Either way a
 * grant that comes while the buffer is full has the same NDI (it is fixed) and so asks for the old block again:
 * nothing new goes out. The tower hears subframe 1 and a grant's subframe 6, so no repeat reaches it otherwise. */
static struct { unsigned max_tx, kept, gap; uint32_t since[4]; int8_t held[4]; } harq = {.max_tx = 5, .gap = ~0U};

/* The grant's DCI (subframe 2 of frame f) is not after the last transmission time of the block sent in frame since. */
static bool harq_full(uint32_t f, uint32_t since, unsigned max_tx)
{
	return since && 10U * (f - since) <= 4U + 8U * (max_tx - 1U);
}

/* The downlink is free: the tower's next block, if it has one. */
static void downlink(uint32_t f)
{
	uint8_t mac[TOWER_CONN_TBS];
	if (!tower_conn_live(&conn) || tower_conn_dl(&conn, f, mac) <= 0) return;
	const bool data = (mac[0] & 31U) == TOWER_DRB_LCID && (mac[3] & 0x80U);
	phone.in_blocks[!data ? 3 : t.tx.size == 42 || t.tx.size == 58 ? 0 : t.tx.size == 86 ? 1 : 2]++;
	memcpy(air.block, mac, sizeof(mac));
	air.from = f + 1;
	air.until = air.from + tower_conn_copies(mac);
	air.variant ^= 1U;
	air.blocks++;
}

static void step(void)
{
	const uint32_t f = air.frame;
	const bool overlay = (int32_t)(f - air.until) < 0, decoding = air.decoded != none;
	uint8_t rnd[16];
	bool wake = false;
	/* The detect task wakes on a decoded uplink block, else on the subframe-1 capture: the UE's SR. */
	if (air.decoded == f) {
		air.decoded = none;
		for (unsigned i = 0; i < 16; i++) rnd[i] = (uint8_t)rand();
		if (air.rx >= 0) {
			air.events |= 1U << tower_conn_ul(&conn, f, air.ul[air.rx], air.ul_size[air.rx], rnd);
			if (!overlay && air.grant == none) downlink(f);	/* Its turn comes before the next grant */
			if (conn.more) grant();
		}
		wake = true;
	} else if (!decoding && !overlay && air.grant != f) {
		if ((air.count || phone_wants()) && !air.gone && !(tower_conn_live(&conn) && tower_conn_preamble(&conn, f))) grant();
		wake = true;
	}
	if (wake && !overlay && (int32_t)(f - air.until) >= 0 && air.grant == none) downlink(f);
	/* Subframe 5. The frame a block is made in still has the old NDI, or already the block (enb_stream.c). */
	const bool data = f >= air.from && (int32_t)(f - air.until) < 0;
	const bool whole = data && air.lose_dl == (int)air.blocks - 1;
	const bool copy = data && ((air.lose_copies >> (f - air.from) & 1U && tower_conn_copies(air.block) > 1) || lost());
	const int ndi = f < air.from ? air.variant ^ 1 : air.variant;
	if (!air.gone && !(whole && air.lose_dci) && !(copy && (rand() & 1))) {
		if (ndi != air.ue_ndi) {
			air.ue_ndi = (int8_t)ndi;
			air.ue_has = false;
			air.empty_new += !data && air.blocks;	/* Before the first block: Msg4's NDI, as a late Msg4 copy */
		}
		if (data && !whole && !copy && !air.ue_has) {
			air.ue_has = true;
			air.heard++;
			const uint8_t *rlc = air.block + 3;	/* tower_mac_dl_srb1: two subheaders */
			const bool status = (air.block[0] & 0x1fU) == 1 && !(rlc[0] & 0x80U), nack = status && (rlc[1] & 2U);
			if (status) air.acks |= 1U << ((rlc[0] << 6 | rlc[1] >> 2) & 31);
			air.nacks += nack;
			if ((air.block[0] & 0x1fU) == 3 && !(rlc[0] & 0x80U)) phone_status(rlc, air.block[1]);
			if (!nack || !big.size) ue_hear(air.block, sizeof(air.block));	/* The pieces made by hand have no RLC */
		}
	}
	/* Subframe 6 of the grant's frame: the UE's oldest block. */
	if (air.grant == f) {
		uint32_t *since = &harq.since[f & 3U];
		int8_t *held = &harq.held[f & 3U];
		const bool full = harq_full(f, *since, harq.max_tx);
		if (*since && f - *since < harq.gap) harq.gap = f - *since;
		air.grant = none;
		air.decoded = f + decode_frames;
		air.rx = -1;
		if (!full && (!air.count || (air.count == 1 && phone.first != phone.end)) && phone_wants()) phone_block();
		if (full) {
			harq.kept++;
			if (!lost()) air.rx = *held;
		} else if (air.count && air.lose_ul != (int)air.sent++ && !lost()) {
			air.rx = *held = (int8_t)air.head;
			air.head = (air.head + 1U) % queue;
			air.count--;
			*since = f;
		} else if (!air.count) {	/* Nothing to send: padding fills the process all the same */
			*held = -1;
			*since = f;
		}
	}
	air.frame++;
}

static bool run(unsigned frames, bool (*done)(void))
{
	while (frames-- && !done()) step();
	return done();
}

static bool attached(void) { return t.state == TOWER_ATTACH_ACTIVE && !t.tx.size && !air.count; }
static bool answered(void) { return ue.up.state == S3_LTE_UP_ANSWERED; }
static bool pinged(void) { return heard_size != 0; }
static bool over(void) { return !tower_conn_live(&conn) && conn.phase; }

static bool settled(void) { return attached() || over(); }

/* The SetupComplete of big: s3_request with protocol configuration options in its PDN request that fill it up. A
 * piece that is not the last one has a short BSR; two pieces: the first fills the tower's grant of 173 bytes. */
static void long_setup(void)
{
	uint8_t nas[400], pdcp[410] = {0}, *rrc = pdcp + 1, mac[256];
	size_t at = 2, n = big.size;
	memcpy(nas, s3_request, sizeof(s3_request));
	nas[16] = (uint8_t)(n - 17);
	nas[22] = 0x27;
	nas[23] = (uint8_t)(n - 24);
	nas[24] = 0x80;
	nas[25] = 0xff;
	nas[26] = 0;
	nas[27] = (uint8_t)(n - 28);
	for (size_t i = 28; i < n; i++) nas[i] = (uint8_t)i;
	rrc[0] = 0x20;
	if (n >= 128) { rrc[1] = 1; rrc[at++] = (uint8_t)(n >> 7); }
	rrc[at] = (uint8_t)(n << 1);
	for (size_t i = 0; i < n; i++) { rrc[at + i] |= nas[i] >> 7; rrc[at + i + 1] = (uint8_t)(nas[i] << 1); }
	n += at + 1 + 5;
	const size_t piece = big.pieces == 2 && n > 168 ? 168 : (n + big.pieces - 1) / big.pieces;
	for (const char *o = big.order; *o; o++) {
		const unsigned i = (unsigned)(*o - '0');
		const bool last = i == big.pieces - 1;
		const size_t from = i * piece, size = last ? n - from : piece;
		uint8_t *p = mac;
		if (!last) *p++ = 0x3d;
		*p++ = 0x01;
		if (!last) *p++ = 0x05;
		*p++ = (uint8_t)(0x80U | (last ? 0x20U : 0) | (i ? 0x10U : 0) | (last ? 0 : 0x08U));
		*p++ = (uint8_t)i;
		memcpy(p, pdcp + from, size);
		air_ul(NULL, mac, (size_t)(p - mac) + size);
	}
	ue.tx[0].next_sequence = (uint16_t)big.pieces;
}

/* The SetupComplete of a UE that was here before: registeredMME of our GUTI, then this NAS message instead of the S3
 * phone's Attach Request. */
static struct { uint8_t nas[64]; size_t size; } first;

static void first_setup(void)
{
	uint8_t pdcp[128] = {0}, *rrc = pdcp + 1;
	const struct tower_net *net = conn.net;
	size_t pos = 0;
	write_bits(rrc, &pos, 4, 5);		/* rrcConnectionSetupComplete */
	write_bits(rrc, &pos, 0, 2 + 1 + 2);
	write_bits(rrc, &pos, 2, 2);		/* registeredMME, no nonCriticalExtension */
	write_bits(rrc, &pos, 0, 3);
	write_bits(rrc, &pos, 3, 2);		/* plmn-Identity with its mcc */
	const uint8_t *m = net->plmn;
	write_bits(rrc, &pos, (m[0] & 15U) << 8 | (m[0] & 0xf0U) | (m[1] & 15U), 12);
	write_bits(rrc, &pos, 0, 1);		/* A two-digit mnc */
	write_bits(rrc, &pos, (m[2] & 15U) << 4 | m[2] >> 4, 8);
	for (unsigned i = 0; i < 3; i++) write_bits(rrc, &pos, net->mme[i], 8);
	write_bits(rrc, &pos, (unsigned)first.size, 8);
	for (size_t i = 0; i < first.size; i++) write_bits(rrc, &pos, first.nas[i], 8);
	ue_queue(1, pdcp, 1 + (pos + 7) / 8 + 4);
}

/* A new RRC connection: Msg4 (NDI 0) is out, the UE has its RRCConnectionSetupComplete to send. ue_ndi 0: it took a
 * late Msg4 copy for a block on its C-RNTI, -1: it did not. */
static void start(const struct tower_net *net, struct tower_sub *who, int ue_ndi)
{
	static uint8_t pdcp[128];
	const struct s3_lte_attach_request request = {.imsi = ue.sim.imsi, .plmn_index = 1, .eea_algorithms = 0xa0,
							.eia_algorithms = 0x20};
	const uint32_t frame = air.frame, last = air.last_grant;
	connect(net);
	ue.tx[0].next_sequence = 0;
	ue.s.srb2_tx = net->cipher;		/* As attach_test.c's two full runs */
	memset(&air, 0, sizeof(air));
	memset(&phone, 0, sizeof(phone));
	air.frame = air.from = air.until = frame;
	air.last_grant = last;
	air.grant = air.decoded = none;
	air.lose_dl = air.lose_ul = -1;
	air.ue_ndi = (int8_t)ue_ndi;
	air.ue_has = ue_ndi >= 0;
	conn.link = &t;
	conn.net = net;
	conn.subs = who;
	conn.count = 1;
	tower_conn_start(&conn);
	const int n = s3_lte_attach_srb1(&request, pdcp, sizeof(pdcp));
	if (big.size) long_setup();
	else if (first.size) first_setup();
	else if (n > 0) ue_queue(1, pdcp, (size_t)n);
}

/* Attach, a DNS query, a ping of size bytes, detach, release. Returns the frames it took, 0 when a step failed. */
static unsigned session(unsigned size)
{
	static uint8_t ip[256];
	const uint32_t frame = air.frame;
	bool ok = run(1000, attached);
	ok = ok && s3_lte_up_start(&ue.up, &ue.s.bearer, &ue.s.as) == 0;
	if (ok) dns("tower.lab", 77);
	ok = ok && run(1000, answered) && ue.up.reply.dns.a_count == 1 && !memcmp(ue.up.reply.dns.a[0], conn.net->ip, 4);
	s3_lte_up_set_sink(sink, NULL);
	const size_t n = make_ping(ip, conn.net->ue_ip, conn.net->ip, size);
	if (ok) ue_ip(ip, n);
	ok = ok && run(1000, pinged) && heard_size == n && heard[20] == 0 && !memcmp(heard + 24, ip + 24, n - 24);
	if (ok) ok = run(1000, attached);		/* The answer's STATUS is through */
	if (ok) ue_nas(detach_request, sizeof(detach_request));
	ok = ok && run(1000, over) && t.state == TOWER_ATTACH_RELEASED && ue.rrc == S3_LTE_RRC_DL_CONNECTION_RELEASE;
	return ok ? air.frame - frame : 0;
}

/* The UE was attached and comes back with this message, under its context when header is 0x17. ended: the tower
 * released it, else only the UE lost the connection, with a ping answer on its way. Returns the state and the reject's
 * cause of the first connection as 100 * state + cause, and in *frames the time to the end of it. */
static unsigned come_back(const uint8_t *nas, size_t n, uint8_t header, bool ended, unsigned *frames)
{
	uint8_t ip[128];
	start(&net_eea2, &sub, -1);
	if (!run(1000, attached)) return 0;
	if (ended) {
		tower_attach_release(&t);
		if (!run(1000, over)) return 0;
	} else {
		s3_lte_up_start(&ue.up, &ue.s.bearer, &ue.s.as);
		s3_lte_up_set_sink(sink, NULL);
		ue_ip(ip, make_ping(ip, conn.net->ue_ip, conn.net->ip, 56));
		for (unsigned i = 0; i < 100 && !t.tx.size; i++) step();
		if (!t.tx.size) return 0;
	}
	const int size = header ? s3_lte_nas_protect(&ue.s.nas, 1, nas, n, first.nas, sizeof(first.nas)) : (int)n;
	/* The release ended the UE's AS security only: its NAS context is still there. */
	if (size < 0) { printf("  come back %d\n", size); failures++; return 0; }
	if (!header) memcpy(first.nas, nas, n);
	first.size = (size_t)size;
	start(&net_eea2, &sub, -1);
	first.size = 0;
	const uint32_t frame = air.frame;
	if (!run(1000, settled)) printf("  neither attached nor over\n");
	*frames = air.frame - frame;
	return 100U * t.state + t.cause;
}

static void returning(void)
{
	static const uint8_t service[] = {0xc7, 0x21, 0x12, 0x34}, call[] = {0x07, 0x4c, 0x11, 5, 0xf4, 0xc0, 0, 0, 1};
	static const uint8_t leave[] = {0x07, 0x45, 0x19, 11, 0xf6, 0x00, 0xf1, 0x10, 0, 1, 1, 0xc0, 0, 0, 1};
	static const uint8_t odd[] = {0x07, 0x60, 0, 0, 0};
	enum { up = 100 * TOWER_ATTACH_ACTIVE, left = 100 * TOWER_ATTACH_RELEASED };
	static const struct { const char *name; const uint8_t *nas; uint8_t size, header; unsigned want; } back[] = {
		{"Attach by GUTI, protected", guti_request, sizeof(guti_request), 1, up},
		{"Attach by GUTI, plain", guti_request, sizeof(guti_request), 0, up},
		{"Attach by IMSI, protected", s3_request, sizeof(s3_request), 1, up},
		{"Service Request", service, sizeof(service), 0, left + 9},
		{"Extended Service Request", call, sizeof(call), 1, left + 9},
		{"Tracking Area Update", tau_request, sizeof(tau_request), 1, left + 9},
		{"Detach", detach_request, sizeof(detach_request), 1, left},
		{"Detach, switch off", leave, sizeof(leave), 1, left},
		{"unknown message", odd, sizeof(odd), 1, left},
	};
	printf("\n--- A UE that was attached before comes back\n");
	unsigned bad = 0;
	srb1_wrap = true;
	for (unsigned i = 0; i < 2 * sizeof(back) / sizeof(back[0]); i++) {
		const unsigned j = i / 2;
		unsigned frames = 0;
		conn.last_cause = 21;		/* As left over from an earlier synch failure */
		const unsigned got = come_back(back[j].nas, back[j].size, back[j].header, i & 1U, &frames);
		const bool refused = air.events >> TOWER_CONN_REFUSED & 1U;
		printf("    %-26s %-15s: state %u cause %u, %u DL blocks, %u frames, last cause %u%s%s\n", back[j].name,
		       i & 1U ? "(tower ended)" : "(UE lost it)", got / 100, got % 100, air.blocks, frames, conn.last_cause,
		       refused ? ", refused: " : "", refused ? tower_conn_refusal(&conn) : "");
		bad += got != back[j].want || refused != (back[j].want != up) || conn.k != (back[j].want == up) || conn.last_cause;
		if (!refused) continue;
		if (ue.rrc != S3_LTE_RRC_DL_CONNECTION_RELEASE) bad++;
		/* Cause 9 took the UE's GUTI and context (24.301 5.5.3.2.5): it attaches by its IMSI. */
		start(&net_eea2, &sub, -1);
		bad += !run(1000, attached) || conn.k != 1;
	}
	check(bad == 0, "every Attach attaches; TAU and Service Request: reject 9, release, and the Attach after it");
	srb1_wrap = false;

	/* Seen with a phone: the UE sends its message and is gone. */
	memcpy(first.nas, leave, sizeof(leave));
	first.size = sizeof(leave);
	start(&net_eea2, &sub, -1);
	first.size = 0;
	for (unsigned i = 0; i < 100 && !air.sent; i++) step();
	air.gone = true;
	check(run(1000, over) && t.state == TOWER_ATTACH_RELEASED && t.cause == 0 && air.blocks == 6 && conn.k == 0,
	      "switched off and gone: STATUS, 5 releases, state 7 cause 0, k 0, as in the phone's log");

	/* The UE hears no grant any more: 64 SRs, then preambles until one is heard. */
	unsigned most = 0, frames = 0;
	bad = 0;
	for (unsigned i = 0; i < 40; i++) {
		const unsigned every = 1 + i % 4U;
		unsigned tries = 1;
		start(&net_eea2, &sub, -1);
		bad += !run(1000, attached);
		const uint32_t lost_at = air.frame + i / 4U;
		air.gone = true;
		while (air.frame < lost_at + 64) step();
		for (; !tower_conn_preamble(&conn, air.frame); tries++) for (unsigned j = 0; j < every; j++) step();
		if (tries > most) most = tries;
		bad += !tower_conn_live(&conn);
		start(&net_eea2, &sub, -1);	/* Its new connection, over the old one that is still live */
		bad += !run(1000, attached) || conn.k != 1;
		if (air.frame - lost_at > frames) frames = air.frame - lost_at;
	}
	printf("    lost link: at most %u preambles, attached again %u frames after the loss at the latest\n", most, frames);
	check(bad == 0 && most <= 5, "a UE that lost the link is heard while the old connection is still held");
	start(&net_eea2, &sub, -1);
	run(1000, attached);
	for (unsigned i = 0; i < TOWER_CONN_QUIET; i++) bad += tower_conn_preamble(&conn, conn.heard + i);
	conn.phase = 0;
	check(bad == 0 && tower_conn_preamble(&conn, conn.heard), "an active UE keeps every SR; without a connection preambles only");
}

/* What a phone sent: 71 packets, 23.5 kB in 5 s; only the sums are known. Mix 0: 14 QUIC datagrams of
 * 1250 bytes, 57 SYNs and other small segments; mix 1: all UDP of one size, the most blocks to refuse; mixes 2 and 3:
 * the same to a multicast address, which gets no answer. Whoever gets none asks again after 1, 2 and 4 s. A ping every
 * second, pings in all. */
static void burst(unsigned mix, unsigned lose, unsigned pings)
{
	static const uint8_t other[4] = {8, 8, 8, 8}, many[4] = {239, 1, 1, 1};
	static const uint8_t syn[14] = {0x9c, 0x40, 1, 0xbb, 0, 0, 0, 1, 0, 0, 0, 0, 0x50, 2}, udp[4] = {0x9c, 0x41, 1, 0xbb};
	static uint8_t ip[1300];
	start(&net_eea2, &sub, -1);
	bool ok = run(1000, attached);
	s3_lte_up_start(&ue.up, &ue.s.bearer, &ue.s.as);
	s3_lte_up_set_sink(phone_hears, NULL);
	ue.up.state = S3_LTE_UP_ANSWERED;	/* Its receiver is on and sends STATUS; the data is the phone's here */
	ue.up.tx.lcid = ue.up.lcid;
	memset(phone.in_blocks, 0, sizeof(phone.in_blocks));
	phone.lose = lose;
	const uint32_t begin = air.frame;
	unsigned sent = 0, back = 0, n = 0, again = 0;
	uint8_t tries[71] = {0};
	uint32_t last[71] = {0};
	for (unsigned f = 0; f < 6000; f++) {
		for (unsigned i = 0; i < 71; i++) {
			const bool fresh = i == sent && f >= i * 500U / 71U;
			if (!fresh && (i >= sent || phone.back[i] || tries[i] == 3 || air.frame - last[i] < 100U << tries[i])) continue;
			if (phone.end - phone.first >= sdus - 1) continue;
			const bool same = mix & 1U, big_one = !same && i % 5 == 0 && i < 70;
			const uint8_t *to = mix & 2U ? many : other;
			const size_t size = same ? 331 : big_one ? 1250 : 105;
			if (big_one || same) make_ip(ip, 17, net_eea2.ue_ip, to, udp, 4, size - 20);
			else make_ip(ip, 6, net_eea2.ue_ip, to, syn, sizeof(syn), size - 20);
			ip[5] = (uint8_t)(i + 1);
			ip[10] = ip[11] = 0;
			const uint16_t c = s3_lte_inet_checksum(ip, 20, 0);
			ip[10] = (uint8_t)(c >> 8); ip[11] = (uint8_t)c;
			last[i] = air.frame;
			if (fresh) { phone.made[i] = air.frame; sent++; }
			else { tries[i]++; again++; }
			phone.sdu[phone.end % sdus][1298] = (uint8_t)(i + 1);
			phone_send(ip, size);
		}
		if (n < pings && f >= 25 + n * 100U) phone_ping(n++, 56);
		step();
		if (n == pings && f > 1500 && phone.first == phone.end && phone.unacked == phone.next && !t.tx.size && !t.waiting) break;
	}
	const unsigned frames = air.frame - begin;
	unsigned worst = 0, tower = 0;
	unsigned long sum = 0;
	for (unsigned i = 0; i < pings; i++) {
		if (!phone.ping_back[i]) continue;
		const unsigned rtt = phone.ping_back[i] - phone.ping_sent[i], own = phone.ping_back[i] - phone.ping_up[i];
		back++;
		sum += rtt;
		if (rtt > worst) worst = rtt;
		if (own > tower) tower = own;
	}
	const unsigned *b = phone.in_blocks;
	unsigned long wait = 0;
	unsigned refused = 0, longest = 0, late = 0;
	for (unsigned i = 0; i < 71; i++) {
		if (!phone.back[i]) continue;
		const unsigned app = phone.back[i] - phone.made[i], own = phone.back[i] > phone.up[i] ? phone.back[i] - phone.up[i] : 0;
		refused++;
		wait += app;
		if (app > longest) longest = app;
		if (own > late) late = own;
	}
	printf("    mix %u, %2u %% lost: %4u frames, %3u blocks up (%u again), %2u refusals; down: refusals %u blocks = %u %%, pings %u, "
	       "STATUS %u; pings %u/%u, RTT mean %lu max %u, of it in the tower at most %u\n", mix, lose, frames, phone.sent,
	       phone.resent, phone.refusals, b[0], b[0] * 100U / frames, b[1], b[3], back, pings, back ? sum / back : 0, worst, tower);
	if (refused) printf("        %u of 71 packets refused, %u sent again, %lu frames after the app sent them (at most %u), %u after their last block at most\n",
			    refused, again, wait / refused, longest, late);
	check(ok && back == pings && frames < 6000, "every ping is answered, the queue runs empty");
}

/* A DNS query, then pings so many frames later: while its answer waits, is on its way, and after it. */
static void behind_dns(unsigned pings)
{
	static const uint8_t query[] = {0x9c, 0x42, 0, 53, 0, 45, 0, 0, 0, 7, 1, 0, 0, 1, 0, 0, 0, 0, 0, 0, 7, 'e', 'x', 'a', 'm',
					'p', 'l', 'e', 7, 'i', 'n', 'v', 'a', 'l', 'i', 'd', 0, 0, 1, 0, 1};
	uint8_t ip[96];
	unsigned back = 0, names = 0, worst = 0, sent = 0;
	for (unsigned after = 0; after < 40; after++) {
		start(&net_eea2, &sub, -1);
		run(1000, attached);
		s3_lte_up_start(&ue.up, &ue.s.bearer, &ue.s.as);
		s3_lte_up_set_sink(phone_hears, NULL);
		ue.up.state = S3_LTE_UP_ANSWERED;
		ue.up.tx.lcid = ue.up.lcid;
		phone_send(ip, make_ip(ip, 17, net_eea2.ue_ip, net_eea2.ip, query, sizeof(query), 45));
		for (unsigned i = 0; i < after; i++) step();
		for (unsigned i = 0; i < pings; i++) phone_ping(i, 56);
		for (unsigned i = 0; i < 400; i++) step();
		for (unsigned i = 0; i < pings; i++) {
			const unsigned rtt = phone.ping_back[i] - phone.ping_sent[i];
			sent++;
			if (!phone.ping_back[i]) continue;
			back++;
			if (rtt > worst) worst = rtt;
		}
		names += phone.names;
	}
	printf("    %u ping%s 0 to 39 frames after a DNS query: %u of %u answered, RTT at most %u, DNS %u of 40\n", pings,
	       pings > 1 ? "s" : "", back, sent, worst, names);
	check(back == sent && names == 40, "no ping and no DNS answer is lost");
}

/* tower_conn_msg3(), C-RNTI 0x0100: who gets a connection, who a grant, who nothing. */
static void msg3_kinds(void)
{
	static const struct { uint8_t mac[7], size, kind; } m[] = {
		{{0x00, 0x5a, 0x12, 0x34, 0x56, 0x78, 0x96}, 7, TOWER_MSG3_REQUEST},	/* Random identity */
		{{0x00, 0x40, 0x12, 0x34, 0x56, 0x78, 0x96}, 7, TOWER_MSG3_REQUEST},	/* S-TMSI */
		{{0x3b, 0x3d, 0x1f, 0x01, 0x00}, 7, TOWER_MSG3_CRNTI},			/* C-RNTI, short BSR, padding */
		{{0x3b, 0x3d, 0x3a, 0x1f, 0x01, 0x00, 0x05}, 7, TOWER_MSG3_CRNTI},	/* and PHR: one octet more than fits */
		{{0x3b, 0x3a, 0x1f, 0x01, 0x00, 0x28}, 7, TOWER_MSG3_CRNTI},		/* PHR, padding */
		{{0x3b, 0x1e, 0x01, 0x00}, 7, TOWER_MSG3_CRNTI},			/* Long BSR */
		{{0x3f, 0x3f, 0x3b, 0x1d, 0x01, 0x00}, 7, TOWER_MSG3_CRNTI},		/* Padding subheaders in front */
		{{0x00, 0x00, 0x80, 0x3b, 0x12, 0x34, 0x40}, 7, 0},	/* Re-establishment request */
		{{0x00, 0x80}, 7, 0},					/* messageClassExtension */
		{{0x3b, 0x3d, 0x1f, 0x02, 0x00}, 7, 0},			/* Another C-RNTI */
		{{0x3d, 0x1f}, 7, 0},					/* A BSR alone */
		{{0x01, 0x80}, 7, 0},					/* Data */
		{{0x00, 0x5a, 0x12, 0x34, 0x56, 0x78}, 6, 0},		/* A request cut short */
	};
	bool ok = true;
	for (unsigned i = 0; i < sizeof(m) / sizeof(m[0]); i++) {
		uint8_t *exact = memcpy(malloc(m[i].size), m[i].mac, m[i].size);	/* A read past it shows */
		const int kind = tower_conn_msg3(exact, m[i].size, 0x0100);
		if (kind != m[i].kind) printf("  Msg3 %u: %d\n", i, kind);
		ok = ok && kind == m[i].kind;
		free(exact);
	}
	check(ok, "Msg3: a connection only for a request, a grant only for our C-RNTI, 13 kinds");
}

static void traffic(void)
{
	printf("\n--- The phone's own burst and pings\n");
	behind_dns(1);
	behind_dns(2);
	for (unsigned mix = 0; mix < 4; mix++) burst(mix, 0, 15);
	burst(0, 2, 15);
	burst(0, 10, 15);
}

int main(void)
{
	hex("465b5ce8b199b49faa5f0a2ee238a6bc", sub.key, 16);
	hex("cd63cb71954a9f4e48a5994e37a02baf", sub.opc, 16);
	strcpy(ue.sim.imsi, sub.imsi);
	memcpy(ue.sim.key, sub.key, 16);
	memcpy(ue.sim.opc, sub.opc, 16);
	setvbuf(stdout, NULL, _IOLBF, 0);
	srand(1);
	net_eea0 = net_eea2;
	net_eea0.cipher = false;
	air.frame = 100;
	hold = true;				/* attach_test.c's own pump stays out: the air model sends */
	const unsigned in_order = 1U << TOWER_CONN_CHALLENGE | 1U << TOWER_CONN_RES_OK | 1U << TOWER_CONN_ATTACHED |
				  1U << TOWER_CONN_NONE;

	msg3_kinds();
	printf("--- The whole chain over the subframe-5 schedule, no loss\n");
	unsigned frames = 0, blocks = 0, attach_blocks = 0, sent = 0;
	for (int ndi = -1; ndi <= 0; ndi++) {
		start(&net_eea2, &sub, ndi);
		const uint32_t frame = air.frame;
		const bool up = run(1000, attached);
		printf("    attached after %u frames: %u DL blocks, %u UL blocks, %u grants\n", air.frame - frame, air.blocks,
		       air.sent, air.grants);
		attach_blocks = air.blocks;
		const bool ok = up && session(56);
		frames = air.frame - frame;
		blocks = air.blocks;
		sent = air.sent;
		check(ok && conn.k == 1 && air.events == in_order && (air.acks & 7U) == 6,
		      ndi ? "first C-RNTI block new to the UE: SetupComplete and RES acknowledged, one Authentication Request,\n"
			    "    attach, DNS, ping, detach, release" :
			    "the UE took a late Msg4 copy for a C-RNTI block: the same");
		check(air.heard == air.blocks && air.empty_new == 0,
		      "every block reached the UE once, no frame without data was a new block to it");
	}
	printf("    %u frames in all, %u DL blocks, %u UL blocks\n", frames, blocks, sent);
	start(&net_eea2, &sub, 0);
	check(session(90) && conn.k == 1, "a new connection right after: attach again, ping of 90 bytes (3 DL blocks, 2 UL)");

	printf("    uplink HARQ: %u grants, the same process again after %u frames at the earliest\n", air.grants, harq.gap);
	check(harq.kept == 0, "uplink HARQ, maxHARQ-Tx 5: every grant finds its process empty and brings new data");
	/* The grant rule alone, a grant in every frame: the same process after 4 frames, which only maxHARQ-Tx 5 allows. */
	check(!harq_full(104, 100, 5) && harq_full(104, 100, 6) && tower_conn_grant_frame(104, 100) == 105,
	      "40 ms on a process is empty with maxHARQ-Tx 5 only; the rule never grants the last process again");
	harq.max_tx = 64;	/* No real value: the model is not blind, and what a full process costs */
	start(&net_eea2, &sub, -1);
	const bool done = session(56) != 0;
	printf("    a buffer kept 508 ms: %u of %u grants answered with the old block, the session %s\n", harq.kept, air.grants,
	       done ? "still ends well" : "fails");
	check(harq.kept, "a grant on a full process brings the old block again");
	harq.max_tx = 5;
	harq.kept = 0;

	printf("\n--- A card of PLMN 999-70: the tower's PLMN is the card's\n");
	struct tower_sub card = sub;
	strcpy(card.imsi, "999700000000001");
	strcpy(ue.sim.imsi, card.imsi);
	net_999 = net_eea2;
	check(tower_plmn(card.imsi, net_999.plmn) == 0 && !memcmp(net_999.plmn, "\x99\xf9\x07", 3), "PLMN 99 f9 07 from the IMSI");
	start(&net_999, &card, -1);
	check(session(56) && conn.k == 1, "attach (K_ASME of serving network 999-70), DNS, ping, detach, release");
	start(&net_999, &card, -1);
	memcpy(ue.s.nas.sn_id, net_eea2.plmn, 3);
	check(!run(1000, attached), "a UE that derives K_ASME for 001-01 there does not attach");
	strcpy(ue.sim.imsi, sub.imsi);
	sub.sqn = card.sqn;			/* One card's counter, whatever its name */

	printf("\n--- A re-attach with a protected Authentication Response (a phone that kept its EPS security context)\n");
	srb1_wrap = true;			/* The UE answers integrity protected, header 0x17 (24.301 4.4.5) */
	start(&net_eea2, &sub, -1);
	check(session(56) && conn.k == 1,
	      "the UE answers the challenge integrity protected: the tower reads past the header and attaches");
	start(&net_eea2, &sub, -1);		/* again, as a phone re-attaches with its GUTI */
	check(session(56) && conn.k == 1 && conn.bad_hdr == 0,
	      "a second protected re-attach: still attaches, no unexpected-NAS release");
	srb1_wrap = false;

	returning();

	printf("\n--- A ping while the phone's own traffic is refused\n");
	static const uint8_t other[4] = {8, 8, 8, 8}, dot[14] = {0x9c, 0x40, 3, 0x55, 0, 0, 0, 1, 0, 0, 0, 0, 0x50, 2};
	unsigned alone = 0, slowest = 0;
	uint8_t packet[128];
	start(&net_eea2, &sub, -1);
	run(1000, attached);
	s3_lte_up_start(&ue.up, &ue.s.bearer, &ue.s.as);
	s3_lte_up_set_sink(sink, NULL);
	for (unsigned i = 0; i < 40; i++) {
		if (i) for (unsigned j = 0; j < 8; j++) {
			ue_ip(packet, make_ip(packet, 6, net_eea2.ue_ip, other, dot, sizeof(dot), 40));
			for (unsigned k = 0; k < 8 + i % 7U; k++) step();
		}
		ue_ip(packet, make_ping(packet, net_eea2.ue_ip, net_eea2.ip, 56));
		const uint32_t frame = air.frame;
		while (!(heard_size == 84 && heard[9] == 1) && air.frame - frame < 1000) step();
		if (!i) alone = air.frame - frame;
		else if (air.frame - frame > slowest) slowest = air.frame - frame;
		run(1000, attached);
	}
	printf("    alone %u frames, behind bursts of 8 SYNs %u at most\n", alone, slowest);
	check(slowest <= alone + 40, "the ping waits for the blocks sent before it and one refusal at most");

	traffic();

	printf("\n--- Lost blocks\n");
	unsigned bad = 0, worst = 0, k_max = 0;
	for (unsigned how = 0; how < 2; how++) {
		for (unsigned i = 0; i < blocks; i++) {
			start(how ? &net_eea0 : &net_eea2, &sub, (int)(i & 1U) - 1);
			air.lose_dl = (int)i;
			air.lose_dci = how;
			const unsigned n = session(56);
			bad += !n;
			if (n > worst) worst = n;
			if (conn.k > k_max) k_max = conn.k;
		}
	}
	printf("    worst case %u frames\n", worst);
	check(bad == 0 && k_max == 1, "each DL block lost in turn, its PDSCH or its DCIs: the chain ends well, one request");
	for (unsigned i = 0, n; i < sent; i++) {
		start(&net_eea2, &sub, -1);
		air.lose_ul = (int)i;
		bad += !(n = session(56)) || conn.k != 1;
		if (n > worst) worst = n;
	}
	check(bad == 0, "each UL block lost in turn: the same");
	for (unsigned copies = 1; copies < 1U << TOWER_CONN_COPIES; copies++) {
		if (copies == (1U << TOWER_CONN_COPIES) - 1U) break;
		start(&net_eea2, &sub, -1);
		air.lose_copies = copies;
		bad += !session(56) || air.blocks != blocks || air.heard != blocks;
	}
	check(bad == 0, "one or two copies of every signalling block lost: no block more");
	unsigned gave_up = 0;
	for (unsigned i = 0; i < 300; i++) {
		start(i & 1U ? &net_eea0 : &net_eea2, &sub, (int)(i & 1U) - 1);
		air.percent = 10 + i % 3U * 10;
		const unsigned n = session(56);
		gave_up += !n && over();
		bad += !n && !over();
		if (conn.k > k_max) k_max = conn.k;
	}
	printf("    random losses of 10, 20, 30 %%: %u of 300 connections given up\n", gave_up);
	check(bad == 0 && k_max == 1, "300 connections with random losses: none stuck, never a second request");

	printf("\n--- Authentication\n");
	start(&net_eea2, &sub, -1);
	sub.sqn = 32;
	air.lose_dl = 1;			/* The first Authentication Request, too */
	check(session(56) && conn.k == 2 && (air.events >> TOWER_CONN_RESYNC & 1U),
	      "the HSS's SQN is old: synch failure, a second request, attached");
	struct tower_sub wrong = sub;
	wrong.key[0] ^= 1;
	start(&net_eea2, &wrong, -1);
	check(run(1000, over) && conn.k == 1 && (air.events >> TOWER_CONN_REFUSED & 1U) && ue.cause == 9 &&
	      ue.rrc == S3_LTE_RRC_DL_CONNECTION_RELEASE && t.state == TOWER_ATTACH_RELEASED,
	      "wrong key: MAC failure, no second request, reject 9, release");
	strcpy(wrong.imsi, "001010000000009");
	start(&net_eea2, &wrong, -1);
	check(run(1000, over) && conn.k == 0 && ue.cause == 15 && ue.rrc == S3_LTE_RRC_DL_CONNECTION_RELEASE,
	      "another IMSI: no request, reject 15, release");

	printf("\n--- A long Attach Request\n");
	static const struct { uint16_t size; uint8_t pieces; const char *order; } longs[] = {
		{127, 1, "0"}, {128, 1, "0"}, {129, 1, "0"}, {224, 1, "0"}, {224, 2, "01"}, {224, 3, "012"}, {255, 2, "01"},
		{255, 3, "012"},
	};
	for (unsigned i = 0; i < sizeof(longs) / sizeof(longs[0]); i++) {
		big.size = longs[i].size;
		big.pieces = longs[i].pieces;
		big.order = longs[i].order;
		start(i & 1U ? &net_eea0 : &net_eea2, &sub, -1);
		const unsigned n = session(56), want = 3U << big.pieces;
		bad += !n || conn.k != 1 || air.events != in_order || (air.acks & want) != want || conn.req_size != big.size;
		if (big.pieces > 1) printf("    %u bytes in %u pieces: %u frames\n", (unsigned)big.size, big.pieces, n);
	}
	check(bad == 0, "127, 128, 129, 224 bytes whole; 224 and 255 in 2 pieces (the first fills the 173-byte grant), in 3:\n"
			"    attach, DNS, ping, detach, release on the later RLC numbers");
	for (unsigned i = 0; i < 6; i++) {
		start(&net_eea2, &sub, -1);
		air.lose_ul = (int)i;
		bad += !session(56) || conn.k != 1;
	}
	check(bad == 0, "224 bytes in 3 pieces, each of the first UL blocks lost in turn: the same");
	/* One octet more than the tower takes, one that fills sdu[] (288, 9 of them headers), one more, many more. */
	static const uint16_t over_size[] = {256, 279, 280, 400};
	for (unsigned i = 0; i < 4; i++) {
		big.size = over_size[i];
		big.pieces = 3;
		big.order = "012";
		start(&net_eea2, &sub, -1);
		bad += run(TOWER_CONN_POLL * TOWER_CONN_POLLS + 60, attached) || !over() || conn.k;
		big.size = 0;
		start(&net_eea2, &sub, -1);
		bad += !run(1000, attached) || conn.k != 1;
	}
	check(bad == 0, "256, 279, 280, 400 bytes: no answer, the connection is given up; the next one attaches");
	big.size = 224;
	big.order = "120";
	start(&net_eea2, &sub, -1);
	/* No NACK any more: a full block without a BSR gets the next grant at once, before a STATUS is due. */
	check(session(56) && conn.k == 1 && air.nacks <= 1 && (air.acks >> 3 & 3U) == 3,
	      "the first piece comes last: the others wait for it (next grant at once, or a STATUS asks), then the same");
	big.order = "01";
	start(&net_eea2, &sub, -1);
	check(run(40, over) == false && tower_conn_live(&conn) && conn.k == 0 && air.blocks == 0 &&
	      run(TOWER_CONN_POLL * TOWER_CONN_POLLS + 10, over),
	      "the last piece never comes: the connection is live (SRs are heard), then given up");
	big.size = 0;

	printf("\n--- The UE goes away\n");
	const unsigned give_up = (TOWER_CONN_POLLS + 2U) * (TOWER_CONN_POLL + TOWER_CONN_COPIES + 2U);
	unsigned longest = 0;
	for (unsigned at = 2; at <= attach_blocks; at++) {
		start(&net_eea2, &sub, -1);
		for (unsigned i = 0; i < 1000 && air.blocks < at; i++) step();
		const uint32_t frame = air.frame;
		air.gone = true;
		bad += !run(TOWER_CONN_PROBE + 2 * give_up, over) || conn.k > 1;
		if (at == 2) printf("    after the Authentication Request: given up %u frames later\n", air.frame - frame);
		if (air.frame - frame > longest) longest = air.frame - frame;
	}
	printf("    at most %u frames later\n", longest);
	check(bad == 0, "after any DL block: the connection ends by itself, no second request");
	start(&net_eea2, &sub, -1);
	bool ok = run(1000, attached);
	uint32_t frame = air.frame;
	unsigned n = air.blocks;
	air.gone = true;
	ok = ok && run(TOWER_CONN_PROBE + 2 * give_up, over) && air.frame - frame > TOWER_CONN_PROBE;
	printf("    attached, then gone: over %u frames later\n", air.frame - frame);
	check(ok && air.blocks - n == 2U * TOWER_CONN_POLLS + 1U && t.state == TOWER_ATTACH_RELEASED,
	      "attached, then gone: 4 probes without an answer, the release 5 times, over");
	start(&net_eea2, &sub, -1);
	ok = run(1000, attached);
	frame = air.frame;
	n = air.blocks;
	ok = ok && !run(TOWER_CONN_IDLE - 100, over) && t.state == TOWER_ATTACH_ACTIVE;
	const unsigned probes = air.blocks - n;
	ok = ok && run(100 + give_up, over) && ue.rrc == S3_LTE_RRC_DL_CONNECTION_RELEASE;
	printf("    attached and silent: %u probes answered, released after %u frames\n", probes, air.frame - frame);
	check(ok && probes >= TOWER_CONN_IDLE / TOWER_CONN_PROBE - 1U && probes <= TOWER_CONN_IDLE / TOWER_CONN_PROBE,
	      "attached and silent: the UE answers every probe, released after the inactivity time");

	printf("    uplink HARQ: the same process again after %u frames at the earliest: empty up to maxHARQ-Tx %u\n", harq.gap,
	       (10U * harq.gap - 5U) / 8U + 1U);
	check(harq.kept == 0 && harq.gap >= 4, "uplink HARQ in every run above: no grant on a full process");
	printf("\n%s (%d checks failed)\n", failures ? "tower_conn: FAIL" : "tower_conn: PASS", failures);
	return failures != 0;
}
