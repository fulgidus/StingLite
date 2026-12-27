/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Phones (nr_ue.c) on one cell (nr_core.c), over a channel that carries one block at a time and loses some: sign-in, packets, texts, pages, several at
 * once, a call; and what must not happen: wrong keys, unknown cards, replays, false cells, broken blocks. The blocks of some runs go to
 * run_<name>.txt for tshark, the keys to run_<name>.keys and .kamf (nas_check.py). Keys: TS 35.208 test set 1 with one byte changed a card; 001-01. */
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "nr_call.h"
#include "nr_core.h"
#include "nr_ue.h"
#ifdef TOWER_HOST
#include "tower_host.h"
#endif

enum { most = 3, down_bytes = 133, up_bytes = 116 };	/* the S3 cell's blocks */
static int failures;
static void check(bool ok, const char *what)
{
	printf("  %-112s %s\n", what, ok ? "ok" : "FAIL");
	failures += !ok;
}

static struct tower_net net;
static struct nr_sub subs[most];
static struct nr_box boxes[most];
static struct nr_core cells[most];
static struct s3_softsim_profile sim[most];
static struct s3_softsim_sequence sequence[most];
static struct phone {
	struct nr_ue ue;
	struct nr_call call;
	uint16_t crnti;
	bool on, deaf;			/* on: gets a connection when it needs one; deaf: its radio link is gone */
	uint32_t again;			/* not before: its next access */
	unsigned pings, packets, texts;
	size_t size;
	uint8_t ip[1600];		/* the last packet that came */
	char from[24], text[164];
} phones[most];
static struct phone *const one = phones;
static unsigned contexts, loss, turn, block_ms;	/* block_ms: from planning a block to its end, and nothing else meanwhile */
static uint32_t now;
static unsigned down;			/* blocks from the cell */
static uint16_t next_rnti;
static int bad;				/* errors of the layers without a loss */
static struct nr_text console;		/* the last text to the cell itself */

static void hex(const char *s, uint8_t *out) { for (unsigned i = 0, v; i < 16; i++) sscanf(s + 2 * i, "%2x", &v), out[i] = (uint8_t)v; }
static void entropy(uint8_t out[16]) { for (unsigned i = 0; i < 16; i++) out[i] = (uint8_t)(rand() >> 6); }
static bool lost(void) { return (unsigned)rand() % 100 < loss; }

static void ip_in(void *context, const uint8_t *ip, size_t size)
{
	struct phone *p = context;
	if (nr_call_in(&p->call, ip, size, now)) return;
	memcpy(p->ip, ip, p->size = size);
	*(ip[9] == 1 && ip[20] == 0 ? &p->pings : &p->packets) += 1;
}
static void text_in(void *context, const char *from, const char *text)
{
	struct phone *p = context;
	strcpy(p->from, from), strcpy(p->text, text), p->texts++;
}
static void console_in(void *context, unsigned who, const char *to, const char *text) { strcpy(console.number, to), strcpy(console.text, text), console.kind++; }

static void begin(unsigned n, unsigned percent)		/* connections, lost blocks */
{
	memset(subs, 0, sizeof(subs)), memset(boxes, 0, sizeof(boxes)), memset(cells, 0, sizeof(cells)), memset(phones, 0, sizeof(phones)), memset(sequence, 0, sizeof(sequence));
	memset(&console, 0, sizeof(console));
	nr_net_init(&net, 1, 1);
	contexts = n, loss = percent, now = 1000, turn = 0, bad = 0, block_ms = 12, next_rnti = 0x4601;
	for (unsigned i = 0; i < most; i++) {
		hex("465b5ce8b199b49faa5f0a2ee238a6bc", subs[i].card.key), hex("cd63cb71954a9f4e48a5994e37a02baf", subs[i].card.opc);
		subs[i].card.key[0] ^= (uint8_t)i, subs[i].card.amf[0] = 0x80, subs[i].card.sqn = 32;
		sprintf(subs[i].card.imsi, "00101000000000%u", i + 1);
		sprintf(boxes[i].number, "9991000%u", i + 1);
		memcpy(sim[i].key, subs[i].card.key, 16), memcpy(sim[i].opc, subs[i].card.opc, 16), strcpy(sim[i].imsi, subs[i].card.imsi);
		struct nr_ue *u = &phones[i].ue;
		nr_ue_init(u, &sim[i], &sequence[i]);
		nr_ue_cell(u, 1, 1, 2);
		u->ip_in = ip_in, u->text_in = text_in, u->context = &phones[i];
	}
	for (unsigned i = 0; i < n; i++) {
		nr_core_init(&cells[i], &net, subs, most);
		cells[i].shift = (const uint8_t[]){6, 3, 9}[i], cells[i].boxes = boxes, cells[i].console = "15550100", cells[i].text_in = console_in;
	}
}

/* The logs for tshark: the MAC blocks of phone 0, after TS 38.321's framing by the mac-nr dissector. */
static FILE *log_file;
static void log_block(bool down, bool page, const uint8_t *mac, size_t n)
{
	if (!log_file) return;
	fprintf(log_file, "0000 6d 61 63 2d 6e 72 01 %02x %s 03 00 01 06 00 01", down, page ? "01 02 ff fe" : "03 02 01 00");
	for (size_t i = 0; i < n; i++) fprintf(log_file, " %02x", mac[i]);
	fprintf(log_file, "\n");
}
/* A random access with Msg3 and Msg4; every phone that waits for one hears it. */
static void access(struct phone *p)
{
	uint8_t msg3[7], mac[256], dice[16];
	struct nr_core *c;
	entropy(dice);
	p->again = now + 60 + (unsigned)rand() % 60;
	if (nr_ue_msg3(&p->ue, dice, msg3, 7) != 7 || lost()) return;
	log_block(false, false, msg3, 7);
	const uint16_t rnti = next_rnti++;
	if (nr_core_access(cells, contexts, msg3, 7, rnti, now, &c) != NR_MSG3_REQUEST) return;
	const size_t size = (size_t)nr_core_msg4(c, NULL, 0);
	nr_core_msg4(c, mac, size);
	log_block(true, false, mac, size);
	if (lost()) return;
	for (unsigned i = 0; i < most; i++) if (&phones[i] != p && phones[i].ue.state == NR_UE_SETUP && nr_ue_msg4(&phones[i].ue, mac, size, now)) bad++;	/* not its */
	if (nr_ue_msg4(&p->ue, mac, size, now) == 1) p->crnti = rnti;
	else bad++;
}

static struct phone *who(uint16_t rnti)
{
	for (unsigned i = 0; i < most; i++) if (phones[i].ue.state > NR_UE_SETUP && phones[i].crnti == rnti) return &phones[i];
	return NULL;
}

/* What the radio does next: an access, or a block of the next connection that has one (up before down); then the pages of the frames that went by. */
static void step(void)
{
	uint8_t mac[256], fresh[16], pcch[8];
	const uint32_t was = now;
	for (unsigned i = 0; i < contexts; i++) nr_core_tick(&cells[i], now);
	for (unsigned i = 0; i < most && now == was; i++) {
		struct phone *p = &phones[i];
		nr_ue_tick(&p->ue, now);
		if (p->on && !p->deaf && p->ue.state <= NR_UE_SETUP && (int32_t)(now - p->again) >= 0 && (!p->ue.registered || p->ue.paged || p->ue.state == NR_UE_SETUP)) access(p), now += 20;
	}
	for (unsigned k = 0; now == was && k < 2 * contexts; k++, turn++) {
		struct nr_core *c = &cells[turn / 2 % contexts];
		struct phone *p = who(c->crnti);
		if (!nr_core_live(c) || c->state < NR_CORE_SETUP) continue;
		if (turn % 2) {
			if (nr_core_dl(c, mac, down_bytes, now) <= 0) continue;
			down++;
			now += block_ms;
			log_block(true, false, mac, down_bytes);
			if (p && !p->deaf && !lost() && nr_ue_dl(&p->ue, mac, down_bytes, now) && !loss) bad++;
		} else {
			if (!nr_core_grant(c) && !(p && !p->deaf && nr_ue_waiting(&p->ue))) continue;	/* the second: a scheduling request */
			now += block_ms;
			if (!p || p->deaf) continue;
			entropy(fresh);
			(void)nr_ue_ul(&p->ue, mac, up_bytes, now);
			log_block(false, false, mac, up_bytes);
			if (!lost() && nr_core_ul(c, mac, up_bytes, now, fresh) && !loss) bad++;
		}
	}
	if (now == was) now++;
	for (uint32_t f = was / 10 + 1; f <= now / 10; f++) {
		if (!(f & 1) || nr_core_page(cells, f % 1024, pcch) != 8) continue;
		log_block(true, true, pcch, 8);
		for (unsigned i = 0; i < most; i++) if (phones[i].on && !phones[i].deaf && (f - nr_ue_id(&phones[i].ue)) % 128 == 0 && !lost()) (void)nr_ue_paged(&phones[i].ue, pcch, 8);
	}
}
static void wait(unsigned ms) { for (const uint32_t t = now; now - t < ms;) step(); }
static unsigned online(void)
{
	unsigned n = 0;
	for (unsigned i = 0; i < most; i++) n += phones[i].ue.state == NR_UE_ONLINE;
	return n;
}
static unsigned until_online(unsigned n, unsigned ms) { const uint32_t t = now; while (online() < n && now - t < ms) step(); return now - t; }
static bool sign_in(unsigned n)
{
	for (unsigned i = 0; i < n; i++) phones[i].on = true;
	(void)until_online(n, 20000), wait(100);
	return online() == n;
}

static unsigned sum(const uint8_t *p, size_t n)
{
	uint32_t s = 0;
	for (; n > 1; p += 2, n -= 2) s += (unsigned)p[0] << 8 | p[1];
	while (s >> 16) s = (s & 0xffff) + (s >> 16);
	return ~s & 0xffff;
}
/* n (even) bytes of body. */
static size_t packet(struct phone *p, uint8_t *ip, const uint8_t to[4], uint8_t protocol, const uint8_t *body, size_t n)
{
	const uint8_t head[20] = {0x45, 0, (uint8_t)((20 + n) >> 8), (uint8_t)(20 + n), 0, 0, 0, 0, 64, protocol, 0, 0, p->ue.ip[0], p->ue.ip[1], p->ue.ip[2], p->ue.ip[3], to[0], to[1], to[2], to[3]};
	memcpy(ip, head, 20), memcpy(ip + 20, body, n);
	const unsigned s = sum(ip, 20);
	ip[10] = (uint8_t)(s >> 8), ip[11] = (uint8_t)s;
	return 20 + n;
}
#ifdef TOWER_HOST
static uint8_t out_there[1500], for_phone[1500];	/* the PC's end of the internet path, made up */
static size_t out_size, in_size;
static bool no_host, stream;	/* stream: the same packet again and again */
bool tower_host_on(void) { return !no_host; }
void tower_host_up(const uint8_t *ip, size_t size) { memcpy(out_there, ip, size), out_size = size; }
size_t tower_host_down(const uint8_t ue[4], uint8_t *ip, size_t capacity)
{
	const size_t n = in_size;
	if (stream) in_size = n;
	if (!n || n > capacity || memcmp(ue, for_phone + 16, 4)) return 0;
	return memcpy(ip, for_phone, n), in_size = stream ? n : 0, n;
}

static bool ping(struct phone *p);
static void internet(void)
{
	static const uint8_t far[4] = {192, 0, 2, 1};
	enum { most_ip = TOWER_HOST_MTU };
	uint8_t p[most_ip], body[most_ip - 20] = {0x30, 0, 0, 80, (most_ip - 20) >> 8, (most_ip - 20) & 255};
	unsigned whole = 0;
	for (unsigned i = 8; i < sizeof(body); i++) body[i] = (uint8_t)(i * 7);
	begin(1, 0);
	check(sign_in(1) && one->ue.mtu >= most_ip, "internet: packets of the PC program's size are allowed");
	for (unsigned k = 0; k < 50; k++) {
		loss = k % 2 ? 10 : 0;
		body[9] = (uint8_t)k;
		const size_t n = packet(one, p, far, 17, body, sizeof(body));
		out_size = one->size = 0;
		(void)nr_ue_send_ip(&one->ue, p, n);
		memcpy(for_phone, p, n), memcpy(for_phone + 12, far, 4), memcpy(for_phone + 16, one->ue.ip, 4), in_size = n;
		wait(1500);
		whole += out_size == n && !memcmp(out_there, p, n) && one->size == n && !memcmp(one->ip, for_phone, n);
	}
	/* A download, and a radio link that breaks in the middle of it; the phone notices, or the cell gives up first. Then all must go as before. */
	unsigned back = 0;
	for (unsigned k = 0; k < 40; k++) {
		begin(1, 0), srand(k), (void)sign_in(1);
		const size_t n = packet(one, p, one->ue.ip, 17, body, 780);
		memcpy(for_phone, p, n), memcpy(for_phone + 12, far, 4), in_size = n, stream = true;
		wait(300), loss = 60;
		for (unsigned i = 0; i < 6; i++) (void)nr_ue_send_ip(&one->ue, p, packet(one, p, net.ip, 1, body, 400)), wait(40);
		one->deaf = true, wait(k % 2 ? 3000 : 200), one->deaf = false, loss = 0;
		nr_ue_lost(&one->ue), one->ue.paged = true;		/* comes back with a service request */
		(void)until_online(1, 3000);
		one->packets = 0, wait(3000);
		const unsigned came = one->packets;
		stream = false, in_size = 0, wait(500);
		back += came > 20 && ping(one);
	}
	loss = 0;
	printf("  after a broken link: %u of 40 come back to life\n", back);
	check(back == 40, "a link that breaks in a download: the next connection carries data again, both ways");
	check(whole == 50, "50 packets out and 50 in at the same time, half of them with 10 % lost blocks: all whole");
}
#endif

static FILE *file(const char *run, const char *kind)
{
	char name[40];
	snprintf(name, sizeof(name), "run_%s.%s", run, kind);
	return fopen(name, "w");
}
static void start_log(const char *run)
{
	FILE *f = file(run, "counts");
	fprintf(f, "%u %u\n", one->ue.nas.tx, one->ue.nas.rx), fclose(f);
	log_file = file(run, "txt");
}
static void end_log(const char *run)
{
	const struct nr_link *l = &one->ue.link;
	const uint8_t *k[] = {l->k_rrc_enc, l->k_up_enc, l->k_rrc_int, l->k_up_int};
	fclose(log_file), log_file = NULL;
	FILE *f = file(run, "keys");
	fprintf(f, "1");
	for (unsigned i = 0; i < 4; i++) for (unsigned j = fprintf(f, ",\"") * 0; j <= 16; j++) j < 16 ? fprintf(f, "%02x", k[i][j]) : fprintf(f, "\"");
	fclose(f), f = file(run, "kamf");
	for (unsigned j = 0; j < 32; j++) fprintf(f, "%02x", one->ue.nas.kamf[j]);
	fclose(f);
}

static void send_ping(struct phone *p, const uint8_t to[4])
{
	uint8_t b[208] = {8, 0, 0, 0, 0, 7, 0, 1, 1, 2, 3}, ip[300];
	const unsigned s = sum(b, sizeof(b));
	b[2] = (uint8_t)(s >> 8), b[3] = (uint8_t)s;
	(void)nr_ue_send_ip(&p->ue, ip, packet(p, ip, to, 1, b, sizeof(b)));
}
static bool ping(struct phone *p)
{
	const unsigned had = p->pings;
	send_ping(p, net.ip);
	wait(400);
	return p->pings == had + 1 && p->size == 228 && !sum(p->ip, 20) && !sum(p->ip + 20, 208) && p->ip[28] == 1;
}
static void udp(struct phone *p, unsigned card)		/* to the phone of this card */
{
	uint8_t ip[64], to[4];
	memcpy(to, net.ue_ip, 4), to[3] = (uint8_t)(to[3] + card);
	(void)nr_ue_send_ip(&p->ue, ip, packet(p, ip, to, 17, (const uint8_t[]){0x13, 0x89, 0x13, 0x89, 0, 12, 0, 0, 1, 2, 3, 4}, 12));
}

static void alone(const char *run, bool cipher)
{
	char longest[161], back[16];
	uint8_t ip[64], q[40] = {0x12, 0x34, 0, 53, 0, 38, 0, 0, 0xab, 0xcd, 1, 0, 0, 1, 0, 0, 0, 0, 0, 0, 5, 't', 'o', 'w', 'e', 'r', 3, 'l', 'a', 'b', 0, 0, 1, 0, 1};
	static const uint8_t far[4] = {8, 8, 8, 8};
	struct nr_ue *const u = &one->ue;
	printf("--- one phone: %s\n", run);
	begin(1, 0);
	net.cipher = cipher;
	start_log(run);
	check(sign_in(1) && !bad && !memcmp(u->ip, net.ue_ip, 4) && !memcmp(u->dns, net.ip, 4) && u->mtu == NR_SDU_BYTES - 32 && u->link.secure && u->nas.nea == (cipher ? 2 : 0) && u->ded.there,
	      "signed in: address, DNS server, MTU; integrity on; ciphering and radio settings as set");
	const bool pinged = ping(one);
	(void)nr_ue_send_ip(u, ip, packet(one, ip, net.ip, 17, q, 38)), wait(300);
	const bool named = one->packets == 1 && !memcmp(one->ip + one->size - 4, net.ip, 4);
	(void)nr_ue_send_ip(u, ip, packet(one, ip, far, 17, q, 38)), wait(300);
	check(pinged && named && one->packets == 2 && one->ip[9] == 1 && one->ip[20] == 3, "ping, the cell's own name; a packet to anywhere else is refused, not forwarded");
	for (unsigned i = 0; i < 160; i++) longest[i] = "The quick brown fox jumps over 13 lazy dogs @ $5_"[i % 49];
	longest[160] = '\0';
	const int a = nr_ue_send_text(u, "+15550100", "Hello from the phone"), b = nr_core_text(cells, "+99910001", "1234", longest);
	wait(1500);
	check(!a && console.kind == 1 && !strcmp(console.text, "Hello from the phone") && u->text_state == NR_TEXT_REPORT, "a text from the phone to the cell's console: there, and reported so");
	check(!b && one->texts == 1 && !strcmp(one->from, "1234") && !strcmp(one->text, longest) && !boxes[0].size, "a text of 160 letters to the phone: the same");
	const uint64_t sqn = subs[0].card.sqn;
	nr_core_release(cells), wait(1300);
	end_log(run);
	snprintf(back, sizeof(back), "%s_back", run);
	const bool idle = u->state == NR_UE_IDLE && u->released && cells->state == NR_CORE_OVER && !nr_core_page(cells, nr_ue_id(u), ip);
	start_log(back);
	(void)nr_core_text(cells, "99910001", "1234", "Wake up");
	const unsigned ms = until_online(1, 5000);
	check(idle && ping(one) && ms < 2000 && one->texts == 2 && !strcmp(one->text, "Wake up") && subs[0].card.sqn == sqn, "asleep, no page without a reason; paged for a text, back without a new challenge");
	end_log(back);
	wait(3000);					/* a quiet phone, as most are when they are switched off */
	const int left = nr_ue_leave(u);
	one->on = false, down = 0;
	const uint32_t t = now;
	while (nr_core_live(cells) && now - t < 3000) step();
	const unsigned took = now - t;
	wait(300);
	check(down <= 1 && took < 200 && !left && u->state == NR_UE_IDLE && !u->registered && !subs[0].registered && cells->state == NR_CORE_OVER, "signed off: both sides forget, after one more block at most");
	check(sign_in(1) && ping(one) && subs[0].card.sqn == sqn + 1 && !bad, "and signed in anew");
}

/* A NAS message of another make of phone, in the place of ours. type 0: plain; 1 with old: signed with keys the cell does not know. */
static int drop(void *context, unsigned rb, uint8_t *sdu, size_t size) { return 0; }
static int say(uint8_t type, bool old, const uint8_t *plain, size_t n)
{
	uint8_t nas[NR_NAS_BYTES] = {0x7e, 1, 0xde, 0xad, 0xbe, 0xef, 9}, mac[256], fresh[16];
	struct nr_link *l = &one->ue.link;
	const unsigned rb = l->rb[NR_SRB2].cfg.lcid ? NR_SRB2 : NR_SRB1;
	size_t room = 220;
	memcpy(nas + 7, plain, n);
	const int size = old ? 7 + (int)n : type ? nr_nas_seal(&one->ue.nas, false, type, nas, n) : (int)n;
	const uint8_t *msg = old || type ? nas : nas + 7;
	uint8_t *to = nr_link_room(l, rb, &room);
	nr_link_commit(l, rb, cells->state == NR_CORE_SETUP ? nr_rrc_setup_complete(0, 0, msg, (size_t)size, -1, to, room) : nr_rrc_information(true, 0, msg, (size_t)size, to, room));
	int rc = 0;
	entropy(fresh);
	for (unsigned i = 0; i < 12 && !rc; i++) {
		if (nr_core_dl(cells, mac, down_bytes, now += 5) > 0) (void)nr_link_rx(l, mac, down_bytes, now, &(struct nr_mac_in){0});
		if (nr_link_tx(l, mac, up_bytes, now)) rc = nr_core_ul(cells, mac, up_bytes, now, fresh);
	}
	return rc;
}
static void stranger(void)	/* connected, and our phone's own first message is gone */
{
	struct nr_link *l = &one->ue.link;
	begin(1, 0);
	access(one);
	l->deliver = drop, l->tx_used = 0, l->rb[NR_SRB1].tx_sn = l->rb[NR_SRB1].tx_count = 0;
}

#ifdef TOWER_HOST
static int keep(void *context, unsigned rb, uint8_t *sdu, size_t n) { (void)context; return rb == NR_DRB2 ? memcpy(one->ip, sdu, one->size = n), 0 : 0; }
static bool there_and_back(const uint8_t *p, size_t n)	/* the phone's packet; what comes back is in one->ip */
{
	struct nr_link *const l = &one->ue.link;
	uint8_t mac[256], fresh[16];
	size_t room = n;
	uint8_t *to = nr_link_room(l, NR_DRB2, &room);
	out_size = one->size = 0;
	if (!to || room < n || nr_link_commit(l, NR_DRB2, (memcpy(to, p, n), (int)n))) return false;
	for (unsigned i = 0; i < 60; i++) {
		nr_core_tick(cells, now += 5);
		if (nr_core_dl(cells, mac, down_bytes, now) > 0) (void)nr_link_rx(l, mac, down_bytes, now, &(struct nr_mac_in){0});
		if (nr_link_tx(l, mac, up_bytes, now)) (void)nr_core_ul(cells, mac, up_bytes, now, fresh);
	}
	return out_size == n && !memcmp(out_there, p, n);
}
static void show(FILE *f, const uint8_t *p, size_t n) { for (size_t i = 0; i < n; i++) fprintf(f, i ? " %02x" : "000000 %02x", p[i]); fputc('\n', f); }
/* The phone's end of a TCP connection to the cell's silent server; tshark judges the packets (run.sh). */
static void connection(const uint8_t server[4])
{
	static const struct { uint8_t flags; unsigned n, answer; } t[] = {{2, 0, 0x12}, {0x10, 0, 0}, {0x18, 536, 0x10}, {0x18, 301, 0x10}, {0x11, 0, 0x11}, {0x10, 0, 0}};
	uint32_t seq = 0xffffff00, ack = 0;
	unsigned right = 0;
	FILE *f = fopen("ims_tcp.hex", "w");
	no_host = true;
	for (unsigned k = 0; k < sizeof(t) / sizeof(t[0]); k++) {
		uint8_t p[600], s[12 + 20 + 536] = {10, 45, 1, 2, 10, 45, 1, 1, 0, 6, 0, (uint8_t)(20 + t[k].n)}, *b = s + 12;
		const uint8_t head[] = {0xc3, 0x50, 0x13, 0xc4, (uint8_t)(seq >> 24), (uint8_t)(seq >> 16), (uint8_t)(seq >> 8), (uint8_t)seq, 0, 0, 0, (uint8_t)ack, 0x50, t[k].flags, 0xff, 0xff};
		memcpy(b, head, sizeof(head)), memset(b + 20, 'a', t[k].n), s[10] = (uint8_t)((20 + t[k].n) >> 8);
		if (t[k].n & 1) b[20 + t[k].n] = 0;
		const unsigned c = sum(s, 32 + t[k].n + (t[k].n & 1));
		b[16] = (uint8_t)(c >> 8), b[17] = (uint8_t)c;
		const size_t n = packet(one, p, server, 6, b, 20 + t[k].n);
		const bool up = there_and_back(p, n);
		show(f, p, n);
		seq += t[k].n + (t[k].flags >> 1 & 1) + (t[k].flags & 1);
		if (!t[k].answer) { right += up && !one->size; continue; }
		const uint8_t *q = one->ip;
		right += up && one->size == 40 && q[33] == t[k].answer && ((uint32_t)q[28] << 24 | (uint32_t)q[29] << 16 | (uint32_t)q[30] << 8 | q[31]) == seq && q[27] == ack;
		ack += (t[k].answer >> 1 & 1) + (t[k].answer & 1);
		show(f, q, one->size);
	}
	no_host = false, fclose(f);
	check(right == 6, "no server on the PC: the phone's connection is taken, all it sends too, nothing is said; closed");
}
/* The session for calls is there: a packet each way through its own bearer, the longest; and one with a false sender. */
static void server_packets(void)
{
	static const uint8_t server[4] = {10, 45, 1, 1}, own[4] = {10, 45, 1, 2};
	struct nr_link *const l = &one->ue.link;
	uint8_t p[TOWER_HOST_MTU], body[sizeof(p) - 20] = {0x13, 0xc4, 0x13, 0xc4, sizeof(body) >> 8, sizeof(body) & 255};
	bool good[2] = {false, false};
	l->net = true, nr_link_bearer(l, NR_DRB2, &cells->link.rb[NR_DRB2].cfg), l->net = false, l->deliver = keep;	/* the cell's settings turned round */
	for (unsigned k = 0; k < 2; k++) {
		memcpy(one->ue.ip, own, 4), one->ue.ip[2] ^= (uint8_t)k;
		const size_t n = packet(one, p, server, 17, body, sizeof(body));
		in_size = 0;
		if (!k) memcpy(for_phone, p, n), memcpy(for_phone + 12, server, 4), memcpy(for_phone + 16, own, 4), in_size = n;
		const bool up = there_and_back(p, n);
		good[k] = k ? !out_size : up && one->size == n && !memcmp(one->ip, for_phone, n);
	}
	check(good[0], "the session for calls: a whole packet to the PC and one back, on its own bearer");
	check(good[1], "... with another sender than its address: dropped");
	memcpy(one->ue.ip, own, 4);
	connection(server);
}
#endif

static void other_phones(void)
{
	/* A commercial phone's first message (another network's number, four octets of algorithms) and its whole one, with seven elements ours never sends. */
	static const uint8_t first[] = {0x7e, 0, 0x41, 0x09, 0, 11, 0xf2, 0x00, 0xf1, 0x20, 7, 1, 2, 9, 9, 9, 9, 0x2e, 4, 0xf0, 0x70, 0xf0, 0x70};
	static const uint8_t number[] = {0x7e, 0, 0x5c, 0, 13, 1, 0, 0xf1, 0x10, 0xf0, 0xff, 0, 0, 0, 0, 0, 0, 0x10};
	static const uint8_t complete[] = {0x7e, 0, 0x5e, 0x77, 0, 9, 0x35, 0, 0, 0, 0, 0, 0, 0, 0xf1, 0x71, 0, 71, 0x7e, 0, 0x41, 0x09, 0, 13, 1, 0, 0xf1, 0x10, 0xf0, 0xff, 0, 0, 0, 0, 0, 0, 0x10,
		0x10, 5, 3, 0, 0, 0, 0, 0x2e, 4, 0xf0, 0x70, 0xf0, 0x70, 0x2f, 5, 4, 1, 0, 0, 1, 0x52, 0, 0xf1, 0x10, 0, 0, 1, 0x17, 7, 0xf0, 0x70, 0xc0, 0x40, 0x19, 0x80, 0xb0, 0xb0, 0x18, 1, 1, 0x51, 1, 0,
		0x74, 0, 0, 0x53, 1, 1, 0x6e, 1, 0x55};
	static const uint8_t done[] = {0x7e, 0, 0x43}, data[] = {0x7e, 0, 0x67, 1, 0, 7, 0x2e, 1, 9, 0xc1, 0xff, 0xff, 0x93, 0x12, 1, 0x81};
	static const uint8_t ims[] = {0x7e, 0, 0x67, 1, 0, 14, 0x2e, 2, 8, 0xc1, 0xff, 0xff, 0x93, 0x7b, 0, 4, 0x80, 0, 0x0c, 0, 0x12, 2, 0x81, 0x25, 4, 3, 'i', 'm', 's'}, server[4] = {10, 45, 1, 1};
	static const uint8_t policy[] = {0x7e, 0, 0x67, 5, 0, 3, 1, 2, 3}, what[] = {0x7e, 0, 0x99, 1, 2, 3};
	uint8_t yes[21] = {0x7e, 0, 0x57, 0x2d, 16};
	struct nr_ue *const u = &one->ue;
	printf("--- other makes of phone\n");
	for (unsigned k = 0; k < 2; k++) {	/* calls: refused as the cell comes; switched on */
		stranger();
		if (k) cells->call_server = server;
		int rc = say(0, false, first, sizeof(first)) | say(0, false, number, sizeof(number));
		memcpy(yes + 5, cells->res_star, 16);
		memcpy(u->nas.kamf, cells->kamf, 32);
		rc |= say(0, false, yes, sizeof(yes));
		nr_nas_sec_start(&u->nas, 2);
		rc |= say(4, false, complete, sizeof(complete));
		check(!rc && cells->state == NR_CORE_RRC_SECURITY && cells->caps_size == 4 && subs[0].texts, "its unknown number and elements: asked for the card's, challenged, all read");
		nr_link_keys(&u->link, u->nas.kamf, 0, 2);
		u->link.secure = true;
		uint8_t *to = nr_link_room(&u->link, NR_SRB1, &(size_t){16});
		nr_link_commit(&u->link, NR_SRB1, nr_rrc_simple(NR_RRC_SECURITY_COMPLETE, cells->transaction, to, 16));
		u->link.cipher_tx = u->link.cipher_rx = true;
		u->link.rb[NR_SRB1].rx_count = cells->link.rb[NR_SRB1].tx_count;
		rc = say(2, false, done, sizeof(done)) | say(2, false, data, sizeof(data)) | say(2, false, ims, sizeof(ims)) | say(2, false, policy, sizeof(policy));
		const bool two = k && NR_RX_BYTES >= NR_RX_TWO;
		check(!rc && cells->state == NR_CORE_ACTIVE && subs[0].registered && subs[0].session == 1 && cells->ims == 3 && subs[0].calls == (two ? 2 : 0) && !cells->link.rb[NR_DRB2].cfg.lcid == !two,
		      two ? "its session for calls, switched on: accepted, with a data bearer of its own" : "its session for calls: refused, but noted; the data session stays");
#ifdef TOWER_HOST
		if (two) server_packets();
#endif
		check(say(2, false, what, sizeof(what)) == -ENOTSUP && cells->state == NR_CORE_ACTIVE, "a message of tomorrow: left aside");
	}
	/* One that still has the keys of a sign-in the cell has forgotten, and signs with them, as a commercial modem did. */
	static const uint8_t request[] = {0x7e, 0, 0x41, 0x19, 0, 13, 1, 0, 0xf1, 0x10, 0xf0, 0xff, 0, 0, 0, 0, 0, 0, 0x10, 0x2e, 2, 0xa0, 0x20}, in_use[] = {0x7e, 0, 0x59, 71}, no[] = {0x7e, 0, 0x5f, 23};
	uint8_t weak[sizeof(request)], mac[256];
	stranger();
	const bool other = !say(1, true, request, sizeof(request)) && cells->state == NR_CORE_AUTH && cells->ksi == 2;
	const bool again = !say(1, true, in_use, sizeof(in_use)) && cells->state == NR_CORE_AUTH && cells->ksi == 3;
	memcpy(yes + 5, cells->res_star, 16);
	check(other && again && !say(1, true, yes, sizeof(yes)) && cells->state == NR_CORE_NAS_SECURITY, "keys the cell has forgotten: another key number, its answers count all the same");
	unsigned asked = 0;
	for (unsigned i = 0; i < 1000; i++) if (nr_core_grant(cells)) nr_link_tx(&u->link, mac, up_bytes, ++now), (void)nr_core_ul(cells, mac, up_bytes, now, yes), asked++;
	check(asked <= 9 && !say(1, true, no, sizeof(no)) && cells->state >= NR_CORE_CLOSING && cells->cause == 23 && !subs[0].registered, "silent: asked 8 times at most; it refuses the security command: released");
	stranger();
	static const uint8_t concealed[] = {0x7e, 0, 0x41, 0x79, 0, 20, 1, 0x00, 0xf1, 0x20, 0xf0, 0xff, 1, 1, 9, 9, 9, 9, 9, 9, 9, 9, 9, 9, 9, 9, 0x2e, 2, 0xa0, 0x20};
	check(!say(0, false, concealed, sizeof(concealed)) && cells->cause == 11 && cells->strangers == 1 && cells->state >= NR_CORE_CLOSING, "a stranger with a concealed number: refused at once, not asked");
	stranger();
	memcpy(weak, request, sizeof(weak)), weak[sizeof(weak) - 1] = 0x80;
	check(!say(0, false, weak, sizeof(weak)) && cells->cause == 23 && cells->state >= NR_CORE_CLOSING && subs[0].card.sqn == 32, "one that can do no integrity: refused");
}

/* Where keys come and go: nothing leaves without the right ones. */
static int drop(void *context, unsigned rb, uint8_t *sdu, size_t size);
static int say(uint8_t type, bool old, const uint8_t *plain, size_t n);
static void stranger(void);
static void keys_gone(void)
{
	struct nr_ue *const u = &one->ue;
	uint8_t mac[256], old[4][16], ip[48] = {0x45};
	printf("--- keys that come and go\n");
	/* A release with packets waiting. */
	begin(1, 0), (void)sign_in(1), (void)ping(one);
	memcpy(old, u->link.k_rrc_int, sizeof(old));
	for (unsigned i = 0; i < 5; i++) send_ping(one, net.ip);
	nr_core_release(cells);
	for (const uint32_t t = now; u->state != NR_UE_IDLE && now - t < 2000;) {	/* only blocks down: the packets stay where they are */
		nr_core_tick(cells, ++now);
		if (nr_core_dl(cells, mac, down_bytes, now) > 0) (void)nr_ue_dl(u, mac, down_bytes, now);
	}
	unsigned left = 0;
	const bool waits = u->link.tx_used > 0;
	for (unsigned i = 0; i < 50; i++) nr_ue_tick(u, now += 20), left += nr_ue_ul(u, mac, up_bytes, now) > 0 || mac[0] != 63;
	check(u->state == NR_UE_IDLE && waits && !left && nr_ue_send_ip(u, ip, sizeof(ip)) && nr_ue_leave(u), "released with packets waiting: not one block leaves any more, no new packet is taken");
	u->paged = true;
	(void)until_online(1, 3000);
	check(u->state == NR_UE_ONLINE && memcmp(old, u->link.k_rrc_int, 64) && memcmp(old[3], u->link.k_up_enc, 16) && !u->link.rb[NR_DRB].tx_count && ping(one) && u->link.rb[NR_DRB].tx_count == 1, "back: other keys, the packet counts begin at zero, the old packets are gone");
}

/* A false cell: it has no key of the card. What it says goes over the same radio, as the core's messages do. */
static void hear(uint8_t *nas, int n)		/* a whole NAS message to the phone, on SRB1 */
{
	uint8_t mac[256];
	size_t room = 220;
	uint8_t *to = nr_link_room(&cells->link, NR_SRB1, &room);
	nr_link_commit(&cells->link, NR_SRB1, nr_rrc_information(false, 0, nas, (size_t)n, to, room));
	for (unsigned i = 0; i < 6; i++) if (nr_link_tx(&cells->link, mac, sizeof(mac), now += 5)) (void)nr_ue_dl(&one->ue, mac, sizeof(mac), now);
}
/* A Security Mode Command made with this K_AMF, its counts from zero; algorithms and key set as given. */
static int command(const uint8_t kamf[32], uint8_t algorithms, uint8_t ksi, uint8_t *nas)
{
	struct nr_nas_sec s = {.ksi = ksi};
	memcpy(s.kamf, kamf, 32);
	nr_nas_sec_start(&s, algorithms >> 4);
	const uint8_t m[] = {0x7e, 0, 0x5d, algorithms, ksi, 2, 0xa0, 0x20, 0xe1, 0x36, 1, 2};
	memcpy(nas + NR_NAS_HEADER, m, sizeof(m));
	return nr_nas_seal(&s, true, 3, nas, sizeof(m));
}
static void comes_back(void)	/* registered, the link broke, connected again: its Service Request is on the way, nothing has come yet */
{
	(void)sign_in(1), one->on = false;
	nr_ue_lost(&one->ue), cells->state = NR_CORE_OVER, one->ue.paged = true;
	access(one), one->on = true;
}
static void false_cell(void)
{
	static const uint8_t zero[32];
	struct nr_ue *const u = &one->ue;
	uint8_t nas[80], kamf[32];
	bool good;
	printf("--- a false cell, without the card's key\n");
	/* No challenge at all: a security command under a key anybody knows. */
	unsigned taken = 0;
	for (uint8_t ksi = 0; ksi < 8; ksi++) for (unsigned nea = 0; nea < 2; nea++) {
		begin(1, 0), access(one);
		hear(nas, command(zero, (uint8_t)(nea << 5 | 2), ksi, nas));
		taken += u->nas.on || u->state != NR_UE_SIGN_IN || u->cause != 24;
	}
	check(!taken, "no challenge, a command under the empty key: refused, for every key set number");
	/* The same to a registered phone that comes back, and a forged one under its own key set number: its keys stay as they are. */
	begin(1, 0), comes_back();
	struct nr_nas_sec was = u->nas;
	hear(nas, command(zero, 0x22, was.ksi, nas));
	hear(nas, command(zero, 0x22, was.ksi ^ 1, nas));
	good = u->registered && !memcmp(u->nas.kamf, was.kamf, 64) && u->nas.on && u->nas.rx == was.rx && u->nas.tx >= was.tx;
	(void)until_online(1, 4000);
	check(good && u->state == NR_UE_ONLINE && ping(one), "a forged command to a returning phone: its good keys and counts stay, it comes online with them");
	/* The genuine command of its sign-in once more. */
	begin(1, 0), (void)sign_in(1);
	uint8_t radio[64];
	memcpy(kamf, u->nas.kamf, 32), memcpy(radio, u->link.k_rrc_int, 64);
	one->on = false, nr_ue_lost(u), cells->state = NR_CORE_OVER, u->paged = true, access(one), one->on = true;
	was = u->nas;
	hear(nas, command(kamf, 0x22, was.ksi, nas));
	good = u->nas.tx >= was.tx && u->nas.rx >= was.rx && u->state == NR_UE_SIGN_IN;
	(void)until_online(1, 4000);
	check(good && u->state == NR_UE_ONLINE && memcmp(radio, u->link.k_rrc_int, 64), "the genuine command replayed: no count goes back, no radio key comes twice");
	/* Between a right answer and the genuine command: forged ones, and ones without integrity. The genuine one still counts. */
	begin(1, 0);
	for (one->on = true; cells->state != NR_CORE_NAS_SECURITY && now < 5000;) step();
	const bool answered = u->state == NR_UE_SIGN_IN && !u->nas.on;
	const uint8_t ksi = cells->ksi;
	cells->link.tx_used = cells->link.repeats = 0, cells->link.rb[NR_SRB1].tx_sn--, cells->link.rb[NR_SRB1].tx_count--;	/* the core's own command, not sent yet: held back */
	hear(nas, command(zero, 0x22, ksi, nas));
	taken = u->nas.on;
	for (uint8_t nea = 0; nea < 2; nea++) {		/* the null algorithm, with the MAC such a message has, and with a right one */
		memcpy(kamf, subs[0].nas.kamf, 32);
		int n = command(kamf, (uint8_t)(nea << 5), ksi, nas);
		hear(nas, n), taken += u->nas.on;
		n = command(kamf, (uint8_t)(nea << 5), ksi, nas), memset(nas + 2, 0, 4);
		hear(nas, n), taken += u->nas.on;
	}
	hear(nas, command(kamf, 0x22, ksi, nas));	/* as the core made it */
	check(answered && !taken && u->state == NR_UE_SECURE && u->nas.on && !u->has_proven, "after the challenge: forged commands and the null integrity refused, the genuine one still taken");
	/* The radio's security command without integrity. */
	begin(1, 0);
	for (one->on = true; u->state != NR_UE_SECURE && now < 5000;) step();
	uint8_t rrc[16], mac[256];
	struct nr_rrc r;
	int n = nr_rrc_security_command(0, 2, rrc, sizeof(rrc));
	for (unsigned bit = 0; bit < 8U * (unsigned)n && (nr_rrc_read(NR_DL_DCCH, rrc, (size_t)n, &r) || r.nia); bit++) {	/* the bit that makes NIA2 to NIA0 */
		rrc[bit / 8] ^= (uint8_t)(0x80 >> bit % 8);
		if (nr_rrc_read(NR_DL_DCCH, rrc, (size_t)n, &r) || r.nia || r.nea != 2) rrc[bit / 8] ^= (uint8_t)(0x80 >> bit % 8);
	}
	good = r.nia == 0 && r.kind == NR_RRC_SECURITY_COMMAND && !u->link.secure;
	memcpy(nr_link_room(&cells->link, NR_SRB1, &(size_t){16}), rrc, (size_t)n);
	cells->link.secure = false, nr_link_commit(&cells->link, NR_SRB1, n);
	if (nr_link_tx(&cells->link, mac, sizeof(mac), ++now)) (void)nr_ue_dl(u, mac, sizeof(mac), now);
	check(good && !u->link.secure && !u->link.cipher_tx, "the radio's command with the null integrity: refused");
	/* What is not signed: before security only the few messages of 24.501 4.4.4.2, afterwards none. */
	static uint8_t plain[][6] = {{0x7e, 0, 0x4d, 9}, {0x7e, 0, 0x44, 11}, {0x7e, 0, 0x5b, 1}, {0x7e, 0, 0x5b, 5}, {0x7e, 0, 0x58}, {0x7e, 0, 0x4e}, {0x7e, 0, 0x42, 1, 1}, {0x7e, 0, 0x54, 1}};
	begin(1, 0), (void)sign_in(1);
	was = u->nas;
	for (unsigned i = 0; i < 8; i++) hear(plain[i], 5);
	check(u->state == NR_UE_ONLINE && u->registered && u->nas.on && u->nas.tx == was.tx && u->nas.rx == was.rx && ping(one), "online: unsigned messages change nothing, not even a refusal");
	static uint8_t others[][6] = {{0x7e, 0, 0x44, 76}, {0x7e, 0, 0x44, 78}, {0x7e, 0, 0x5b, 5}, {0x7e, 0, 0x4e, 0}, {0x7e, 0, 0x42, 1, 1}, {0x7e, 0, 0x54, 1}, {0x7e, 0, 0x5d, 0x22, 0}};
	begin(1, 0), access(one);
	const uint32_t said = u->link.rb[NR_SRB1].tx_count;
	for (unsigned i = 0; i < 7; i++) hear(others[i], 5);
	check(u->state == NR_UE_SIGN_IN && !u->nas.on && !u->registered && u->link.rb[NR_SRB1].tx_count == said, "before security: accepts, the device's number, other causes: ignored");
	/* Refused: whoever asks now gets no answer. */
	begin(1, 0);
	strcpy(sim[0].imsi, "001010000000009");
	for (one->on = true; u->state != NR_UE_REFUSED && now < 9000;) step();
	const uint32_t spoke = u->link.rb[NR_SRB1].tx_count;
	hear(plain[2], 4);
	check(u->state == NR_UE_REFUSED && u->link.rb[NR_SRB1].tx_count == spoke, "refused: the question for the card's number stays without an answer");
	/* The other way round: a phone without a key that leaves out its answer. */
	static const uint8_t card[] = {0x7e, 0, 0x41, 0x79, 0, 13, 1, 0, 0xf1, 0x10, 0xf0, 0xff, 0, 0, 0, 0, 0, 0, 0x10, 0x2e, 2, 0xa0, 0x20}, complete[] = {0x7e, 0, 0x5e}, done[] = {0x7e, 0, 0x43};
	stranger();
	const bool asked = !say(0, false, card, sizeof(card)) && cells->state == NR_CORE_AUTH;
	memset(&u->nas, 0, sizeof(u->nas)), nr_nas_sec_start(&u->nas, 2);
	const int a = say(4, false, complete, sizeof(complete)), b = say(0, false, complete, sizeof(complete)), c = say(2, false, done, sizeof(done));
	check(asked && a && b && c && cells->state == NR_CORE_AUTH && !subs[0].registered && !subs[0].nas.on && !cells->link.secure, "our cell: a phone that skips the answer to the challenge gets nowhere");
}
static unsigned times_yes;
static bool cannot(void *context, const struct nr_ded *ded) { (void)context, (void)ded; return times_yes && times_yes--; }
static void refusals(void)
{
	struct nr_ue *const u = &one->ue;
	printf("--- refusals\n");
	/* 33.501 C.4.2.1: the card 274-012 001002086. Abroad it must say how long its network's code is; at home the cell does; what it says itself counts more. */
	static const uint8_t card[] = {0x7e, 0, 0x41, 0x79, 0, 13, 1, 0x72, 0x24, 0x10, 0xf0, 0xff, 0, 0, 0x00, 0x01, 0x20, 0x80, 0xf6, 0x2e, 2, 0xa0, 0x20};
	static const struct { uint8_t says, network; int mcc, mnc, digits; } home[] = {{3, 0, 1, 1, 2}, {0, 11, 274, 12, 3}, {2, 0, 274, 12, 3}, {0, 0, 1, 1, 2}};
	unsigned right = 0;
	for (unsigned k = 0; k < 4; k++) {
		uint8_t mac[256], *sdu = mac + 6;	/* behind the heads of MAC, RLC and PDCP */
		struct nr_rrc r;
		begin(1, 0);
		strcpy(sim[0].imsi, "274012001002086");
		u->home_digits = home[k].says, u->network = home[k].network;
		nr_ue_cell(u, home[k].mcc, home[k].mnc, home[k].digits);
		access(one);
		(void)nr_ue_ul(u, mac, sizeof(mac), now);
		if (nr_rrc_read(NR_UL_DCCH, sdu, 40, &r) || r.kind != NR_RRC_SETUP_COMPLETE || ((sdu[1] & 3) << 2 | sdu[2] >> 6) != home[k].network) continue;
		right += r.nas[0].size == sizeof(card) && !memcmp(nr_rrc_nas(sdu, &r, 0), card, sizeof(card)) == (k < 2);
	}
	u->home_digits = u->network = 0;
	check(right == 4, "the card's network code of 3 digits, as in the standard's example; the network chosen of several");
	/* A refusal with T3346, T3502, an EAP message and the refused slices; a release to LTE's channel 1300. */
	static const uint8_t no_thanks[] = {0x7e, 0, 0x44, 27, 0x5f, 1, 0x21, 0x16, 1, 0x2c, 0x78, 0, 4, 4, 1, 0, 4, 0x69, 2, 0x11, 1}, shape[16] = {21, 0, 0x5f, 1, 0x16, 1, 0x78, 4, 0x69, 2};
	static const uint8_t go_to_lte[] = {0x10, 0x81, 0x00, 0xa2, 0x80};
	begin(1, 0);
	start_log("refused");
	access(one);
	for (unsigned k = 0; k < 2; k++) {
		uint8_t mac[256];
		size_t room = 100;
		uint8_t *to = nr_link_room(&cells->link, NR_SRB1, &room);
		const int n = nr_rrc_information(false, 0, no_thanks, sizeof(no_thanks), to, room);
		if (k) memcpy(to, go_to_lte, sizeof(go_to_lte));
		nr_link_commit(&cells->link, NR_SRB1, k ? (int)sizeof(go_to_lte) : n);
		(void)nr_link_tx(&cells->link, mac, sizeof(mac), ++now), log_block(true, false, mac, sizeof(mac)), (void)nr_ue_dl(u, mac, sizeof(mac), now);
	}
	check(u->cause == 27 && !memcmp(u->refusal, shape, sizeof(shape)) && u->wait_s[0] == 60 && u->wait_s[1] == 720 && u->heard_n == 1 && u->heard[0] == NR_REG_REJECT && u->released &&
	      u->release == (0x40 | 0x20 | 0x80), "a refusal's shape: length, tags, its two waiting times; the release behind it leads to LTE");
	FILE *f = log_file;
	begin(1, 0);
	log_file = f;
	strcpy(sim[0].imsi, "001010000000009");
	check(!sign_in(1) && u->state == NR_UE_REFUSED && u->cause == 11 && cells->strangers && cells->state == NR_CORE_OVER && subs[0].card.sqn == 32, "a stranger: PLMN not allowed (11), counted, no challenge, released");
	f = log_file;
	begin(1, 0);
	log_file = f;
	subs[0].card.key[5] ^= 1;
	check(!sign_in(1) && u->state != NR_UE_SECURE && cells->cause == 20 && u->cause == 20 && !subs[0].registered && !cells->link.secure, "the cell has a wrong key: the card notices (cause 20), nobody is registered");
	end_log("refused");
	begin(1, 0);
	for (one->on = true; cells->state != NR_CORE_AUTH;) step();
	cells->res_star[7] ^= 0x10;
	check(!sign_in(1) && u->state == NR_UE_REFUSED && u->cause == 3 && cells->failures == 1, "a phone with a wrong answer: Authentication Reject");
	begin(1, 0);
	for (unsigned i = 0; i < 32; i++) sequence[0].slots[i] = (900 << 5) + i;
	check(sign_in(1) && subs[0].card.sqn > 900 << 5 && u->resyncs == 1, "the card is ahead of the cell's count: set right (AUTS), then signed in");
	begin(1, 0);
	(void)sign_in(1), one->deaf = true, wait(NR_CORE_IDLE_MS - 200), down = 0;
	const uint32_t t = now;
	while (nr_core_live(cells) && now - t < 3000) step();
	check(down == 1 && now - t < 400 && cells->state == NR_CORE_OVER && subs[0].registered, "a phone that has vanished: one release after 30 s, no repeats; it stays registered");
	begin(1, 0);
	u->no_texts = true;
	const bool quiet = sign_in(1) && !subs[0].texts;
	(void)nr_core_text(cells, "99910001", "1234", "not for you"), subs[0].texts = true, wait(800);
	check(quiet && !one->texts && boxes[0].size, "a phone that wants no texts does not ask for them; one sent all the same is not acknowledged");
	begin(1, 0);
	bool ended = true;
	for (unsigned k = 0; k < 2; k++) {	/* those of the RRCSetup; those of the reconfiguration, with the session under way */
		begin(1, 0), u->can = cannot, times_yes = k;
		for (one->on = true; !u->unable && now < 9000;) step();
		one->on = false, wait(300);
		ended &= u->unable && u->state == NR_UE_IDLE && (k ? cells->state >= NR_CORE_ACCEPT && !cells->link.rb[NR_DRB].rx_count : cells->state < NR_CORE_AUTH);
	}
	begin(1, 0), u->can = cannot, times_yes = 0;
	check(ended && !sign_in(1) && !subs[0].registered, "settings the radio cannot do: no yes to them, the phone ends the connection");
	u->can = NULL;
	begin(1, 0);
	subs[0].card.amf[0] = 0;
	for (one->on = true; !u->cause;) step();
	check(u->cause == 26 && !sign_in(1) && !u->nas.on && !subs[0].registered, "a challenge that is not for 5G: cause 26, nobody is registered");
	begin(1, 0);
	net.plmn[0] = 0x02, net.plmn[1] = 0xf2;
	uint8_t mac[7], dice[16] = {1};
	struct nr_core *c;
	check(nr_ue_msg3(u, dice, mac, 7) == 7 && nr_core_access(cells, 1, mac, 7, 1, now, &c) == -EACCES, "a network code outside the test ranges: the cell does nothing");
}

static void replays(void)
{
	static struct { uint8_t mac[256]; size_t n; bool down; } record[60];
	char line[1000];
	unsigned n = 0;
	uint8_t mac[256], fresh[16];
	struct nr_core *c;
	printf("--- replays, a false cell\n");
	begin(1, 0);
	start_log("replay");
	const bool in = sign_in(1);
	end_log("replay");
	FILE *f = fopen("run_replay.txt", "r");
	while (n < 60 && fgets(line, sizeof(line), f)) {	/* behind the dissector's framing: 18 bytes */
		record[n].down = line[27] == '1';
		record[n].n = 0;
		for (const char *p = line + 5 + 18 * 3 - 1; p[0] == ' ' && sscanf(p, " %2hhx", &record[n].mac[record[n].n]) == 1; p += 3) record[n].n++;
		n++;
	}
	fclose(f);
	const struct nr_sub before = subs[0];
	nr_core_release(cells), one->on = false, wait(1300);
	(void)nr_core_access(cells, 1, record[0].mac, 7, 1, now, &c), (void)nr_core_msg4(cells, mac, down_bytes);
	for (unsigned i = 2; i < n; i++) if (!record[i].down) entropy(fresh), (void)nr_core_ul(cells, record[i].mac, record[i].n, now += 4, fresh), (void)nr_core_dl(cells, mac, down_bytes, now);
	check(in && record[0].n == 7 && cells->failures == 1 && !cells->link.secure && subs[0].registered && !memcmp(&subs[0].nas, &before.nas, sizeof(before.nas)),
	      "the phone's sign-in sent again: the old answer does not fit the new challenge; the real phone stays registered");
	nr_ue_init(&one->ue, &sim[0], &sequence[0]), nr_ue_cell(&one->ue, 1, 1, 2);
	(void)nr_ue_msg3(&one->ue, fresh, mac, 7);
	memcpy(record[1].mac + 1, mac + 1, 6);		/* Msg4 names the new number */
	const int connected = nr_ue_msg4(&one->ue, record[1].mac, record[1].n, now);
	for (unsigned i = 2; i < n; i++) if (record[i].down) (void)nr_ue_dl(&one->ue, record[i].mac, record[i].n, now += 4), (void)nr_ue_ul(&one->ue, mac, up_bytes, now);
	check(connected == 1 && one->ue.state == NR_UE_SIGN_IN && !one->ue.link.secure && !one->ue.nas.on, "the cell's side sent again to the phone: the old challenge is refused, no keys, no session");
	unsigned believed = 0;
	for (unsigned seed = 0; seed < 2000; seed++) {
		srand(seed);
		begin(1, 0);
		access(one);
		subs[0].card.key[3] ^= (uint8_t)(seed & 1);	/* half the time the cell is a false one */
		for (unsigned i = 0; i < 200; i++) {
			now++, entropy(fresh);
			nr_core_tick(cells, now), nr_ue_tick(&one->ue, now);
			if (nr_core_dl(cells, mac, down_bytes, now) > 0) mac[rand() % down_bytes] ^= (uint8_t)(rand() % 3 ? 0 : 1 << rand() % 8), (void)nr_ue_dl(&one->ue, mac, down_bytes, now);
			(void)nr_ue_ul(&one->ue, mac, up_bytes, now);
			mac[rand() % up_bytes] ^= (uint8_t)(rand() % 3 ? 0 : 1 << rand() % 8);
			(void)nr_core_ul(cells, mac, up_bytes, now, fresh);
		}
		believed += seed & 1 && one->ue.state >= NR_UE_SECURE && one->ue.state != NR_UE_REFUSED;
	}
	check(!believed, "2000 sign-ins with bits turned: no crash, no false cell believed");
}

static void together(void)
{
	char line[160];
	struct phone *z = &phones[2];
	printf("--- three phones\n");
	begin(3, 0);
	bool apart = sign_in(3);
	for (unsigned i = 0; i < 3; i++) apart &= phones[i].ue.ip[3] == net.ue_ip[3] + i && subs[i].at->crnti == phones[i].crnti && subs[i].at != subs[(i + 1) % 3].at;
	check(apart && !bad, "switched on at the same moment: all online, each with its own address and connection");
	udp(&phones[0], 2), wait(300);
	const bool closed = !z->packets;
	begin(3, 0);
	for (unsigned i = 0; i < 3; i++) cells[i].relay = true;
	(void)sign_in(3);
	for (unsigned k = 0; k < 10; k++) {
		for (unsigned i = 0; i < 3; i++) send_ping(&phones[i], net.ip), udp(&phones[i], (i + 1) % 3);
		wait(600);
	}
	for (unsigned i = 0; i < 3; i++) sprintf(line, "9991000%u", (i + 1) % 3 + 1), (void)nr_ue_send_text(&phones[i].ue, line, "Hello neighbour");
	wait(1500);
	bool all = true, texts = true;
	for (unsigned i = 0; i < 3; i++) {
		const struct phone *next = &phones[(i + 1) % 3];
		all &= phones[i].pings == 10 && phones[i].packets == 10, texts &= next->texts == 1 && next->from[7] == (char)('1' + i) && phones[i].ue.text_state == NR_TEXT_REPORT;
	}
	check(closed && all && !bad, "ten pings each, ten packets each to the next phone (only if switched on): every one there");
	check(texts, "a text from each to the next at the same time: there, with the right number, and reported so");
	(void)nr_ue_send_text(&one->ue, "15550199", "to the world"), wait(500);
	check(one->ue.text_state == NR_TEXT_FAILED, "a text to a number that is neither a card nor the console: refused");
	nr_core_release(subs[2].at), wait(300);
	(void)nr_ue_send_text(&one->ue, "99910003", "Dinner at 7? @home"), wait(20);
	udp(&phones[1], 2);
	const unsigned ms = until_online(3, 5000);
	wait(800), udp(&phones[1], 2), wait(300);
	check(ms > 20 && ms < 2000 && z->texts == 2 && !strcmp(z->text, "Dinner at 7? @home") && z->packets == 11, "one sleeps, a text and a packet come: paged; it gets the text, and the next packet");
	nr_core_release(subs[2].at), z->deaf = true, wait(300);
	(void)nr_core_text(cells, "99910003", "1234", "Nobody there"), wait(60000);
	check(subs[2].pages == NR_CORE_PAGES && boxes[2].size, "no answer: paged 10 times, then no more; the text waits");

	begin(2, 0);
	const bool two = sign_in(2);
	z->on = true, wait(3000);
	const bool waits = online() == 2 && ping(&phones[0]) && ping(&phones[1]);
	nr_core_release(&cells[0]), wait(6000);
	check(two && waits && z->ue.state == NR_UE_ONLINE, "three phones, two places: the third waits, the others go on; one leaves: it comes in");
	struct nr_core *old = subs[2].at;
	z->deaf = true, wait(100), nr_ue_lost(&z->ue), z->deaf = false, z->ue.paged = true;
	wait(1500);
	check(ping(z) && subs[2].at == old, "a broken radio link with all places taken: back in its own place at once");

	for (unsigned percent = 5; percent <= 30; percent += percent < 20 ? 5 : 10) {
		unsigned fail = 0, slowest = 0;
		for (unsigned seed = 0; seed < 90; seed++) {
			const unsigned n = 1 + seed % 3;
			srand(seed + 1000 * percent);
			begin(n, percent);
			for (unsigned i = 0; i < n; i++) cells[i].relay = seed & 1, phones[i].on = true;	/* without and with acknowledgements for data */
			const unsigned took = until_online(n, 60000);
			slowest = took > slowest ? took : slowest;
			for (unsigned i = 0; i < n; i++) send_ping(&phones[i], net.ip);
			wait(5000);
			for (unsigned i = 0; i < n; i++) sprintf(line, "9991000%u", (i + 1) % n + 1), (void)nr_ue_send_text(&phones[i].ue, line, "x");
			wait(5000);
			for (unsigned i = 0; i < n; i++) fail += phones[i].ue.state != NR_UE_ONLINE || (phones[i].pings != 1 && !(seed & 1)) || phones[i].texts != 1;
		}
		snprintf(line, sizeof(line), "%2u %% lost blocks: 90 runs with 1 to 3 phones at once, sign-in, ping, text: %u fail; slowest sign-in %u ms", percent, fail, slowest);
		check(!fail, line);
	}
}

/* Speech both ways, each frame with its number and time inside. */
static int send_call(void *context, const uint8_t *p, size_t size) { return nr_ue_send_ip(&((struct phone *)context)->ue, p, size); }
static bool dial(void)
{
	for (unsigned i = 0; i < 2; i++) phones[i].call.send = send_call, phones[i].call.context = &phones[i], nr_call_init(&phones[i].call);
	(void)nr_call_dial(&one->call, phones[1].ue.ip, now);
	for (const uint32_t t = now; now - t < 8000 && phones[1].call.state != NR_CALL_RINGING;) step(), nr_call_tick(&one->call, now);
	(void)nr_call_answer(&phones[1].call, now);
	for (const uint32_t t = now; now - t < 3000 && one->call.state != NR_CALL_TALKING;) step(), nr_call_tick(&one->call, now), nr_call_tick(&phones[1].call, now);
	return one->call.state == NR_CALL_TALKING;
}
static void call(void)
{
	/* 14 ms: a block alone on the S3 cell; 28 ms: half of the 59 ms a ping takes there, measured. */
	static const struct { unsigned block, bundle, margin, percent; } t[] = {{14, 4, 4, 0}, {28, 8, 7, 0}, {28, 8, 7, 1}, {28, 8, 7, 5}};
	enum { frames = 300 * 50 };
	char line[200];
	printf("--- a call, 5 minutes each\n");
	for (unsigned k = 0; k < sizeof(t) / sizeof(t[0]); k++) {
		unsigned got = 0, wrong = 0, longest = 0, last[2] = {0};
		uint64_t all = 0;
		srand(77 + k);
		begin(2, 0);
		cells[0].relay = cells[1].relay = true;
		(void)sign_in(2);
		for (unsigned i = 0; i < 2; i++) phones[i].call.bundle = (uint8_t)t[k].bundle, phones[i].call.margin = (uint8_t)t[k].margin;
		block_ms = t[k].block, loss = t[k].percent;
		const bool up = dial();
		uint32_t at = now;
		for (unsigned n = 1; n <= frames; n++, at += NR_CALL_MS) {
			while ((int32_t)(now - at) < 0) step();
			for (unsigned i = 0; i < 2; i++) {
				uint32_t f[NR_CALL_FRAME / 4] = {n, at, i};
				nr_call_tick(&phones[i].call, now);
				nr_call_talk(&phones[i].call, (const uint8_t *)f);
				if (!nr_call_listen(&phones[i].call, (uint8_t *)f)) continue;
				const unsigned ms = at - f[1] + NR_CALL_MS;
				wrong += f[2] == i || f[0] <= last[i];
				last[i] = f[0], got++, all += ms, longest = ms > longest ? ms : longest;
			}
		}
		const double gone = 100.0 * (1.0 - (double)got / (2 * frames));
		nr_call_end(&phones[1].call);
		for (unsigned i = 0; i < 30; i++) wait(100), nr_call_tick(&one->call, now);
		snprintf(line, sizeof(line), "blocks of %u ms, %u %% lost each way, %u frames a packet: mouth to ear %u ms, at most %u; %.1f %% not played; hung up", t[k].block, t[k].percent, t[k].bundle,
			 (unsigned)(all / (got ? got : 1)), longest, gone);
		check(up && !wrong && gone < 1.5 + 2.2 * t[k].percent && one->call.state == NR_CALL_IDLE, line);
	}
	begin(2, 0);
	cells[0].relay = cells[1].relay = true;
	(void)sign_in(2);
	nr_core_release(subs[1].at), wait(300);
	check(phones[1].ue.state == NR_UE_IDLE && dial(), "the other phone sleeps: the call pages it, it rings and answers");
}

int main(void)
{
	bool all = true;
#ifdef TOWER_HOST
	all = false;
	internet();
#endif
	other_phones();
	if (all) alone("nea2", true), alone("nea0", false), keys_gone(), false_cell(), refusals(), replays(), together(), call();
	printf("  a phone %zu bytes, a connection %zu, a card %zu and its box %zu, a call %zu\ncell_test: %s (%d failed)\n", sizeof(struct nr_ue), sizeof(struct nr_core), sizeof(struct nr_sub), sizeof(struct nr_box),
	       sizeof(struct nr_call), failures ? "FAIL" : "PASS", failures);
	return failures != 0;
}
