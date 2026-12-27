/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Host test of the internet path (tower_host.h): what of a phone's packets goes to the PC and what the cell answers
 * itself, and the PC's packets on their way to the phone. The attached phone side is attach_test.c's. */
#define main attach_main
#include "attach_test.c"
#undef main

#include "sdr_os.h"
#include <stdarg.h>
#include "tower_conn.h"

/* The port: what the board wrote, what the PC wrote; and a clock that only the test moves. */
static char out[8192];
static size_t out_size, in_size, in_at;
static uint8_t in[8192];
static int64_t clock_ms = 1000;
int64_t sdr_uptime_ms(void) { return clock_ms; }
void sdr_sleep_us(uint32_t us) { (void)us; }
int sdr_console_getc(void) { return in_at < in_size ? in[in_at++] : -1; }
int sdr_console_write(const char *s, size_t n)
{
	memcpy(out + out_size, s, n);
	out_size += n;
	return 0;
}

int sdr_console_printf(const char *fmt, ...)
{
	va_list ap;
	va_start(ap, fmt);
	out_size += (size_t)vsnprintf(out + out_size, sizeof(out) - out_size, fmt, ap);
	va_end(ap);
	return 0;
}

static uint8_t got[TOWER_HOST_MTU];
static size_t got_size;
static void take(void *arg, const uint8_t *ip, size_t size)
{
	(void)arg;
	memcpy(got, ip, got_size = size);
}

/* The phone sends an IP packet of up to the MTU; the tower's answers wait for pump(). PDCP as the phone side has it,
 * then AMD PDUs with at most 100 bytes of it each, as a real phone cuts a packet over several grants (the S3 phone's
 * own uplink carries one PDU of 125 bytes at most). */
static void up(const uint8_t *ip, size_t n)
{
	got_size = 0;
	uint8_t pdu[2 + TOWER_HOST_MTU], mac[3 + 100];
	memcpy(pdu + 2, ip, n);
	n += 2;
	if (s3_lte_pdcp_drb_protect(&ue.s.as, ue.up.bearer, S3_LTE_NAS_DIR_UL, ue.up.ul_count++, pdu, n)) {
		printf("  UE PDCP\n");
		failures++;
	}
	for (size_t at = 0; at < n; at += 100) {
		const size_t k = n - at < 100 ? n - at : 100;
		const unsigned sn = ue.up.tx.next_sequence++ & 1023U, last = at + k == n;
		mac[0] = TOWER_DRB_LCID;
		mac[1] = (uint8_t)(0x80U | last << 5 | (at ? 0x10U : 0) | (last ? 0 : 0x08U) | sn >> 8);	/* AMD: poll, FI, SN */
		mac[2] = (uint8_t)sn;
		memcpy(mac + 3, pdu + at, k);
		const int rc = tower_attach_ul(&t, mac, 3 + k);
		if (rc && !ul_rc) ul_rc = rc;
	}
	pump(40);
}

/* True when the board has written exactly this packet, in hex lines, since the last call (its questions aside). */
static bool passed(const uint8_t *ip, size_t n)
{
	uint8_t p[TOWER_HOST_MTU];
	size_t size = 0;
	out[out_size] = 0;
	for (char *l = strtok(out, "\n"); l; l = strtok(NULL, "\n"))
		if (strncmp(l, "ip?", 3))
			for (l += 3; *l; l += 2) hex(l, p + size++, 1);
	out_size = 0;
	return size == n && (!n || !memcmp(p, ip, n));
}

static void pc(const uint8_t *ip, size_t n)
{
	in[in_size++] = (uint8_t)(n >> 8);
	in[in_size++] = (uint8_t)n;
	if (n) memcpy(in + in_size, ip, n);
	in_size += n;
}

static const uint8_t tower[4] = {10, 45, 0, 1}, me[4] = {10, 45, 0, 2};

/* A download as the cell's own loop runs it, a block a frame, against a phone whose STATUS names every missing piece, as
 * a commercial one does (the S3 phone's names few). percent of the blocks are lost; deaf: the phone never has the first
 * one. Returns the packets that were acknowledged in frames frames, -1 when the cell let the connection go. */
static int download(const uint8_t *ip, size_t n, unsigned percent, bool deaf, unsigned frames)
{
	struct tower_conn c = {.link = &t, .net = &net_eea2, .phase = 3 /* attached */, .oldest = 0xffff};
	bool have[1024] = {false};
	const unsigned first = t.rb[TOWER_DRB_LCID - 1].tx_sn;
	const uint32_t count = t.rb[TOWER_DRB_LCID - 1].dl_count;
	unsigned low = first, high = first, answer = 0;
	for (uint32_t f = 1; f <= frames; f++, clock_ms += 10) {
		uint8_t mac[TOWER_CONN_BIG], up[60] = {TOWER_DRB_LCID};
		if (in_at == in_size) in_at = in_size = 0, pc(ip, n);
		out_size = 0;
		if (tower_conn_dl(&c, f, mac) > 0 && (mac[0] & 31U) == TOWER_DRB_LCID && (unsigned)rand() % 100 >= percent) {
			const uint8_t *rlc = mac + (mac[1] & 0x80U ? 4 : 3);
			const unsigned sn = (rlc[0] & 3U) << 8 | rlc[1];
			if (!(deaf && sn == first) && ((sn - low) & 1023U) < 512) {	/* not one from before */
				have[sn] = true;
				if (((sn - high) & 1023U) < 512) high = (sn + 1) & 1023U;
			}
			if (rlc[0] & 0x20U) answer = f + 3;	/* the poll */
		}
		if (t.state != TOWER_ATTACH_ACTIVE) return -1;
		for (; have[low]; low = (low + 1) & 1023U) have[low] = false;
		if (f != answer) continue;
		size_t bit = 12;			/* control PDU, STATUS; ACK_SN, E1; then NACK_SN, E1, E2 for each */
		unsigned missing = 0, v = high << 1;
		for (unsigned sn = low; sn != high; sn = (sn + 1) & 1023U) missing += !have[sn];
		for (unsigned sn = low, k = 0, bits = 11; k <= missing; k++, bits = 12) {
			v = k ? v : v | (missing > 0);
			for (unsigned b = bits; b--; bit++) up[bit / 8] |= (uint8_t)((v >> b & 1U) << (7 - bit % 8));
			while (sn != high && have[sn]) sn = (sn + 1) & 1023U;
			v = sn << 2 | (k + 1 < missing) << 1;
			sn = (sn + 1) & 1023U;
		}
		(void)tower_conn_ul(&c, f, up, (bit + 7) / 8, (const uint8_t[16]){0});
	}
	return (int)(t.rb[TOWER_DRB_LCID - 1].dl_count - count) - 2;	/* up to two are still on their way */
}

int main(void)
{
	static const uint8_t world[4] = {9, 9, 9, 9}, other[4] = {10, 45, 0, 3};
	static const uint8_t syn[20] = {0x80, 0, 0, 80, 0, 0, 0, 1, 0, 0, 0, 0, 0x50, 2, 0xff, 0xff};
	uint8_t ip[TOWER_HOST_MTU], big[TOWER_HOST_MTU], body[TOWER_HOST_MTU - 20];
	hex("465b5ce8b199b49faa5f0a2ee238a6bc", sub.key, 16);
	hex("cd63cb71954a9f4e48a5994e37a02baf", sub.opc, 16);
	strcpy(ue.sim.imsi, sub.imsi);
	memcpy(ue.sim.key, sub.key, 16);
	memcpy(ue.sim.opc, sub.opc, 16);
	connect_and_authenticate(&net_eea2);
	ue.s.srb2_tx = true;
	check(begin() == 0, "attach begins");
	pump(100);
	check(t.state == TOWER_ATTACH_ACTIVE && s3_lte_up_start(&ue.up, &ue.s.bearer, &ue.s.as) == 0, "attached");
	s3_lte_up_set_sink(take, NULL);
	tbs = 153;	/* tower_conn.h's larger block */
	ue.up.state = S3_LTE_UP_ANSWERED;	/* awake: it hears the downlink without a question of its own before */
	ue.up.tx.lcid = ue.up.lcid;		/* ... and its STATUS goes out on the data bearer */
	ue.up.tx.logical_channel_group = ue.up.lcg;

	size_t n = make_ping(ip, me, world, 56);
	up(ip, n);
	check(got_size == 56 && got[20] == 3 && passed(NULL, 0), "no PC: a ping to the internet is refused, as before");
	pc(NULL, 0);
	pump(1);
	check(tower_host_on(), "the PC answers: on");
	up(ip, n);
	check(got_size == 0 && passed(ip, n), "a ping to the internet goes to the PC");
	up(ip, make_ping(ip, me, tower, 56));
	check(got_size && got[20] == 0 && passed(NULL, 0), "a ping to the cell is answered by the cell");
	up(ip, make_dns(ip, "\5tower\3lab", 77));
	check(got_size && got[9] == 17 && passed(NULL, 0), "DNS: the cell's own name is answered by the cell");
	n = make_dns(ip, "\7example\3com", 78);
	up(ip, n);
	check(got_size == 0 && passed(ip, n), "DNS: another name goes to the PC");
	up(ip, make_ip(ip, 6, me, other, syn, 20, 20));
	check(got_size == 40 && passed(NULL, 0), "a packet for the cell's own subnet is refused");
	up(ip, make_ip(ip, 6, other, world, syn, 20, 20));
	check(got_size == 0 && passed(NULL, 0), "another source address than the phone's: goes nowhere");

	for (size_t i = 0; i < sizeof(body); i++) body[i] = (uint8_t)(i * 7);
	make_ip(big, 17, me, world, body, sizeof(body), sizeof(body));
	up(big, sizeof(big));
	check(ul_rc == 0 && passed(big, sizeof(big)), "up: a packet of the whole MTU");
	n = make_ip(big, 17, world, me, body, sizeof(body), sizeof(body));
	pc(big, n);
	drop = 0x1124;		/* four of its RLC pieces */
	for (int i = 0; i < 4; i++) {
		pump(40);
		tower_attach_retry(&t);
	}
	check(got_size == n && !memcmp(got, big, n), "down: the same, four pieces lost on the radio");
	got_size = 0;
	make_ip(ip, 17, world, other, body, 100, 100);
	pc(ip, 120);
	pc(big, n);
	pump(40);
	check(got_size == 0, "a packet for a phone that is not there waits");
	clock_ms += 1001;
	pump(1);	/* gives it up */
	pump(40);
	check(got_size == n, "... for a second, then the next one comes");
	got_size = 0;
	for (int i = 0; i < 20; i++, clock_ms += 1001) pump(1);
	up(ip, make_ping(ip, me, world, 56));
	check(tower_host_on() && got_size == 0, "the PC silent for 20 s: a packet is dropped, not refused");
	for (int i = 0; i < 11; i++, clock_ms += 1001) pump(1);
	up(ip, make_ping(ip, me, world, 56));
	check(!tower_host_on() && got_size == 56 && got[20] == 3, "no answer from the PC any more: off, refused as before");
	static struct tower_link link;	/* A ping to the cell itself, with one thing wrong each time */
	static typeof(ue) phone;
	link = t, phone = ue;
	for (int k = 0; k < 3; k++) {
		ul_rc = 0;
		if (k == 1) t.as.state = 0;
		if (k == 2) t.state = TOWER_ATTACH_CLOSING;
		up(ip, make_ping(ip, me, tower, 56));
		check(k ? !got_size && ul_rc < 0 : got_size && !got[20] && !ul_rc, !k ? "a ping to the cell, all in order" :
		      k == 1 ? "the keys not on: nothing taken" : "a closing link: nothing taken");
		t = link, ue = phone;
	}
	n = make_ip(big, 17, world, me, body, sizeof(body), sizeof(body));
	const int none = download(big, n, 0, false, 30000);
	int worst = none;
	for (int i = 0; i < 8; i++) {
		const int k = download(big, n, 30, false, 30000);
		if (k < worst) worst = k;
	}
	printf("    in 5 minutes %d packets; with three of ten blocks lost %d (the worst of 8 runs)\n", none, worst);
	check(none > 2500 && worst > 300, "a download goes on when three of ten blocks are lost");
	check(download(big, n, 0, true, 600) == -1, "no progress for 5 s: the cell lets the connection go");
	printf("\ninternet path: %s\n", failures ? "FAIL" : "PASS");
	return failures != 0;
}
