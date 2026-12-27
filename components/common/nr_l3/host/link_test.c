/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* nr_link.c against itself over a channel that loses, repeats and swaps blocks of any size: every message arrives once, whole and in order
 * (RLC AM), or not at all (RLC UM); with integrity and ciphering on. Then replays, wrong keys and random blocks. */
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "nr_link.h"

static int failures;
static void check(bool ok, const char *what)
{
	printf("  %-100s %s\n", what, ok ? "ok" : "FAIL");
	failures += !ok;
}

enum { bearers = NR_RX_BYTES >= NR_RX_TWO ? NR_BEARERS : NR_DRB2 };	/* two data bearers where the store allows it */
static struct nr_link end[2];		/* 0: phone, 1: cell */
static unsigned sent[2][NR_BEARERS], got[2][NR_BEARERS], wrong;

static size_t message(unsigned dir, unsigned rb, unsigned k, uint8_t *out)	/* the k-th one: its size and bytes follow from k */
{
	unsigned x = k * 2654435761u ^ dir << 20 ^ rb << 24;
	const size_t limit = rb >= NR_DRB ? NR_SDU_BYTES - 16 : 210, n = 4 + (x >> 7) % (k % 3 ? 90 : limit - 4);
	out[0] = (uint8_t)k, out[1] = (uint8_t)(k >> 8), out[2] = (uint8_t)rb, out[3] = (uint8_t)dir;
	for (size_t i = 4; i < n; i++) x = x * 69069 + 1, out[i] = (uint8_t)(x >> 16);
	return n;
}

static int deliver(void *context, unsigned rb, uint8_t *sdu, size_t size)
{
	static uint8_t want[NR_SDU_BYTES];
	const unsigned to = context == &end[1], k = sdu[0] | sdu[1] << 8, um = end[to].rb[rb].cfg.um;
	if ((um ? k < got[to][rb] : k != got[to][rb]) || message(!to, rb, k, want) != size || memcmp(want, sdu, size)) wrong++;
	got[to][rb] = k + 1;
	return 0;
}

static void begin(unsigned bits, bool um, bool integrity, unsigned reassembly)
{
	uint8_t key[32] = {7};
	memset(sent, 0, sizeof(sent)), memset(got, 0, sizeof(got)), wrong = 0;
	for (unsigned e = 0; e < 2; e++) {
		struct nr_link *l = &end[e];
		nr_link_reset(l, e);
		l->deliver = deliver, l->context = l;
		for (unsigned rb = 0; rb < bearers; rb++) {
			struct nr_bearer_cfg c = {.id = rb >= NR_DRB ? (uint8_t)(rb - 1) : (uint8_t)(rb + 1), .lcid = (uint8_t)(rb + 1), .rlc_tx = 12, .rlc_rx = 12, .pdcp_tx = 12, .pdcp_rx = 12,
						  .poll_ms = 45, .reassembly_ms = (uint16_t)reassembly, .prohibit_ms = 10, .qfi = 1};
			if (rb >= NR_DRB) c.rlc_tx = c.rlc_rx = c.pdcp_tx = c.pdcp_rx = (uint8_t)bits, c.um = um, c.integrity = integrity, c.sdap_tx = true, c.pdcp_tx = bits == 6 ? 12 : c.pdcp_tx, c.pdcp_rx = c.pdcp_tx;
			nr_link_bearer(l, rb, &c);
		}
		nr_link_keys(l, key, 3, 2);
		l->secure = l->cipher_tx = l->cipher_rx = true;
	}
}

/* loss, repeat, swap: in percent. Returns the ms until all was there, 0: never. */
static unsigned run(unsigned messages, unsigned loss, unsigned repeat, unsigned swap, unsigned largest)
{
	static uint8_t block[2][2048], held[2][2048];
	size_t held_size[2] = {0, 0};
	struct nr_mac_in in;
	for (unsigned now = 1; now < 400000; now++) {
		for (unsigned e = 0; e < 2; e++) {
			for (unsigned rb = 0; rb < bearers; rb++) {
				size_t room = NR_SDU_BYTES;
				uint8_t *to;
				static uint8_t big[NR_SDU_BYTES];
				if (sent[e][rb] >= messages || rand() % 4 || !(to = nr_link_room(&end[e], rb, &room))) continue;
				const size_t n = message(e, rb, sent[e][rb], big);
				if (n > room) continue;
				memcpy(to, big, n);
				if (nr_link_commit(&end[e], rb, (int)n) == 0) sent[e][rb]++;
			}
			nr_link_tick(&end[e], now);
			if (rand() % 3 == 0) continue;	/* no chance to send now */
			const size_t size = 8 + (size_t)rand() % (largest - 7);
			if (!nr_link_tx(&end[e], block[e], size, now)) continue;
			if ((unsigned)rand() % 100 < loss) continue;
			if ((unsigned)rand() % 100 < swap && !held_size[e]) {
				memcpy(held[e], block[e], size), held_size[e] = size;
				continue;
			}
			for (int k = (unsigned)rand() % 100 < repeat; k >= 0; k--) if (nr_link_rx(&end[!e], block[e], size, now, &in) && !end[e].rb[NR_DRB].cfg.um) wrong += 1000;	/* UM: the repeat is an old number */
			if (held_size[e] && rand() % 2) wrong += nr_link_rx(&end[!e], held[e], held_size[e], now, &in) ? 1000 : 0, held_size[e] = 0;
		}
		if (end[0].failed || end[1].failed) return 0;
		bool all = true;
		for (unsigned e = 0; e < 2; e++) for (unsigned rb = 0; rb < bearers; rb++) all &= sent[e][rb] == messages && (got[!e][rb] == messages || end[e].rb[rb].cfg.um);
		if (all && !nr_link_waiting(&end[0]) && !nr_link_waiting(&end[1])) return now;
	}
	return 0;
}

int main(void)
{
	char line[128];
	srand(3);
	static const struct { unsigned bits, loss, repeat, swap, largest; bool um, integrity; } t[] = {
		{12, 10, 5, 0, 66, false, false}, {12, 30, 10, 0, 40, false, true}, {12, 30, 10, 20, 1500, false, true}, {18, 10, 5, 10, 200, false, true}, {12, 5, 5, 0, 200, true, false}, {12, 0, 0, 0, 40, true, true},
	};
	for (unsigned i = 0; i < sizeof(t) / sizeof(t[0]); i++) {
		begin(t[i].bits, t[i].um, t[i].integrity, t[i].swap ? 5 : 0);
		const unsigned n = t[i].bits != 12 || t[i].um ? 1000 : t[i].largest < 60 ? 500 : 2000, ms = run(n, t[i].loss, t[i].repeat, t[i].swap, t[i].largest);
		snprintf(line, sizeof(line), "%s %2u bit, lost %2u %%, repeated %2u %%, swapped %2u %%, blocks to %4u: %u messages a bearer, %u ms, data %u/%u", t[i].um ? "UM" : "AM", t[i].bits, t[i].loss,
			 t[i].repeat, t[i].swap, t[i].largest, n, ms, got[0][NR_DRB], got[1][NR_DRB]);
		check(ms && !wrong && (!t[i].um || t[i].loss || (got[0][NR_DRB] == n && got[1][NR_DRB] == n)), line);
	}
	/* Many short runs, each from another random start: none may stall. */
	unsigned stalls = 0;
	for (unsigned seed = 0; seed < 420; seed++) {
		const unsigned i = seed % 4;
		srand(seed);
		begin(t[i].bits, false, t[i].integrity, t[i].swap ? 5 : 0);
		if (!run(100, t[i].loss, t[i].repeat, t[i].swap, t[i].largest) || wrong) stalls++;
	}
	check(!stalls, "420 short runs of the acknowledged mode: no stall, nothing wrong");
	/* A packet longer than this end can hold, pieces lost, twice and in disorder, others before and behind it. */
	unsigned bad = 0;
	for (unsigned seed = 0; seed < 200; seed++) {
		struct nr_rb *const from = &end[0].rb[NR_DRB], *const to = &end[1].rb[NR_DRB];
		struct nr_mac_in in;
		uint8_t mac[80];
		srand(seed);
		begin(12, false, false, 0);
		bad += !run(10, 0, 0, 0, 200);
		const unsigned sn = from->tx_sn, total = NR_SDU_BYTES + 1 + (unsigned)rand() % 7000, parts = (total + 59) / 60;
		from->tx_sn++, from->tx_count++;
		for (unsigned k = 10; k < 14; k++) {
			size_t room = 210;
			uint8_t *const p = nr_link_room(&end[0], NR_DRB, &room);
			nr_link_commit(&end[0], NR_DRB, (int)message(0, NR_DRB, k, p)), sent[0][NR_DRB]++;
			while (nr_link_tx(&end[0], mac, 80, 400000 + k)) if (rand() % 2) (void)nr_link_rx(&end[1], mac, 80, 400000 + k, &in);
		}
		for (unsigned i = 0; to->rx_next <= sn && i < 200 * parts; i++) {
			const unsigned part = rand() % 4 ? i % parts : (unsigned)rand() % parts, at = part * 60, n = at + 60 < total ? 60 : total - at, so = at ? 2 : 0;
			uint8_t pdu[80] = {from->cfg.lcid, (uint8_t)(2 + so + n), (uint8_t)(0x80 | (at ? 0x20 : 0) | (at + n < total ? 0x10 : 0) | sn >> 8), (uint8_t)sn, (uint8_t)(at >> 8), (uint8_t)at};
			if (rand() % 5) (void)nr_link_rx(&end[1], pdu, 4 + so + n, 400020, &in);
			if (rand() % 9 == 0) (void)nr_link_tx(&end[1], mac, 80, 400020);
		}
		bad += to->rx_next <= sn || !run(20, 10, 5, 0, 200) || wrong || to->skip;
	}
	check(!bad, "200 packets longer than the store, to 8 kB: acknowledged and dropped, all others arrive");
	/* On a signalling bearer the other end would wait for the answer: the connection ends, whichever piece is the first too many. */
	unsigned ended = 0;
	for (unsigned at = 0; at <= NR_SDU_BYTES; at += 60) {
		struct nr_mac_in one;
		uint8_t pdu[80] = {end[0].rb[NR_SRB1].cfg.lcid, at ? 64 : 62, (uint8_t)(0x90 | (at ? 0x20 : 0)), 0, (uint8_t)(at >> 8), (uint8_t)at};
		if (!at) begin(12, false, false, 0);
		pdu[2] |= (uint8_t)(end[0].rb[NR_SRB1].tx_sn >> 8), pdu[3] = (uint8_t)end[0].rb[NR_SRB1].tx_sn;
		ended = nr_link_rx(&end[1], pdu, (size_t)pdu[1] + 2, 5, &one) == -EMSGSIZE && end[1].failed ? 1 : end[1].failed ? 2 : 0;
	}
	check(ended == 1, "the same as signalling: not acknowledged, the connection ends");
	/* Bearers there, but no keys: only SRB1 may speak, as before security; whatever else says about ciphering. */
	begin(12, false, false, 0);
	end[0].secure = false, end[0].cipher_tx = true, end[0].nea = 2;
	memset(end[0].k_rrc_int, 0, 64);
	const uint16_t empty = end[0].tx_used;
	unsigned refused = 0;
	for (unsigned rb = NR_SRB2; rb <= NR_DRB; rb++) {
		size_t space = 60;
		uint8_t *const p = nr_link_room(&end[0], rb, &space);
		refused += p && (memset(p, 7, 60), nr_link_commit(&end[0], rb, 60)) == -EPROTO && end[0].tx_used == empty && !end[0].rb[rb].tx_count;
	}
	check(refused == 2, "without keys nothing is ciphered with zeros: SRB2 and the data bearer refuse");
	/* The same PDCP message again behind a new RLC number; one with another key; both change nothing. */
	struct nr_mac_in in;
	uint8_t mac[64];
	begin(12, false, false, 0);
	size_t room = 100;
	uint8_t *to = nr_link_room(&end[1], NR_SRB1, &room), old[64];
	nr_link_commit(&end[1], NR_SRB1, (int)message(1, NR_SRB1, 0, to) > 40 ? 40 : 40);
	(void)nr_link_tx(&end[1], mac, 60, 1);
	memcpy(old, mac, 60);
	wrong = 0;
	(void)nr_link_rx(&end[0], mac, 60, 1, &in);
	const unsigned was = got[0][NR_SRB1];
	old[3]++;		/* the RLC number: next */
	check(nr_link_rx(&end[0], old, 60, 1, &in) == -EACCES && got[0][NR_SRB1] == was, "replay behind a new RLC number: refused");
	begin(12, false, false, 0);
	end[0].k_rrc_int[3] ^= 1;
	room = 100, to = nr_link_room(&end[1], NR_SRB1, &room), nr_link_commit(&end[1], NR_SRB1, 40), (void)nr_link_tx(&end[1], mac, 60, 1);
	check(nr_link_rx(&end[0], mac, 60, 1, &in) == -EACCES && !got[0][NR_SRB1], "wrong integrity key: refused");
	begin(12, false, false, 0);
	for (unsigned i = 0; i < 300000; i++) {	/* whatever comes: no crash (ASan), and what is unsigned never gets through */
		uint8_t junk[80];
		for (unsigned k = 0; k < sizeof(junk); k++) junk[k] = (uint8_t)(rand() >> 5);
		junk[0] = (uint8_t)(1 + i % 2), junk[1] = (uint8_t)(rand() % 70);
		(void)nr_link_rx(&end[i / 2 % 2], junk, 1 + (size_t)rand() % sizeof(junk), i, &in);
		if (i % 5 == 0) (void)nr_link_tx(&end[i / 2 % 2], mac, 8 + i % 50, i);
	}
	check(!got[0][NR_SRB1] && !got[1][NR_SRB1] && !got[0][NR_SRB2] && !got[1][NR_SRB2], "300000 random blocks: nothing delivered on SRB1, SRB2");
	printf("  struct nr_link: %zu bytes\nlink_test: %s\n", sizeof(struct nr_link), failures ? "FAIL" : "PASS");
	return failures != 0;
}
