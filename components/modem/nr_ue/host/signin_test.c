/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* signin_test <SNR per tone, dB> <rounds>: a whole sign-in, a ping and a DNS question with the phone's and the cell's layers (nr_l3), every
 * block over the air of link_test.c: orders (DCI 1_0 and 0_0), blocks both ways, answers. Card: TS 35.208 test set 1, network 001-01. */
#define main link_main
#include "link_test.c"
#undef main

#include "nr_core.h"
#include "nr_ue.h"

static struct nr_ue ue;
static struct nr_core core;
static struct nr_sub subs[1];
static struct s3_softsim_profile card;
static struct s3_softsim_sequence sequence;
static struct nr_gnb_work work __attribute__((aligned(16)));
static struct nr_camp c;
static cplxf mem[nr_gnb_tones + 4096] __attribute__((aligned(16)));
static struct nr_own own;
static int pings, names, orders, blocks, lost_down, lost_up, no_answer, asked;

static void ip_in(void *context, const uint8_t *p, size_t size)
{
	if (size >= 28 && p[9] == 1 && p[20] == 0) pings++;
	if (size >= 45 && p[9] == 17 && p[28] == 0xab) names++;
}

/* The slot built in t on the air. */
static void on_air(struct nr_gnb_slot *t)
{
	size_t counts[3], n;
	(void)nr_gnb_stage(t, 0, counts);
	memset(air, 0, 40000 * sizeof(*air));
	for (int b = 0; b < 3; b++) {
		const uint32_t *v = esp_sdr_tx_loop_buf(b, &n);
		for (size_t i = 0; i < counts[b]; i++) air[nr_bank_at[b] + (int32_t)i] = CMPLXF((float)((int32_t)(v[i] << 22) >> 22), (float)((int32_t)(v[i] << 12) >> 22));
		if (b < 2 && counts[b] < (size_t)(nr_bank_at[b + 1] - nr_bank_at[b] - 14)) break;
	}
}

/* A capture of the cell's. */
static struct nr_gnb_heard caught(float complex *x, int slot)
{
	static uint32_t v[16384];
	double e = 0;
	for (int i = 0; i < 16380; i++) e += crealf(x[i] * conjf(x[i]));
	const double k = 60 / sqrt(e / 16380);
	for (int i = 0; i < 16380; i++) v[i] = ((uint32_t)lround(fmax(-511, fmin(511, k * crealf(x[i])))) & 1023) << 10 | ((uint32_t)lround(fmax(-511, fmin(511, k * cimagf(x[i])))) & 1023);
	return (struct nr_gnb_heard){.words = v, .count = 16380, .slot = slot, .start = (float)(early * 16e6)};
}

/* The phone's answer to a block (r NULL: its scheduling request), as the cell hears it. */
static int answered(const struct nr_run *r, int slot)
{
	static struct nr_answer u;
	static float complex x[16384];
	static int16_t room[NR_ROOM] __attribute__((aligned(16)));
	int metric;
	size_t n;
	u = (struct nr_answer){.s = &c.sib, .pci = c.pci, .slot = r ? (slot + r->d.k1) % 10 : own.offset, .r = r ? nr_pucch_resource(r->d.cce, 8, r->d.pucch) : 0, .ack = r != NULL,
			       .own = !own.places ? NULL : own.place + (r ? r->d.pucch % own.places : own.places), .up_khz = c.up_khz, .lo_khz = 1000 * c.up_lo_mhz};
	for (int b = 0; b < 3; b++) u.bank[b] = esp_sdr_tx_loop_buf(b, &n);
	nr_pucch_begin(&u, room);
	for (int l = 0; l < 14; l++) nr_pucch_build(&u, l, room);
	hear(u.lo_khz, 0, 12, 0, x, 16380);
	if (u.own) {
		const struct nr_gnb_heard h = caught(x, u.slot);
		const struct nr_gnb_own o = nr_gnb_own_pucch(&gnb, &h, &work);
		return r ? (o.request[0] >= 0 ? -2 : o.answer) : o.request[0] >= 0 && o.answer < 0;
	}
	return air_hear(2, u.slot, u.r, early, x, 16380, &metric);
}

/* A PUSCH of the phone at the cell: its bits. */
static int heard(const struct nr_gnb_ordered *b, const struct nr_pusch *p, const uint8_t *block, uint16_t rnti, uint8_t *out)
{
	static uint8_t room[NR_UL_MEM] __attribute__((aligned(16)));
	static float complex x[16384];
	size_t counts[3];
	float metric;
	if (nr_msg3_stage(p, block, 1000 * c.up_lo_mhz, c.up_khz, 0, room, counts)) return -1;
	nr_frame_join();
	hear(1000 * c.up_lo_mhz, 0, 12 * p->prbs, 0, x, 16380);
	const struct nr_gnb_heard h = caught(x, p->slot);
	return nr_gnb_pusch(&gnb, &h, rnti, b, &work, out, &metric);
}

static bool sign_in(int round)
{
	uint8_t out[400], block[134], dice[16];
	struct nr_run r;
	struct nr_rar a;
	struct nr_gnb_slot t;
	const uint16_t rnti = (uint16_t)(0x4601 + round);
	uint32_t now = 1000;
	for (int i = 0; i < 5; i++) dice[i] = (uint8_t)rand();
	own = (struct nr_own){.region = -1}, nr_camp_region(&c, -1);
	nr_ue_init(&ue, &card, &sequence);
	nr_ue_cell(&ue, c.sib.mcc, c.sib.mnc, c.sib.mnc_digits);
	nr_gnb_rar(0, 3, 0, rnti, block);
	if (air_slot(NR_RA, 0, 9, 15, 1, block, 8, air) < 0 || !listen(&c, 9, 15, NR_RA, &r, out, 576) || nr_rar_find(out, r.d.tbs / 8, 0, c.sib.up.prbs, &a) != 1) return printf("no response\n"), false;
	struct nr_pusch p = nr_msg3(&a, &c.sib, c.pci, c.first_pilot, 5);
	struct nr_core *which;
	core.state = NR_CORE_FREE;	/* the last one is gone */
	if (nr_ue_msg3(&ue, dice, block, (size_t)p.tbs / 8) < 0 || heard(&nr_gnb_msg3, &p, block, rnti, out) != p.tbs || nr_core_access(&core, 1, out, (size_t)p.tbs / 8, rnti, now, &which) != NR_MSG3_REQUEST) return printf("Msg3\n"), false;
	bool ndi = true, up_ndi = false, first = true;
	int size = nr_core_msg4(&core, NULL, 0);
	if (size <= 0 || nr_core_msg4(&core, block, (size_t)size) <= 0) return printf("no Msg4\n"), false;
	bool wanted = false;
	int asked_ping = 0;
	const int had = pings, named = names;
	for (int step = 0; step < 400; step++) {
		now += 12;
		const int slot = rand() % 10;
		if (!first) {
			nr_core_tick(&core, now), nr_ue_tick(&ue, now);
			size = (int)nr_core_waiting(&core) + 16;
			if (size > 133) size = 133;
			if (nr_core_dl(&core, block, (size_t)size, now) <= 0) size = 0;
			else ndi = !ndi;
		}
		for (int copy = 0; size && copy < 4; copy++) {
			nr_gnb_begin(&t, &gnb, slot, mem);
			t.own = own.places;
			if (nr_gnb_block(&t, NR_TC, rnti, ndi, 8, block, size)) return printf("block of %d bytes\n", size), false;
			on_air(&t);
			const int rounds = listen(&c, slot, rnti, NR_TC, &r, out, 576);
			if (!rounds || r.d.ndi != ndi || r.d.uplink) {
				lost_down++;
				continue;
			}
			if (first && nr_ue_msg4(&ue, out, (size_t)r.d.tbs / 8, now) != 1) return printf("Msg4 refused\n"), false;
			if (!first) {
				const int rc = nr_ue_dl(&ue, out, (size_t)r.d.tbs / 8, now);
				if (rc) printf("phone: error %d\n", rc);
			}
			blocks++;
			if (answered(&r, slot) != 1) no_answer++;	/* the cell would send it again: the phone answers and drops it */
			if (first && (nr_camp_own(&ue.ded, &own) || !own.places)) return printf("own settings\n"), false;
			nr_camp_region(&c, own.region), first = false;
			break;
		}
		if (first) continue;
		if (own.every && !nr_core_grant(&core) && nr_ue_waiting(&ue)) {
			asked++;
			if (!answered(NULL, 0)) return printf("scheduling request not heard\n"), false;
			wanted = true;
		} else if (!nr_core_grant(&core) && nr_ue_waiting(&ue) && step % 3 == 2) {	/* a random access asks for an order */
			uint8_t m3[64] = {0};
			nr_gnb_rar(1, 3, 0, (uint16_t)(rnti + 100), out);
			(void)nr_rar_find(out, 8, 1, c.sib.up.prbs, &a);
			p = nr_msg3(&a, &c.sib, c.pci, c.first_pilot, 5);
			(void)nr_ue_crnti(m3, (size_t)p.tbs / 8, rnti);
			asked++;
			if (heard(&nr_gnb_msg3, &p, m3, (uint16_t)(rnti + 100), out) == p.tbs && nr_core_access(&core, 1, out, (size_t)p.tbs / 8, (uint16_t)(rnti + 100), now, &which) != NR_MSG3_CRNTI) return printf("the cell does not know its phone\n"), false;
		}
		if (nr_core_grant(&core) || wanted) {
			wanted = false;
			up_ndi = !up_ndi;
			nr_gnb_begin(&t, &gnb, slot, mem);
			t.own = own.places;
			nr_gnb_order(&t, rnti, up_ndi, 0);
			on_air(&t);
			(void)listen(&c, slot, rnti, NR_TC, &r, out, 576);
			if (!r.found || !r.d.uplink) {
				lost_up++;
				continue;
			}
			if (r.d.prb != 20 || r.d.prbs != 12 || r.d.mcs != 4 || r.d.ndi != up_ndi || r.d.rv || r.d.row || r.d.hop) return printf("the order reads %d+%d scheme %d\n", r.d.prb, r.d.prbs, r.d.mcs), false;
			const struct nr_rar like = {.prb = r.d.prb, .prbs = r.d.prbs, .row = r.d.row, .mcs = r.d.mcs, .tc_rnti = rnti};
			p = nr_msg3(&like, &c.sib, c.pci, c.first_pilot, (slot + c.sib.pusch[0].k) % 10);
			uint8_t up[400] = {0};
			(void)nr_ue_ul(&ue, up, (size_t)p.tbs / 8, now);
			orders++;
			for (int i = 0; i < 16; i++) dice[i] = (uint8_t)rand();
			const int bits = heard(&nr_gnb_orders, &p, up, rnti, out);
			if (bits != p.tbs) lost_up++;
			else if (nr_core_ul(&core, out, (size_t)bits / 8, now, dice)) printf("cell: error\n");
		}
		if (ue.state == NR_UE_ONLINE && !asked_ping++) {
			uint8_t q[28 + 8] = {0x45, 0, 0, 36, 0, 1, 0, 0, 64, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 8, 0, 0, 0, 0, 1, 0, 1};
			static const uint8_t ask[] = {0xc0, 0, 0, 53, 0, 35, 0, 0, 0xab, 0xcd, 1, 0, 0, 1, 0, 0, 0, 0, 0, 0, 5, 't', 'o', 'w', 'e', 'r', 3, 'l', 'a', 'b', 0, 0, 1, 0, 1};
			uint8_t w2[20 + sizeof(ask)] = {0x45, 0, 0, sizeof(w2), 0, 2, 0, 0, 64, 17};
			memcpy(q + 12, ue.ip, 4), memcpy(q + 16, ue.dns, 4), memcpy(w2 + 12, ue.ip, 4), memcpy(w2 + 16, ue.dns, 4), memcpy(w2 + 20, ask, sizeof(ask));
			for (int k = 0; k < 2; k++) {
				uint8_t *h = k ? w2 : q;
				uint32_t s = 0;
				for (int i = 0; i < 20; i += 2) s += (uint32_t)(h[i] << 8 | h[i + 1]);
				s = (s & 0xffff) + (s >> 16), s = ~(s + (s >> 16)), h[10] = (uint8_t)(s >> 8), h[11] = (uint8_t)s;
			}
			uint32_t s = 0;
			for (int i = 20; i < 36; i += 2) s += (uint32_t)(q[i] << 8 | q[i + 1]);
			s = (s & 0xffff) + (s >> 16), s = ~s, q[22] = (uint8_t)(s >> 8), q[23] = (uint8_t)s;
			if (nr_ue_send_ip(&ue, q, sizeof(q)) || nr_ue_send_ip(&ue, w2, sizeof(w2))) return printf("the phone sends no packet\n"), false;
		}
		if (pings > had && names > named) return true;
	}
	printf("stuck: phone state %d cause %d, cell state %d cause %d, pings %d names %d\n", ue.state, ue.cause, core.state, core.cause, pings, names);
	return false;
}

int main(int n, char **v)
{
	static const uint8_t k[16] = {0x46, 0x5b, 0x5c, 0xe8, 0xb1, 0x99, 0xb4, 0x9f, 0xaa, 0x5f, 0x0a, 0x2e, 0xe2, 0x38, 0xa6, 0xbc},
			     opc[16] = {0xcd, 0x63, 0xcb, 0x71, 0x95, 0x4a, 0x9f, 0x4e, 0x48, 0xa5, 0x99, 0x4e, 0x37, 0xa0, 0x2b, 0xaf};
	static struct tower_net net;
	uint8_t sib1[256], out[256];
	struct nr_run r;
	int good = 0;
	snr = n > 1 ? atof(v[1]) : 20;
	const int rounds = n > 2 ? atoi(v[2]) : 5, bytes = air_init(NR_GNB_PCI, n > 3 ? atoi(v[3]) : 52, "00101", sib1);
	nr_front_init();
	memcpy(card.key, k, 16), memcpy(card.opc, opc, 16), strcpy(card.imsi, "001010000000001");
	memcpy(subs[0].card.key, k, 16), memcpy(subs[0].card.opc, opc, 16), strcpy(subs[0].card.imsi, card.imsi);
	subs[0].card.amf[0] = 0x80, subs[0].card.sqn = 32;
	c = (struct nr_camp){.ssb_khz = NR_GNB_DL_MHZ * 1000 - 150, .pci = gnb.pci, .kssb = gnb.kssb, .coreset0 = nr_gnb_coreset0, .ss0 = 6, .first_pilot = 2};
	if (bytes < 0 || nr_camp_ssb(&c) || nr_net_init(&net, 1, 1)) return printf("set-up\n"), 1;
	if (air_slot(NR_SI, 0, c.sib1_slot, 0xffff, 1, sib1, bytes, air) < 0 || !listen(&c, c.sib1_slot, 0xffff, NR_SI, &r, out, 576) || nr_camp_sib1(&c, out, r.d.tbs / 8)) return printf("no SIB1\n"), 1;
	nr_core_init(&core, &net, subs, 1);
	ue.ip_in = ip_in;
	core.group = (uint8_t)(gnb.own0 / 6), core.shift = nr_gnb_shift[0];
	for (int i = 0; i < rounds; i++) good += sign_in(i);
	printf("%d blocks, ", gnb.prbs);
	printf("%g dB: %d of %d signed in with ping and DNS; %d blocks down (%d sent again), %d up (%d lost), %d answers not heard, %d times asked for an order\n", snr, good, rounds, blocks, lost_down, orders, lost_up, no_answer, asked);
	return good != rounds;
}
