/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* link_test <SNR per tone, dB> <rounds>: the phone's code against the cell's (components/tower/nr) on the PC: SIB1, preamble, response,
 * Msg3, a Msg4-like block and its answer, each through a channel (delay, echo, +-300 Hz, noise). */
#include <complex.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <esp_sdr/esp_sdr_tx.h>

#include "nr_camp.h"
#include "nr_gnb.h"
#include "nr_radio.h"
#include "prach_gen.h"

extern struct nr_gnb gnb;
int air_init(int pci, int prbs, const char *plmn, uint8_t *sib1);
int air_slot(int what, int own, int slot, int rnti, int arg, const uint8_t *pdu, int bytes, float complex *air);
void air_channel(const float complex *air, double from, int have, double rate, double early, int n, double tone, double snr, float complex *out);
int air_hear(int what, int slot, int arg, double early, const float complex *x, int n, int *out);

enum { long_slot = 60000 };
static float complex air[long_slot], y[16384], moved[long_slot];
static uint32_t w[16384];
static const double early = 164 / 15.36e6;
static double snr;
static float most = -99, least = 99, worst_hz, sum_hz;
static int looks;
static double sent_hz;

/* The LO of the sender against the receiver's: hz. */
static void move(int n, double hz)
{
	for (int i = 0; i < n; i++) moved[i] = air[i] * (float complex)cexp(2 * I * M_PI * fmod(hz * i / 40e6, 1));
}
static double tone_size(int n)	/* a tone's amplitude if 144 of them hold the power */
{
	double p = 0; int k = 0;
	for (int i = 0; i < n; i++) if (cabsf(air[i]) > 0) p += crealf(air[i] * conjf(air[i])), k++;
	return sqrt(p / k);
}

static int listen(struct nr_camp *c, int slot, uint16_t rnti, enum nr_kind kind, struct nr_run *r, uint8_t *out, int tones)
{
	static uint8_t mem[NR_DL_MEM] __attribute__((aligned(16)));
	static int16_t tone[14][2 * NR_TONES], room[NR_ROOM] __attribute__((aligned(16)));
	static int8_t soft[NR_SOFT];
	move(40000, (NR_GNB_DL_MHZ * 1000 - c->rx.lo_khz) * 1e3);
	const unsigned seed = (unsigned)rand();	/* air.c: its third number is the offset */
	srand(seed), (void)rand(), (void)rand(), sent_hz = rand() % 600 - 300, srand(seed);
	air_channel(moved, 40e6, 40000, 16e6, early, 16384, tone_size(40000) / sqrt(tones), snr, y);
	double p = 0;
	for (int i = 0; i < 16384; i++) p += crealf(y[i] * conjf(y[i]));
	const double k = 50 / sqrt(p / 16384);
	for (int i = 0; i < 16384; i++) w[i] = ((uint32_t)lround(fmax(-511, fmin(511, k * crealf(y[i]) + 4))) & 1023) << 10 | ((uint32_t)lround(fmax(-511, fmin(511, k * cimagf(y[i]) - 3))) & 1023);
	c->rx.count = 16380, c->rx.start = 164, c->rx.slot = slot, c->rx.tones = tone;
	nr_front_level(&c->rx, w, 16380);
	memset(soft, 0, sizeof(soft));
	*r = (struct nr_run){.s = &c->rx, .rnti = rnti, .kind = kind, .soft = soft, .mem = mem, .arrived = 14};
	for (int l = 0; l < 14; l++) r->words[l] = w;
	while (nr_run_step(r, room, false) != NR_OVER);
	const float off = nr_run_offset(r, room);
	int ok = nr_run_block(r, 12, out);
	if (!ok && nr_run_rest(r)) {
		while (nr_run_step(r, room, false) != NR_OVER);
		ok = nr_run_block(r, 12, out);
	}
	if (ok && kind != NR_TC) { const float e = fabsf(off - (float)sent_hz); worst_hz = fmaxf(worst_hz, e), sum_hz += e, looks++; }
	if (ok) { const float late = r->late; most = fmaxf(most, late), least = fminf(least, late); }
	return ok;
}

/* The banks as sent, seen from the cell's uplink radio. */
static void hear(int32_t lo_khz, double hz, int tones, double late, float complex *x, int n)
{
	static const size_t counts[3] = NR_FRAME_WORDS;
	size_t room;
	memset(air, 0, sizeof(air));
	for (int b = 0; b < 3; b++) {
		const uint32_t *v = esp_sdr_tx_loop_buf(b, &room);
		for (size_t i = 0; i < counts[b]; i++) air[nr_bank_at[b] + (int32_t)i] = CMPLXF((float)((int32_t)(v[i] << 22) >> 22), (float)((int32_t)(v[i] << 12) >> 22));
	}
	move(40000, (lo_khz - NR_GNB_UL_MHZ * 1000) * 1e3 + hz);
	air_channel(moved, 40e6, 40000, 16e6, early + late, n, tone_size(40000) / sqrt(tones), snr, x);
}

static int put(const uint32_t *v, unsigned n, void *arg)
{
	int *at = arg;
	for (unsigned i = 0; i < n; i++) air[(*at)++] = CMPLXF((float)((int32_t)(v[i] << 22) >> 22), (float)((int32_t)(v[i] << 12) >> 22));
	return 0;
}

int main(int n, char **v)
{
	static struct prach_work work;
	uint8_t sib1[256], out[256];
	struct nr_run r;
	snr = n > 1 ? atof(v[1]) : 20;
	const int rounds = n > 2 ? atoi(v[2]) : 20, bytes = air_init(NR_GNB_PCI, 52, "999070", sib1);
	int good[6] = {0};
	nr_front_init();
	/* What the MIB says; the SSB's centre lies 10 tones under the carrier's. */
	struct nr_camp c = {.ssb_khz = NR_GNB_DL_MHZ * 1000 - 150, .pci = gnb.pci, .kssb = gnb.kssb, .coreset0 = nr_gnb_coreset0, .ss0 = 6, .first_pilot = 2};
	if (bytes < 0 || nr_camp_ssb(&c) || c.sib1_slot != nr_gnb_sib1_slot) return printf("the SSB says something else\n"), 1;
	for (int t = 0; t < rounds; t++) {
		if (air_slot(NR_SI, 0, c.sib1_slot, 0xffff, 1, sib1, bytes, air) < 0) return printf("no SIB1\n"), 1;
		if (listen(&c, c.sib1_slot, 0xffff, NR_SI, &r, out, 576) && !memcmp(out, sib1, (size_t)bytes) && !nr_camp_sib1(&c, out, r.d.tbs / 8)) good[0]++;
		if (!good[0]) continue;
		/* The preamble: once for each number the cell has. */
		int heard[12], slot = 0, at = 0;
		while (!nr_camp_prach_here(&c, 1, slot)) slot++;
		const int rapid = t % c.sib.preambles;
		const double late = 1e-6 * (t % 5);
		static float complex x[40000];
		memset(air, 0, sizeof(air));
		(void)prach_gen(&work, (unsigned)c.sib.prach_root, (unsigned)c.sib.prach_zone, (unsigned)rapid, put, &at);
		move(at, (c.up_lo_mhz - NR_GNB_UL_MHZ) * 1e6 + nr_camp_prach_hz(&c));
		air_channel(moved, 40e6, at, 16e6, early + late, 16380, tone_size(at) / sqrt(70), snr, x);
		const int m = air_hear(0, slot, 0, early, x, 16380, heard);
		if (m == 1 && heard[0] == rapid && slot == nr_gnb_prach_slot && fabs(heard[1] * 1e-3 - late * 1e6) < 1) good[1]++;
		else if (good[1] < 1 && t < 3) printf("preamble %d: %d heard, first %d, %d ns\n", rapid, m, heard[0], heard[1]);
		/* The response, and Msg3 as it wants it. */
		const uint16_t number = (uint16_t)(0x4601 + t);
		uint8_t rar[8];
		struct nr_rar a;
		nr_gnb_rar(rapid, 3, 0, number, rar);
		if (air_slot(NR_RA, 0, 7, nr_camp_ra_rnti(slot), 1, rar, 8, air) < 0) return printf("no response\n"), 1;
		if (!listen(&c, 7, nr_camp_ra_rnti(slot), NR_RA, &r, out, 576) || nr_rar_find(out, r.d.tbs / 8, rapid, c.sib.up.prbs, &a) != 1 || a.tc_rnti != number || a.advance != 3) continue;
		good[2]++;
		uint8_t pdu[64] = {0}, mem[NR_UL_MEM] __attribute__((aligned(16)));
		int got[64];
		size_t counts[3];
		const struct nr_pusch p = nr_msg3(&a, &c.sib, c.pci, c.first_pilot, (7 + c.sib.pusch[a.row].k + 2) % 10);
		for (int i = 0; i < p.tbs / 8; i++) pdu[i] = (uint8_t)rand();
		const int32_t mlo = 1000 * c.up_lo_mhz;
		if (nr_msg3_stage(&p, pdu, mlo, c.up_khz, 0, mem, counts)) continue;
		nr_frame_join();
		hear(mlo, 0, 12 * p.prbs, 0, x, 16380);
		if (air_hear(1, p.slot, number, early, x, 16380, got) == p.tbs && !memcmp(got, pdu, (size_t)p.tbs / 8)) good[3]++;
		/* Msg4 and the answer. */
		uint8_t m4[40];
		for (int i = 0; i < 40; i++) m4[i] = (uint8_t)rand();
		if (air_slot(NR_TC, 0, 3, number, 1 + t % 8, m4, 40, air) < 0) return printf("no Msg4\n"), 1;
		if (!listen(&c, 3, number, NR_TC, &r, out, 576) || memcmp(out, m4, 40)) continue;
		good[4]++;
		static int16_t room[NR_ROOM] __attribute__((aligned(16)));
		static struct nr_answer u;
		u = (struct nr_answer){.s = &c.sib, .pci = c.pci, .slot = (3 + r.d.k1) % 10, .r = nr_pucch_resource(r.d.cce, NR_CORESET0_PRB / 6, r.d.pucch), .ack = t % 3 != 0, .up_khz = c.up_khz, .lo_khz = 1000 * c.up_lo_mhz};
		for (int b = 0; b < 3; b++) u.bank[b] = esp_sdr_tx_loop_buf(b, &counts[0]);
		nr_pucch_begin(&u, room);
		for (int l = 0; l < 14; l++) nr_pucch_build(&u, l, room);
		hear(u.lo_khz, 0, 12, 0, x, 16380);
		if (air_hear(2, u.slot, u.r, early, x, 16380, got) == u.ack) good[5]++;
	}
	printf("%g dB, %d rounds: SIB1 %d, preamble %d, response %d, Msg3 %d, Msg4 %d, answer %d; slots late by %.1f to %.1f samples (sent: -0.4 to 1.2); offset wrong by %.0f Hz on the mean, %.0f at most\n", snr, rounds, good[0], good[1], good[2], good[3], good[4], good[5], least, most, sum_hz / looks, worst_hz);
	for (int i = 0; i < 6; i++) if (good[i] != rounds) return 1;
	return 0;
}
