/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* What the 5G cell hears. A PUSCH without precoding is a PDSCH with other blocks: the shared receiver reads both. 38.211 6.3.2.4, 6.3.3. */
#include <math.h>
#include <string.h>

#include "enb_prach.h"
#include "nr_gnb.h"
#include "nr_ul.h"

/* The shared receiver's view: NR_CORESET0_PRB blocks from block0 of the uplink part on. */
static struct nr_dl_slot view(const struct nr_gnb *g, const struct nr_gnb_heard *h, int block0, struct nr_gnb_work *w)
{
	struct nr_dl_slot s = {.count = h->count, .start = (int)lroundf(h->start * 0.96f) - 8 /* a signal may come a little early */, .pci = g->pci, .slot = h->slot, .lo_khz = 1000 * NR_GNB_UL_MHZ, .cfo_hz = h->hz,
			       .tone0 = 12 * block0 - 6 * nr_gnb_up_prbs, .block0 = g->up0 + block0, .first_pilot = 2, .tones = w->tones};
	nr_front_level(&s, h->words, h->count);
	return s;
}

struct steps { struct nr_run *r; int16_t *room; };
static void steps(void *arg)
{
	const struct steps *s = arg;
	while (nr_run_step(s->r, s->room, false) != NR_OVER) {}
}

/* The pilots of a whole slot's block, each against its neighbour: a delay turns all pairs alike. */
static float alike(const struct nr_dl_slot *s, int prb, int prbs)
{
	cplxf sum = 0;
	float power = 0;
	for (int l = 0; l < 14; l++) {
		if (!nr_is_pilot(2, 0, 14, l)) continue;
		srsran_sequence_state_t q;
		const int16_t *y = s->tones[l] + 24 * prb;
		cplxf last = 0;
		nr_pilot_sequence(&q, s->pci, s->slot, l, 6 * (s->block0 + prb));
		for (int k = 0; k < 6 * prbs; k++, y += 4) {
			float r[2];
			srsran_sequence_state_gen_f(&q, 1.0f, r, 2);
			const cplxf z = CMPLXF((float)y[0], (float)y[1]) * CMPLXF(r[0], -r[1]);
			sum += z * conjf(last);
			power += crealf(z * conjf(z));
			last = z;
		}
	}
	return cabsf(sum) / (power + 1e-9f);
}

int nr_gnb_pusch(const struct nr_gnb *g, const struct nr_gnb_heard *h, uint16_t rnti, const struct nr_gnb_ordered *b, struct nr_gnb_work *w, uint8_t *out, float *pilots)
{
	struct nr_dl_slot s = view(g, h, 0, w);
	const struct nr_dci d = {.prb = b->prb, .prbs = b->prbs, .symbols = 14, .mcs = b->mcs, .tbs = nr_block_size(b->mcs, b->prbs, 11, 0)};
	struct nr_run r = {.s = &s, .rnti = rnti, .kind = NR_TC, .soft = w->soft, .mem = w->mem, .arrived = 14};
	for (int l = 0; l < 14; l++) r.words[l] = h->words;
	memset(w->soft, 0, sizeof(w->soft));
	nr_run_known(&r, &d);
	r.until = 14;	/* the whole block at once: its pilots tell whether there is one */
	struct steps here = {&r, w->room[0]}, there = {&r, w->room[1]};
	const bool both = sdr_phy_worker_submit_if_idle(steps, &there);
	steps(&here);
	if (both) sdr_phy_worker_join();
	*pilots = alike(&s, b->prb, b->prbs);
	return *pilots >= 0.25f && nr_run_block(&r, 8, out) ? d.tbs : 0;
}

const uint8_t nr_gnb_shift[nr_gnb_phones] = {6, 3, 9};
/* Some symbols of a PUCCH of format 1 against SIB1's resource r, or against the phones' own: the sums over pilots and answers. */
struct part {
	const struct nr_gnb *g;
	const struct nr_gnb_heard *h;
	struct nr_dl_slot s;
	struct nr_gnb_work *w;
	int from, to, core, r;	/* r < 0: the own ones */
	cplxf sum[1 + nr_gnb_phones][2];	/* resource; pilots, answers against a yes */
	float power;
};
static void part(void *arg)
{
	struct part *j = arg;
	const struct nr_gnb *g = j->g;
	const int high = nr_gnb_up_prbs - NR_CORESET0_PRB;
	for (int l = j->from; l < j->to; l++)
		for (int i = 0; i < (j->r < 0 ? 1 + nr_gnb_phones : 1); i++) {
			const struct nr_place place = {.shift = i ? nr_gnb_shift[i - 1] : 0, .start = 10, .symbols = 4};	/* as in the RRCSetup (nr_gnb.c) */
			cplxf want[12];
			const int prb = nr_pucch_symbol(&g->sib, g->pci, j->h->slot, j->r, j->r < 0 ? &place : NULL, true, l, (float *)want), block0 = prb < NR_CORESET0_PRB ? 0 : high;
			j->s.tone0 = 12 * block0 - 6 * nr_gnb_up_prbs;
			if (!i) nr_dl_tones(&j->s, j->h->words, l, j->w->room[j->core], j->w->tones[l]);
			const int16_t *y = j->w->tones[l] + 24 * (prb - block0);
			for (int k = 0; k < 12; k++, y += 2) {
				j->sum[i][l % 2] += CMPLXF((float)y[0], (float)y[1]) * conjf(want[k]);
				if (!i) j->power += (float)y[0] * (float)y[0] + (float)y[1] * (float)y[1];
			}
		}
}

/* Symbols from .. middle on this core, middle .. to on the other. */
static void parts(struct part j[2], const struct nr_gnb *g, const struct nr_gnb_heard *h, struct nr_gnb_work *w, int from, int middle, int to, int r)
{
	j[0] = (struct part){.g = g, .h = h, .s = view(g, h, 0, w), .w = w, .from = from, .to = middle, .r = r};
	j[1] = j[0], j[1].from = middle, j[1].to = to, j[1].core = 1;
	const bool both = sdr_phy_worker_submit_if_idle(part, &j[1]);
	part(&j[0]);
	if (both) sdr_phy_worker_join();
	else part(&j[1]);
}

static float square(cplxf z) { return crealf(z * conjf(z)); }

int nr_gnb_pucch(const struct nr_gnb *g, const struct nr_gnb_heard *h, int r, struct nr_gnb_work *w, float *metric)
{
	struct part j[2];	/* the two hops: no common phase */
	parts(j, g, h, w, 0, 7, 14, r);
	float yes = 0, no = 0;
	for (int i = 0; i < 2; i++) yes += square(j[i].sum[0][0] + j[i].sum[0][1]), no += square(j[i].sum[0][0] - j[i].sum[0][1]);
	*metric = (yes > no ? yes : no) / (84.0f * (j[0].power + j[1].power) + 1e-9f);
	return *metric < 0.1f ? -1 : yes > no;	/* noise alone: 0.012 on the mean */
}

struct nr_gnb_own nr_gnb_own_pucch(const struct nr_gnb *g, const struct nr_gnb_heard *h, struct nr_gnb_work *w)
{
	struct part j[2];
	struct nr_gnb_own o;
	parts(j, g, h, w, 10, 12, 14, -1);
	for (int i = 0; i < 1 + nr_gnb_phones; i++) {
		const cplxf p = j[0].sum[i][0] + j[1].sum[i][0], a = j[0].sum[i][1] + j[1].sum[i][1];
		const float yes = square(p + a), no = square(p - a);
		o.metric[i] = (yes > no ? yes : no) / (48.0f * (j[0].power + j[1].power) + 1e-9f);
		*(i ? &o.request[i - 1] : &o.answer) = o.metric[i] < 0.25f ? -1 : yes > no;	/* noise alone: over it once in 160000 */
	}
	return o;
}

void nr_gnb_prach(const struct nr_gnb *g, double hz, double late_us, struct enb_prach_cfg *c)
{
	*c = (struct enb_prach_cfg)ENB_PRACH_CFG_DEFAULT;
	c->root = (unsigned)g->sib.prach_root, c->zcz = (unsigned)g->sib.prach_zone;
	c->prach_rb = (unsigned)g->sib.prach_start, c->nprb = nr_gnb_up_prbs;
	c->n_preambles = 7;		/* the whole root: beyond the cell's 4 lie images and other cells' */
	c->lo_offset_hz = -7500.0;	/* NR's uplink grid lies half a tone below LTE's */
	c->cfo_hz = hz;
	c->delay_offset_us = late_us;
}

#if defined(__XTENSA__)
void nr_gnb_fold(const int16_t *x, int32_t *out, const int16_t *taps, int pairs);	/* nr_gnb_pie.S */
void l20_unpack_pie(uint32_t *words, int quads);
#else
static void nr_gnb_fold(const int16_t *x, int32_t *out, const int16_t *taps, int pairs)
{
	for (; pairs--; x += 50, out += 4)
		for (int h = 0; h < 4; h++) {	/* first half: real, imaginary; second half */
			int64_t sum = 0;
			for (int i = 0; i < 32; i++) sum += x[(h / 2) * 24 + i] * taps[32 * h + i];
			out[h] = (int32_t)sum;
		}
}
static void l20_unpack_pie(uint32_t *w, int quads)
{
	for (int i = 0; i < 4 * quads; i++) w[i] = ((uint32_t)((int32_t)(w[i] << 12) >> 22) & 0xffffU) | (uint32_t)((int32_t)(w[i] << 22) >> 22) << 16;
}
#endif

/* enb_prach_front() with vectors: the same sums (its comments say why these), the words are changed. 25 samples make two outputs: 0 to 11 and
 * half of 12, the other half and 13 to 24. */
int nr_gnb_prach_front(struct enb_prach *p, uint32_t *words, int n, float start)
{
	enum { pairs = ENB_PRACH_NFFT / 2, some = 64 };
	const long at = lroundf(start + (float)enb_prach_window_nominal_us(p) * 16.0f), s0 = at - 6;
	if (s0 < 0 || s0 + 25 * pairs + 3 > n) return -1;
	p->window_us = ((double)at - (double)start) / 16.0;
	const double w = -6.283185307179586 * (p->fc_hz + p->cfg.cfo_hz) / ENB_PRACH_RX_HZ, step = fmod(25.0 * w, 6.283185307179586);
	int16_t taps[4][32] __attribute__((aligned(16))) = {{0}};
	int32_t dc[4], sum[some][4];
	for (int h = 0; h < 2; h++) {
		int64_t re = 0, im = 0;
		for (int i = 0; i < 13; i++) {
			const int k = 12 * h + i;
			const float a = k == 12 ? 8192.0f : 16384.0f;
			const int c = (int)lroundf(a * cosf((float)(w * k))), d = (int)lroundf(a * sinf((float)(w * k)));
			taps[2 * h][2 * i] = taps[2 * h + 1][2 * i + 1] = (int16_t)(c > 32767 ? 32767 : c);
			taps[2 * h][2 * i + 1] = (int16_t)-d, taps[2 * h + 1][2 * i] = (int16_t)d;
			re += p->dc_i * c - p->dc_q * d, im += p->dc_i * d + p->dc_q * c;
		}
		dc[2 * h] = (int32_t)(re / 16), dc[2 * h + 1] = (int32_t)(im / 16);
	}
	l20_unpack_pie(words + (s0 & ~3L), (25 * pairs + 8) / 4);
	const float sr = cosf((float)step), si = sinf((float)step);
	float *y = p->y;
	for (int m = 0; m < pairs; m += some) {	/* the phase of each pair, exact every 64 */
		const float a = (float)fmod(w * (double)(s0 + 25L * m), 6.283185307179586);
		float c = cosf(a), d = sinf(a);
		nr_gnb_fold((const int16_t *)(words + s0 + 25 * m), sum[0], taps[0], some);
		for (int i = 0; i < some; i++, y += 4) {
			const float a0 = (float)(sum[i][0] - dc[0]), b0 = (float)(sum[i][1] - dc[1]), a1 = (float)(sum[i][2] - dc[2]), b1 = (float)(sum[i][3] - dc[3]);
			y[0] = a0 * c - b0 * d, y[1] = a0 * d + b0 * c;
			y[2] = a1 * c - b1 * d, y[3] = a1 * d + b1 * c;
			const float t = c * sr - d * si;
			d = c * si + d * sr, c = t;
		}
	}
	return 0;
}

void nr_gnb_near(const struct nr_gnb *g, struct enb_prach_det *d)
{
	/* A preamble f Hz off has an image 1250 Hz away, 1 / u = 75 of 839 lags beside it (root 128: u = 179): over 625 Hz the larger peak. */
	const double shift = 119 * ENB_PRACH_SEQ_US / ENB_PRACH_NZC, image = 75 * ENB_PRACH_SEQ_US / ENB_PRACH_NZC, far = 20;
	const double lag = d->delay_us - (double)d->rapid * shift;
	for (int sign = -1; sign <= 1 && d->delay_us > far; sign += 2)
		for (int r = 0; r < g->sib.preambles; r++) {
			const double t = lag + sign * image + r * shift;
			if (t < -6 || t > far) continue;
			d->rapid = (unsigned)r, d->delay_us = t, d->cfo_hz -= (float)sign * 1250.0f;
			d->ta = (unsigned)(t > 0 ? lround(t / ENB_PRACH_TA_US) : 0);
			return;
		}
}

void nr_gnb_rar(int rapid, int advance, int row, uint16_t tc_rnti, uint8_t out[8])
{
	/* 38.321 6.2.3, 38.213 8.2: no hopping, scheme 0, +8 dB. */
	const uint32_t grant = (uint32_t)((nr_gnb_msg3.prbs - 1) * nr_gnb_up_prbs + nr_gnb_msg3.prb) << 12 | (uint32_t)row << 8 | 7U << 1;
	const uint64_t v = (uint64_t)advance << 43 | (uint64_t)grant << 16 | tc_rnti;
	out[0] = (uint8_t)(0x40 | rapid);
	for (int i = 0; i < 7; i++) out[1 + i] = (uint8_t)(v >> (8 * (6 - i)));
}
