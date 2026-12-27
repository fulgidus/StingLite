/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* 38.211 6.3.1, 6.3.2.4 and 6.4.1, 38.212 6.2, 38.213 8.2, 8.3 and 9.2.1, 38.321 6.1.5 and 6.2.3. */
#include <errno.h>
#include <math.h>
#include <string.h>

#include "srsran.h"

#include "lte_phy_internal.h"	/* rrc_read() */
#include "nr_code.h"
#include "nr_dl.h"
#include "nr_dl_priv.h"
#include "nr_ul.h"

int nr_rar_find(const uint8_t *pdu, int bytes, int rapid, int up_prbs, struct nr_rar *r)
{
	int found = 0;
	for (int i = 0, more = 1; more && i < bytes;) {
		const uint8_t h = pdu[i++];
		more = h >> 7;
		if (!(h >> 6 & 1)) {	/* back-off */
			found = -1;
			continue;
		}
		if (i + 7 > bytes) return 0;
		struct rrc_bits in = {.bytes = pdu + i, .bits = 56, .pos = 1};
		i += 7;
		if ((h & 0x3f) != rapid) continue;
		r->advance = (int)rrc_read(&in, 12);
		r->hop = rrc_read(&in, 1);
		int riv = (int)rrc_read(&in, 14);
		const int n = up_prbs;
		if (n * (n + 1) / 2 <= 1 << 13) riv &= (1 << (32 - __builtin_clz((unsigned)(n * (n + 1) / 2 - 1)))) - 1;	/* only the low bits it needs */
		r->prbs = riv / n + 1, r->prb = riv % n;
		if (r->prb + r->prbs > n) r->prbs = n - riv / n + 1, r->prb = n - 1 - riv % n;
		r->row = (int)rrc_read(&in, 4);
		r->mcs = (int)rrc_read(&in, 4);
		r->tpc = (int)rrc_read(&in, 3);
		(void)rrc_read(&in, 1);
		r->tc_rnti = (int)rrc_read(&in, 16);
		return r->prb >= 0 && r->prb + r->prbs <= n;
	}
	return found;
}

struct nr_pusch nr_msg3(const struct nr_rar *r, const struct nr_sib1 *s, int pci, int first_pilot, int slot)
{
	struct nr_pusch p = {.pci = pci, .slot = slot, .prb = r->prb, .prbs = r->prbs, .first_pilot = first_pilot, .mcs = r->mcs, .rnti = (uint16_t)r->tc_rnti, .base = s->up_carrier + s->up.prb};
	if (r->hop || r->row >= s->npusch || s->transform_precoding) return p;
	p.type_b = s->pusch[r->row].type_b;
	p.symbol = s->pusch[r->row].symbol, p.symbols = s->pusch[r->row].symbols;
	p.tbs = nr_pusch_size(&p);
	return p;
}

/* Additional position 2 (38.211 table 6.4.1.1.3-3): type A counts from the slot's start, as downlink; type B from the block's. */
static bool pilot_at(const struct nr_pusch *p, int l)
{
	if (!p->type_b) return nr_is_pilot_of(p->single ? 1 : 2, p->first_pilot, p->symbol, p->symbols, l);
	const int d = p->symbols, at = l - p->symbol, step = d >= 12 ? 5 : d >= 10 || (d >= 5 && d <= 7) ? 4 : d >= 8 ? 3 : 14, last = d >= 8 ? 2 * step : step;
	return at == 0 || at == last || (at == step && !p->single);
}

int nr_pusch_bits(const struct nr_pusch *p)
{
	int n = 0;
	for (int l = p->symbol; l < p->symbol + p->symbols; l++) n += !pilot_at(p, l);
	return 12 * nr_mcs_bits(p->mcs) * p->prbs * n;
}

int nr_pusch_size(const struct nr_pusch *p) { return nr_block_size(p->mcs, p->prbs, nr_pusch_bits(p) / (12 * nr_mcs_bits(p->mcs) * p->prbs), 0); }

void nr_pusch_encode(const struct nr_pusch *p, const uint8_t *block, uint8_t *bits)
{
	static const uint8_t start[4] = {0, 13, 25, 43};
	uint8_t code[52 * 208];
	struct nr_ldpc c;
	nr_ldpc_plan(p->tbs, &c);
	const int e = nr_pusch_bits(p), fill = 10 * c.z - c.k;	/* the filler bits are not sent */
	const int rows = (e + fill) / c.z - 7;	/* version 0: what is sent */
	nr_ldpc_encode(&c, block, p->rv || rows > 42 ? 42 : rows < 4 ? 4 : rows, code);
	const int q = nr_mcs_bits(p->mcs);
	for (int part = 0, at = start[p->rv] * c.z; part < q; part++)	/* the bits of a tone lie e / q apart (38.212 5.4.2.2) */
		for (int k = part; k < e;) {	/* runs without a gap or wrap */
			if (nr_ldpc_place(&c, at) < 0) at += fill;
			const int to = at + 2 * c.z, stop = to < c.k ? c.k : 52 * c.z;
			int run = stop - to;
			for (const uint8_t *from = code + to; run && k < e; run--, k += q) bits[k] = *from++;
			at = stop - run == 52 * c.z ? 0 : stop - run - 2 * c.z;
		}
	srsran_sequence_apply_bit(bits, bits, (uint32_t)e, ((uint32_t)p->rnti << 15) + (uint32_t)p->pci);
}

bool nr_pusch_symbol(const struct nr_pusch *p, const uint8_t *bits, int l, float *tones)
{
	const int n = 12 * p->prbs;
	if (l < p->symbol || l >= p->symbol + p->symbols) return false;
	if (pilot_at(p, l)) {	/* every second tone, 3 dB up: the tones between stay empty */
		srsran_sequence_state_t q;
		float r[2];
		nr_pilot_sequence(&q, p->pci, p->slot, l, 6 * (p->base + p->prb));
		memset(tones, 0, sizeof(float) * 2 * (size_t)n);
		for (int k = 0; k < n; k += 2) {
			srsran_sequence_state_gen_f(&q, 1.0f, r, 2);
			tones[2 * k] = r[0], tones[2 * k + 1] = r[1];
		}
		return true;
	}
	const int q = nr_mcs_bits(p->mcs);
	for (int k = p->symbol; k < l; k++) bits += pilot_at(p, k) ? 0 : q * n;
	for (int k = 0; k < 2 * n; k++, bits += k % 2 ? 0 : q) {	/* 38.211 5.1.3, 5.1.4: signs, then sizes */
		const float size = q == 2 ? (float)M_SQRT1_2 : bits[2 + k % 2] ? 0.9486833f : 0.3162278f;
		tones[k] = bits[k % 2] ? -size : size;
	}
	return true;
}

int nr_pucch_resource(int cce, int cces, int indicator) { return 2 * cce / cces + 2 * indicator; }

/* The part of an answer symbol l lies in, before or after the hop. */
static int part(const struct nr_place *own, int l) { return own ? l >= own->start + own->symbols / 2 : l >= 7; }

/* Symbol l of an answer: the block (returned), the sequence u, its cyclic shift, the symbol's phase in quarters of pi. */
static int pucch_place(const struct nr_sib1 *s, int pci, int slot, int r, const struct nr_place *own, bool ack, int l, int *u, int *shift, int *turn)
{
	const int id = s->pucch_hopping_id < 0 ? pci : s->pucch_hopping_id, hop = part(own, l);
	const int shifts = s->pucch_set == 11 ? 2 : 4, offset = s->pucch_set == 13 ? 2 : s->pucch_set == 14 ? 4 : 0;
	const int in = r % 8 / shifts, low = offset + in, high = s->up.prbs - 1 - offset - in;
	float c[8];
	srsran_sequence_state_t q;
	*u = id % 30;
	if (s->pucch_hopping == 1) {	/* group hopping: enabled */
		srsran_sequence_state_init(&q, (uint32_t)(id / 30));
		srsran_sequence_state_advance(&q, 8U * (uint32_t)(2 * slot + hop));
		srsran_sequence_state_gen_f(&q, 1.0f, c, 8);
		int f = 0;
		for (int m = 0; m < 8; m++) f += c[m] < 0 ? 1 << m : 0;
		*u = (*u + f % 30) % 30;
	}
	srsran_sequence_state_init(&q, (uint32_t)id);
	srsran_sequence_state_advance(&q, 8U * (uint32_t)(14 * slot + l));
	srsran_sequence_state_gen_f(&q, 1.0f, c, 8);
	*shift = own ? own->shift : r % 8 % shifts * (12 / shifts);
	for (int m = 0; m < 8; m++) *shift += c[m] < 0 ? 1 << m : 0;
	*shift %= 12;
	/* Pilots in the even symbols, the answer (BPSK) in the odd ones: d = (1 + j) / sqrt(2), or its negative. */
	*turn = (l - (own ? own->start : 0)) % 2 ? (ack ? 5 : 1) : 0;
	if (own) return l >= own->start && l < own->start + own->symbols ? hop ? own->prb2 : own->prb : -1;
	return (r < 8) != hop ? low : high;
}

static void pucch_tones(int u, int shift, int turn, float tones[24])
{
	/* The sequences of 12 (38.211 table 5.2.2.2-2): 2 bits a value, (phi + 3) / 2. */
	static const uint32_t phi[30] = {
	0x2a4c08, 0xfe5e2c, 0x339cbc, 0x18cfd0, 0x866b94, 0xe740b0,
	0x2a4576, 0x264071, 0xbec4b4, 0x1ec414, 0x2f53cc, 0x25f144,
	0xf18434, 0x114f58, 0xd9bf8e, 0x2d4178, 0x87d255, 0x217e69,
	0x33c5f8, 0x21fd30, 0x1b93bb, 0xcea8ec, 0x3841fc, 0x13f4c7,
	0xf1fe24, 0x998f6c, 0x616639, 0x2c93f0, 0x8e56b6, 0x3970cc
	};
	for (int n = 0; n < 12; n++) {
		const float a = (float)M_PI * ((float)(shift * n % 12) / 6.0f + (float)((int)(phi[u] >> (2 * n) & 3U) * 2 - 3 + turn) / 4.0f);
		tones[2 * n] = cosf(a);
		tones[2 * n + 1] = sinf(a);
	}
}

int nr_pucch_symbol(const struct nr_sib1 *s, int pci, int slot, int r, const struct nr_place *own, bool ack, int l, float tones[24])
{
	int u, shift, turn;
	const int prb = pucch_place(s, pci, slot, r, own, ack, l, &u, &shift, &turn);
	pucch_tones(u, shift, turn, tones);
	return prb;
}

/* LTE's builder turns every symbol by half a tone's phase (its SC-FDMA grid lies half a tone up) and leaves the LO's phase in.
 * NR wants neither: the frequency argument takes half a tone away, and this turns symbol l so that its phase is 0 at its
 * start at the RF (38.211 5.4). khz: the LO. */
void nr_settle(cplxf *t, int n, int l, int32_t khz)
{
	const uint32_t at = 80U + 1096U * (uint32_t)l + (l >= 7 ? 8U : 0U);
	const float a = 6.28318531f * ((float)(at % 2048U) / 2048.0f - (float)((uint64_t)(uint32_t)khz * at % 15360U) / 15360.0f);
	const cplxf r = CMPLXF(cosf(a), sinf(a));
	while (n--) *t++ *= r;
}

enum { half_tone_hz = 7500 };

struct msg3 {
	const struct nr_pusch *p;
	int32_t lo_khz;
	int first;
	uint8_t *bits;
	cplxf (*t)[12 * NR_MSG3_PRB];	/* a symbol for each core */
};

static struct lte_ul_symbol msg3_symbol(void *user, int l, unsigned worker)
{
	const struct msg3 *m = user;
	const int n = 12 * m->p->prbs;
	cplxf *t = m->t[worker];
	if (nr_pusch_symbol(m->p, m->bits, l, (float *)t)) nr_settle(t, n, l, m->lo_khz);
	else memset(t, 0, (size_t)n * sizeof(cplxf));
	return (struct lte_ul_symbol){.bins = t, .count = (unsigned)n, .first_subcarrier = m->first};
}

/* The middle of the first bandwidth part: both hops lie the same distance away. */
int32_t nr_pucch_lo(const struct nr_sib1 *s, int32_t up_khz) { return up_khz + 90 * s->up.prbs; }

/* The answer is 12 tones wide, and its symbols are one sequence, shifted in time (a cyclic shift) and in phase: made once at 3.84 MS/s, brought to 10 MS/s by LTE's pack kernel (125/48, as from 15.36 to 40), and
 * from there to 40 MS/s together with its place in the band (nr_carrier_pie()). */

static float turns(int64_t n, int32_t of) { return (float)(n % of) / (float)of; }

enum { base_points = 256, base_words = NR_PUCCH_BASE / 2 };

void nr_pucch_begin(struct nr_answer *a, int16_t *room)
{
	int u, before = -1, shift, turn;
	for (int hop = 0; hop < 2; before = u, hop++) {
		(void)pucch_place(a->s, a->pci, a->slot, a->r, a->own, a->ack, !hop ? 0 : a->own ? 13 : 7, &u, &shift, &turn);
		a->wave[hop] = a->base[hop];
		if (u == before) {
			a->wave[1] = a->base[0];
			continue;
		}
		/* The tones from -6 to 5 (a forward transform: at the mirrored bins); real and imaginary part changed over for the kernels. */
		float t[24];
		pucch_tones(u, 0, 0, t);
		memset(room, 0, 4 * base_points);
		for (int i = 0; i < 12; i++) {
			int16_t *b = room + 2 * ((6 - i) & (base_points - 1));
			b[0] = (int16_t)(16000.0f * t[2 * i]), b[1] = (int16_t)(16000.0f * t[2 * i + 1]);
		}
		fft256_fwd_sc16(room);
		for (int i = 0; i < base_words; i++) {
			const int16_t *v = room + 2 * (i % base_points);
			a->base[hop][2 * i] = (int16_t)(v[1] * 76), a->base[hop][2 * i + 1] = (int16_t)(v[0] * 76);	/* 355 steps for the highest of the 30 */
		}
	}
}

/* Symbol l into its bank: `wave` (two periods of 256 samples at 3.84 MS/s and some, I and Q changed over; NULL: silence), late by `shift` twelfths of a
 * period, turned by `turn` eighths, its middle at hz from the uplink's edge up_khz. */
struct narrow { uint32_t *const *bank; int32_t up_khz, lo_khz, hz; };
static void narrow_build(const struct narrow *a, int l, const int16_t *wave, int32_t middle, int shift, int turn, int16_t *room)
{
	static const int32_t bank_words[3] = {14292, 14280, 11404};	/* NR_FRAME_WORDS, whole vectors */
	enum { dac = 40000000 };
	const int start = l * 1096 + (l >= 7) * 8 + (l % 7 != 0) * 8, body = 80 + 1096 * l + (l >= 7) * 8, cp = (body - start) / 4, k = l / 5 < 2 ? l / 5 : 2;
	int32_t from = (start * 125 + 47) / 48 - nr_bank_at[k], to = l == 13 ? bank_words[2] : ((body + 1024) * 125 + 47) / 48 - nr_bank_at[k];
	from = from < 0 ? 0 : (from + 3) & ~3, to = (to + 3) & ~3;
	if (to > bank_words[k]) to = bank_words[k];
	const int n = (to - from) / 4, quads = (n + 3) / 4;
	const int64_t w = nr_bank_at[k] + from;	/* the first word */
	if (!wave) {
		memset(a->bank[k] + from, 0, 4 * (size_t)(to - from));
		return;
	}
	/* 1. A sample for the middle of each 4 words, from the prefix on; a shift of 1 is a twelfth of the period (in 1/125 samples). */
	uint32_t *y = (uint32_t *)room;
	const int32_t late = (125 * (base_points - cp) + (125 * base_points * shift + 6) / 12) % (125 * base_points);
	pie_pack_uplink_words_flash(wave, (unsigned)(12 * w + 18 - 125 * (start / 4) + late), y, 4U * (unsigned)quads);
	l20_unpack_pie(y, quads);
	/* 2. Its frequency from the LO; the phase is 0 at the symbol's start at the RF, the offset's at the slot's. */
	const int32_t hz = middle + 1000 * (a->up_khz - a->lo_khz), all = hz + a->hz;
	const float phase = turns((int64_t)hz * (48 * w + 72 - 125 * body), 1920000000) + turns((int64_t)a->hz * (2 * w + 3), 2 * dac) - turns((int64_t)a->lo_khz * body, 15360) +
			    0.125f * (float)turn;
	int16_t fine[32] __attribute__((aligned(16))), four[8] __attribute__((aligned(16)));
	uint32_t coarse[46];
	const float step = turns(all, dac / 4);
	nr_phasors(fine, 16, 32767.0f, 0, step);
	nr_phasors((int16_t *)coarse, (n + 15) / 16, 32767.0f, phase, turns(16 * (int64_t)all, dac / 4));
	const struct pie_rotate_job job = {(int16_t *)y, (uint32_t)(n + 15) / 16, 0, coarse, fine, 9};
	pie_rotate_core(&job);
	nr_phasors(four, 4, 32767.0f, -1.5f * turns(all, dac), turns(all, dac));
	nr_carrier_pie(y, a->bank[k] + from, n, four);
}

void nr_pucch_build(const struct nr_answer *a, int l, int16_t *room)
{
	const struct narrow to = {a->bank, a->up_khz, a->lo_khz, a->hz};
	int u, shift, turn;
	const int prb = pucch_place(a->s, a->pci, a->slot, a->r, a->own, a->ack, l, &u, &shift, &turn);
	narrow_build(&to, l, prb < 0 ? NULL : a->wave[part(a->own, l)], 180000 * prb + 90000, shift, turn + 4 * shift, room);	/* tone 0 is the 7th of 12 */
}

/* A block of up to 4 the same way: its transform has 256 points instead of 1024, its samples reach the DAC's rate in one step of four. */
struct small {
	const struct nr_pusch *p;
	const uint8_t *bits;
	struct narrow to;
	int16_t *base[2], *room[2];
	float gain;
};
static void small_symbol(void *user, int l, unsigned worker)
{
	const struct small *m = user;
	const int n = 12 * m->p->prbs;
	float t[2 * 12 * NR_SMALL_PRB];
	int16_t *x = m->room[worker], *base = m->base[worker];
	if (!nr_pusch_symbol(m->p, m->bits, l, t)) {
		narrow_build(&m->to, l, NULL, 0, 0, 0, x);
		return;
	}
	memset(x, 0, 4 * base_points);
	for (int i = 0; i < n; i++) {
		int16_t *b = x + 2 * ((n / 2 - i) & (base_points - 1));
		b[0] = (int16_t)(11580.0f * t[2 * i]), b[1] = (int16_t)(11580.0f * t[2 * i + 1]);
	}
	fft256_fwd_sc16(x);
	const int k = (int)m->gain;
	for (int i = base_points - 24; i < base_words; i++) {
		const int16_t *v = x + 2 * (i % base_points);
		const int a = v[1] * k, b = v[0] * k;
		base[2 * i] = (int16_t)(a > 32000 ? 32000 : a < -32000 ? -32000 : a), base[2 * i + 1] = (int16_t)(b > 32000 ? 32000 : b < -32000 ? -32000 : b);
	}
	narrow_build(&m->to, l, base, 180000 * m->p->prb + 7500 * n, 0, 0, x);
}

int nr_msg3_stage(const struct nr_pusch *p, const uint8_t *block, int32_t lo_khz, int32_t up_khz, float hz, uint8_t *mem, size_t counts[3])
{
	const float steps = 400.0f / (2.4f * sqrtf(12.0f * (float)p->prbs));	/* of the DAC, a tone */
	if (!p->tbs || p->tbs > 2024 || p->prbs > NR_MSG3_PRB) return -EINVAL;	/* more bits than the encoder's z of 208 takes */
	if (p->prbs <= NR_SMALL_PRB) {
		_Static_assert(4 * NR_PUCCH_BASE + 48 * 13 * NR_SMALL_PRB <= NR_UL_MEM, "the room is enough");
		static uint32_t *bank[3];	/* the worker goes on with both */
		static struct small m;
		m = (struct small){.p = p, .bits = mem + 4 * NR_PUCCH_BASE, .base = {(int16_t *)mem, (int16_t *)mem + NR_PUCCH_BASE}, .gain = steps * 64.0f * base_points / 11580.0f + 0.5f};
		const int rc = nr_frame_rooms(bank, m.room, counts);
		if (rc) return rc;
		m.to = (struct narrow){bank, up_khz, lo_khz, (int32_t)lroundf(hz)};
		nr_pusch_encode(p, block, mem + 4 * NR_PUCCH_BASE);
		nr_frame_both(small_symbol, &m);
		return 0;
	}
	static struct msg3 m;	/* both cores go on with it */
	m = (struct msg3){.p = p, .lo_khz = lo_khz, .first = (up_khz + 180 * p->prb - lo_khz) / 15, .t = (void *)mem, .bits = mem + 2 * sizeof(*m.t)};
	nr_pusch_encode(p, block, m.bits);
	return nr_frame_open(msg3_symbol, &m, steps * 64.0f, hz - half_tone_hz, counts);
}
