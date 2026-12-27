/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* What the 5G cell sends: 38.211 7.3, 7.4; 38.212 7.1 to 7.3; 38.213 13; 38.331 (MIB). */
#include <math.h>
#include <string.h>

#include "srsran.h"

#include <esp_sdr/esp_sdr.h>

#include "nr_code.h"
#include "nr_gnb.h"

void nr_gnb_begin(struct nr_gnb_slot *t, const struct nr_gnb *g, int slot, cplxf *mem)
{
	*t = (struct nr_gnb_slot){.g = g, .slot = slot, .mem = mem};
}

/* Symbol l's tones from tone first of the carrier on; new ones are empty. */
static cplxf *row(struct nr_gnb_slot *t, int l, int first, int count)
{
	struct lte_ul_symbol *s = &t->s[l];
	if (!s->count) {
		*s = (struct lte_ul_symbol){t->mem + t->used, (unsigned)count, first - 6 * t->g->prbs};
		memset(t->mem + t->used, 0, (size_t)count * sizeof(cplxf));
		t->used += count;
	}
	return t->mem + (s->bins - t->mem) + (first - 6 * t->g->prbs - s->first_subcarrier);
}

static void put(uint8_t **b, unsigned v, int n)
{
	while (n--) *(*b)++ = v >> n & 1;
}

/* bits: n of them, then room for the CRC24C, which starts with `ones` set bits. */
static void add_crc(uint8_t *bits, int n, int ones, unsigned mask)
{
	static srsran_crc_t crc;
	uint8_t b[24 + 64];
	if (!crc.order) srsran_crc_init(&crc, 0x1B2B117, 24);
	memset(b, 1, (size_t)ones);
	memcpy(b + ones, bits, (size_t)n);
	uint8_t *p = bits + n;
	put(&p, srsran_crc_checksum(&crc, b, ones + n) ^ mask, 24);
}

/* Tones [k, to) of the SSB and of a control channel: every fourth from `pilot` on a pilot, the others the code's next bits (from *e), scrambled. */
static void tones(cplxf *y, int k, int to, int pilot, const uint8_t *code, int *e, srsran_sequence_state_t *pilots, srsran_sequence_state_t *scr)
{
	for (; k < to; k++) {
		const bool is = k % 4 == pilot;
		float w[2];
		srsran_sequence_state_gen_f(is ? pilots : scr, (float)M_SQRT1_2, w, 2);
		for (int i = 0; i < 2 && !is; i++) if (code[nr_polar_index((*e)++)]) w[i] = -w[i];
		y[k] = CMPLXF(w[0], w[1]);
	}
}

/* m-sequence x(i + 7) = x(i + tap) + x(i). */
static void mseq(uint8_t x[127 + 7], int tap, unsigned init)
{
	for (int i = 0; i < 7; i++) x[i] = init >> i & 1;
	for (int i = 0; i < 127; i++) x[i + 7] = x[i + tap] ^ x[i];
}

void nr_gnb_ssb(struct nr_gnb_slot *t, int sfn)
{
	/* Where payload bit i goes (38.212 table 7.1.1-1). */
	static const uint8_t to[32] = {16, 23, 18, 17, 8, 30, 10, 6, 24, 7, 0, 5, 3, 2, 1, 4,
				       9, 11, 12, 13, 14, 15, 19, 20, 21, 22, 25, 26, 27, 28, 29, 31};
	const struct nr_gnb *g = t->g;
	const int id = g->pci, first = 12 * g->point_a + g->kssb;
	uint8_t mib[32], *p = mib, bits[56], code[512], x0[134], x1[134], x2[134];
	put(&p, 0, 1);				/* a MIB */
	put(&p, (unsigned)sfn >> 4, 6);
	put(&p, 0, 1);				/* SIB1 at 15 kHz */
	put(&p, (unsigned)g->kssb, 4);
	put(&p, 0, 1);				/* the first pilot in symbol 2 */
	put(&p, nr_gnb_coreset0, 4);
	put(&p, 6, 4);				/* search space 0: slot 7 of even frames (38.213 table 13-11) */
	put(&p, 4, 3);				/* not barred; reselection allowed; spare */
	put(&p, (unsigned)sfn, 4);
	put(&p, 0, 4);				/* first half frame; k_SSB's 5th bit; reserved */
	for (int i = 0, frame = 0, other = 14; i < 32; i++)
		bits[to[(i >= 1 && i <= 6) || (i >= 24 && i <= 27) ? frame++ : i == 28 ? 10 : i > 28 ? i - 18 : other++]] = mib[i];
	srsran_sequence_state_t q;
	srsran_sequence_state_init(&q, (uint32_t)id);
	srsran_sequence_state_advance(&q, 29U * ((unsigned)sfn >> 1 & 3U));	/* the frame number's 3rd and 2nd last bits */
	float r[29];
	srsran_sequence_state_gen_f(&q, 1.0f, r, 29);
	const float *s = r;
	for (int i = 0; i < 32; i++)
		if (i != to[7] && i != to[8] && i != to[10]) bits[i] ^= *s++ < 0;
	add_crc(bits, 32, 0, 0);
	nr_polar_encode(bits, 56, code);

	mseq(x2, 4, 0x76);
	mseq(x0, 4, 1);
	mseq(x1, 1, 1);
	cplxf *pss = row(t, 2, first + 56, 127), *sss = row(t, 4, first, 240) + 56;
	for (int k = 0; k < 127; k++) {
		pss[k] = x2[(k + 43 * (id % 3)) % 127] ? -1.0f : 1.0f;
		sss[k] = x0[(k + 15 * (id / 336) + 5 * (id % 3)) % 127] ^ x1[(k + id / 3 % 112) % 127] ? -1.0f : 1.0f;
	}
	srsran_sequence_state_init(&q, (uint32_t)((id / 4 + 1) << 11) + (1U << 6) + (uint32_t)(id % 4));	/* block 0, first half */
	srsran_sequence_state_t scr;
	srsran_sequence_state_init(&scr, (uint32_t)id);
	for (int l = 3, e = 0; l < 6; l++) {
		cplxf *y = row(t, l, first, 240);
		tones(y, 0, l == 4 ? 48 : 240, id % 4, code, &e, &q, &scr);
		if (l == 4) tones(y, 192, 240, id % 4, code, &e, &q, &scr);
	}
}

/* The slot's DCI on all 8 CCEs, 48 blocks, of CORESET 0 or of the phone's own region: with every place in use interleaving changes nothing. */
static void pdcch(struct nr_gnb_slot *t)
{
	const struct nr_gnb *g = t->g;
	uint8_t code[512];
	add_crc(t->dci, t->dci_bits, 24, t->rnti);
	nr_polar_encode(t->dci, t->dci_bits + 24, code);
	srsran_sequence_state_t scr, q;
	srsran_sequence_state_init(&scr, (uint32_t)g->pci);
	nr_pilot_sequence(&q, g->pci, t->slot, 0, t->own ? 3 * g->own0 : 0);
	int e = 0;
	tones(row(t, 0, 12 * (t->own ? g->own0 : g->block0), NR_TONES), 0, NR_TONES, 1, code, &e, &q, &scr);
}

static int riv(int prb, int prbs, int n) { return prbs - 1 <= n / 2 ? n * (prbs - 1) + prb : n * (n - prbs + 1) + n - 1 - prb; }
static int riv_bits(int n) { return 32 - __builtin_clz((unsigned)(n * (n + 1) / 2 - 1)); }

int nr_gnb_block(struct nr_gnb_slot *t, enum nr_kind kind, uint16_t rnti, bool ndi, int k1, const uint8_t *pdu, int bytes)
{
	enum { most = 2024 };	/* bits the phone's soft buffer holds (NR_SOFT) */
	const struct nr_gnb *g = t->g;
	const int width = t->own ? g->prbs : NR_CORESET0_PRB, prb = t->own ? g->own0 : 0, base = t->own ? 0 : g->block0;	/* what the block field counts over, and from */
	uint8_t block[most / 8] = {0}, *p = t->dci;
	int mcs = -1, prbs, tbs = 0;
	do {	/* the lowest rate, then the fewest blocks */
		mcs++, prbs = 0;
		do tbs = nr_block_size(mcs, ++prbs, 3, 0); while (tbs < 8 * bytes && prbs < NR_CORESET0_PRB);
	} while (mcs < 9 && (tbs < 8 * bytes || tbs > most));
	if (tbs < 8 * bytes || tbs > most) return -1;
	memcpy(block, pdu, (size_t)bytes);
	if (kind == NR_TC && bytes < tbs / 8) block[bytes] = 0x3f;	/* MAC padding */

	if (kind == NR_TC) put(&p, 1, 1);
	if (kind == NR_PG) put(&p, 1, 2), put(&p, 0, 8);	/* only a message, no short one */
	put(&p, (unsigned)riv(prb, prbs, width), riv_bits(width));
	put(&p, kind == NR_SI ? 13 : 1, 4);		/* symbols 2 to 5: in the default table for SIB1 (38.214 5.1.2.1.1-2), in SIB1's own */
	put(&p, 0, 1);
	put(&p, (unsigned)mcs, 5);
	if (kind != NR_TC) put(&p, 0, kind == NR_PG ? 8 : 18);
	if (kind == NR_TC) put(&p, ndi, 1), put(&p, 0, 2 + 4 + 2), put(&p, 1, 2), put(&p, 0, 3), put(&p, (unsigned)k1 - 1, 3);
	t->dci_bits = (int)(p - t->dci), t->rnti = rnti;
	pdcch(t);

	/* The same coding, pilots and scrambling as a PUSCH without precoding. SIB1's pilots count from CORESET 0, all others from point A. */
	t->data = (struct nr_pusch){.pci = g->pci, .slot = t->slot, .prb = prb + (kind == NR_SI ? 0 : base), .prbs = prbs, .symbol = 2, .symbols = 4, .first_pilot = 2, .mcs = mcs, .tbs = tbs, .rnti = rnti};
	t->first = 12 * (base + prb);
	t->bits = (uint8_t *)(t->mem + nr_gnb_ssb_tones);
	nr_pusch_encode(&t->data, block, t->bits);
	return 0;
}

void nr_gnb_again(struct nr_gnb_slot *t, int slot, int k1)
{
	uint8_t *p = t->dci + t->dci_bits - 3;
	put(&p, (unsigned)k1 - 1, 3);
	memset(t->s, 0, sizeof(t->s));
	t->slot = t->data.slot = slot, t->used = 0, t->staged = false;
	pdcch(t);
}

void nr_gnb_order(struct nr_gnb_slot *t, uint16_t rnti, bool ndi, int row)
{
	const struct nr_gnb_ordered *b = &nr_gnb_orders;
	uint8_t *p = t->dci;
	memset(t->dci, 0, sizeof(t->dci));
	put(&p, 0, 1), put(&p, (unsigned)riv(b->prb, b->prbs, nr_gnb_up_prbs), riv_bits(nr_gnb_up_prbs)), put(&p, (unsigned)row, 4), put(&p, 0, 1), put(&p, (unsigned)b->mcs, 5);
	put(&p, ndi, 1), put(&p, 0, 2 + 4), put(&p, 1, 2);
	t->dci_bits = 28 + riv_bits(t->own ? t->g->prbs : NR_CORESET0_PRB), t->rnti = rnti;	/* as long as DCI 1_0 (38.212 7.3.1.0) */
	pdcch(t);
}

/* Symbol l for the waveform builder, on either core. */
static struct lte_ul_symbol ready(void *user, int l, unsigned worker)
{
	static cplxf room[2][NR_TONES] __attribute__((aligned(16)));
	struct nr_gnb_slot *t = user;
	if (nr_pusch_symbol(&t->data, t->bits, l, (float *)room[worker])) {
		const int n = 12 * t->data.prbs;
		nr_settle(room[worker], n, l, 1000 * NR_GNB_DL_MHZ);
		return (struct lte_ul_symbol){room[worker], (unsigned)n, t->first - 6 * t->g->prbs};
	}
	if (t->s[l].count && !t->staged) nr_settle(t->mem + (t->s[l].bins - t->mem), (int)t->s[l].count, l, 1000 * NR_GNB_DL_MHZ);
	return t->s[l];
}

int nr_gnb_stage(struct nr_gnb_slot *t, float hz, size_t counts[3])
{
	int last = t->data.symbol + t->data.symbols - 1;
	for (int l = 0; l < 14; l++) if (t->s[l].count && l > last) last = l;
	/* 133 DAC steps rms with 48 blocks; the same power a tone in every slot */
	const int rc = nr_frame_stage(ready, t, 400.0f * 64.0f / (3.0f * 24.0f), hz - 7500.0f, counts);
	t->staged = true;
	/* Nothing after the last symbol; a bank holds at least ESP_SDR_SAMPLES_MIN words. */
	int end = ((last + 1) * 1096 + (last >= 7 ? 16 : 8)) * 125 / 48 + 16;
	for (int b = 0; b < 3; b++) {
		if (end < (int)counts[b]) counts[b] = end < (int)ESP_SDR_SAMPLES_MIN ? ESP_SDR_SAMPLES_MIN : (size_t)end;
		end = end - (int)counts[b] - 14 > 0 ? end - (int)counts[b] - 14 : 0;
	}
	return rc;
}
