/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* nr_dci.h */
#include "nr_dci.h"

#include <string.h>

static int log2_up(int n) { return n > 1 ? 32 - __builtin_clz((unsigned)n - 1U) : 0; }

/* Steps over n bits; b NULL: only counts them. */
struct walk { const uint8_t *b; int at; };
static int take(struct walk *w, int n)
{
	int v = 0;
	for (int i = 0; w->b && i < n; i++) v = v << 1 | w->b[w->at + i];
	w->at += n;
	return v;
}

/* Antenna ports: bits by the pilots' type and length; both mapping types: the larger. */
static int port_bits(const struct nr_dmrs *a, const struct nr_dmrs *b, int least)
{
	const int x = a->type2 + a->two, y = b->type2 + b->two;
	return least + (x > y ? x : y);
}

static int blocks(int field, int n, struct nr_order *o)
{
	o->prbs = field / n + 1, o->prb = field % n;
	if (o->prb + o->prbs > n) o->prbs = n - field / n + 1, o->prb = n - 1 - field % n;
	return field < n * (n + 1) / 2 ? 0 : -1;
}

static int down(const struct nr_ded *d, const struct nr_sib1 *s, struct walk *w, struct nr_order *o)
{
	const int n = s->down.prbs, rows = d->pdsch.times ? d->pdsch.times : s->npdsch ? s->npdsch : 16;
	if (d->bwps_down || d->pdsch.allocation != 1 || d->pdsch.words > 1 || n < 1) return -1;
	const int riv = take(w, log2_up(n * (n + 1) / 2));
	o->row = take(w, log2_up(rows));
	if (d->pdsch.interleaver && take(w, 1)) return -1;	/* interleaved blocks are not read */
	if (d->pdsch.bundle_dynamic) (void)take(w, 1);
	const int holes = take(w, d->pdsch.rate_groups) | take(w, log2_up(1 + __builtin_popcount(d->pdsch.zp_sets)));	/* tones left out: not read */
	o->mcs = take(w, 5), o->ndi = take(w, 1), o->rv = take(w, 2), o->harq = take(w, 4);
	if (d->codebook_dynamic) o->dai = take(w, 2);
	o->tpc = take(w, 2), o->pucch = take(w, 3);
	const int k = take(w, log2_up(d->k1s));
	o->k1 = d->k1s ? d->k1[k < d->k1s ? k : 0] : -1;
	o->ports = take(w, port_bits(&d->pdsch.a, &d->pdsch.b, 4));
	bool tci = false;	/* by the region the order came in; this phone has one */
	for (int i = 0; i < d->coresets; i++) tci |= d->coreset[i].tci;
	if (tci) (void)take(w, 3);
	o->srs = take(w, 2);
	(void)take(w, d->pdsch.cbg + d->pdsch.cbg_flush);
	o->seed = take(w, 1);
	return holes ? -1 : blocks(riv, n, o);
}

static int up(const struct nr_ded *d, const struct nr_sib1 *s, struct walk *w, struct nr_order *o)
{
	const int n = s->up.prbs, rows = d->pusch.times ? d->pusch.times : s->npusch ? s->npusch : 16;
	const bool dft = d->pusch.dft < 0 ? s->transform_precoding : d->pusch.dft, codebook = d->pusch.tx == 0;
	if (d->bwps_up || d->pusch.allocation != 1 || d->pusch.tx > 0 || d->pusch.rank > 1 || (codebook && d->pusch.srs_ports > 1) || n < 1) return -1;
	const int riv = take(w, log2_up(n * (n + 1) / 2));
	o->row = take(w, log2_up(rows));
	const bool hop = d->pusch.hopping && take(w, 1);
	o->mcs = take(w, 5), o->ndi = take(w, 1), o->rv = take(w, 2), o->harq = take(w, 4);
	o->dai = take(w, d->codebook_dynamic ? 2 : 1);
	if (d->codebook_dynamic && d->pdsch.cbg) (void)take(w, 2);
	o->tpc = take(w, 2);
	if (codebook) (void)take(w, log2_up(d->pusch.srs));
	o->ports = take(w, dft ? 2 + 2 * (d->pusch.a.two || d->pusch.b.two) : port_bits(&d->pusch.a, &d->pusch.b, 3));
	o->srs = take(w, 2), o->csi = take(w, d->csi_request);
	(void)take(w, d->pusch.cbg);
	if (d->pusch.beta_dynamic) (void)take(w, 2);
	if (!dft) o->seed = take(w, 1);
	o->data = take(w, 1);
	return hop ? -1 : blocks(riv, n, o);
}

int nr_dci_bits(const struct nr_ded *d, const struct nr_sib1 *s, bool uplink)
{
	struct walk w = {NULL, 1};
	struct nr_order o;
	return (uplink ? up : down)(d, s, &w, &o) ? -1 : w.at;
}

int nr_dci_read(const struct nr_ded *d, const struct nr_sib1 *s, const uint8_t *bits, struct nr_order *o)
{
	struct walk w = {bits, 0};
	memset(o, 0, sizeof(*o));
	o->uplink = !take(&w, 1);
	return (o->uplink ? up : down)(d, s, &w, o);
}

int nr_dci_places(const struct nr_space *w, uint16_t rnti, int slot, int cces, int all, int out[8])
{
	static const uint32_t a[3] = {39827, 39829, 39839};
	const int level = log2_up(cces), m = w->candidates[level], places = all / cces;
	uint32_t y = w->own ? rnti : 0;
	int n = 0;
	for (int i = 0; w->own && i <= slot; i++) y = (uint32_t)((uint64_t)a[w->coreset % 3] * y % 65537U);
	for (int i = 0; places && i < m; i++) {
		const int at = cces * (int)((y + (uint32_t)(i * all / (cces * m))) % (uint32_t)places);
		bool there = false;
		for (int k = 0; k < n; k++) there |= out[k] == at;
		if (!there) out[n++] = at;
	}
	return n;
}
