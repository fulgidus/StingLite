/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* nr_look.h */
#include "nr_look.h"

#include <math.h>
#include <string.h>

int nr_look_set(struct nr_look *k, const struct nr_ded *d, const struct nr_sib1 *s)
{
	*k = (struct nr_look){.ded = d, .sib = s, .start = s->carrier + s->down.prb};
	for (int i = 0; i < d->spaces && !k->space; i++)
		for (int j = 0; j < d->coresets; j++) {
			const struct nr_space *w = &d->space[i];
			const struct nr_coreset *c = &d->coreset[j];
			const int first = c->groups ? __builtin_ctzll(c->groups) : 0, n = __builtin_popcountll(c->groups);
			if (!w->own || !w->formats11 || w->every != 1 || w->symbols != 0x2000 || c->id != w->coreset || c->symbols != 1 || c->interleaver) continue;
			if (!n || n > NR_WIDE_CCES || c->groups >> first != (1ULL << n) - 1) continue;
			k->space = w;
			k->wide.cces = n, k->wide.block0 = 6 * ((k->start + 5) / 6 + first), k->wide.id = c->dmrs_id;
		}
	const int down = nr_dci_bits(d, s, false), up = nr_dci_bits(d, s, true);
	if (!k->space || down < 0 || up < 0 || down > NR_WIDE_BITS || up > NR_WIDE_BITS) return -1;
	k->wide.sizes[0] = down, k->wide.sizes[1] = up == down ? 0 : up;
	k->sch = (struct nr_sch){.more = d->pdsch.a.pos, .pilots = {d->pdsch.a.id[0], d->pdsch.a.id[1]}, .data = d->pdsch.id};
	/* Up: pilots and scrambling by the cell's number, one or two additional pilots, no transform precoding. */
	const struct nr_dmrs *u = &d->pusch.a, *v = &d->pusch.b;
	if (u->id[0] >= 0 || v->id[0] >= 0 || d->pusch.id >= 0 || u->pos % 3 == 0 || v->pos % 3 == 0 || (d->pusch.dft < 0 ? s->transform_precoding : d->pusch.dft)) return -1;
	return d->pdsch.a.pos > 2 || d->pdsch.a.type2 || d->pdsch.a.two ? -1 : 0;
}

bool nr_look(struct nr_run *r)
{
	enum { room_bytes = 4 * NR_ROOM, tones_bytes = 4 * NR_WIDE_TONES, narrow = 48 };
	struct nr_look *k = r->user;
	struct nr_dl_slot *s = r->s;
	int16_t *room = (int16_t *)r->mem, *tones = (int16_t *)(r->mem + room_bytes);
	uint32_t *words = (uint32_t *)(r->mem + room_bytes + tones_bytes);	/* a copy: their bank closes soon */
	const int start = 2 * (s->start & ~1), count = nr_wide_words(start);
	struct nr_heard f;
	float late = 0;
	if (room_bytes + tones_bytes + 4 * count > NR_DL_MEM) return false;
	memcpy(words, r->words[0], 4 * (size_t)count);
	k->wide.tone0 = s->tone0 + 12 * (k->wide.block0 - s->block0);
	k->wide.dc_i = s->dc_i, k->wide.dc_q = s->dc_q, k->wide.lo_khz = s->lo_khz, k->wide.cfo_hz = s->cfo_hz;
	nr_wide_tones(&k->wide, words, start, room, tones);
	s->dc_i = k->wide.dc_i, s->dc_q = k->wide.dc_q;
	/* The likely sizes first. */
	static const uint8_t levels[4] = {8, 4, 16, 2};
	struct nr_try tries[33];
	int n = 0;
	for (int i = 0; i < 4; i++) {
		int at[8];
		const int m = nr_dci_places(k->space, r->rnti, s->slot, levels[i], k->wide.cces, at);
		for (int j = 0; j < m; j++) tries[n++] = (struct nr_try){(uint8_t)at[j], levels[i]};
	}
	tries[n].cces = 0;
	if (!nr_wide_find(&k->wide, tones, s->pci, s->slot, r->rnti, tries, (uint8_t *)words, &f, &late)) return false;
	r->late = late;
	if (fabsf(late) > 3 && fabsf(late) <= NR_LATE) s->start += (int)lroundf(late);
	struct nr_order *o = &k->order;
	if (nr_dci_read(k->ded, k->sib, f.bits, o)) return false;
	const struct nr_ded *d = k->ded;
	const struct nr_time *t = o->uplink ? d->pusch.times ? d->pusch.time : k->sib->pusch : d->pdsch.times ? d->pdsch.time : k->sib->pdsch;
	const int rows = o->uplink ? d->pusch.times ? d->pusch.times : k->sib->npusch : d->pdsch.times ? d->pdsch.times : k->sib->npdsch;
	r->d = (struct nr_dci){.uplink = o->uplink, .ndi = o->ndi, .row = o->row, .cce = f.cce, .cces = f.cces, .prb = o->prb, .prbs = o->prbs, .mcs = o->mcs, .rv = o->rv, .harq = o->harq, .tpc = o->tpc,
			       .pucch = o->pucch, .k1 = o->k1, .seed = o->seed};
	if (o->row >= rows) return true;	/* tbs 0 */
	k->time = t += o->row;
	r->d.symbol = t->symbol, r->d.symbols = t->symbols, r->d.k0k2 = t->k;
	/* Rows 0 and 3 of the ports' table: one layer on port 0, with or without data between the pilots (7.3.1.2.2-1). */
	if (o->uplink || t->type_b || (t->k && t->k != 0xff) || (o->ports != 0 && o->ports != 3) || o->prbs > narrow) return true;
	r->d.dense = o->ports == 0;
	/* 48 blocks around its own, as near to the LO as they go. */
	const int first = k->start + o->prb, spare = narrow - o->prbs, lo = (k->wide.block0 * 12 - k->wide.tone0) / 12 - narrow / 2;	/* where they would lie around the LO */
	int from = lo < first - spare ? first - spare : lo > first ? first : lo;
	s->block0 = from, s->tone0 = k->wide.tone0 + 12 * (from - k->wide.block0);
	r->d.prb = first - from;
	if (s->tone0 + 12 * r->d.prb < -NR_REACH || s->tone0 + 12 * (r->d.prb + o->prbs) > NR_REACH) return true;	/* outside what 16 MS/s hold */
	int tones_each = 0;
	for (int l = t->symbol; l < t->symbol + t->symbols; l++) tones_each += !nr_is_pilot_of(k->sch.more, s->first_pilot, t->symbol, t->symbols, l) ? 12 : r->d.dense ? 6 : 0;
	r->d.tbs = nr_block_bits(o->mcs, o->prbs, tones_each, 0);
	return true;
}
