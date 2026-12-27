/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* 38.213 section 13 (tables 13-1 and 13-11) and 8.1, 38.211 5.3.2, 38.321 5.1.3 (nr_camp.h). */
#include "nr_camp.h"

int nr_camp_ssb(struct nr_camp *c)
{
	static const uint8_t first_slot[8] = {0, 0, 2, 2, 5, 5, 7, 7};
	if (c->kssb > 23 || (c->coreset0 != 6 && c->coreset0 != 7) || c->ss0 > 7) return -1;
	const int below = c->coreset0 == 6 ? 12 : 16;	/* blocks of CORESET 0 below the SSB's lowest */
	const int lowest = -120 - c->kssb - 12 * below;	/* its lowest tone from the SSB's centre */
	/* Whole MHz (the radio's quick changes) a whole number of tones from the SSB: one of any three. */
	int mhz = (c->ssb_khz + 15 * (lowest + NR_TONES / 2) + 500) / 1000;
	for (int k = 1; (c->ssb_khz - 1000 * mhz) % 15; k = k > 0 ? -2 : 3) mhz += k;
	c->sib1_slot = first_slot[c->ss0] + (c->ss0 % 2 ? c->ssb / 2 : c->ssb);	/* each SSB has its own; odd: two in a slot */
	c->rx = (struct nr_dl_slot){.pci = c->pci, .first_pilot = c->first_pilot, .lo_khz = 1000 * mhz, .tone0 = (c->ssb_khz - 1000 * mhz) / 15 + lowest};
	return 0;
}

int nr_camp_sib1(struct nr_camp *c, const uint8_t *data, int bytes)
{
	struct nr_sib1 *s = &c->sib;
	if (nr_sib1_parse(data, (size_t)bytes, s) || !s->ra_coreset0 || !s->up.prbs || !s->ra_window_slots || s->up.scs || s->prach_index > 27) return -1;	/* no uplink or no access in it: not for a phone */
	c->rx.block0 = s->point_a - (c->coreset0 == 6 ? 12 : 16);
	/* A connected phone's blocks count from the bandwidth part's start: within reach in steps of whole MHz and tones; CORESET 0 may touch the edge. */
	while (s->down.prbs > NR_CORESET0_PRB && c->rx.tone0 + 12 * (s->carrier + s->down.prb - c->rx.block0) < -NR_REACH && c->rx.tone0 + NR_TONES + 200 <= 512)
		c->rx.lo_khz -= 3000, c->rx.tone0 += 200;
	c->rx.up_prbs = s->up.prbs;
	c->rx.times = s->pdsch, c->rx.ntimes = s->npdsch;
	c->up_khz = (int32_t)s->up_arfcn * 5 + 180 * (s->up_carrier + s->up.prb);
	c->up_lo_mhz = (c->up_khz + 90 * s->up.prbs + 500) / 1000;
	return 0;
}

static bool place(const struct nr_ded *d, int id, struct nr_place *to)
{
	for (int i = 0; i < d->pucchs; i++) {
		const struct nr_pucch *p = &d->pucch[i];
		if (p->id != id) continue;
		*to = (struct nr_place){p->prb, p->hop ? p->prb2 : p->prb, p->shift, p->start, p->symbols};
		return p->format == 1 && !p->occ;
	}
	return false;
}

int nr_camp_own(const struct nr_ded *d, struct nr_own *o)
{
	*o = (struct nr_own){.region = -1};
	if (!d->there) return 0;
	int region = -1;
	for (int i = 0; i < d->spaces; i++)
		for (int k = 0; k < d->coresets; k++) {
			const struct nr_space *w = &d->space[i];
			const struct nr_coreset *r = &d->coreset[k];
			const int first = r->groups ? __builtin_ctzll(r->groups) : 0;
			if (w->own && !w->formats11 && w->every == 1 && w->symbols == 0x2000 && w->candidates[3] && r->id == w->coreset && r->symbols == 1 && r->groups >> first == 0xff && r->dmrs_id < 0)
				region = first;
		}
	bool good = d->set0 <= 8;
	for (int i = 0; good && i < d->set0; i++) good = place(d, d->set[i], &o->place[i]);
	if (!good) return -1;
	o->region = region, o->places = d->set0;
	if (d->sr.every && place(d, d->sr.resource, &o->place[o->places])) o->every = d->sr.every, o->offset = d->sr.offset, o->tries = d->sr.tries;
	return 0;
}

void nr_camp_region(struct nr_camp *c, int first)
{
	const int start = c->sib.carrier + c->sib.down.prb;
	const int from = first < 0 ? c->sib.point_a - (c->coreset0 == 6 ? 12 : 16) : 6 * ((start + 5) / 6 + first);	/* 38.213 10.1 */
	c->rx.tone0 += 12 * (from - c->rx.block0);
	c->rx.sch = NULL, c->rx.block0 = from, c->rx.down_prb = start, c->rx.down_prbs = first < 0 ? 0 : c->sib.down.prbs;
}

bool nr_camp_prach_here(const struct nr_camp *c, int sfn, int slot)
{
	static const uint8_t once[4] = {1, 4, 7, 9};
	static const uint16_t often[9] = {1 << 1 | 1 << 6, 1 << 2 | 1 << 7, 1 << 3 | 1 << 8, 1 << 1 | 1 << 4 | 1 << 7, 1 << 2 | 1 << 5 | 1 << 8,
					  1 << 3 | 1 << 6 | 1 << 9, 0x155, 0x2aa, 0x3ff};
	const int i = c->sib.prach_index;
	if (i < 16) return sfn % (16 >> i / 4) == 1 && slot == once[i % 4];
	return i < 19 ? slot == once[i % 4] : often[i - 19] >> slot & 1;
}

uint16_t nr_camp_ra_rnti(int slot) { return (uint16_t)(1 + 14 * slot); }

float nr_camp_prach_hz(const struct nr_camp *c)
{
	/* prach_gen() puts fine tone 0 at LTE's place in block 7 of 50, 3223.75 kHz below the LO; NR's is 7 fine tones up in its block. */
	return 1000.0f * (float)(c->up_khz + 180 * c->sib.prach_start + 3232 - 1000 * c->up_lo_mhz) + 500.0f;
}
