/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Orders of a connected phone on a control region wider than 48 blocks (a cell of 20 MHz): the slot's first symbol at 40 MS/s, then its block at
 * 16 MS/s wherever the order puts it. Plugs into nr_run (its look and user). */
#ifndef NR_LOOK_H_
#define NR_LOOK_H_
#include "nr_camp.h"
#include "nr_dci.h"
#include "nr_wide.h"

struct nr_look {
	struct nr_wide wide;		/* from nr_look_set(); then tone0, lo_khz, cfo_hz and dc with every slot, from the narrow set-up */
	const struct nr_ded *ded;
	const struct nr_sib1 *sib;
	const struct nr_space *space;
	struct nr_sch sch;
	int start;			/* the bandwidth part's first block, from point A */
	struct nr_order order;		/* the last one, and its row of the time list */
	const struct nr_time *time;
};
/* What the connected phone's settings ask for; 0, or -1: not something this phone can do. */
int nr_look_set(struct nr_look *k, const struct nr_ded *d, const struct nr_sib1 *s);
/* nr_run's look. s->start and the 40 MS/s words begin at the same moment. */
bool nr_look(struct nr_run *r);
#endif
