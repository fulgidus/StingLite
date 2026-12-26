/* SPDX-License-Identifier: AGPL-3.0-or-later */
#ifndef SCAN_CANDIDATES_H_
#define SCAN_CANDIDATES_H_

#include "scan.h"

/* Precise CRS timing alone can survive a failed MIB attempt. Keep a decoded
 * cell even with coarse timing, but only use a precise one for the crystal. */
static inline bool scan_mib_result(struct cell *c, int rc, bool precise)
{
	if (rc != 1 || c->nprb <= 0) c->nprb = 0;
	c->xtal_ok = c->nprb > 0 && precise;
	return c->nprb > 0;
}

/* One PSS round spans several bursts. Weak hits still need a MIB, so don't
 * let them fill every slot before a later burst gives a definite hit. */
static inline int scan_keep(struct cell *found, int n, int max, const struct cell *c)
{
	int i = 0;
	while (i < n && found[i].pci != c->pci) i++;
	if (i < n) {
		if (found[i].sss >= c->sss) return n;
	} else if (n == max) {
		if (c->weak) return n;
		for (int j = 0; j < n; j++)
			if (found[j].weak && (i == n || found[j].sss < found[i].sss)) i = j;
		if (i == n) return n;
	}
	found[i] = *c;
	return i == n ? n + 1 : n;
}

/* The same frequency and PCI read again: true when it says it is another cell than before (a new identity). */
static inline bool scan_other_cell(const struct cell *was, const struct cell *now)
{
	return was->sib1 && now->sib1 &&
	       (was->si.cell_id != now->si.cell_id || was->si.tac != now->si.tac || was->si.nplmn != now->si.nplmn ||
		(was->si.nplmn > 0 && (was->si.plmn[0].mcc != now->si.plmn[0].mcc || was->si.plmn[0].mnc != now->si.plmn[0].mnc)));
}

/* A cell read again into its entry. A weak cell gives a part of its messages each time: what this reading lacks stays
 * from the earlier ones. Another cell in its place starts from nothing, and is new again for the sounds. */
static inline void scan_merge(struct cell *was, const struct cell *now)
{
	const struct cell old = *was;

	*was = *now;
	if (scan_other_cell(&old, now)) {
		was->told = 0;
		return;
	}
	was->told = old.told;
	if (old.sib1 && !now->sib1) {
		was->sib1 = true;
		was->si = old.si;
		was->sib_schedule_mask = old.sib_schedule_mask;
		was->sib16 = old.sib16;
		was->n_sched = old.n_sched;
		was->si_overflow = old.si_overflow;
		was->sib1_no_mem = old.sib1_no_mem;
		was->sib1_tries = old.sib1_tries;
		was->sib1_rc = old.sib1_rc;
	}
	if (old.nprb && !now->nprb) {
		was->nprb = old.nprb;
		was->ports = old.ports;
		was->ppb = old.ppb;
		was->xtal_ok = old.xtal_ok;
	}
	was->sib_seen_mask |= old.sib_seen_mask;
	if (!now->lte_prio_set) was->lte_prio = old.lte_prio, was->lte_prio_set = old.lte_prio_set;
	if (!now->legacy_prio_set) was->legacy_prio = old.legacy_prio, was->legacy_prio_set = old.legacy_prio_set;
	if (now->prach_index < 0) was->prach_index = old.prach_index;
	was->null_cipher |= old.null_cipher;
	if (!now->redirect_rat) was->redirect_rat = old.redirect_rat;
	if (old.imsi_verdict > now->imsi_verdict) was->imsi_verdict = old.imsi_verdict;
}
#endif
