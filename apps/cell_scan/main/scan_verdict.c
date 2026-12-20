/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The 2G-downgrade verdict (scan_verdict.h). Host-buildable: no ESP-IDF dependency. */
#include "scan_verdict.h"

enum scan_downgrade scan_downgrade_verdict(bool lte_prio_set, unsigned lte_prio,
					   bool legacy_prio_set, unsigned legacy_prio)
{
	if (!legacy_prio_set) return SCAN_DOWNGRADE_NONE;
	if (!lte_prio_set) return SCAN_DOWNGRADE_LEGACY_ONLY;
	return legacy_prio > lte_prio ? SCAN_DOWNGRADE_PREFERS_LEGACY : SCAN_DOWNGRADE_NONE;
}

const char *scan_downgrade_name(enum scan_downgrade v)
{
	switch (v) {
	case SCAN_DOWNGRADE_LEGACY_ONLY: return "legacy only";
	case SCAN_DOWNGRADE_PREFERS_LEGACY: return "prefers legacy";
	default: return "none";
	}
}

bool scan_sib1_incomplete(unsigned n_sched)
{
	return n_sched < 2;
}

unsigned scan_sib1_anomalies(unsigned n_sched, unsigned nplmn, bool barred)
{
	unsigned a = 0;
	if (nplmn > 1) a |= SCAN_SIB1_ANOM_MULTI_PLMN;
	if (barred && n_sched > 0) a |= SCAN_SIB1_ANOM_BARRED_SI;
	return a;
}

unsigned scan_si_schedule_anomalies(unsigned n_sched, unsigned window_ms, const unsigned *period_frames)
{
	if (!window_ms || !period_frames) return SCAN_SI_ANOM_NONE;
	unsigned flags = SCAN_SI_ANOM_NONE;
	for (unsigned i = 0; i < n_sched; i++) {
		const unsigned t = period_frames[i] * 10U; /* radio frames -> subframes */
		if (!t) continue; /* entry without a period: nothing to compare */
		const unsigned x = i * window_ms; /* this message's window starts at x (subframes) */
		if (x + window_ms > t) flags |= SCAN_SI_ANOM_WINDOW_OVERFLOW;
	}
	return flags;
}

uint64_t scan_si_unseen(uint64_t announced_mask, uint64_t seen_mask)
{
	/* Only the SIB numbers the scanner decodes: SIB3, SIB5, SIB6, SIB7 (bits 3, 5, 6, 7). */
	static const uint64_t ours = (1ULL << 3) | (1ULL << 5) | (1ULL << 6) | (1ULL << 7);
	return announced_mask & ours & ~seen_mask;
}

unsigned scan_priority_hints(bool lte_prio_set, unsigned lte_prio,
			     bool legacy_prio_set, unsigned legacy_prio)
{
	unsigned h = SCAN_PRIO_HINT_NONE;
	if (legacy_prio_set && legacy_prio == 0) h |= SCAN_PRIO_HINT_LEGACY_ZERO;
	if (lte_prio_set && lte_prio == 0 && legacy_prio_set && legacy_prio > 0) h |= SCAN_PRIO_HINT_LTE_ZERO;
	return h;
}
