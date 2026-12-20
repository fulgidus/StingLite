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
