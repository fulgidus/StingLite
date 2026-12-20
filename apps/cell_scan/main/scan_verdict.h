/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* 2G-downgrade verdict from the broadcast SIB priorities (36.331 cellReselectionPriority).
 *
 * A cell that tells the UE to prefer a legacy (3G/2G) neighbour over LTE is the condition an IMSI catcher
 * relies on. This file only reads the two priorities the SIB decoders produced and states the verdict; it
 * has no radio code so it can be tested on the PC with the same golden inputs as the parsers. */
#ifndef SCAN_VERDICT_H_
#define SCAN_VERDICT_H_

#include <stdbool.h>

enum scan_downgrade {
	SCAN_DOWNGRADE_NONE = 0,	/* nothing to say: no priority, or legacy does not beat LTE */
	SCAN_DOWNGRADE_LEGACY_ONLY,	/* legacy neighbours advertised, no LTE priority */
	SCAN_DOWNGRADE_PREFERS_LEGACY,	/* legacy priority beats the best LTE priority: the 2G-downgrade indicator */
};

/* Verdict for one cell from the decoded priorities. set flags say whether each priority was decoded at all
 * (priority 0 is a valid cellReselectionPriority and says "not preferred"). */
enum scan_downgrade scan_downgrade_verdict(bool lte_prio_set, unsigned lte_prio,
					   bool legacy_prio_set, unsigned legacy_prio);

/* Short machine-readable tag for JSON and logs ("none", "legacy only", "prefers legacy"). */
const char *scan_downgrade_name(enum scan_downgrade v);

/* SIB1-level heuristic (Rayhunter's incomplete_sib): a SIB1 whose schedulingInfoList has fewer than two
 * entries is flagged as "incomplete" (a real eNB normally announces several SI messages; a rogue one
 * often only announces SIB1 or one message). This is an informational hint, not a standard violation:
 * 36.331 allows 1..32 entries. Host-buildable, pure function of the decoded SIB1. */
bool scan_sib1_incomplete(unsigned n_sched);

/* SIB1 anomaly flags, informational like incomplete_sib: each is a hint that the cell's SIB1 is odd.
 *   MULTI_PLMN: more than one PLMN in the PLMN-IdentityList (a normal cell broadcasts its operator; a
 *               multi-PLMN list is how a cell advertises several networks at once)
 *   BARRED_SI:  cellBarred=barred while the SIB1 still schedules SI (a barred cell should not serve UEs)
 * An empty mask means no anomaly. Host-buildable. */
enum scan_sib1_anomaly {
	SCAN_SIB1_ANOM_MULTI_PLMN = 1U << 0,
	SCAN_SIB1_ANOM_BARRED_SI = 1U << 1,
};
unsigned scan_sib1_anomalies(unsigned n_sched, unsigned nplmn, bool barred);

#endif
