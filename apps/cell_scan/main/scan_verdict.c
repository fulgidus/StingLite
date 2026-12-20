/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The 2G-downgrade verdict, the SIB1/SI/priority hints and the cell identity checks (scan_verdict.h).
 * Host-buildable: no ESP-IDF dependency. */
#include <stddef.h>

#include "scan_verdict.h"

int scan_band_of_khz(int32_t khz)
{
	/* FDD downlink bands the S3 tunes (1840-2780 MHz): band, first and last MHz x 10. Order breaks the
	 * overlaps the way the scanner always did (the common band first: 2 before 25, 1 before 4/66). */
	static const struct { uint8_t band; uint16_t lo, hi; } bands[] = {
		{3, 18050, 18800}, {2, 19300, 19900}, {25, 19300, 19950}, {70, 19950, 20200}, {1, 21100, 21700},
		{4, 21100, 21550}, {66, 21100, 22000}, {23, 21800, 22000}, {30, 23500, 23600}, {7, 26200, 26900},
	};
	for (size_t i = 0; i < sizeof(bands) / sizeof(bands[0]); i++)
		if (khz >= bands[i].lo * 100 && khz <= bands[i].hi * 100) return bands[i].band;
	return 0;
}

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

unsigned scan_cell_identity_anomalies(int32_t khz, unsigned sib1_band, int pci)
{
	unsigned a = SCAN_ID_ANOM_NONE;
	const int band_of_freq = scan_band_of_khz(khz);
	if (band_of_freq && sib1_band && (unsigned)band_of_freq != sib1_band) a |= SCAN_ID_ANOM_BAND;
	if (pci < 0 || pci > 503) a |= SCAN_ID_ANOM_PCI;
	return a;
}

bool scan_cell_flagged(bool sib1_incomplete, unsigned sib1_anom, unsigned si_anom, bool si_unseen,
		       unsigned prio_hints, unsigned id_anom)
{
	return sib1_incomplete || sib1_anom || si_anom || si_unseen || prio_hints || id_anom;
}

static bool mib_vote_valid(const struct scan_mib_vote *v)
{
	return v->nprb > 0 && (v->ports == 1 || v->ports == 2 || v->ports == 4);
}

bool scan_mib_combine(const struct scan_mib_vote *v, int n, int min_agree, struct scan_mib_vote *out)
{
	if (min_agree <= 0) min_agree = 2;
	for (int i = 0; i < n; i++) {
		if (!mib_vote_valid(&v[i])) continue;
		int agree = 0, last = i;
		for (int j = i; j < n; j++) {
			if (mib_vote_valid(&v[j]) && v[j].nprb == v[i].nprb && v[j].ports == v[i].ports &&
			    v[j].phich_res == v[i].phich_res && v[j].phich_ext == v[i].phich_ext) {
				agree++;
				last = j;
			}
		}
		if (agree >= min_agree) {
			if (out) *out = v[last];
			return true;
		}
	}
	return false;
}
