/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* SIB1's cell fields (36.331 SystemInformationBlockType1, UPER): every PLMN, TAC, cell identity, barred, band. */
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "scan.h"

static unsigned bits(const uint8_t *b, int size, int *pos, int count, bool *bad)
{
	unsigned v = 0;
	for (; count > 0; count--, (*pos)++) {
		if (*pos >= 8 * size) {
			*bad = true;
			return 0;
		}
		v = (v << 1) | ((b[*pos / 8] >> (7 - *pos % 8)) & 1U);
	}
	return v;
}

static int digits(const uint8_t *b, int size, int *pos, int n, bool *bad)
{
	int v = 0;
	for (int i = 0; i < n; i++) v = 10 * v + (int)bits(b, size, pos, 4, bad);
	return v;
}

/* X.691 11.4 "normally small non-negative whole number": 1 bit 0 then 6 bits (0..63), or 1 then a
 * length determinant (8 bits, no fragmentation) and that many octets. Used for an extension addition
 * of an extensible ENUMERATED (a SIB-Type outside the R8 root list: sibType12 and newer, e.g. SIB19).
 * 0 when the bits run out or the length is not plausible (a hostile cell cannot make us read far). */
static unsigned norm_small(const uint8_t *b, int size, int *pos, bool *bad)
{
	if (!bits(b, size, pos, 1, bad)) return bits(b, size, pos, 6, bad);
	const unsigned len = bits(b, size, pos, 8, bad);
	if (len & 0x80) { *bad = true; return 0; } /* fragmented: not a value we can skip */
	if (len > (unsigned)(size * 8 - *pos) / 8) { *bad = true; return 0; }
	unsigned v = 0;
	for (unsigned i = 0; i < len; i++) v = (v << 8) | bits(b, size, pos, 8, bad);
	return v;
}

int sib1_cell(const uint8_t *b, int size, struct sib1_info *out, struct sib1_sched *sched)
{
	struct sib1_sched unused;
	if (!sched) sched = &unused;
	int pos = 0;
	bool bad = false;
	*out = (struct sib1_info){.tdd_sa = -1, .tdd_ssp = -1};
	*sched = (struct sib1_sched){0};
	if (bits(b, size, &pos, 2, &bad) != 1) return -1; /* BCCH-DL-SCH: c1, systemInformationBlockType1 */
	const unsigned optional = bits(b, size, &pos, 3, &bad); /* p-Max, tdd-Config, nonCriticalExtension */
	const bool csg = bits(b, size, &pos, 1, &bad);
	out->nplmn = (int)bits(b, size, &pos, 3, &bad) + 1;
	if (out->nplmn > 6) return -1; /* PLMN-IdentityList: 1..6 */
	for (int i = 0, mcc = -1; i < out->nplmn; i++) {
		if (bits(b, size, &pos, 1, &bad)) mcc = digits(b, size, &pos, 3, &bad); /* absent: the previous one */
		const int n = (int)bits(b, size, &pos, 1, &bad) + 2;
		out->plmn[i].mcc = mcc;
		out->plmn[i].mnc = digits(b, size, &pos, n, &bad);
		out->plmn[i].mnc_digits = n;
		(void)bits(b, size, &pos, 1, &bad); /* cellReservedForOperatorUse */
	}
	out->tac = bits(b, size, &pos, 16, &bad);
	out->cell_id = bits(b, size, &pos, 28, &bad);
	out->barred = bits(b, size, &pos, 1, &bad) == 0;
	(void)bits(b, size, &pos, 2, &bad); /* intraFreqReselection, csg-Indication */
	if (csg) (void)bits(b, size, &pos, 27, &bad);
	const bool level_offset = bits(b, size, &pos, 1, &bad);
	(void)bits(b, size, &pos, 6, &bad); /* q-RxLevMin */
	if (level_offset) (void)bits(b, size, &pos, 3, &bad);
	if (optional & 4) (void)bits(b, size, &pos, 6, &bad); /* p-Max */
	out->band = (int)bits(b, size, &pos, 6, &bad) + 1; /* 64: a band above 64, in an extension (not read) */
	out->tdd = (optional & 2) != 0;
	/* schedulingInfoList: 1..32 SI messages; each announces up to 32 SIBs by their sib-Type value (4-bit, or
	 * 6-bit with the extension flag). One bit per announced sib-Type into sib_schedule_mask. */
	const int n_sched = (int)bits(b, size, &pos, 5, &bad) + 1;
	sched->n_sched = (unsigned)n_sched;
	for (int k = 0; k < n_sched && !bad; k++) {
		const unsigned period = bits(b, size, &pos, 3, &bad); /* si-Periodicity */
		if (k == 0 && period <= 6) sched->si_period_frames = 8U << period;
		if (k < 32 && period <= 6) sched->sched_period_frames[k] = 8U << period;
		const int n_sibs = (int)bits(b, size, &pos, 5, &bad);
		for (int j = 0; j < n_sibs && !bad; j++) {
			const bool ext = bits(b, size, &pos, 1, &bad) != 0;
			/* SIB-Type ENUMERATED (extensible): the R8 root is sibType3=0 .. sibType11=8,
			 * spare7..spare1. An extension addition (sibType12 and newer, e.g. SIB19) is a
			 * normally small whole number, not 6 bits (X.691 11.4); it is skipped. */
			int type = -1;
			if (!ext) type = (int)bits(b, size, &pos, 4, &bad);
			else (void)norm_small(b, size, &pos, &bad);
			/* SIB-Type ENUMERATED: sibType3=0 .. sibType11=8, so the SIB number is type + 3. */
			if (type >= 0 && type <= 8) {
				sched->sib_schedule_mask |= (uint64_t)1 << (type + 3);
				if (k < 32) sched->sched_mask[k] |= (uint64_t)1 << (type + 3);
			} else if (type == 13 && k < 32) { /* SIB16, the time: in its message's mask only */
				sched->sched_mask[k] |= (uint64_t)1 << 16;
			}
		}
	}
	if (out->tdd) { /* TDD-Config: subframeAssignment (3 bits) + specialSubframePatterns (4 bits) */
		out->tdd_sa = (int)bits(b, size, &pos, 3, &bad);
		out->tdd_ssp = (int)bits(b, size, &pos, 4, &bad);
		if (out->tdd_sa > 6 || out->tdd_ssp > 8) bad = true;
	}
	static const unsigned windows_ms[] = {1, 2, 5, 10, 15, 20, 40};
	const unsigned win = bits(b, size, &pos, 3, &bad);
	if (win < sizeof(windows_ms) / sizeof(windows_ms[0])) sched->si_window_ms = windows_ms[win];
	return bad ? -1 : 0;
}
