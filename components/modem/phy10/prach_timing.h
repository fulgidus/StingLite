/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* PRACH timing for preamble format 0, configurations 0-15 (FDD), from the subframe the preamble goes out in.
 * Plain C: also checked on a PC. Configuration 3 (subframe 1) gives RAR subframes 5 and 6, RA-RNTI 2 and the Msg3
 * DMRS slot 14. */
#ifndef PRACH_TIMING_H
#define PRACH_TIMING_H

#include <stdbool.h>

/* The first of a try's two RAR captures, in subframes after the preamble's: the radio holds two subframes, the
 * response window (36.321 5.1.4) is 3 to 2 + window. known: where the last RAR came (0 none yet), misses: tries
 * since. The known place, else 4 and 5, where most eNodeBs answer, by turns with the next pair of the rest that is
 * not all MBSFN (bit n of mbsfn: subframe n). */
static inline unsigned prach_rar_first(unsigned prach_subframe, unsigned window, unsigned mbsfn, unsigned known, unsigned misses)
{
	if (known && misses < 4U) return known > 5U ? known - 1U : 4U;
	if (misses % 2U == 0 || window < 4U) return 4U;
	const unsigned pairs = (window - 2U) / 2U;
	unsigned turn = misses / 2U, first;
	do {
		first = 6U + 2U * (turn % pairs);
	} while ((mbsfn >> (prach_subframe + first) % 10U & mbsfn >> (prach_subframe + first + 1U) % 10U & 1U) &&
		 ++turn < misses / 2U + pairs);
	return first;
}

/* RA-RNTI = 1 + t_id + 10 f_id (36.321 5.1.4): t_id the subframe, f_id 0 in FDD. */
static inline unsigned prach_ra_rnti(unsigned prach_subframe)
{
	return 1U + prach_subframe;
}

/* The slot of Msg3's HARQ retry `retry` (8 subframes apart) when the RAR comes `rar` subframes after the preamble
 * with no delay (Msg3 6 subframes after it): the slot whose DMRS is made ahead. */
static inline unsigned prach_msg3_slot(unsigned prach_subframe, unsigned rar, unsigned retry)
{
	return 2U * ((prach_subframe + rar + 6U + 8U * retry) % 10U);
}

#endif
