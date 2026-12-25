/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Host check: cc -std=c11 -Icomponents/modem/lte20 scripts/test_lte20_grid.c && ./a.out */
#include <assert.h>
#include <stdio.h>

#include "lte20_grid.h"

int main(void)
{
	/* 75 PRB: the central 72 REs cover five PRBs and half of each boundary PRB. */
	assert(lte20_pdsch_re_mask(900, 33, true, false, 0) == 0xfffU);
	assert(lte20_pdsch_re_mask(900, 34, true, false, 0) == 0x03fU);
	assert(lte20_pdsch_re_mask(900, 35, true, false, 0) == 0);
	assert(lte20_pdsch_re_mask(900, 39, true, false, 0) == 0);
	assert(lte20_pdsch_re_mask(900, 40, true, false, 0) == 0xfc0U);
	assert(lte20_pdsch_re_mask(900, 41, true, false, 0) == 0xfffU);
	assert(lte20_pdsch_re_mask(900, 34, true, true, 1) == 0x02dU);
	assert(lte20_pdsch_re_mask(900, 40, true, true, 1) == 0xb40U);
	assert(lte20_pdsch_re_mask(900, 34, false, true, 1) == 0xb6dU);

	/* 100 PRB: no half PRBs at the edges. */
	assert(lte20_pdsch_re_mask(1200, 46, true, false, 0) == 0xfffU);
	assert(lte20_pdsch_re_mask(1200, 47, true, false, 0) == 0);
	assert(lte20_pdsch_re_mask(1200, 52, true, false, 0) == 0);
	assert(lte20_pdsch_re_mask(1200, 53, true, false, 0) == 0xfffU);
	puts("ok: PDSCH center-band resource elements");
	return 0;
}
