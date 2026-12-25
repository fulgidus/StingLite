/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Host check of lte_regs_make() (components/common/lte_phy/cell_regs.c) against srsRAN's tables: 50 PRB PCI 1
 * (ref/ref_regs50.h) and 100 PRB PCI 2 (ref/ref_regs100.h), both two ports, Ng 1. Prints ok or the first differences:
 *   cc -I components/common/lte_phy -I components/common/lte_phy/include -I <dir with an empty sdkconfig.h>
 *      scripts/test_cell_regs.c components/common/lte_phy/cell_regs.c */
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#define cell_pdcch_regs ref10
#define cell_pdcch_nregs nref10
#include "ref/ref_regs50.h"
#undef cell_pdcch_regs
#undef cell_pdcch_nregs
#include "ref/ref_regs100.h"
#include <string.h>
#include "esp_sdr/dl_decode.h"

static int check(const char *name, const uint16_t *got, const uint16_t *nget, const uint16_t *const ref[3],
		 const uint16_t nref[3])
{
	int bad = 0;
	for (int c = 0; c < 3; c++) {
		if (nget[c] != nref[c]) printf("%s CFI %d: %u REGs, want %u\n", name, c + 1, nget[c], nref[c]), bad++;
		for (int i = 0; i < nref[c] && i < nget[c]; i++)
			if (got[c * 800 + i] != ref[c][i]) {
				printf("%s CFI %d REG %d: %u, want %u\n", name, c + 1, i, got[c * 800 + i], ref[c][i]);
				bad++;
				break;
			}
	}
	return bad;
}

int main(void)
{
	static uint16_t out[3 * 800], phich[25][3];
	static const uint16_t phich50[][3] = CELL_PHICH_REGS;
	struct lte_regs r = {.phich = phich, .pdcch = {out, out + 800, out + 1600}, .cap = 800};
	const uint16_t *r10[3] = {ref10[0], ref10[1], ref10[2]};
	const uint16_t *r20[3] = {l20_pdcch_regs_cfi1, l20_pdcch_regs_cfi2, l20_pdcch_regs_cfi3};
	int bad = lte_regs_make(CELL_TAB_PCI, 50, 2, false, &r) != 0;
	bad += check("50 PRB", out, r.nregs, r10, nref10);
	bad += r.phich_groups != 7 || memcmp(phich, phich50, sizeof(phich50)) != 0;
	bad += lte_regs_make(L20_TAB_PCI, 100, 2, false, &r) != 0;
	bad += check("100 PRB", out, r.nregs, r20, l20_pdcch_nregs);
	bad += r.phich_groups != L20_PHICH_GROUPS || memcmp(phich, l20_phich_regs, sizeof(l20_phich_regs)) != 0;
	bad += memcmp(r.pcfich, l20_pcfich_regs, sizeof(l20_pcfich_regs)) != 0;
	puts(bad ? "FAIL" : "ok");
	return bad != 0;
}
