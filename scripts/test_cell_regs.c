/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Host check of lte_regs_make() (components/common/lte_phy/cell_regs.c) against srsRAN's srsran_regs_init(): the counts and
 * CRC-32s of its PHICH and PDCCH REG lists, two ports, normal PHICH duration, Ng 1:
 *   cc -I components/common/lte_phy -I components/common/lte_phy/include -I <dir with an empty sdkconfig.h>
 *      scripts/test_cell_regs.c components/common/lte_phy/cell_regs.c */
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "esp_sdr/dl_decode.h"

static uint32_t crc(const uint16_t *regs, unsigned n)
{
	uint32_t c = ~0U;
	for (unsigned i = 0; i < 2 * n; i++) {
		c ^= regs[i / 2] >> 8 * (i % 2) & 255U;
		for (int k = 0; k < 8; k++) c = c >> 1 ^ (c & 1U ? 0xedb88320U : 0);
	}
	return ~c;
}

int main(void)
{
	static const struct {
		int prb, pci;
		unsigned groups;
		uint32_t phich;
		uint16_t count[3];
		uint32_t pdcch[3];	/* CFI 1, 2, 3 */
	} want[] = {
		{50, 1, 7, 0xf1de4038, {72, 225, 369}, {0x68e1c63c, 0x032b834c, 0x76afd960}},
		{100, 2, 13, 0x03e1374b, {153, 450, 756}, {0x06d6a2b1, 0x75fe9efb, 0xa904ab4a}},
	};
	static const uint16_t pcfich100[] = {12, 312, 612, 912};
	static uint16_t out[3 * 800], phich[25][3];
	struct lte_regs r = {.phich = phich, .pdcch = {out, out + 800, out + 1600}, .cap = 800};
	int bad = 0;
	for (unsigned k = 0; k < 2; k++) {
		bad += lte_regs_make(want[k].pci, want[k].prb, 2, false, &r) != 0;
		bad += r.phich_groups != want[k].groups || crc(phich[0], 3 * want[k].groups) != want[k].phich;
		for (int c = 0; c < 3; c++) {
			const bool ok = r.nregs[c] == want[k].count[c] && crc(r.pdcch[c], r.nregs[c]) == want[k].pdcch[c];
			if (!ok) printf("%d PRB CFI %d: %u REGs, not srsRAN's\n", want[k].prb, c + 1, r.nregs[c]);
			bad += !ok;
		}
	}
	bad += memcmp(r.pcfich, pcfich100, sizeof(pcfich100)) != 0;
	puts(bad ? "FAIL" : "ok");
	return bad != 0;
}
