/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* From apps/cell_scan: cc -std=c11 -Imain -I../../components/common/esp_sdr/include tests/candidates_test.c -o candidates && ./candidates */
#include <assert.h>
#include <stdio.h>
#include "candidates.h"

static void test_mib_result(void)
{
	/* A precise sync followed by a failed decode must not contribute 0 ppb. */
	struct cell c = {0};
	assert(!scan_mib_result(&c, 0, true) && !c.xtal_ok);
	/* A later setup error can leave a bandwidth even though read_mib failed. */
	c.nprb = 50;
	assert(!scan_mib_result(&c, -1, true) && !c.xtal_ok && c.nprb == 0);
	c.nprb = -1;
	assert(!scan_mib_result(&c, 1, true) && !c.xtal_ok && c.nprb == 0);
	/* A real 0 ppb measurement is valid. Coarse timing still allows display. */
	c.nprb = 25;
	assert(scan_mib_result(&c, 1, true) && c.xtal_ok && c.ppb == 0);
	assert(scan_mib_result(&c, 1, false) && !c.xtal_ok && c.nprb == 25);
}

int main(void)
{
	test_mib_result();
	struct cell v[6];
	int n = 0;
	for (int i = 0; i < 6; i++) {
		struct cell c = {.pci = i, .weak = true, .sss = i == 2 ? .20f : .30f};
		n = scan_keep(v, n, 6, &c);
		assert(n == i + 1);
	}
	/* A repeated PCI still updates its own slot, even at capacity. */
	struct cell first = {.pci = 0, .sss = .60f};
	assert(scan_keep(v, n, 6, &first) == 6 && !v[0].weak);
	assert(scan_keep(v, n, 6, &(struct cell){.pci = 0, .sss = .45f}) == 6 && v[0].sss == .60f);
	/* Only a definite hit can displace a different PCI. */
	struct cell late = {.pci = 42, .sss = .35f, .weak = true};
	assert(scan_keep(v, n, 6, &late) == 6 && v[2].pci == 2);
	late.weak = false;
	late.sss = .55f;
	assert(scan_keep(v, n, 6, &late) == 6 && v[2].pci == 42);
	for (int i = 0; i < 6; i++) {
		assert(v[i].pci == (i == 2 ? 42 : i));
		v[i].weak = false;
	}
	late.pci++;
	assert(scan_keep(v, n, 6, &late) == 6);
	for (int i = 0; i < 6; i++) assert(v[i].pci != late.pci);
	assert(scan_keep(NULL, 0, 0, &late) == 0);
	puts("candidate priority passed");
}
