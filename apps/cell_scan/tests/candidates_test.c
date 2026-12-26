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

static void test_merge(void)
{
	struct cell was = {.pci = 7, .nprb = 100, .ports = 2, .sib1 = true, .n_sched = 3, .sib_seen_mask = 0x08, .lte_prio = 6,
			   .lte_prio_set = true, .legacy_prio = 7, .legacy_prio_set = true, .prach_index = 3, .told = 2, .signal_db = -50};
	was.si.cell_id = 1234, was.si.tac = 9;
	/* Heard, but its messages were not read this time: they stay, the level is the new one. */
	struct cell t = was, now = {.pci = 7, .prach_index = -1, .signal_db = -40, .heard_s = 99};
	scan_merge(&t, &now);
	assert(t.sib1 && t.si.cell_id == 1234 && t.nprb == 100 && t.legacy_prio == 7 && t.legacy_prio_set && t.n_sched == 3);
	assert(t.signal_db == -40 && t.heard_s == 99 && t.told == 2 && t.prach_index == 3);
	/* Read again with one message less: the priorities of the earlier reading stay, a new value wins. */
	now = was, now.legacy_prio_set = false, now.legacy_prio = 0, now.sib_seen_mask = 0x20, now.lte_prio = 4, now.told = 0;
	t = was;
	scan_merge(&t, &now);
	assert(t.legacy_prio_set && t.legacy_prio == 7 && t.lte_prio == 4 && t.sib_seen_mask == 0x28 && t.told == 2);
	/* Another identity on the same frequency and PCI: nothing of the old one stays. */
	now.si.cell_id = 4321;
	t = was;
	scan_merge(&t, &now);
	assert(scan_other_cell(&was, &now) && t.si.cell_id == 4321 && !t.legacy_prio_set && t.told == 0);
}

int main(void)
{
	test_merge();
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
