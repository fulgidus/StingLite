/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The cases of ../test_app/main/cases.h with enb_pie.S in the PIE interpreter (pie_emu.c). Run by host/run.sh (-m32, ASan +
 * UBSan). Exit 0 when every word matches. */
#include "../test_app/main/cases.h"

#include "pie_emu.h"

void enb_pie_expand_core(const struct enb_pie_expand_job *job) { pie_emu_call("enb_pie_expand_core", (uint32_t)(uintptr_t)job); }
void enb_pie_mix_core(const struct enb_pie_mix_job *job) { pie_emu_call("enb_pie_mix_core", (uint32_t)(uintptr_t)job); }
void enb_pie_zip_core(const struct enb_pie_expand_job *job) { pie_emu_call("enb_pie_zip_core", (uint32_t)(uintptr_t)job); }

int main(int argc, char **argv)
{
	if (pie_emu_load(argc > 1 ? argv[1] : "enb_pie.S") != 0) {
		fprintf(stderr, "no enb_pie.S\n");
		return 2;
	}
	int fail = test_expand();
	fail |= test_mix();
	printf("%s\n", fail ? "FAIL" : "PASS");
	return fail;
}
