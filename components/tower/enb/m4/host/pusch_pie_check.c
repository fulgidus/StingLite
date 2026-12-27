/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* pusch_test's kernels as enb_pusch_pie.S and turbo_pie.S in the PIE interpreter (pie/host/pie_emu.c, -m32), each call compared with
 * the C reference: abort on the first difference. PIE_S: both files in one. */
#define enb_pusch_corr_core ref_corr
#define turbo_beta_core ref_beta
#define turbo_alpha_core ref_alpha
#include "enb_pusch_pie_ref.c"
#define sat turbo_sat
#include "turbo_ref.c"
#undef sat
#undef enb_pusch_corr_core
#undef turbo_beta_core
#undef turbo_alpha_core

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "pie_emu.h"

static long calls[3];
static void report(void)
{
	printf("PIE kernels = C reference: corr %ld, beta %ld, alpha %ld calls\n", calls[0], calls[1], calls[2]);
}

static void run(int k, const char *name, const void *job)
{
	if (!calls[0] && !k && (pie_emu_load(PIE_S) != 0 || atexit(report) != 0)) abort();
	calls[k]++;
	pie_emu_call(name, (uint32_t)(uintptr_t)job);
}

static void same(const char *name, const void *a, const void *b, size_t n)
{
	if (memcmp(a, b, n) == 0) return;
	printf("FAIL: %s differs from its C reference\n", name);
	exit(1);
}

void enb_pusch_corr_core(const struct enb_pusch_corr *c)
{
	int16_t v[16];
	struct enb_pusch_corr r = *c;
	r.lanes = v;
	ref_corr(&r);
	run(0, "enb_pusch_corr_core", c);
	same("corr", c->lanes, v, sizeof(v));
}

void turbo_beta_core(const struct lte_turbo_map *m)
{
	static int16_t bw[8 * 128];
	struct lte_turbo_map r = *m;
	r.bw = bw + 8 * (m->n - 1);
	ref_beta(&r);
	run(1, "turbo_beta_core", m);
	same("beta", m->bw - 8 * (m->n - 1), bw, 16 * (size_t)m->n);
}

void turbo_alpha_core(struct lte_turbo_map *m)
{
	static int16_t out[6144];
	struct lte_turbo_map r = *m;
	memcpy(out, m->out, 2 * m->K);
	r.out = out;
	ref_alpha(&r);
	run(2, "turbo_alpha_core", m);
	r.out = m->out;
	same("alpha", m, &r, sizeof(r));
	same("alpha's LLRs", m->out, out, 2 * m->K);
}
