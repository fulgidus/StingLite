/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Wrappers and tables of the tower's PIE cores (enb_pie.S). Contracts in enb_pie.h. */
#include "enb_pie.h"

#include <stddef.h>

#ifdef ESP_PLATFORM
#include "esp_attr.h"
#define ENB_PIE_RAM DRAM_ATTR   /* vector loads from flash fault with both cores busy (lte20_priv.h) */
#else
#define ENB_PIE_RAM
#endif

#define PH      125             /* 40 MS/s output phases per symbol word (enb_pbch_live.c) */
#define STEP    24              /* 48 * 512 / 1024: phase step per 40 MS/s output, nfft 512 */
#define GSTEP   (4 * STEP)      /* per group of 4 */
#define INV96   56              /* 96^-1 mod 125: entry of start phase p = 56 p mod 125 */

/* ---- tables ------------------------------------------------------------------------------------------------ */

/* Entry e: a group whose first output sits at phase PHI(e) past word x[0]; output m at PSI = PHI + 24 m weighs
 * 256 - FQ on x[PSI / 125] and FQ on the next word, FQ = the C path's frac_q8(PSI % 125). Entry 125 = entry 0
 * (the core preloads the next group's tap 0). */
#define PHI(e)     ((96 * (e)) % PH)
#define PSI(e, m)  (PHI(e) + STEP * (m))
#define FQ(p)      (((p) * 256 + 62) / PH)
#define CO(e, t, m)                                                                                  \
	((t) == PSI(e, m) / PH       ? 256 - FQ(PSI(e, m) % PH)                                     \
	 : (t) == PSI(e, m) / PH + 1 ? FQ(PSI(e, m) % PH)                                           \
				     : 0)
#define TAP(e, t) {CO(e, t, 0), CO(e, t, 0), CO(e, t, 1), CO(e, t, 1), CO(e, t, 2), CO(e, t, 2), CO(e, t, 3), \
		   CO(e, t, 3)}
#define ENT(e)  {TAP(e, 0), TAP(e, 1), TAP(e, 2)}
#define CTL(e)  (4 * ((PHI(e) + GSTEP) / PH) - 8)
#define E5(b)   ENT(b), ENT(b + 1), ENT(b + 2), ENT(b + 3), ENT(b + 4)
#define E25(b)  E5(b), E5(b + 5), E5(b + 10), E5(b + 15), E5(b + 20)
#define C5(b)   CTL(b), CTL(b + 1), CTL(b + 2), CTL(b + 3), CTL(b + 4)
#define C25(b)  C5(b), C5(b + 5), C5(b + 10), C5(b + 15), C5(b + 20)

ENB_PIE_RAM const int16_t enb_pie_coef[ENB_PIE_ENTRIES + 1][3][8] __attribute__((aligned(16))) = {
	E25(0), E25(25), E25(50), E25(75), E25(100), ENT(125)};
ENB_PIE_RAM const int32_t enb_pie_ctl[ENB_PIE_ENTRIES + 1] = {C25(0), C25(25), C25(50), C25(75), C25(100), CTL(125)};

_Static_assert(PHI(1) == GSTEP % PH && (INV96 * 96) % PH == 1, "entry order");

/* ---- expand ------------------------------------------------------------------------------------------------ */

/* Blocks of 16 the core may run from src without reading past the aligned block of src[avail - 1]: it loads
 * aligned blocks 0..nblk. */
static inline int blocks_within(const uint8_t *src, int n, int avail)
{
	const int nb = n / 16, lim = (int)(((uintptr_t)src & 15U) + (unsigned)avail - 1U) / 16;
	return nb < lim ? nb : lim;
}

/* dst 16-byte aligned: n words of the core, the rest scalar. */
static void expand_aligned(uint32_t *dst, const uint8_t *src, int n, int avail, const uint32_t *lut)
{
	const int nb = n > 0 ? blocks_within(src, n, avail) : 0;
	if (nb > 0) {
		const struct enb_pie_expand_job job = {src, dst, (uint32_t)nb, lut};
		enb_pie_expand_core(&job);
	}
	for (int k = 16 * nb; k < n; k++) dst[k] = lut[src[k]];
}

void enb_pie_expand(uint32_t *dst, const uint8_t *src, int n, const uint32_t *lut)
{
	while (n > 0 && ((uintptr_t)dst & 15U) != 0U) {
		*dst++ = lut[*src++];
		n--;
	}
	if (n > 0) expand_aligned(dst, src, n, n, lut);
}

/* ---- live PBCH mix ----------------------------------------------------------------------------------------- */

void enb_pie_mix_init(struct enb_pie_mix *m, const int16_t lut16[16])
{
	for (unsigned v = 0; v < 256; v++)
		m->pair[v] = (uint32_t)(uint16_t)lut16[v & 15] | ((uint32_t)(uint16_t)lut16[v >> 4] << 16);
	for (int i = 0; i < 8; i++) {
		m->rnd[i] = 1 << (ENB_PBCH_Q + 7);
		m->k[i] = (i & 1) ? 64 : 4096;
	}
	for (int i = 0; i < 16; i++) m->lut16[i] = lut16[i];
}

/* 4 * ng outputs of symbol l from subframe sample j: dst (aligned) <- pairs, then the core, entry by entry. At nfft
 * 256 the phase steps by STEP / 2 (ng even): every 8 words sorted into the 4 even and the 4 odd outputs (zipped
 * twice), each half a run of its own at STEP, and zipped back. */
static void mix_flat(const struct enb_pbch_live *s, int l, int j, int ng, const uint8_t *nib, int avail,
		     const struct enb_pie_mix *m, int sat, uint32_t *dst)
{
	const int half = s->cfg.nfft == 256;
	const struct enb_pie_expand_job zip = {.dst = dst, .nblk = (uint32_t)ng / 2};
	expand_aligned(dst, nib, 4 * ng, avail, m->pair);
	for (int i = 0; i < 2 * half; i++) enb_pie_zip_core(&zip);
	for (int h = 0; h <= half; h++) {
		/* lin_start() of enb_pbch_live.c */
		const long q = (long)(STEP >> half) * (j + h) - (long)PH * (enb_live_body(s->l0 + l) / 2 >> half) -
			       (long)PH * s->qb[l];
		const uint32_t *x = s->symq[l] + q / PH;
		uint32_t *d = dst + 4 * h;
		int ph = (int)(q % PH), e = (INV96 * ph) % PH;
		for (int left = ng >> half; left > 0; e = 0) {
			const int c = left < PH - e ? left : PH - e;
			const struct enb_pie_mix_job job = {x, d, (uint32_t)c, enb_pie_coef[e][0], enb_pie_ctl + e,
							    m->rnd, m->k, sat, 16 * half};
			enb_pie_mix_core(&job);
			const int pos = ph + GSTEP * c;
			x += pos / PH;
			ph = pos % PH;
			d += 4 * c << half;
			left -= c;
		}
	}
	if (half) enb_pie_zip_core(&zip);
}

void enb_pbch_live_mix_pie(const struct enb_pbch_live *s, int off, int len, const uint8_t *nib,
			   const struct enb_pie_mix *m, int sat, uint32_t *dst)
{
	const int end = off + len;
	int cur = off;   /* [off, cur) done */
	if (s->sfn >= 0 && s->cfg.fixed && s->cfg.nfft >= 256) {
		for (int l = 0; l < s->nsym; l++) {
			/* the flat stretch of symbol l (mix_core's segment g = 2 l + 1), clipped to the call */
			int a = s->xf_j0[l] + ENB_PBCH_XF_N, b = s->xf_j0[l + 1];
			if (a < cur) a = cur;
			if (b > end) b = end;
			if (!s->symq[l]) {   /* silent: the stored part alone, as DAC words */
				if (a >= b) continue;
				if (a > cur) enb_pbch_live_mix(s, cur, a - cur, nib + (cur - off), m->lut16, sat, dst + (cur - off));
				for (cur = a; cur < b; cur++) {
					const uint32_t p = m->pair[nib[cur - off]];
					const int i = (int16_t)p, q = (int16_t)(p >> 16);
					dst[cur - off] = enb_pbch_live_word(i > sat ? sat : i < -sat ? -sat : i,
									    q > sat ? sat : q < -sat ? -sat : q);
				}
				continue;
			}
			const int h = (int)((0U - (uintptr_t)(dst + (a - off))) >> 2 & 3U);
			const int two = s->cfg.nfft == 256 ? 2 : 1;
			if (b - a - h < 4 * two) continue;
			const int pa = a + h, ng = (b - pa) / (4 * two) * two;
			if (pa > cur) enb_pbch_live_mix(s, cur, pa - cur, nib + (cur - off), m->lut16, sat, dst + (cur - off));
			mix_flat(s, l, pa, ng, nib + (pa - off), end - pa, m, sat, dst + (pa - off));
			cur = pa + 4 * ng;
		}
	}
	if (cur < end) enb_pbch_live_mix(s, cur, end - cur, nib + (cur - off), m->lut16, sat, dst + (cur - off));
}
