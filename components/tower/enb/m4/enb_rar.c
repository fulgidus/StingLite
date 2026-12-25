/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* See enb_rar.h. */
#include "enb_rar.h"

#include <string.h>

/* ---- RAR ---------------------------------------------------------------------------------------------------- */

int32_t enb_rar_ul_grant(int nprb_ul, int rb_start, int rb_count, int mcs, int tpc, int ul_delay, int csi)
{
	const int riv = enb_riv(nprb_ul, rb_start, rb_count);
	if (riv < 0 || riv > 1023 || mcs < 0 || mcs > 15 || tpc < 0 || tpc > 7 || (ul_delay & ~1) || (csi & ~1))
		return -1;
	return (int32_t)((uint32_t)riv << 9 | (uint32_t)mcs << 5 | (uint32_t)tpc << 2 | (uint32_t)ul_delay << 1 |
			 (uint32_t)csi);   /* hopping bit 19 = 0 */
}

int enb_rar_pdu(const struct enb_rar_entry *e, int n, int bi, uint8_t *out, int cap)
{
	const int len = (bi >= 0) + n + 6 * n;
	if (!out || n < 0 || n > 8 || bi > 15 || len > cap || (n == 0 && bi < 0)) return -1;
	memset(out, 0, (size_t)cap);
	int h = 0;
	if (bi >= 0) out[h++] = (uint8_t)((n > 0 ? 0x80U : 0U) | (unsigned)bi);   /* E/T=0/R/R/BI */
	for (int i = 0; i < n; i++) {
		if (e[i].rapid > 63 || e[i].ta > 2047 || e[i].ul_grant > 0xfffffU) return -1;
		out[h++] = (uint8_t)((i + 1 < n ? 0x80U : 0U) | 0x40U | e[i].rapid);   /* E/T=1/RAPID */
	}
	uint8_t *p = out + h;
	for (int i = 0; i < n; i++, p += 6) {
		p[0] = (uint8_t)((e[i].ta >> 4) & 0x7fU);                               /* R, TA 10:4 */
		p[1] = (uint8_t)(((e[i].ta & 0xfU) << 4) | ((e[i].ul_grant >> 16) & 0xfU));
		p[2] = (uint8_t)(e[i].ul_grant >> 8);
		p[3] = (uint8_t)e[i].ul_grant;
		p[4] = (uint8_t)(e[i].tc_rnti >> 8);
		p[5] = (uint8_t)e[i].tc_rnti;
	}
	return len;
}

int enb_rar_tbs(int bytes, int *tbs, int *itbs, int *n1a)
{
	int best = -1;
	for (struct enb_dl1a_grant g = {.rnti = 1, .n1a = 2}; g.n1a <= 3; g.n1a++)
		for (g.itbs = 0; g.itbs <= 26; g.itbs++) {
			const int t = enb_dl1a_tbs(&g);
			if (t < 8 * bytes || t > ENB_SI_TBS_MAX || (t + 24) % 8 != 0 || (best >= 0 && t >= best)) continue;
			best = t;
			*itbs = g.itbs;
			*n1a = g.n1a;
		}
	if (best < 0) return -1;
	*tbs = best;
	return 0;
}

int enb_rar_prepare(struct enb_dl1a *s, uint32_t pci, int phich_res, int phich_ext, int sf, uint16_t ra_rnti,
		    const struct enb_rar_entry *e, int n, int rb_start, int nprb, int cce, int pcfich)
{
	uint8_t pdu[ENB_SI_TBS_MAX / 8];
	int tbs, itbs, n1a;
	const int len = enb_rar_pdu(e, n, -1, pdu, sizeof(pdu));
	if (ra_rnti < 1 || ra_rnti > 10 || len < 0 || enb_rar_tbs(len, &tbs, &itbs, &n1a) != 0) return -1;
	const struct enb_dl1a_grant g = {
		.rnti = ra_rnti, .rb_start = rb_start, .nprb = nprb, .cce = cce, .agg = 8, .cfi = ENB_SI_CFI,
		.itbs = itbs, .n1a = n1a, .pcfich = pcfich,
	};
	return enb_dl1a_prepare(s, pci, phich_res, phich_ext, sf, pdu, tbs, &g);
}
