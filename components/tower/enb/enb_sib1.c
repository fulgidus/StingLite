/* SPDX-FileCopyrightText: Copyright (C) 2013-2026 Software Radio Systems Limited */
/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* See enb_sib1.h. Every step mirrors the UE decoder in components/common/lte_phy/dl_rar.c; the comments name the
 * decoder function each one inverts. Written for this project except turbo_encode, which is srsRAN 4G's srsran_tcod_encode (as msg3_real_encode.c's
 * tcod_encode_adapted); rate matching is srsRAN's srsran_rm_turbo_tx (lte_phy/rm_turbo.c, compiled in). */

#include "enb_sib1.h"

#include <math.h>
#include <stdbool.h>
#include <string.h>

#include "cell_regs.h"
#include "esp_sdr/dl_decode.h"
#include "srsran/phy/common/sequence.h"
#include "srsran/phy/fec/turbo/rm_turbo.h"

#ifndef M_SQRT1_2
#define M_SQRT1_2 0.70710678118654752440
#endif

/* lte_phy/cell_regs.c (compiled into this component); dl_decode.h declares it only in UE any-cell builds. */
int esp_sdr_cell_regs_build(int pci, int phich_res, bool phich_ext);

#define NFFT  1024
#define NUSED 600
#define SI_RNTI 0xffffU
#define DCI_PAYLOAD 27              /* format 1A, 50 PRB FDD (CELL_DCI_1A_BITS) */
#define DCI_BITS    (DCI_PAYLOAD + 16)
#define DCI_CODED   (3 * DCI_BITS)
#define TB_KMAX     (ENB_SI_TBS_MAX + 24)
_Static_assert(ENB_DL1A_WORK == TB_KMAX + 3 * TB_KMAX + 12 + 3 * ((TB_KMAX + 4 + 31) / 32) * 32, "pdsch work");

_Static_assert(DCI_PAYLOAD == CELL_DCI_1A_BITS, "DCI 1A size must match the decoder's");

/* QPP interleaver parameters for turbo block sizes K = 40..512 step 8 (36.212 Table 5.1.3-3; tc_interl_lte.c). Kept
 * self-contained (not folded onto lte_phy's f1_list/f2_list): those live in tc_interl_lte.c, whose full interleaver
 * code would drag cbsegm/vecstub/arena/logging into this file's lean host builds for no firmware gain worth it. */
static const uint16_t qpp_f1[60] = {3, 7, 19, 7, 7, 11, 5, 11, 7, 41, 103, 15, 9, 17, 9, 21, 101, 21, 57, 23, 13, 27, 11, 27, 85, 29, 33, 15, 17, 33, 103, 19, 19, 37, 19, 21, 21, 115, 193, 21, 133, 81, 45, 23, 243, 151, 155, 25, 51, 47, 91, 29, 29, 247, 29, 89, 91, 157, 55, 31};
static const uint16_t qpp_f2[60] = {10, 12, 42, 16, 18, 20, 22, 24, 26, 84, 90, 32, 34, 108, 38, 120, 84, 44, 46, 48, 50, 52, 36, 56, 58, 60, 62, 32, 198, 68, 210, 36, 74, 76, 78, 120, 82, 84, 86, 44, 90, 46, 94, 48, 98, 40, 102, 52, 106, 72, 110, 168, 114, 58, 118, 180, 122, 62, 84, 64};

/* ---- bit writer ------------------------------------------------------------------------------------------------ */

struct bitw {
	uint8_t *b;
	int pos, cap_bits;
};

static void put_bits(struct bitw *w, unsigned v, int n)
{
	for (int i = n - 1; i >= 0; i--, w->pos++)
		if (w->pos < w->cap_bits && ((v >> i) & 1U)) w->b[w->pos / 8] |= (uint8_t)(0x80U >> (w->pos % 8));
}

/* ---- SIB1 message (36.331, UPER), read back by apps/cell_scan/main/sib1.c and lte_phy/system_info.c ------------ */

/* si-WindowLength: ms10 (code 3). Lab variant ms2 (code 1) for the S3 phone: it tries window offset 2 first (2 mod 2 =
 * 0 = subframe 0, where SIB2 rides); with ms10 it comes to subframe 0 only 1.6 s after its MIB, when its clock has
 * drifted off the tower's by more than its search radius. Not in the main image until a real modem has seen it. */
#ifndef M4_SI_WINDOW
#define M4_SI_WINDOW 3
#endif
int enb_sib1_message(const struct enb_sib1_info *in, uint8_t out[ENB_SIB1_TBS / 8])
{
	memset(out, 0, ENB_SIB1_TBS / 8);
	struct bitw w = {.b = out, .cap_bits = ENB_SIB1_TBS};
	put_bits(&w, 0, 1);                 /* BCCH-DL-SCH-MessageType: c1 */
	put_bits(&w, 1, 1);                 /* c1: systemInformationBlockType1 */
	put_bits(&w, 0, 3);                 /* p-Max, tdd-Config, nonCriticalExtension: absent */
	/* cellAccessRelatedInfo */
	put_bits(&w, 0, 1);                 /* csg-Identity absent */
	put_bits(&w, 0, 3);                 /* plmn-IdentityList: 1 entry */
	put_bits(&w, 1, 1);                 /* mcc present */
	put_bits(&w, (unsigned)(in->mcc / 100 % 10), 4);
	put_bits(&w, (unsigned)(in->mcc / 10 % 10), 4);
	put_bits(&w, (unsigned)(in->mcc % 10), 4);
	put_bits(&w, (unsigned)(in->mnc_digits - 2), 1);
	if (in->mnc_digits == 3) put_bits(&w, (unsigned)(in->mnc / 100 % 10), 4);
	put_bits(&w, (unsigned)(in->mnc / 10 % 10), 4);
	put_bits(&w, (unsigned)(in->mnc % 10), 4);
	put_bits(&w, 1, 1);                 /* cellReservedForOperatorUse: notReserved */
	put_bits(&w, in->tac & 0xffffU, 16);
	put_bits(&w, in->cell_id & 0xfffffffU, 28);
	put_bits(&w, 1, 1);                 /* cellBarred: notBarred */
	put_bits(&w, 0, 1);                 /* intraFreqReselection: allowed */
	put_bits(&w, 0, 1);                 /* csg-Indication: false */
	/* cellSelectionInfo */
	put_bits(&w, 0, 1);                 /* q-RxLevMinOffset absent */
	put_bits(&w, 0, 6);                 /* q-RxLevMin -70 (x2 = -140 dBm): accept any level */
	put_bits(&w, (unsigned)(in->band - 1), 6);   /* freqBandIndicator */
	/* schedulingInfoList: one SI message (it carries SIB2 implicitly) every 16 frames, no other SIBs */
	put_bits(&w, 0, 5);
	put_bits(&w, 1, 3);                 /* si-Periodicity rf16 */
	put_bits(&w, 0, 5);                 /* sib-MappingInfo: empty */
	put_bits(&w, M4_SI_WINDOW, 3);     /* si-WindowLength */
	put_bits(&w, in->value_tag & 31U, 5);
	return w.pos <= ENB_SIB1_TBS ? w.pos : -1;
}

/* ---- coding helpers -------------------------------------------------------------------------------------------- */

/* CRC16 of the DCI (dl_rar.c dl_crc16). */
static unsigned crc16(const uint8_t *bits, int n)
{
	unsigned crc = 0;
	for (int i = 0; i < n; i++) {
		const unsigned fb = ((crc >> 15) & 1U) ^ bits[i];
		crc = ((crc << 1) & 0xffffU) ^ (fb ? 0x1021U : 0);
	}
	return crc;
}

/* CRC24A (0x1864CFB) appended MSB first, as srsran_crc_attach; checked by pdsch_turbo. */
static void crc24a_attach(uint8_t *bits, int n)
{
	uint32_t crc = 0;
	for (int i = 0; i < n; i++) {   /* direct form: feedback = MSB ^ input bit, no zero augmentation */
		const uint32_t fb = ((crc >> 23) & 1U) ^ bits[i];
		crc = (crc << 1) & 0xffffffU;
		if (fb) crc ^= 0x864CFBU;
	}
	for (int i = 0; i < 24; i++) bits[n + i] = (uint8_t)((crc >> (23 - i)) & 1U);
}

static int parity7(unsigned v) { v &= 0x7F; v ^= v >> 4; v ^= v >> 2; v ^= v >> 1; return v & 1; }

/* Tail-biting K=7 rate-1/3 convolutional code (0133, 0171, 0165): c[3i + stream], as enb_pbch's (on-air
 * verified) and the inverse of the decoder's pdcch_exact_codeword / tb_viterbi. */
static void conv_tb(const uint8_t *in, int n, uint8_t *c)
{
	unsigned state = 0;
	for (int i = n - 6; i < n; i++) state = (state >> 1) | ((unsigned)in[i] << 5);
	for (int i = 0; i < n; i++) {
		const unsigned reg = ((unsigned)in[i] << 6) | state;
		c[3 * i + 0] = (uint8_t)parity7(reg & 0133U);
		c[3 * i + 1] = (uint8_t)parity7(reg & 0171U);
		c[3 * i + 2] = (uint8_t)parity7(reg & 0165U);
		state = (state >> 1) | ((unsigned)in[i] << 5);
	}
}

/* PDCCH rate matching map (dl_rar.c pdcch_rate_map): transmitted bit i carries coded bit map[i % DCI_CODED]. */
static void dci_rate_map(uint8_t map[DCI_CODED])
{
	static const uint8_t perm[32] = {1, 17, 9, 25, 5, 21, 13, 29, 3, 19, 11, 27, 7, 23, 15, 31,
					 0, 16, 8, 24, 4, 20, 12, 28, 2, 18, 10, 26, 6, 22, 14, 30};
	enum { rows = (DCI_BITS + 31) / 32, dummies = rows * 32 - DCI_BITS };
	int used = 0;
	for (int stream = 0; stream < 3; stream++)
		for (int col = 0; col < 32; col++)
			for (int row = 0; row < rows; row++) {
				const int bit = row * 32 + perm[col] - dummies;
				if (bit >= 0) map[used++] = (uint8_t)(3 * bit + stream);
			}
}

/* srsRAN's LTE turbo encoder (srsran_tcod_encode) with the QPP interleaver of K (40..512, a multiple of 8, so a
 * single code block without filler). out: 3K+12 bits, sys/p1/p2 interleaved then the 12 tail bits. */
static void turbo_encode(const uint8_t *in, int K, uint8_t *out)
{
	const long F1 = qpp_f1[(K - 40) / 8], F2 = qpp_f2[(K - 40) / 8];
	uint8_t r1_0 = 0, r1_1 = 0, r1_2 = 0, r2_0 = 0, r2_1 = 0, r2_2 = 0;
	int k = 0;
	for (int i = 0; i < K; i++) {
		uint8_t bit = in[i];
		out[k++] = bit;
		uint8_t fb = bit ^ (r1_2 ^ r1_1);
		out[k++] = r1_2 ^ (r1_0 ^ fb);
		r1_2 = r1_1; r1_1 = r1_0; r1_0 = fb;
		bit = in[(int)((F1 * i + F2 * (long)i * i) % K)];
		fb = bit ^ (r2_2 ^ r2_1);
		out[k++] = r2_2 ^ (r2_0 ^ fb);
		r2_2 = r2_1; r2_1 = r2_0; r2_0 = fb;
	}
	for (int j = 0; j < 3; j++) {
		const uint8_t bit = r1_2 ^ r1_1;
		out[k++] = bit;
		const uint8_t fb = bit ^ (r1_2 ^ r1_1);
		out[k++] = r1_2 ^ (r1_0 ^ fb);
		r1_2 = r1_1; r1_1 = r1_0; r1_0 = fb;
	}
	for (int j = 0; j < 3; j++) {
		const uint8_t bit = r2_2 ^ r2_1;
		out[k++] = bit;
		const uint8_t fb = bit ^ (r2_2 ^ r2_1);
		out[k++] = r2_2 ^ (r2_0 ^ fb);
		r2_2 = r2_1; r2_1 = r2_0; r2_0 = fb;
	}
}

/* Scramble bits in place with the Gold sequence c_init (36.211 7.2) from its chip `skip` on. */
static void scramble(uint8_t *bits, int n, uint32_t c_init, uint32_t skip)
{
	srsran_sequence_state_t st;
	srsran_sequence_state_init(&st, c_init);
	srsran_sequence_state_advance(&st, skip);
	float c[64];
	for (int i = 0; i < n; i += 64) {
		const int m = n - i < 64 ? n - i : 64;
		srsran_sequence_state_gen_f(&st, 1.0f, c, (uint32_t)m);   /* +1 for 0, -1 for 1 */
		for (int j = 0; j < m; j++) bits[i + j] ^= (uint8_t)(c[j] < 0.0f);
	}
}

/* RE helpers: decoder's pdsch_has_crs / pdsch_has_central_signals for subframe 5. */
static int sym_has_crs(int l) { return l == 0 || l == 4 || l == 7 || l == 11; }
static int sym_has_sync(int sf, int l) { return (sf == 0 || sf == 5) && (l == 5 || l == 6); }

/* Bits the PDSCH grant carries (dl_rar.c pdsch_qpsk_bits). */
static int pdsch_bits(int sf, int cfi, int rb_start, int nprb)
{
	const int first = rb_start > 22 ? rb_start : 22, last = rb_start + nprb < 28 ? rb_start + nprb : 28;
	const int center = last > first ? last - first : 0;
	int res = 0;
	for (int l = cfi; l < 14; l++) res += (nprb - (sym_has_sync(sf, l) ? center : 0)) * (sym_has_crs(l) ? 8 : 12);
	return 2 * res;
}

/* ---- DCI 1A + PDSCH ---------------------------------------------------------------------------------------------- */

int enb_riv(int n, int rb_start, int len)
{
	if (len < 1 || rb_start < 0 || rb_start + len > n) return -1;
	return len - 1 <= n / 2 ? n * (len - 1) + rb_start : n * (n - len + 1) + (n - 1 - rb_start);
}

/* 36.213 Table 7.1.7.2.1-1, N_PRB 2 and 3 (the DCI 1A columns for SI/RA/P-RNTI), I_TBS 0..26. */
static const uint16_t tbs_n1a[2][27] = {
	{32, 56, 72, 104, 120, 144, 176, 224, 256, 296, 328, 376, 440, 488, 552, 600, 632, 696, 776, 840, 904, 1000,
	 1064, 1128, 1192, 1256, 1480},
	{56, 88, 144, 176, 208, 224, 256, 328, 392, 456, 504, 584, 680, 744, 840, 904, 968, 1064, 1160, 1288, 1384,
	 1480, 1608, 1736, 1800, 1864, 2216},
};

/* The same table, I_TBS 0..9 (QPSK) by N_PRB 1..10, for C-RNTI grants. */
static const uint16_t tbs_qpsk[10][10] = {
	{16, 32, 56, 88, 120, 152, 176, 208, 224, 256},   {24, 56, 88, 144, 176, 208, 224, 256, 328, 344},
	{32, 72, 144, 176, 208, 256, 296, 328, 376, 424},  {40, 104, 176, 208, 256, 328, 392, 440, 504, 568},
	{56, 120, 208, 256, 328, 408, 488, 552, 632, 696}, {72, 144, 224, 328, 424, 504, 600, 680, 776, 872},
	{328, 176, 256, 392, 504, 600, 712, 808, 936, 1032}, {104, 224, 328, 472, 584, 712, 840, 968, 1096, 1224},
	{120, 256, 392, 536, 680, 808, 968, 1096, 1256, 1384}, {136, 296, 456, 616, 776, 936, 1096, 1256, 1416, 1544},
};

/* SI/RA/P-RNTI: format 1A's common-RNTI field meanings (36.212 5.3.3.1.3). */
static int common_rnti(uint16_t rnti) { return rnti <= 10 || rnti >= 0xfffe; }

int enb_dl1a_tbs(const struct enb_dl1a_grant *g)
{
	if (common_rnti(g->rnti))
		return g->itbs >= 0 && g->itbs <= 26 && (g->n1a == 2 || g->n1a == 3) ? tbs_n1a[g->n1a - 2][g->itbs] : -1;
	return g->itbs >= 0 && g->itbs <= 9 && g->nprb >= 1 && g->nprb <= 10 ? tbs_qpsk[g->itbs][g->nprb - 1] : -1;
}

int enb_dl1a_pdsch(struct enb_dl1a *s, const uint8_t *msg, int tbs, void *work)
{
	/* PDSCH (pdsch_decode): CRC24A, turbo (one block of K = TBS + 24), rate match at RV, scramble
	 * c_init = RNTI 2^14 + sf 2^9 + PCI. */
	const struct enb_dl1a_grant *g = &s->g;
	const int K = tbs + 24;
	uint8_t *tb = (uint8_t *)work, *cw = tb + TB_KMAX, *wbuf = cw + 3 * TB_KMAX + 12;
	if (tbs < 16 || tbs > ENB_SI_TBS_MAX || K % 8 != 0 || tbs != enb_dl1a_tbs(g)) return -1;
	for (int i = 0; i < tbs; i++) tb[i] = (uint8_t)((msg[i / 8] >> (7 - i % 8)) & 1U);
	crc24a_attach(tb, tbs);
	turbo_encode(tb, K, cw);
	s->pdsch_e = pdsch_bits(s->sf, g->cfi, g->rb_start, g->nprb);
	if (s->pdsch_e > (int)sizeof(s->pdsch) ||
	    srsran_rm_turbo_tx(wbuf, 3 * ((TB_KMAX + 4 + 31) / 32) * 32, cw, (uint32_t)(3 * K + 12), s->pdsch,
			       (uint32_t)s->pdsch_e, (uint32_t)g->rv) < 0)
		return -1;
	scramble(s->pdsch, s->pdsch_e, (uint32_t)g->rnti * 16384U + (uint32_t)s->sf * 512U + s->pci, 0);
	return 0;
}

int enb_dl1a_pdcch(const struct enb_dl1a_grant *g, uint32_t pci, int sf, uint8_t pcfich[32], uint8_t pdcch[72 * 8])
{
	if (pci > 503 || sf < 0 || sf > 9 || (unsigned)g->harq > 7 || (unsigned)g->ndi > 1 ||
	    (unsigned)g->tpc > 3 || (unsigned)g->rv > 3 || (g->rnti > 0xfff3 && !common_rnti(g->rnti)) || g->cfi < 1 ||
	    g->cfi > 3 || (g->agg != 4 && g->agg != 8) || g->cce < 0 || g->cce % g->agg != 0 || g->cce + g->agg > 16 ||
	    g->nprb < 1 || g->rb_start < 0 || g->rb_start + g->nprb > 50)
		return -1;
	if (cell_pdcch_nregs[g->cfi - 1] < 9 * (g->cce + g->agg)) return -1;
	const int riv = enb_riv(50, g->rb_start, g->nprb);

	/* PCFICH (pcfich_from_grid): CFI codeword (011 / 101 / 110 repeated to 32 bits), scrambled with
	 * c_init = (sf + 1)(2 PCI + 1) 2^9 + PCI. */
	static const uint8_t pat[3][3] = {{0, 1, 1}, {1, 0, 1}, {1, 1, 0}};
	for (int i = 0; i < 32; i++) pcfich[i] = pat[g->cfi - 1][i % 3];
	scramble(pcfich, 32, (uint32_t)(sf + 1) * (2U * pci + 1U) * 512U + pci, 0);

	/* DCI 1A (decode_localized_1a): flag 1, localized, RIV, MCS, HARQ (3), NDI, RV (2), TPC (2) -- for a common
	 * RNTI MCS = I_TBS, HARQ and NDI reserved (0) and TPC = the N_PRB^1A column; CRC16 ^ RNTI; conv; rate match to
	 * L CCEs. The PDCCH scrambling runs over the whole control region from CCE 0 (the decoder descrambles CCE n with
	 * chips 72n..72n+71). */
	const unsigned tail = common_rnti(g->rnti) ? (unsigned)g->rv << 2 | (g->n1a == 3)
						   : (unsigned)(g->harq << 5 | g->ndi << 4 | g->rv << 2 | g->tpc);
	/* DCI 0 (36.212 5.3.3.1.1, ul_dci_try): flag 0, no hopping, RIV, MCS, NDI, TPC (2), cyclic shift (3), CQI
	 * request, padding to 1A's size: the same 8 bits from 18 on as 1A's tail. */
	const unsigned tail8 = g->ul ? (unsigned)(g->ndi << 7 | g->tpc << 5) : tail;
	uint8_t dci[DCI_BITS] = {0};
	dci[0] = (uint8_t)!g->ul;
	for (int i = 0; i < 11; i++) dci[2 + i] = (uint8_t)(((unsigned)riv >> (10 - i)) & 1U);
	for (int i = 0; i < 5; i++) dci[13 + i] = (uint8_t)(((unsigned)g->itbs >> (4 - i)) & 1U);
	for (int i = 0; i < 8; i++) dci[18 + i] = (uint8_t)((tail8 >> (7 - i)) & 1U);
	const unsigned crc = crc16(dci, DCI_PAYLOAD) ^ g->rnti;
	for (int i = 0; i < 16; i++) dci[DCI_PAYLOAD + i] = (uint8_t)((crc >> (15 - i)) & 1U);
	uint8_t coded[DCI_CODED], map[DCI_CODED];
	conv_tb(dci, DCI_BITS, coded);
	dci_rate_map(map);
	for (int i = 0; i < 72 * g->agg; i++) pdcch[i] = coded[map[i % DCI_CODED]];
	scramble(pdcch, 72 * g->agg, (uint32_t)sf * 512U + pci, 72U * (unsigned)g->cce);
	return 0;
}

int enb_dl1a_prepare(struct enb_dl1a *s, uint32_t pci, int phich_res, int phich_ext, int sf, const uint8_t *msg,
		     int tbs, const struct enb_dl1a_grant *g)
{
	if (!s || !g || (!msg && !g->ul)) return -1;
	if (!g->ul && sf == 0 && g->rb_start < 28 && g->rb_start + g->nprb > 22) return -1;   /* the PBCH's PRBs */
	memset(s, 0, sizeof(*s));
	s->pci = pci;
	s->sf = sf;
	s->g = *g;
	if (esp_sdr_cell_regs_build((int)pci, phich_res, phich_ext != 0) != 0 ||
	    enb_dl1a_pdcch(g, pci, sf, s->pcfich, s->pdcch) != 0)
		return -1;
	if (g->ul) return 0;
	uint8_t work[ENB_DL1A_WORK];
	return enb_dl1a_pdsch(s, msg, tbs, work);
}

int enb_si_prepare(struct enb_dl1a *s, uint32_t pci, int phich_res, int phich_ext, int sf, const uint8_t *msg,
		   int tbs, int itbs, int n1a)
{
	const struct enb_dl1a_grant g = {.rnti = SI_RNTI, .rb_start = ENB_SI_RB_START, .nprb = ENB_SI_NPRB, .cce = 0,
					 .agg = ENB_SI_AGG, .cfi = ENB_SI_CFI, .itbs = itbs, .n1a = n1a, .pcfich = 1};
	return enb_dl1a_prepare(s, pci, phich_res, phich_ext, sf, msg, tbs, &g);
}

int enb_sib1_prepare(struct enb_dl1a *s, const struct enb_sib1_info *info, uint32_t pci, int phich_res,
		     int phich_ext)
{
	uint8_t msg[ENB_SIB1_TBS / 8];
	if (!info || info->band < 1 || info->band > 64 || (info->mnc_digits != 2 && info->mnc_digits != 3) ||
	    enb_sib1_message(info, msg) < 0)
		return -1;
	return enb_si_prepare(s, pci, phich_res, phich_ext, 5, msg, ENB_SIB1_TBS, ENB_SIB1_ITBS, ENB_SIB1_N1A);
}

/* ---- grid placement --------------------------------------------------------------------------------------------- */

static inline int used_to_bin(int u) { return u < 300 ? NFFT - 300 + u : u - 300 + 1; }

/* Used subcarrier u into a 1024-bin grid, or (band) into the 72 centre subcarriers u = 264..335 (others dropped). */
static inline void put(float *grid, int band, int u, float re, float im)
{
	const int b = band ? u - 264 : used_to_bin(u);
	if (band && (unsigned)b >= 72U) return;
	grid[2 * b] += re;
	grid[2 * b + 1] += im;
}

static inline float qbit(uint8_t b) { return b ? -(float)M_SQRT1_2 : (float)M_SQRT1_2; }

/* One SFBC pair, the 2 ports summed on one antenna (enb_grid's PBCH): QPSK d0 from bits[0..1], d1 from bits[2..3].
 *   RE a = d0 - conj(d1), RE b = d1 + conj(d0) -- the inverse of the decoder's sfbc_soft. */
static void sfbc_put(float *grid, int band, int a, int b, const uint8_t *bits)
{
	const float d0r = qbit(bits[0]), d0i = qbit(bits[1]), d1r = qbit(bits[2]), d1i = qbit(bits[3]);
	put(grid, band, a, d0r - d1r, d0i + d1i);
	put(grid, band, b, d0r + d1r, d1i - d0i);
}

/* One REG (cell_regs entry: 600 symbol + first RE) of 4 QPSK symbols, bits[0..7]: its 4 data REs (symbol 0 skips the
 * CRS REs), 2 SFBC pairs (pdcch_reg_llr). */
static void reg_put(float *grid, int reg, int pci, const uint8_t *bits)
{
	int k[4], c = 0;
	for (int u = reg % NUSED; c < 4; u++)
		if (reg >= NUSED || u % 3 != pci % 3) k[c++] = u;
	sfbc_put(grid, 0, k[0], k[1], bits);
	sfbc_put(grid, 0, k[2], k[3], bits + 4);
}

static int dl1a_place(const struct enb_dl1a *s, int l, float *grid, int band)
{
	const struct enb_dl1a_grant *g = &s->g;
	const int pci = (int)s->pci;
	int placed = 0;

	if (l == 0 && g->pcfich && !band) {   /* PCFICH: 4 REGs of 4 data REs (CRS REs skipped), pairs in order */
		const int kbar = 6 * (pci % 100);
		int ks[16], m = 0;
		for (int r = 0; r < 4; r++) {
			const int k0 = (kbar + ((r * 50) / 2) * 6) % NUSED;
			for (int j = 0; j < 6; j++)
				if ((k0 + j) % 3 != pci % 3 && m < 16) ks[m++] = k0 + j;
		}
		for (int p = 0; p < 8; p++) sfbc_put(grid, 0, ks[2 * p], ks[2 * p + 1], s->pcfich + 4 * p);
		placed = 1;
	}
	if (l < g->cfi) {   /* PDCCH: REG 9 cce + i of the cell's order carries our bits 8i..8i+7 */
		const uint16_t *regs = cell_pdcch_regs[g->cfi - 1];
		for (int i = 0; i < 9 * g->agg && !band; i++) {
			if (regs[9 * g->cce + i] / NUSED != l) continue;
			reg_put(grid, regs[9 * g->cce + i], pci, s->pdcch + 8 * i);
			placed = 1;
		}
		return placed;
	}
	/* PDSCH: symbols cfi..13, the grant's subcarriers ascending, CRS (and in 0/5 the sync PRBs of 5/6) skipped,
	 * consecutive REs paired (pdsch_decode). */
	int bit = 0;
	for (int ll = g->cfi; ll <= l && bit < s->pdsch_e; ll++) {
		int first = -1;
		for (int sc = 0; sc < 12 * g->nprb && bit < s->pdsch_e; sc++) {
			const int k = 12 * g->rb_start + sc;
			if (sym_has_sync(s->sf, ll) && k >= 22 * 12 && k < 28 * 12) continue;
			if (sym_has_crs(ll) && k % 3 == pci % 3) continue;
			if (first < 0) { first = k; continue; }
			if (ll == l) { sfbc_put(grid, band, first, k, s->pdsch + bit); placed = 1; }
			bit += 4;
			first = -1;
		}
	}
	return placed;
}

int enb_dl1a_symbol(const struct enb_dl1a *s, int l, float *grid) { return dl1a_place(s, l, grid, 0); }

int enb_dl1a_band(const void *s, int l, float *band) { return dl1a_place(s, l, band, 1); }

/* ---- PHICH -------------------------------------------------------------------------------------------------- */

int enb_phich_prepare(struct enb_phich *p, uint32_t pci, int phich_res, int sf, int rb, int ack)
{
	uint16_t groups[13][3];
	struct lte_regs r = {.phich = groups};   /* cap 0: no PDCCH tables */
	if (!p || pci > 503 || sf < 0 || sf > 9 || rb < 0 || rb >= 50 ||
	    lte_regs_make((int)pci, 50, phich_res, false, &r) != 0)
		return -1;
	/* HI repeated 3 times, BPSK (1 -> -(1 + j)), times w (36.211 Table 6.9.1-2: +-1 for sequences 0..3, +-j for
	 * 4..7) and the scrambling chips; as bits, 1 = negative: x = w's sign ^ HI ^ c. QPSK bits: (x, x) for w = +-1,
	 * (!x, x) for w = +-j. */
	const int seq = rb / r.phich_groups % 8;
	uint8_t x[12];
	for (int i = 0; i < 12; i++) x[i] = (uint8_t)(parity7((unsigned)(seq & i & 3)) ^ (ack != 0));
	scramble(x, 12, (uint32_t)(sf + 1) * (2U * pci + 1U) * 512U + pci, 0);
	for (int i = 0; i < 12; i++) {
		p->bits[2 * i] = (uint8_t)(x[i] ^ (seq >= 4));
		p->bits[2 * i + 1] = x[i];
	}
	memcpy(p->reg, groups[rb % r.phich_groups], sizeof(p->reg));
	p->pci = pci;
	return 0;
}

int enb_phich_symbol(const struct enb_phich *p, int l, float *grid)
{
	if (l != 0) return 0;
	for (int i = 0; i < 3; i++) reg_put(grid, p->reg[i], (int)p->pci, p->bits + 8 * i);
	return 1;
}
