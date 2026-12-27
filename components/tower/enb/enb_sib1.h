/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* eNB downlink channels: DCI format 1A on the PDCCH common search space with its PDSCH (CRC24A, turbo, rate match,
 * scramble, QPSK, SFBC) for SI messages, the RAR and Msg4, the PCFICH, the PHICH, plus the SystemInformationBlockType1
 * message itself (UPER). Each step is the exact inverse of the UE decoder in components/common/lte_phy/dl_rar.c
 * (esp_sdr_si_from_capture: pcfich_from_grid, pdcch_dl_grant, decode_localized_1a, pdsch_decode). 2-port cell
 * on one antenna (ports summed, as enb_grid's PBCH), 50 PRB, FDD, normal CP. */
#ifndef ENB_SIB1_H_
#define ENB_SIB1_H_

#include <stdint.h>

/* What the cell advertises in SIB1. */
struct enb_sib1_info {
	int mcc, mnc, mnc_digits;   /* PLMN, e.g. 001 / 01 / 2 */
	unsigned tac;               /* 16 bits */
	unsigned cell_id;           /* 28 bits */
	int band;                   /* freqBandIndicator, 1..64 */
	unsigned value_tag;         /* systemInfoValueTag, 0..31: changes whenever another SIB does */
};

/* The fixed grant of every SI message this tower sends: PDSCH on PRBs 0..3 (clear of the central sync PRBs), CFI 3,
 * DCI 1A at CCE 0 with aggregation 8 (common search space). The TBS (and so I_TBS / N_PRB^1A) is per message. */
#define ENB_SI_CFI      3
#define ENB_SI_RB_START 0
#define ENB_SI_NPRB     4
#define ENB_SI_AGG      8
#define ENB_SI_TBS_MAX  488

/* SIB1: TBS 176 = 36.213 Table 7.1.7.2.1-1, I_TBS 3, N_PRB^1A 3 (format 1A with SI-RNTI: MCS field = I_TBS). */
#define ENB_SIB1_ITBS     3
#define ENB_SIB1_N1A      3
#define ENB_SIB1_TBS      176

/* One DCI 1A (localized, common search space) and its PDSCH, for a common RNTI (SI-RNTI, RA-RNTI 1..10) or a
 * C-RNTI / TC-RNTI (QPSK), at any CCE of the common search space, on any PRBs, PCFICH optional (one per subframe). */
struct enb_dl1a_grant {
	uint16_t rnti;      /* 0xffff SI-RNTI, 1..10 RA-RNTI, 0x000b..0xfff3 C-RNTI / TC-RNTI */
	int rb_start, nprb; /* PDSCH PRBs; not the PBCH PRBs 22..27 in subframe 0 (in 0 and 5 the sync symbols are skipped) */
	int cce, agg;       /* PDCCH: first CCE and aggregation (4 or 8; common search space: cce + agg <= 16) */
	int cfi;            /* control symbols 1..3 (every DCI of the subframe must agree) */
	int itbs, n1a;      /* DCI MCS field (= I_TBS for these RNTIs) and the N_PRB^1A column (2 or 3, TPC LSB);
			     * C-RNTI: I_MCS 0..9 (QPSK, = I_TBS, TBS at N_PRB = nprb <= 10, or 6 at 12), n1a unused */
	int pcfich;         /* 1: this one places the subframe's PCFICH */
	int harq, ndi, tpc; /* C-RNTI only (36.212 5.3.3.1.3): HARQ process 0..7, NDI, TPC for PUCCH 0..3 (1: 0 dB) */
	int rv;             /* redundancy version 0..3 (DCI field and PDSCH rate matching) */
	int ul;             /* 1: DCI 0 instead (C-RNTI): the PUSCH on rb_start, nprb of 50 UL PRBs, I_MCS = itbs (0..28),
			     * ndi, tpc (PUSCH), cyclic shift 0, no hopping, no CQI request; no PDSCH (msg unused) */
};

#define ENB_DL1A_TBS_MAX 1224   /* 12 PRBs, I_TBS 6 */
#define ENB_DL1A_E_MAX 2016   /* coded bits: 12 PRBs at CFI 3 but for symbols 12 and 13; up to 8 whole */
#define ENB_DL1A_WORK  7752   /* enb_dl1a_pdsch scratch bytes */
#define ENB_LIVE_SC    144    /* the centre subcarriers of a live overlay (enb_pbch_live.h) */

/* Precomputed channels (scrambled coded bits, one byte a bit), placed per OFDM symbol by enb_dl1a_symbol. */
struct enb_dl1a {
	uint32_t pci;
	int sf;
	struct enb_dl1a_grant g;
	uint8_t pcfich[32];
	uint8_t pdcch[72 * 8];
	uint8_t pdsch[ENB_DL1A_E_MAX];
	int pdsch_e;
};

/* RIV of a localized allocation (36.213 7.1.6.3 / 8.1.1), len PRBs from rb_start of n; -1 if it does not fit. */
int enb_riv(int n, int rb_start, int len);

/* The TBS of g (36.213 7.1.7: common RNTIs at N_PRB^1A, C-RNTI at nprb), or -1 if not in the tables here. */
int enb_dl1a_tbs(const struct enb_dl1a_grant *g);

/* The coded, scrambled bits of the subframe's PCFICH and of g's PDCCH (72 agg of them) alone, once the cell's REG tables
 * are made (esp_sdr_cell_regs_build). 0, or -1 (bad argument). */
int enb_dl1a_pdcch(const struct enb_dl1a_grant *g, uint32_t pci, int sf, uint8_t pcfich[32], uint8_t pdcch[72 * 8]);

/* Build the channels of msg (tbs bits, = enb_dl1a_tbs(g)) in subframe sf for the cell (pci, the MIB's PHICH
 * config). Every step is the exact inverse of the UE decoder (dl_rar.c). 0, or -1 (bad argument). */
int enb_dl1a_prepare(struct enb_dl1a *s, uint32_t pci, int phich_res, int phich_ext, int sf, const uint8_t *msg,
		     int tbs, const struct enb_dl1a_grant *g);

/* Re-encode only the PDSCH of a prepared s for another msg of the same TBS, with ENB_DL1A_WORK bytes of scratch
 * (no large stack). 0, or -1. */
int enb_dl1a_pdsch(struct enb_dl1a *s, const uint8_t *msg, int tbs, void *work);

/* Add symbol l (0..13) of the PCFICH (if g.pcfich), PDCCH and PDSCH to grid[2 * 1024] (interleaved float I,Q;
 * added, not cleared). CRS and PSS/SSS are not added here. Returns nonzero if anything was placed. */
int enb_dl1a_symbol(const struct enb_dl1a *s, int l, float *grid);

/* The PDSCH REs of symbol l inside the centre subcarriers, added to band[2 * ENB_LIVE_SC] (used subcarriers 228..371,
 * enb_pbch_live's band; s: a struct enb_dl1a, as an enb_live_set fill). Nonzero if anything was placed. */
int enb_dl1a_band(const void *s, int l, float *band);

/* An SI message: SI-RNTI, the fixed grant above, TBS from I_TBS and the N_PRB^1A column n1a. 0, or -1. */
int enb_si_prepare(struct enb_dl1a *s, uint32_t pci, int phich_res, int phich_ext, int sf, const uint8_t *msg,
		   int tbs, int itbs, int n1a);

/* Encode the SIB1 message into out (ENB_SIB1_TBS / 8 bytes, zero padded). Returns the message length in bits,
 * or -1 if it does not fit. */
int enb_sib1_message(const struct enb_sib1_info *info, uint8_t out[ENB_SIB1_TBS / 8]);

/* enb_si_prepare for SIB1 in subframe 5. */
int enb_sib1_prepare(struct enb_dl1a *s, const struct enb_sib1_info *info, uint32_t pci, int phich_res,
		     int phich_ext);

/* HARQ indicator (36.211 6.9, FDD, normal duration) for a PUSCH whose lowest PRB is rb, n_DMRS 0: group
 * rb mod N_group, orthogonal sequence (rb / N_group) mod 8, in subframe sf (PUSCH + 4), as the UE's
 * esp_sdr_phich_ack reads it. */
struct enb_phich {
	uint32_t pci;
	uint16_t reg[3];    /* the group's REGs, all in symbol 0 */
	uint8_t bits[24];   /* 12 QPSK symbols */
};

/* ack: 1 ACK, 0 NACK. 0, or -1. */
int enb_phich_prepare(struct enb_phich *p, uint32_t pci, int phich_res, int sf, int rb, int ack);

/* Add symbol l of the PHICH to grid (as enb_dl1a_symbol); nonzero if anything was placed (l = 0). */
int enb_phich_symbol(const struct enb_phich *p, int l, float *grid);

#endif /* ENB_SIB1_H_ */
