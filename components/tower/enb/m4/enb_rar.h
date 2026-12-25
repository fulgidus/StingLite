/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The tower's Random Access Response (Msg2): the MAC RAR PDU (36.321 6.1.5, 6.2.2-6.2.3), the Msg3 uplink grant
 * (36.213 6.2), the smallest DCI 1A transport block that holds the PDU, and the RAR's channels for RA-RNTI =
 * 1 + t_id (FDD), on enb_sib1.h's DCI 1A + PDSCH. Read back on the S3 UE by esp_sdr_rar_from_ra_capture +
 * esp_sdr_rar_parse_with_backoff (lte_phy) and checked by rach_schedule_msg3 (components/modem/lte_ue/
 * lte_ue_access.c). Portable C. */
#ifndef ENB_RAR_H_
#define ENB_RAR_H_

#include <stdint.h>

#include "enb_sib1.h"

struct enb_rar_entry {
	unsigned rapid;     /* 0..63 */
	unsigned ta;        /* timing advance, 0..2047 (the S3 UE accepts <= 1282) */
	uint32_t ul_grant;  /* 20 bits (enb_rar_ul_grant) */
	uint16_t tc_rnti;   /* temporary C-RNTI (the S3 UE accepts 0x000b..0xfff3) */
};

/* The Msg3 grant (36.213 6.2, N_UL_RB > 44: 10-bit RIV field): no hopping, rb_count PRBs from rb_start, I_MCS
 * 0..15, TPC 0..7 (3 = 0 dB), UL delay, CSI request. The S3 UE has Msg3 bits ready for 3 PRBs / MCS 0 and 4 PRBs /
 * MCS 5 (msg3_real_encode.c) and needs hopping and CSI off. -1 if a field does not fit. */
int32_t enb_rar_ul_grant(int nprb_ul, int rb_start, int rb_count, int mcs, int tpc, int ul_delay, int csi);

/* MAC PDU: optional backoff subheader (bi 0..15, < 0: none), one E/T/RAPID subheader per entry, then the 6-byte
 * MAC RARs; zero padding up to cap. Returns the PDU length before padding, or -1. */
int enb_rar_pdu(const struct enb_rar_entry *e, int n, int bi, uint8_t *out, int cap);

/* The smallest DCI 1A transport block (TBS, I_TBS, N_PRB^1A) that holds bytes; turbo K = TBS + 24 <= 512 (one code
 * block, the encoder's QPP range). 0, or -1. */
int enb_rar_tbs(int bytes, int *tbs, int *itbs, int *n1a);

/* RA-RNTI of a preamble in subframe t_id (FDD: f_id 0): 36.321 5.1.4. */
static inline uint16_t enb_ra_rnti(int prach_sf) { return (uint16_t)(1 + prach_sf); }

/* The RAR's channels in subframe sf: the PDU of n entries, RA-RNTI ra_rnti, on PRBs rb_start..+nprb at CCE cce
 * (L8), CFI 3; pcfich as in enb_dl1a_grant (0 when the subframe's SIB1 places it). 0, or -1. */
int enb_rar_prepare(struct enb_dl1a *s, uint32_t pci, int phich_res, int phich_ext, int sf, uint16_t ra_rnti,
		    const struct enb_rar_entry *e, int n, int rb_start, int nprb, int cce, int pcfich);

/* This tower's RAR (enb_m4.c): DCI at CCE 8 (the SI message holds CCE 0..7), PDSCH on PRBs 28..31, right of the centre
 * PRBs. */
#define ENB_RAR_CCE       8
#define ENB_RAR_RB_START  28
#define ENB_RAR_NPRB      4

#endif /* ENB_RAR_H_ */
