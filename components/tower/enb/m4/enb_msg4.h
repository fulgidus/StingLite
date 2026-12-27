/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The tower's Msg4, M4 step 4 -- contention resolution and RRCConnectionSetup for the UE whose Msg3 enb_pusch
 * decoded.
 *  - enb_rrc_setup_message: the DL-CCCH RRCConnectionSetup (36.331 r8, UPER): SRB1 with the default RLC and logical
 *    channel configs, the default MAC main config, and a physicalConfigDedicated with schedulingRequestConfig only.
 *    Every other field is absent, so the UE keeps the default physical configuration it took at connection
 *    establishment (36.331 9.2.4: no CQI, no SRS, antennaInfo default = TM2 on this 2-port cell).
 *  - enb_msg4_pdu: the MAC PDU (36.321 6.1.2, 6.1.3.4): UE Contention Resolution Identity CE (LCID 11100), the CCCH
 *    SDU (LCID 00000), padding.
 *  - enb_msg4_pdsch: its PDSCH, for the DCI 1A that enb_m4.c prepared; enb_dl1a_band places it in the centre band.
 * Read back on the S3 UE by esp_sdr_msg4_from_capture, esp_sdr_msg4_matches_request and esp_sdr_msg4_setup_request
 * (lte_phy), as rach_handle_msg4 does (components/modem/lte_ue/lte_ue_access.c). Portable C. */
#ifndef ENB_MSG4_H_
#define ENB_MSG4_H_

#include <stdint.h>

#include "enb_rar.h"

struct enb_rrc_setup {
	int transaction;     /* rrc-TransactionIdentifier 0..3 */
	int sr_resource;     /* sr-PUCCH-ResourceIndex 0..2047 (enb_rrc_sr) */
	int sr_index;        /* sr-ConfigIndex 0..155 (enb_rrc_sr) */
	int dsr_trans_max;   /* dsr-TransMax: 4, 8, 16, 32, 64 */
};

#define ENB_RRC_SETUP_BYTES 8   /* the message is 59 bits */

/* The SR of UE number ue (0..): PUCCH format 1 resources below n1PUCCH-AN (SIB2) are never a dynamic HARQ-ACK
 * resource (n1PUCCH-AN + the DCI's first CCE, 36.213 10.1), so the SR takes n1PUCCH-AN - 1 - ue; its occasions are
 * every period_ms (5, 10, 20, 40, 80) at subframe offset (0..period_ms - 1), 36.213 Table 10.1.5-1. The S3 UE needs
 * period 5 or 10 (I_SR <= 14). The tower hears subframe 1 every frame (the PRACH capture, enb_m4): period 10,
 * offset 1 (I_SR 6). 0, or -1 if there is no such resource or occasion. */
int enb_rrc_sr(int n1_pucch_an, int ue, int period_ms, int offset, struct enb_rrc_setup *r);

/* Encode the DL-CCCH-Message into out. Its length in bytes (ENB_RRC_SETUP_BYTES), or -1 (a field out of range). */
int enb_rrc_setup_message(const struct enb_rrc_setup *r, uint8_t out[ENB_RRC_SETUP_BYTES]);

/* The Msg4 MAC PDU of len bytes (the TBS): identity = the first 6 bytes of the Msg3 CCCH SDU (with this tower's 56-bit
 * Msg3 grant the Msg3 PDU is 00 + that SDU: enb_pusch's PDU + 1), then the n-byte CCCH SDU. 1 or 2 spare bytes go
 * as padding subheaders in front, more as a padding subheader at the end (the SDU then takes a length field). 0 or
 * -1. */
int enb_msg4_pdu(const uint8_t identity[6], const uint8_t *sdu, int n, uint8_t *out, int len);

/* Re-encode only the PDSCH of a prepared s for another UE (identity, r), with ENB_DL1A_WORK bytes of scratch. */
int enb_msg4_pdsch(struct enb_dl1a *s, const uint8_t identity[6], const struct enb_rrc_setup *r, void *work);

/* Where this tower sends Msg4: subframe 5, DCI at CCE 8 L8 (SIB1 holds CCE 0..7: the common search space's other L8
 * candidate), PDSCH on the 6 centre PRBs 22..27 (I_MCS 0, TBS 152; no PBCH in subframe 5, the PSS/SSS symbols 5 and 6
 * skipped), clear of SIB1 (PRBs 0..3). The centre PRBs make the PDSCH a 72-subcarrier overlay (enb_live_*, as the live
 * PBCH) mixed into the stored subframe 5 only in the frames it is due; the DCI is stored in every frame (one TC-RNTI
 * for every RAR entry: one DCI). Its symbols 3..11 (12 and 13 are cut: enb_m4's single-subframe bursts), 5 and 6
 * silent: ENB_MSG4_LIVE_*. The UE ACKs on PUCCH n1PUCCH-AN + 8 in subframe 9. */
#define ENB_MSG4_SF        5
#define ENB_MSG4_CCE       8
#define ENB_MSG4_RB_START  22
#define ENB_MSG4_NPRB      6
#define ENB_MSG4_LIVE_L0   3
#define ENB_MSG4_LIVE_N    9
#define ENB_MSG4_LIVE_MASK 0x1ffU   /* all: in 5 and 6 the blocks beside the sync signals' six */

#endif /* ENB_MSG4_H_ */
