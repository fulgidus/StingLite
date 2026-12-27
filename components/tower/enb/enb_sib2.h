/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* eNB SIB2: the BCCH-DL-SCH SystemInformation message (36.331, UPER) that carries SystemInformationBlockType2,
 * the only SIB of the one SI message SIB1 schedules (si-Periodicity rf16, si-WindowLength ms10, no
 * sib-MappingInfo). Read back on the S3 UE by esp_sdr_sib2_parse (components/common/lte_phy/system_info.c),
 * which the default values below satisfy (components/modem/phy10/phy10_rach.c, rach_apply_system_info). */
#ifndef ENB_SIB2_H_
#define ENB_SIB2_H_

#include <stdbool.h>
#include <stdint.h>

/* What SIB2 advertises, in natural units; enb_sib2_message maps each to its ASN.1 code and rejects (-1) a value
 * the field cannot carry. ac-BarringInfo and mbsfn-SubframeConfigList are never sent. */
struct enb_sib2_info {
	/* mbsfn-SubframeConfigList: oneFrame bitmap of MBSFN subframes in every frame, leftmost (bit 5) = SF1, then
	 * SF2, 3, 6, 7, 8 (bit 0). 0 = no list. Those subframes then carry CRS and PCFICH in symbol 0 only. */
	int mbsfn_sf_mask;
	/* rach-ConfigCommon */
	int ra_preambles;           /* numberOfRA-Preambles: 4..64, step 4 */
	int group_a_preambles;      /* sizeOfRA-PreamblesGroupA: 4..60 step 4 (< ra_preambles), 0 = no group B */
	int msg_size_group_a;       /* messageSizeGroupA (bits): 56, 144, 208, 256 (with group A only) */
	int msg_power_offset_group_b; /* messagePowerOffsetGroupB (dB): -1 (minusinfinity), 0, 5, 8, 10, 12, 15, 18 */
	int power_ramping_db;       /* powerRampingStep: 0, 2, 4, 6 */
	int preamble_target_dbm;    /* preambleInitialReceivedTargetPower: -120..-90, step 2 */
	int preamble_trans_max;     /* preambleTransMax: 3, 4, 5, 6, 7, 8, 10, 20, 50, 100, 200 */
	int ra_response_window_sf;  /* ra-ResponseWindowSize: 2..8, 10 */
	int contention_timer_sf;    /* mac-ContentionResolutionTimer: 8..64, step 8 */
	int max_harq_msg3_tx;       /* maxHARQ-Msg3Tx: 1..8 */
	/* bcch-Config, pcch-Config */
	int modification_period_coeff; /* modificationPeriodCoeff: 2, 4, 8, 16 */
	int paging_cycle_rf;        /* defaultPagingCycle (radio frames): 32, 64, 128, 256 */
	int nb_t32;                 /* nB in 1/32 T: 128 (fourT), 64, 32 (oneT), 16, 8, 4, 2, 1 (oneThirtySecondT) */
	/* prach-Config */
	int root_sequence_index;    /* rootSequenceIndex: 0..837 */
	int prach_config_index;     /* prach-ConfigIndex: 0..63 */
	bool high_speed;            /* highSpeedFlag */
	int zero_correlation_zone;  /* zeroCorrelationZoneConfig: 0..15 */
	int prach_freq_offset;      /* prach-FreqOffset (PRB): 0..94 */
	/* pdsch-ConfigCommon */
	int reference_signal_power_dbm; /* referenceSignalPower (CRS EPRE): -60..50 */
	int p_b;                    /* p-b: 0..3 */
	/* pusch-ConfigCommon */
	int n_sb;                   /* n-SB: 1..4 */
	bool hopping_intra_and_inter; /* hoppingMode: false interSubFrame, true intraAndInterSubFrame */
	int pusch_hopping_offset;   /* pusch-HoppingOffset: 0..98 */
	bool enable_64qam;          /* enable64QAM */
	bool group_hopping;         /* ul-ReferenceSignalsPUSCH groupHoppingEnabled */
	int group_assignment_pusch; /* groupAssignmentPUSCH: 0..29 */
	bool sequence_hopping;      /* sequenceHoppingEnabled */
	int pusch_cyclic_shift;     /* cyclicShift: 0..7 */
	/* pucch-ConfigCommon */
	int delta_pucch_shift;      /* deltaPUCCH-Shift: 1..3 */
	int n_rb_cqi;               /* nRB-CQI: 0..98 */
	int n_cs_an;                /* nCS-AN: 0..7 */
	int n1_pucch_an;            /* n1PUCCH-AN: 0..2047 */
	/* uplinkPowerControlCommon */
	int p0_nominal_pusch;       /* p0-NominalPUSCH (dBm): -126..24 */
	int alpha_x10;              /* alpha x 10: 0, 4, 5, 6, 7, 8, 9, 10 */
	int p0_nominal_pucch;       /* p0-NominalPUCCH (dBm): -127..-96 */
	int delta_f_pucch_1;        /* deltaF-PUCCH-Format1 (dB): -2, 0, 2 */
	int delta_f_pucch_1b;       /* deltaF-PUCCH-Format1b: 1, 3, 5 */
	int delta_f_pucch_2;        /* deltaF-PUCCH-Format2: -2, 0, 1, 2 */
	int delta_f_pucch_2a;       /* deltaF-PUCCH-Format2a: -2, 0, 2 */
	int delta_f_pucch_2b;       /* deltaF-PUCCH-Format2b: -2, 0, 2 */
	int delta_preamble_msg3;    /* deltaPreambleMsg3 (x2 dB): -1..6 */
	bool extended_ul_cp;        /* ul-CyclicPrefixLength: false len1 (normal), true len2 */
	/* ue-TimersAndConstants */
	int t300_ms, t301_ms;       /* 100, 200, 300, 400, 600, 1000, 1500, 2000 */
	int t310_ms;                /* 0, 50, 100, 200, 500, 1000, 2000 */
	int n310;                   /* 1, 2, 3, 4, 6, 8, 10, 20 */
	int t311_ms;                /* 1000, 3000, 5000, 10000, 15000, 20000, 30000 */
	int n311;                   /* 1, 2, 3, 4, 5, 6, 8, 10 */
	/* freqInfo */
	int ul_earfcn;              /* ul-CarrierFreq: 0..65535, -1 = absent (the band's default duplex spacing) */
	int ul_bandwidth_prb;       /* ul-Bandwidth: 6, 15, 25, 50, 75, 100, 0 = absent (as the downlink) */
	int additional_spectrum_emission; /* 1..32 */
	int time_alignment_sf;      /* timeAlignmentTimerCommon: 500, 750, 1280, 1920, 2560, 5120, 10240, 0 = infinity */
};

/* This tower's SIB2: srsRAN's sib.conf.example cell (as the S3 UE's pre-SIB2 defaults in lte_ue_api.c and
 * docs/getting-started.md), with these changes:
 *  - maxHARQ-Msg3Tx 5 (srsRAN 4): the UE's own default; it needs more than rach_msg3_retry (2).
 *  - ue-TimersAndConstants lenient (t301 1000, t310 2000, n310 20; srsRAN 100 / 200 / 1): the tower sends few
 *    subframes, so a connected UE must not declare radio link failure quickly.
 *  - ul-CarrierFreq absent: the UE derives the uplink from the band's default duplex spacing (band 1: DL - 190
 *    MHz). This keeps SIB2 free of the carrier, so the one downlink constant (app_main TOWER_DL_MHZ) sets it all,
 *    and a commercial UE picks the right uplink whatever the centre is. ul-Bandwidth absent (= 50 PRB).
 * The S3 UE requires (rach_apply_system_info): prach-ConfigIndex 0..15, no high speed, normal UL CP,
 * prach-FreqOffset <= 44, all ul-ReferenceSignalsPUSCH fields 0, maxHARQ-Msg3Tx > 2; its RAPID (default 10)
 * must be below the group A size (all 52 here). prach-ConfigIndex 3 (format 0, subframe 1, any frame) is also
 * the UE's default, and needs no SFN (the tower pins SFN 0; indexes 0..2 and 15 use only even frames).
 * Root 128 / zone 5: any value works on the S3 UE (it makes its preamble for the cell). PRACH at PRBs 4..9,
 * clear of PUCCH (PRBs 0..1 and 48..49 with nRB-CQI 1, n1PUCCH-AN 12, deltaShift 1).
 * referenceSignalPower / target power: found with phones on the cable, at TX gain 14 (2 dB a step). The S3 UE ignores them; a commercial
 * UE sets its PRACH and PUSCH power from them (path loss = referenceSignalPower - RSRP), so calibrate against
 * the tower's real CRS EPRE before trusting uplink power. p0-NominalPUSCH -61, not srsRAN's -75: a phone heard at
 * its first preamble (no power ramp to carry over) sent its granted blocks at -2 dB per RE, 18 dB below one that
 * had ramped up. timeAlignmentTimerCommon infinity: the tower sends no
 * timing advance commands. */
#define ENB_SIB2_INFO_DEFAULT { \
	.mbsfn_sf_mask = 0x3f, \
	.ra_preambles = 52, .group_a_preambles = 0, .msg_size_group_a = 56, .msg_power_offset_group_b = -1, \
	.power_ramping_db = 6, .preamble_target_dbm = -112, .preamble_trans_max = 10, \
	.ra_response_window_sf = 10, .contention_timer_sf = 64, .max_harq_msg3_tx = 5, \
	.modification_period_coeff = 16, .paging_cycle_rf = 32, .nb_t32 = 32, \
	.root_sequence_index = 128, .prach_config_index = 3, .high_speed = false, .zero_correlation_zone = 5, \
	.prach_freq_offset = 4, \
	.reference_signal_power_dbm = 9, .p_b = 1, \
	.n_sb = 1, .hopping_intra_and_inter = false, .pusch_hopping_offset = 2, .enable_64qam = false, \
	.group_hopping = false, .group_assignment_pusch = 0, .sequence_hopping = false, .pusch_cyclic_shift = 0, \
	.delta_pucch_shift = 1, .n_rb_cqi = 1, .n_cs_an = 0, .n1_pucch_an = 12, \
	.p0_nominal_pusch = -81, .alpha_x10 = 7, .p0_nominal_pucch = -96, \
	.delta_f_pucch_1 = 0, .delta_f_pucch_1b = 3, .delta_f_pucch_2 = 1, .delta_f_pucch_2a = 2, \
	.delta_f_pucch_2b = 2, .delta_preamble_msg3 = 6, .extended_ul_cp = false, \
	.t300_ms = 2000, .t301_ms = 1000, .t310_ms = 2000, .n310 = 20, .t311_ms = 10000, .n311 = 1, \
	.ul_earfcn = -1, .ul_bandwidth_prb = 0, .additional_spectrum_emission = 1, \
	.time_alignment_sf = 0, \
}

/* The default message is 207 bits (26 bytes; 191 without the MBSFN list) now that ul-CarrierFreq is absent (it
 * was 223 with the 16-bit carrier). TBS 224 (I_TBS 5 with N_PRB^1A 3, TPC LSB 1; K = 248, one valid turbo code
 * block) is kept for a fixed DCI and holds it with margin; on 4 PRBs at CFI 3 outside the sync PRBs that is
 * E = 960 coded bits, code rate 0.22. Adding ul-CarrierFreq (+16) and group A (+10) still fits TBS 224. */
#define ENB_SIB2_ITBS 5
#define ENB_SIB2_N1A  3
#define ENB_SIB2_TBS  224           /* 36.213 Table 7.1.7.2.1-1, I_TBS 5, N_PRB 3 */

/* Write the BCCH-DL-SCH SystemInformation message (systemInformation-r8, one sib-TypeAndInfo entry: sib2) into
 * out[0..cap_bytes), zero padded. Returns its length in bits (before octet padding), or -1 if a field value is
 * not representable or the message does not fit in cap_bytes. */
int enb_sib2_message(const struct enb_sib2_info *info, uint8_t *out, int cap_bytes);

#endif /* ENB_SIB2_H_ */
