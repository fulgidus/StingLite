/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* See enb_sib2.h. UPER (X.691 unaligned PER) of 36.331's BCCH-DL-SCH-Message for a SystemInformation with one
 * entry, SIB2. Root fields only (every extension bit sent as 0). Constrained INTEGERs are written as
 * value - lower bound in the fewest bits that hold the range; ENUMERATEDs as their index; a SEQUENCE starts with
 * its extension bit (if it has "...") and then one presence bit per OPTIONAL field, in field order. The S3 UE's
 * reader is esp_sdr_sib2_parse (components/common/lte_phy/system_info.c); it stops after ul-CyclicPrefixLength. */

#include "enb_sib2.h"

#include <string.h>

/* ---- bit writer ------------------------------------------------------------------------------------------------ */

struct bitw {
	uint8_t *b;
	int pos, cap_bits;
	bool bad;                   /* a value its field cannot carry */
};

static void put_bits(struct bitw *w, unsigned v, int n)
{
	for (int i = n - 1; i >= 0; i--, w->pos++)
		if (w->pos < w->cap_bits && ((v >> i) & 1U)) w->b[w->pos / 8] |= (uint8_t)(0x80U >> (w->pos % 8));
}

/* INTEGER (lo..hi) in n bits. */
static void put_int(struct bitw *w, int v, int lo, int hi, int n)
{
	const bool ok = v >= lo && v <= hi;
	if (!ok) w->bad = true;
	put_bits(w, ok ? (unsigned)(v - lo) : 0U, n);
}

/* ENUMERATED: the index of v in values[0..count), in n bits. */
static void put_enum(struct bitw *w, int v, const int *values, int count, int n)
{
	for (int i = 0; i < count; i++)
		if (values[i] == v) {
			put_bits(w, (unsigned)i, n);
			return;
		}
	w->bad = true;
	put_bits(w, 0, n);
}

/* PUT_ENUM(w, value, bits, the ENUMERATED's values in ASN.1 order...) */
#define PUT_ENUM(w, v, n, ...) do { \
	static const int values_[] = {__VA_ARGS__}; \
	put_enum((w), (v), values_, (int)(sizeof(values_) / sizeof(values_[0])), (n)); \
} while (0)

/* ---- RadioResourceConfigCommonSIB ------------------------------------------------------------------------------ */

static void rach_config_common(struct bitw *w, const struct enb_sib2_info *in)
{
	const bool group_a = in->group_a_preambles != 0;
	put_bits(w, 0, 1);                  /* RACH-ConfigCommon extension bit */
	/* preambleInfo (no extension marker) */
	put_bits(w, group_a, 1);            /* preamblesGroupAConfig present */
	PUT_ENUM(w, in->ra_preambles, 4,    /* numberOfRA-Preambles n4..n64 */
		 4, 8, 12, 16, 20, 24, 28, 32, 36, 40, 44, 48, 52, 56, 60, 64);
	if (group_a) {                      /* preamblesGroupAConfig */
		if (in->group_a_preambles >= in->ra_preambles) w->bad = true;
		put_bits(w, 0, 1);          /* its extension bit */
		PUT_ENUM(w, in->group_a_preambles, 4,   /* sizeOfRA-PreamblesGroupA n4..n60 */
			 4, 8, 12, 16, 20, 24, 28, 32, 36, 40, 44, 48, 52, 56, 60);
		PUT_ENUM(w, in->msg_size_group_a, 2, 56, 144, 208, 256);   /* messageSizeGroupA b56..b256 */
		PUT_ENUM(w, in->msg_power_offset_group_b, 3,               /* messagePowerOffsetGroupB */
			 -1 /* minusinfinity */, 0, 5, 8, 10, 12, 15, 18);
	}
	/* powerRampingParameters */
	PUT_ENUM(w, in->power_ramping_db, 2, 0, 2, 4, 6);               /* powerRampingStep dB0..dB6 */
	PUT_ENUM(w, in->preamble_target_dbm, 4,                         /* preambleInitialReceivedTargetPower */
		 -120, -118, -116, -114, -112, -110, -108, -106, -104, -102, -100, -98, -96, -94, -92, -90);
	/* ra-SupervisionInfo */
	PUT_ENUM(w, in->preamble_trans_max, 4, 3, 4, 5, 6, 7, 8, 10, 20, 50, 100, 200);   /* preambleTransMax */
	PUT_ENUM(w, in->ra_response_window_sf, 3, 2, 3, 4, 5, 6, 7, 8, 10);              /* ra-ResponseWindowSize */
	PUT_ENUM(w, in->contention_timer_sf, 3, 8, 16, 24, 32, 40, 48, 56, 64); /* mac-ContentionResolutionTimer */
	put_int(w, in->max_harq_msg3_tx, 1, 8, 3);                                       /* maxHARQ-Msg3Tx */
}

static void radio_resource_config_common(struct bitw *w, const struct enb_sib2_info *in)
{
	put_bits(w, 0, 1);                  /* RadioResourceConfigCommonSIB extension bit */
	rach_config_common(w, in);          /* rach-ConfigCommon */

	/* bcch-Config */
	PUT_ENUM(w, in->modification_period_coeff, 2, 2, 4, 8, 16);    /* modificationPeriodCoeff */
	/* pcch-Config */
	PUT_ENUM(w, in->paging_cycle_rf, 2, 32, 64, 128, 256);         /* defaultPagingCycle */
	PUT_ENUM(w, in->nb_t32, 3, 128, 64, 32, 16, 8, 4, 2, 1);       /* nB fourT..oneThirtySecondT */

	/* prach-Config (PRACH-ConfigSIB) */
	put_int(w, in->root_sequence_index, 0, 837, 10);               /* rootSequenceIndex */
	put_int(w, in->prach_config_index, 0, 63, 6);                  /* prach-ConfigInfo: prach-ConfigIndex */
	put_bits(w, in->high_speed, 1);                                /*   highSpeedFlag */
	put_int(w, in->zero_correlation_zone, 0, 15, 4);               /*   zeroCorrelationZoneConfig */
	put_int(w, in->prach_freq_offset, 0, 94, 7);                   /*   prach-FreqOffset */

	/* pdsch-ConfigCommon */
	put_int(w, in->reference_signal_power_dbm, -60, 50, 7);        /* referenceSignalPower */
	put_int(w, in->p_b, 0, 3, 2);                                  /* p-b */

	/* pusch-ConfigCommon: pusch-ConfigBasic */
	put_int(w, in->n_sb, 1, 4, 2);                                 /* n-SB */
	put_bits(w, in->hopping_intra_and_inter, 1);                   /* hoppingMode */
	put_int(w, in->pusch_hopping_offset, 0, 98, 7);                /* pusch-HoppingOffset */
	put_bits(w, in->enable_64qam, 1);                              /* enable64QAM */
	/* pusch-ConfigCommon: ul-ReferenceSignalsPUSCH */
	put_bits(w, in->group_hopping, 1);                             /* groupHoppingEnabled */
	put_int(w, in->group_assignment_pusch, 0, 29, 5);              /* groupAssignmentPUSCH */
	put_bits(w, in->sequence_hopping, 1);                          /* sequenceHoppingEnabled */
	put_int(w, in->pusch_cyclic_shift, 0, 7, 3);                   /* cyclicShift */

	/* pucch-ConfigCommon */
	put_int(w, in->delta_pucch_shift, 1, 3, 2);                    /* deltaPUCCH-Shift ds1..ds3 */
	put_int(w, in->n_rb_cqi, 0, 98, 7);                            /* nRB-CQI */
	put_int(w, in->n_cs_an, 0, 7, 3);                              /* nCS-AN */
	put_int(w, in->n1_pucch_an, 0, 2047, 11);                      /* n1PUCCH-AN */

	/* soundingRS-UL-ConfigCommon: CHOICE release (NULL) */
	put_bits(w, 0, 1);

	/* uplinkPowerControlCommon */
	put_int(w, in->p0_nominal_pusch, -126, 24, 8);                 /* p0-NominalPUSCH */
	PUT_ENUM(w, in->alpha_x10, 3, 0, 4, 5, 6, 7, 8, 9, 10);        /* alpha al0..al1 */
	put_int(w, in->p0_nominal_pucch, -127, -96, 5);                /* p0-NominalPUCCH */
	/* deltaFList-PUCCH */
	PUT_ENUM(w, in->delta_f_pucch_1, 2, -2, 0, 2);                 /* deltaF-PUCCH-Format1 */
	PUT_ENUM(w, in->delta_f_pucch_1b, 2, 1, 3, 5);                 /* deltaF-PUCCH-Format1b */
	PUT_ENUM(w, in->delta_f_pucch_2, 2, -2, 0, 1, 2);              /* deltaF-PUCCH-Format2 */
	PUT_ENUM(w, in->delta_f_pucch_2a, 2, -2, 0, 2);                /* deltaF-PUCCH-Format2a */
	PUT_ENUM(w, in->delta_f_pucch_2b, 2, -2, 0, 2);                /* deltaF-PUCCH-Format2b */
	put_int(w, in->delta_preamble_msg3, -1, 6, 3);                 /* deltaPreambleMsg3 */

	put_bits(w, in->extended_ul_cp, 1);                            /* ul-CyclicPrefixLength len1 / len2 */
}

/* ---- BCCH-DL-SCH-Message ---------------------------------------------------------------------------------------- */

int enb_sib2_message(const struct enb_sib2_info *in, uint8_t *out, int cap_bytes)
{
	if (!in || !out || cap_bytes <= 0) return -1;
	memset(out, 0, (size_t)cap_bytes);
	struct bitw w = {.b = out, .cap_bits = 8 * cap_bytes};

	put_bits(&w, 0, 1);                 /* BCCH-DL-SCH-MessageType: c1 */
	put_bits(&w, 0, 1);                 /* c1: systemInformation */
	put_bits(&w, 0, 1);                 /* criticalExtensions: systemInformation-r8 */
	put_bits(&w, 0, 1);                 /* SystemInformation-r8-IEs: nonCriticalExtension absent */
	put_bits(&w, 0, 5);                 /* sib-TypeAndInfo: SIZE (1..maxSIB = 32), 1 entry */
	put_bits(&w, 0, 1);                 /* sib-TypeAndInfo entry: extension bit (a root alternative) */
	put_bits(&w, 0, 4);                 /* sib2 (alternative 0 of sib2..sib11) */

	/* SystemInformationBlockType2 */
	put_bits(&w, 0, 1);                 /* extension bit */
	put_bits(&w, 0, 1);                 /* ac-BarringInfo absent */
	put_bits(&w, in->mbsfn_sf_mask != 0, 1);   /* mbsfn-SubframeConfigList present */
	radio_resource_config_common(&w, in);  /* radioResourceConfigCommon */

	/* ue-TimersAndConstants */
	put_bits(&w, 0, 1);                 /* extension bit */
	PUT_ENUM(&w, in->t300_ms, 3, 100, 200, 300, 400, 600, 1000, 1500, 2000);       /* t300 */
	PUT_ENUM(&w, in->t301_ms, 3, 100, 200, 300, 400, 600, 1000, 1500, 2000);       /* t301 */
	PUT_ENUM(&w, in->t310_ms, 3, 0, 50, 100, 200, 500, 1000, 2000);                /* t310 */
	PUT_ENUM(&w, in->n310, 3, 1, 2, 3, 4, 6, 8, 10, 20);                           /* n310 */
	PUT_ENUM(&w, in->t311_ms, 3, 1000, 3000, 5000, 10000, 15000, 20000, 30000);    /* t311 */
	PUT_ENUM(&w, in->n311, 3, 1, 2, 3, 4, 5, 6, 8, 10);                            /* n311 */

	/* freqInfo (no extension marker) */
	put_bits(&w, in->ul_earfcn >= 0, 1);        /* ul-CarrierFreq present */
	put_bits(&w, in->ul_bandwidth_prb != 0, 1); /* ul-Bandwidth present */
	if (in->ul_earfcn >= 0) put_int(&w, in->ul_earfcn, 0, 65535, 16);     /* ul-CarrierFreq (ARFCN-ValueEUTRA) */
	if (in->ul_bandwidth_prb != 0) PUT_ENUM(&w, in->ul_bandwidth_prb, 3, 6, 15, 25, 50, 75, 100);   /* n6..n100 */
	put_int(&w, in->additional_spectrum_emission, 1, 32, 5);              /* additionalSpectrumEmission */

	/* mbsfn-SubframeConfigList: one MBSFN-SubframeConfig (no extension marker), every frame, oneFrame bitmap */
	if (in->mbsfn_sf_mask != 0) {
		if (in->mbsfn_sf_mask < 0 || in->mbsfn_sf_mask > 0x3f) w.bad = true;
		put_bits(&w, 0, 3);         /* SEQUENCE (SIZE (1..maxMBSFN-Allocations = 8)) OF: 1 entry */
		put_bits(&w, 0, 3);         /* radioframeAllocationPeriod n1 */
		put_bits(&w, 0, 3);         /* radioframeAllocationOffset 0 */
		put_bits(&w, 0, 1);         /* subframeAllocation: oneFrame */
		put_bits(&w, (uint32_t)in->mbsfn_sf_mask & 0x3fU, 6);   /* BIT STRING (SIZE (6)): SF 1, 2, 3, 6, 7, 8 */
	}

	/* timeAlignmentTimerCommon: sf500..sf10240, infinity */
	PUT_ENUM(&w, in->time_alignment_sf, 3, 500, 750, 1280, 1920, 2560, 5120, 10240, 0 /* infinity */);

	return w.bad || w.pos > w.cap_bits ? -1 : w.pos;
}
