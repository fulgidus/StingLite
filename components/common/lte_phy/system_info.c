/* SPDX-License-Identifier: AGPL-3.0-or-later */
#include <errno.h>
#include <esp_sdr/dl_decode.h>
#include "lte_phy_internal.h"

static unsigned read_digits(struct rrc_bits *in, unsigned count)
{
	unsigned value = 0;
	for (unsigned i = 0; i < count; i++) value = 10 * value + rrc_read(in, 4);
	return value;
}

/* A normally small non-negative whole number (X.691 11.4): 0 + 6 bits, or 1 + length + octets. Used
 * for an extension addition of an extensible ENUMERATED (a SIB-Type outside the R8 root list:
 * sibType12 and newer, e.g. SIB19). 0 and -EBADMSG when the bits run out or the length is not
 * plausible. */
static unsigned norm_small(struct rrc_bits *in, int *rc)
{
	if (!rrc_read(in, 1)) return rrc_read(in, 6);
	const unsigned len = rrc_read(in, 8);
	if ((len & 0x80) || len > (in->bits - in->pos) / 8) { *rc = -EBADMSG; return 0; }
	unsigned v = 0;
	for (unsigned i = 0; i < len; i++) v = (v << 8) | rrc_read(in, 8);
	return v;
}

int esp_sdr_sib1_parse(const uint8_t *sib1, int size, struct esp_sdr_sib1_cell *out)
{
	static const uint8_t windows[] = {1, 2, 5, 10, 15, 20, 40};
	if (!sib1 || !out || size <= 0 || (size_t)size > SIZE_MAX / 8) return -EINVAL;
	*out = (struct esp_sdr_sib1_cell){0};
	struct rrc_bits in = {.bytes = sib1, .bits = (size_t)size * 8};
	if (rrc_read(&in, 2) != 1) return -ENOMSG;
	unsigned fields = rrc_read(&in, 3);
	bool csg = rrc_read(&in, 1);
	struct esp_sdr_sib1_cell cell = {.nplmn = rrc_read(&in, 3) + 1, .tdd = (fields & 2) != 0};
	if (cell.nplmn > 6) return -EBADMSG;
	for (int i = 0; i < cell.nplmn; i++) {
		int mcc = -1;
		if (rrc_read(&in, 1)) mcc = read_digits(&in, 3);
		int digits = rrc_read(&in, 1) + 2;
		int mnc = read_digits(&in, digits);
		rrc_read(&in, 1); /* cellReservedForOperatorUse */
		if (i == 0) {
			cell.mcc = mcc;
			cell.mnc = mnc;
			cell.mnc_digits = digits;
		}
	}
	rrc_read(&in, 16 + 28); /* trackingAreaCode, cellIdentity */
	cell.barred = rrc_read(&in, 1) == 0;
	rrc_read(&in, 2); /* intraFreqReselection and csg-Indication */
	if (csg) rrc_read(&in, 27);
	bool level_offset = rrc_read(&in, 1);
	rrc_read(&in, 6); /* q-RxLevMin */
	if (level_offset) rrc_read(&in, 3);
	if (fields & 4) rrc_read(&in, 6); /* p-Max */
	cell.band = rrc_read(&in, 6) + 1; /* freqBandIndicator */
	unsigned schedules = rrc_read(&in, 5) + 1;
	for (unsigned i = 0; i < schedules; i++) {
		unsigned period = rrc_read(&in, 3);
		if (period > 6) return -EBADMSG;
		if (i == 0) cell.si_period_frames = 8U << period;
		unsigned sibs = rrc_read(&in, 5);
		for (unsigned j = 0; j < sibs; j++) {
			int rc = 0;
			/* SIB-Type ENUMERATED (extensible): R8 root sibType3=0 .. sibType11=8; an extension
			 * addition (sibType12+, e.g. SIB19) is a normally small whole number (X.691 11.4). */
			const bool extension = rrc_read(&in, 1) != 0;
			const unsigned type = extension ? norm_small(&in, &rc) : rrc_read(&in, 4);
			if (rc != 0 || in.truncated) return -EBADMSG;
			if (!extension && type <= 8) cell.sib_schedule_mask |= 1ULL << (type + 3);
		}
	}
	if (cell.tdd) rrc_read(&in, 7);
	unsigned window = rrc_read(&in, 3);
	cell.si_value_tag = rrc_read(&in, 5);
	if (in.truncated || window >= sizeof(windows)) return -EBADMSG;
	cell.si_window_ms = windows[window];
	*out = cell;
	return 0;
}

/* An open type (X.691 11.2): a length in octets, then that many octets. Skipped. */
static int skip_open_type(struct rrc_bits *in)
{
	size_t bytes = rrc_read(in, 8);
	if (bytes & 0x80) {
		if (bytes & 0x40) return -ENOTSUP; /* fragments of 16 K: no broadcast message is that long */
		bytes = (bytes & 0x3f) << 8 | rrc_read(in, 8);
	}
	if (in->truncated || bytes * 8 > in->bits - in->pos) {
		in->truncated = true;
		return -EBADMSG;
	}
	in->pos += bytes * 8;
	return 0;
}

/* The additions of an extensible SEQUENCE whose extension bit is set (X.691 19.7-19.9): they follow its own fields
 * as a count, a presence bitmap and one open type each. Real cells send them in SIB2, SIB3, SIB5... Skipped. */
static int skip_additions(struct rrc_bits *in)
{
	if (rrc_read(in, 1)) return -ENOTSUP; /* more than 64 additions */
	const unsigned n = rrc_read(in, 6) + 1;
	unsigned present = 0;
	for (unsigned i = 0; i < n; i++) present += rrc_read(in, 1);
	for (; present > 0; present--) {
		const int rc = skip_open_type(in);
		if (rc != 0) return rc;
	}
	return in->truncated ? -EBADMSG : 0;
}

/* The SIB2 body, *in positioned after the sib2 entry key (ext=0, key=0): reads it, leaves *in past it. *refused: it was
 * read, but the cell uses what the uplink here does not support (SRS, RACH additions); *out is then empty. */
static int sib2_body(struct rrc_bits *in, struct esp_sdr_sib2_rach *out, bool *refused)
{
	int rc;
	*refused = false;
	*out = (struct esp_sdr_sib2_rach){0};
	const bool ext = rrc_read(in, 1); /* SIB2 extension flag. Its additions follow the base fields. */
	unsigned fields = rrc_read(in, 2);
	if (fields & 2) {
		unsigned barring = rrc_read(in, 2);
		rrc_read(in, 1); /* ac-BarringForEmergency */
		if (barring & 2) rrc_read(in, 12);
		if (barring & 1) rrc_read(in, 12);
	}
	const bool radio_ext = rrc_read(in, 1); /* RadioResourceConfigCommonSIB extension flag. */
	const bool rach_ext = rrc_read(in, 1); /* RACH-ConfigCommon extensions. */
	bool group_a = rrc_read(in, 1);
	unsigned preambles = 4 * (rrc_read(in, 4) + 1);
	struct esp_sdr_sib2_rach rach = {.group_a_preambles = preambles};
	if (group_a) {
		const bool group_ext = rrc_read(in, 1);
		rach.group_a_preambles = 4 * (rrc_read(in, 4) + 1);
		rrc_read(in, 5); /* messageSizeGroupA and messagePowerOffsetGroupB. */
		if (group_ext) {
			*refused = true;
			if ((rc = skip_additions(in)) != 0) return rc;
		}
	}
	rrc_read(in, 10); /* Power ramping parameters, preambleTransMax. */
	const unsigned window = rrc_read(in, 3);
	rach.rar_window = window < 7 ? window + 2 : 10; /* ra-ResponseWindowSize: 2..8, 10 subframes. */
	rach.contention_timer = 8 * (rrc_read(in, 3) + 1);
	rach.max_msg3_tx = rrc_read(in, 3) + 1;
	if (rach_ext) {
		*refused = true;
		if ((rc = skip_additions(in)) != 0) return rc;
	}
	rrc_read(in, 7); /* BCCH modification period and paging configuration. */
	rach.root = rrc_read(in, 10);
	rach.prach_index = rrc_read(in, 6);
	rach.high_speed = rrc_read(in, 1);
	rach.zcz = rrc_read(in, 4);
	rach.prach_rb = rrc_read(in, 7);
	rrc_read(in, 20); /* PDSCH and basic PUSCH configuration. */
	rach.pusch_ref_nondefault = rrc_read(in, 10) != 0;
	rach.pucch_delta_shift = rrc_read(in, 2) + 1;
	rach.pucch_cqi_prbs = rrc_read(in, 7);
	rach.pucch_cs = rrc_read(in, 3);
	rach.n1pucch = rrc_read(in, 11);
	if (rrc_read(in, 1)) { /* SRS setup: srs-MaxUpPts's bit, bandwidth and subframe configuration, ackNackSRS */
		*refused = true;
		rrc_read(in, 9);
	}
	rrc_read(in, 29); /* Common uplink power control. */
	rach.extended_ul_cp = rrc_read(in, 1);
	if (in->truncated || rach.root > 837 || rach.group_a_preambles > preambles ||
	    rach.prach_rb > 94 || rach.pucch_delta_shift > 3 || rach.pucch_cqi_prbs > 98) {
		return -EBADMSG;
	}
	if (!*refused) *out = rach;
	/* The rest of the SIB2 body, so the walker (esp_sdr_si_scan) ends exactly after SIB2. */
	if (radio_ext && (rc = skip_additions(in)) != 0) return rc;
	const bool timers_ext = rrc_read(in, 1);
	(void)rrc_read(in, 18); /* ue-TimersAndConstants: t300, t301, t310, n310, t311, n311 */
	if (timers_ext && (rc = skip_additions(in)) != 0) return rc;
	const unsigned fopt = rrc_read(in, 2); /* freqInfo optional bitmap */
	if (fopt & 2) (void)rrc_read(in, 16); /* ul-CarrierFreq (0..65535) */
	if (fopt & 1) (void)rrc_read(in, 3); /* ul-Bandwidth ENUM(0..5) */
	(void)rrc_read(in, 5); /* additionalSpectrumEmission (1..32) */
	if (fields & 1) { /* mbsfn-SubframeConfigList: 1..8 MBSFN-SubframeConfig (no extension marker) */
		const unsigned m = rrc_read(in, 3) + 1;
		for (unsigned n = 0; n < m; n++) {
			const unsigned period_offset = rrc_read(in, 6); /* radioframeAllocationPeriod, -Offset */
			const bool four = rrc_read(in, 1); /* subframeAllocation: fourFrames or oneFrame */
			const unsigned map = rrc_read(in, four ? 24 : 6);
			/* One entry for every frame: a bit for each of subframes 1 2 3 6 7 8. */
			if (m == 1 && period_offset == 0 && !four && !in->truncated && !*refused) {
				out->mbsfn = (uint16_t)((map & 1) << 8 | (map & 2) << 6 | (map & 4) << 4 |
							(map & 8) | (map & 16) >> 2 | (map & 32) >> 4);
			}
		}
	}
	(void)rrc_read(in, 3); /* timeAlignmentTimerCommon */
	if (ext && (rc = skip_additions(in)) != 0) return rc;
	return in->truncated ? -EBADMSG : 0;
}

int esp_sdr_sib2_parse(const uint8_t *si, size_t size, struct esp_sdr_sib2_rach *out)
{
	if (!si || !out || size == 0 || size > SIZE_MAX / 8) return -EINVAL;
	struct rrc_bits in = {.bytes = si, .bits = size * 8};
	if (rrc_read(&in, 3) != 0) return -ENOMSG; /* SystemInformation-r8. */
	rrc_read(&in, 6); /* nonCriticalExtension and sib-TypeAndInfo list length. */
	if (rrc_read(&in, 5) != 0) return -ENOMSG; /* SIB2 is the first entry on this cell. */
	bool refused;
	const int rc = sib2_body(&in, out, &refused);
	if (refused) return -ENOTSUP;
	return out->contention_timer ? 0 : rc; /* its RACH values were read: what follows them does not matter here */
}

bool esp_sdr_prach_format0_opportunity(unsigned index, unsigned sfn, unsigned subframe)
{
	/* FDD format 0, TS 36.211 table 5.7.1-2; bits 0-9 are subframes. */
	static const uint16_t subframes[] = {
		0x002, 0x010, 0x080, 0x002, 0x010, 0x080, 0x042, 0x084,
		0x108, 0x092, 0x124, 0x248, 0x155, 0x2aa, 0x3ff, 0x200,
	};
	if (index >= sizeof(subframes) / sizeof(subframes[0]) || subframe >= 10 ||
	    ((index < 3 || index == 15) && (sfn & 1))) return false;
	return (subframes[index] >> subframe) & 1;
}

/* The SI payload of a SystemInformation message starts with the same 3-bit criticalExtensions choice as SIB2
 * (SystemInformation-r8). sib-TypeAndInfo is a SEQUENCE OF entries; each entry is a CHOICE (extensible, lb 0
 * ub 9) whose value is a 4-bit key unless the extension bit selects the future group. The keys are not SIB
 * numbers: Sib2=0, Sib3=1, Sib4=2, Sib5=3, Sib6=4, Sib7=5. Each parser accepts only its own entry.
 * A SIB is a SEQUENCE OF that follows its entry key; SIB3, SIB5 and SIB6 carry the ext marker bit; SIB7 too. */

/* Enter the first sib-TypeAndInfo entry and accept only the expected key (Sib3=1, Sib5=3, Sib6=4, Sib7=5).
 * Returns 0 with *in positioned on the SIB's own SEQUENCE (its ext marker follows). */
static int si_entry_first(struct rrc_bits *in, unsigned want_key)
{
	if (rrc_read(in, 3) != 0) return -ENOMSG; /* SystemInformation-r8. */
	(void)rrc_read(in, 1); /* nonCriticalExtension, OPTIONAL */
	(void)rrc_read(in, 5); /* sib-TypeAndInfo: SEQUENCE OF size 1..32 (5-bit length, n-1) */
	bool ext = rrc_read(in, 1); /* entry CHOICE extension marker */
	unsigned key = rrc_read(in, 4);
	if (ext) return -ENOTSUP; /* entry of the future extension group */
	if (key != want_key || in->truncated) return -ENOMSG;
	return 0;
}

/* The SIB3 body, *in positioned after the sib3 entry key: reads the SIB and leaves *in past it. */
static int sib3_body(struct rrc_bits *in, struct esp_sdr_sib_priority *out)
{
	*out = (struct esp_sdr_sib_priority){0};
	const bool ext = rrc_read(in, 1) != 0; /* SIB3's own extension bit (the SEQUENCE has ...) */
	/* cellReselectionInfoCommon: non-extensible SEQUENCE whose optional bitmap (speedStateReselectionPars)
	 * comes before q-Hyst in UPER. */
	const bool speed = rrc_read(in, 1); /* speedStateReselectionPars, OPTIONAL */
	(void)rrc_read(in, 4); /* q-Hyst ENUMERATED(0..15) */
	if (speed) { /* SpeedStateReselectionPars: MobilityStateParameters + q-HystSF */
		(void)rrc_read(in, 3); /* t-Evaluation ENUMERATED(0..7) */
		(void)rrc_read(in, 3); /* t-HystNormal ENUMERATED(0..7) */
		(void)rrc_read(in, 4); /* n-CellChangeMedium INTEGER(1..16) */
		(void)rrc_read(in, 4); /* n-CellChangeHigh INTEGER(1..16) */
		(void)rrc_read(in, 4); /* q-HystSF: sf-Medium, sf-High, each ENUMERATED(0..3) */
	}
	/* cellReselectionServingFreqInfo: optional bitmap (s-NonIntraSearch) before the components. */
	const bool s_non_intra = rrc_read(in, 1);
	if (s_non_intra) (void)rrc_read(in, 5); /* s-NonIntraSearch ReselectionThreshold */
	(void)rrc_read(in, 5); /* threshServingLow */
	out->priority = rrc_read(in, 3);
	out->present = true;
	/* intraFreqCellReselectionInfo: the optional bitmap (p-Max, s-IntraSearch, allowedMeasBandwidth,
	 * t-ReselectionEUTRA-SF) comes first, then the components; then nothing more (the SEQUENCE has no
	 * extension marker). The walker must end exactly after it. */
	const unsigned opt = rrc_read(in, 4);
	(void)rrc_read(in, 6); /* q-RxLevMin(-70..-22) */
	if (opt & 8) (void)rrc_read(in, 6); /* p-Max(-30..33) */
	if (opt & 4) (void)rrc_read(in, 5); /* s-IntraSearch(0..31) */
	if (opt & 2) (void)rrc_read(in, 3); /* allowedMeasBandwidth ENUM(0..5) */
	(void)rrc_read(in, 1); /* presenceAntennaPort1 */
	(void)rrc_read(in, 2); /* neighCellConfig BIT STRING(2) */
	(void)rrc_read(in, 3); /* t-ReselectionEUTRA(0..7) */
	if (opt & 1) (void)rrc_read(in, 4); /* t-ReselectionEUTRA-SF: sf-Medium+sf-High, 2 bits each */
	if (in->truncated) return -EBADMSG;
	return ext ? skip_additions(in) : 0;
}

int esp_sdr_sib3_parse(const uint8_t *si, size_t size, struct esp_sdr_sib_priority *out)
{
	if (!si || !out || size == 0 || size > SIZE_MAX / 8) return -EINVAL;
	struct rrc_bits in = {.bytes = si, .bits = size * 8};
	int rc = si_entry_first(&in, 1);
	if (rc != 0) return rc;
	return sib3_body(&in, out);
}

/* carrier (8 EARFCNs, or NULL): the list's frequencies, *n of them. */
static int sib5_body(struct rrc_bits *in, struct esp_sdr_sib_priority *out, uint16_t *carrier, unsigned *n_carriers)
{
	*out = (struct esp_sdr_sib_priority){0};
	const bool ext = rrc_read(in, 1); /* SIB5's own ext marker */
	unsigned count = rrc_read(in, 3) + 1; /* InterFreqCarrierFreqList: 1..8 */
	unsigned best = 0;
	bool any = false;
	for (unsigned i = 0; i < count; i++) {
		const bool carrier_ext = rrc_read(in, 1); /* InterFreqCarrierFreqInfo ext marker */
		unsigned opt = rrc_read(in, 6); /* optional bitmap: p-Max, t-ReselectionEUTRA-SF,
						    cellReselectionPriority, q-OffsetFreq,
						    interFreqNeighCellList, interFreqBlackCellList */
		const unsigned freq = rrc_read(in, 16); /* dl-CarrierFreq ARFCN(0..65535) */
		(void)rrc_read(in, 6); /* q-RxLevMin INTEGER(-70..-22) */
		if (opt & 0x20) (void)rrc_read(in, 6); /* p-Max(-30..33) */
		(void)rrc_read(in, 3); /* t-ReselectionEUTRA(0..7) */
		if (opt & 0x10) (void)rrc_read(in, 4); /* t-ReselectionEUTRA-SF: sf-Medium+sf-High, 2 bits each */
		(void)rrc_read(in, 5); /* threshX-High(0..31) */
		(void)rrc_read(in, 5); /* threshX-Low(0..31) */
		(void)rrc_read(in, 3); /* allowedMeasBandwidth ENUM(0..5) */
		(void)rrc_read(in, 1); /* presenceAntennaPort1 */
		if (opt & 0x08) { /* cellReselectionPriority */
			unsigned p = rrc_read(in, 3);
			if (p > best) best = p;
			any = true;
		}
		(void)rrc_read(in, 2); /* neighCellConfig BIT STRING(2) */
		if (opt & 0x04) (void)rrc_read(in, 5); /* q-OffsetFreq ENUM(0..30) */
		if (opt & 0x02) { /* InterFreqNeighCellList: 1..16 entries of (physCellId 9, q-OffsetCell 5) */
			unsigned n = rrc_read(in, 4) + 1;
			for (unsigned j = 0; j < n; j++) {
				(void)rrc_read(in, 9); /* physCellId */
				(void)rrc_read(in, 5); /* q-OffsetCell: Q-OffsetRange ENUM of 31 values */
			}
		}
		if (opt & 0x01) { /* InterFreqBlackCellList: 1..16 PhysCellIdRange (not extensible) */
			unsigned n = rrc_read(in, 4) + 1;
			for (unsigned j = 0; j < n; j++) {
				const bool range = rrc_read(in, 1);
				(void)rrc_read(in, 9); /* start */
				if (range) (void)rrc_read(in, 4); /* range ENUM(0..15) */
			}
		}
		const int rc = carrier_ext ? skip_additions(in) : 0;
		if (rc != 0) return rc;
		if (in->truncated) return -EBADMSG;
		if (carrier) carrier[(*n_carriers)++] = (uint16_t)freq;
	}
	out->priority = best;
	out->present = any;
	return ext ? skip_additions(in) : 0;
}

int esp_sdr_sib5_parse(const uint8_t *si, size_t size, struct esp_sdr_sib_priority *out)
{
	if (!si || !out || size == 0 || size > SIZE_MAX / 8) return -EINVAL;
	struct rrc_bits in = {.bytes = si, .bits = size * 8};
	int rc = si_entry_first(&in, 3);
	if (rc != 0) return rc;
	return sib5_body(&in, out, NULL, NULL);
}

/* SIB body, *in positioned after its entry key: reads the SIB and leaves *in past it. */
static int sib6_body(struct rrc_bits *in, struct esp_sdr_sib_priority *out)
{
	*out = (struct esp_sdr_sib_priority){0};
	const bool ext = rrc_read(in, 1); /* SIB6's own ext marker */
	unsigned opt = rrc_read(in, 3); /* optional bitmap: carrierFreqListUTRA-FDD,
					    carrierFreqListUTRA-TDD, t-ReselectionUTRA-SF */
	unsigned best = 0;
	bool any = false;
	if (opt & 0x04) { /* carrierFreqListUTRA-FDD: 1..16 entries */
		unsigned count = rrc_read(in, 4) + 1;
		for (unsigned i = 0; i < count; i++) {
			const bool carrier_ext = rrc_read(in, 1); /* CarrierFreqUTRA-FDD ext marker */
			bool prio = rrc_read(in, 1); /* optional bitmap: cellReselectionPriority */
			(void)rrc_read(in, 14); /* carrierFreq ARFCN(0..16383) */
			if (prio) {
				unsigned p = rrc_read(in, 3);
				if (p > best) best = p;
				any = true;
			}
			(void)rrc_read(in, 5); /* threshX-High */
			(void)rrc_read(in, 5); /* threshX-Low */
			(void)rrc_read(in, 6); /* q-RxLevMin(-60..-13) */
			(void)rrc_read(in, 7); /* p-MaxUTRA(-50..33) */
			(void)rrc_read(in, 5); /* q-QualMin(-24..0) */
			const int rc = carrier_ext ? skip_additions(in) : 0;
			if (rc != 0) return rc;
		}
	}
	if (opt & 0x02) { /* carrierFreqListUTRA-TDD: 1..16 entries */
		unsigned count = rrc_read(in, 4) + 1;
		for (unsigned i = 0; i < count; i++) {
			const bool carrier_ext = rrc_read(in, 1); /* CarrierFreqUTRA-TDD ext marker */
			bool prio = rrc_read(in, 1); /* optional bitmap: cellReselectionPriority */
			(void)rrc_read(in, 14); /* carrierFreq */
			if (prio) {
				unsigned p = rrc_read(in, 3);
				if (p > best) best = p;
				any = true;
			}
			(void)rrc_read(in, 5);
			(void)rrc_read(in, 5);
			(void)rrc_read(in, 6);
			(void)rrc_read(in, 7);
			const int rc = carrier_ext ? skip_additions(in) : 0;
			if (rc != 0) return rc;
		}
	}
	if (opt & 0x01) (void)rrc_read(in, 4); /* t-ReselectionUTRA-SF */
	(void)rrc_read(in, 3); /* t-ReselectionUTRA */
	if (in->truncated) return -EBADMSG;
	out->priority = best;
	out->present = any;
	return ext ? skip_additions(in) : 0;
}

int esp_sdr_sib6_parse(const uint8_t *si, size_t size, struct esp_sdr_sib_priority *out)
{
	if (!si || !out || size == 0 || size > SIZE_MAX / 8) return -EINVAL;
	struct rrc_bits in = {.bytes = si, .bits = size * 8};
	int rc = si_entry_first(&in, 4);
	if (rc != 0) return rc;
	return sib6_body(&in, out);
}

/* SIB body, *in positioned after its entry key: reads the SIB and leaves *in past it. */
static int sib7_body(struct rrc_bits *in, struct esp_sdr_sib_priority *out)
{
	*out = (struct esp_sdr_sib_priority){0};
	const bool ext = rrc_read(in, 1); /* SIB7's own ext marker */
	unsigned opt = rrc_read(in, 2); /* optional bitmap: t-ReselectionGERAN-SF, carrierFreqsInfoList */
	(void)rrc_read(in, 3); /* t-ReselectionGERAN(0..7) */
	if (opt & 0x02) (void)rrc_read(in, 4); /* t-ReselectionGERAN-SF */
	unsigned best = 0;
	bool any = false;
	if (opt & 0x01) { /* carrierFreqsInfoList: 1..16 entries */
		unsigned count = rrc_read(in, 4) + 1;
		for (unsigned i = 0; i < count; i++) {
			const bool carrier_ext = rrc_read(in, 1); /* CarrierFreqsInfoGERAN ext marker */
			(void)rrc_read(in, 10); /* startingARFCN(0..1023) */
			(void)rrc_read(in, 1); /* bandIndicator ENUM(0..1) */
			unsigned following = rrc_read(in, 2); /* followingARFCNs CHOICE(0..2) */
			if (following == 0) { /* explicitListOfARFCNs: 0..31 entries */
				unsigned n = rrc_read(in, 5);
				for (unsigned j = 0; j < n; j++) (void)rrc_read(in, 10);
			} else if (following == 1) { /* equallySpacedARFCNs */
				(void)rrc_read(in, 3); /* arfcn-Spacing(1..8) */
				(void)rrc_read(in, 5); /* numberOfFollowingARFCNs(0..31) */
			} else { /* variableBitMapOfARFCNs: OCTET STRING(1..16) */
				for (unsigned n = rrc_read(in, 4) + 1; n > 0; n--) (void)rrc_read(in, 8);
			}
			unsigned aopt = rrc_read(in, 2); /* commonInfo optional bitmap: prio, p-MaxGERAN */
			if (aopt & 0x02) {
				unsigned p = rrc_read(in, 3);
				if (p > best) best = p;
				any = true;
			}
			(void)rrc_read(in, 8); /* ncc-Permitted BIT STRING(8) */
			(void)rrc_read(in, 6); /* q-RxLevMin(0..45) */
			if (aopt & 0x01) (void)rrc_read(in, 6); /* p-MaxGERAN(0..39) */
			(void)rrc_read(in, 5); /* threshX-High */
			(void)rrc_read(in, 5); /* threshX-Low */
			const int rc = carrier_ext ? skip_additions(in) : 0;
			if (rc != 0) return rc;
		}
	}
	if (in->truncated) return -EBADMSG;
	out->priority = best;
	out->present = any;
	return ext ? skip_additions(in) : 0;
}

int esp_sdr_sib7_parse(const uint8_t *si, size_t size, struct esp_sdr_sib_priority *out)
{
	if (!si || !out || size == 0 || size > SIZE_MAX / 8) return -EINVAL;
	struct rrc_bits in = {.bytes = si, .bits = size * 8};
	int rc = si_entry_first(&in, 5);
	if (rc != 0) return rc;
	return sib7_body(&in, out);
}

unsigned esp_sdr_si_period_ms(unsigned si_period_frames)
{
	return si_period_frames * 10U;
}

/* SystemInformationBlockType16-r11: timeInfoUTC, 10 ms units since 1900-01-01 00:00 UTC. 0: it carries no time. */
static int64_t sib16_utc_s(struct rrc_bits *in)
{
	(void)rrc_read(in, 1); /* extension marker: additions follow, not read */
	const bool time_info = rrc_read(in, 1);
	(void)rrc_read(in, 1); /* lateNonCriticalExtension */
	if (!time_info) return 0;
	(void)rrc_read(in, 3); /* daylight saving, leap seconds, local offset present */
	const uint64_t high = rrc_read(in, 7);
	const uint64_t ticks = high << 32 | rrc_read(in, 32);
	return in->truncated ? 0 : (int64_t)(ticks / 100) - 2208988800LL;
}

int esp_sdr_si_scan(const uint8_t *si, size_t size, struct esp_sdr_si_priority *out)
{
	if (!si || !out || size == 0 || size > SIZE_MAX / 8) return -EINVAL;
	*out = (struct esp_sdr_si_priority){0};
	struct rrc_bits in = {.bytes = si, .bits = size * 8};
	if (rrc_read(&in, 3) != 0) return -ENOMSG; /* SystemInformation-r8. */
	(void)rrc_read(&in, 1); /* nonCriticalExtension of the r8 IEs, OPTIONAL */
	unsigned n = rrc_read(&in, 5) + 1; /* sib-TypeAndInfo: SEQUENCE OF 1..32 */
	for (unsigned i = 0; i < n; i++) {
		if (in.truncated) return -ENOTSUP;
		bool ext = rrc_read(&in, 1); /* entry CHOICE extension marker */
		if (ext) { /* SIB12 and later: an index (0..63), then an open type */
			if (rrc_read(&in, 1)) return -ENOTSUP;
			const unsigned later = rrc_read(&in, 6); /* 0 sib12, 1 sib13, ... */
			struct rrc_bits body = in;
			if (skip_open_type(&in) != 0) return -ENOTSUP;
			if (later == 4) {
				(void)rrc_read(&body, rrc_read(&body, 1) ? 15 : 7); /* the open type's length */
				body.bits = in.pos;
				out->utc_s = sib16_utc_s(&body);
				out->seen_mask |= 1ULL << 16;
			}
			continue;
		}
		unsigned key = rrc_read(&in, 4); /* 0 sib2, 1 sib3, 2 sib4, 3 sib5, 4 sib6, 5 sib7, ... */
		struct esp_sdr_sib_priority p;
		switch (key) {
		case 0: { /* sib2: walk past it (its layout is the sib2_body reader) */
			struct esp_sdr_sib2_rach rach;
			bool refused;
			if (sib2_body(&in, &rach, &refused) != 0) return -ENOTSUP;
			out->seen_mask |= 1ULL << 2;
			break;
		}
		case 1: /* sib3: serving frequency priority */
			if (sib3_body(&in, &p) != 0) return -ENOTSUP;
			out->seen_mask |= 1ULL << 3;
			if (p.present) {
				if (!out->lte_set || p.priority > out->lte) out->lte = p.priority;
				out->lte_set = true;
			}
			break;
		case 3: /* sib5: inter-frequency LTE priority (max over carriers) */
			out->n_carriers = 0; /* a second SIB5 in one message replaces the first */
			if (sib5_body(&in, &p, out->carrier, &out->n_carriers) != 0) return -ENOTSUP;
			out->seen_mask |= 1ULL << 5;
			if (p.present) {
				if (!out->lte_set || p.priority > out->lte) out->lte = p.priority;
				out->lte_set = true;
			}
			break;
		case 4: /* sib6: UTRA legacy priority */
			if (sib6_body(&in, &p) != 0) return -ENOTSUP;
			out->seen_mask |= 1ULL << 6;
			if (p.present) {
				if (!out->legacy_set || p.priority > out->legacy) out->legacy = p.priority;
				out->legacy_set = true;
			}
			break;
		case 5: /* sib7: GERAN legacy priority */
			if (sib7_body(&in, &p) != 0) return -ENOTSUP;
			out->seen_mask |= 1ULL << 7;
			if (p.present) {
				if (!out->legacy_set || p.priority > out->legacy) out->legacy = p.priority;
				out->legacy_set = true;
			}
			break;
		default:
			return -ENOTSUP; /* a SIB without a reader here: cannot skip it */
		}
	}
	return in.truncated ? -ENOTSUP : 0;
}

unsigned esp_sdr_si_slot_ms(unsigned entry, unsigned window_ms)
{
	return entry * window_ms;
}

/* Phase (ms, 0..period-1) from the frame with SFN `sfn` to the subframe where the SI window for slot
 * `slot_ms` starts in the cell's SI period (TS 36.331 5.2.1.2: the window for entry n starts at SFN
 * floor(x/10), subframe x mod 10, x = (n-1)*w; the period T = si-Periodicity frames). The sweep is
 * anchored on the SFN of the frame the MIB was read in, so a window is not missed by an unknown SFN. */
unsigned esp_sdr_si_slot_phase(unsigned sfn, unsigned period_frames, unsigned slot_ms)
{
	if (!period_frames) return 0;
	const unsigned p = period_frames * 10U;
	const unsigned now = (sfn % period_frames) * 10U;
	return (slot_ms % p + p - now % p) % p;
}
