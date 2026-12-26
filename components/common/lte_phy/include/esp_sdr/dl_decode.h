// SPDX-License-Identifier: AGPL-3.0-or-later
#ifndef ESP_SDR_DL_DECODE_H
#define ESP_SDR_DL_DECODE_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "sdkconfig.h"

/* RIV -> (rb_start, l_crbs) for n_rb PRBs, 36.213 7.1.6.3 (allocation type 2); -1 when not an allocation. */
static inline int riv_to_rb(uint32_t riv, uint32_t n_rb, uint32_t *rb_start, uint32_t *l_crbs)
{
	uint32_t l = riv / n_rb + 1U, s = riv % n_rb;

	if (riv >= n_rb * (n_rb + 1U) / 2U) return -1;
	if (s + l > n_rb) {
		l = n_rb + 2U - l;
		s = n_rb - 1U - s;
	}
	*rb_start = s;
	*l_crbs = l;
	return 0;
}

/* A cell's control-region REG tables, made on the chip (cell_regs.c, as srsRAN's srsran_regs_init; normal CP, FDD,
 * ports 0 or 2: 1 or 2 ports, 4: 4 ports). Entries: 12 * nprb * OFDM symbol + the REG's first RE. The caller gives phich (up to 25 groups at 100
 * PRB) and pdcch[3] (cap entries each, ~800 at 100 PRB CFI 3); nregs[c] is a multiple of 9 (CCEs). */
struct lte_regs {
	uint16_t pcfich[4];
	uint16_t (*phich)[3];
	uint16_t *pdcch[3];
	uint16_t nregs[3];
	int cap;
	uint8_t phich_groups, ports;
};
/* MIB's PHICH resource (0..3: Ng 1/6, 1/2, 1, 2) and duration. 0 or -1. */
int lte_regs_make(int pci, int nprb, int phich_res, bool phich_ext, struct lte_regs *out);

/* The REG tables of a 50 PRB cell (normal CP, esp_sdr_dl_set_ports()), needed by every control channel decoder: MIB's PHICH
 * resource (0..3: Ng 1/6, 1/2, 1, 2) and duration. 0 or -1. */
int esp_sdr_cell_regs_build(int pci, int phich_res, bool phich_ext);
/* The cell's antenna ports (MIB): 1 or 2 (default), or 4 for the any-cell decoders. */
void esp_sdr_dl_set_ports(int ports);

/* The decoder uses a 15.36 MS/s grid even when the ADC captures at 16 MS/s. */
#define ESP_SDR_DL_SUBFRAME_SAMPLES 15360

/* Nearest start of subframe target_sf on the same sample grid. */
static inline int esp_sdr_dl_subframe_start(int start, int current_sf, int target_sf)
{
	int delta = (target_sf - current_sf + 10) % 10;
	if (delta > 5) delta -= 10;
	return start + delta * ESP_SDR_DL_SUBFRAME_SAMPLES;
}

int esp_sdr_dl_sync(const uint32_t* words, int n, int* start11_out, int* sf_out, float* coh_out, int* slot16_out);
void esp_sdr_dl_set_cfo(float hz);
int esp_sdr_dl_track_cfo(const uint32_t *words, int n, int start, int sf, float *coh);
float esp_sdr_dl_get_cfo(void);
int esp_sdr_pcfich(const uint32_t* words, int n, int start, int sf, int* cfi_out, float* metric_out);
int esp_sdr_sib1_from_capture(const uint32_t* words, int n, uint8_t* out);
struct esp_sdr_rar_dl_grant { int rb_start, nprb, K, rv, cce; };

#define ESP_SDR_RAR_CODEBLOCK_BYTES 35U /* Largest supported block, including the CRC. */
#define ESP_SDR_RAR_CRC_BYTES 3U
#define ESP_SDR_RAR_MAX_RESPONSES ((ESP_SDR_RAR_CODEBLOCK_BYTES - ESP_SDR_RAR_CRC_BYTES) / 7U)

/* The MAC PDU length, 0 for none, or -errno. */
int esp_sdr_rar_from_ra_capture(const uint32_t *words, int n, int start, int subframe,
			       uint16_t ra_rnti, uint8_t *out, size_t out_size);

#define ESP_SDR_MSG4_CODEBLOCK_BYTES 128U /* Includes the transport-block CRC. */

/* Decode a localized QPSK DCI 1A/PDSCH for a Temp C-RNTI (10 MHz cell). Returns the MAC PDU length, 0 for no
 * CRC-valid PDU, or -errno; *grant_cce: the DCI's first CCE, -1 if none. */
int esp_sdr_msg4_from_capture(const uint32_t *words, int n, int start, int subframe, uint16_t rnti,
			      uint8_t *out, size_t out_size, int *grant_cce);
#define ESP_SDR_MSG3_CCCH_BYTES 6U
void esp_sdr_msg3_request(uint8_t ccch[ESP_SDR_MSG3_CCCH_BYTES], const uint8_t random_id[5]);
/* Msg3 MAC PDU of tbs_bytes for the UL-CCCH request ccch (NULL: the fixture); ccch[0] 0x3B is the knock (C-RNTI
 * CE ccch[1..2], short BSR ccch[3]). */
int esp_sdr_msg3_mac_pdu(uint8_t *out, uint32_t tbs_bytes, const uint8_t *ccch);
int esp_sdr_msg4_matches_request(const uint8_t *pdu, size_t size, const uint8_t *ccch);
/* Dedicated config from RRCConnectionSetup; CQI/RI fields give the periodic occasions (TS 36.213 7.2.2) where a
 * PUSCH must carry UCI. Raw ASN.1 index values. */
struct esp_sdr_rrc_setup_sr {
	uint16_t resource;
	uint8_t index;
	uint8_t transaction;
	uint8_t ta_command;
	uint8_t srb1_lcg;
	bool ta_present;
	bool sr_present;
	bool cqi_present;      /* cqi-ReportPeriodic setup */
	bool ri_present;       /* ri-ConfigIndex */
	bool cqi_subband;      /* cqi-FormatIndicatorPeriodic is subbandCQI */
	uint16_t cqi_pmi_index;      /* I_CQI/PMI */
	uint16_t ri_index;           /* I_RI */
	uint16_t t_poll_ms;          /* SRB1 t-PollRetransmit */
};
int esp_sdr_msg4_setup_request(const uint8_t *pdu, size_t size, const uint8_t *ccch,
			      struct esp_sdr_rrc_setup_sr *sr);

/* Normal-duration FDD PHICH with n_DMRS = 0 (10 MHz cell). Returns 0 NACK, 1 ACK, or -errno. */
int esp_sdr_phich_ack(const uint32_t *words, int n, int start, int subframe,
		      unsigned rb_start, float *correlation);
struct esp_sdr_ul_grant {
	uint16_t riv;
	uint8_t cce, aggregation, mcs, ndi, tpc, dmrs, cqi, hopping;
};
/* Find CRC-valid DCI 0 in a timed cell capture and unpack its grant. */
int esp_sdr_ul_grant_from_capture(const uint32_t *words, int n, int start, int subframe,
				  uint16_t rnti, struct esp_sdr_ul_grant *grant);
/* As esp_sdr_ul_grant_from_capture, but the soft search stops at `deadline` (sdr_cycles32, wrap-safe;
 * 0 none) with -ETIMEDOUT; the hard-codeword pass always completes. */
int esp_sdr_ul_grant_from_capture_until(const uint32_t *words, int n, int start, int subframe,
					uint16_t rnti, struct esp_sdr_ul_grant *grant,
					uint32_t deadline);

struct esp_sdr_rar {
	uint32_t ul_grant;
	uint16_t timing_advance;
	uint16_t temp_crnti;
	uint8_t rapid;
};
int esp_sdr_rar_parse(const uint8_t *pdu, size_t len, struct esp_sdr_rar *rars, size_t capacity);
/* A response may contain a backoff indicator without a RAPID. */
int esp_sdr_rar_parse_with_backoff(const uint8_t *pdu, size_t len, struct esp_sdr_rar *rars,
				   size_t capacity, unsigned *backoff_ms);
struct esp_sdr_mib { int ok, nprb, phich_ext, phich_res, sfn, ports; };
int esp_sdr_mib_decode(const uint32_t* words, int n, int start, struct esp_sdr_mib* mib);
struct esp_sdr_sib1_cell {
	int mcc, mnc, mnc_digits, nplmn, barred;
	unsigned si_period_frames, si_window_ms, si_value_tag, band;
	bool tdd;
	/* SibTypeAndInfo in SIB1's schedulingInfoList (36.331 5.2.1.2): one bit per announced SIB type, the
	 * position is the sib-Type value (3 SIB3, 5 SIB5, 6 SIB6, 7 SIB7, ...), 0 for an empty list. */
	uint64_t sib_schedule_mask;
};
int esp_sdr_sib1_parse(const uint8_t* sib1, int nbytes, struct esp_sdr_sib1_cell* c);
/* Cell reselection priorities of the broadcast SIBs (36.331 6.3.1, UPER):
 * SIB3 serving cell, SIB5 inter-frequency LTE neighbours, SIB6/SIB7 legacy (UTRA/GSM) neighbours.
 * The priority is the 3-bit cellReselectionPriority (0..7), 0 when the list entry carries none. */
struct esp_sdr_sib_priority {
	bool present;
	unsigned priority;
};
/* Largest SI transport block a cell can send: real SIB5 payloads run 97-141 bytes (field capture),
 * a wide SIB1 a few hundred; the 96-byte buffer missed most SIB5 messages. */
#define ESP_SDR_SI_MAX_BYTES 320
/* SI window sweep period in milliseconds (si-Periodicity frames * 10). 0 when the cell's si-Periodicity
 * is not supported (the 3-bit field can carry 7, which a cell should not send): the sweep must skip it
 * instead of dividing by zero. */
unsigned esp_sdr_si_period_ms(unsigned si_period_frames);
/* Start offset (subframes) of SI message `entry` (0-based schedulingInfoList index) inside the cell's SI
 * period: TS 36.331 5.2.1.2, x = entry * w (the window length w is the same for every entry). */
unsigned esp_sdr_si_slot_ms(unsigned entry, unsigned window_ms);
/* Phase (ms) from the frame with SFN `sfn` to the start of the SI window for slot `slot_ms`, in a period
 * of `period_frames` frames: the sweep must anchor its windows on the cell's SFN, not on 0. */
unsigned esp_sdr_si_slot_phase(unsigned sfn, unsigned period_frames, unsigned slot_ms);
int esp_sdr_sib3_parse(const uint8_t *si, size_t size, struct esp_sdr_sib_priority *out);
int esp_sdr_sib5_parse(const uint8_t *si, size_t size, struct esp_sdr_sib_priority *out);
int esp_sdr_sib6_parse(const uint8_t *si, size_t size, struct esp_sdr_sib_priority *out);
int esp_sdr_sib7_parse(const uint8_t *si, size_t size, struct esp_sdr_sib_priority *out);
/* The priorities carried by one SystemInformation message (sib-TypeAndInfo list): every entry is walked
 * (a real cell bundles SIB2 + SIB3 in the same message, SIB5 in a later window of its own period). The
 * highest LTE priority (SIB3 serving, SIB5 neighbour) and the highest legacy one (SIB6 UTRA, SIB7 GERAN)
 * are reported; seen_mask has one bit per SIB number 2..16 that was decoded. Returns 0, -ENOMSG when the
 * payload is not SystemInformation-r8, or -ENOTSUP when an entry cannot be walked (unknown SIB or an
 * extension): the caller keeps what was collected before it (out is still filled). */
struct esp_sdr_si_priority {
	bool lte_set, legacy_set;
	unsigned lte, legacy;
	uint64_t seen_mask;
	unsigned n_carriers;		/* SIB5's neighbour frequencies (dl-CarrierFreq, EARFCN) */
	uint16_t carrier[8];
	int64_t utc_s;			/* SIB16's time, Unix seconds; 0: none */
};
int esp_sdr_si_scan(const uint8_t *si, size_t size, struct esp_sdr_si_priority *out);
struct esp_sdr_sib2_rach {
	uint16_t root, n1pucch;
	uint8_t prach_index, prach_rb, zcz, group_a_preambles;
	uint8_t rar_window, contention_timer, max_msg3_tx;
	uint8_t pucch_delta_shift, pucch_cqi_prbs, pucch_cs;
	bool high_speed, extended_ul_cp, pusch_ref_nondefault;
	uint16_t mbsfn;	/* bit n: subframe n is an MBSFN one in every frame, it carries no data block of ours */
};
int esp_sdr_sib2_parse(const uint8_t *si, size_t size, struct esp_sdr_sib2_rach *rach);
bool esp_sdr_prach_format0_opportunity(unsigned index, unsigned sfn, unsigned subframe);
/* Read a CRC-checked localized format 1A SI-RNTI transmission: its bytes, 0 without a grant. Any-cell builds: also 1A on
 * distributed blocks and 1C (esp_sdr_si_rv() first), and -EBADMSG for a grant whose block did not decode; start and carrier offset only need to be near (+-40 samples, 1.5 kHz). */
int esp_sdr_si_from_capture(const uint32_t *words, int n, int start, int sf,
			   uint8_t *out, size_t capacity);
/* Any-cell builds: add up the copies of SIB1 (one message, its redundancy versions) until off. Each call forgets them. */
void esp_sdr_si_combine(bool on);
/* Any-cell builds: the redundancy version of a format 1C grant, which does not carry it (TS 36.321 5.3.1). */
void esp_sdr_si_rv(int rv);
void esp_sdr_dl_set_pci(int pci);
int esp_sdr_dl_get_pci(void);	/* -1: not known */
/* The number of the cell on this carrier (any capture of a subframe with its CRS in both slots), set for the decoders: 0,
 * or -1 when none stands out. Only a guess until its MIB decodes. */
int esp_sdr_dl_find_pci(const uint32_t *words, int n);
int esp_sdr_dl_sync_timing(const uint32_t* words, int n, int* slot16_out);
int esp_sdr_dl_refine_cp(const uint32_t *words, int n, int nominal);
/* Like esp_sdr_dl_refine_cp (+-224), searching +-radius 16 MS/s samples. *locked (may be NULL): a CP peak was found, else the result is nominal. reject_edge (narrow windows): a peak
 * within 6 samples of the edge or a correlation <= 0.6 counts as no lock. */
int esp_sdr_dl_refine_cp_status(const uint32_t *words, int n, int nominal, int radius,
				bool reject_edge, bool *locked);
#define ESP_SDR_DL_CP_TRACK_RADIUS 24  /* 16 MS/s samples around the tracked start */
#define ESP_SDR_DL_CP_WIDE_RADIUS 128  /* fallback around the prediction */
/* Refine for timed captures: +-24 around nominal + *drift, then +-128 around nominal; on a lock *drift becomes
 * result - nominal (15.36 MS/s samples). */
int esp_sdr_dl_refine_cp_tracked(const uint32_t *words, int n, int nominal, int *drift);

/* C-RNTI downlink after RRC setup (the cell's PCI, 50 PRB, 2 CRS ports, FDD): DCI 1A and DCI 2 search, then the
 * single-codeword PDSCH (2-port transmit diversity, or rank-1 TPMI 0..3 for DCI 2 precoding 1..4). Allocation
 * types 0, 1 and localized 2; QPSK and 16QAM; one code block; no soft combining. */
enum esp_sdr_dl_format { ESP_SDR_DL_DCI_1A = 1, ESP_SDR_DL_DCI_2 = 2 };
struct esp_sdr_dl_assignment {
	uint64_t prb_mask;   /* bit n = PRB n */
	uint16_t tbs;        /* transport block bits, without the CRC */
	uint8_t format;      /* enum esp_sdr_dl_format, 0 if no DCI was found */
	uint8_t cce;         /* first CCE: PUCCH 1a ACK resource n1 = n1PUCCH-AN + cce */
	uint8_t aggregation; /* 1, 2, 4 or 8 */
	uint8_t cfi;
	uint8_t harq_pid, ndi, rv, mcs, tpc;
	uint8_t modulation;  /* bits per symbol: 2 QPSK, 4 16QAM, 6 64QAM */
	uint8_t nprb;
	uint8_t precoding;   /* DCI 2 precoding information field; 0 for 1A */
	uint8_t tb;          /* DCI 2: the enabled transport block, 0 or 1 */
};

/* Workspace (16-byte aligned, overwritten): ~12 KB + 46 * (TBS + 24) and at least 12 KB + 576 * nprb; 128 KB
 * takes TBS ~2.5 kbit, 64 KB ~1.1 kbit. Larger blocks return -EFBIG. */
#define ESP_SDR_DL_CRNTI_WORKSPACE_MIN (64U * 1024U)
int esp_sdr_dl_crnti_decode(const uint32_t *words, int count, int start, unsigned subframe,
			    uint16_t rnti, uint8_t *out, size_t cap,
			    struct esp_sdr_dl_assignment *info, void *workspace,
			    size_t workspace_size);
/* As esp_sdr_dl_crnti_decode with the workspace in TX banks 2 and 1 (128 KB; 64 KB if one holds `words`),
 * overwriting anything staged there. start: subframe start (15.36 MS/s), subframe: its index. Returns TBS / 8
 * with the TB in out, or -ENOMSG (no DCI), -EBADMSG (PDSCH CRC failed), -ENOTSUP, -EFBIG, -ENOSPC, -ENODATA,
 * -EINVAL, -ENOMEM; info is filled whenever a DCI was found. DCI only: cap = 0 stops after the PDCCH search
 * (-ENOSPC with info filled; only the first 12 KB written). */
int esp_sdr_dl_crnti_from_capture(const uint32_t *words, int count, int start, unsigned subframe,
				  uint16_t rnti, uint8_t *out, size_t cap,
				  struct esp_sdr_dl_assignment *info);
/* A check after the DCI hit (NULL: none): true skips the PDSCH decode, returning -EALREADY with info filled. */
void esp_sdr_dl_crnti_set_skip(bool (*skip)(const struct esp_sdr_dl_assignment *info));
/* Fast path flags (0 at boot), read at the start of each decode. EXACT: bit-exact speed-ups (int16 FFT bins kept,
 * dummy positions from a list, TB CRC without the 2 KB table). */
#define ESP_SDR_DL_CRNTI_EXACT 0x2U
void esp_sdr_dl_crnti_set_fast(unsigned flags);
unsigned esp_sdr_dl_crnti_get_fast(void);
#endif
