/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The tower's PUSCH receiver for Msg3 and its PUCCH scheduling-request detector (host-tested against the S3 UE's own
 * encoders: host/run.sh pusch). No heap.
 *
 * Front end (radio core, the only reader of the capture): one RX burst at 16 MS/s (raw words: I in bits 19:10, Q in
 * 9:0), the RX LO on the uplink carrier centre (UL subcarrier k at (k - 6 N_UL + 1/2) 15 kHz), as enb_prach.h.
 * sf_start = the capture position (words, may be fractional or negative) where the subframe starts on the tower's
 * own timeline; the UE's PUSCH is expected delay_us later. The subframe from there is mixed to the grant's centre
 * and boxcar-decimated by 8 into int16 I/Q at 2 MS/s; samples the capture lacks are zero.
 *
 * Back end: per SC-FDMA symbol a direct DFT of its M subcarriers over 66.5 us inside the cyclic prefix, phase-
 * referenced to its own useful start; symbols not fully captured are erased (zero soft bits), one DMRS is enough.
 * DMRS (36.211 5.5.2.1): no group or sequence hopping, groupAssignmentPUSCH 0, cyclicShift 0, n_DMRS(2) 0 (Msg3).
 * Channel: least squares per subcarrier, the two DMRS combined after their phase drift (CFO) is removed, smoothed
 * over +-4 subcarriers after the delay slope is taken out; MMSE equalizer, transform de-precoding, QPSK soft bits,
 * descrambling, channel de-interleaver (36.212 5.2.2.8, no UCI), turbo rate de-matching (one code block, filler-
 * free: tbs + 24 a turbo size, up to 6144), srsRAN's max-log-MAP trellis in windows of 32 bits (the backward metrics
 * trained 32 bits ahead: no per-bit state table), up to 4 iterations, CRC24A; none below -7 dB DMRS SNR.
 *
 * Links lte_phy's sequence.c, cbsegm.c, tc_interl_lte.c (the QPP table), zc_sequence.c, lte_tables.c, and the vector
 * kernels enb_pusch_pie.S (host: host/enb_pusch_pie_ref.c); those need task context, and iq and work in internal RAM. */
#ifndef ENB_PUSCH_H_
#define ENB_PUSCH_H_

#include <stdint.h>

#define ENB_PUSCH_NIQ 2000      /* 2 MS/s samples: one subframe */

/* A PUSCH allocation's SC-FDMA DFT size 12*N_RB must have only the prime factors 2, 3 and 5. As 12 = 2^2*3, that is
 * exactly N_RB being {2,3,5}-smooth. 7 PRBs is NOT (84 = 2^2*3*7) and a modem will not emit a clean 7-PRB PUSCH
 * (it read SNR -10). The valid N_RB are a known finite set (36.213); test membership up to 110 (the 20 MHz max,
 * one flat comparison per value -- not a nested division, which blows up the preprocessor). Guard every granted PUSCH
 * size with ENB_PUSCH_SMOOTH_ASSERT so 7 (or any non-smooth size) cannot return. */
#define ENB_PUSCH_SMOOTH(n) ( \
	(n)==1  || (n)==2  || (n)==3  || (n)==4  || (n)==5  || (n)==6  || (n)==8  || (n)==9  || (n)==10 || (n)==12 || \
	(n)==15 || (n)==16 || (n)==18 || (n)==20 || (n)==24 || (n)==25 || (n)==27 || (n)==30 || (n)==32 || (n)==36 || \
	(n)==40 || (n)==45 || (n)==48 || (n)==50 || (n)==54 || (n)==60 || (n)==64 || (n)==72 || (n)==75 || (n)==80 || \
	(n)==81 || (n)==90 || (n)==96 || (n)==100 || (n)==108)
#define ENB_PUSCH_SMOOTH_ASSERT(n) _Static_assert(ENB_PUSCH_SMOOTH(n), #n " PRBs is not a {2,3,5}-smooth PUSCH size")

struct enb_pusch_cfg {
	uint32_t pci;
	unsigned nprb_ul;           /* uplink bandwidth in PRBs */
	unsigned rb_start, nprb;    /* the grant: QPSK (I_MCS 0..10) */
	int hop;                    /* slot 1 at rb_start + hop (PUCCH: the other band edge); 0 for a PUSCH */
	unsigned tbs;               /* transport block bits */
	unsigned rv;                /* redundancy version 0..3 */
	unsigned sf;                /* subframe 0..9: scrambling and the DMRS slots 2 sf, 2 sf + 1 */
	uint16_t rnti;              /* TC-RNTI */
	double cfo_hz;              /* known receiver frequency error to remove (as enb_prach_cfg) */
	double delay_us;            /* expected arrival after sf_start (calibrated pipeline delay); a PUSCH may come 6 us
				     * early to 8 us late, the windows move to it */
	int dc_i, dc_q;             /* the capture's DC offset (its mean, 1/16 LSB): taken out of a band next to 0 Hz */
};

/* The front end's output (8008 bytes in an 8 KB buffer such as enb_prach's p->y: the vector loads read up to 40 bytes
 * past it). Sample i sums the words [w + 8 i, w + 8 i + 8), w = the word nearest the expected subframe start, t0 = w
 * minus that start; only [lo, hi) were captured. */
struct enb_pusch_iq {
	float t0;
	int16_t lo, hi;
	int16_t s[2 * ENB_PUSCH_NIQ];
};

struct enb_pusch_res {
	int crc_ok;
	float snr_db;               /* per resource element, from the DMRS */
	float ta_us;                /* arrival after sf_start: delay_us + the DMRS delay slope */
	float cfo_hz;               /* arrival frequency error beyond cfg.cfo_hz (+-1 kHz, enb_pusch_decode: +-2 kHz; 0 with one
				     * DMRS): fails at the edge, so follow a drifting UE with cfg.cfo_hz */
};

/* Front end: words[0..n) -> iq. 0, or -1 (bad cfg). */
int enb_pusch_front(const struct enb_pusch_cfg *c, const uint32_t *words, int n, double sf_start,
		    struct enb_pusch_iq *iq);

/* Back end, with work_size bytes of scratch: max(56 M + max(24 M, 1088), 4 K + 1056 + K / 8) + 5 K + 50 bytes
 * (M = 12 nprb, K = tbs + 24; 3.6 KB for 3 PRBs, TBS 56). Returns the PDU length (tbs / 8 bytes into pdu) when the
 * CRC holds, else -1 (bad cfg, too little work, no DMRS captured, or CRC failure: r->crc_ok tells; the measurements
 * are filled when a DMRS was heard). */
int enb_pusch_decode(const struct enb_pusch_cfg *c, const struct enb_pusch_iq *iq, void *work, int work_size,
		     uint8_t *pdu, int pdu_cap, struct enb_pusch_res *r);
/* The same, the decoder input (5 K + 20 bytes) in iq once its symbols are read (iq is consumed): work needs only
 * the max() + 30 (7.7 KB for 8 PRBs, TBS 1384: in an 8 KB enb_prach c[] with the iq in its y[]). */
int enb_pusch_decode_iq(const struct enb_pusch_cfg *c, struct enb_pusch_iq *iq, void *work, int work_size,
			uint8_t *pdu, int pdu_cap, struct enb_pusch_res *r);

/* PUCCH format 1 scheduling request on the PRB of slot 0 (rb_start, nprb 1, hop to slot 1's; sf, delay_us and
 * cfo_hz as for a PUSCH) in a front end's output. ref: the UE's 14 x 12 resource elements of that resource with
 * d(0) = 1 (lte_pucch1a_build, ack false: interleaved float I/Q), work: 2063 bytes. Each slot's
 * captured symbols are combined coherently, after the phase step across the subcarriers that an arrival up to 1.4 us
 * off delay_us leaves (set delay_us from the UE's Msg3); metric = their power per RE over the mean power per RE (a noise floor scores ~2, a clean SR 12 x the
 * symbols captured). 1 (SR: metric >= ENB_PUSCH_SR_MIN), 0, or -1 (bad cfg or nothing captured). */
#define ENB_PUSCH_SR_MIN 16.0f      /* noise exceeds it with p = 17 e^-16 = 2e-6 */
int enb_pusch_sr(const struct enb_pusch_cfg *c, const struct enb_pusch_iq *iq, const float *ref, void *work,
		 float *metric);

#endif /* ENB_PUSCH_H_ */
