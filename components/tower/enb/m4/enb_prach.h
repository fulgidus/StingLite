/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The tower's PRACH detector, M4 step 1 (host-tested: host/run.sh prach prach_synth).
 *
 * Input: one RX burst of the S3 (esp_sdr_rx_capture_at at ESP_SDR_RATE_16MSPS, raw words: I in bits 19:10, Q in
 * 9:0) with the RX LO on the uplink carrier (band 1: DL - 190 MHz). The 800 us sequence part of a format 0 preamble is mixed to
 * DC, decimated 16 -> 1.28 MS/s (a 12.5-word boxcar; 1024 samples = 800 us, so the 1024-point FFT has exactly
 * the 1.25 kHz PRACH spacing), correlated with the root sequences in the frequency domain (one FFT per root), and
 * each preamble's cyclic-shift window of the power delay profile is
 * compared with that root's floor (median of its profile / ln 2: noise, plus the flat cross-correlation a strong
 * preamble of the other root leaves, about 29 dB under its peak).
 *
 * Timing reference: sf_start = the capture position (16 MS/s words, may be fractional or negative) where the
 * PRACH subframe starts on the tower's own downlink timeline. A UE whose preamble arrives d us after that has
 * delay_us = d; ta = round(d / 0.5208 us) (16 Ts units), clamped to 0..1282 (what the S3 UE accepts). The fixed
 * hardware offset of the pair (tower TX + UE RX + UE TX + tower RX latencies, minus the UE's own correction)
 * shows up in d and is calibrated once on the board (cfg.delay_offset_us).
 *
 * The 800 us FFT window may start anywhere: at the cyclic prefix end minus adv_us (the full sequence), or later
 * when the radio's TX->RX turn eats the start of the preamble (the window then runs into the guard time and the
 * correlation loses (start - CP) / 800 of the energy). Portable C. */
#ifndef ENB_PRACH_H_
#define ENB_PRACH_H_

#include <stdint.h>

#define ENB_PRACH_NZC    839
#define ENB_PRACH_NFFT   1024           /* 800 us at 1.28 MS/s */
#define ENB_PRACH_CP_US  103.125        /* format 0: 3168 Ts */
#define ENB_PRACH_SEQ_US 800.0
#define ENB_PRACH_RX_HZ  16000000.0     /* ESP_SDR_RATE_16MSPS */
#define ENB_PRACH_TA_US  (16.0 / 30.72) /* one TA step, 16 Ts */
#define ENB_PRACH_MAX_PREAMBLES 64

struct enb_prach_cfg {
	unsigned root;          /* rootSequenceIndex (logical, 0..837) */
	unsigned zcz;           /* zeroCorrelationZoneConfig (unrestricted set, 0..15) */
	unsigned prach_rb;      /* prach-FreqOffset */
	unsigned nprb;          /* uplink bandwidth in PRBs (50) */
	unsigned n_preambles;   /* numberOfRA-Preambles (the detector searches these only) */
	double lo_offset_hz;    /* uplink carrier centre minus the RX LO (0 with the LO on the uplink carrier) */
	double cfo_hz;          /* known frequency error to remove (the LO's rest, and a UE's known offset: may change between
				 * captures) */
	double adv_us;          /* early guard: preambles up to this much early still land in their own window */
	double delay_offset_us; /* calibrated hardware offset, subtracted from every delay */
	float threshold;        /* peak / noise-floor power ratio for a detection */
	float rel_db;           /* and within this many dB of the strongest detection: a peak between two lags leaves
				 * sinc sidelobes in the PDP (~-22 dB 5 lags away, -31 dB at 15), ghosts in the
				 * neighbouring windows of a strong preamble */
};

/* This tower's SIB2 (enb_sib2.h ENB_SIB2_INFO_DEFAULT): root 128, zone 5 (Ncs 26, 32 shifts per root: roots 128
 * and 129), PRBs 4..9 of 50, 52 preambles. Threshold: see host/prach_synth_test.c (false alarms on noise only). */
#define ENB_PRACH_CFG_DEFAULT { \
	.root = 128, .zcz = 5, .prach_rb = 4, .nprb = 50, .n_preambles = 52, .lo_offset_hz = 0.0, .cfo_hz = 0.0, \
	.adv_us = 6.0, .delay_offset_us = 0.0, .threshold = 16.0f, .rel_db = 15.0f, \
}

struct enb_prach_det {
	unsigned rapid;
	double delay_us;        /* arrival after sf_start, minus delay_offset_us */
	unsigned ta;            /* timing advance command for the RAR (11 bits) */
	float metric;           /* peak / noise floor */
	float cfo_hz;           /* beyond cfg.cfo_hz, from the preamble's image (|f| / 1250 Hz of the amplitude, 3 RAPIDs away):
				 * +-625 Hz, or to +-1800 Hz when the stronger peak is no preamble of the cell. When both could
				 * be, the stronger is reported: the other reading is 1250 Hz and 3 RAPIDs away */
};

struct enb_prach {
	struct enb_prach_cfg cfg;
	unsigned ncs, per_root, nroots;
	double fc_hz;           /* PRACH subcarrier 419 relative to the RX LO (without cfo_hz) */
	int16_t *xc;            /* nroots x 2 * NZC: conj(DFT) of each root sequence, x 1024 / sqrt(839) */
	float *y;               /* 2 * NFFT: the window, then its spectrum */
	float *c;               /* 2 * NFFT: correlation scratch, then a root's power delay profile + median copy */
	float metric[ENB_PRACH_MAX_PREAMBLES]; /* peak / floor of each preamble in the last find */
	double window_us;       /* last window start actually used, after sf_start */
	int dc_i, dc_q;         /* the capture's DC offset (its mean, 1/16 LSB), set before enb_prach_front: taken out */
};

/* Precompute the root DFTs and allocate (~23 KB for two roots).
 * 0, or -1 (bad configuration / no memory). */
int enb_prach_init(struct enb_prach *p, const struct enb_prach_cfg *cfg);
void enb_prach_free(struct enb_prach *p);

/* Default window start after sf_start: the cyclic prefix end minus adv_us. */
double enb_prach_window_nominal_us(const struct enb_prach *p);

/* Detect in words[0..n) (16 MS/s RX words). window_us: where the 800 us FFT window starts after sf_start (<= 0:
 * nominal). Fills det[0..max) by descending metric; returns the number of preambles detected (0..max), or -1 if
 * the window (with filter tails) does not fit in the capture. */
int enb_prach_detect(struct enb_prach *p, const uint32_t *words, int n, double sf_start, double window_us,
		     struct enb_prach_det *det, int max);
/* The two halves of enb_prach_detect: the front end (the only reader of words: the capture bank is free after
 * it; 0 or -1) and the correlation + detection on its output. */
int enb_prach_front(struct enb_prach *p, const uint32_t *words, int n, double sf_start, double window_us);
int enb_prach_find(struct enb_prach *p, struct enb_prach_det *det, int max);

/* Forward n-point DFT / n of int16 I/Q (n 256 or 1024), in place (16-byte aligned, internal RAM). */
void enb_fft(int16_t *d, int n);

/* The best metric of preamble rapid in the last detect (diagnostics, threshold studies); -1 if out of range. */
float enb_prach_metric(const struct enb_prach *p, unsigned rapid);

#endif /* ENB_PRACH_H_ */
