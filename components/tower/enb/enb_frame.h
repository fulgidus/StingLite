/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* eNB downlink generator: synthesizes windows of an LTE FDD downlink subframe (10 MHz, 50 PRB, normal CP) at
 * 15.36 MS/s and resamples them to interleaved int16 I/Q at 40 MS/s for the ESP-SDR DAC. Portable C: the same
 * code builds and self-tests on the PC.
 *
 * Memory-lean by design: a plain ESP32-S3 ($5 board, 512 KB SRAM, no PSRAM) cannot hold a 10 ms frame at
 * 40 MS/s, so only windows are built: the subframe-0 MIB window (CRS, SSS, PSS, PBCH) and the subframe-5 sync
 * window. A caller-supplied grid provider fills each OFDM symbol (enb_build_window_cb). */
#ifndef ENB_FRAME_H_
#define ENB_FRAME_H_

#include <stdint.h>

/* 10 MHz FDD, normal CP. */
#define ENB_FFT        1024          /* 15 kHz spacing, 15.36 MS/s */
#define ENB_SYM_SLOT   7             /* OFDM symbols per 0.5 ms slot (normal CP) */
#define ENB_SLOTS_SF   2             /* slots per subframe */
#define ENB_CP0        80            /* CP of symbol 0 of each slot, samples at 15.36 MS/s */
#define ENB_CP1        72            /* CP of symbols 1..6 */
#define ENB_FS_IN      15360000      /* LTE native sample rate */
#define ENB_FS_OUT     40000000      /* ESP-SDR DAC rate (ESP_SDR_RATE_40MSPS; the DAC runs 40 or 80 only) */
#define ENB_SF_IN      15360         /* samples per 1 ms subframe at 15.36 MS/s */
#define ENB_SF_OUT     40000         /* samples per 1 ms subframe at 40 MS/s */

/* The test cell's number (PCI): made up. The firmware, the host tests and their scripts all take it from here; only the
 * PHICH table of m4/host/msg4_test.c must be made new with it. */
#define ENB_PCI 418

struct enb_cell {
	int pci;        /* physical cell id 0..503 (nid1*3 + nid2) */
	int peak;       /* DAC peak amplitude for the strongest sample, <= 511 */
	int ra_preambles;   /* SIB2 numberOfRA-Preambles, 0 = ENB_SIB2_INFO_DEFAULT's */
};

/* Grid provider: fill the 1024-bin frequency grid (gr/gi, already zeroed) of OFDM symbol l (0..13) of the
 * subframe. Return nonzero if any resource element was placed (0 = empty symbol, skipped). */
typedef int (*enb_grid_fn)(void *ctx, int l, float *gr, float *gi);

/* Output samples [j0, j0+n) at 40 MS/s of the 1 ms subframe which_sf (0..9) into out[2 * n], interleaved int16
 * I,Q; the provider fills each symbol. Returns 0, or -1 on a bad argument or without memory.
 * mult: output gain; <= 0 means auto-scale this window's peak to cell->peak. peakmag_out: if non-NULL,
 * receives the window's peak sample magnitude (before gain) -- lets a caller share one gain across chunks.
 * out: if NULL, the call only measures (fills peakmag_out) and writes nothing -- cheap, no storage. */
int enb_build_window_cb(const struct enb_cell *cell, int which_sf, int j0, int n,
			enb_grid_fn fn, void *ctx, float mult, float *peakmag_out, int16_t *out);
/* The tower fires whole subframes (0: MIB, 5: SIB1), output samples [0, ENB_SF_OUT) at 40 MS/s, as three DAC
 * banks. The driver inserts ESP_SDR_SEAM_CYCLES (14 samples at 40 MS/s) of extra time between banks, so to keep
 * the air timeline exact the stager SKIPS ENB_SEAM_SKIP subframe samples at each seam (as lte_stage_waveform
 * does). Each skipped span lies inside a cyclic prefix, and each bank stays under the 16384-word bank size:
 *   bank 0 [0, 14292)      -> skip [14292, 14306) inside symbol 5's CP (starts at 14291.7, 187.5 long)
 *   bank 1 [14306, 28584)  -> skip [28584, 28598) inside symbol 10's CP (starts at 28583.3)
 *   bank 2 [28598, 40000). */
#define ENB_SEAM_SKIP  14          /* = ESP_SDR_SEAM_CYCLES at 40 MS/s */
#define ENB_SF_BANK0   14292
#define ENB_SF_BANK1   14278
#define ENB_SF_BANK2   11402
_Static_assert(ENB_SF_BANK0 + ENB_SF_BANK1 + ENB_SF_BANK2 + 2 * ENB_SEAM_SKIP == ENB_SF_OUT,
	       "banks + seam skips must cover the subframe exactly");

/* The build-time resampler table (~16 KB heap). Builds create it on demand; enb_frame_prepare() creates it up front
 * (allocate it before long-lived buffers so it does not split the heap). 0, or -1 (no memory). Release it once all
 * windows are built; a later build re-creates it. */
int enb_frame_prepare(void);
void enb_frame_release(void);

/* Reference generators (3GPP TS 36.211), shared with any detector. k is the sync subcarrier 0..61. */
void enb_pss_value(int nid2, int k, float *re, float *im);
void enb_sss_values(int nid1, int nid2, int subframe0or5, int8_t d[62]);
float enb_sync_tone_hz(int k);

#endif /* ENB_FRAME_H_ */
