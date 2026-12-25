/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Live PBCH: the per-frame part of subframe 0, so the System Frame Number can count. The same machinery overlays
 * any content of the 72 centre subcarriers over a run of symbols (enb_live_*: Msg4's PDSCH in subframe 5).
 *
 * The downlink chain of enb_frame.c (grid -> 1024-pt IDFT + CP -> 48:125 resampler -> gain) is linear, so
 *   subframe0(sfn) = subframe0 without PBCH (stored once, enb_stream.c 4-bit store) + PBCH(sfn) alone.
 * The PBCH occupies the 72 centre subcarriers (bins +-1..+-36) of symbols 7..10 only, so its 40 MS/s waveform is
 * synthesized from a small N-point IDFT per symbol (N = 128/256/512, i.e. 1.92/3.84/7.68 MS/s), interpolated
 * straight to 40 MS/s:
 *   - each symbol's body is periodic (the CP is its cyclic extension), so every 40 MS/s sample of symbol l, CP
 *     included, is a CIRCULAR interpolation of that symbol's N samples: no smear across symbol boundaries;
 *   - across a boundary the two symbols are cross-faded with the step response of enb_frame.c's resampler, so the
 *     transitions match the full-band reference too;
 *   - the interpolator's mean passband response is pre-equalized per subcarrier (to the reference resampler's).
 * Output is in the units of enb_build_window_cb's pre-gain float times `gain` (DAC steps: cell->peak / top).
 *
 * Portable C (no ESP headers); built on the PC by host/run.sh dl. */
#ifndef ENB_PBCH_LIVE_H_
#define ENB_PBCH_LIVE_H_

#include <stdint.h>

#include "enb_pbch.h"

/* Live span in 40 MS/s subframe samples, cross-fade tails included: symbol 7 starts at 15.36 MS/s sample 7680
 * (40 MS/s 20000), symbol 10 ends at 12072 (31437.5); the reference resampler reaches 16 input samples (~42
 * outputs) past each end. Outside [ENB_PBCH_LIVE_J0, ENB_PBCH_LIVE_J1) the PBCH contributes nothing. */
#define ENB_PBCH_LIVE_J0 19958
#define ENB_PBCH_LIVE_J1 31480
#define ENB_PBCH_XF_N    84      /* 40 MS/s samples per cross-fade (the reference kernel spans 32 inputs) */
#define ENB_LIVE_NSYM    9       /* symbols an overlay may span */

/* CP start and body start of OFDM symbol l (0..14) at 15.36 MS/s. */
static inline int enb_live_cp(int l) { return 1096 * l + 8 * ((l + 6) / 7); }
static inline int enb_live_body(int l) { return enb_live_cp(l) + (l % 7 ? 72 : 80); }

struct enb_pbch_live_cfg {
	int nfft;	/* IDFT size per symbol: 128, 256 or 512 */
	int taps;	/* interpolator taps: 2 (linear), or 4/6/8 (Kaiser-windowed sinc) */
	float beta;	/* Kaiser beta for taps >= 4 */
	int xfade;	/* 1: reference-resampler cross-fade at symbol boundaries; 0: hard switch at the CP start */
	int equalize;	/* 1: pre-equalize the interpolator's mean response to the reference resampler's */
	int fixed;	/* 1: the firmware path -- int16 symbols, fixed-point linear interpolation (taps must be 2),
			 * enb_pbch_live_mix*() only; 0: float analysis path, enb_pbch_live_add_*() only */
};

/* The firmware configuration: 512-pt IDFT (7.68 MS/s), linear interpolation, cross-fade, equalized, fixed point.
 * Heap: 4 x 588 int16 I/Q symbol words (9.4 KB) + one float IDFT work symbol (4 KB) + 0.8 KB cross-fade = 14 KB. */
#define ENB_PBCH_LIVE_CFG_FW {.nfft = 512, .taps = 2, .beta = 0.0f, .xfade = 1, .equalize = 1, .fixed = 1}

/* Fixed point: symbol samples in DAC steps x 2^ENB_PBCH_Q (int16; |PBCH| < 2048 DAC steps), weights Q14. */
#define ENB_PBCH_Q 4

struct enb_pbch_live {
	struct enb_pbch_live_cfg cfg;
	struct enb_mib mib;
	uint32_t pci;
	int l0, nsym;		/* symbols l0 .. l0 + nsym - 1 of the subframe (PBCH: 7, 4) */
	int j0, j1;		/* 40 MS/s span the overlay touches (enb_live_span) */
	float gain;		/* output units per enb_build_window_cb pre-gain float unit */
	int sfnq;		/* sfn >> 2 of the cached coded bits, -1 = none */
	uint8_t coded[60];	/* the 480 rate-matched coded bits of MIB sfnq, before scrambling (bit e at [e>>3]) */
	uint8_t scr[240];	/* the 4 segments x 480 PBCH scrambling chips (1 = negate), bit-packed */
	float *sym;		/* float: nsym symbols x nfft complex; fixed: one symbol of IDFT work (PBCH) or NULL */
	uint32_t *symq[ENB_LIVE_NSYM];	/* fixed: one heap block (2.4 KB: fits a fragmented heap) per symbol, NULL = silent,
				 * x qstride words, I in bits 15:0, Q in 31:16 (int16 Q4), each
				 * symbol unrolled in time order from its first read (cross-fade in, CP, body, fade
				 * out): the reader only walks forward, no modulo */
	int qstride;		/* fixed: words per symbol, (1104 + 64) * nfft / 1024 + 4 */
	int qb[ENB_LIVE_NSYM];	/* fixed: N-grid sample index (unwrapped) of each symbol's word 0 */
	float *kern;		/* float: 125 phases x taps interpolator table */
	float *xf;		/* nsym + 1 boundaries x ENB_PBCH_XF_N cross-fade weights (weight of the later symbol) */
	int16_t *xfq;		/* fixed: the same, Q14 */
	int xf_j0[ENB_LIVE_NSYM + 1];	/* first 40 MS/s sample of each boundary's cross-fade */
	float eq[73];		/* equalizer per subcarrier offset -36..36 */
	int sfn;		/* the frame currently synthesized (enb_live_set: 0), -1 = none */
};

/* Allocate and precompute tables. gain as above. cfg NULL = ENB_PBCH_LIVE_CFG_FW. Init cost (once, S3 estimate):
 * equalizer 4000 double-precision kernel taps + 150k float flops, cross-fade 13k double kernel taps -- soft double on
 * the S3, roughly 0.1-0.3 s; call it at build time. 0, or -1 (bad argument / no memory). */
int enb_pbch_live_init(struct enb_pbch_live *s, const struct enb_pbch_live_cfg *cfg, const struct enb_mib *mib,
		       uint32_t pci, float gain);
void enb_pbch_live_free(struct enb_pbch_live *s);

/* A centre-band overlay in the firmware configuration over symbols l0 .. l0 + nsym - 1 (nsym <= ENB_LIVE_NSYM),
 * words only for the symbols of mask (bit i: symbol l0 + i; the others are silent), no IDFT work of its own:
 * 2.4 KB a symbol + 0.2 KB a boundary. 0, or -1. */
int enb_live_init(struct enb_pbch_live *s, int l0, int nsym, unsigned mask, uint32_t pci, float gain);

/* As enb_live_init, but with an explicit config (e.g. a RAM-lean nfft 256 overlay instead of the FW nfft 512). */
int enb_live_init_cfg(struct enb_pbch_live *s, const struct enb_pbch_live_cfg *cfg, int l0, int nsym, unsigned mask,
		      uint32_t pci, float gain);

/* The 40 MS/s subframe samples [j0, j1) such an overlay touches (cross-fade tails included). */
void enb_live_span(int l0, int nsym, int *j0, int *j1);

/* Synthesize an enb_live_init overlay: fill(ctx, l, band) adds symbol l's 72 centre subcarriers (used subcarriers
 * 264..335, as enb_dl1a_band; unit QPSK as enb_sib1.c places them) to band[2 * 72]; work: 2 x nfft floats of IDFT
 * scratch. The mix functions below then add it. 0, or -1. */
int enb_live_set(struct enb_pbch_live *s, int (*fill)(const void *ctx, int l, float *band), const void *ctx,
		 float *work);

/* Synthesize the PBCH symbols of radio frame sfn (0..1023): MIB encode (once per 4 frames), segment scramble,
 * QPSK + SFBC onto the 72 subcarriers, 4 small IDFTs. 0, or -1. */
int enb_pbch_live_set_sfn(struct enb_pbch_live *s, int sfn);

/* Float path (analysis). Add the live PBCH of subframe samples [off, off + len) (40 MS/s, subframe sample 0 = start
 * of subframe 0) into acc[2*len] (interleaved float I,Q). Any range; only its overlap with the live span costs. */
void enb_pbch_live_add_f(const struct enb_pbch_live *s, int off, int len, float *acc);

/* Fixed path (firmware): stage subframe samples [off, off + len) = stored 4-bit sample bytes nib[0..len) (I nibble
 * in bits 3:0, Q in 7:4, as enb_stream.c sf_store) expanded through lut16[16] (nibble -> int16 DAC steps) plus the live
 * PBCH, saturated to +-sat, written as DAC words (enb_pbch_live_word) to dst[0..len). Any range, any length. */
void enb_pbch_live_mix(const struct enb_pbch_live *s, int off, int len, const uint8_t *nib, const int16_t lut16[16],
		       int sat, uint32_t *dst);
/* The same into interleaved int16 I,Q (host tests). */
void enb_pbch_live_mix_i16(const struct enb_pbch_live *s, int off, int len, const uint8_t *nib,
			   const int16_t lut16[16], int sat, int16_t *iq);

/* The DAC word of esp_sdr_tx_word() (esp_sdr_tx.h: I in bits 9:0, Q in 19:10), restated so this file stays free of
 * ESP headers. */
static inline uint32_t enb_pbch_live_word(int i, int q)
{
	return ((uint32_t)i & 0x3ffU) | (((uint32_t)q & 0x3ffU) << 10);
}

#endif /* ENB_PBCH_LIVE_H_ */
