/* SPDX-License-Identifier: AGPL-3.0-or-later */
/*
 * ESP32-S3 PIE kernels for the uplink render path (cores in pie_pack.S, pie_rotate.S; C wrappers in pie_ref.c):
 *  pie_pack_uplink_words_flash(): linear interpolation to 40 MS/s DAC words;
 *  pie_ul_symbol_sc16()         ~= lte_ul_symbol_sc16() within PIE_UL_SYMBOL_MAX_ERR.
 * They clobber q0..q7, QACC, SAR; FreeRTOS saves the vector unit per task. No global state: both CPUs may run
 * them at once on disjoint buffers.
 */
#ifndef ESP_SDR_PIE_KERNELS_H
#define ESP_SDR_PIE_KERNELS_H

#include "lte_phy_internal.h"

/* 40 MS/s DAC words per 15.36 MS/s sample: 125/48, positions in 1/125 of a sample. */
#define PIE_RESAMP_UP 125U
#define PIE_RESAMP_DOWN 48U

/* Pack: 15.36 MS/s int16 I/Q (6 fractional bits) -> 40 MS/s DAC words:
 *   word j = tx_word((s0 * (16384 - 131 p) + s1 * 131 p + 2^19) >> 20), p = (input + 48 j) % 125.
 * td: 4-byte aligned, 3 readable samples after the endpoint. dst: any alignment, only [dst, dst + count)
 * written, so both CPUs may pack adjacent ranges. */
#define PIE_PACK_ENTRIES 126U
struct pie_pack_table {
  int16_t coef[PIE_PACK_ENTRIES][4][8]; /* per entry, taps 0..3, lanes I0 Q0 .. I3 Q3 */
  int32_t ctl[PIE_PACK_ENTRIES];        /* byte step of the 4th tap load: 4 * advance - 12 */
} __attribute__((aligned(16)));
void pie_pack_uplink_words_flash(const int16_t *td, unsigned input, uint32_t *dst,
                                 unsigned count);

/* Vector core: nquads groups of 4 words from aligned dst; no wrap: nquads <= PIE_PACK_ENTRIES - 1 - entry. */
struct pie_pack_job {
  const int16_t *src;
  uint32_t *dst;
  uint32_t nquads;
  const int16_t *coef;
  const int32_t *ctl;
};
void pie_pack_core(const struct pie_pack_job *job);

void pie_power_core(const int16_t *x, unsigned n4, unsigned sar, int16_t max_out[8]);

/* Rotate-scale in place: x[t] = (x[t] * P_t) >> sar, P_t = (coarse[t / 16] * fine[t % 16]) >> 15 (Q15, gain
 * folded into coarse). */
struct pie_rotate_job {
  int16_t *x;
  uint32_t nblk;   /* blocks of 16 samples */
  uint32_t tail;   /* then 0..3 vectors of 4 samples */
  const uint32_t *coarse;
  const int16_t *fine;
  uint32_t sar;
};
void pie_rotate_core(const struct pie_rotate_job *job);
#define PIE_ROTATE_MAX 1104U

/* Symbol transform: as lte_ul_symbol_sc16() (same FFT and layout) with the power scan and rotation on the vector
 * unit; |error| <= PIE_UL_SYMBOL_MAX_ERR per component (1/64 DAC step), host-checked. */
#define PIE_UL_SYMBOL_MAX_ERR 8
int pie_ul_symbol_sc16(const struct lte_ul_symbol *allocation, int sym_idx, float cfo_step,
                       unsigned native_start, int16_t *out);

#endif
