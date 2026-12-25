/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Msg3 per-symbol render: precoded data and DMRS kept per burst, each SC-FDMA symbol rendered straight into the
 * DAC banks. */
#include <string.h>
#include <math.h>
#include <complex.h>

#include "lte_phy_internal.h"

#define N_IFFT 768

static const cplxf *msg3_symbol_input(const msg3_stream_state_t *st, int sym_idx)
{
  int slot = sym_idx / 7;
  int in_slot = sym_idx % 7;

  if (in_slot == 3) return st->dmrs[slot];
  int data_idx = slot * 6 + in_slot - (in_slot > 3);
  return st->precoded + data_idx * st->M;
}

/* 15.36 MS/s samples in 1/64 DAC steps; out holds 2 * (1024 + 80 + 1) aligned int16s. */
static inline __attribute__((always_inline))
int ul_symbol_sc16(const struct lte_ul_symbol *allocation, float fixed_gain, int sym_idx,
                   float cfo_step, unsigned native_start, int16_t *out)
{
  enum { fft_size = 1024, max_cp = 80 };
  const cplxf *grid = allocation->bins;
  const int offset = allocation->first_subcarrier;
  const int cp = sym_idx % 7 == 0 ? max_cp : 72;
  int16_t *body = out + 2 * max_cp;
  float peak_grid = 1e-6f;

  for (uint32_t i = 0; i < allocation->count; i++) {
    float magnitude = fabsf(crealf(grid[i])) + fabsf(cimagf(grid[i]));
    if (magnitude > peak_grid) peak_grid = magnitude;
  }
  const float input_scale = 24576.0f / peak_grid;
  memset(body, 0, 2 * fft_size * sizeof(*body));
  for (uint32_t i = 0; i < allocation->count; i++) {
    unsigned int bin = (unsigned int)-(offset + (int)i) & (fft_size - 1);
    body[2 * bin] = (int16_t)(crealf(grid[i]) * input_scale);
    body[2 * bin + 1] = (int16_t)(cimagf(grid[i]) * input_scale);
  }
  fft1024_fwd_sc16(body);
  int power = 1;
  for (int i = 0; i < fft_size && fixed_gain == 0.0f; i++) {
    int re = body[2 * i], im = body[2 * i + 1];
    int magnitude = re * re + im * im;
    if (magnitude > power) power = magnitude;
  }
  int16_t *td = body - 2 * cp;
  memcpy(td, body + 2 * (fft_size - cp), 2 * cp * sizeof(*td));

  /* Half-subcarrier shift and DAC normalization in one pass (1024 / 24576 * peak_grid undoes the scaling). */
  const float gain = fixed_gain != 0.0f ? fixed_gain * peak_grid * (1024.0f / 24576.0f) :
                     (400.0f * 64.0f) / sqrtf((float)power);
  const float half_shift = (float)M_PI / fft_size;
  const float step = half_shift + cfo_step;
  const float initial_phase = cfo_step * native_start - half_shift * cp;
  const float wr = cosf(step), wi = sinf(step);
  float pr = gain * cosf(initial_phase), pi = gain * sinf(initial_phase);
  for (int i = 0; i < fft_size + cp; i++) {
    float re = (float)td[2 * i], im = (float)td[2 * i + 1];
    td[2 * i] = (int16_t)(re * pr - im * pi);
    td[2 * i + 1] = (int16_t)(re * pi + im * pr);
    float next_pr = pr * wr - pi * wi;
    pi = pr * wi + pi * wr;
    pr = next_pr;
  }
  out[2 * (fft_size + max_cp)] = td[2 * (fft_size + cp - 1)];
  out[2 * (fft_size + max_cp) + 1] = td[2 * (fft_size + cp - 1) + 1];
  return fft_size + cp;
}

__attribute__((section(".iram1.lte_ifft")))
int lte_ul_symbol_sc16(const struct lte_ul_symbol *allocation, int sym_idx, float cfo_step,
                       unsigned native_start, int16_t *out)
{
  return ul_symbol_sc16(allocation, 0.0f, sym_idx, cfo_step, native_start, out);
}

/* The fixed-gain variant (a PUCCH sum, not time-critical) stays in flash: no IRAM. */
int lte_ul_symbol_sc16_gain(const struct lte_ul_symbol *allocation, float gain, int sym_idx,
                            float cfo_step, unsigned native_start, int16_t *out)
{
  return ul_symbol_sc16(allocation, gain, sym_idx, cfo_step, native_start, out);
}

struct lte_ul_symbol msg3_symbol_allocation(const msg3_stream_state_t *st, int symbol)
{
  return (struct lte_ul_symbol){
    .bins = msg3_symbol_input(st, symbol),
    .count = st->M,
    .first_subcarrier = (int)st->re_offset - N_IFFT / 2,
  };
}
