/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* PIE uplink kernels: coefficient table and C wrappers of pie_pack.S / pie_rotate.S (contracts in pie_kernels.h). */
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include "pie_kernels.h"

#define PIE_MIN(a, b) ((a) < (b) ? (a) : (b))

/* Pack coefficient table: entry i serves a group of four DAC words whose first word is at phase 67 i mod 125
 * after sample k; word j at psi = phi + 48 j weighs 16384 - 131 (psi % 125) on sample k + psi / 125 and
 * 131 (psi % 125) on the next. Entry 125 repeats entry 0 (the core preloads one ahead). */
#define PIE_PHI(i) ((67 * (i)) % 125)
#define PIE_PSI(i, j) (PIE_PHI(i) + 48 * (j))
#define PIE_CO(i, m, j)                                                                         \
  ((m) == PIE_PSI(i, j) / 125       ? 16384 - 131 * (PIE_PSI(i, j) % 125)                       \
   : (m) == PIE_PSI(i, j) / 125 + 1 ? 131 * (PIE_PSI(i, j) % 125)                               \
                                    : 0)
#define PIE_TAP(i, m)                                                                           \
  { PIE_CO(i, m, 0), PIE_CO(i, m, 0), PIE_CO(i, m, 1), PIE_CO(i, m, 1),                         \
    PIE_CO(i, m, 2), PIE_CO(i, m, 2), PIE_CO(i, m, 3), PIE_CO(i, m, 3) }
#define PIE_ENTRY(i) { PIE_TAP(i, 0), PIE_TAP(i, 1), PIE_TAP(i, 2), PIE_TAP(i, 3) }
#define PIE_CTL(i) (4 * ((PIE_PHI(i) + 192) / 125) - 12)
#define PIE_E10(b)                                                                              \
  PIE_ENTRY(b), PIE_ENTRY(b + 1), PIE_ENTRY(b + 2), PIE_ENTRY(b + 3), PIE_ENTRY(b + 4),         \
  PIE_ENTRY(b + 5), PIE_ENTRY(b + 6), PIE_ENTRY(b + 7), PIE_ENTRY(b + 8), PIE_ENTRY(b + 9)
#define PIE_C10(b)                                                                              \
  PIE_CTL(b), PIE_CTL(b + 1), PIE_CTL(b + 2), PIE_CTL(b + 3), PIE_CTL(b + 4), PIE_CTL(b + 5),   \
  PIE_CTL(b + 6), PIE_CTL(b + 7), PIE_CTL(b + 8), PIE_CTL(b + 9)

static const struct pie_pack_table pie_pack_table_flash = {
  .coef = { PIE_E10(0), PIE_E10(10), PIE_E10(20), PIE_E10(30), PIE_E10(40), PIE_E10(50),
            PIE_E10(60), PIE_E10(70), PIE_E10(80), PIE_E10(90), PIE_E10(100), PIE_E10(110),
            PIE_ENTRY(120), PIE_ENTRY(121), PIE_ENTRY(122), PIE_ENTRY(123), PIE_ENTRY(124),
            PIE_ENTRY(125) },
  .ctl = { PIE_C10(0), PIE_C10(10), PIE_C10(20), PIE_C10(30), PIE_C10(40), PIE_C10(50),
           PIE_C10(60), PIE_C10(70), PIE_C10(80), PIE_C10(90), PIE_C10(100), PIE_C10(110),
           PIE_CTL(120), PIE_CTL(121), PIE_CTL(122), PIE_CTL(123), PIE_CTL(124), PIE_CTL(125) },
};

static inline uint32_t pie_dac_word(const int16_t *td, unsigned pos)
{
  const int16_t *s = td + 2 * (pos / PIE_RESAMP_UP);
  int phase = (int)(pos % PIE_RESAMP_UP);
  int re = s[0] * 16384 + 131 * (s[2] - s[0]) * phase + (1 << 19);
  int im = s[1] * 16384 + 131 * (s[3] - s[1]) * phase + (1 << 19);
  return ((uint32_t)(int16_t)(re >> 20) & 0x3ffU) | (((uint32_t)(int16_t)(im >> 20) & 0x3ffU) << 10);
}

void pie_pack_uplink_words_flash(const int16_t *td, unsigned input, uint32_t *dst, unsigned count)
{
  const struct pie_pack_table *table = &pie_pack_table_flash;
  while (count && ((uintptr_t)dst & 15U)) {
    *dst++ = pie_dac_word(td, input);
    input += PIE_RESAMP_DOWN;
    count--;
  }
  unsigned nq = count / 4U;
  if (nq) {
    unsigned phi = input % PIE_RESAMP_UP;
    unsigned entry = (28U * phi) % 125U; /* 28 = 67^-1 mod 125 */
    const int16_t *src = td + 2 * (input / PIE_RESAMP_UP);
    while (nq) {
      unsigned c = PIE_MIN(nq, 125U - entry);
      struct pie_pack_job job = {src, dst, c, table->coef[entry][0], &table->ctl[entry]};
      pie_pack_core(&job);
      unsigned pos = phi + 192U * c;
      src += 2 * (pos / PIE_RESAMP_UP);
      phi = pos % PIE_RESAMP_UP;
      dst += 4 * c;
      input += 192U * c;
      entry = 0;
      nq -= c;
    }
  }
  for (unsigned j = 0; j < (count & 3U); j++) {
    *dst++ = pie_dac_word(td, input);
    input += PIE_RESAMP_DOWN;
  }
}

/* Power scan: max of (I^2 + Q^2) >> sar over n4 * 4 samples, 16-byte aligned x; the max >> sar must fit 15 bits. */
static uint32_t pie_power_max(const int16_t *x, unsigned n4, unsigned sar)
{
  int16_t m[8] __attribute__((aligned(16)));
  pie_power_core(x, n4, sar, m);
  int v = 0;
  for (int i = 0; i < 8; i++) {
    if (m[i] > v) v = m[i];
  }
  return (uint32_t)v;
}

static inline int16_t pie_round16(float v)
{
  return (int16_t)(v >= 0.0f ? v + 0.5f : v - 0.5f);
}

/* x * gain * exp(j (phase0 + step t)) in place; n multiple of 4, n <= PIE_ROTATE_MAX, gain in [2^-15, 2^15). */
static void pie_rotate_sc16(int16_t *x, unsigned n, float gain, float phase0, float step)
{
  int16_t fine[32] __attribute__((aligned(16)));
  uint32_t coarse[PIE_ROTATE_MAX / 16 + 1];
  int e;
  float m = frexpf(gain, &e); /* gain = m 2^e, m in [0.5, 1) */
  if (e > 15) e = 15;
  if (e < -15) e = -15;
  m = ldexpf(gain, -e);
  if (m > 0.99996f) m = 0.99996f;
  unsigned vectors = n / 4, nblk = vectors / 4, tail = vectors % 4;

  float wr = cosf(step), wi = sinf(step), zr = 32767.0f, zi = 0.0f;
  for (int i = 0; i < 16; i++) {
    fine[2 * i] = pie_round16(zr);
    fine[2 * i + 1] = pie_round16(zi);
    float t = zr * wr - zi * wi;
    zi = zr * wi + zi * wr;
    zr = t;
  }
  wr = cosf(16.0f * step);
  wi = sinf(16.0f * step);
  zr = 32767.0f * m * cosf(phase0);
  zi = 32767.0f * m * sinf(phase0);
  for (unsigned b = 0; b < nblk + (tail != 0); b++) {
    coarse[b] = (uint16_t)pie_round16(zr) | (uint32_t)(uint16_t)pie_round16(zi) << 16;
    float t = zr * wr - zi * wi;
    zi = zr * wi + zi * wr;
    zr = t;
  }
  struct pie_rotate_job job = {x, nblk, tail, coarse, fine, (uint32_t)(15 - e)};
  pie_rotate_core(&job);
}

/* Zero n16 x 16 bytes at a 16-byte aligned p (vector stores on the S3, q0 scratch). */
static inline void pie_zero(int16_t *p, unsigned n16)
{
  __asm__ volatile("ee.zero.q q0");
  for (unsigned i = 0; i < n16; i++) __asm__ volatile("ee.vst.128.ip q0, %0, 16" : "+r"(p) : : "memory");
}

int pie_ul_symbol_sc16(const struct lte_ul_symbol *allocation, int sym_idx, float cfo_step,
                       unsigned native_start, int16_t *out)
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
  pie_zero(body, 2 * fft_size * sizeof(*body) / 16U);
  uint32_t l1 = 0;
  for (uint32_t i = 0; i < allocation->count; i++) {
    unsigned int bin = (unsigned int)-(offset + (int)i) & (fft_size - 1);
    int16_t re = (int16_t)(crealf(grid[i]) * input_scale);
    int16_t im = (int16_t)(cimagf(grid[i]) * input_scale);
    body[2 * bin] = re;
    body[2 * bin + 1] = im;
    l1 += (uint32_t)abs(re) + (uint32_t)abs(im);
  }
  fft1024_fwd_sc16(body);

  /* Each output component is at most the input L1 norm / 1024 plus truncation: bound I^2 + Q^2 into 15 bits. */
  uint64_t bound = (uint64_t)(l1 / fft_size + 12U);
  bound = 2U * bound * bound;
  unsigned sar = 0;
  while ((bound >> sar) > 32767U) sar++;
  uint32_t peak = pie_power_max(body, fft_size / 4, sar);
  /* A loose bound: rescan at a finer shift that provably still fits. */
  if (peak < 8192U && sar > 0) {
    unsigned k = 0;
    while (k < sar && ((peak + 1U) << (k + 1)) <= 32767U) k++;
    if (k) {
      sar -= k;
      peak = pie_power_max(body, fft_size / 4, sar);
    }
  }
  float power = (float)peak * (float)(1U << sar) + (float)((1U << sar) >> 1);
  if (power < 1.0f) power = 1.0f;

  int16_t *td = body - 2 * cp;
  memcpy(td, body + 2 * (fft_size - cp), 2 * cp * sizeof(*td));
  const float gain = (400.0f * 64.0f) / sqrtf(power);
  const float half_shift = (float)M_PI / fft_size;
  const float step = half_shift + cfo_step;
  const float initial_phase = cfo_step * native_start - half_shift * cp;
  pie_rotate_sc16(td, fft_size + cp, gain, initial_phase, step);
  out[2 * (fft_size + max_cp)] = td[2 * (fft_size + cp - 1)];
  out[2 * (fft_size + max_cp) + 1] = td[2 * (fft_size + cp - 1) + 1];
  return fft_size + cp;
}
