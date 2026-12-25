/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* dft_opt.c's mixed-radix FFT with exact zero-input pruning: a recursion whose strided input lies entirely in
 * the caller's known-zero range outputs zero and is skipped. */
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <complex.h>

#include "lte_phy_internal.h"

#define malloc(n) pusch_arena_alloc((uint32_t)(n))

/* Exact scratch depth: mirrors fft_rec_p's radix selection and sums each level's n. */
static int scratch_elems_needed(int n)
{
  int total = 0;
  while (n > 1) {
    int radix = 0;
    if (n % 2 == 0) radix = 2;
    else if (n % 3 == 0) radix = 3;
    else if (n % 5 == 0) radix = 5;
    else if (n % 7 == 0) radix = 7;
    else break; /* direct O(n^2) DFT at this level: no scratch, no further recursion */
    total += n;
    n /= radix;
  }
  return total;
}

int dft_ctx_init(dft_ctx_t* ctx, int n)
{
  ctx->n = n;
  ctx->root = malloc(sizeof(cplxf) * n);
  /* +8: cheap insurance against an off-by-one in this mirrored accounting. */
  ctx->scratch = malloc(sizeof(cplxf) * (scratch_elems_needed(n) + 8));
  if (!ctx->root || !ctx->scratch) return -1;
  /* cosf/sinf, not double cos/sin: double trig is software-emulated on the S3. */
  const float step = -2.0f * (float)M_PI / (float)n;
  const float wr = cosf(step), wi = sinf(step);
  float re = 1.0f, im = 0.0f;
  for (int k = 0; k < n; k++) {
    if ((k & 31) == 0) {
      /* Refresh periodically so the phasor does not accumulate rounding error. */
      re = cosf(step * (float)k);
      im = sinf(step * (float)k);
    }
    ctx->root[k] = re + im * I;
    float next_re = re * wr - im * wi;
    im = re * wi + im * wr;
    re = next_re;
  }
  ctx->nz_start = 0;
  ctx->nz_len = 0; /* default: nothing declared (no pruning) */
  return 0;
}

/* A DFT ctx without the 6 KB root table (twiddles computed in root_at) for the RAM-tight decoder. */
#include "root1024_table.h"

/* The radix butterflies pass twiddle indices in [0, n). */
static inline void root_at_ri(const dft_ctx_t* ctx, long e, int inverse, float* wr, float* wi)
{
  float r, im;
  if (ctx->root) { const float* t = (const float*)ctx->root; r = t[2 * e]; im = t[2 * e + 1]; }
  else { float a = -2.0f * (float)M_PI * (float)e / (float)ctx->n; r = cosf(a); im = sinf(a); }
  *wr = r; *wi = inverse ? -im : im;
}

static inline cplxf root_at(const dft_ctx_t* ctx, long e, int inverse)
{
  long n = ctx->n;
  e %= n;
  if (e < 0) e += n;
  cplxf w;
  if (ctx->root) { w = ctx->root[e]; }
  else { float a = -2.0f * (float)M_PI * (float)e / (float)n; w = cosf(a) + sinf(a) * I; }
  return inverse ? conjf(w) : w;
}

/* Is idx within the nonzero region {(nz_start + i) mod n}? */
static inline int in_nz_region(const dft_ctx_t* ctx, int idx)
{
  int rel = idx - ctx->nz_start;
  rel %= ctx->n;
  if (rel < 0) rel += ctx->n;
  return rel < ctx->nz_len;
}

/* Is every index {orig_off + i * orig_stride} outside the nonzero region (input all zero)? */
static int all_zero(const dft_ctx_t* ctx, int orig_off, int orig_stride, int n)
{
  if (ctx->nz_len <= 0) return 0; /* nothing declared */
  for (int i = 0; i < n; i++) {
    int idx = orig_off + i * orig_stride;
    idx %= ctx->n;
    if (idx < 0) idx += ctx->n;
    if (in_nz_region(ctx, idx)) return 0; /* found a possibly-nonzero sample */
  }
  return 1;
}

static void fft_rec_p(const dft_ctx_t* ctx, const cplxf* in, int stride, int orig_off, int orig_stride,
                       cplxf* out, int n, int inverse, cplxf* scratch_base)
{
  if (all_zero(ctx, orig_off, orig_stride, n)) {
    memset(out, 0, sizeof(cplxf) * n);
    return;
  }
  if (n == 1) {
    out[0] = in[0];
    return;
  }

  int radix = 0;
  if (n % 2 == 0) radix = 2;
  else if (n % 3 == 0) radix = 3;
  else if (n % 5 == 0) radix = 5;
  else if (n % 7 == 0) radix = 7;
  else {
    for (int k = 0; k < n; k++) {
      cplxf sum = 0;
      for (int t = 0; t < n; t++) {
        int idx = orig_off + t * orig_stride;
        idx %= ctx->n;
        if (idx < 0) idx += ctx->n;
        if (ctx->nz_len > 0 && !in_nz_region(ctx, idx)) continue;
        long e = (long)k * t * (ctx->n / n);
        sum += in[t * stride] * root_at(ctx, e, inverse);
      }
      out[k] = sum;
    }
    return;
  }

  int m = n / radix;
  cplxf* sub = scratch_base;
  for (int r = 0; r < radix; r++) {
    fft_rec_p(ctx, in + r * stride, stride * radix, orig_off + r * orig_stride, orig_stride * radix,
              sub + r * m, m, inverse, scratch_base + n);
  }

  long scale = ctx->n / n;
  /* Explicit float re/im: _Complex multiplies compile to __mulsc3 calls. */
  const float* sf_ = (const float*)sub;
  float* of_ = (float*)out;
  if (radix == 2) {
    /* radix-2 butterfly; 96 and 768 are almost all radix-2. */
    for (int k = 0; k < m; k++) {
      float wr, wi; root_at_ri(ctx, (long)k * scale, inverse, &wr, &wi);
      float t0r = sf_[2 * k], t0i = sf_[2 * k + 1];
      float ar = sf_[2 * (m + k)], ai = sf_[2 * (m + k) + 1];
      float t1r = ar * wr - ai * wi, t1i = ar * wi + ai * wr;
      of_[2 * k]           = t0r + t1r; of_[2 * k + 1]           = t0i + t1i;
      of_[2 * (m + k)]     = t0r - t1r; of_[2 * (m + k) + 1]     = t0i - t1i;
    }
  } else if (radix == 3) {
    float w3r, w3i, w3br, w3bi;
    root_at_ri(ctx, ctx->n / 3, inverse, &w3r, &w3i);
    root_at_ri(ctx, 2 * (ctx->n / 3), inverse, &w3br, &w3bi);
    for (int k = 0; k < m; k++) {
      float wr, wi, w2r, w2i;
      root_at_ri(ctx, (long)k * scale, inverse, &wr, &wi);
      root_at_ri(ctx, (long)2 * k * scale, inverse, &w2r, &w2i);
      float t0r = sf_[2 * k], t0i = sf_[2 * k + 1];
      float br = sf_[2 * (m + k)], bi = sf_[2 * (m + k) + 1];
      float cr = sf_[2 * (2 * m + k)], ci = sf_[2 * (2 * m + k) + 1];
      float t1r = br * wr - bi * wi, t1i = br * wi + bi * wr;
      float t2r = cr * w2r - ci * w2i, t2i = cr * w2i + ci * w2r;
      of_[2 * k]           = t0r + t1r + t2r;
      of_[2 * k + 1]       = t0i + t1i + t2i;
      of_[2 * (m + k)]     = t0r + (t1r * w3r - t1i * w3i) + (t2r * w3br - t2i * w3bi);
      of_[2 * (m + k) + 1] = t0i + (t1r * w3i + t1i * w3r) + (t2r * w3bi + t2i * w3br);
      of_[2 * (2 * m + k)]     = t0r + (t1r * w3br - t1i * w3bi) + (t2r * w3r - t2i * w3i);
      of_[2 * (2 * m + k) + 1] = t0i + (t1r * w3bi + t1i * w3br) + (t2r * w3i + t2i * w3r);
    }
  } else {
    for (int k = 0; k < m; k++) {
      cplxf twiddled[7];
      for (int r = 0; r < radix; r++) {
        cplxf w = root_at(ctx, (long)r * k * scale, inverse);
        twiddled[r] = sub[r * m + k] * w;
      }
      for (int j = 0; j < radix; j++) {
        cplxf sum = 0;
        for (int r = 0; r < radix; r++) {
          cplxf w2 = root_at(ctx, (long)j * r * (ctx->n / radix), inverse);
          sum += twiddled[r] * w2;
        }
        out[j * m + k] = sum;
      }
    }
  }
}

void dft_run(dft_ctx_t* ctx, const cplxf* in, cplxf* out, int inverse)
{
  fft_rec_p(ctx, in, 1, 0, 1, out, ctx->n, inverse, ctx->scratch);
}

/* In-place iterative radix-4 FFT for the 1024-pt DL demod (no scratch: the recursive one needs ~16 KB).
 * Forward only, interleaved re,im, natural order in and out; twiddles from flash root1024_table. */
#include "fft1024_r4.h"
#include "fft1024_r4rev.h"
#include "sdr_os.h"
static float* g_w4r_ram;
static float* w4r_ram(void){ if(!g_w4r_ram){ g_w4r_ram=sdr_malloc(sizeof(float)*4096); if(g_w4r_ram) memcpy(g_w4r_ram, espdsp_w4r, sizeof(float)*4096);} return g_w4r_ram?g_w4r_ram:(float*)espdsp_w4r; }
extern int dsps_fft4r_fc32_aes3_(float* data, int N, float* table, int table_size);
/* base-4 digit reversal (log4(1024) = 5), in place. */
static void bitrev4_1024(float* d)
{
  for (int i = 0; i < 1024; i++) {
    int xx = r4rev1024[i];
    if (i < xx) {
      float r = d[2*i], im = d[2*i+1];
      d[2*i] = d[2*xx]; d[2*i+1] = d[2*xx+1];
      d[2*xx] = r; d[2*xx+1] = im;
    }
  }
}
void fft1024_fwd(float* d)
{
  (void)dsps_fft4r_fc32_aes3_(d, 1024, w4r_ram(), 2048);
  bitrev4_1024(d);
}

/* sc16 block-float forward 1024-pt FFT (esp-dsp's S3 kernel, ~4x faster than the float one). Each of the 10
 * stages halves, so the output is DFT/1024 and stays int16 (input +-512 x 32). Twiddles in flash (w16_1024.h).
 * The constant scale cancels in the equalizer. */
#include "w16_1024.h"

/* Bit reversal: swap the columns selected by the opposite five-bit halves. */
static void bitrev1024_sc16(int16_t *d)
{
  static const uint8_t reverse5[32] = {
    0, 16, 8, 24, 4, 20, 12, 28, 2, 18, 10, 26, 6, 22, 14, 30,
    1, 17, 9, 25, 5, 21, 13, 29, 3, 19, 11, 27, 7, 23, 15, 31,
  };
  typedef uint32_t alias_pair __attribute__((may_alias));
  alias_pair *pairs = (alias_pair *)d;
  for (unsigned row = 1; row < 32; row++) {
    alias_pair *upper = pairs + row * 32;
    alias_pair *lower = pairs + reverse5[row];
    for (unsigned i = 0; i < row; i++, lower += 32) {
      unsigned column = reverse5[i];
      uint32_t saved = upper[column];
      upper[column] = *lower;
      *lower = saved;
    }
  }
}

/* esp-dsp's S3 sc16 kernel is linked in; we supply the two symbols it references (the flag is const: flash). */
extern int dsps_fft2r_sc16_aes3_(int16_t* data, int N, int16_t* w);
const uint8_t dsps_fft2r_sc16_initialized = 1;
__attribute__((visibility("hidden"))) int dsp_is_power_of_two(int x) { return x > 0 && (x & (x - 1)) == 0; }

/* Forward 1024-pt FFT, in place, int16 interleaved, natural order in and out. */
void fft1024_fwd_sc16(int16_t* d)
{
  (void)dsps_fft2r_sc16_aes3_(d, 1024, (int16_t*)w16_1024_table);
  bitrev1024_sc16(d);
}
