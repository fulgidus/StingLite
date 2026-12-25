/* SPDX-FileCopyrightText: Copyright (C) 2013-2026 Software Radio Systems Limited */
/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Written for this project except turbo and map_dec's trellis, which follow srsRAN 4G's turbo decoder
 * (turbodecoder_iter.h). See enb_pusch.h. Portable C on three vector kernels (enb_pusch_pie.h).
 *
 * Front end: per 8 words one table complex multiply-accumulate each (as enb_prach.c), then the block sum times a
 * float phasor. Back end: the direct DFT of all symbols bin pair by bin pair (one int16 phasor for all), then per
 * symbol equalizer, mixed-radix inverse DFT and soft bits in float; turbo decoding in int16. */
#include "enb_pusch.h"
#include "enb_pusch_pie.h"

#include <complex.h>
#include <math.h>
#include <stdbool.h>
#include <string.h>

#include "srsran/phy/common/sequence.h"
#include "srsran/phy/common/zc_sequence.h"
#include "srsran/phy/fec/cbsegm.h"
#include "srsran/phy/utils/primes.h"

#define TAU   6.283185307179586
#define FS    16000000.0
#define WPT   (16.0 / 30.72)    /* words per Ts */
#define DEC   8                 /* boxcar: 16 -> 2 MS/s */
#define NWIN  133               /* decimated samples per DFT window: 66.5 of the 66.67 us */
#define BACK  36                /* the window starts this many words before the useful part (mid CP) */
#define SMOOTH 4                /* channel smoothing: +-4 subcarriers */
#define HALF_ITERS 8            /* turbo: up to 4 iterations (MCS 0 Msg3: no loss vs 8 in the host sweep) */
#define MIN_SNR_DB -7.0f        /* DMRS SNR below which no decode is tried (100% decodes from -4 dB) */
#define LATE_MIN 24.0f          /* words (1.5 us) off the expected arrival: the windows follow the UE, */
#define LATE_MAX 160.0f         /* up to 10 us */
#define LLR_AMP 32.0f           /* soft bit of a noiseless symbol */

#define RX_I(w) ((int32_t)((w) << 12) >> 22)
#define RX_Q(w) ((int32_t)((w) << 22) >> 22)

/* The grant's band centre in slot 0..1 relative to the RX LO, Hz. */
static double centre_hz(const struct enb_pusch_cfg *c, int slot)
{
	return (12.0 * (c->rb_start + slot * c->hop) + 6.0 * c->nprb - 6.0 * c->nprb_ul) * 15000.0;
}

/* Words a + j^k b, k = -1, 0, 1: a coarse shift of -k fs/4 (4 MHz) folded into a pair sum. */
static inline __attribute__((always_inline)) void pair(int k, uint32_t a, uint32_t b, int32_t *r, int32_t *i)
{
	*r = RX_I(a) + (k == 0 ? RX_I(b) : k > 0 ? -RX_Q(b) : RX_Q(b));
	*i = RX_Q(a) + (k == 0 ? RX_Q(b) : k > 0 ? RX_I(b) : -RX_I(b));
}

/* iq->s[lo, hi) from the 8-word blocks at w: four pairs (k = -q: the shift of q 4 MHz), each times the residual
 * mixer at its centre (t[], Q14, with the (-1)^(q m) of the coarse shift), the sum times a float phasor per block
 * (1/8192: |sum| <= 11586 fits int16), a recursion from the first block's (over a subframe it drifts by 1 mrad at
 * most; no double and no sine in the loop: the capture's buffer is the downlink's). In all e^(-j wm t), t after w,
 * with a mild droop of the pair sums (cos(pi f / 16 MHz) at the residual f, smooth across the band). */
static inline __attribute__((always_inline)) void decimate(int k, const uint32_t *w, double wm, double wr,
							   struct enb_pusch_iq *iq, int lo, int hi, int dc_i, int dc_q)
{
	int32_t tr[4], ti[4];
	int64_t sr4 = 0, si4 = 0;
	for (int m = 0; m < 4; m++) {
		const float g = (k & m & 1 ? -16384.0f : 16384.0f), a = (float)wr * ((float)(2 * m) + 0.5f);
		tr[m] = (int32_t)lroundf(g * cosf(a));
		ti[m] = -(int32_t)lroundf(g * sinf(a));
		sr4 += tr[m], si4 += ti[m];
	}
	/* The receiver's DC offset in a block's sum, taken out: a 0 Hz line half a subcarrier off the grid, 1 LSB of it
	 * as strong at the nearest subcarriers as a UE at 20 dB. Only without a coarse shift: with one the block sum has it
	 * 17 dB down and, for the grants in use (PRBs 4..6, the PUCCH edges), 0.4 MHz or more outside the band. */
	const int32_t dr = k ? 0 : (int32_t)((dc_i * sr4 - dc_q * si4) / 8), di = k ? 0 : (int32_t)((dc_i * si4 + dc_q * sr4) / 8);
	const float step = (float)fmod(wm * DEC, TAU), ph = (float)fmod(wm * DEC * lo, TAU);
	const float sr = cosf(step), si = -sinf(step);
	float pc = cosf(ph) / 8192.0f, ps = -sinf(ph) / 8192.0f;
	for (int i = lo; i < hi; i++) {
		const uint32_t *x = w + DEC * i;
		int32_t ar = -dr, ai = -di;
		for (int m = 0; m < 4; m++) {
			int32_t a, b;
			pair(k, x[2 * m], x[2 * m + 1], &a, &b);
			ar += a * tr[m] - b * ti[m];
			ai += a * ti[m] + b * tr[m];
		}
		iq->s[2 * i] = (int16_t)((float)ar * pc - (float)ai * ps);
		iq->s[2 * i + 1] = (int16_t)((float)ar * ps + (float)ai * pc);
		const float np = pc * sr - ps * si;
		ps = pc * si + ps * sr;
		pc = np;
	}
}

/* Grant checks: the PRBs of both slots inside the band. */
static int bad(const struct enb_pusch_cfg *c)
{
	const int rb1 = (int)c->rb_start + c->hop;
	return c->nprb < 1 || c->rb_start + c->nprb > c->nprb_ul || rb1 < 0 || rb1 + (int)c->nprb > (int)c->nprb_ul;
}

int enb_pusch_front(const struct enb_pusch_cfg *c, const uint32_t *words, int n, double sf_start,
		    struct enb_pusch_iq *iq)
{
	if (bad(c)) return -1;
	const double e = sf_start + c->delay_us * FS * 1e-6;   /* the UE's subframe start */
	const long w = lround(e), lo = w >= 0 ? 0 : (7 - w) / DEC, end = n - w >= 0 ? (n - w) / DEC : 0;
	const long hi = end < ENB_PUSCH_NIQ ? end : ENB_PUSCH_NIQ;
	iq->t0 = (float)((double)w - e);
	iq->lo = (int16_t)(lo < hi ? lo : hi);
	iq->hi = (int16_t)hi;
	memset(iq->s, 0, sizeof(iq->s));
	for (int slot = 0; slot < 2; slot++) {   /* one band per slot (slot 1 from sample 1000), or one for both */
		const int a = slot && c->hop ? ENB_PUSCH_NIQ / 2 : iq->lo, b = c->hop && !slot ? ENB_PUSCH_NIQ / 2 : iq->hi;
		const int i0 = a > iq->lo ? a : iq->lo, i1 = b < iq->hi ? b : iq->hi;
		const double f = centre_hz(c, slot) + c->cfo_hz, wm = TAU * f / FS;
		const int q = f > 2e6 ? 1 : f < -2e6 ? -1 : 0;   /* the band within 2 MHz of DC after the coarse shift */
		const double wr = TAU * (f - 4e6 * q) / FS;
		if (q == 0) decimate(0, words + w, wm, wr, iq, i0, i1, c->dc_i, c->dc_q);
		else if (q > 0) decimate(-1, words + w, wm, wr, iq, i0, i1, 0, 0);
		else decimate(1, words + w, wm, wr, iq, i0, i1, 0, 0);
		if (!c->hop) break;
	}
	return 0;
}

struct rx {
	const struct enb_pusch_iq *iq;
	int m;                      /* subcarriers */
	double wc[2];               /* rad/word of the band centre, per slot */
	int shift;                  /* of the correlations: no lane saturates */
	float late;                 /* the arrival after delay_us, words: moves the windows, not their phase reference */
};

static void rx_init(struct rx *x, const struct enb_pusch_cfg *c, const struct enb_pusch_iq *iq)
{
	unsigned peak = 0;
	for (int i = 2 * iq->lo; i < 2 * iq->hi; i++) peak |= (unsigned)(iq->s[i] < 0 ? -iq->s[i] : iq->s[i]);
	*x = (struct rx){iq, 12 * (int)c->nprb, {TAU * centre_hz(c, 0) / FS, TAU * centre_hz(c, 1) / FS},
			 32 - __builtin_clz(34U * peak | 1U), 0.0f};
}

/* Useful part of SC-FDMA symbol l (0..13), in words after the subframe start (normal CP: 160 Ts, then 144). */
static double useful(int l)
{
	return ((l / 7) * 15360 + 160 + (l % 7) * 2192) * WPT;
}

/* The first sample of symbol l's window (moved by late as far as the capture goes), or -1 when it was not captured. Its bins (transform) times
 * e^(j (*ph + *step i)) refer to the symbol's useful start: the window starts elsewhere, and the mixer ran from the
 * first word. */
static int window(const struct rx *x, int l, float *ph, float *step)
{
	const double u = useful(l) - (double)x->iq->t0;   /* words after the front end's first word */
	const long lo = x->iq->lo, hi = x->iq->hi - NWIN;
	long k0 = lround((u - BACK) / DEC);
	if (k0 >= lo && k0 <= hi) k0 = lround(fmin((double)hi, fmax((double)lo, (u + (double)x->late - BACK) / DEC)));
	*step = (float)((u - (double)DEC * (double)k0 - (DEC - 1) / 2.0) * (15000.0 * TAU / FS));   /* a sample's centroid */
	*ph = (float)fmod(x->wc[l / 7] * u, TAU) - *step * ((float)x->m - 1.0f) / 2.0f;
	return k0 < lo || k0 > hi ? -1 : (int)k0;
}

/* The M subcarriers of the captured symbols, int16 I/Q, 2 M per symbol in the order sym_at (a missing one's are left).
 * q: 272 words, 16-byte aligned. Bins +-(p + 1/2) 15 kHz around the centre share the phasor e^(-j f t). */
static const uint8_t sym_at[14] = {3, 10, 0, 1, 2, 4, 5, 6, 7, 8, 9, 11, 12, 13};   /* a PUSCH's DMRS, then its data */
static void transform(const struct rx *x, int16_t *out, uint32_t *q)
{
	const int h = x->m / 2;
	int k0[14];
	float a, b;
	for (int j = 0; j < 14; j++) k0[j] = window(x, sym_at[j], &a, &b);
	memset(q, 0, 8 * ENB_PUSCH_CORR);
	for (int p = 0; p < h; p++) {
		const float w = ((float)p + 0.5f) * (float)(DEC * 15000.0 * TAU / FS), gr = cosf(w), gi = -sinf(w);
		float qr = 32767.0f, qi = 0.0f;
		for (int k = 0; k < NWIN; k++) {   /* each twice: against I and Q */
			q[k] = (uint32_t)((int32_t)qr & 0xffff) * 0x10001U;
			q[ENB_PUSCH_CORR + k] = (uint32_t)((int32_t)qi & 0xffff) * 0x10001U;
			const float nq = qr * gr - qi * gi;
			qi = qr * gi + qi * gr;
			qr = nq;
		}
		int16_t *o = out, v[16] __attribute__((aligned(16)));
		for (int j = 0; j < 14; j++, o += 2 * x->m) {
			if (k0[j] < 0) continue;
			const struct enb_pusch_corr c = {x->iq->s + 2 * k0[j], (const int16_t *)q, v, x->shift};
			enb_pusch_corr_core(&c);
			const int rr = v[0] + v[2] + v[4] + v[6], ir = v[1] + v[3] + v[5] + v[7];
			const int ri = v[8] + v[10] + v[12] + v[14], ii = v[9] + v[11] + v[13] + v[15];
			o[2 * (h + p)] = (int16_t)((rr - ii) >> 3);
			o[2 * (h + p) + 1] = (int16_t)((ri + ir) >> 3);
			o[2 * (h - 1 - p)] = (int16_t)((rr + ii) >> 3);
			o[2 * (h - 1 - p) + 1] = (int16_t)((ir - ri) >> 3);
		}
	}
}

/* v(i) = v(i) e^(j (ph + step i)) */
static void turn(float *v, int m, float ph, float step)
{
	const float sr = cosf(step), si = sinf(step);
	float pr = cosf(ph), pi = sinf(ph);
	for (int i = 0; i < m; i++) {
		const float a = v[2 * i], b = v[2 * i + 1], np = pr * sr - pi * si;
		v[2 * i] = a * pr - b * pi;
		v[2 * i + 1] = a * pi + b * pr;
		pi = pr * si + pi * sr;
		pr = np;
	}
}

/* out(i) = b(i) conj(g(i)) e^(j (ph + step i)) */
static void match(const int16_t *b, const float *g, int m, float ph, float step, float *out)
{
	for (int i = 0; i < m; i++) {
		const float r = b[2 * i], q = b[2 * i + 1];
		out[2 * i] = r * g[2 * i] + q * g[2 * i + 1];
		out[2 * i + 1] = q * g[2 * i] - r * g[2 * i + 1];
	}
	turn(out, m, ph, step);
}

/* The sum of h(i + lag) conj(h(i)), n terms. */
static void lagged(const float *h, int lag, int n, float *sr, float *si)
{
	*sr = *si = 0.0f;
	for (const float *a = h, *b = h + 2 * lag; a < h + 2 * n; a += 2, b += 2) {
		*sr += b[0] * a[0] + b[1] * a[1];
		*si += b[1] * a[0] - b[0] * a[1];
	}
}

/* The DMRS base sequence of group u, v 0 (36.211 5.5.1). From 3 PRBs on the phase -pi q k (k + 1) / n, k = i mod n, is
 * reduced in integers: zc_sequence.c's large arguments make cosf and sinf slow. */
static int dmrs_base(uint32_t u, int m, float *r)
{
	if (m < 36) return srsran_zc_sequence_generate_lte(u, 0, 0.0f, (uint32_t)m / 12U, (cf_t *)r);
	const int n = srsran_prime_lower_than((uint32_t)m), q = (2 * n * (int)(u + 1U) + 31) / 62;
	for (int i = 0; i < m; i++) {
		const int k = i % n, t = q * (k * (k + 1) / 2 % n) % n;
		const float a = (float)TAU * (float)t / (float)n;
		r[2 * i] = cosf(a);
		r[2 * i + 1] = -sinf(a);
	}
	return 0;
}

/* The DMRS cyclic shift of slot ns, n_PN (36.211 5.5.2.1) as a phase per subcarrier: 8 bits of the
 * c_init = floor(pci / 30) 2^5 + pci mod 30 sequence from 56 ns. */
static float dmrs_step(uint32_t pci, unsigned ns)
{
	srsran_sequence_state_t q;
	float c[8];
	srsran_sequence_state_init(&q, (pci / 30U) << 5 | pci % 30U);
	srsran_sequence_state_advance(&q, 56U * ns);
	srsran_sequence_state_gen_f(&q, 1.0f, c, 8);
	unsigned n_pn = 0;
	for (int i = 0; i < 8; i++) n_pn |= (unsigned)(c[i] < 0.0f) << i;
	return (float)(TAU / 12.0) * (float)(n_pn % 12U);
}

/* Inverse DFT (no scaling) of the n inputs in(0), in(s), ..., n s = m: decimation in time, any radices.
 * tw: e^(j 2 pi i / m). */
static void idft(const float *in, float *out, int n, int s, const float *tw)
{
	if (n == 1) {
		out[0] = in[0];
		out[1] = in[1];
		return;
	}
	int r = 2;
	while (n % r) r++;
	const int d = n / r;
	for (int i = 0; i < r; i++) idft(in + 2 * i * s, out + 2 * i * d, d, s * r, tw);
	for (float *a = out, *b = out + 2 * d; r == 2 && a < out + 2 * d; a += 2, b += 2, tw += 2 * s) {
		const float tr = b[0] * tw[0] - b[1] * tw[1], ti = b[0] * tw[1] + b[1] * tw[0];
		b[0] = a[0] - tr;
		b[1] = a[1] - ti;
		a[0] += tr;
		a[1] += ti;
	}
	for (int k = 0; r > 2 && k < d; k++) {
		float t[2 * r];
		for (int i = 0; i < r; i++) {
			const float *a = out + 2 * (k + i * d), *w = tw + 2 * i * k * s;
			t[2 * i] = a[0] * w[0] - a[1] * w[1];
			t[2 * i + 1] = a[0] * w[1] + a[1] * w[0];
		}
		for (int u = 0; u < r; u++) {
			float ar = t[0], ai = t[1];
			for (int i = 1; i < r; i++) {
				const float *w = tw + 2 * (i * u % r) * d * s;
				ar += t[2 * i] * w[0] - t[2 * i + 1] * w[1];
				ai += t[2 * i] * w[1] + t[2 * i + 1] * w[0];
			}
			out[2 * (k + u * d)] = ar;
			out[2 * (k + u * d) + 1] = ai;
		}
	}
}

/* The hard decisions of l and their CRC24A (over the block and its CRC: 0): 1 when valid and not all zero. */
static int check(const int16_t *l, uint8_t *out, int K)
{
	uint32_t r = 0, byte = 0, any = 0;
	for (int i = 0; i < K; i++) {
		const uint32_t bit = l[i] > 0;
		byte = byte << 1 | bit;
		r = r << 1 ^ (((r >> 23) ^ bit) & 1U ? 0x864cfbU : 0U);
		if (i % 8 == 7) out[i / 8] = (uint8_t)byte;
		if (i < K - 24) any |= bit;
	}
	return any && (r & 0xffffffU) == 0;
}

/* The max-log-MAP decoder of srsRAN's trellis over windows of TW bits: each window's backward metrics are trained
 * from TW bits beyond it (or from the terminated tail), so only 8 x (2 TW + 2) of them are kept. x: systematic plus a
 * priori soft bits, y: parity, K + 3 each (the tail). |x| <= XMAX: the metrics stay below 2^15 over a window. The K
 * output LLRs go to out[QPP(k)] (f1, f2; 1, 0: in order). */
#define TW   32
#define XMAX 255
static const int16_t map_sign[5][8] = {{-256, 256, 256, -256, -256, 256, 256, -256}, {-1, 1, -1, 1, 1, -1, 1, -1},
				       {-256, 256, -256, 256, 256, -256, 256, -256}, {-1, -1, 1, 1, 1, 1, -1, -1},
				       {-1, 0, -1, 0, 0, -1, 0, -1}};
static void map_dec(const int16_t *x, const int8_t *y, int K, int16_t *bw, int16_t *out, unsigned f1, unsigned f2)
{
	struct enb_pusch_map w = {.out = out, .step = (f1 + f2) % (unsigned)K, .delta = 2U * f2 % (unsigned)K, .K = (uint32_t)K};
	memcpy(w.sign, map_sign, sizeof(w.sign));
	for (int i = 1; i < 8; i++) w.al[i] = -10000;   /* both ends of the block in state 0 */
	for (int a = 0; a < K; a += TW) {
		const int s = a + 2 * TW < K ? a + 2 * TW : K + 3;
		for (int i = 1; i < 8 && s > K; i++) w.end[i] = -10000;
		w.n = s - 1 - a;   /* beta_k for k = s - 1 .. a + 1 */
		w.bw = bw + 8 * (w.n - 1);
		w.x = x + s - 1;
		w.y = y + s - 1;
		enb_pusch_beta_core(&w);
		w.n = a + TW < K ? TW : K - a;
		w.bw = bw;
		w.x = x + a;
		w.y = y + a;
		enb_pusch_alpha_core(&w);
	}
}

static inline int16_t clip(int v, int lim)
{
	return (int16_t)(v > lim ? lim : v < -lim ? -lim : v);
}

/* srsRAN's turbo iteration (turbodecoder_iter.h) on map_dec. d: the three streams of K + 4 soft bits (+: bit 1; 36.212
 * 5.1.3.2.2's tail); x: K + 3, a1, e1: K int16s; bw: 8 x (2 TW + 2), 16-byte aligned. Stops at the first CRC-valid,
 * non-zero block. 1, or 0. */
extern const uint32_t f1_list[], f2_list[];
static int turbo(int8_t *d, int16_t *x, int16_t *a1, int16_t *e1, int16_t *bw, int K, uint8_t *out)
{
	const int ci = srsran_cbsegm_cbindex((uint32_t)K), n = K + 4;
	const unsigned f1 = f1_list[ci], f2 = f2_list[ci];
	int8_t tail[12];   /* x z x z x z of encoder 1, then of encoder 2 */
	for (int i = 0; i < 12; i++) tail[i] = d[i % 3 * n + K + i / 3];
	for (int i = 0; i < 6; i++) d[(1 + i / 3) * n + K + i % 3] = tail[2 * i + 1];
	memset(a1, 0, sizeof(int16_t) * (size_t)K);
	memset(e1, 0, sizeof(int16_t) * (size_t)K);
	for (int it = 0; it < HALF_ITERS; it++) {
		for (int t = 0; t < 3; t++) x[K + t] = tail[6 * (it & 1) + 2 * t];
		if (!(it & 1)) {   /* decoder 1: systematic + decoder 2's extrinsic */
			for (int k = 0; k < K; k++) {
				x[k] = clip(d[k] + a1[k] - e1[k], XMAX);
				a1[k] = (int16_t)(x[k] - d[k]);
			}
			map_dec(x, d + n, K, bw, e1, 1, 0);
		} else {   /* decoder 2 on the interleaved systematic + decoder 1's extrinsic */
			for (int k = 0; k < K; k++) e1[k] = clip(e1[k] - a1[k], XMAX);
			for (unsigned i = 0; i < (unsigned)K; i++) x[i] = e1[(f1 + f2 * i) % (unsigned)K * i % (unsigned)K];
			map_dec(x, d + 2 * n, K, bw, a1, f1, f2);
		}
		if (check(it & 1 ? a1 : e1, out, K)) return 1;
	}
	return 0;
}

/* Channel de-interleaver (e = (12 row + column) 2 + bit, sent column by column) and rate de-matching of the E soft
 * bits into d's three streams (36.212 5.1.4.1): from column 24 rv + 2 of the circular buffer (32 columns of R of
 * stream 0, then 32 of pairs of streams 1 and 2), skipping the nd dummies, summing the repetitions. */
static void dematch(const int8_t *llr, int E, unsigned rv, int8_t *d, int K)
{
	static const uint8_t perm[32] = {0, 16, 8, 24, 4, 20, 12, 28, 2, 18, 10, 26, 6, 22, 14, 30,
					 1, 17, 9, 25, 5, 21, 13, 29, 3, 19, 11, 27, 7, 23, 15, 31};
	const int n = K + 4, R = (n + 31) / 32, nd = 32 * R - n;
	int c = 24 * (int)rv + 2;
	if (c >= 32) c = 32 + (c - 32) / 2;
	memset(d, 0, (size_t)(3 * n));
	const int8_t *p = llr;
	for (int e = 0;; c = (c + 1) % 64)
		for (int r = 0; r < R; r++)
			for (int s = c >= 32; s <= 2 * (c >= 32); s++) {
				int y = 32 * r + perm[c % 32] + (s == 2) - nd;
				if (y == n) y = -nd;
				if (y < 0) continue;
				if (e == E) return;
				int8_t *o = d + s * n + y;
				*o = (int8_t)clip(*o + *p, 127);
				p += e++ % 2 ? E / 12 - 1 : 1;   /* the pair, then the next column, then the next row */
				if (p >= llr + E) p -= E - 2;
			}
}

/* Work: the demodulator's (the 14 symbols' bins, over them the equalizer and the E soft bits, three float vectors; q
 * over those) or the turbo decoder's (a1, e1, the window, the block), whichever is larger; then the decoder input and x, in
 * the consumed iq or after it. */
#define DEMOD_BYTES(m) (56L * (m) + (24L * (m) > 8 * ENB_PUSCH_CORR ? 24L * (m) : 8 * ENB_PUSCH_CORR))
#define TURBO_BYTES(K) (4L * (K) + 16L * (2 * TW + 2) + (K) / 8)
#define INPUT_BYTES(K) ((3L * (K) + 13) / 2 * 2 + 2L * ((K) + 3))

static int decode(const struct enb_pusch_cfg *c, const struct enb_pusch_iq *iq, void *work, int work_size, void *s2,
		  long s2_size, uint8_t *pdu, int pdu_cap, struct enb_pusch_res *r, bool alias)
{
	memset(r, 0, sizeof(*r));
	const int K = (int)c->tbs + 24, m = 12 * (int)c->nprb, E = 24 * m, pad = (int)(-(uintptr_t)work & 15U);
	const long a = ((DEMOD_BYTES(m) > TURBO_BYTES(K) ? DEMOD_BYTES(m) : TURBO_BYTES(K)) + 15) & ~15L;
	work = (uint8_t *)work + pad;
	work_size -= pad;
	if (!s2) {
		s2 = (uint8_t *)work + a;
		s2_size = work_size - a;
	}
	if (bad(c) || c->tbs % 8 || srsran_cbsegm_cbindex((uint32_t)K) < 0 || c->rv > 3 || c->sf > 9 ||
	    c->pci > 503 || pdu_cap < (int)c->tbs / 8 || work_size < a || s2_size < INPUT_BYTES(K))
		return -1;
	struct rx x;
	rx_init(&x, c, iq);
	const int16_t *bins = work;   /* 4 m of the DMRS, then the data symbols' */
	float *hs = work, *y = hs + 14 * m, *tw = y + 2 * m, *out = tw + 2 * m, *h = y, *ref = out;

	/* Least squares on each DMRS (symbols 3 and 10) the capture holds. */
	int have[2];
estimate:
	transform(&x, work, (uint32_t *)y);
	if (dmrs_base(c->pci % 30U, m, ref) != 0) return -1;
	for (int s = 0; s < 2; s++) {
		float ph, step;
		have[s] = window(&x, 3 + 7 * s, &ph, &step) >= 0;
		if (have[s]) match(bins + 2 * m * s, ref, m, ph, step - dmrs_step(c->pci, 2 * c->sf + s), h + 2 * m * s);
	}
	if (!have[0] && !have[1]) return -1;
	/* Both: their phase drift over the 0.5 ms (the residual CFO), h = the mean at symbol 3's phase. */
	float phi = 0.0f, sr, si;
	const int l_ref = have[0] ? 3 : 10;
	if (have[0] && have[1]) {
		lagged(h, m, m, &sr, &si);
		phi = atan2f(si, sr);
		turn(h + 2 * m, m, -phi, 0.0f);
		if (alias) phi -= copysignf((float)TAU, phi);
		for (int i = 0; i < 2 * m; i++) h[i] = 0.5f * (h[i] + h[2 * m + i]);
	} else if (!have[0]) {
		memcpy(h, h + 2 * m, 8 * m);
	}
	/* Delay slope across subcarriers: the phase step of h(i + lag) conj(h(i)), lag 1, then refined at lags 6 and
	 * M / 2 (each within the previous one's ambiguity); smooth with it taken out; noise from what that removes. */
	const int lags[3] = {1, 6, m / 2};
	float slope = 0.0f;
	for (int j = 0; j < 3; j++) {
		const float cr = cosf(slope * (float)lags[j]), ci = sinf(slope * (float)lags[j]);
		lagged(h, lags[j], m - lags[j], &sr, &si);
		slope += atan2f(si * cr - sr * ci, sr * cr + si * ci) / (float)lags[j];
	}
	turn(h, m, 0.0f, -slope);
	float noise = 0.0f, dof = 0.0f, power = 0.0f;
	for (int i = 0; i < m; i++) {
		const int lo = i < SMOOTH ? 0 : i - SMOOTH, hi = i + SMOOTH < m ? i + SMOOTH : m - 1;
		const float g = 1.0f / (float)(hi - lo + 1);
		float ar = 0.0f, ai = 0.0f;
		for (int k = lo; k <= hi; k++) {
			ar += h[2 * k];
			ai += h[2 * k + 1];
		}
		hs[2 * i] = ar *= g;
		hs[2 * i + 1] = ai *= g;
		const float er = h[2 * i] - ar, ei = h[2 * i + 1] - ai;
		noise += er * er + ei * ei;
		dof += 1.0f - g;
		power += ar * ar + ai * ai;
	}
	const float n0 = noise / dof * (float)(have[0] + have[1]) + 1e-30f;   /* per RE, one DMRS's units */
	r->snr_db = 10.0f * log10f(power / (float)m / n0 + 1e-12f);
	r->ta_us = (float)c->delay_us - slope * (float)(1e6 / (TAU * 15000.0));
	r->cfo_hz = phi * (float)(1.0 / (TAU * 0.5e-3));
	if (r->snr_db < MIN_SNR_DB) return -1;   /* noise (-7..-15 dB): skip the data symbols and the turbo decoder */
	/* Out of the windows' +-2.3 us (half the CP): the neighbour symbols leak in. Once more, on the arrival found. */
	const float late = slope * (float)(-FS / (TAU * 15000.0));
	if (x.late == 0.0f && fabsf(late) > LATE_MIN) {
		x.late = fmaxf(-LATE_MAX, fminf(LATE_MAX, late));
		goto estimate;
	}

	/* MMSE equalizer: hs = H / (|H|^2 + n0), its conjugate the gain; mu = the mean of H's part. */
	float mu = 1e-6f;
	for (int i = 0; i < m; i++) {
		const float p = hs[2 * i] * hs[2 * i] + hs[2 * i + 1] * hs[2 * i + 1], g = 1.0f / (p + n0);
		hs[2 * i] *= g;
		hs[2 * i + 1] *= g;
		mu += p * g / (float)m;
	}
	/* Data symbols: equalize, de-precode (inverse DFT), QPSK soft bits, descramble. */
	for (int i = 0; i < m; i++) {
		tw[2 * i] = 1.0f;
		tw[2 * i + 1] = 0.0f;
	}
	turn(tw, m, 0.0f, (float)TAU / (float)m);
	srsran_sequence_state_t sq;
	srsran_sequence_state_init(&sq, (uint32_t)c->rnti << 14 | c->sf << 9 | c->pci);
	int8_t *llr = (int8_t *)(hs + 2 * m);
	for (int j = 0; j < 12; j++) {
		const int l = sym_at[2 + j];
		int8_t *o = llr + 2 * m * j;
		float ph, step;
		if (window(&x, l, &ph, &step) < 0) {
			memset(o, 0, 2 * m);
			srsran_sequence_state_advance(&sq, 2 * m);
			continue;
		}
		ph -= phi * (float)((useful(l) - useful(l_ref)) / (useful(10) - useful(3)));
		match(bins + 2 * m * (2 + j), hs, m, ph, step - slope, y);
		idft(y, out, m, 1, tw);
		/* The precoder is DFT / sqrt(M): a noiseless QPSK component leaves the plain inverse DFT at
		 * mu sqrt(M) / sqrt(2); the descrambling signs carry the scale to LLR_AMP and the sign to + for bit 1. */
		srsran_sequence_state_gen_f(&sq, -LLR_AMP * 1.41421356f / (sqrtf((float)m) * mu), y, 2 * m);
		for (int k = 0; k < 2 * m; k++) {
			const float v = out[k] * y[k];
			o[k] = (int8_t)((int)((v > 127.0f ? 127.0f : v < -127.0f ? -127.0f : v) + 128.5f) - 128);
		}
	}

	int8_t *d = s2;
	int16_t *a1 = work, *e1 = a1 + K, *bw = e1 + K;   /* K a multiple of 8: bw 16-byte aligned */
	uint8_t *block = (uint8_t *)(bw + 8 * (2 * TW + 2));
	dematch(llr, E, c->rv, d, K);
	r->crc_ok = turbo(d, (int16_t *)(d + (3 * K + 13) / 2 * 2), a1, e1, bw, K, block);
	if (!r->crc_ok) return -1;
	memcpy(pdu, block, c->tbs / 8);
	return (int)c->tbs / 8;
}

int enb_pusch_decode(const struct enb_pusch_cfg *c, const struct enb_pusch_iq *iq, void *work, int work_size,
		     uint8_t *pdu, int pdu_cap, struct enb_pusch_res *r)
{
	const int n = decode(c, iq, work, work_size, NULL, 0, pdu, pdu_cap, r, false);
	/* A UE just come from another cell may be 1.4 kHz off: a good signal without CRC may be its CFO beyond +-1 kHz. */
	return n > 0 || r->snr_db < 0.0f || r->cfo_hz == 0.0f ? n : decode(c, iq, work, work_size, NULL, 0, pdu, pdu_cap, r, true);
}

int enb_pusch_decode_iq(const struct enb_pusch_cfg *c, struct enb_pusch_iq *iq, void *work, int work_size,
			uint8_t *pdu, int pdu_cap, struct enb_pusch_res *r)
{
	return decode(c, iq, work, work_size, iq, (long)sizeof(*iq), pdu, pdu_cap, r, false);
}

int enb_pusch_sr(const struct enb_pusch_cfg *c, const struct enb_pusch_iq *iq, const float *ref, void *work,
		 float *metric)
{
	*metric = 0.0f;
	if (bad(c) || c->nprb != 1) return -1;
	struct rx x;
	rx_init(&x, c, iq);
	uint32_t *q = (uint32_t *)((uint8_t *)work + (-(uintptr_t)work & 15U));
	int16_t *bins = (int16_t *)(q + 2 * ENB_PUSCH_CORR);
	float *y = (float *)(bins + 14 * 24), *h = y + 24, energy = 0.0f, ph, step;   /* h: per slot, 12 REs combined over its symbols */
	int ns[2] = {0, 0};
	memset(h, 0, sizeof(float) * 48);
	transform(&x, bins, q);
	for (int j = 0; j < 14; j++) {
		const int l = sym_at[j];
		if (window(&x, l, &ph, &step) < 0) continue;
		match(bins + 24 * j, ref + 24 * l, 12, ph, step, y);
		for (int k = 0; k < 24; k++) {
			h[24 * (l / 7) + k] += y[k];
			energy += y[k] * y[k];   /* |ref| = 1 */
		}
		ns[l / 7]++;
	}
	if (!ns[0] && !ns[1]) return -1;
	/* An arrival off delay_us turns into a phase step across the subcarriers: its lag-1 estimate (both slots, within
	 * +-1.4 us: a quarter of the 5.6 us between cyclic shifts, the other resources of the PRB) is taken out, then each
	 * slot is summed coherently. */
	float sr[2], si[2], coh = 0.0f;
	for (int s = 0; s < 2; s++) lagged(h + 24 * s, 1, 11, &sr[s], &si[s]);
	const float lim = (float)(TAU / 48.0), slope = fmaxf(-lim, fminf(lim, atan2f(si[0] + si[1], sr[0] + sr[1])));
	for (int s = 0; s < 2; s++) {
		float ar = 0.0f, ai = 0.0f;
		turn(h + 24 * s, 12, 0.0f, -slope);
		for (int k = 0; k < 12; k++) {
			ar += h[24 * s + 2 * k];
			ai += h[24 * s + 2 * k + 1];
		}
		if (ns[s]) coh += (ar * ar + ai * ai) / (float)(12 * ns[s]);
	}
	*metric = energy > 0.0f ? coh * (float)(12 * (ns[0] + ns[1])) / energy : 0.0f;
	return *metric >= ENB_PUSCH_SR_MIN;
}
