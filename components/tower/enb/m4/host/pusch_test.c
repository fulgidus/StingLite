/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Host test of m4/enb_pusch.c against the S3 UE's own Msg3 encoder (lte_phy msg3_real_encode.c, compiled into this
 * file to reach its frequency-domain output, g_msg3_state) and, for the scheduling-request detector, its PUCCH
 * format 1/1a builder (pucch1a.c, placed as the UE's stage_pucch1a_frame). The test SC-FDMA-modulates that output (36.211 5.6,
 * evaluated at each 16 MS/s word: any fractional start, no resampler), with the UE's per-symbol peak normalization,
 * a delay, a CFO, a random phase and AWGN, packs 10-bit RX words and decodes.
 *   pusch_test          all cases
 *   pusch_test quick    fewer seeds (the ASan/UBSan build) */
#include <complex.h>
#include <stdio.h>
#include <stdlib.h>
#include <time.h>

#include "sdr_os.h"

/* What the host stub sdr_os.h leaves out (single-threaded here), as the real sdr_os.h. */
typedef long sdr_atomic_t;
typedef long sdr_atomic_val_t;
static inline sdr_atomic_val_t sdr_atomic_get(const sdr_atomic_t *t) { return *t; }
static inline sdr_atomic_val_t sdr_atomic_set(sdr_atomic_t *t, sdr_atomic_val_t v) { sdr_atomic_val_t o = *t; *t = v; return o; }
static inline sdr_atomic_val_t sdr_atomic_or(sdr_atomic_t *t, sdr_atomic_val_t v) { sdr_atomic_val_t o = *t; *t |= v; return o; }
static inline sdr_atomic_val_t sdr_atomic_and(sdr_atomic_t *t, sdr_atomic_val_t v) { sdr_atomic_val_t o = *t; *t &= v; return o; }
static inline sdr_atomic_val_t sdr_atomic_dec(sdr_atomic_t *t) { return (*t)--; }
static inline bool sdr_atomic_cas(sdr_atomic_t *t, sdr_atomic_val_t o, sdr_atomic_val_t v)
{
	if (*t != o) return false;
	*t = v;
	return true;
}
static inline uint32_t sdr_us_to_cycles(uint32_t us) { return us * SDR_CYCLES_PER_US; }

#include "msg3_real_encode.c"
#include "enb_pusch.h"
#include "enb_frame.h" /* ENB_PCI */

/* The encoder's radio and PIE paths: never called here. */
void esp_sdr_tx_cpu_own(void) { abort(); }
int esp_sdr_tx_fire_frame(const size_t counts[3], uint32_t t) { (void)counts; (void)t; abort(); }
int esp_sdr_tx_loop_begin_on(enum esp_sdr_rate rate, uint32_t mhz) { (void)rate; (void)mhz; abort(); }
void esp_sdr_tx_loop_end(void) { abort(); }
void lte_ul_rotate_iq_words(uint32_t *w, unsigned g, uint32_t *v, uint32_t s) { (void)w; (void)g; (void)v; (void)s; abort(); }
void pie_pack_uplink_words_flash(const int16_t *td, unsigned in, uint32_t *dst, unsigned n)
{ (void)td; (void)in; (void)dst; (void)n; abort(); }
int pie_ul_symbol_sc16(const struct lte_ul_symbol *a, int l, float cs, unsigned ns, int16_t *out)
{ (void)a; (void)l; (void)cs; (void)ns; (void)out; abort(); }

#define TAU 6.283185307179586
#define FS 16000000.0
#define NW 18000            /* capture words */
#define SF0 900.37          /* the tower's subframe start in the capture (words) */

static uint64_t rng = 0x9e3779b97f4a7c15ULL;
static uint32_t rnd(void)
{
	rng ^= rng << 13;
	rng ^= rng >> 7;
	rng ^= rng << 17;
	return (uint32_t)(rng >> 32);
}
static double urand(void) { return (rnd() + 0.5) / 4294967296.0; }
static double gauss(void) { return sqrt(-2.0 * log(urand())) * cos(TAU * urand()); }

/* ---- the UE's frame: the encoder's 14 symbols, then 36.211 5.6 ------------------------------------------- */

static struct lte_ul_symbol sym[14];
static double gain[14];     /* the UE's per-symbol peak normalization */

/* SC-FDMA baseband at t Ts after the subframe start (0 outside it). */
static double complex sc_fdma(double t)
{
	if (t < 0.0 || t >= 30720.0) return 0.0;
	const int slot = (int)(t / 15360.0);
	const double tt = t - 15360.0 * slot;
	const int k = tt < 2208.0 ? 0 : 1 + (int)((tt - 2208.0) / 2192.0);
	const double u = 15360.0 * slot + (k ? 2208.0 + (k - 1) * 2192.0 + 144.0 : 160.0);
	const struct lte_ul_symbol *s = &sym[7 * slot + k];
	const double complex z = cexp(I * TAU * (t - u) / 2048.0);
	double complex acc = 0.0;
	for (int i = (int)s->count - 1; i >= 0; i--) acc = acc * z + s->bins[i];
	return gain[7 * slot + k] * acc * cexp(I * TAU * (s->first_subcarrier + 0.5) * (t - u) / 2048.0);
}

/* Encode one PUSCH (the grant of c, I_MCS mcs, the PDU of c->tbs / 8 bytes) with the UE's encoder and set up the
 * modulator. */
static void ue_gain(void);
static int ue_encode(const struct enb_pusch_cfg *c, unsigned mcs, const uint8_t *pdu)
{
	const struct esp_sdr_pusch_allocation g = {.rnti = c->rnti, .rb_start = c->rb_start, .rb_count = c->nprb,
						   .mcs = mcs, .slot = 2 * c->sf, .pci = c->pci,
						   .bandwidth_prbs = c->nprb_ul, .rv = c->rv};
	if (esp_sdr_pusch_block_size(&g) != (int)c->tbs / 8) return -1;
	const int rc = esp_sdr_pusch_encode_staged(&g, pdu, c->tbs / 8);
	if (rc != 0) return rc;
	for (int l = 0; l < 14; l++) sym[l] = msg3_symbol_allocation(g_msg3_state, l);
	ue_gain();
	return 0;
}

/* A PUCCH format 1/1a frame (ack false with the SR's d(0) = 1) placed as the UE's stage_pucch1a_frame. */
static struct lte_pucch1a_frame ue_pucch;
static int ue_pucch1a(const struct esp_sdr_pucch1a_config *p, bool ack)
{
	if (lte_pucch1a_build(p, ack, &ue_pucch) != 0) return -1;
	for (int l = 0; l < 14; l++)
		sym[l] = (struct lte_ul_symbol){.bins = ue_pucch.symbols[l], .count = 12,
						.first_subcarrier = (int)ue_pucch.prb[l / 7] * 12 - (int)p->bandwidth_prbs * 6};
	ue_gain();
	return 0;
}

/* The UE's per-symbol peak normalization of sym[]. */
static void ue_gain(void)
{
	for (int l = 0; l < 14; l++) {
		gain[l] = 1.0;
		double peak = 0.0;   /* at 15.36 MS/s, as the UE's transform */
		const double t0 = 15360.0 * (l / 7) + (l % 7 ? 2208.0 + (l % 7 - 1) * 2192.0 : 0.0);
		for (double t = t0; t < t0 + 2208.0 - (l % 7 ? 16.0 : 0.0); t += 2.0) {
			const double a = cabs(sc_fdma(t));
			if (a > peak) peak = a;
		}
		gain[l] = 1.0 / peak;
	}
}

/* The capture: the UE's subframe at SF0 + delay, CFO, phase, per-RE SNR (INFINITY: clean, peak 400). */
static uint32_t words[NW];
static double complex xs[NW];
static void capture(double delay_us, double cfo_hz, double snr_db)
{
	const double sf = SF0 + delay_us * 16.0, ph = TAU * urand();
	double p = 0.0;
	for (int w = 0; w < NW; w++) {
		xs[w] = sc_fdma((w - sf) * 1.92) * cexp(I * (TAU * cfo_hz * w / FS + ph));
		p += creal(xs[w] * conj(xs[w]));
	}
	/* Per RE: the subframe's mean power over its subcarriers; noise per word = that x (16 MHz / 15 kHz) / SNR. */
	const double p_re = p / 16000.0 / sym[0].count, sigma = 30.0;
	const double amp = isinf(snr_db) ? 400.0 : sigma * sqrt(pow(10.0, snr_db / 10.0) / (p_re * FS / 15000.0));
	for (int w = 0; w < NW; w++) {
		double a = amp * creal(xs[w]), b = amp * cimag(xs[w]);
		if (!isinf(snr_db)) {
			a += sigma * M_SQRT1_2 * gauss();
			b += sigma * M_SQRT1_2 * gauss();
		}
		const long i = lround(a < -512 ? -512 : a > 511 ? 511 : a), q = lround(b < -512 ? -512 : b > 511 ? 511 : b);
		words[w] = ((uint32_t)i & 0x3ffU) << 10 | ((uint32_t)q & 0x3ffU);
	}
}

static int failures;
#define CHECK(cond, ...) do { if (!(cond)) { failures++; printf("  FAIL: " __VA_ARGS__); printf("\n"); } } while (0)

/* The firmware's buffers: enb_prach's p->y (8 KB) for the front end's output, p->c (8 KB) for the back end. */
static float ybuf[2048], cbuf[2048];
static uint8_t big[65536];   /* larger grants' work */
static int work_size = sizeof(cbuf), consume;   /* consume: enb_pusch_decode_iq (the iq as decoder input) */
static double front_us, back_us;
static int ndec;
static double now_us(void)
{
	struct timespec t;
	clock_gettime(CLOCK_MONOTONIC, &t);
	return t.tv_sec * 1e6 + t.tv_nsec * 1e-3;
}

/* Front end (the only reader of words) then back end, timed. */
static int rx(const struct enb_pusch_cfg *c, const uint32_t *w, int n, double sf_start, uint8_t *pdu, int cap,
	      struct enb_pusch_res *r)
{
	struct enb_pusch_iq *iq = (struct enb_pusch_iq *)ybuf;
	const double t0 = now_us();
	if (enb_pusch_front(c, w, n, sf_start, iq) != 0) return -1;
	const double t1 = now_us();
	void *work = work_size > (int)sizeof(cbuf) ? (void *)big : cbuf;
	const int ret = consume ? enb_pusch_decode_iq(c, iq, work, work_size, pdu, cap, r)
				: enb_pusch_decode(c, iq, work, work_size, pdu, cap, r);
	front_us += t1 - t0;
	back_us += now_us() - t1;
	ndec++;
	return ret;
}

/* Encode a random PDU, capture, receive words[skip, end); 1 when that PDU comes back. */
static int trial(const struct enb_pusch_cfg *c, unsigned mcs, double delay_us, double cfo_hz, double snr_db, int skip,
		 int end, struct enb_pusch_res *r)
{
	uint8_t pdu[256], got[256];
	const int len = (int)c->tbs / 8;
	for (int i = 0; i < len; i++) pdu[i] = (uint8_t)rnd();
	if (ue_encode(c, mcs, pdu) != 0) return -1;
	capture(delay_us, cfo_hz, snr_db);
	const int n = rx(c, words + skip, end - skip, SF0 - skip, got, sizeof(got), r);
	return n == len && r->crc_ok && memcmp(pdu, got, len) == 0;
}

/* The tower's Msg3 grant (enb_m4.c): PRBs 4..6 of 50, MCS 0 (TBS 56), subframe 6, TC-RNTI 0x0100. */
static const struct enb_pusch_cfg grant = {.pci = ENB_PCI, .nprb_ul = 50, .rb_start = 4, .nprb = 3, .tbs = 56, .sf = 6,
					   .rnti = 0x0100};

int main(int argc, char **argv)
{
	const int quick = argc > 1 && strcmp(argv[1], "quick") == 0, seeds = quick ? 3 : 20;
	struct enb_pusch_cfg c = grant;
	struct enb_pusch_res r;

	printf("[0] anchor: the test modulator vs the UE's own symbol transform (lte_ul_symbol_sc16)\n");
	{
		const uint8_t pdu[7] = {0x00, 0x52, 0x31, 0x9a, 0x0e, 0x77, 0xa6};
		ue_encode(&c, 0, pdu);
		static int16_t out[2 * (1024 + 80 + 1) + 16];
		double worst = 1.0;
		for (int l = 0; l < 14; l++) {
			const unsigned start = (l / 7) * 7680U + (l % 7) * 1096U + (l % 7 ? 8U : 0U);
			const int len = lte_ul_symbol_sc16(&sym[l], l, 0.0f, start, out);
			const int16_t *td = out + 2 * (1024 + 80 - len);
			double complex xy = 0.0;
			double xx = 0.0, yy = 0.0;
			for (int i = 0; i < len; i++) {
				const double complex a = td[2 * i] + I * td[2 * i + 1], b = sc_fdma(2.0 * (start + i));
				xy += a * conj(b);
				xx += creal(a * conj(a));
				yy += creal(b * conj(b));
			}
			const double rho = cabs(xy) / sqrt(xx * yy);
			if (rho < worst) worst = rho;
			/* The UE's int16 block-float FFT: ~-30 dB of rounding noise. */
			CHECK(rho > 0.998 && fabs(carg(xy)) < 0.01, "symbol %d: correlation %.5f phase %.4f", l, rho, carg(xy));
		}
		printf("    worst |correlation| over the 14 symbols %.6f\n", worst);
	}

	printf("[1] clean: random PDUs, TC-RNTIs, subframes 1/6/7, rv 0/3, delay 1.3 us, CFO 120 Hz\n");
	for (int i = 0; i < 8; i++) {
		c.rnti = (uint16_t)(i < 4 ? 0x0100 + i : 1 + rnd() % 0xfff0);
		c.sf = i % 3 == 0 ? 6 : i % 3 == 1 ? 1 : 7;
		c.rv = i & 1 ? 3 : 0;
		const int ok = trial(&c, 0, 1.3, 120.0, INFINITY, 0, NW, &r);
		printf("    rnti 0x%04x sf %u rv %u: %s  snr %.1f dB  ta %.3f us  cfo %.1f Hz\n", c.rnti, c.sf, c.rv,
		       ok ? "ok" : "FAIL", r.snr_db, r.ta_us, r.cfo_hz);
		CHECK(ok, "clean decode");
		CHECK(fabs(r.ta_us - 1.3) < 0.05 && fabs(r.cfo_hz - 120.0) < 5.0, "clean estimates");
	}
	c = grant;
	printf("    other grants (clean): PCI, PRBs, I_MCS, TBS\n");
	const struct { uint32_t pci; unsigned rb, nprb, mcs; } gr[] = {{1, 20, 4, 5}, {503, 0, 1, 0}, {100, 47, 2, 2}, {300, 30, 6, 10}};
	for (unsigned i = 0; i < sizeof(gr) / sizeof(gr[0]); i++) {
		struct enb_pusch_cfg o = c;
		o.pci = gr[i].pci, o.rb_start = gr[i].rb, o.nprb = gr[i].nprb, o.sf = 7, o.rv = i & 3;
		const struct esp_sdr_pusch_allocation g = {.rb_start = o.rb_start, .rb_count = o.nprb, .mcs = gr[i].mcs,
							   .pci = o.pci, .bandwidth_prbs = 50};
		o.tbs = 8 * (unsigned)esp_sdr_pusch_block_size(&g);
		work_size = o.nprb == 3 ? (int)sizeof(cbuf) : (int)sizeof(big);
		const int ok = trial(&o, gr[i].mcs, 0.4, -80.0, INFINITY, 0, NW, &r);
		work_size = sizeof(cbuf);
		printf("    PCI %3u PRBs %2u..%2u I_MCS %2u TBS %4u rv %u: %s  snr %.1f dB  ta %.3f us  cfo %.1f Hz\n", o.pci,
		       o.rb_start, o.rb_start + o.nprb - 1, gr[i].mcs, o.tbs, o.rv, ok ? "ok" : "FAIL", r.snr_db, r.ta_us,
		       r.cfo_hz);
		CHECK(ok, "grant %u", i);
	}
	printf("    large TBs in the firmware's buffers (8 KB work, the 8 KB iq consumed), I_MCS 10: a 127-byte\n"
	       "    RRCConnectionSetupComplete + its PDCP/RLC/MAC headers needs TBS ~1100 (8 PRBs: 7 is no width of an LTE uplink, 36.211 5.3.3)\n");
	consume = 1;
	for (unsigned nprb = 6; nprb <= 8; nprb += 2) {
		struct enb_pusch_cfg o = c;
		o.rb_start = 10, o.nprb = nprb, o.sf = 6, o.rnti = 0x0100;
		const struct esp_sdr_pusch_allocation g = {.rb_start = o.rb_start, .rb_count = nprb, .mcs = 10, .pci = o.pci,
							   .bandwidth_prbs = 50};
		o.tbs = 8 * (unsigned)esp_sdr_pusch_block_size(&g);
		int ok = 0, n = 0;
		printf("    %u PRBs TBS %4u: clean", nprb, o.tbs);
		for (int k = 0; k < 4; k++, n++) {
			o.rv = (unsigned)k;
			ok += trial(&o, 10, 1.0, 150.0, INFINITY, 0, NW, &r) == 1;
		}
		printf(" %d/%d (rv 0..3)", ok, n);
		CHECK(ok == n, "%u PRBs clean", nprb);
		o.rv = 0;
		for (int snr = 2; snr <= 8; snr += 2) {
			int okk = 0;
			for (int k = 0; k < seeds; k++) okk += trial(&o, 10, 2.0 * urand(), 600.0 * urand() - 300.0, snr, 0, NW, &r) == 1;
			printf(", %d dB %d%%", snr, 100 * okk / seeds);
			if (snr >= 8) CHECK(okk == seeds, "%u PRBs at %d dB: %d of %d", nprb, snr, okk, seeds);
		}
		printf("\n");
	}
	consume = 0;
	printf("    known receiver CFO removed (cfg.cfo_hz = arrival offset), 5 dB:\n");
	for (int f = -1500; f <= 1500; f += 3000) {
		int ok = 0;
		double fe = 0.0;
		c.cfo_hz = f;
		for (int k = 0; k < seeds; k++) {
			ok += trial(&c, 0, 0.5, f, 5.0, 0, NW, &r) == 1;
			fe += r.cfo_hz * r.cfo_hz;
		}
		printf("      %+d Hz: %d of %d, rms residual estimate %.1f Hz\n", f, ok, seeds, sqrt(fe / seeds));
		CHECK(ok == seeds && sqrt(fe / seeds) < 60.0, "cfg.cfo_hz %d", f);
	}
	c.cfo_hz = 0.0;

	printf("[2] SNR per RE sweep, %d seeds each (delay 0..2 us, CFO -300..300 Hz, random phase)\n", seeds);
	printf("    SNR dB:");
	for (int s = -8; s <= 10; s++) printf(" %4d", s);
	printf("\n    decoded:");
	for (int s = -8; s <= 10; s++) {
		int ok = 0;
		for (int k = 0; k < seeds; k++) {
			c.rnti = (uint16_t)(0x0100 + k % 4);
			ok += trial(&c, 0, 2.0 * urand(), 600.0 * urand() - 300.0, s, 0, NW, &r) == 1;
		}
		printf(" %3d%%", 100 * ok / seeds);
		if (s >= 3) CHECK(ok == seeds, "%d dB: %d of %d", s, ok, seeds);
	}
	printf("\n    SNR estimate at 0 / 10 dB: ");
	for (int s = 0; s <= 10; s += 10) {
		double est = 0.0;
		for (int k = 0; k < seeds; k++) {
			trial(&c, 0, 1.0, 0.0, s, 0, NW, &r);
			est += r.snr_db;
		}
		printf("%.1f%s", est / seeds, s ? " dB\n" : " / ");
	}

	printf("[3] timing 0..5 us (receiver told 0) and CFO +-500 Hz, SNR 5 dB\n");
	const int n3 = quick ? 10 : seeds;   /* an rms over 3 seeds passes its limit by chance now and then */
	for (int d = 0; d <= 5; d++) {
		for (int f = -500; f <= 500; f += 500) {
			int ok = 0;
			double te = 0.0, fe = 0.0;
			for (int k = 0; k < n3; k++) {
				ok += trial(&c, 0, d, f, 5.0, 0, NW, &r) == 1;
				te += (r.ta_us - d) * (r.ta_us - d);
				fe += (r.cfo_hz - f) * (r.cfo_hz - f);
			}
			te = sqrt(te / n3);
			fe = sqrt(fe / n3);
			printf("    delay %d us cfo %+4d Hz: %3d%%  rms ta err %.3f us  rms cfo err %.1f Hz\n", d, f,
			       100 * ok / n3, te, fe);
			CHECK(ok == n3, "delay %d cfo %d: %d of %d", d, f, ok, n3);
			CHECK(te < 0.15 && fe < 60.0, "delay %d cfo %d estimates", d, f);
		}
	}
	c.delay_us = 8.3;   /* enb_m4.c M4_DELAY_US */
	{
		int ok = 0;
		for (int k = 0; k < seeds; k++) ok += trial(&c, 0, 8.3 + 0.5 * urand(), 200.0, 3.0, 0, NW, &r) == 1;
		printf("    delay 8.3..8.8 us told 8.3, 3 dB: %d of %d (ta %.2f us)\n", ok, seeds, r.ta_us);
		CHECK(ok == seeds, "told delay");
	}
	c.delay_us = 0.0;
	printf("    capture starting late / ending early (symbols erased), 5 dB:\n");
	const struct { int skip, end; const char *what; } cut[] = {
		{(int)SF0 + 3300, NW, "first 3 symbols lost"},
		{(int)SF0 + 5500, NW, "first 5 lost (incl. DMRS 3)"},
		{0, (int)SF0 + 12900, "last 2 lost"},
		{(int)SF0 + 3300, (int)SF0 + 12900, "first 3 and last 2 lost"},
	};
	for (unsigned i = 0; i < sizeof(cut) / sizeof(cut[0]); i++) {
		int ok = 0;
		for (int k = 0; k < seeds; k++) ok += trial(&c, 0, 0.7, 250.0, 5.0, cut[i].skip, cut[i].end, &r) == 1;
		printf("      %-28s %d of %d\n", cut[i].what, ok, seeds);
		CHECK(ok == seeds, "%s", cut[i].what);
	}

	printf("[4] negatives: wrong RNTI, noise only, all-zero capture (no decode may pass)\n");
	{
		int false_ok = 0, wrong = 0;
		for (int k = 0; k < seeds; k++) {
			uint8_t pdu[7], got[7];
			for (int j = 0; j < 7; j++) pdu[j] = (uint8_t)rnd();
			c.rnti = 0x0101;
			ue_encode(&c, 0, pdu);
			capture(0.5, 0.0, 10.0);
			c.rnti = 0x0102;
			wrong += rx(&c, words, NW, SF0, got, 7, &r) >= 0;
		}
		c.rnti = 0x0100;
		const int noise = quick ? 50 : 500;
		for (int k = 0; k < noise; k++) {
			for (int w = 0; w < NW; w++) {
				const long i = lround(30.0 * gauss()), q = lround(30.0 * gauss());
				words[w] = ((uint32_t)i & 0x3ffU) << 10 | ((uint32_t)q & 0x3ffU);
			}
			uint8_t got[7];
			false_ok += rx(&c, words, NW, SF0, got, 7, &r) >= 0;
		}
		memset(words, 0, sizeof(words));
		uint8_t got[7];
		const int zero = rx(&c, words, NW, SF0, got, 7, &r) >= 0;
		printf("    wrong RNTI: %d of %d passed; noise only: %d of %d; all-zero: %s\n", wrong, seeds, false_ok, noise,
		       zero ? "passed" : "rejected");
		CHECK(wrong == 0 && false_ok == 0 && !zero, "false decode");
		uint8_t small[3];
		CHECK(rx(&c, words, NW, SF0, small, 3, &r) == -1, "pdu_cap");
		c.nprb = 0;
		CHECK(rx(&c, words, NW, SF0, got, 7, &r) == -1, "bad cfg");
		c = grant;
		work_size = 7000;
		CHECK(rx(&c, words, NW, SF0, got, 7, &r) == -1, "work_size");
		work_size = sizeof(cbuf);
	}

	printf("[5] PUCCH scheduling request (enb_pusch_sr) vs the UE's lte_pucch1a_build: resource 11 (enb_m4's),\n"
	       "    subframe 1, SIB2's PUCCH config; capture as on chip: 130..942 us of the subframe, told delay 8.3 us\n");
	{
		const struct esp_sdr_pucch1a_config p = {.pci = ENB_PCI, .resource = 11, .bandwidth_prbs = 50, .cqi_prbs = 1,
							 .cyclic_shifts = 0, .delta_shift = 1, .subframe = 1};
		unsigned prb[2];
		CHECK(esp_sdr_pucch1a_prb(&p, prb) == 0 && prb[0] == 49 && prb[1] == 0, "PRBs %u %u", prb[0], prb[1]);
		const struct enb_pusch_cfg sr = {.pci = ENB_PCI, .nprb_ul = 50, .rb_start = prb[0], .nprb = 1,
						 .hop = (int)prb[1] - (int)prb[0], .sf = 1, .delay_us = 8.3};
		struct lte_pucch1a_frame ref;
		lte_pucch1a_build(&p, false, &ref);
		const int skip = (int)SF0 + 130 * 16, end = skip + 13000;
		float metric;
		/* One trial: the UE's resource res (ack: format 1a ACK, else the SR) at snr; returns the detector's verdict. */
#define SR_TRIAL(res, ack, snr, delay, cfo) \
	(ue_pucch1a(&(struct esp_sdr_pucch1a_config){.pci = p.pci, .resource = (res), .bandwidth_prbs = 50, .cqi_prbs = 1, \
						     .delta_shift = 1, .subframe = p.subframe}, (ack)), \
	 capture((delay), (cfo), (snr)), \
	 enb_pusch_front(&sr, words + skip, end - skip, SF0 - skip, (struct enb_pusch_iq *)ybuf), \
	 enb_pusch_sr(&sr, (const struct enb_pusch_iq *)ybuf, (const float *)ref.symbols, cbuf, &metric))
		for (double d = -1.25; d <= 1.25; d += 0.625) {   /* drift from the delay measured on the UE's Msg3 */
			CHECK(SR_TRIAL(11, false, INFINITY, 8.3 + d, 0.0) == 1, "clean SR");
			printf("    clean, arrival %+.1f us off: metric %.1f (12 x 11 symbols captured = 132)\n", d, metric);
			CHECK(metric > 120.0f, "clean metric %.1f", metric);
		}
		printf("    SNR per RE (arrival 7.3..9.3 us, told 8.3; CFO +-300 Hz):");
		for (int snr = -12; snr <= 0; snr += 2) {
			int ok = 0;
			for (int k = 0; k < 4 * seeds; k++) ok += SR_TRIAL(11, false, snr, 7.3 + 2.0 * urand(), 600.0 * urand() - 300.0) == 1;
			printf(" %d dB %d%%", snr, 100 * ok / (4 * seeds));
			if (snr >= -2) CHECK(ok == 4 * seeds, "SR at %d dB: %d of %d", snr, ok, 4 * seeds);
		}
		printf("\n");
		/* Not ours: other resources of the same PRB pair (the Msg4 ACK at n1PUCCH-AN + CCE 8 = 20, neighbours), the
		 * Msg3 PUSCH, noise; at 10 dB. */
		int other = 0;
		float worst = 0.0f;
		const unsigned res[] = {10, 12, 20, 23, 35};
		for (unsigned i = 0; i < sizeof(res) / sizeof(res[0]); i++)
			for (int ack = 0; ack < 2; ack++) {
				other += SR_TRIAL(res[i], ack, 10.0, 8.3, 100.0) != 0;
				if (metric > worst) worst = metric;
			}
		c = grant;
		{
			const uint8_t pdu[7] = {1, 2, 3, 4, 5, 6, 7};
			ue_encode(&c, 0, pdu);
			capture(8.3, 0.0, 10.0);
			enb_pusch_front(&sr, words + skip, end - skip, SF0 - skip, (struct enb_pusch_iq *)ybuf);
			other += enb_pusch_sr(&sr, (const struct enb_pusch_iq *)ybuf, (const float *)ref.symbols, cbuf, &metric) != 0;
			if (metric > worst) worst = metric;
		}
		const int noise = quick ? 200 : 2000;
		int fa = 0;
		float nmax = 0.0f;
		for (int k = 0; k < noise; k++) {
			for (int w = 0; w < NW; w++) {
				const long i = lround(30.0 * gauss()), q = lround(30.0 * gauss());
				words[w] = ((uint32_t)i & 0x3ffU) << 10 | ((uint32_t)q & 0x3ffU);
			}
			enb_pusch_front(&sr, words + skip, end - skip, SF0 - skip, (struct enb_pusch_iq *)ybuf);
			fa += enb_pusch_sr(&sr, (const struct enb_pusch_iq *)ybuf, (const float *)ref.symbols, cbuf, &metric) != 0;
			if (metric > nmax) nmax = metric;
		}
		printf("    not ours at 10 dB (resources 10 12 20 23 35, SR and ACK; Msg3 PUSCH): %d detected, max metric %.1f\n"
		       "    noise only: %d of %d detected, max metric %.1f (threshold %.0f)\n", other, worst, fa, noise, nmax,
		       ENB_PUSCH_SR_MIN);
		CHECK(other == 0 && fa == 0, "false SR");
		struct enb_pusch_cfg bad = sr;
		bad.hop = -50;
		CHECK(enb_pusch_sr(&bad, (const struct enb_pusch_iq *)ybuf, (const float *)ref.symbols, cbuf, &metric) == -1,
		      "bad hop");
#undef SR_TRIAL
	}

	printf("[6] run time on this host, mean of %d: front end %.0f us, back end %.0f us\n", ndec, front_us / ndec,
	       back_us / ndec);
	printf("\nPUSCH: %s  (%d checks failed)\n", failures ? "FAIL" : "PASS", failures);
	return failures ? 1 : 0;
}
