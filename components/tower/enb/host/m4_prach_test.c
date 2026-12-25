/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* m4_prach_test: the tower's PRACH detector (m4/enb_prach.c) against the S3 UE's own preamble generator
 * (components/modem/phy10/prach_gen.c, compiled unchanged) through a model of the air and the tower's receiver.
 *
 * UE side, as rach_send_preamble + lte_stage_waveform: prach_gen(root 128, zone 5, RAPID) gives the DAC words of
 * the preamble at fixture RB 7 (40 MS/s, I in bits 9:0); the stager rotates them by (prach_rb - 7) x 180 kHz (+ the
 * test CFO) and the two bank seams drop 14 samples each (the DAC holes). The UE's LO offset and the opposite
 * digital shift cancel, so only the relative shift is modelled.
 * Air: delay d (fractional), complex white noise; SNR is the preamble's power over the noise in the PRACH band
 * (839 x 1.25 kHz), the 3GPP convention (the noise over the full 16 MHz capture is 11.8 dB higher).
 * Tower side: windowed-sinc resampling 40 -> 16 MS/s, the 10-bit ADC (round, clip), RX words (I in 19:10). The
 * capture (16380 words) starts `sw` us after the PRACH subframe begins (the TX->RX turn after subframe 0; negative:
 * before).
 *
 *   m4_prach_test sweep              every RAPID, noise-free: index and delay
 *   m4_prach_test fa [n]             noise only: metric distribution (threshold), false alarms
 *   m4_prach_test pd [n] [cfo] [sw]  detection / wrong index / TA error vs SNR (random RAPID 0..51, d 0..18 us)
 *   m4_prach_test late [n]           the same vs the capture start (sw), at a few SNRs
 *   m4_prach_test cfo [n]            the same vs CFO */
#include <math.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "enb_prach.h"
#include "prach_gen.h"

#define CAP 16380
#define FS_TX 40e6
#define FS_RX 16e6
#define RS_HALF 48
#define RS_PH 256
#define BW_PRACH (839 * 1250.0)

static double rs_tab[(2 * RS_HALF + 1) * RS_PH + 1];

static double bessel_i0(double x)
{
	double sum = 1.0, term = 1.0, q = x * x / 4.0;
	for (int k = 1; k < 60; k++) {
		term *= q / ((double)k * k);
		sum += term;
		if (term < 1e-17 * sum) break;
	}
	return sum;
}

/* Low-pass interpolation kernel at 40 MS/s (as host/rx_host.c): cutoff 6 MHz, Kaiser 8 over +-48 inputs. */
static void rs_init(void)
{
	const double a = 2.0 * 6e6 / FS_TX;
	for (int i = 0; i <= (2 * RS_HALF) * RS_PH; i++) {
		const double u = (double)i / RS_PH - RS_HALF, x = a * u, r = u / RS_HALF;
		const double s = fabs(x) < 1e-12 ? 1.0 : sin(M_PI * x) / (M_PI * x);
		rs_tab[i] = fabs(u) >= RS_HALF ? 0.0 : a * s * bessel_i0(8.0 * sqrt(1.0 - r * r)) / bessel_i0(8.0);
	}
}

static unsigned rng = 12345;
static double urand(void)
{
	rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5;
	return (rng + 0.5) / 4294967296.0;
}
static double gauss(void)
{
	double u1 = urand(), u2 = urand();
	return sqrt(-2.0 * log(u1)) * cos(2.0 * M_PI * u2);
}

/* ---- the UE's preamble -------------------------------------------------------------------------------------- */

static struct prach_work work;
static int16_t *pre_cache[64];

struct collect { int16_t *iq; unsigned at; };
static int collect(const uint32_t *w, unsigned count, void *arg)
{
	struct collect *c = arg;
	for (unsigned i = 0; i < count; i++, c->at++) {
		c->iq[2 * c->at] = (int16_t)((int32_t)(w[i] << 22) >> 22);         /* TX word: I in 9:0 */
		c->iq[2 * c->at + 1] = (int16_t)((int32_t)(w[i] << 12) >> 22);     /* Q in 19:10 */
	}
	return 0;
}

static const int16_t *preamble(unsigned rapid)
{
	if (!pre_cache[rapid]) {
		struct collect c = {malloc(sizeof(int16_t) * 2 * PRACH_GEN_WORDS), 0};
		if (!c.iq || prach_gen(&work, 128, 5, rapid, collect, &c) != 0 || c.at != PRACH_GEN_WORDS) {
			fprintf(stderr, "prach_gen failed\n");
			exit(1);
		}
		/* The DAC holes at the two bank seams (lte_stage_waveform, skips {14, 14}). */
		memset(c.iq + 2 * 16380, 0, sizeof(int16_t) * 2 * 14);
		memset(c.iq + 2 * 32774, 0, sizeof(int16_t) * 2 * 14);
		pre_cache[rapid] = c.iq;
	}
	return pre_cache[rapid];
}

/* ---- channel + receiver ------------------------------------------------------------------------------------- */

static const double sigma_iq = 12.0;   /* ADC noise per I/Q in steps, over the full 16 MHz */
static double dmax = 18.0;   /* largest test delay (us); env DMAX */
static double cfo_known;     /* env CFOK: told to the detector as cfg.cfo_hz */
static double hw_off;        /* env HWOFF: a hardware delay (us) added by the channel; DOFF tells the detector */

/* Capture words[CAP]: the preamble `rapid` (or none: rapid < 0) arriving d_us after the subframe start, the capture
 * starting sw_us after it; sf_start (words) returned. snr_db in the PRACH band. */
static double make_capture(int rapid, double d_us, double cfo_hz, double snr_db, double sw_us, uint32_t *words,
			   int prach_rb)
{
	static double cr[CAP], ci[CAP];
	const double sf_start = -sw_us * FS_RX * 1e-6;
	double psig = 0.0;
	int nsig = 0;
	memset(cr, 0, sizeof(cr));
	memset(ci, 0, sizeof(ci));
	if (rapid >= 0) {
		static double xr[PRACH_GEN_WORDS], xi[PRACH_GEN_WORDS];
		const int16_t *x = preamble((unsigned)rapid);
		const double shift = (prach_rb - 7) * 180e3 + cfo_hz;
		for (int j = 0; j < (int)PRACH_GEN_WORDS; j++) {   /* the stager's rotation (and the CFO) */
			const double ph = 2.0 * M_PI * shift * j / FS_TX;
			xr[j] = x[2 * j] * cos(ph) - x[2 * j + 1] * sin(ph);
			xi[j] = x[2 * j] * sin(ph) + x[2 * j + 1] * cos(ph);
		}
		for (int i = 0; i < CAP; i++) {
			const double p = ((i - sf_start) / FS_RX - (d_us + hw_off) * 1e-6) * FS_TX;   /* source position */
			const int lo = (int)ceil(p - RS_HALF), hi = (int)floor(p + RS_HALF);
			if (hi < 0 || lo >= (int)PRACH_GEN_WORDS) continue;
			double ar = 0.0, ai = 0.0;
			for (int j = lo < 0 ? 0 : lo; j <= hi && j < (int)PRACH_GEN_WORDS; j++) {
				const double h = rs_tab[(int)lround((p - j + RS_HALF) * RS_PH)];
				ar += h * xr[j];
				ai += h * xi[j];
			}
			cr[i] = ar;
			ci[i] = ai;
			if (p >= 0 && p < PRACH_GEN_WORDS) {
				psig += ar * ar + ai * ai;
				nsig++;
			}
		}
	}
	const double noise_band = 2.0 * sigma_iq * sigma_iq * BW_PRACH / FS_RX;
	const double g = nsig && psig > 0 ? sqrt(noise_band * pow(10.0, snr_db / 10.0) / (psig / nsig)) : 0.0;
	for (int i = 0; i < CAP; i++) {
		long a = lround(g * cr[i] + sigma_iq * gauss()), b = lround(g * ci[i] + sigma_iq * gauss());
		a = a > 511 ? 511 : a < -512 ? -512 : a;
		b = b > 511 ? 511 : b < -512 ? -512 : b;
		words[i] = ((uint32_t)(a & 0x3ff) << 10) | (uint32_t)(b & 0x3ff);
	}
	return sf_start;
}

static struct enb_prach det;
static uint32_t words[CAP];

static double window_for(double sw_us)
{
	const double nominal = enb_prach_window_nominal_us(&det);
	const double earliest = sw_us + 8.0;   /* the decimators' left tails */
	return earliest > nominal ? earliest : nominal;
}

struct tally { int n, hit, miss, wrong, ta_bad; double err2, errmax; };

static void trial(struct tally *t, double snr, double cfo_max, double sw_us)
{
	const int rapid = (int)(urand() * 52) % 52;
	const double d = urand() * dmax, cfo = (2.0 * urand() - 1.0) * cfo_max;
	const double sf = make_capture(rapid, d, cfo, snr, sw_us, words, 4);
	struct enb_prach_det out[8];
	const int n = enb_prach_detect(&det, words, CAP, sf, window_for(sw_us), out, 8);
	t->n++;
	bool hit = false;
	for (int i = 0; i < n; i++) {
		if ((int)out[i].rapid == rapid) {
			hit = true;
			const double e = out[i].delay_us - d;
			t->err2 += e * e;
			if (fabs(e) > t->errmax) t->errmax = fabs(e);
			if (labs((long)out[i].ta - lround(d / ENB_PRACH_TA_US)) > 1) t->ta_bad++;
		} else {
			t->wrong++;
		}
	}
	if (hit) t->hit++; else t->miss++;
}

static void print_tally(const char *tag, const struct tally *t)
{
	printf("%s  Pd %6.2f%%  miss %4d  wrong-index %4d  TA err rms %.2f us max %.2f us  |TA-err|>1 step %d\n", tag,
	       100.0 * t->hit / t->n, t->miss, t->wrong, t->hit ? sqrt(t->err2 / t->hit) : 0.0, t->errmax, t->ta_bad);
}

int main(int argc, char **argv)
{
	const char *mode = argc > 1 ? argv[1] : "sweep";
	const int n = argc > 2 ? atoi(argv[2]) : 200;
	struct enb_prach_cfg cfg = ENB_PRACH_CFG_DEFAULT;
	if (getenv("THR")) cfg.threshold = (float)atof(getenv("THR"));
	if (getenv("DMAX")) dmax = atof(getenv("DMAX"));
	if (getenv("CFOK")) cfg.cfo_hz = cfo_known = atof(getenv("CFOK"));
	if (getenv("HWOFF")) hw_off = atof(getenv("HWOFF"));
	if (getenv("DOFF")) cfg.delay_offset_us = atof(getenv("DOFF"));
	rs_init();
	if (enb_prach_init(&det, &cfg) != 0) { fprintf(stderr, "init\n"); return 1; }
	printf("detector: root %u zcz %u (Ncs %u, %u per root, %u roots) PRB %u, PRACH centre %.4f MHz, threshold %.1f "
	       "(%.1f dB), window %.2f us\n", cfg.root, cfg.zcz, det.ncs, det.per_root, det.nroots, cfg.prach_rb,
	       det.fc_hz / 1e6, cfg.threshold, 10 * log10(cfg.threshold), enb_prach_window_nominal_us(&det));

	if (!strcmp(mode, "sweep")) {
		/* Every RAPID at four delays, noise-free apart from the ADC (SNR +30 dB in band). */
		const double ds[4] = {0.0, 5.3, 12.7, dmax};
		int bad = 0;
		double emax = 0.0;
		for (int r = 0; r < 52; r++)
			for (int k = 0; k < 4; k++) {
				const double sf = make_capture(r, ds[k], 0.0, 30.0, -20.0, words, 4);
				struct enb_prach_det out[8];
				const int got = enb_prach_detect(&det, words, CAP, sf, 0.0, out, 8);
				const double e = got > 0 ? out[0].delay_us - ds[k] : 99;
				if (got != 1 || (int)out[0].rapid != r || fabs(e) > 0.4) {
					bad++;
					printf("  RAPID %2d d %5.1f: %d det, first rapid %d delay %.2f metric %.0f\n", r, ds[k], got,
					       got ? (int)out[0].rapid : -1, got ? out[0].delay_us : 0.0, got ? out[0].metric : 0.0);
				}
				if (fabs(e) > emax && got > 0) emax = fabs(e);
				if (got > 1 && getenv("DBG"))
					for (int j = 0; j < got; j++)
						printf("    det %d: rapid %u delay %.2f metric %.1f (%.1f dB below first)\n", j, out[j].rapid,
						       out[j].delay_us, out[j].metric, 10 * log10(out[0].metric / out[j].metric));
				if (r == 10 && k == 2)
					printf("  e.g. RAPID 10, d 12.7 us: rapid %u delay %.3f us TA %u metric %.0f (%.1f dB)\n",
					       out[0].rapid, out[0].delay_us, out[0].ta, out[0].metric, 10 * log10(out[0].metric));
			}
		printf("sweep: 52 RAPIDs x 4 delays: %d bad, max delay error %.3f us\n", bad, emax);
		return bad != 0;
	}
	if (!strcmp(mode, "fa")) {
		/* Noise only: the largest metric over all 52 windows per capture. */
		float *mx = malloc(sizeof(float) * n);
		int fa = 0;
		for (int i = 0; i < n; i++) {
			const double sf = make_capture(-1, 0, 0, 0, -20.0, words, 4);
			struct enb_prach_det out[8];
			fa += enb_prach_detect(&det, words, CAP, sf, 0.0, out, 8) > 0;
			float m = 0.0f;
			for (unsigned v = 0; v < 52; v++) if (enb_prach_metric(&det, v) > m) m = enb_prach_metric(&det, v);
			mx[i] = m;
		}
		for (int i = 1; i < n; i++)   /* insertion sort */
			for (int j = i; j > 0 && mx[j] < mx[j - 1]; j--) { float t = mx[j]; mx[j] = mx[j - 1]; mx[j - 1] = t; }
		printf("noise only, %d captures: max metric per capture: median %.1f, 99%% %.1f, 99.9%% %.1f, max %.1f\n", n,
		       mx[n / 2], mx[(int)(n * 0.99)], mx[(int)(n * 0.999) < n ? (int)(n * 0.999) : n - 1], mx[n - 1]);
		printf("false alarms at threshold %.1f: %d / %d (%.3f%%)\n", cfg.threshold, fa, n, 100.0 * fa / n);
		return 0;
	}
	if (!strcmp(mode, "pd")) {
		const double cfo = argc > 3 ? atof(argv[3]) : 0.0, sw = argc > 4 ? atof(argv[4]) : -20.0;
		printf("pd: %d trials per SNR, CFO uniform +-%.0f Hz, capture start %.0f us (window %.1f us)\n", n, cfo, sw,
		       window_for(sw));
		for (double snr = -24; snr <= -6; snr += 2) {
			struct tally t = {0};
			for (int i = 0; i < n; i++) trial(&t, snr, cfo, sw);
			char tag[32];
			snprintf(tag, sizeof(tag), "SNR %+5.1f dB", snr);
			print_tally(tag, &t);
		}
		return 0;
	}
	if (!strcmp(mode, "late")) {
		static const double sws[] = {-20, 50, 100, 150, 200, 300, 400};
		static const double snrs[] = {-18, -14, -10};
		for (unsigned s = 0; s < 3; s++)
			for (unsigned k = 0; k < sizeof(sws) / sizeof(sws[0]); k++) {
				struct tally t = {0};
				for (int i = 0; i < n; i++) trial(&t, snrs[s], 0.0, sws[k]);
				char tag[64];
				snprintf(tag, sizeof(tag), "SNR %+3.0f dB, capture +%3.0f us (window %5.1f)", snrs[s], sws[k],
					 window_for(sws[k]));
				print_tally(tag, &t);
			}
		return 0;
	}
	if (!strcmp(mode, "cfo")) {
		static const double cfos[] = {0, 200, 400, 600, 800, 1000, 1500};
		for (unsigned k = 0; k < sizeof(cfos) / sizeof(cfos[0]); k++)
			for (int sgn = -1; sgn <= 1; sgn += 2) {
				if (cfos[k] == 0 && sgn < 0) continue;
				struct tally t = {0};
				for (int i = 0; i < n; i++) {
					/* fixed CFO: trial() draws uniformly, so draw here instead */
					const int rapid = (int)(urand() * 52) % 52;
					const double d = urand() * dmax;
					const double sf = make_capture(rapid, d, sgn * cfos[k], -14.0, -20.0, words, 4);
					struct enb_prach_det out[8];
					const int got = enb_prach_detect(&det, words, CAP, sf, 0.0, out, 8);
					bool hit = false;
					t.n++;
					for (int j = 0; j < got; j++) {
						if ((int)out[j].rapid == rapid) {
							hit = true;
							const double e = out[j].delay_us - d;
							t.err2 += e * e;
							if (fabs(e) > t.errmax) t.errmax = fabs(e);
							if (labs((long)out[j].ta - lround(d / ENB_PRACH_TA_US)) > 1) t.ta_bad++;
						} else t.wrong++;
					}
					if (hit) t.hit++; else t.miss++;
				}
				char tag[48];
				snprintf(tag, sizeof(tag), "SNR -14 dB, CFO %+5.0f Hz", sgn * cfos[k]);
				print_tally(tag, &t);
			}
		return 0;
	}
	fprintf(stderr, "modes: sweep | fa [n] | pd [n] [cfo] [sw] | late [n] | cfo [n]\n");
	return 2;
}
