/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* m4_prach_test: the tower's PRACH detector (m4/enb_prach.c) against the S3 UE's own preamble generator
 * (components/modem/phy10/prach_gen.c, compiled unchanged) through a model of the air and the tower's receiver.
 *
 * UE side, as rach_send_preamble + lte_stage_waveform: prach_gen(root 128, zone 5, RAPID) gives the DAC words of
 * the preamble at fixture RB 7 (40 MS/s, I in bits 9:0); the stager rotates them by (prach_rb - 7) x 180 kHz
 * and the two bank seams drop 14 samples each (the DAC holes). The UE's LO offset and the opposite
 * digital shift cancel, so only the relative shift is modelled.
 * Air: delay d (fractional), complex white noise; SNR is the preamble's power over the noise in the PRACH band
 * (839 x 1.25 kHz), the 3GPP convention (the noise over the full 16 MHz capture is 11.8 dB higher).
 * Tower side: windowed-sinc resampling 40 -> 16 MS/s, the 10-bit ADC (round, clip), RX words (I in 19:10).
 * Every RAPID at four delays, noise-free but for the ADC: index and delay. */
#include "enb_prach.h"
#include "prach_gen.h"
#include "rx_host.h"

#define CAP 16380
#define FS_TX 40e6
#define FS_RX 16e6
#define RS_HALF 48
#define RS_PH 256
#define BW_PRACH (839 * 1250.0)

static double rs_tab[(2 * RS_HALF + 1) * RS_PH + 1];

static void rs_init(void)
{
	for (int i = 0; i <= (2 * RS_HALF) * RS_PH; i++) rs_tab[i] = rs_kernel((double)i / RS_PH - RS_HALF);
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

static unsigned noise = 12345;
static const double sigma_iq = 12.0;   /* ADC noise per I/Q in steps, over the full 16 MHz */
static const double preamble_db = 30.0;     /* in the PRACH band */
static const double sf_start = 20e-6 * FS_RX;   /* the capture starts 20 us before the PRACH's subframe */

/* Capture words[CAP]: the preamble `rapid` on PRB prach_rb, arriving d_us after the subframe start. */
static void make_capture(int rapid, double d_us, uint32_t *words, int prach_rb)
{
	static double cr[CAP], ci[CAP];
	double psig = 0.0;
	int nsig = 0;
	memset(cr, 0, sizeof(cr));
	memset(ci, 0, sizeof(ci));
	static double xr[PRACH_GEN_WORDS], xi[PRACH_GEN_WORDS];
	const int16_t *x = preamble((unsigned)rapid);
	const double shift = (prach_rb - 7) * 180e3;
	for (int j = 0; j < (int)PRACH_GEN_WORDS; j++) {   /* the stager's rotation */
		const double ph = 2.0 * M_PI * shift * j / FS_TX;
		xr[j] = x[2 * j] * cos(ph) - x[2 * j + 1] * sin(ph);
		xi[j] = x[2 * j] * sin(ph) + x[2 * j + 1] * cos(ph);
	}
	for (int i = 0; i < CAP; i++) {
		const double p = ((i - sf_start) / FS_RX - d_us * 1e-6) * FS_TX;   /* source position */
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
	const double noise_band = 2.0 * sigma_iq * sigma_iq * BW_PRACH / FS_RX;
	const double g = sqrt(noise_band * pow(10.0, preamble_db / 10.0) / (psig / nsig));
	for (int i = 0; i < CAP; i++) {
		long a = lround(g * cr[i] + sigma_iq * gauss(&noise)), b = lround(g * ci[i] + sigma_iq * gauss(&noise));
		a = a > 511 ? 511 : a < -512 ? -512 : a;
		b = b > 511 ? 511 : b < -512 ? -512 : b;
		words[i] = ((uint32_t)(a & 0x3ff) << 10) | (uint32_t)(b & 0x3ff);
	}
}

static struct enb_prach det;
static uint32_t capture_words[CAP];

int main(void)
{
	const struct enb_prach_cfg cfg = ENB_PRACH_CFG_DEFAULT;
	const double ds[4] = {0.0, 5.3, 12.7, 18.0};
	int bad = 0;
	double emax = 0.0;
	rs_init();
	if (enb_prach_init(&det, &cfg) != 0) { fprintf(stderr, "init\n"); return 1; }
	for (int r = 0; r < 52; r++)
		for (int k = 0; k < 4; k++) {
			struct enb_prach_det out[8];
			make_capture(r, ds[k], capture_words, 4);
			const int got = enb_prach_detect(&det, capture_words, CAP, sf_start, 0.0, out, 8);
			const double e = got > 0 ? out[0].delay_us - ds[k] : 99;
			if (got != 1 || (int)out[0].rapid != r || fabs(e) > 0.4) {
				bad++;
				printf("  RAPID %2d d %5.1f: %d det, first rapid %d delay %.2f metric %.0f\n", r, ds[k], got,
				       got ? (int)out[0].rapid : -1, got ? out[0].delay_us : 0.0, got ? out[0].metric : 0.0);
			}
			if (fabs(e) > emax && got > 0) emax = fabs(e);
		}
	printf("sweep: 52 RAPIDs x 4 delays: %d bad, max delay error %.3f us\n", bad, emax);
	return bad != 0;
}
