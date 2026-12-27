/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Independent host verification of the tower PRACH detector (m4/enb_prach.c).
 *
 * The synthesizer here does NOT reuse any of enb_prach.c: it builds a 3GPP TS 36.211 5.7.2/5.7.3 format-0
 * preamble from first principles -- Zadoff-Chu root sequence x_u(n)=exp(-j pi u n(n+1)/839), cyclic-shifted by
 * C_v, a *brute-force* 839-point DFT onto the PRACH subcarriers (not enb_prach.c's / prach_gen.c's closed-form
 * DFT), then a direct continuous sum of the 839 tones at each 16 MS/s sample. The CP, a fractional timing delay
 * and a CFO all fall out exactly with no resampler. Samples are packed in the RX word layout the detector reads
 * (I in bits 19:10, Q in 9:0). If the detector's internal closed-form ZC / subcarrier conventions disagree with
 * the spec, a spec-built preamble will not be detected (or detected at the wrong RAPID/TA), so the test is real.
 *
 * Tests: (A) clean detect -> right RAPID, TA within 1 step, metric > threshold, at several RAPIDs incl. root and
 * window edges; (B) noise-only and all-zero -> no (bounded) false detection; (C) two preambles at once (same root
 * and cross root) -> both found; (D) CFO: told cfo_hz removed. */
#include "enb_prach.h"
#include "esp_sdr/prach_tables.h"	/* standard constants: the brute-force DFT below is what makes this independent */
#include "rx_host.h"

#define NZC 839
#define CAP 16380
#define FS_RX 16.0e6
#define DF_RA 1250.0         /* PRACH subcarrier spacing, Hz */
#define TCP_US 103.125       /* format 0 CP */
#define TSEQ_US 800.0

static unsigned phys_root(unsigned logical)
{
	logical %= 838U;
	return (logical & 1U) ? (unsigned)NZC - zc_roots[logical / 2] : zc_roots[logical / 2];
}

/* Brute-force DFT X(k) = sum_n x_{u,v}(n) exp(-j2pi n k/839), x_{u,v}(n)=x_u((n+cv) mod 839),
 * x_u(m)=exp(-j pi u m(m+1)/839). Integer phase reduction mod 839 for accuracy. */
static void zc_dft(unsigned u, unsigned cv, double *Xr, double *Xi)
{
	double xr[NZC], xi[NZC];
	for (unsigned n = 0; n < NZC; n++) {
		const unsigned m = (n + cv) % NZC;
		const unsigned e = (unsigned)((uint64_t)u * (m * (m + 1) / 2) % NZC);  /* pi*u*m(m+1)/839 = 2pi e/839 */
		const double ph = -2.0 * M_PI * (double)e / NZC;
		xr[n] = cos(ph);
		xi[n] = sin(ph);
	}
	for (unsigned k = 0; k < NZC; k++) {
		double sr = 0.0, si = 0.0;
		for (unsigned n = 0; n < NZC; n++) {
			const unsigned g = (unsigned)((uint64_t)n * k % NZC);
			const double a = -2.0 * M_PI * (double)g / NZC;
			const double c = cos(a), s = sin(a);
			sr += xr[n] * c - xi[n] * s;
			si += xr[n] * s + xi[n] * c;
		}
		Xr[k] = sr;
		Xi[k] = si;
	}
}

/* Centre of the PRACH band relative to the RX LO, 36.211 5.7.3 (same spec formula the detector uses). */
static double prach_fc_hz(unsigned prach_rb, unsigned nprb)
{
	const int k0 = 12 * (int)prach_rb - 6 * (int)nprb;
	return (double)(7 + 12 * k0 + 6 + NZC / 2) * DF_RA;
}

static unsigned noise = 0x12345;

/* ---- synthesis -------------------------------------------------------------------------------------------- */

/* Add one preamble (unit-envelope, scaled to peak `amp`) into cr[]/ci[] (16 MS/s, CAP samples). `rapid` chooses
 * root index (rapid/per_root) and cyclic shift (rapid%per_root * ncs); it arrives `d_us` after sf_start with an
 * air CFO `cfo_hz`. sf_start is a word index (may be fractional / negative). */
static void add_preamble(double *cr, double *ci, int rapid, double d_us, double cfo_hz, double amp,
			 double sf_start, unsigned prach_rb, unsigned nprb, unsigned zcz)
{
	const unsigned ncs = ncs_unrestricted[zcz];
	const unsigned per_root = ncs ? (unsigned)NZC / ncs : 1U;
	const unsigned u = phys_root(128 + (unsigned)rapid / per_root);
	const unsigned cv = ((unsigned)rapid % per_root) * ncs;
	static double Xr[NZC], Xi[NZC];
	zc_dft(u, cv, Xr, Xi);

	const double fc = prach_fc_hz(prach_rb, nprb);
	const double t_seq = sf_start / FS_RX + (d_us + TCP_US) * 1e-6;        /* sequence-start time (s) */
	const double t_cp = t_seq - TCP_US * 1e-6;                             /* preamble start (CP) */
	const double t_end = t_cp + (TCP_US + TSEQ_US) * 1e-6;
	long i0 = (long)ceil(t_cp * FS_RX);
	long i1 = (long)floor((t_end - 1e-12) * FS_RX);
	if (i0 < 0) i0 = 0;
	if (i1 > CAP - 1) i1 = CAP - 1;

	/* First normalise to unit envelope: s(t)= (1/839) sum_k X(k) exp(j2pi f_k (t-t_seq)) has |s|=1 for a ZC. */
	double *sr = calloc((size_t)CAP, sizeof(double)), *si = calloc((size_t)CAP, sizeof(double));
	if (!sr || !si) { fprintf(stderr, "oom\n"); exit(1); }
	for (unsigned k = 0; k < NZC; k++) {
		const double f_k = fc + ((double)k - NZC / 2) * DF_RA + cfo_hz;
		const double w = 2.0 * M_PI * f_k / FS_RX;
		double cph = cos(2.0 * M_PI * f_k * ((double)i0 / FS_RX - t_seq));
		double sph = sin(2.0 * M_PI * f_k * ((double)i0 / FS_RX - t_seq));
		const double dc = cos(w), ds = sin(w);
		const double Xk_r = Xr[k] / NZC, Xk_i = Xi[k] / NZC;
		for (long i = i0; i <= i1; i++) {
			sr[i] += Xk_r * cph - Xk_i * sph;
			si[i] += Xk_r * sph + Xk_i * cph;
			const double ncph = cph * dc - sph * ds;
			sph = cph * ds + sph * dc;
			cph = ncph;
		}
	}
	double peak = 0.0;
	for (long i = i0; i <= i1; i++) {
		const double p = sr[i] * sr[i] + si[i] * si[i];
		if (p > peak) peak = p;
	}
	const double g = peak > 0.0 ? amp / sqrt(peak) : 0.0;
	for (long i = i0; i <= i1; i++) {
		cr[i] += g * sr[i];
		ci[i] += g * si[i];
	}
	free(sr);
	free(si);
}

/* Quantise cr/ci to 10-bit with optional Gaussian noise (sigma per I/Q), pack RX words (I in 19:10, Q in 9:0). */
static void quantise(const double *cr, const double *ci, double sigma, uint32_t *words)
{
	for (int i = 0; i < CAP; i++) {
		long a = lround(cr[i] + (sigma > 0 ? sigma * gauss(&noise) : 0.0));
		long b = lround(ci[i] + (sigma > 0 ? sigma * gauss(&noise) : 0.0));
		a = a > 511 ? 511 : a < -512 ? -512 : a;
		b = b > 511 ? 511 : b < -512 ? -512 : b;
		words[i] = ((uint32_t)(a & 0x3ff) << 10) | (uint32_t)(b & 0x3ff);
	}
}

static double g_cr[CAP], g_ci[CAP];
static uint32_t g_words[CAP];

/* The detector needs the window plus filter tails inside the capture; mirror host/m4_prach_test's geometry: the
 * capture starts 20 us before the PRACH subframe (sf_start = +320 words). */
static const double SF_START = 320.0;

/* ---- test A: clean detect at several RAPIDs --------------------------------------------------------------- */
static void test_clean(struct enb_prach *det, const struct enb_prach_cfg *cfg)
{
	printf("[A] clean detect (noise-free, small untold CFO), RAPIDs 0,10,31,32,51 at assorted delays\n");
	const int rapids[] = {0, 10, 31, 32, 51};
	const double delays[] = {0.0, 12.7, 6.2, 3.1, 18.0};
	const double cfos[] = {0.0, 120.0, -150.0, 100.0, -130.0};   /* air CFO, not told to the detector */
	for (int t = 0; t < 5; t++) {
		const int rapid = rapids[t];
		const double d = delays[t];
		memset(g_cr, 0, sizeof(g_cr));
		memset(g_ci, 0, sizeof(g_ci));
		add_preamble(g_cr, g_ci, rapid, d, cfos[t], 300.0, SF_START, cfg->prach_rb, cfg->nprb, cfg->zcz);
		quantise(g_cr, g_ci, 0.0, g_words);
		struct enb_prach_det out[8];
		const int n = enb_prach_detect(det, g_words, CAP, SF_START, 0.0, out, 8);
		const long ta_exp = lround(d / ENB_PRACH_TA_US);
		int at = -1;
		for (int i = 0; i < n; i++) if ((int)out[i].rapid == rapid) at = i;
		CHECK(n == 1 && at >= 0, "RAPID %d d %.1f cfo %+.0f: detected %d (expected exactly 1), found-at %d",
		      rapid, d, cfos[t], n, at);
		if (at >= 0) {
			const double de = out[at].delay_us - d;
			printf("    RAPID %2d d %5.2f us: rapid %u delay %6.3f (err %+.3f us) TA %u (exp %ld) metric %.0f  n=%d\n",
			       rapid, d, out[at].rapid, out[at].delay_us, de, out[at].ta, ta_exp, out[at].metric, n);
			CHECK(fabs(de) < 0.5, "RAPID %d delay error %.3f us too large", rapid, de);
			CHECK(labs((long)out[at].ta - ta_exp) <= 1, "RAPID %d TA %u vs exp %ld (>1 step)", rapid, out[at].ta,
			      ta_exp);
			CHECK(out[at].metric > cfg->threshold, "RAPID %d metric %.1f <= threshold %.1f", rapid,
			      out[at].metric, cfg->threshold);
		}
	}
}

/* ---- test B: noise-only / all-zero ------------------------------------------------------------------------ */
static void test_noise(struct enb_prach *det, const struct enb_prach_cfg *cfg, int captures)
{
	printf("[B] false alarms: %d noise-only captures (sigma 12) + one all-zero\n", captures);
	int fa = 0;
	float mx = 0.0f;
	for (int c = 0; c < captures; c++) {
		memset(g_cr, 0, sizeof(g_cr));
		memset(g_ci, 0, sizeof(g_ci));
		quantise(g_cr, g_ci, 12.0, g_words);
		struct enb_prach_det out[8];
		const int n = enb_prach_detect(det, g_words, CAP, SF_START, 0.0, out, 8);
		if (n > 0) fa++;
		for (unsigned v = 0; v < cfg->n_preambles; v++) {
			const float m = enb_prach_metric(det, v);
			if (m > mx) mx = m;
		}
	}
	printf("    false alarms %d/%d (%.3f%%), largest metric seen %.1f (threshold %.1f)\n", fa, captures,
	       100.0 * fa / captures, mx, cfg->threshold);
	CHECK(100.0 * fa / captures < 2.0, "false-alarm rate %.3f%% exceeds 2%%", 100.0 * fa / captures);

	memset(g_cr, 0, sizeof(g_cr));
	memset(g_ci, 0, sizeof(g_ci));
	quantise(g_cr, g_ci, 0.0, g_words);   /* all zero */
	struct enb_prach_det out[8];
	const int n = enb_prach_detect(det, g_words, CAP, SF_START, 0.0, out, 8);
	printf("    all-zero capture: %d detections\n", n);
	CHECK(n == 0, "all-zero capture produced %d detections", n);
}

/* ---- test C: two preambles at once ------------------------------------------------------------------------ */
static void two(struct enb_prach *det, const struct enb_prach_cfg *cfg, int ra, double da, int rb, double db,
		const char *tag)
{
	memset(g_cr, 0, sizeof(g_cr));
	memset(g_ci, 0, sizeof(g_ci));
	add_preamble(g_cr, g_ci, ra, da, 0.0, 200.0, SF_START, cfg->prach_rb, cfg->nprb, cfg->zcz);
	add_preamble(g_cr, g_ci, rb, db, 0.0, 200.0, SF_START, cfg->prach_rb, cfg->nprb, cfg->zcz);
	quantise(g_cr, g_ci, 6.0, g_words);
	struct enb_prach_det out[8];
	const int n = enb_prach_detect(det, g_words, CAP, SF_START, 0.0, out, 8);
	bool fa = false, fb = false;
	double ea = 99, eb = 99;
	for (int i = 0; i < n; i++) {
		if ((int)out[i].rapid == ra) { fa = true; ea = out[i].delay_us - da; }
		if ((int)out[i].rapid == rb) { fb = true; eb = out[i].delay_us - db; }
	}
	printf("    %s: n=%d  RAPID %d %s (err %+.3f)  RAPID %d %s (err %+.3f)\n", tag, n, ra, fa ? "found" : "MISSING",
	       ea, rb, fb ? "found" : "MISSING", eb);
	CHECK(n == 2, "%s: %d detections (expected exactly 2)", tag, n);
	CHECK(fa && fb, "%s: both preambles not found (a=%d b=%d)", tag, fa, fb);
	if (fa) CHECK(fabs(ea) < 0.5, "%s RAPID %d delay err %.3f", tag, ra, ea);
	if (fb) CHECK(fabs(eb) < 0.5, "%s RAPID %d delay err %.3f", tag, rb, eb);
}
static void test_two(struct enb_prach *det, const struct enb_prach_cfg *cfg)
{
	printf("[C] two preambles at once\n");
	two(det, cfg, 3, 2.0, 20, 11.0, "same root, non-adjacent (RAPID 3 & 20)");
	two(det, cfg, 10, 4.0, 40, 9.0, "cross root (RAPID 10 root0 & 40 root1)");
}

/* ---- test D: CFO ------------------------------------------------------------------------------------------ */
static void test_cfo(const struct enb_prach_cfg *base)
{
	printf("[D] CFO handling\n");
	/* D1: a large air CFO (+1250 Hz) that only cfg.cfo_hz can remove -- sign-discriminating. Same capture detected
	 * with cfo_hz=+1250 (should find RAPID 10) and with cfo_hz=0 (the ZC shift moves the peak away: must NOT). */
	{
		memset(g_cr, 0, sizeof(g_cr));
		memset(g_ci, 0, sizeof(g_ci));
		add_preamble(g_cr, g_ci, 10, 5.0, 1250.0, 300.0, SF_START, base->prach_rb, base->nprb, base->zcz);
		quantise(g_cr, g_ci, 6.0, g_words);
		struct enb_prach_det out[8];
		int at_told = -1, at_zero = -1;
		struct enb_prach_cfg ct = *base;
		ct.cfo_hz = 1250.0;
		struct enb_prach dt;
		if (enb_prach_init(&dt, &ct) != 0) { printf("  FAIL: init told\n"); fails++; return; }
		int nt = enb_prach_detect(&dt, g_words, CAP, SF_START, 0.0, out, 8);
		for (int i = 0; i < nt; i++) if (out[i].rapid == 10) at_told = i;
		enb_prach_free(&dt);
		struct enb_prach_cfg cz = *base;   /* cfo_hz = 0: do NOT remove it */
		struct enb_prach dz;
		if (enb_prach_init(&dz, &cz) != 0) { printf("  FAIL: init zero\n"); fails++; return; }
		int nz = enb_prach_detect(&dz, g_words, CAP, SF_START, 0.0, out, 8);
		for (int i = 0; i < nz; i++) if (out[i].rapid == 10) at_zero = i;
		enb_prach_free(&dz);
		printf("    air +1250 Hz: told cfo_hz=+1250 -> RAPID 10 %s (n=%d); cfo_hz=0 -> RAPID 10 %s (n=%d)\n",
		       at_told >= 0 ? "found" : "absent", nt, at_zero >= 0 ? "found" : "absent", nz);
		CHECK(at_told >= 0, "told cfo_hz=+1250 should detect RAPID 10");
		CHECK(at_zero < 0, "cfo_hz=0 must NOT detect RAPID 10 under +1250 Hz offset (sign/removal broken)");
	}
}

/* ---- synth self-validation (confirms the brute-force ZC is a valid 3GPP sequence) -------------------------- */
static void validate_zc(void)
{
	printf("[S] synth self-check: |X(k)| == sqrt(839) for root u(logical 128)=%u\n", phys_root(128));
	static double Xr[NZC], Xi[NZC];
	zc_dft(phys_root(128), 0, Xr, Xi);
	double mn = 1e30, mx = 0.0;
	for (int k = 0; k < NZC; k++) {
		const double m = sqrt(Xr[k] * Xr[k] + Xi[k] * Xi[k]);
		if (m < mn) mn = m;
		if (m > mx) mx = m;
	}
	printf("    |X| in [%.3f, %.3f], sqrt(839)=%.3f; phys_root(128)=%u phys_root(129)=%u\n", mn, mx,
	       sqrt(839.0), phys_root(128), phys_root(129));
	CHECK(fabs(mn - sqrt(839.0)) < 1e-3 && fabs(mx - sqrt(839.0)) < 1e-3, "ZC magnitudes not flat");
	CHECK(phys_root(128) == 179 && phys_root(129) == 660, "physical roots (spec literals) wrong: %u %u",
	      phys_root(128), phys_root(129));
}

int main(void)
{
	struct enb_prach_cfg cfg = ENB_PRACH_CFG_DEFAULT;
	struct enb_prach det;
	if (enb_prach_init(&det, &cfg) != 0) { fprintf(stderr, "init failed\n"); return 1; }
	printf("detector: root %u zcz %u (Ncs %u, %u/root, %u roots) PRB %u, centre %.4f MHz, threshold %.1f, window %.3f us\n",
	       cfg.root, cfg.zcz, det.ncs, det.per_root, det.nroots, cfg.prach_rb, det.fc_hz / 1e6, cfg.threshold,
	       enb_prach_window_nominal_us(&det));
	printf("synth centre (spec) %.4f MHz %s\n", prach_fc_hz(cfg.prach_rb, cfg.nprb) / 1e6,
	       fabs(prach_fc_hz(cfg.prach_rb, cfg.nprb) - (det.fc_hz - cfg.cfo_hz - cfg.lo_offset_hz)) < 1 ? "(matches detector)" : "(DIFFERS!)");

	validate_zc();
	test_clean(&det, &cfg);
	test_two(&det, &cfg);
	test_noise(&det, &cfg, getenv("NCAP") ? atoi(getenv("NCAP")) : 1000);
	enb_prach_free(&det);
	test_cfo(&cfg);

	printf("\n%s  (%d checks failed)\n", fails ? "PRACH: FAIL" : "PRACH: PASS", fails);
	return fails ? 1 : 0;
}
