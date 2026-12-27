/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* See rx_host.h. dl_rar.c is compiled in here, for the statics crs_coherence() needs. */
#include "dl_rar.c"

#include "rx_host.h"

#define IN_RATE 40e6
#define CAP_RATE 16e6

int fails;
const struct enb_cell cell = {.pci = ENB_PCI, .peak = 300};
int16_t iq[2 * ENB_SF_OUT];
const struct enb_phich *phich;
double snr_db = 1e9, cfo_hz, cfo_err_hz, rx_w0 = 2760.0;	/* 180 us + the 7.5 us trigger latency */
unsigned seed = 1;
uint32_t *words;
uint8_t ccch[ESP_SDR_MSG3_CCCH_BYTES];
struct enb_dl1a m4;
struct enb_rrc_setup rrc = {.transaction = 2, .dsr_trans_max = 64};

int rx_init(void)
{
	words = aligned_alloc(16, sizeof(uint32_t) * ((size_t)RX_WORDS + 4));
	esp_sdr_dl_set_pci(ENB_PCI);
	return !words || pusch_arena_init() || esp_sdr_cell_regs_build(ENB_PCI, ENB_PHICH_RES, ENB_PHICH_EXT != 0) ? -1 : 0;
}

static int more(const void *ctx, int l, float *grid)
{
	return (ctx && enb_dl1a_symbol(ctx, l, grid)) | (phich && enb_phich_symbol(phich, l, grid));
}

int build_sf(int sf, int si, int q4, const struct enb_dl1a *dl)
{
	static struct enb_dl1a sim;
	static float gf[2 * ENB_FFT];
	if (si && (sf == ENB_SIB2_SF ? enb_beacon_sib2(&sim, &cell) : enb_beacon_sib1(&sim, &cell)) != 0) return -1;
	struct enb_beacon c = enb_beacon_ctx(&cell, sf, si ? &sim : NULL, gf);
	c.more = dl || phich ? more : NULL;
	c.more_ctx = dl;
	const struct enb_cell qc = {.pci = cell.pci, .peak = q4 ? 7 : cell.peak};
	const int cut = sf == 0 || sf == 5 ? 2 * ENB_ST_SYM_WORDS : 0;
	memset(iq, 0, sizeof(iq));
	if (enb_build_window_cb(&qc, sf, 0, ENB_SF_OUT - cut, enb_beacon_provider, &c, 0.0f, NULL, iq) != 0) return -1;
	if (q4)
		for (int i = 0; i < 2 * ENB_SF_OUT; i++) iq[i] = (int16_t)lroundf(iq[i] * (float)cell.peak / 7.0f);
	enb_frame_release();
	return 0;
}

void store(int sf, enb_grid_fn fn, void *ctx, float mult, uint8_t nib[ENB_SF_OUT])
{
	static int16_t tmp[2 * ENB_SF_OUT];
	CHECK(enb_build_window_cb(&cell, sf, 0, ENB_SF_OUT, fn, ctx, mult, NULL, tmp) == 0, "build of subframe %d", sf);
	enb_frame_release();
	for (int j = 0; j < ENB_SF_OUT; j++)
		nib[j] = (uint8_t)(((unsigned)tmp[2 * j] & 0xfU) | (((unsigned)tmp[2 * j + 1] & 0xfU) << 4));
}

void store_lut(float peak, int16_t lut[16])
{
	for (int n = -8; n < 8; n++) lut[n & 15] = (int16_t)lroundf((float)n * peak / 7.0f);
}

void unstore(const uint8_t nib[ENB_SF_OUT], float peak)
{
	int16_t lut[16];
	store_lut(peak, lut);
	for (int j = 0; j < ENB_SF_OUT; j++) iq[2 * j] = lut[nib[j] & 15], iq[2 * j + 1] = lut[nib[j] >> 4];
}

void overlay(const struct enb_pbch_live *lv, const uint8_t *nib, const int16_t lut[16], int len)
{
	static uint32_t w[ENB_SF_OUT];
	enb_pbch_live_mix(lv, 0, len, nib, lut, 511, w);
	memset(iq, 0, sizeof(iq));
	for (int j = 0; j < len; j++) iq[2 * j] = (int16_t)((int32_t)(w[j] << 22) >> 22), iq[2 * j + 1] = (int16_t)((int32_t)(w[j] << 12) >> 22);
}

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

double rs_kernel(double u)
{
	if (fabs(u) >= 48) return 0.0;
	const double a = 2.0 * 6e6 / IN_RATE, x = a * u, r = u / 48;
	const double s = fabs(x) < 1e-12 ? 1.0 : sin(M_PI * x) / (M_PI * x);
	return a * s * bessel_i0(8.0 * sqrt(1.0 - r * r)) / bessel_i0(8.0);
}

double gauss(unsigned *st)
{
	double u1, u2;
	do {
		*st ^= *st << 13; *st ^= *st >> 17; *st ^= *st << 5;
		u1 = (*st + 0.5) / 4294967296.0;
		*st ^= *st << 13; *st ^= *st >> 17; *st ^= *st << 5;
		u2 = (*st + 0.5) / 4294967296.0;
	} while (u1 <= 0.0);
	return sqrt(-2.0 * log(u1)) * cos(2.0 * M_PI * u2);
}

void capture(int count)
{
	double *yr = calloc(count, sizeof(double)), *yi = calloc(count, sizeof(double)), peak = 0.0, pw = 0.0;
	int occupied = 0;
	for (int k = 0; k < count; k++) {
		const double p = (k - rx_w0) * (IN_RATE / CAP_RATE);
		const int lo = (int)ceil(p - 48), hi = (int)floor(p + 48);
		double ar = 0.0, ai = 0.0;
		for (int i = lo < 0 ? 0 : lo; i <= hi && i < ENB_SF_OUT; i++) {
			const double h = rs_kernel(p - i);
			ar += h * iq[2 * i];
			ai += h * iq[2 * i + 1];
		}
		const double ph = 2.0 * M_PI * (cfo_hz + cfo_err_hz) * k / CAP_RATE;
		yr[k] = ar * cos(ph) - ai * sin(ph);
		yi[k] = ar * sin(ph) + ai * cos(ph);
		if (fabs(yr[k]) > peak) peak = fabs(yr[k]);
		if (fabs(yi[k]) > peak) peak = fabs(yi[k]);
	}
	const double gain = peak > 0 ? 400.0 / peak : 1.0;
	for (int k = 0; k < count; k++) {
		const double e = (yr[k] * yr[k] + yi[k] * yi[k]) * gain * gain;
		if (e > 1e-4 * 400.0 * 400.0) { pw += e; occupied++; }
	}
	pw = occupied ? pw / occupied : 0.0;
	const double sigma = snr_db < 1e8 ? sqrt(pw / pow(10.0, snr_db / 10.0) / 2.0) : 0.0;
	unsigned st = seed ? seed : 1;
	for (int k = 0; k < count; k++) {
		long a = lround(yr[k] * gain + sigma * gauss(&st)), b = lround(yi[k] * gain + sigma * gauss(&st));
		a = a > 511 ? 511 : a < -512 ? -512 : a;
		b = b > 511 ? 511 : b < -512 ? -512 : b;
		words[k] = ((uint32_t)(a & 0x3ff) << 10) | (uint32_t)(b & 0x3ff);
	}
	free(yr);
	free(yi);
}

struct rx ue_rx(int sf, uint16_t rnti, const uint8_t id[6], int count)
{
	struct rx o = {.cce = -1};
	capture(count);
	esp_sdr_dl_set_cfo((float)cfo_hz);
	const int start = esp_sdr_dl_refine_cp(words, count, START_TOLD);
	o.len = esp_sdr_msg4_from_capture(words, count, start, sf, rnti, o.pdu, sizeof(o.pdu), &o.cce);
	o.match = o.len > 0 ? esp_sdr_msg4_matches_request(o.pdu, (size_t)o.len, id) : 0;
	o.setup = o.match == 1 ? esp_sdr_msg4_setup_request(o.pdu, (size_t)o.len, id, &o.sr) : 0;
	return o;
}

int msg4_prepare(int sf, uint16_t rnti, const uint8_t id[6], int rb_start, int nprb, int cce, int pcfich)
{
	uint8_t sdu[ENB_RRC_SETUP_BYTES], pdu[ENB_SI_TBS_MAX / 8];
	struct enb_dl1a_grant g = {.rnti = rnti, .rb_start = rb_start, .nprb = nprb, .cce = cce, .agg = 8, .cfi = ENB_SI_CFI,
				   .pcfich = pcfich, .tpc = 1};
	while (g.itbs < 9 && enb_dl1a_tbs(&g) >= 0 && enb_dl1a_tbs(&g) < 8 * (8 + ENB_RRC_SETUP_BYTES)) g.itbs++;
	const int n = enb_rrc_setup_message(&rrc, sdu), tbs = enb_dl1a_tbs(&g);
	return n < 0 || tbs < 0 || tbs > ENB_SI_TBS_MAX || enb_msg4_pdu(id, sdu, n, pdu, tbs / 8) ? -1 :
	       enb_dl1a_prepare(&m4, ENB_PCI, ENB_PHICH_RES, ENB_PHICH_EXT, sf, pdu, tbs, &g);
}

float crs_coherence(int start, int l, int sf)
{
	static cplxf td[NFFT], ref[NCRS];
	static float sb[2 * MAXPRB + 2 * NCRS + 8];
	demod_symbol(words, RX_WORDS, start, l, td);
	const int ns = 2 * sf + (l >= 7), lp = l % 7;
	int kp[NCRS];
	crs_ref(ns, lp, lp == 4, ref, kp, sb);
	const int s0 = kp[0], s1 = ((lp == 4 ? 0 : 3) + PCI % 6) % 6;   /* port 1: the other v */
	double cn = 0.0, cd = 0.0;
	for (int port = 0; port < 2; port++) {
		const int sh = port ? s1 : s0;
		cplxf hp = grid_at(td, sh) * conjf(ref[0]);
		for (int i = 1; i < NCRS; i++) {
			const cplxf h = grid_at(td, 6 * i + sh) * conjf(ref[i]);
			cn += crealf(h * conjf(hp));
			cd += cabsf(h) * cabsf(hp);
			hp = h;
		}
	}
	return (float)(cn / (cd + 1e-12));
}
