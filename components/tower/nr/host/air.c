/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* PC only: the cell's own code (nr_gnb*.c, the shared layer, LTE's waveform builder) as a library for the judges: a slot goes out as
 * 40000 complex samples at 40 MS/s, seen from the radio's own frequency; nothing of srsRAN is in here. */
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include <esp_sdr/esp_sdr.h>

#include "enb_prach.h"
#include "nr_gnb.h"

#define API __attribute__((visibility("default")))
static struct nr_gnb gnb;
static cplxf mem[nr_gnb_tones] __attribute__((aligned(16)));

API int air_init(int pci, int prbs, const char *plmn, uint8_t *sib1)
{
	if (nr_gnb_init(&gnb, pci, prbs, plmn)) return -1;
	memcpy(sib1, gnb.sib1, (size_t)gnb.sib1_bytes);
	return gnb.sib1_bytes;
}

/* what: SSB: frame rnti; ORDER: on SIB1's row arg; else a block of this enum nr_kind, answered arg slots later. own: on the phone's own region. The
 * samples; 0, or -1: not built. */
enum { SSB = -1, ORDER = 9 };
API int air_slot(int what, int own, int slot, int rnti, int arg, const uint8_t *pdu, int bytes, float complex *air)
{
	static const int skip[3] = {0, 14306, 28598};
	struct nr_gnb_slot t;
	size_t counts[3], n;
	nr_gnb_begin(&t, &gnb, slot, mem);
	t.own = own;
	if (what == SSB) nr_gnb_ssb(&t, rnti);
	else if (what == ORDER) nr_gnb_order(&t, (uint16_t)rnti, true, arg);
	else if (nr_gnb_block(&t, (enum nr_kind)what, (uint16_t)rnti, true, arg, pdu, bytes)) return -1;
	if (what == NR_TC && slot % 2) {	/* as a repeat: coded for another slot */
		nr_gnb_again(&t, (slot + 1) % 10, 1);
		nr_gnb_again(&t, slot, arg);
	}
	if (nr_gnb_stage(&t, 0, counts)) return -1;
	memset(air, 0, 40000 * sizeof(*air));
	for (int b = 0; b < 3; b++) {
		const uint32_t *w = esp_sdr_tx_loop_buf(b, &n);
		for (size_t i = 0; i < counts[b]; i++) air[skip[b] + (int)i] = CMPLXF((float)((int32_t)(w[i] << 22) >> 22), (float)((int32_t)(w[i] << 12) >> 22));
		if (b < 2 && counts[b] < (size_t)(skip[b + 1] - skip[b] - 14)) break;	/* cut here: the banks after it are silent */
	}
	return 0;
}

API void air_rar(int rapid, int advance, int row, int tc, uint8_t *out) { nr_gnb_rar(rapid, advance, row, (uint16_t)tc, out); }

static double noise(void) { return sqrt(-2 * log((rand() + 1.) / (RAND_MAX + 2.))) * cos(2 * M_PI * rand() / RAND_MAX); }

/* A signal of `have` samples at `from` Hz as a receiver gets it at rate Hz (n samples from `early` seconds before the slot): 7.4 MHz to either side, a random delay up to 76 ns, an
 * echo at -8 dB, +-300 Hz, and noise snr dB under a tone of amplitude `tone`. */
API void air_channel(const float complex *air, double from, int have, double rate, double early, int n, double tone, double snr, float complex *out)
{
	enum { half = 80, parts = 128 };
	static float h[parts + 1][2 * half];
	static double made;
	if (made != from)
		for (int p = 0; p <= parts; p++)
			for (int j = 0; j < 2 * half; j++) {
				const double d = j - half + (double)p / parts, x = 2 * 7.4e6 / from * d;
				h[p][j] = (float)(2 * 7.4e6 / from * (fabs(x) < 1e-9 ? 1 : sin(M_PI * x) / (M_PI * x)) * (0.5 + 0.5 * cos(M_PI * d / (half + 1))));
			}
	made = from;
	const double late = (rand() % 100 - 24) * 1e-9 + early, echo = rand() % 50 * 1e-9, hz = rand() % 600 - 300, ph = 6.28 * rand() / RAND_MAX;
	const double sd = tone * sqrt(rate / 15e3 / 2) * pow(10, -snr / 20);
	for (int i = 0; i < n; i++) {
		double complex y = 0;
		for (int e = 0; e < 2; e++) {
			const double at = (i / rate - late - e * echo) * from;
			const int b = (int)floor(at), p = (int)lround((at - b) * parts);
			double complex s = 0;
			for (int k = b + half; k > b - half; k--) if (k >= 0 && k < have) s += h[p][b + half - k] * air[k];
			y += e ? 0.4 * cexp(I * ph) * s : s;
		}
		out[i] = (float complex)(y * cexp(2 * I * M_PI * hz * i / rate) + sd * (noise() + I * noise()));
	}
}

/* A capture (16 MS/s, slot start `early` seconds in) as the cell hears it. what: 0: preambles: out: number, advance, metric x 10; the count.
 * 1: Msg3 with number arg; out: the block, from 30: pilots x 1000; its bits. 2: the answer on resource arg; out: metric x 1000; yes 1, no 0, nothing -1. */
API int air_hear(int what, int slot, int arg, double early, const float complex *x, int n, int *out)
{
	static uint32_t w[16384];
	static struct nr_gnb_work work __attribute__((aligned(16)));
	static bool ready;
	double p = 0;
	for (int i = 0; i < n; i++) p += creal(x[i] * conj(x[i]));
	const double k = 60 / sqrt(p / n);
	for (int i = 0; i < n; i++)
		w[i] = (uint32_t)(lround(fmax(-511, fmin(511, k * creal(x[i]) + 9))) & 1023) << 10 | (uint32_t)(lround(fmax(-511, fmin(511, k * cimag(x[i]) - 6))) & 1023);
	if (!ready) nr_front_init(), ready = true;
	const struct nr_gnb_heard h = {.words = w, .count = n, .slot = slot, .start = (float)(early * 16e6)};
	if (what == 0) {
		static struct enb_prach det;
		static struct enb_prach_det d[4];
		struct enb_prach_cfg c;
		nr_gnb_prach(&gnb, 0, 0, &c);
		enb_prach_free(&det);
		if (enb_prach_init(&det, &c)) return -2;
		det.dc_i = 9 * 16, det.dc_q = -6 * 16;
		const int m = nr_gnb_prach_front(&det, w, n, h.start) ? -1 : enb_prach_find(&det, d, 4);
		for (int i = 0; i < m; i++) nr_gnb_near(&gnb, &d[i]);
		for (int i = 0; i < m; i++) out[3 * i] = (int)d[i].rapid, out[3 * i + 1] = (int)lround(d[i].delay_us * 1000), out[3 * i + 2] = (int)(10 * d[i].metric);
		if (m > 0) out[30] = (int)lround(d[0].cfo_hz);	/* the strongest's offset */
		return m;
	}
	float metric;
	if (what == 3) {	/* the phones' own PUCCH: out: answer, phone arg's request, metrics x 1000, how many ask */
		const struct nr_gnb_own o = nr_gnb_own_pucch(&gnb, &h, &work);
		out[0] = o.answer, out[1] = o.request[arg], out[2] = (int)(1000 * o.metric[0]), out[3] = (int)(1000 * o.metric[1 + arg]), out[4] = 0;
		for (int i = 0; i < nr_gnb_phones; i++) out[4] += o.request[i] >= 0;	/* how many ask */
		return 0;
	}
	if (what == 1) {
		const int bits = nr_gnb_pusch(&gnb, &h, (uint16_t)arg, &nr_gnb_msg3, &work, (uint8_t *)out, &metric);
		out[30] = (int)(1000 * metric);
		return bits;
	}
	const int got = nr_gnb_pucch(&gnb, &h, arg, &work, &metric);
	*out = (int)(1000 * metric);
	return got;
}
