/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* PC only: preambles, Msg3 and answers made by srsRAN 4G's NR transmitters, heard by the cell's code through a channel.
 * judge_ul <blocks> <SNR dB a tone> <rounds> */
#include <complex.h>
#include <fftw3.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "srsran/srsran.h"
#include "srsran/phy/phch/ra_ul_nr.h"

int air_init(int pci, int prbs, const char *plmn, uint8_t *sib1);
void air_channel(const float complex *air, double from, int have, double rate, double early, int n, double tone, double snr, float complex *out);
void air_rar(int rapid, int advance, int row, int tc, uint8_t *out);
int air_hear(int what, int slot, int arg, double early, const float complex *x, int n, int *out);
enum { most = 160 * 12, W = 16380 };
static cf_t grid[14 * most], second[14 * most], air[15360], x[W];

/* The slot of the grid: phase 0 at every symbol's start at the RF (38.211 5.4), 1950 MHz. */
static void modulate(int prbs)
{
	static fftwf_plan p; static cf_t a[1024], b[1024];
	if (!p) p = fftwf_plan_dft_1d(1024, a, b, FFTW_BACKWARD, FFTW_ESTIMATE);
	for (int l = 0, at = 0; l < 14; l++) {
		const int cp = l % 7 ? 72 : 80;
		memset(a, 0, sizeof(a));
		for (int k = 6 * prbs - 312; k < 6 * prbs + 312; k++)	/* the uplink part */
			 a[(k - 6 * prbs) & 1023] = grid[l * 12 * prbs + k];
		fftwf_execute(p);
		const double complex turn = cexp(-2 * I * M_PI * fmod(1950e6 * ((at + cp) / 15.36e6), 1));
		for (int i = 0; i < cp + 1024; i++) air[at + i] = b[(i - cp) & 1023] * turn;
		at += cp + 1024;
	}
}

int main(int n, char **v)
{
	const int prbs = atoi(v[1]), rounds = atoi(v[3]), part = 52, up0 = (prbs - part) / 2;	/* the uplink part in the carrier */
	const double snr = atof(v[2]);
	uint8_t sib1[256];
	int bad[8] = {0}, passed = 0, mine = 0;
	double small = 1, high = 0, least = 1, most_noise = 0, far = 0, weakest = 1e9, noise = 0, off = 0;
	srsran_use_standard_symbol_size(true);
	srsran_carrier_nr_t ca = SRSRAN_DEFAULT_CARRIER_NR; ca.nof_prb = prbs; ca.scs = srsran_subcarrier_spacing_15kHz; ca.max_mimo_layers = 1;
	srsran_carrier_nr_t in_part = ca; in_part.nof_prb = part;
	srsran_pusch_nr_t ps = {0}; srsran_pusch_nr_args_t sa = {0}; sa.max_prb = prbs; sa.max_layers = 1; srsran_pusch_nr_init_ue(&ps, &sa);
	srsran_dmrs_sch_t dt = {0}; srsran_dmrs_sch_init(&dt, false);
	srsran_pucch_nr_t pu = {0}; srsran_pucch_nr_args_t pa = {.max_nof_prb = prbs}; srsran_pucch_nr_init(&pu, &pa);
	srsran_softbuffer_tx_t st = {0}; srsran_softbuffer_tx_init_guru(&st, SRSRAN_SCH_NR_MAX_NOF_CB_LDPC, SRSRAN_LDPC_MAX_LEN_ENCODED_CB);
	srsran_prach_t pr = {0}; srsran_prach_cfg_t pc = {.is_nr = true, .config_idx = 0, .root_seq_idx = 128, .zero_corr_zone = 12, .freq_offset = 4, .num_ra_preambles = 64};
	if (srsran_prach_init(&pr, 1024) || srsran_prach_set_cfg(&pr, &pc, 52)) return printf("prach\n"), 1;
	for (int round = 0; round < rounds; round++) {
		const int pci = rand() % 1008, slot = rand() % 10, tc = 1 + rand() % 65000;
		int out[40];
		if (air_init(pci, prbs, "00101", sib1) < 0) return 1;
		/* A preamble, 0 to 5 us late; 7 dB under Msg3 at snr. srsRAN places it as in 50 blocks. */
		const int first = 3; const double hz = (rand() % 3 ? 0 : rand() % 1400 - 700);	/* every third up to 1 kHz off, with the channel's 300 */
		static cf_t own[40000]; const int rapid = rand() % 4, late = rand() % 77;
		srsran_prach_gen(&pr, rapid, first, own);
		double e = 0; const int len = pr.N_cp + pr.N_seq;
		memset(air, 0, sizeof(air));
		for (int i = 0; i < len; i++) e += creal(own[i] * conj(own[i]));
		const double amp = sqrt(e / len);
		for (int i = 0; i < len && i + late < 15360; i++) air[i + late] = own[i] * cexp(2 * I * M_PI * hz * i / 15.36e6);
		air_channel(air, 15.36e6, 15360, 16e6, 20e-6, W, amp / sqrt(70), snr - 7, x);
		int m = air_hear(0, slot, 0, 20e-6, x, W, out), hit = 0;
		if (m > 0) {	/* the strongest, as the cell takes it */
			if (out[0] == rapid) hit = 1, far = fmax(far, fabs(out[1] / 1e3 - late / 15.36)), weakest = fmin(weakest, out[2] / 10.), off = fmax(off, fabs(out[30] - hz)); else bad[1]++;
		}
		bad[0] += !hit;
		/* Msg3 */
		ca.pci = in_part.pci = pci;
		srsran_pusch_nr_set_carrier(&ps, &ca); srsran_dmrs_sch_set_carrier(&dt, &ca); srsran_pucch_nr_set_carrier(&pu, &ca);
		srsran_slot_cfg_t sc = {.idx = slot}; srsran_sch_hl_cfg_nr_t hl = {0}; hl.typeA_pos = srsran_dmrs_sch_typeA_pos_2; hl.nof_common_time_ra = 5;
		hl.common_time_ra[0] = (srsran_sch_time_ra_t){.mapping_type = srsran_sch_mapping_type_A, .sliv = srsran_ra_type2_to_riv(14, 0, 14), .k = 4};
		for (int i = 1; i < 5; i++) hl.common_time_ra[i] = hl.common_time_ra[0], hl.common_time_ra[i].k = 4 + i;
		srsran_dci_msg_nr_t msg = {0}; msg.ctx.format = srsran_dci_format_nr_rar; msg.ctx.ss_type = srsran_search_space_type_rar; msg.ctx.rnti_type = srsran_rnti_type_ra; msg.ctx.rnti = tc; msg.nof_bits = 27;
		uint8_t rar[8]; const int adv = rand() % 3847, row = rand() % 5; air_rar(rapid, adv, row, tc, rar);	/* 38.321 figure 6.2.3-1: R, 12 bits, 27 bits, 16 bits */
		uint64_t body = 0; for (int i = 1; i < 8; i++) body = body << 8 | rar[i];
		if (rar[0] != (0x40 | rapid) || body >> 43 != (uint64_t)adv || (body & 0xffff) != (uint64_t)tc) return printf("response\n"), 1;
		const uint32_t grant = body >> 16 & 0x7ffffff; for (int i = 0; i < 27; i++) msg.payload[i] = grant >> (26 - i) & 1;
		srsran_dci_ul_nr_t dci = {0}; srsran_dci_nr_ul_unpack(NULL, &msg, &dci); srsran_sch_cfg_nr_t cfg = {0};
		if (srsran_ra_ul_dci_to_grant_nr(&in_part, &sc, &hl, &dci, &cfg, &cfg.grant)) return printf("grant\n"), 1;
		if ((int)cfg.grant.k != 6 + row) return printf("row\n"), 1;
		if (up0) for (int i = part - 1; i >= 0; i--) cfg.grant.prb_idx[up0 + i] = cfg.grant.prb_idx[i], cfg.grant.prb_idx[i] = false;	/* srsRAN knows no part that starts elsewhere */
		uint8_t data[64]; for (int i = 0; i < 64; i++) data[i] = rand() >> 5;
		memset(grid, 0, sizeof(grid)); cfg.grant.tb[0].softbuffer.tx = &st; srsran_softbuffer_tx_reset(&st);
		srsran_pusch_data_nr_t pd = {0}; pd.payload[0] = data; cf_t *o[SRSRAN_MAX_PORTS] = {grid};
		if (srsran_pusch_nr_encode(&ps, &cfg, &cfg.grant, &pd, o) || srsran_dmrs_sch_put_sf(&dt, &sc, &cfg, &cfg.grant, grid)) return printf("pusch\n"), 1;
		modulate(prbs);
		air_channel(air, 15.36e6, 15360, 16e6, 20e-6, W, 1, snr, x);
		const int bits = air_hear(1, slot, tc, 20e-6, x, W, out);
		least = fmin(least, out[30] / 1e3);
		bad[2] += !bits, bad[3] += bits && (bits != cfg.grant.tb[0].tbs || memcmp(out, data, bits / 8));
		/* The answer, or nothing. */
		const int r = rand() % 16, ack = rand() & 1; const int cs4[4] = {0, 3, 6, 9}, q = r % 8;
		srsran_pucch_nr_common_cfg_t cc = {.resource_common = 12, .group_hopping = SRSRAN_PUCCH_NR_GROUP_HOPPING_NEITHER, .hopping_id_present = false};
		srsran_pucch_nr_resource_t res = {0}; res.format = SRSRAN_PUCCH_NR_FORMAT_1; res.nof_symbols = 14; res.intra_slot_hopping = true; res.initial_cyclic_shift = cs4[q % 4];
		res.starting_prb = up0 + (r / 8 ? part - 1 - q / 4 : q / 4); res.second_hop_prb = up0 + (r / 8 ? q / 4 : part - 1 - q / 4);
		uint8_t a = ack;
		memset(grid, 0, sizeof(grid));
		if (srsran_pucch_nr_format1_encode(&pu, &cc, &sc, &res, &a, 1, grid) || srsran_dmrs_pucch_format1_put(&pu, &ca, &cc, &sc, &res, grid)) return printf("pucch\n"), 1;
		modulate(prbs);
		air_channel(air, 15.36e6, 15360, 16e6, 20e-6, W, 1, snr, x);
		bad[4] += air_hear(2, slot, r, 20e-6, x, W, out) != ack;
		bad[5] += air_hear(2, slot, r ^ 8, 20e-6, x, W, out) != -1;	/* another resource: nobody there */
		/* The connected phone's own: format 1 on symbols 10 to 13 of block 0, shift 0 (answer) or 6 (request, or the answer with one). */
		const int kind = rand() % 4, who = rand() % 3, both = kind == 1 && rand() & 1; const int shift[3] = {6, 3, 9};	/* 0: answer, 1: request alone (or of two phones at once), 2: answer on the request's resource, 3: nothing */
		res.nof_symbols = 4; res.start_symbol_idx = 10; res.intra_slot_hopping = false; res.starting_prb = up0; res.initial_cyclic_shift = kind ? shift[who] : 0; a = kind == 1 ? 0 : ack;
		memset(grid, 0, sizeof(grid));
		if (kind < 3 && (srsran_pucch_nr_format1_encode(&pu, &cc, &sc, &res, &a, 1, grid) || srsran_dmrs_pucch_format1_put(&pu, &ca, &cc, &sc, &res, grid))) return printf("own pucch\n"), 1;
		res.initial_cyclic_shift = shift[(who + 1) % 3];
		if (both && (srsran_pucch_nr_format1_encode(&pu, &cc, &sc, &res, &a, 1, second) || srsran_dmrs_pucch_format1_put(&pu, &ca, &cc, &sc, &res, second))) return printf("own pucch\n"), 1;
		for (int i = 0; both && i < 14 * 12 * prbs; i++) grid[i] += second[i];
		if (both) memset(second, 0, sizeof(second));
		modulate(prbs);
		air_channel(air, 15.36e6, 15360, 16e6, 20e-6, W, 1, snr, x);
		air_hear(3, slot, who, 20e-6, x, W, out);
		mine += out[4] != (kind == 1 || kind == 2) + both || out[0] != (kind ? -1 : a) || out[1] != (kind == 1 || kind == 2 ? a : -1);
		if (kind < 3) small = fmin(small, out[2 + (kind > 0)] / 1e3);
		high = fmax(high, out[3 - (kind > 0)] / 1e3);
		memset(air, 0, sizeof(air));
		air_channel(air, 15.36e6, 15360, 16e6, 20e-6, W, 1, 0, x);
		bad[6] += air_hear(2, slot, r, 20e-6, x, W, out) != -1; noise = fmax(noise, out[0] / 1e3);
		if (air_hear(0, slot, 0, 20e-6, x, W, out) > 0) bad[6]++;
		bad[6] += air_hear(1, slot, tc, 20e-6, x, W, out) != 0; most_noise = fmax(most_noise, out[30] / 1e3); passed += out[30] >= 250;
	}
	printf("uplink, %d blocks, %.0f dB, %d rounds: preamble missed %d, others %d, delay right to %.2f us, offset to %.0f Hz, weakest %.0f; Msg3 not read %d, wrong accepted %d; answer wrong %d, heard where none is %d, in noise %d (%.2f); pilots at least %.2f, in noise up to %.2f, %d over the limit; own PUCCH wrong %d (at least %.2f, the other up to %.2f)\n", prbs, snr, rounds, bad[0], bad[1], far, off, weakest, bad[2], bad[3], bad[4], bad[5], bad[6], noise, least, most_noise, passed, mine, small, high);
	return bad[0] || bad[1] || off > (snr < 5 ? 1000 : 400) || bad[3] || bad[4] || bad[5] || bad[6] || (bad[2] || mine) && bad[2] + mine > (snr < 5 ? rounds / 4 : 0);
}
