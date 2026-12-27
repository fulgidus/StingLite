/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* PC only: srsRAN 4G's NR receiver on the slots the cell's code makes, through a channel with a delay, an echo, a frequency error and
 * noise. judge_dl <blocks> <SNR dB a tone> <rounds> <file for SIB1, hex> */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "srsran/srsran.h"
#include "srsran/phy/ue/ue_dl_nr.h"
#include "srsran/phy/sync/ssb.h"

int air_init(int pci, int prbs, const char *plmn, uint8_t *sib1);
void air_channel(const float complex *air, double from, int have, double rate, double early, int n, double tone, double snr, float complex *out);
int air_slot(int what, int own, int slot, int rnti, int arg, const uint8_t *pdu, int bytes, float complex *air);
enum { SI, RA, TC, PG, OWN, ORDER, OWN_ORDER, kinds, N = 15360 };
static float complex air[40000];
static cf_t *rx, *in[SRSRAN_MAX_PORTS];
#define NEED(x) do { if (x) return printf("%s\n", #x), 1; } while (0)

int main(int n, char **v)
{
	static const srsran_rnti_type_t types[kinds] = {srsran_rnti_type_si, srsran_rnti_type_ra, srsran_rnti_type_tc, srsran_rnti_type_p, srsran_rnti_type_c, srsran_rnti_type_c, srsran_rnti_type_c};
	const int prbs = atoi(v[1]), rounds = atoi(v[3]), own0 = prbs == 106 ? 30 : prbs == 160 ? 54 : 0;
	const double snr = atof(v[2]), rate = prbs == 52 ? 15.36e6 : 30.72e6;
	int no_ssb = 0, right[kinds] = {0};
	srsran_use_standard_symbol_size(true);
	in[0] = rx = srsran_vec_cf_malloc(2 * N);
	static srsran_ssb_t ssb; static srsran_ue_dl_nr_t ue; static srsran_softbuffer_rx_t sb;
	srsran_ssb_args_t sa = {.max_srate_hz = 15.36e6, .min_scs = srsran_subcarrier_spacing_15kHz, .enable_search = true, .enable_measure = true, .enable_decode = true};
	srsran_ssb_cfg_t sc = {.srate_hz = 15.36e6, .center_freq_hz = 2140e6, .ssb_freq_hz = 2139.85e6, .scs = srsran_subcarrier_spacing_15kHz, .pattern = SRSRAN_SSB_PATTERN_A, .duplex_mode = SRSRAN_DUPLEX_MODE_FDD, .periodicity_ms = 20};
	srsran_ue_dl_nr_args_t ua = {.nof_rx_antennas = 1, .nof_max_prb = prbs, .pdsch.max_prb = prbs, .pdsch.max_layers = 1, .pdsch.measure_evm = true, .pdcch_dmrs_corr_thr = 0.1f, .pdcch_dmrs_epre_thr = -200};
	NEED(srsran_ssb_init(&ssb, &sa) || srsran_ssb_set_cfg(&ssb, &sc) || srsran_ue_dl_nr_init(&ue, in, &ua) || srsran_softbuffer_rx_init_guru(&sb, SRSRAN_SCH_NR_MAX_NOF_CB_LDPC, SRSRAN_LDPC_MAX_LEN_ENCODED_CB));
	for (int round = 0; round < rounds; round++) {
		uint8_t sib1[256];
		const int pci = rand() % 1008, sfn = 2 * (rand() % 512), bytes = air_init(pci, prbs, round & 1 ? "00101" : "999070", sib1);
		NEED(bytes < 0);
		if (!round) { FILE *f = fopen(v[4], "w"); for (int i = 0; i < bytes; i++) fprintf(f, "%02x", sib1[i]); fclose(f); }
		/* The SSB, among all cell numbers, and its MIB. */
		NEED(air_slot(-1, 0, 0, sfn, 0, NULL, 0, air));
		air_channel(air, 40e6, 40000, 15.36e6, 0, N, 400. / 72, snr, rx);
		srsran_ssb_search_res_t res = {0}; srsran_mib_nr_t mib = {0};
		srsran_ssb_search(&ssb, rx, N, &res);
		no_ssb += (int)res.N_id != pci || !res.pbch_msg.crc || srsran_pbch_msg_nr_mib_unpack(&res.pbch_msg, &mib) || (int)mib.sfn != sfn || (int)mib.ssb_offset != (6 * prbs - 130) % 12 || mib.coreset0_idx != 6 ||
			  mib.ss0_idx != 6 || mib.scs_common != srsran_subcarrier_spacing_15kHz || mib.dmrs_typeA_pos != srsran_dmrs_sch_typeA_pos_2 || mib.cell_barred || mib.ssb_idx || mib.hrf;
		srsran_carrier_nr_t ca = SRSRAN_DEFAULT_CARRIER_NR; ca.pci = pci; ca.nof_prb = prbs; ca.dl_center_frequency_hz = 2140e6; ca.ssb_center_freq_hz = 2139.85e6;
		NEED(srsran_ue_dl_nr_set_carrier(&ue, &ca));
		for (int kind = 0; kind < kinds; kind++) {
			/* CORESET 0 with SIB1's search spaces, or the connected phone's own region: 48 blocks from own0 on, not interleaved. */
			const bool own = kind == OWN || kind == OWN_ORDER, order = kind == ORDER || kind == OWN_ORDER;
			srsran_pdcch_cfg_nr_t pc = {0}; srsran_coreset_t *cs = &pc.coreset[own]; srsran_search_space_t *ss = &pc.search_space[0];
			pc.coreset_present[own] = pc.search_space_present[0] = true;
			if (own) {
				cs->id = 1, cs->duration = 1, cs->mapping_type = srsran_coreset_mapping_type_non_interleaved, cs->precoder_granularity = srsran_coreset_precoder_granularity_reg_bundle;
				for (int i = 0; i < 8; i++) cs->freq_resources[own0 / 6 + i] = true;
			} else NEED(srsran_coreset_zero(pci, (uint32_t)(prbs * 90e3 - 150e3), 0, 0, 6, cs));
			*ss = (srsran_search_space_t){.coreset_id = own, .formats = {srsran_dci_format_nr_0_0, srsran_dci_format_nr_1_0}, .nof_formats = 2, .nof_candidates[3] = 1,
						      .type = own ? srsran_search_space_type_ue : kind == SI ? srsran_search_space_type_common_0 : kind == PG ? srsran_search_space_type_common_2 : srsran_search_space_type_common_1};
			pc.ra_search_space_present = !own, pc.ra_search_space = *ss, pc.ra_search_space.type = srsran_search_space_type_common_1;
			srsran_dci_cfg_nr_t dc = {.bwp_dl_initial_bw = prbs, .bwp_dl_active_bw = prbs, .bwp_ul_initial_bw = 52, .bwp_ul_active_bw = 52, .monitor_common_0_0 = !own, .monitor_0_0_and_1_0 = true, .coreset0_bw = 48};
			NEED(srsran_ue_dl_nr_set_pdcch_config(&ue, &pc, &dc));
			const int slot = kind == SI ? 7 : rand() % 10, rnti = kind == SI ? 0xffff : kind == RA ? 15 : kind == PG ? 0xfffe : 0x100 + rand() % 60000, arg = order ? rand() % 5 : 1 + rand() % 8;
			const int len = kind == SI ? bytes : kind == RA || kind == PG ? 8 : 10 + rand() % 244;
			uint8_t pdu[256], got[1024] = {0};
			for (int i = 0; i < len; i++) pdu[i] = kind == SI ? sib1[i] : rand() >> 7;
			NEED(air_slot(order ? 9 : own ? TC : kind, own, slot, rnti, arg, pdu, len, air));
			air_channel(air, 40e6, 40000, rate, 0, (int)(rate / 1e3), 400. / 72, snr, rx);
			srsran_slot_cfg_t st = {.idx = slot}; srsran_dci_dl_nr_t d = {0}; srsran_dci_ul_nr_t u = {0}; srsran_sch_cfg_nr_t c = {0}; srsran_pdsch_res_nr_t pr = {0};
			srsran_ue_dl_nr_estimate_fft(&ue, &st);
			int there = srsran_ue_dl_nr_find_dl_dci(&ue, &st, rnti, types[kind], &d, 1);
			if (order) {
				right[kind] += srsran_ue_dl_nr_find_ul_dci(&ue, &st, rnti, types[kind], &u, 1) == 1 && (int)u.freq_domain_assigment == 52 * 11 + 20 && (int)u.time_domain_assigment == arg && u.mcs == 4 && u.ndi && !u.rv && !u.pid && u.tpc == 1 && !u.freq_hopping_flag;
				continue;
			}
			if (kind == PG) {	/* srsRAN has no time list for it: a response's */
				there &= d.smi == 1 && d.sm == 0;
				d.ctx.rnti_type = srsran_rnti_type_ra, d.ctx.ss_type = srsran_search_space_type_common_1;
			}
			srsran_sch_hl_cfg_nr_t hl = {.typeA_pos = srsran_dmrs_sch_typeA_pos_2, .nof_common_time_ra = kind == SI ? 0 : 2};
			for (int i = 0; i < 2; i++) hl.common_time_ra[i] = (srsran_sch_time_ra_t){.mapping_type = srsran_sch_mapping_type_A, .sliv = srsran_ra_type2_to_riv(i ? 4 : 12, 2, 14)};
			if (there < 1 || srsran_ra_dl_dci_to_grant_nr(&ca, &st, &hl, &d, &c, &c.grant)) continue;
			if ((kind == TC || own) && ((int)d.harq_feedback + 1 != arg || !d.ndi || d.tpc != 1 || d.pid || d.pucch_resource || d.rv)) continue;
			c.grant.tb[0].softbuffer.rx = &sb; srsran_softbuffer_rx_reset(&sb); pr.tb[0].payload = got;
			right[kind] += !srsran_ue_dl_nr_decode_pdsch(&ue, &st, &c, &pr) && pr.tb[0].crc && !memcmp(got, pdu, (size_t)len) && ((kind != TC && !own) || len == c.grant.tb[0].tbs / 8 || got[len] == 0x3f);
		}
	}
	printf("%d blocks, %.0f dB, %d cells: SSB or MIB wrong %d; read right: SIB1 %d, responses %d, Msg4 %d, pages %d, own region %d, orders %d, own orders %d\n", prbs, snr, rounds, no_ssb, right[SI], right[RA], right[TC], right[PG], right[OWN], right[ORDER], right[OWN_ORDER]);
	for (int i = 0; i < kinds; i++) if (rounds - right[i] > (snr < 15 ? rounds / 50 : 0)) return 1;
	return no_ssb;
}
