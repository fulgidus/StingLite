// SPDX-License-Identifier: AGPL-3.0-or-later
/* What both phones send with: PUSCH, PUCCH and PRACH fires, SR and periodic CSI occasions; the 10 MHz PUCCH. */
#include <math.h>
#include <string.h>

#include "lte_ue_priv.h"

int lte_fire_pusch(uint32_t target, uint32_t ul_mhz, uint32_t dl_mhz)
{
	uint32_t settle = esp_sdr_retune_settle_us();
	/* The UL PLL profile is cached before the access. */
	esp_sdr_fastlock_set_settle(MIN(settle, 125U));
	int ret = msg3_real_fire_staged_at(target, ul_mhz);
	esp_sdr_fastlock_set_settle(settle);
	(void)esp_sdr_set_freq(dl_mhz);
	return ret;
}

int lte_fire_pucch(const size_t counts[3], uint32_t target, uint32_t ul_mhz, uint32_t dl_mhz, bool end_on_dl)
{
	if ((int32_t)(target - sdr_cycles32()) <= 0) return -ETIME;
	uint32_t settle = esp_sdr_retune_settle_us();
	esp_sdr_fastlock_set_settle(MIN(settle, 125U));
	int ret = esp_sdr_tx_loop_begin_on(ESP_SDR_RATE_40MSPS, ul_mhz);
	if (ret == 0) {
		esp_sdr_tx_cpu_own();
		ret = esp_sdr_tx_fire_frame(counts, target);
		esp_sdr_fastlock_set_settle(settle);	/* back on the downlink with the full settle */
		if (end_on_dl) (void)esp_sdr_tx_loop_end_on(dl_mhz);
		else esp_sdr_tx_loop_end();
	}
	esp_sdr_fastlock_set_settle(settle);
	if (!end_on_dl) (void)esp_sdr_set_freq(dl_mhz);
	return ret;
}

int lte_fire_prach(const struct lte_prach_fixture *preamble, float shift_hz, uint32_t target, uint32_t lo_mhz, uint32_t dl_mhz)
{
	/* The hole at each bank seam in samples (14 on air with ESP_SDR_SEAM_CYCLES): left out of the waveform. */
	static const size_t bank_gap_samples[2] = {14, 14};
	size_t counts[3];
	int ret = esp_sdr_tx_loop_begin_on(ESP_SDR_RATE_40MSPS, lo_mhz);
	if (ret != 0) return ret;
	ret = lte_stage_waveform(preamble->chunks, preamble->lengths, shift_hz, bank_gap_samples, counts);
	if (ret == 0) ret = esp_sdr_tx_fire_frame(counts, target);
	/* Back to the downlink with a short settle: the RAR window opens 3 ms after the preamble. */
	uint32_t settle = esp_sdr_retune_settle_us();
	esp_sdr_fastlock_set_settle(MIN(settle, 125U));
	int switched = esp_sdr_tx_loop_end_on(dl_mhz);
	esp_sdr_fastlock_set_settle(settle);
	return ret != 0 ? ret : switched;
}

unsigned lte_sr_period(unsigned index, unsigned *offset)
{
	static const struct { uint8_t first, period; } table[] = {
		{0, 5}, {5, 10}, {15, 20}, {35, 40}, {75, 80}, {155, 2}, {157, 1}, {158, 0},
	};
	if (index > 157U) return 0;
	unsigned i = 0;
	while (index >= table[i + 1U].first) i++;
	*offset = index - table[i].first;
	return table[i].period;
}

int rach_send_pucch(const struct rach_options *options, unsigned resource, unsigned subframe, bool ack, uint32_t target)
{
	const struct esp_sdr_sib2_rach *common = &options->common;
	const struct esp_sdr_pucch1a_config cfg = {
		.pci = (uint16_t)esp_sdr_dl_get_pci(), .resource = resource, .bandwidth_prbs = 50,
		.cqi_prbs = common->pucch_cqi_prbs, .delta_shift = common->pucch_delta_shift,
		.cyclic_shifts = common->pucch_cs, .subframe = subframe,
	};
	size_t counts[3];
	if ((int32_t)(target - sdr_cycles32()) <= 0) return -ETIME;
	int ret = esp_sdr_pucch1a_stage(&cfg, ack, (float)options->msg3_cfo_hz, counts);
	return ret == 0 ? lte_fire_pucch(counts, target, cell_ul_mhz, cell_dl_mhz, false) : ret;
}

/* Periodic wideband CSI (FDD, 36.213 tables 7.2.2-1A/1B); RI drops that subframe's CQI. */
enum setup_uci lte_uci_at(const struct esp_sdr_rrc_setup_sr *setup, unsigned tti)
{
	static const struct { uint16_t first, period; } cqi_table[] = {
		{0, 2}, {2, 5}, {7, 10}, {17, 20}, {37, 40}, {77, 80}, {157, 160},
		{318, 32}, {350, 64}, {414, 128}, {542, 0},
	};
	if (!setup->cqi_present || setup->cqi_pmi_index == 317 || setup->cqi_pmi_index >= 542) {
		return setup_uci_none;
	}
	unsigned i = 0;
	while (setup->cqi_pmi_index >= cqi_table[i + 1].first) i++;
	unsigned period = cqi_table[i].period, offset = setup->cqi_pmi_index - cqi_table[i].first;
	tti %= 10240U;
	if ((tti + 10240U - offset) % period != 0) return setup_uci_none;
	if (setup->ri_present && setup->ri_index < 966) {
		unsigned ri_period = 1U << (setup->ri_index / 161U), ri_offset = setup->ri_index % 161U;
		/* (tti - N_OFFSET,CQI - N_OFFSET,RI) mod (Npd * M_RI) with N_OFFSET,RI = -ri_offset. */
		if ((tti + 10240U * 4U - offset + ri_offset) % (period * ri_period) == 0) return setup_uci_ri;
	}
	return setup_uci_cqi;
}
