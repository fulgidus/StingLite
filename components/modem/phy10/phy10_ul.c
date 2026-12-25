// SPDX-License-Identifier: AGPL-3.0-or-later
/* phy10 send side: Msg3/PUSCH and PUCCH fires, periodic CSI occasions of a PUSCH subframe. */
#include <errno.h>
#include <math.h>
#include <stdarg.h>
#include <string.h>

#include <esp_sdr/dl_decode.h>
#include <esp_sdr/esp_sdr.h>
#include <esp_sdr/esp_sdr_rx.h>
#include <esp_sdr/esp_sdr_tx.h>
#include <esp_sdr/msg3_real.h>

#include "lte_ue_priv.h"
#include "phy10_priv.h"
#include "sdr_os.h"

int rach_fire_msg3(uint32_t target)
{
	uint32_t settle = esp_sdr_retune_settle_us();
	/* PRACH setup has cached the UL PLL profile. */
	esp_sdr_fastlock_set_settle(MIN(settle, 125U));
	int ret = msg3_real_fire_staged_at(target, (uint32_t)cell_ul_mhz);
	esp_sdr_fastlock_set_settle(settle);
	(void)esp_sdr_set_freq((uint32_t)cell_dl_mhz);
	return ret;
}

int rach_fire_pucch(const struct rach_options *options, const size_t counts[3],
			  uint32_t target)
{
	if ((int32_t)(target - sdr_cycles32()) <= 0) {
		return -ETIME;
	}
	uint32_t settle = esp_sdr_retune_settle_us();
	esp_sdr_fastlock_set_settle(MIN(settle, 125U));
	int ret = esp_sdr_tx_loop_begin_on(ESP_SDR_RATE_40MSPS, (uint32_t)cell_ul_mhz);
	if (ret == 0) {
		esp_sdr_tx_cpu_own();
		ret = esp_sdr_tx_fire_frame(counts, target);
		esp_sdr_tx_loop_end();
	}
	esp_sdr_fastlock_set_settle(settle);
	(void)esp_sdr_set_freq((uint32_t)cell_dl_mhz);
	return ret;
}

int rach_send_pucch(const struct rach_options *options,
			   const struct esp_sdr_pucch1a_config *cfg, bool ack, uint32_t target)
{
	if ((int32_t)(target - sdr_cycles32()) <= 0) return -ETIME;
	size_t counts[3];
	int ret = esp_sdr_pucch1a_stage(cfg, ack, (float)options->msg3_cfo_hz, counts);
	return ret == 0 ? rach_fire_pucch(options, counts, target) : ret;
}

/* Periodic wideband CSI on PUSCH subframe msg4 + delta + 4 (FDD, 36.213 tables 7.2.2-1A/1B); RI drops that
 * subframe's CQI. Without the SFN only CQI periods dividing a frame are known; RI is never predicted. */
enum setup_uci setup_uci_at(const struct rach_setup_uplink *setup, unsigned delta)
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
	unsigned subframe = setup->msg4_subframe + delta + 4U;
	if (setup->msg4_sfn < 0) {
		if (10U % period != 0 && period != 2U) return setup_uci_none;
		return (subframe + 10U * period - offset) % period == 0 ? setup_uci_cqi : setup_uci_none;
	}
	unsigned tti = (10U * (unsigned)setup->msg4_sfn + subframe) % 10240U;
	if ((tti + 10240U - offset) % period != 0) return setup_uci_none;
	if (setup->ri_present && setup->ri_index < 966) {
		unsigned ri_period = 1U << (setup->ri_index / 161U), ri_offset = setup->ri_index % 161U;
		/* (tti - N_OFFSET,CQI - N_OFFSET,RI) mod (Npd * M_RI) with N_OFFSET,RI = -ri_offset. */
		if ((tti + 10240U * 4U - offset + ri_offset) % (period * ri_period) == 0) return setup_uci_ri;
	}
	return setup_uci_cqi;
}
