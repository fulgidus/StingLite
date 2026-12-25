/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The send side of the 20 MHz cell: PUSCH and PUCCH placement on the 100 PRB uplink with the 50 PRB renderer of
 * lte_phy, then the PRACH and the uplink frequency rule. */
#include <errno.h>

#include "lte_ue_priv.h"

#include "lte20.h"

enum {
	shift_max = 49,       /* msg3_real_stage_shift_rb */
	pusch_max_prb = 8,    /* the PUSCH encoder's limit */
	/* m = 48: slot 0 on PRB 24, slot 1 on PRB 25 of the 50 PRB grid, next to the carrier (weakest interpolation
	 * image). */
	pucch_render_m = 48,
};
#define pucch_per_prb (36U / LTE20_DELTA_SHIFT) /* resources per PRB: 12 shifts x 3 covers (nCS-AN 0) */

struct esp_sdr_sib2_rach lte20_sib2; /* read from the cell before any send */

unsigned lte20_ul_mhz(unsigned band, unsigned dl_mhz)
{
	/* Downlink minus uplink (MHz) of the FDD bands with a downlink the S3 tunes (1840-2780 MHz). */
	static const uint16_t gap[][2] = {{1, 190}, {2, 80}, {3, 95}, {4, 400}, {7, 120}, {9, 95}, {10, 400},
					  {23, 180}, {25, 80}, {30, 45}, {65, 190}, {66, 400}};

	for (unsigned i = 0; i < sizeof(gap) / sizeof(gap[0]); i++) {
		/* The PRACH LO is 7 MHz lower, and the PLL reaches down to 1840 MHz. */
		if (gap[i][0] == band) return dl_mhz >= gap[i][1] + 1847U ? dl_mhz - gap[i][1] : 0;
	}
	return 0;
}

int lte20_pusch_map(unsigned rb_start, unsigned rb_count, unsigned *render_rb, int *shift_rb)
{
	if (rb_count < 1 || rb_count > pusch_max_prb || rb_start + rb_count > LTE20_NPRB) return -EINVAL;
	int render = LTE20_RENDER_PRB / 2 - (int)rb_count / 2;
	int shift = (int)rb_start - LTE20_RENDER_OFFSET - render;

	if (shift > shift_max) {
		render += shift - shift_max;
		shift = shift_max;
	} else if (shift < -shift_max) {
		render -= -shift_max - shift;
		shift = -shift_max;
	}
	*render_rb = (unsigned)render;
	*shift_rb = shift;
	return 0;
}

static struct esp_sdr_pucch1a_config pucch_config(unsigned resource, unsigned subframe, bool render)
{
	return (struct esp_sdr_pucch1a_config){
		.pci = LTE20_PCI, .resource = (uint16_t)resource, .subframe = (uint8_t)subframe,
		.delta_shift = LTE20_DELTA_SHIFT, .cyclic_shifts = 0,
		/* Cyclic shift and cover do not depend on the PRB: only m moves to pucch_render_m. */
		.bandwidth_prbs = render ? LTE20_RENDER_PRB : LTE20_NPRB,
		.cqi_prbs = render ? (uint8_t)(pucch_render_m - resource / pucch_per_prb) : LTE20_NRB_CQI,
	};
}

int lte20_pucch_stage(uint16_t resource, unsigned subframe, bool ack, float cfo_hz, size_t counts[3])
{
	unsigned prb[2], rendered[2];

	if (resource / pucch_per_prb > pucch_render_m) return -EINVAL;
	const struct esp_sdr_pucch1a_config cell = pucch_config(resource, 0, false),
					    render = pucch_config(resource, subframe, true);
	int ret = esp_sdr_pucch1a_prb(&cell, prb);

	if (ret == 0) ret = esp_sdr_pucch1a_prb(&render, rendered);
	if (ret == 0) ret = esp_sdr_pucch1a_stage_sum(&render, &resource, 1, ack, cfo_hz, counts);
	if (ret == 0) {
		ret = msg3_real_bank_shift_slots((int)prb[0] - LTE20_RENDER_OFFSET - (int)rendered[0],
						 (int)prb[1] - LTE20_RENDER_OFFSET - (int)rendered[1]);
	}
	return ret;
}

/* ---- The PRACH of the 20 MHz cell (its root and zone, format 0) and the uplink frequency rule.
 * The preamble is made on the chip like the 10 MHz ones (phy10_prach.c, at RB 7 of 50 PRB) and sent the same
 * way (lte_ue_access.c rach_send_preamble): three DAC banks, 14 samples left out at each seam, the LO near the
 * preamble. */

static int tune(uint32_t mhz, int32_t *rest)
{
	int ret = esp_sdr_set_freq(mhz);

	*rest = esp_sdr_get_lo_residual_hz();
	return ret == -ERANGE ? 0 : ret;
}

int lte20_tune_all(struct lte20_lo_rest *rest)
{
	int ret = tune(LTE20_PRACH_LO_MHZ, &rest->prach_hz);

	if (ret == 0) ret = tune(LTE20_UL_MHZ, &rest->ul_hz);
	if (ret == 0) ret = tune(LTE20_DL_MHZ, &rest->dl_hz);
	return ret;
}

float lte20_ul_cfo_hz(float dl_cfo_hz, int32_t dl_rest_hz, int32_t tx_rest_hz)
{
	/* dl_cfo = -(crystal error at the downlink) - dl_rest; the uplink needs -(crystal error there) - tx_rest. */
	return (dl_cfo_hz + (float)dl_rest_hz) * ((float)LTE20_UL_MHZ / (float)LTE20_DL_MHZ) - (float)tx_rest_hz;
}

int lte20_prach_send(const struct lte_prach_fixture *preamble, float cfo_hz, uint32_t target_cycle)
{
	/* The hole the driver's seams leave at each bank seam, in samples: left out of the waveform. */
	static const size_t bank_gap_samples[2] = {14, 14};
	size_t counts[3];

	float shift_hz = cfo_hz + ((float)LTE20_PRACH_RB - LTE20_PRACH_FIXTURE_RB) * lte_rb_hz +
			 (LTE20_UL_MHZ - LTE20_PRACH_LO_MHZ) * 1e6f;
	int ret = esp_sdr_tx_loop_begin_on(ESP_SDR_RATE_40MSPS, LTE20_PRACH_LO_MHZ);

	if (ret != 0) return ret;
	ret = lte_stage_waveform(preamble->chunks, preamble->lengths, shift_hz, bank_gap_samples, counts);
	if (ret == 0) ret = esp_sdr_tx_fire_frame(counts, target_cycle);
	/* Back to the downlink with a short settle: the RAR window opens 3 ms after the preamble. */
	uint32_t settle = esp_sdr_retune_settle_us();

	esp_sdr_fastlock_set_settle(MIN(settle, 125U));
	int switched = esp_sdr_tx_loop_end_on(LTE20_DL_MHZ);

	esp_sdr_fastlock_set_settle(settle);
	return ret != 0 ? ret : switched;
}
