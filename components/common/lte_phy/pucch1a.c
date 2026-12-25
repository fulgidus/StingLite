/* SPDX-License-Identifier: AGPL-3.0-or-later */
#include <errno.h>
#include <math.h>
#include <esp_sdr/msg3_real.h>
#include "srsran/phy/common/sequence.h"
#include "srsran/phy/common/zc_sequence.h"
#include "lte_phy_internal.h"

static unsigned gold_byte(srsran_sequence_state_t *sequence)
{
	uint8_t bits[8] = {0};
	unsigned value = 0;

	srsran_sequence_state_apply_bit(sequence, bits, bits, sizeof(bits));
	for (unsigned i = 0; i < sizeof(bits); i++) value |= (unsigned)bits[i] << i;
	return value;
}

/* One resource's PRB, orthogonal cover and cyclic shift offset per slot, and whether n' is odd (S(ns) = j);
 * TS 36.211 5.4.1, 5.4.3, normal CP. */
struct pucch1a_place {
	unsigned prb[2], occ[2], shift[2];
	bool odd[2];
};

static int pucch1a_place(const struct esp_sdr_pucch1a_config *cfg, unsigned resource,
			 struct pucch1a_place *place)
{
	unsigned delta = cfg->delta_shift;
	unsigned mixed = 3U * cfg->cyclic_shifts / delta;
	bool in_mixed_prb = resource < mixed;
	unsigned nprime_size = in_mixed_prb ? cfg->cyclic_shifts : 12U;
	unsigned per_prb = 3U * nprime_size / delta;
	unsigned offset = in_mixed_prb ? resource : resource - mixed;
	unsigned nprime = offset % per_prb;
	unsigned m = cfg->cqi_prbs;

	if (!in_mixed_prb) m += offset / per_prb + (cfg->cyclic_shifts != 0);
	if (m / 2U >= cfg->bandwidth_prbs) return -ERANGE;
	for (unsigned slot = 0; slot < 2; slot++) {
		place->prb[slot] = (m + slot) % 2 ? cfg->bandwidth_prbs - 1U - m / 2U : m / 2U;
		if (slot == 1) {
			if (in_mixed_prb) {
				unsigned permuted = (nprime + 2U) % per_prb;
				nprime = permuted / 3U + (permuted % 3U) * nprime_size / delta;
			} else {
				nprime = (3U * (nprime + 1U)) % (per_prb + 1U) - 1U;
			}
		}
		place->occ[slot] = nprime * delta / nprime_size;
		place->shift[slot] = (nprime * delta + place->occ[slot] % delta) % nprime_size;
		place->odd[slot] = nprime % 2U != 0;
	}
	return 0;
}

static bool pucch1a_config_valid(const struct esp_sdr_pucch1a_config *cfg)
{
	return cfg->pci <= 503 && cfg->subframe < 10 && cfg->bandwidth_prbs != 0 &&
	       cfg->bandwidth_prbs <= 110 && cfg->cqi_prbs <= cfg->bandwidth_prbs &&
	       cfg->cyclic_shifts <= 7 && cfg->delta_shift >= 1 && cfg->delta_shift <= 3 &&
	       cfg->cyclic_shifts % cfg->delta_shift == 0;
}

int esp_sdr_pucch1a_prb(const struct esp_sdr_pucch1a_config *cfg, unsigned prb[2])
{
	struct pucch1a_place place;
	if (!cfg || !prb || !pucch1a_config_valid(cfg)) return -EINVAL;
	int ret = pucch1a_place(cfg, cfg->resource, &place);
	if (ret == 0) {
		prb[0] = place.prb[0];
		prb[1] = place.prb[1];
	}
	return ret;
}

/* Peak estimate: the base sequence at 8x the 12-tone rate (B[m]); cyclic shift cs moves it by 8 cs samples.
 * The largest sample is within 1 / cos(11 pi / 192) = 1.6% of the continuous peak. */
enum { peak_points = 96 };

static void pucch1a_base_time(const cplxf base[12], cplxf out[peak_points])
{
	/* e^(j 2 pi / 96), stepped (drift ~1e-5). */
	const cplxf step = 0.997858923f + 0.065403129f * I;
	cplxf rotate = 1.0f;
	for (unsigned m = 0; m < peak_points; m++) {
		cplxf phasor = 1.0f, sum = 0.0f;
		for (unsigned k = 0; k < 12; k++) {
			sum += base[k] * phasor;
			phasor *= rotate;
		}
		out[m] = sum;
		rotate *= step;
	}
}

/* base_time: peak_points of scratch for the peak estimate of a sum, NULL for one resource. */
static int pucch1a_build(const struct esp_sdr_pucch1a_config *cfg, const uint16_t *resources,
			 unsigned count, bool ack, struct lte_pucch1a_frame *frame, cplxf *base_time)
{
	if (!cfg || !frame || !resources || count == 0 || count > LTE_PUCCH1A_MAX_SUM ||
	    !pucch1a_config_valid(cfg)) {
		return -EINVAL;
	}
	struct pucch1a_place place[LTE_PUCCH1A_MAX_SUM];
	unsigned kept = 0;
	for (unsigned i = 0; i < count; i++) {
		int ret = pucch1a_place(cfg, resources[i], &place[i]);
		if (i == 0 && ret != 0) return ret;
		/* A sum needs one PRB per slot: drop resources outside the first one's pair. */
		if (ret == 0 && place[i].prb[0] == place[0].prb[0] && place[i].prb[1] == place[0].prb[1]) {
			kept |= 1U << i;
		}
	}
	frame->kept = kept;
	frame->peak = frame->unit_peak = 0.0f;
	const bool estimate = base_time != NULL;
	unsigned first_slot = 2U * cfg->subframe;
	srsran_sequence_state_t cs_sequence, hopping;
	srsran_sequence_state_init(&cs_sequence, cfg->pci);
	srsran_sequence_state_advance(&cs_sequence, 8U * 7U * first_slot);
	if (cfg->group_hopping) {
		srsran_sequence_state_init(&hopping, cfg->pci / 30U);
		srsran_sequence_state_advance(&hopping, 8U * first_slot);
	}

	static const int8_t data_cover[3][4] = {
		{1, 1, 1, 1}, {1, -1, 1, -1}, {1, -1, -1, 1},
	};
	static const cplxf phase[12] = {
		1.0f, 0.866025404f + 0.5f * I, 0.5f + 0.866025404f * I, I,
		-0.5f + 0.866025404f * I, -0.866025404f + 0.5f * I, -1.0f,
		-0.866025404f - 0.5f * I, -0.5f - 0.866025404f * I, -I,
		0.5f - 0.866025404f * I, 0.866025404f - 0.5f * I,
	};
	cplxf base[12];
	unsigned previous_group = 30;
	const cplxf bit = ack ? -1.0f : 1.0f;
	for (unsigned slot = 0; slot < 2; slot++) {
		frame->prb[slot] = place[0].prb[slot];
		unsigned group = cfg->pci % 30U;
		if (cfg->group_hopping) group = (group + gold_byte(&hopping)) % 30U;
		if (group != previous_group) {
			if (srsran_zc_sequence_generate_lte(group, 0, 0.0f, 1, base) != 0) return -EINVAL;
			previous_group = group;
			if (estimate) {
				pucch1a_base_time(base, base_time);
				for (unsigned m = 0; m < peak_points; m++) {
					const float unit = cabsf(base_time[m]);
					if (unit > frame->unit_peak) frame->unit_peak = unit;
				}
			}
		}
		for (unsigned l = 0; l < 7; l++) {
			const unsigned cell_shift = gold_byte(&cs_sequence);
			cplxf *symbol = frame->symbols[slot * 7U + l];
			cplxf w[LTE_PUCCH1A_MAX_SUM];
			unsigned cs[LTE_PUCCH1A_MAX_SUM];
			for (unsigned k = 0; k < 12; k++) symbol[k] = 0.0f;
			for (unsigned i = 0; i < count; i++) {
				if (!(kept & 1U << i)) continue;
				const unsigned occ = place[i].occ[slot];
				cs[i] = (cell_shift + place[i].shift[slot]) % 12U;
				/* Pilots in symbols 2-4; the other four carry the BPSK bit and the slot's orthogonal cover. */
				const cplxf data_phase = place[i].odd[slot] ? bit * I : bit;
				w[i] = l >= 2 && l <= 4 ? phase[(4U * occ * (l - 2U)) % 12U] :
				       data_phase * (float)data_cover[occ][l < 2 ? l : l - 3U];
				unsigned phase_index = 0;
				for (unsigned k = 0; k < 12; k++) {
					symbol[k] += base[k] * phase[phase_index] * w[i];
					phase_index += cs[i];
					if (phase_index >= 12) phase_index -= 12;
				}
			}
			float power = 0.0f;
			for (unsigned m = 0; estimate && m < peak_points; m++) {
				cplxf x = 0.0f;
				for (unsigned i = 0; i < count; i++) {
					if (kept & 1U << i) x += w[i] * base_time[(m + 8U * cs[i]) % peak_points];
				}
				const float sample = crealf(x) * crealf(x) + cimagf(x) * cimagf(x);
				if (sample > power) power = sample;
			}
			if (sqrtf(power) > frame->peak) frame->peak = sqrtf(power);
		}
	}
	return 0;
}

int lte_pucch1a_build_sum(const struct esp_sdr_pucch1a_config *cfg, const uint16_t *resources,
			  unsigned count, bool ack, struct lte_pucch1a_frame *frame)
{
	cplxf base_time[peak_points];
	return pucch1a_build(cfg, resources, count, ack, frame, base_time);
}

int lte_pucch1a_build(const struct esp_sdr_pucch1a_config *cfg, bool ack,
		      struct lte_pucch1a_frame *frame)
{
	if (!cfg) return -EINVAL;
	const uint16_t resource = cfg->resource;
	return pucch1a_build(cfg, &resource, 1, ack, frame, NULL);
}
