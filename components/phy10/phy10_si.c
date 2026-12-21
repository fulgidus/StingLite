/* SPDX-License-Identifier: AGPL-3.0-or-later */
#include <errno.h>
#include <limits.h>
#include <math.h>

#include <esp_sdr/esp_sdr.h>
#include <esp_sdr/esp_sdr_rx.h>

#include "lte_ue_priv.h"
#include "sdr_os.h"


struct s3_lte_prerach s3_lte_prerach;

/* The last SIB2 read, keyed on SIB1's value tag (36.331 5.2.1.3). */
static struct {
	bool valid;
	unsigned tag;
	struct esp_sdr_sib2_rach rach;
} sib2_cache;

static int capture_si(struct esp_sdr_rx_burst *burst, uint64_t expected, int *start)
{
	uint64_t at = expected - 20 * cycles_per_us;
	int64_t wait_us = ((int64_t)at - (int64_t)sdr_cycles64()) / cycles_per_us;
	if (wait_us > 1800) sdr_sleep_us(wait_us - 1200);
	if (sdr_cycles64() >= at) return -ETIME;
	uint64_t observed;
	int ret = esp_sdr_rx_capture_at(ESP_SDR_RATE_16MSPS, ESP_SDR_SAMPLES_MAX, burst, at, 5000, &observed);
	if (ret == 0) {
		int nominal = lround(((int64_t)expected - (int64_t)observed - 2100) / LTE_DL_CYCLES_PER_SAMPLE);
		*start = esp_sdr_dl_refine_cp(burst->words, burst->count, nominal);
	}
	return ret;
}

/* Offset from the anchor to the next opportunity with at least 2 ms lead. */
static unsigned next_subframe(uint64_t anchor, unsigned interval, unsigned phase)
{
	uint64_t earliest = sdr_cycles64() + 2 * cycles_per_subframe;
	unsigned first = earliest > anchor ? (earliest - anchor + cycles_per_subframe - 1) / cycles_per_subframe : 0;
	return first + (interval + phase - first % interval) % interval;
}

static int read_mib(struct s3_lte_system_info *info, struct esp_sdr_rx_burst *burst)
{
	uint64_t observed;
	uint64_t anchor = 0;
	for (unsigned attempt = 0; attempt < 5; attempt++) {
		int ret = esp_sdr_rx_capture_at(ESP_SDR_RATE_16MSPS, ESP_SDR_SAMPLES_MAX, burst, 0, 0, &observed);
		if (ret != 0) return ret;
		int start, sf;
		float coherence;
		if (esp_sdr_dl_sync(burst->words, burst->count, &start, &sf, &coherence, NULL) == 0 &&
		    coherence >= 0.8f && fabsf(esp_sdr_dl_get_cfo()) <= (float)S3_LTE_SYNC_CFO_MAX_HZ) {
			anchor = observed + (int64_t)lround(start * LTE_DL_CYCLES_PER_SAMPLE) - sf * cycles_per_subframe;
			info->cfo = esp_sdr_dl_get_cfo();	/* before a SIB1 fallback's own sync overwrites it */
			info->sync_cycle = observed;
			break;
		}
	}
	if (!anchor) return -ENOMSG;
	for (unsigned attempt = 0; attempt < 8; attempt++) {
		uint64_t expected = anchor + next_subframe(anchor, 10, 0) * (uint64_t)cycles_per_subframe;
		int start;
		if (capture_si(burst, expected, &start) != 0) continue;
		struct esp_sdr_mib mib;
		if (esp_sdr_mib_decode(burst->words, burst->count, start, &mib) != 1) continue;
		if (mib.nprb != 50 || mib.ports != 2 || mib.phich_ext || mib.phich_res != 2) return -ENOTSUP;
		info->frame_start = expected;
		info->sfn = mib.sfn;
		return 0;
	}
	return -ENOMSG;
}

static int read_sib1(struct s3_lte_system_info *info, struct esp_sdr_rx_burst *burst)
{
	unsigned phase = (info->sfn % 2) * 10 + 5;
	for (unsigned attempt = 0; attempt < 8; attempt++) {
		uint64_t expected = info->frame_start + next_subframe(info->frame_start, 20, phase) *
			(uint64_t)cycles_per_subframe;
		int start;
		if (capture_si(burst, expected, &start) != 0) continue;
		uint8_t payload[64];
		int len = esp_sdr_si_from_capture(burst->words, burst->count, start, 5, payload, sizeof(payload));
		if (len <= 0 && esp_sdr_sib1_from_capture(burst->words, burst->count, payload) == 1) len = 32;
		if (len > 0 && esp_sdr_sib1_parse(payload, len, &info->sib1) == 0) {
			return info->sib1.tdd || info->sib1.barred ? -ENOTSUP : 0;
		}
	}
	return -ENOMSG;
}

static int read_sib2(struct s3_lte_system_info *info, struct esp_sdr_rx_burst *burst)
{
	unsigned period = esp_sdr_si_period_ms(info->sib1.si_period_frames);
	if (!period) return -ENOMSG; /* si-Periodicity 7: no sweep (next_subframe divides by the period) */
	unsigned phase = (period - info->sfn * 10 % period) % period;
	unsigned window = info->sib1.si_window_ms;
	enum { recorded_offset = 2, preferred_attempts = 3 };
	/* SIB2's window starts at subframe 0: retry the observed offset in consecutive SI periods, then the rest of the
	 * window. */
	for (unsigned i = 0; i < window + preferred_attempts - 1; i++) {
		unsigned delta = i < preferred_attempts ? 0 : i - preferred_attempts + 1;
		unsigned offset = (recorded_offset + delta) % window;
		if (offset % 20 == 5) continue; /* An even-frame SF5 carries SIB1. */
		unsigned frame_offset = next_subframe(info->frame_start, period, (phase + offset) % period);
		uint64_t expected = info->frame_start + frame_offset * (uint64_t)cycles_per_subframe;
		int start;
		if (capture_si(burst, expected, &start) != 0) continue;
		uint8_t payload[96];
		int len = esp_sdr_si_from_capture(burst->words, burst->count, start, offset % 10, payload, sizeof(payload));
		if (len <= 0) continue;
		int ret = esp_sdr_sib2_parse(payload, len, &info->rach);
		if (ret == 0 || ret == -ENOTSUP) return ret;
	}
	return -ENOMSG;
}

/* SIB3/5/6/7: same SI window slot as SIB2, tried after it. Every SI message carries the SI whose typeAndInfo
 * entry is first in its list; a cell that schedules a redirection SIB announces it in SIB1's schedule mask. Each
 * parser accepts only its own entry key, so a mismatched payload is rejected without side effects. */
static int read_other_sibs(struct s3_lte_system_info *info, struct esp_sdr_rx_burst *burst)
{
	const uint64_t mask = info->sib1.sib_schedule_mask;
	unsigned period = esp_sdr_si_period_ms(info->sib1.si_period_frames);
	if (!period || !mask) return 0; /* si-Periodicity 7: no sweep */
	unsigned phase = (period - info->sfn * 10 % period) % period;
	unsigned window = info->sib1.si_window_ms;
	for (unsigned i = 0; i < window; i++) {
		if (i % 20 == 5) continue; /* an even-frame SF5 carries SIB1 */
		unsigned frame_offset = next_subframe(info->frame_start, period, (phase + i) % period);
		uint64_t expected = info->frame_start + frame_offset * (uint64_t)cycles_per_subframe;
		int start;
		if (capture_si(burst, expected, &start) != 0) continue;
		uint8_t payload[96];
		int len = esp_sdr_si_from_capture(burst->words, burst->count, start, i % 10, payload, sizeof(payload));
		if (len <= 0) continue;
		struct esp_sdr_sib_priority p;
		if ((mask & (1ULL << 3)) && esp_sdr_sib3_parse(payload, (size_t)len, &p) == 0 && p.present) {
			info->lte_priority = p.priority; /* serving frequency priority from SIB3 */
			info->lte_priority_set = true;
		}
		if ((mask & (1ULL << 5)) && esp_sdr_sib5_parse(payload, (size_t)len, &p) == 0 && p.present) {
			info->lte_priority = p.priority; /* inter-frequency LTE neighbour priority from SIB5 */
			info->lte_priority_set = true;
		}
		if ((mask & (1ULL << 6)) && esp_sdr_sib6_parse(payload, (size_t)len, &p) == 0 && p.present) {
			info->legacy_priority = p.priority;
			info->legacy_priority_set = true;
		}
		if ((mask & (1ULL << 7)) && esp_sdr_sib7_parse(payload, (size_t)len, &p) == 0 && p.present) {
			info->legacy_priority = p.priority;
			info->legacy_priority_set = true;
		}
	}
	return 0;
}

int s3_lte_read_system_info(struct lte_ue *ue, struct s3_lte_system_info *info)
{
	struct esp_sdr_rx_burst burst;
	int ret = read_mib(info, &burst);
	if (ret != 0) {
		lte_print(ue, "LTE MIB acquisition result=%d", ret);
		lte_note(ue, LTE_NOTE_SI_MIB);
		return ret;
	}
	ret = read_sib1(info, &burst);
	if (ret != 0) {
		lte_print(ue, "LTE SIB1 acquisition result=%d", ret);
		lte_note(ue, LTE_NOTE_SI_SIB1);
		return ret;
	}
	info->sib2_cached = sib2_cache.valid && sib2_cache.tag == info->sib1.si_value_tag;
	if (info->sib2_cached) {
		info->rach = sib2_cache.rach;
	} else {
		ret = read_sib2(info, &burst);
		if (ret != 0) {
			lte_print(ue, "LTE SIB2 acquisition result=%d", ret);
			lte_note(ue, LTE_NOTE_SI_SIB2);
			return ret;
		}
		sib2_cache.valid = true;
		sib2_cache.tag = info->sib1.si_value_tag;
		sib2_cache.rach = info->rach;
	}
	read_other_sibs(info, &burst);
	return 0;
}
