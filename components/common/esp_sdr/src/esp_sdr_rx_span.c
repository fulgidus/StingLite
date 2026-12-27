/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Based on ESPARGOS esp-sdr (github.com/ESPARGOS/esp-sdr), via the esp-sdr-zephyr port; rewritten and extended here.
 *
 * Span capture (esp_sdr_rx.h): one gapless burst over the capture bank and DAC banks 1 and 2, seams checked by
 * sentinels afterwards. Overwrites everything staged in those banks.
 */

#include <errno.h>

#include "esp_sdr_priv.h"

#define DUMP_WRITE_INDEX_REG 0x60033d60U
#define RING_WORDS 16384U
#define RING_MASK  (RING_WORDS - 1U)
/* Words per bank visit, and how late a switch may come after them (the sentinel window). */
#define SPAN_UNIT  15360U
#define SPAN_LATE  768U
#define SPAN_LEAD  16U

static uint32_t *const span_bank[ESP_SDR_RX_SPAN_BANKS] = {
	__esp_sdr_bank_start, __esp_sdr_bank1_start, __esp_sdr_bank0_start,
};
/* MAC_DUMP_USAGE one-hot bit of each: bank n of the engine is at DUMP_BANK0_ADDR + n * 64 KiB. */
static const uint8_t span_bit[ESP_SDR_RX_SPAN_BANKS] = {2, 1, 0};

static ALWAYS_INLINE uint32_t write_index(void)
{
	return REG_READ(DUMP_WRITE_INDEX_REG) & RING_MASK;
}

static ALWAYS_INLINE void select_bank(uint32_t saved, unsigned int k)
{
	DUMP_USAGE_WRITE((saved & ~DUMP_USAGE_M) | (BIT(span_bit[k]) << DUMP_USAGE_S));
}

static void mark(uint32_t *bank, uint32_t at, uint32_t count)
{
	for (uint32_t j = 0; j < count; j++) bank[(at + j) & RING_MASK] = SENTINEL;
}

static uint32_t first_written(const uint32_t *bank, uint32_t at, uint32_t count)
{
	uint32_t j = 0;

	while (j < count && bank[(at + j) & RING_MASK] == SENTINEL) j++;
	return j;
}

static void add_segments(struct esp_sdr_rx_span *span, const uint32_t *bank, uint32_t from,
			 uint32_t count)
{
	from &= RING_MASK;
	while (count != 0U) {
		uint32_t n = MIN(count, RING_WORDS - from);

		span->seg[span->segs].words = bank + from;
		span->seg[span->segs].count = n;
		span->segs++;
		span->count += n;
		count -= n;
		from = 0;
	}
}

/* noinline: inlined, it ran from flash in its caller, and a cache miss moved t0 against the start by ~80 samples. */
IRAM_ATTR __attribute__((noinline)) static int span_locked(uint32_t rate_bits, size_t count, uint64_t at_cycle,
				 esp_sdr_rx_span_fn_t fn, void *user, struct esp_sdr_rx_span *span)
{
	const uint32_t ctrl = DUMP_CTRL_CIRCULAR | rate_bits;
	const unsigned int units = (unsigned int)((count + SPAN_UNIT - 1U) / SPAN_UNIT);
	const uint32_t last = (uint32_t)count - (units - 1U) * SPAN_UNIT;
	uint32_t saved, w0, wi = 0, start[ESP_SDR_RX_SPAN_BANKS + 1];
	uint32_t t_start, limit;

	mark(span_bank[0], 0, RING_WORDS);
	(void)esp_sdr_rx_gain_refresh();
	while (sdr_cycles64() < at_cycle) {
	}
	saved = DUMP_USAGE_READ();
	REG_WRITE(DUMP_CTRL_REG, 0);
	REG_WRITE(DUMP_CONFIG_REG, DUMP_CONFIG_IQ);
	REG_WRITE(DUMP_CTRL_REG, ctrl);
	select_bank(saved, 0);
	span->t0 = sdr_cycles64();
	REG_WRITE(DUMP_CTRL_REG, ctrl | DUMP_CTRL_RUN);
	t_start = sdr_cycles32();
	w0 = write_index();
	start[0] = w0;
	for (unsigned int k = 1; k < units; k++) {
		start[k] = (w0 + k * SPAN_UNIT) & RING_MASK;
		mark(span_bank[k], start[k] - SPAN_LEAD, SPAN_LEAD + k * SPAN_LATE);
		if (k + 1U < units) {
			mark(span_bank[k], start[k] + SPAN_UNIT - SPAN_LEAD, SPAN_LEAD + (k + 1U) * SPAN_LATE);
		}
	}
	/* 20 ms: longer than any span at 16 MS/s. */
	limit = 20000U * (sdr_cycles_per_sec() / 1000000U);
	for (unsigned int k = 0; k < units; k++) {
		const uint32_t want = k + 1U < units ? SPAN_UNIT : last + SPAN_LEAD;
		const uint32_t from = k == 0U ? w0 : wi;

		do {
			wi = write_index();
			if (sdr_cycles32() - t_start > limit) {
				REG_WRITE(DUMP_CTRL_REG, 0);
				DUMP_USAGE_WRITE(saved);
				return -ETIMEDOUT;
			}
		} while (((wi - from) & RING_MASK) < want);
		if (k + 1U < units) {
			select_bank(saved, k + 1U);
			wi = write_index();
			if (fn != NULL) fn(user, k);
		}
	}
	REG_WRITE(DUMP_CTRL_REG, 0);
	esp_sdr_dump_disarm(saved);

	/* The seams. Unit 0 starts at the first written word of its bank, at or before w0. */
	span->segs = 0;
	span->count = 0;
	span->late = 0;
	{
		uint32_t back = 0;

		while (back < 256U && span_bank[0][(w0 - back - 1U) & RING_MASK] != SENTINEL) back++;
		if (back == 256U) return -EIO;
		start[0] = (w0 - back) & RING_MASK;
	}
	for (unsigned int k = 1; k < units; k++) {
		const uint32_t window = SPAN_LEAD + k * SPAN_LATE;
		const uint32_t at = (start[k] - SPAN_LEAD) & RING_MASK;
		const uint32_t j = first_written(span_bank[k], at, window);

		/* Written from the window's first word: impossible; none written: a late switch. */
		if (j == 0U || j == window) return -EIO;
		start[k] = (at + j) & RING_MASK;
		span->late = MAX(span->late, j - SPAN_LEAD);
		if (span_bank[k - 1U][start[k]] != SENTINEL ||
		    span_bank[k - 1U][(start[k] - 1U) & RING_MASK] == SENTINEL) {
			return -EIO;
		}
	}
	for (unsigned int k = 0; k < units; k++) {
		uint32_t n = k + 1U < units ? (start[k + 1U] - start[k]) & RING_MASK : last;

		add_segments(span, span_bank[k], start[k], n);
	}
	return 0;
}

int esp_sdr_rx_capture_span_at(enum esp_sdr_rate rate, size_t count, uint64_t at_cycle,
			       uint32_t max_wait_us, esp_sdr_rx_span_fn_t fn, void *user,
			       struct esp_sdr_rx_span *span)
{
	uint32_t bits;
	uint64_t now;
	unsigned int key;
	int ret;

	switch (rate) {
	case ESP_SDR_RATE_40MSPS:
		bits = DUMP_CTRL_40MSPS;
		break;
	case ESP_SDR_RATE_16MSPS:
		bits = DUMP_CTRL_16MSPS;
		break;
	case ESP_SDR_RATE_80MSPS:
		bits = 0U;
		break;
	default:
		return -EINVAL;
	}
	if (count < ESP_SDR_SAMPLES_MIN || count > ESP_SDR_RX_SPAN_MAX) return -EINVAL;
	now = sdr_cycles64();
	if (at_cycle > now &&
	    at_cycle - now > (uint64_t)max_wait_us * (sdr_cycles_per_sec() / 1000000U)) {
		return -EINVAL;
	}
	sdr_mutex_lock(&esp_sdr_lock);
	if (!esp_sdr_ready) {
		sdr_mutex_unlock(&esp_sdr_lock);
		return -EAGAIN;
	}
	key = sdr_irq_mask();
	ret = span_locked(bits, count, at_cycle, fn, user, span);
	sdr_irq_restore(key);
	sdr_mutex_unlock(&esp_sdr_lock);
	return ret;
}

void esp_sdr_rx_span_copy(const struct esp_sdr_rx_span *span, size_t from, size_t count,
			  uint32_t *out)
{
	for (unsigned int s = 0; s < span->segs && count != 0U; s++) {
		size_t n = span->seg[s].count;

		if (from >= n) {
			from -= n;
			continue;
		}
		n = MIN(n - from, count);
		for (size_t j = 0; j < n; j++) out[j] = span->seg[s].words[from + j];
		out += n;
		count -= n;
		from = 0;
	}
}

IRAM_ATTR __attribute__((noinline)) static int ring_locked(const uint32_t ctrl[2], const uint32_t per[2], const uint32_t *at, unsigned int changes,
							   uint32_t slack, uint64_t at_cycle, esp_sdr_rx_ring_fn_t fn, void *user,
							   struct esp_sdr_rx_ring *ring)
{
	uint32_t saved, w0, start, back = 0, seen, n = 0;

	(void)esp_sdr_rx_gain_refresh();
	/* The engine starts at word 0; were it elsewhere, the search for the first word below would run into old ones: -EIO. */
	mark(span_bank[0], RING_WORDS - 256U, 320);
	while (sdr_cycles64() < at_cycle) {
	}
	saved = DUMP_USAGE_READ();
	REG_WRITE(DUMP_CTRL_REG, 0);
	REG_WRITE(DUMP_CONFIG_REG, DUMP_CONFIG_IQ);
	REG_WRITE(DUMP_CTRL_REG, ctrl[0]);
	select_bank(saved, 0);
	ring->t0 = sdr_cycles64();
	REG_WRITE(DUMP_CTRL_REG, ctrl[0] | DUMP_CTRL_RUN);
	start = sdr_cycles32();
	w0 = seen = write_index();
	ring->late = 0;
	for (unsigned int k = 0; k < changes; k++) {
		do {
			const uint32_t w = write_index();

			n += (w - seen) & RING_MASK;
			seen = w;
			if (sdr_cycles32() - start > (at[k] + 16U * RING_WORDS) * per[1]) break;
		} while (n < at[k]);
		if (k + 1U < changes) {
			select_bank(saved, (k + 1U) % 2U);
			if (k == 0U && ctrl[1] != ctrl[0]) {
				REG_WRITE(DUMP_CTRL_REG, ctrl[1] | DUMP_CTRL_RUN);
				ring->turn = n + ((write_index() - seen) & RING_MASK);
			}
		} else {
			REG_WRITE(DUMP_CTRL_REG, 0);
			esp_sdr_dump_disarm(saved);
		}
		ring->late = MAX(ring->late, n - at[k]);
		if (n < at[k] || (k + 1U < changes && n - at[k] > slack)) {
			REG_WRITE(DUMP_CTRL_REG, 0);
			esp_sdr_dump_disarm(saved);
			return n < at[k] ? -ETIMEDOUT : -EIO;
		}
		if (k == 0U) {	/* the first written word: at or before w0 */
			while (back < 256U && span_bank[0][(w0 - back - 1U) & RING_MASK] != SENTINEL) back++;
			ring->first = (w0 - back) & RING_MASK;
			ring->bank[0] = span_bank[0];
			ring->bank[1] = span_bank[1];
		}
		if (fn(user, k, k + 1U < changes ? start + at[0] * per[0] + (at[k + 1U] - at[0] - 32U) * per[1] : 0U) && k + 1U < changes) {
			REG_WRITE(DUMP_CTRL_REG, 0);
			esp_sdr_dump_disarm(saved);
			break;
		}
	}
	return back < 256U ? 0 : -EIO;
}

static uint32_t ring_bits(enum esp_sdr_rate rate)
{
	return DUMP_CTRL_CIRCULAR | (rate == ESP_SDR_RATE_40MSPS ? DUMP_CTRL_40MSPS : rate == ESP_SDR_RATE_16MSPS ? DUMP_CTRL_16MSPS : 0U);
}

int esp_sdr_rx_capture_ring_at(enum esp_sdr_rate rate, enum esp_sdr_rate then, const uint32_t *at, unsigned int changes, uint32_t slack,
			       uint64_t at_cycle, uint32_t max_wait_us, esp_sdr_rx_ring_fn_t fn, void *user,
			       struct esp_sdr_rx_ring *ring)
{
	const uint64_t now = sdr_cycles64();
	const uint32_t hz = esp_sdr_rx_rate_hz(rate), hz2 = esp_sdr_rx_rate_hz(then);
	unsigned int key;
	int ret;

	if (hz == 0U || hz2 == 0U || changes == 0U || at[changes - 1U] > RING_WORDS - 16U + (rate == then ? 0U : at[0]) ||
	    (at_cycle > now && at_cycle - now > (uint64_t)max_wait_us * (sdr_cycles_per_sec() / 1000000U))) {
		return -EINVAL;
	}
	sdr_mutex_lock(&esp_sdr_lock);
	if (!esp_sdr_ready) {
		sdr_mutex_unlock(&esp_sdr_lock);
		return -EAGAIN;
	}
	key = sdr_irq_mask();
	ret = ring_locked((const uint32_t[]){ring_bits(rate), ring_bits(then)}, (const uint32_t[]){sdr_cycles_per_sec() / hz, sdr_cycles_per_sec() / hz2}, at,
			  changes, slack, at_cycle, fn, user, ring);
	sdr_irq_restore(key);
	sdr_mutex_unlock(&esp_sdr_lock);
	return ret;
}

uint32_t *esp_sdr_rx_ring_bank(unsigned int k)
{
	return span_bank[k];
}
