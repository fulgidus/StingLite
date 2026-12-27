/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Based on ESPARGOS esp-sdr (github.com/ESPARGOS/esp-sdr), via the esp-sdr-zephyr port; rewritten and extended here. */

/* ESP-SDR receive: gain, low-pass, burst and decimated capture of raw baseband I/Q (undocumented debug path). */

#ifndef ESP_SDR_ESP_SDR_RX_H_
#define ESP_SDR_ESP_SDR_RX_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include <esp_sdr/esp_sdr.h>

/** Gain index that selects the hardware AGC. */
#define ESP_SDR_RX_GAIN_AUTO (-1)

/** Low-pass filter code that restores the PHY-calibrated setting. */
#define ESP_SDR_RX_LPF_AUTO (-1)
/** Largest raw low-pass filter capacitor code (six bits). */
#define ESP_SDR_RX_LPF_MAX 63

/** Result of one burst capture. */
struct esp_sdr_rx_burst {
	/** Raw words, Q in bits 9:0 and I in bits 19:10 (signed). Valid until the next capture. */
	uint32_t *words;
	/** Number of complex samples. */
	size_t count;
};

/** Hardware AGC (ESP_SDR_RX_GAIN_AUTO) or a fixed gain table index (not dB). 0, -EINVAL, -EAGAIN. */
int esp_sdr_rx_set_gain(int index);

/** Raw low-pass capacitor code 0 (widest) to ESP_SDR_RX_LPF_MAX, or ESP_SDR_RX_LPF_AUTO. 0 or -EINVAL. */
int esp_sdr_rx_set_lpf(int code);

/** @return Start of the burst words (the last capture's, until the next capture). */
uint32_t *esp_sdr_rx_burst_words(void);

/** Capture when the cycle counter reaches @p at_cycle, interrupts locked while waiting (<= @p max_wait_us) and
 * capturing; @p t0_out: cycle count just before the trigger (may be NULL). */
int esp_sdr_rx_capture_at(enum esp_sdr_rate rate, size_t count, struct esp_sdr_rx_burst *burst,
			  uint64_t at_cycle, uint32_t max_wait_us, uint64_t *t0_out);

/** Banks a span capture visits, and the most samples it takes (three bank visits of 15360). */
#define ESP_SDR_RX_SPAN_BANKS 3U
#define ESP_SDR_RX_SPAN_MAX 46080U

/** One gapless capture longer than a bank: up to 2 * ESP_SDR_RX_SPAN_BANKS - 1 runs of raw words in time order. */
struct esp_sdr_rx_span {
	struct {
		const uint32_t *words;
		uint32_t count;
	} seg[2U * ESP_SDR_RX_SPAN_BANKS - 1U];
	unsigned int segs;
	/** Samples in all runs. */
	uint32_t count;
	/** Cycle count just before the engine started (the first sample, to a few samples). */
	uint64_t t0;
	/** The latest bank switch, in samples after its nominal point (diagnosis). */
	uint32_t late;
};

/** Called right after the engine left bank @p done (0, 1): that bank's samples can be read. */
typedef void (*esp_sdr_rx_span_fn_t)(void *user, unsigned int done);

/** Capture @p count gapless samples across the three banks (capture, TX 1, TX 2; 15360 each), seams checked
 * by sentinels. Interrupts locked from the wait for @p at_cycle (0: at once; -EINVAL past @p max_wait_us) to the
 * end. Overwrites all staged banks. @p fn (optional) runs after each bank switch and must return within ~15 us.
 * 0, -EINVAL, -EAGAIN, -ETIMEDOUT, -EIO (seam not gapless). */
int esp_sdr_rx_capture_span_at(enum esp_sdr_rate rate, size_t count, uint64_t at_cycle,
			       uint32_t max_wait_us, esp_sdr_rx_span_fn_t fn, void *user,
			       struct esp_sdr_rx_span *span);

/** A gapless capture that is read while it runs: the engine changes between two banks (capture, TX 1) at given samples, and
 * the bank it left can be read. Sample n lies in bank[k % 2][(first + n) % ESP_SDR_RX_RING], k: the changes before it. */
#define ESP_SDR_RX_RING 16384U
struct esp_sdr_rx_ring {
	const uint32_t *bank[2];
	uint32_t first;
	/** Cycle count just before the engine started. */
	uint64_t t0;
	/** The latest change, in samples after its point (diagnosis). */
	uint32_t late;
	/** Two rates: the first sample taken at the second one, to a few samples. */
	uint32_t turn;
};

/** The ring's banks (0, 1) and the third one (2), which it leaves alone. */
uint32_t *esp_sdr_rx_ring_bank(unsigned int k);

/** Called after change k (0 .. changes - 1; the last one is the end): what lies before it can be read. It may work until
 * the calling core's cycle count @p until (the last call: any time). true: enough, stop here. */
typedef bool (*esp_sdr_rx_ring_fn_t)(void *user, unsigned int k, uint32_t until);

/** Capture at @p at_cycle with changes at samples @p at[] (rising, the last: the end, <= ESP_SDR_RX_RING - 16). Interrupts
 * locked up to the end. @p then: the rate from the first change on; if it is another one the capture may be at[0] samples longer than
 * the ring: its end then lies over its beginning. A change @p slack samples late is an error (-EIO). 0, -EINVAL, -EAGAIN, -ETIMEDOUT, -EIO. */
int esp_sdr_rx_capture_ring_at(enum esp_sdr_rate rate, enum esp_sdr_rate then, const uint32_t *at, unsigned int changes, uint32_t slack,
			       uint64_t at_cycle, uint32_t max_wait_us, esp_sdr_rx_ring_fn_t fn, void *user,
			       struct esp_sdr_rx_ring *ring);

/** Copy @p count words of @p span from sample @p from into @p out (fewer when the span ends). */
void esp_sdr_rx_span_copy(const struct esp_sdr_rx_span *span, size_t from, size_t count,
			  uint32_t *out);

/** @return Capture sample rate in Hz, or 0 for an unknown rate. */
uint32_t esp_sdr_rx_rate_hz(enum esp_sdr_rate rate);

/* Receive words carry Q in the low field (checked against a known carrier); transmit words the other way round. */

/** @return In-phase component of a raw receive word, -512 to 511. */
static inline int16_t esp_sdr_rx_i(uint32_t word)
{
	return (int16_t)((int32_t)(word << 12) >> 22);
}

/** @return Quadrature component of a raw receive word, -512 to 511. */
static inline int16_t esp_sdr_rx_q(uint32_t word)
{
	return (int16_t)((int32_t)(word << 22) >> 22);
}

#endif /* ESP_SDR_ESP_SDR_RX_H_ */
