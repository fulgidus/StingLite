/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Based on ESPARGOS esp-sdr (github.com/ESPARGOS/esp-sdr), via the esp-sdr-zephyr port; rewritten and extended here. */

/* ESP-SDR transmit: power steps and DAC bank sessions that play pre-filled banks at computed CPU cycles. */

#ifndef ESP_SDR_ESP_SDR_TX_H_
#define ESP_SDR_ESP_SDR_TX_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include <esp_sdr/esp_sdr.h>

#ifdef __cplusplus
extern "C" {
#endif

/** Transmit power step 0 (weakest) to 17 for the next transmission (vendor TX power ladder). 0 or -EINVAL. */
int esp_sdr_tx_set_gain(int index);

/** TX baseband low-pass codes (experimental; larger is narrower), kept across retunes. 0 or -EINVAL. */
int esp_sdr_tx_set_lpf(int code_a, int code_b);

/** @return DAC sample rate in Hz, or 0 if the DAC cannot run at @p rate. */
uint32_t esp_sdr_tx_rate_hz(enum esp_sdr_rate rate);

/** @return Raw transmit word for the DAC banks: I in bits 9:0, Q in bits 19:10. */
static inline __attribute__((always_inline)) uint32_t esp_sdr_tx_word(int16_t i, int16_t q)
{
	return ((uint32_t)i & 0x3ffU) | (((uint32_t)q & 0x3ffU) << 10);
}

/* A TX session holds the radio from esp_sdr_tx_loop_begin_on() to esp_sdr_tx_loop_end(). */

/* Open a TX session and select the carrier with a single PLL retune. 0, -EINVAL (rate), -EAGAIN (no init). */
int esp_sdr_tx_loop_begin_on(enum esp_sdr_rate rate, uint32_t mhz);
/* End the transmit session and restore RX directly on the given frequency. */
int esp_sdr_tx_loop_end_on(uint32_t mhz);

/** Bank @p bank and its size in words, NULL if none; write it only while the engine plays another or is halted. */
uint32_t *esp_sdr_tx_loop_buf(int bank, size_t *words);

/* CPU-own the DAC banks before filling them for a staged frame. */
void esp_sdr_tx_cpu_own(void);

/** @brief Stop playback, back to RX, release the radio. */
void esp_sdr_tx_loop_end(void);

/* Bank seams of a staged frame: the DAC hole at each seam is seam / 6 samples at 40 MS/s. */
#define ESP_SDR_SEAM_CYCLES   84U /* 14 samples at 40 MS/s: the hole the stack punctures */

/* Fire the three pre-filled banks of an open TX session with ESP_SDR_SEAM_CYCLES seams, first sample at
 * target_cycle (> 2 us ahead, else -ETIME). A late trigger still sends (returns 0). -EINVAL (counts),
 * -ETIMEDOUT (a bank did not finish). */
int esp_sdr_tx_fire_frame(const size_t counts[3], uint32_t target_cycle);

/* A stream: the three banks replayed as slots k = 0, 1, 2, ... back to back, every seam (bank 2 to bank 0 too)
 * ESP_SDR_SEAM_CYCLES, so three slots last (counts[0] + counts[1] + counts[2]) * 6 + 3 * ESP_SDR_SEAM_CYCLES
 * cycles at 40 MS/s, exactly, for as long as the stream runs. */

/* What the next slot does. */
enum esp_sdr_tx_slot {
	ESP_SDR_TX_SLOT_PLAY, /* its bank plays at its time */
	ESP_SDR_TX_SLOT_SKIP, /* silent (bank not ready); the slots after it keep their times */
	ESP_SDR_TX_SLOT_STOP, /* the stream ends when the playing bank does */
};

/* Called on the firing core, interrupts on, once slot k has started (bank k % 3 plays, or the slot is silent):
 * bank (k + 2) % 3 has finished and is the caller's to rewrite (bank writes only: never esp_sdr_tx_cpu_own() while
 * streaming). Returns what slot k + 1 does, before CCOUNT reaches deadline; later, the slot stays silent. */
typedef enum esp_sdr_tx_slot (*esp_sdr_tx_slot_fn_t)(void *user, uint32_t k, uint32_t deadline);

struct esp_sdr_tx_stream_stats {
	uint32_t played;  /* slots played */
	uint32_t skipped; /* slots left silent by the slot function */
	uint32_t late;    /* slots left silent because the slot function or an interrupt made the arming late */
};

/* The masked lead before each arming of a stream (an interrupt shorter than this cannot make it late). */
#define ESP_SDR_TX_STREAM_LEAD_US 10U

/* Stream the banks of an open TX session from slot 0 (bank 0, pre-filled; fn decides the rest), its first sample
 * at target_cycle (> ESP_SDR_TX_STREAM_LEAD_US ahead, else -ETIME), until fn returns ESP_SDR_TX_SLOT_STOP; stats
 * (may be NULL) counts as it goes. 0, -EINVAL (counts, fn), -ETIME, -ETIMEDOUT (a bank did not finish). */
int esp_sdr_tx_fire_stream(const size_t counts[3], uint32_t target_cycle, esp_sdr_tx_slot_fn_t fn, void *user,
			   struct esp_sdr_tx_stream_stats *stats);

#ifdef __cplusplus
}
#endif

#endif /* ESP_SDR_ESP_SDR_TX_H_ */
