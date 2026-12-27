/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The 5G phone's radio side. One user at a time: the radio task on core 1; core 0 helps (phy_worker.c). */
#ifndef NR_RADIO_H_
#define NR_RADIO_H_
#include <stdbool.h>
#include <stdint.h>

#include <esp_sdr/esp_sdr_rx.h>

#include "nr_dl.h"
#include "nr_ul.h"

/* One slot (15 kHz), read while it arrives: its control channel for rnti, and the block. s: start (at least 80), pci, slot,
 * lo_khz, cfo_hz, dc, shift, tone0, block0, first_pilot and times; soft: cleared before a block's first copy; NULL: the block is known, a
 * repeat of its order is enough (1). r->held, look and user are read (look: nr_look(), user: its struct nr_look; the first symbol comes at
 * 40 MS/s then), all else of r is written. at_cycle: when
 * the capture starts. The LDPC rounds, 0: no such block (r->found: its DCI was there), or -errno of the capture. The work lies in
 * TX bank 2: a staged frame does not outlive a slot.
 * ack: NULL, or the answer to a Msg4 with everything but slot and r filled in: with a right block it lies in the DAC banks on return
 * (NR_FRAME_WORDS), for the slot r->d.k1 later; whether to send it is the caller's to decide. */
extern int8_t nr_radio_soft[NR_SOFT];	/* soft bits for one block at a time */
extern struct nr_answer nr_radio_answer;	/* room for the answer to it */
typedef int (*nr_radio_capture_fn)(enum esp_sdr_rate, enum esp_sdr_rate, const uint32_t *, unsigned int, uint32_t, uint64_t, uint32_t, esp_sdr_rx_ring_fn_t, void *,
				struct esp_sdr_rx_ring *);
extern nr_radio_capture_fn nr_radio_capture;	/* esp_sdr_rx_capture_ring_at(), or a test's */
int nr_radio_slot(struct nr_dl_slot *s, uint16_t rnti, enum nr_kind kind, uint64_t at_cycle, int8_t *soft, struct nr_answer *ack, struct nr_run *r,
	       uint8_t *out);

/* nr_run_offset() of the last slot, before anything else uses the banks. */
float nr_radio_offset(struct nr_run *r);

/* Msg3 for the grant in a response: into the DAC banks. lo_khz: where the radio will be tuned, up_khz: the uplink carrier's lower
 * edge, hz: to add. 0 or -errno. */
/* nr_radio_answer as it stands (a scheduling request), built like Msg3. */
void nr_radio_request(void);
int nr_radio_msg3(const struct nr_pusch *p, const uint8_t *block, int32_t lo_khz, int32_t up_khz, float hz, size_t counts[3]);

/* Everything above once on whatever is in the banks, nothing received or sent: the code is in the cache then. Before a preamble. */
void nr_radio_warm(const struct nr_sib1 *sib);
#endif
