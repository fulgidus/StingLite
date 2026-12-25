/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The 10 MHz backend (the cell's PCI, 16 MS/s receive, 50 PRB): radio types, helpers and the functions the lte_ue
 * loops call. Included at the end of lte_ue_priv.h. */
#ifndef PHY10_PRIV_H
#define PHY10_PRIV_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include <esp_sdr/dl_decode.h>
#include <esp_sdr/esp_sdr.h>
#include <esp_sdr/esp_sdr_rx.h>
#include <esp_sdr/esp_sdr_tx.h>
#include <esp_sdr/msg3_real.h>

#include "lte_ue_priv.h"
#include "prach_timing.h"

/* LTE timing uses a 15.36 MS/s grid and the S3's 240 MHz cycle counter. */
#define LTE_DL_CYCLES_PER_SAMPLE (240.0 / 15.36)

/* The preamble sent unless the cell's group A is smaller (then its last). LTE_LAB_RAPID: a lab build's choice
 * (apps/lte_sockets/CMakeLists.txt). */
#ifdef LTE_LAB_RAPID
#define LTE_PRACH_RAPID_DEFAULT LTE_LAB_RAPID
#else
#define LTE_PRACH_RAPID_DEFAULT 10U
#endif

/* phy10_prach.c: the preamble in the "prach" flash partition, NULL without the partition (maps it on the first
 * call); and making it the one for root, zone and RAPID: 0 when it already is, else -EAGAIN once written (the try
 * ends) or an errno. */
const struct lte_prach_fixture *lte_prach_preamble(struct lte_ue *ue);
int phy10_prach_prepare(struct lte_ue *ue, unsigned root, unsigned zcz, unsigned rapid);


struct rar_capture {
	struct esp_sdr_rx_burst burst;
	uint64_t cycle;
	int subframe;
	int start;
};

/* Fixed RACH settings: RAR capture lead, PRACH timing offset (also the PUSCH's), the PUSCH's extra offset, the
 * HARQ retransmission Msg3 goes on, the aimed Msg4 pair after the PHICH, the radio setup lead before Msg3. */
enum {
	rach_capture_lead_us = 80,
	rach_prach_offset_us = 6,
	rach_msg3_offset_us = -3,
	rach_msg3_retry = 2,
	rach_msg4_after_phich = 8,
	rach_msg3_tx_lead_us = 2000,
};

/* One RACH try's settings: the CFOs (auto, from the DL sync), the preamble, and what SIB1/SIB2 gave. */
struct rach_options {
	long prach_cfo_hz;
	long msg3_cfo_hz;
	long rapid;
	long prach_rb;
	struct esp_sdr_sib2_rach common;
	uint64_t frame_start;
	unsigned sfn, prach_subframe;
	uint8_t ccch[ESP_SDR_MSG3_CCCH_BYTES];
};

enum { feedback_capture_words = 4900, feedback_lead_us = 80, msg4_capture_lead_us = 20 };

struct ul_grant_capture {
	uint32_t *words;
	unsigned count;
	unsigned delta;
	int start;
};

enum {
	ul_grant_lead_us = 160,
	ul_grant_words = 6400,
	/* Timed RX starts after the gain refresh; the shorter lead still covers three control symbols. */
	ul_grant_short_lead_us = 56,
	ul_grant_short_words = 4650,
	ul_captures_per_bank = 2,
	ul_saved_captures = 2 * ul_captures_per_bank,
	/* The retransmission's ACK is at +4; first grants come 4-6 subframes after it. */
	post_ack_first_grant = 8,
	post_ack_last_grant = 10,
};

struct ul_grant_decode {
	struct esp_sdr_ul_grant grant;
	unsigned subframe;
	int start, status;
};

enum setup_uci { setup_uci_none, setup_uci_cqi, setup_uci_ri };

static inline int32_t rach_uplink_offset_cycles(uint32_t ta)
{
	/* PUSCH and PUCCH share the calibrated transmit timing. */
	return (rach_prach_offset_us + rach_msg3_offset_us) * cycles_per_us - (int32_t)ta * 125;
}

static inline struct esp_sdr_pucch1a_config rach_pucch(const struct esp_sdr_sib2_rach *common,
					     unsigned resource, unsigned subframe)
{
	return (struct esp_sdr_pucch1a_config){
		.pci = (uint16_t)esp_sdr_dl_get_pci(), .resource = resource, .bandwidth_prbs = 50,
		.cqi_prbs = common->pucch_cqi_prbs, .delta_shift = common->pucch_delta_shift,
		.cyclic_shifts = common->pucch_cs, .subframe = subframe,
	};
}

/* PHICH resource of a PUSCH at rb with DCI 0 field n_dmrs (36.213 9.1.2): group (rb + n_DMRS) mod 7, sequence
 * (rb / 7 + n_DMRS) mod 8. esp_sdr_phich_ack() assumes n_DMRS 0, so pass RB 7 * sequence + group; -1 when that
 * is >= 50 (the decoder refuses it). */
static inline int setup_phich_rb(unsigned rb, unsigned n_dmrs)
{
	unsigned group = (rb + n_dmrs) % 7U, sequence = (rb / 7U + n_dmrs) % 8U;
	unsigned equivalent = 7U * sequence + group;
	return equivalent < setup_bandwidth_prbs ? (int)equivalent : -1;
}

/* The capture start of a control capture for the subframe starting at expected. */
static inline uint64_t rach_ul_capture_at(uint64_t expected, bool short_capture)
{
	unsigned lead = short_capture ? ul_grant_short_lead_us : ul_grant_lead_us;
	return expected - lead * cycles_per_us;
}

/* phy10.c: receive */

/* The FFT start (decoder samples) of a capture taken at observed for a subframe starting at expected. */
int rach_fft_start(uint64_t expected, uint64_t observed);
int rach_tune(struct lte_ue *ue, const char *phase, uint32_t mhz);
/* Sleep until 3.5 ms before a capture more than 5 ms away (esp_sdr_rx_capture_at refuses one 6 ms ahead). */
void rach_sleep_to(uint64_t at);
/* A Msg4 candidate capture delta subframes after the RAR capture: 0, -ETIME or errno. */
int rach_receive_msg4(const struct rar_capture *rar, unsigned delta, size_t words,
		      struct rar_capture *candidate);
/* The UL control region of subframe msg4 + delta (short: 3 symbols, shorter lead): false when late. */
bool rach_capture_ul_at(uint64_t msg4_cycle, unsigned delta, bool short_capture,
			struct ul_grant_capture *capture);
/* The DCI 0 for the temporary C-RNTI in a control capture (exact_only: no soft search). */
bool rach_read_ul_grant_until(struct lte_ue *ue, const struct esp_sdr_rar *rar, unsigned msg4_subframe,
			      const struct ul_grant_capture *capture, struct ul_grant_decode *result,
			      bool exact_only);
/* The PHICH of the PUSCH at rb 4 subframes before the capture: 1 NACK, 2 ACK, 3 unreadable. */
SDR_NOINLINE unsigned rach_read_nar_phich(struct lte_ue *ue, const struct rach_setup_uplink *setup,
					  const struct ul_grant_capture *capture, unsigned rb,
					  unsigned dmrs, struct ul_grant_decode *decoded);

/* phy10_ul.c: send */

int rach_fire_msg3(uint32_t target);
/* Fire a staged PUCCH frame (counts) at target and return to the downlink: 0, -ETIME or errno. */
int rach_fire_pucch(const struct rach_options *options, const size_t counts[3], uint32_t target);
/* Stage and fire a PUCCH format 1 (SR) or 1a (ack) at target. */
int rach_send_pucch(const struct rach_options *options,
		    const struct esp_sdr_pucch1a_config *cfg, bool ack, uint32_t target);
/* Periodic CSI on the PUSCH subframe msg4 + delta + 4. */
enum setup_uci setup_uci_at(const struct rach_setup_uplink *setup, unsigned delta);

/* phy10_rach.c: random access */

/* Tune to the DL, read MIB/SIB1/SIB2 and check the cell's RACH fits; fills options. 0 or errno. */
int rach_apply_system_info(struct lte_ue *ue, struct rach_options *options);
/* Sync (or the knock's fast sync), set the CFOs, pick the next PRACH occasion. 0, -ENOMSG or errno. */
int rach_find_occasion(struct lte_ue *ue, struct rach_options *options, uint64_t *prach_cycle);
/* Stage and fire the preamble at target (cycles), back to the DL. 0 or errno. */
int rach_send_preamble(struct lte_ue *ue, const struct rach_options *options,
		       const struct lte_prach_fixture *preamble, uint32_t target);
/* Capture RAR subframe `subframe` into *capture. 0 or errno. */
int rach_capture_response(struct lte_ue *ue, const struct rach_options *options, uint64_t prach_cycle,
			  unsigned subframe, bool shorten, struct rar_capture *capture);
/* On a raster the link lives long enough for the crystal to drift: follow the downlink's CFO on a locked capture of
 * subframe sf, the uplink's with it. */
void rach_track_cfo(struct lte_ue *ue, const struct esp_sdr_rx_burst *burst, int start, unsigned sf);
/* Encode the Msg3 for the RAR grant at slot and rv into the staging buffers. 0 or errno. */
int rach_encode_request(const struct esp_sdr_rar *rar, const struct rach_options *options,
			uint32_t rb, uint32_t length, uint32_t mcs, uint32_t slot, uint32_t rv);

#endif
