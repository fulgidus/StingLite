/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* What the tower's downlink tests share (dl_test.c, m4/host/msg4_test.c, m4/host/ctrl_test.c): the tower's subframes,
 * built as the firmware builds and stores them; the air and the S3 phone's receiver; the phone's real decoder
 * (lte_phy dl_rar.c, unchanged). */
#ifndef RX_HOST_H_
#define RX_HOST_H_

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "sdkconfig.h"
#include "enb_beacon.h"
#include "enb_frame.h"
#include "enb_msg4.h"
#include "enb_pbch_live.h"
#include "enb_stream.h"
#include "esp_sdr/dl_decode.h"
#include "esp_sdr/esp_sdr.h"

extern int fails;
#define CHECK(cond, ...) do { if (!(cond)) { printf("  FAIL: "); printf(__VA_ARGS__); printf("\n"); fails++; } } while (0)

/* ---- tower: one subframe in iq[] (40 MS/s) ---- */
extern const struct enb_cell cell;		/* ENB_PCI, peak 300 */
extern int16_t iq[2 * ENB_SF_OUT];
extern const struct enb_phich *phich;		/* Added to build_sf()'s subframe when set */

/* Subframe sf with its SI message (si), the channels dl (a RAR, a Msg4 or NULL) and phich, 4-bit if q4. Subframes 0 and
 * 5 without their last two symbols, as enb_stream sends them. */
int build_sf(int sf, int si, int q4, const struct enb_dl1a *dl);
/* The stored form: a sample's 4-bit I and Q in a byte, one subframe of the provider at gain mult; its
 * table back to samples of that peak (enb_stream's); and back into iq[]. */
void store(int sf, enb_grid_fn fn, void *ctx, float mult, uint8_t nib[ENB_SF_OUT]);
void store_lut(float peak, int16_t lut[16]);
void unstore(const uint8_t nib[ENB_SF_OUT], float peak);
/* The first len samples of that subframe with the overlay, as they go to the DAC, into iq[]. */
void overlay(const struct enb_pbch_live *lv, const uint8_t *nib, const int16_t lut[16], int len);

/* ---- the air and the phone's capture: 16 MS/s, 10-bit ADC (peak 400), noise, carrier offset ---- */
extern double snr_db, cfo_hz, cfo_err_hz;	/* cfo_hz: applied and told to the decoder, cfo_err_hz: not told */
extern unsigned seed;
extern double rx_w0;				/* The subframe's first sample, in capture words */
#define START_TOLD ((180 * 240 - 2100) * 8 / 125)	/* rach_fft_start on the decoder's 15.36 MS/s grid, for rx_w0 2760 */
#define RX_WORDS ((int)ESP_SDR_SAMPLES_MAX)
extern uint32_t *words;				/* RX_WORDS, rx_init()'s */
int rx_init(void);				/* The decoder for ENB_PCI. 0 or -1 */
void capture(int count);			/* iq -> words */
double rs_kernel(double u);			/* Low pass at 40 MS/s: cutoff 6 MHz, Kaiser 8, +-48 inputs */
double gauss(unsigned *state);			/* Standard deviation 1; the state any number but 0 */

/* ---- the phone's Msg4 (rach_handle_msg4) ---- */
extern uint8_t ccch[ESP_SDR_MSG3_CCCH_BYTES];	/* Its Msg3's CCCH SDU (RRCConnectionRequest) */
struct rx {
	int len, cce, match, setup;
	uint8_t pdu[ESP_SDR_MSG4_CODEBLOCK_BYTES];
	struct esp_sdr_rrc_setup_sr sr;
};
struct rx ue_rx(int sf, uint16_t rnti, const uint8_t id[6], int count);

/* The tower's Msg4 for it in m4: a Setup with rrc in the smallest TBS that holds it, at CCE cce L8 (enb_m4.c fixes the
 * TBS). 0 or -1. */
extern struct enb_dl1a m4;
extern struct enb_rrc_setup rrc;
int msg4_prepare(int sf, uint16_t rnti, const uint8_t id[6], int rb_start, int nprb, int cce, int pcfich);

/* Coherence of the CRS (ports 0, 1) of subframe sf in symbol l of words, subframe start at start (15.36 MS/s): about 1
 * for the right subframe, 0 for another. */
float crs_coherence(int start, int l, int sf);

#endif
