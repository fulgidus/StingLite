/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The tower downlink as a gapless 1 ms stream, every subframe back to back, on top of
 * esp_sdr_tx_fire_stream() (esp_sdr_tx.h). The radio core (1) runs the stream and a slot
 * function; core 0 runs a stager task that expands each subframe's stored 4-bit I/Q into the bank that just finished.
 *
 * Bank layout of a streamed subframe (every subframe the same; three seams per subframe, each skipping 14 samples at
 * the start of a cyclic prefix):
 *   skip [0, 14)          symbol 0's CP   (the seam from the previous subframe's bank 2)
 *   bank 0 [14, 14292)    14278 samples
 *   skip [14292, 14306)   symbol 5's CP
 *   bank 1 [14306, 28584) 14278 samples
 *   skip [28584, 28598)   symbol 10's CP
 *   bank 2 [28598, 40000) 11402 samples
 * (14278 + 14278 + 11402) * 6 + 3 * 84 = 240000 cycles: exactly 1 ms per subframe. */
#ifndef ENB_STREAM_H_
#define ENB_STREAM_H_

#include <stdbool.h>
#include <stdint.h>

#include "enb_frame.h"

#define ENB_ST_BANK0 14278
#define ENB_ST_BANK1 14278
#define ENB_ST_BANK2 11402
_Static_assert(ENB_ST_BANK0 + ENB_ST_BANK1 + ENB_ST_BANK2 + 3 * 14 == ENB_SF_OUT, "stream banks + seams = 1 ms");
#define ENB_ST_SYM_WORDS 2852   /* an OFDM symbol (CP 72 + 1024 at 15.36 MS/s) at 40 MS/s, rounded down to 4 */

/* Build the content (before esp_sdr_init()): subframes 0 and 5, and a CRS-only subframe n for each bit n of crs_mask
 * (built in the order 4, 9, 1, 6, 2, 7, 3, 8 while at least heap_reserve bytes stay free). 0 or -1. Prints what it
 * built and the heap. */
int enb_stream_build(const struct enb_cell *cell, unsigned crs_mask, unsigned heap_reserve);

/* Stream on carrier mhz at gain step 0..17 for `seconds` (0: until a fault), stats every 5 s from a core 0
 * reporter. Requires esp_sdr_init(); run on the radio core (1). Returns the stream's result. */
int enb_stream_run(unsigned mhz, int gain, uint32_t seconds);

void enb_stream_free(void);

/* More channels for the stored subframes 0 and 5 (as enb_beacon .more; NULL: none), before enb_stream_build:
 * subframe 0 always with more0, subframe 5 with more5 (with an overlay more5 only counts in the cell's gain: see
 * enb_stream_ctrl). enb_stream_sf0_more names the frame (stream frames, subframe / 10) whose subframe 1..6 gap is
 * a Msg3 capture's: its subframe 5 carries no overlay. */
typedef int (*enb_more_fn)(const void *ctx, int l, float *grid);
void enb_stream_set_more(enb_more_fn more0, enb_more_fn more5, const void *ctx);
void enb_stream_sf0_more(uint32_t frame);

/* Subframe 5 with a centre-band overlay (enb_live_init(l0, nsym, mask)): before enb_stream_build, which stores
 * subframe 5 dense over its span. Then (beacon/CRS modes, after esp_sdr_init) enb_stream_sf5_live allocates it
 * (~2.4 KB a symbol of mask; NULL when out of memory) for the caller's enb_live_set, and the stager mixes it into
 * subframe 5 of every frame below enb_stream_sf5_live_until's (stream frames), with the control region of that NDI. */
struct enb_pbch_live;
void enb_stream_set_sf5_live(int l0, int nsym, unsigned mask);
struct enb_pbch_live *enb_stream_sf5_live(void);
void enb_stream_sf5_live_until(uint32_t frame, int ndi);
/* The last of these frames is staged, so the overlay may be written again. */
bool enb_stream_sf5_free(void);

/* The control region built at run time (enb_ctrl.c; with an overlay, after enb_stream_build), a buffer for each kind,
 * built only when g is another one than its last (so not while that one is still to go on air):
 *  - sf 5, one for each NDI (8.6 KB): SIB1's DCI and g, a block's (any RNTI, HARQ process), on air with the overlay, in
 *    every bank of a subframe 5 or in none; the frames without a block carry no DCI for the UE.
 *  - sf 2: g alone, a DCI 0 (cfi 1 or 2, an MBSFN subframe's), silent after it; off the TX mask, transmitted only in
 *    the frame named by enb_stream_sf2_frame (stream frames; the default, -1, is never). The UE's PUSCH answers four
 *    subframes later, in subframe 6 of the same frame.
 * work: ENB_CTRL_WORK bytes, 16-byte aligned, internal RAM; in a task above the PBCH builder (a grant waits for these
 * 2.4 to 3.3 ms; a PBCH not built in time is left out) and below the stager. 0 or -1. */
struct enb_dl1a_grant;
/* End enb_stream_run after the burst that is on air. */
void enb_stream_stop(void);
int enb_stream_ctrl(int sf, const struct enb_dl1a_grant *g, void *work);
void enb_stream_sf2_frame(uint32_t frame);

/* Gap function: called on the radio core after each burst, with the TX session open on the downlink, when subframe
 * sf (absolute, since the stream began) is the first one off the TX mask; next is the next transmitted one and t_sf
 * the CPU cycle (sdr_cycles64) of sf's first sample. It may turn the radio (it must leave the TX session open on
 * the downlink) and returns 1 if it overwrote bank 0 (the RX capture bank, the only one it may use), which is then
 * restaged from scratch. */
typedef unsigned (*enb_stream_gap_fn)(void *user, uint32_t sf, uint32_t next, uint64_t t_sf);

/* Transmit only the subframes of tx_mask (bit n = subframe n of every frame; default all) and call fn (may be
 * NULL) in each gap; subframes enb_stream_build did not store leave the mask. With cut, every subframe is a burst
 * of its own that ends cut words early (its last OFDM symbol, ENB_ST_SYM_WORDS, makes the turn to the uplink start
 * 71 us sooner), and neighbours restart back to back. After enb_stream_build, before enb_stream_run. */
void enb_stream_set_tx(unsigned tx_mask, enb_stream_gap_fn fn, void *user, unsigned cut);

/* From the gap function, once its turns are done: the stager may stage the next burst's banks 1 and 2 (its bank 0,
 * the RX capture bank, stays the gap function's until it returns; it returns bit 0 if it wrote there). */
void enb_stream_gap_release(void);

#endif /* ENB_STREAM_H_ */
