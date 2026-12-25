/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* M4 on air: random access. The tower transmits subframes 0 and 5 only (MIB, SIB2, SIB1, sync: all a UE needs to
 * camp) and uses the gap after subframe 0 to listen on the uplink: TX -> RX turn, a 1 ms capture of subframe 1
 * (the PRACH, prach-ConfigIndex 3) at 16 MS/s, RX -> TX turn, the PRACH front end on the radio core (it is the only
 * reader of the capture bank, which subframe 5 then reuses), and detection on core 0. After a detection, the next
 * frame's subframe 0 carries the RAR's DCI and its subframe 6 (the Msg3 the RAR grants, PRBs 4..6) is captured the
 * same way and decoded (enb_pusch.h: front end on the radio core, decode on core 0, in the PRACH buffers). Every
 * subframe 0 carries a PHICH ACK for that Msg3. When it decodes, its Msg4 (contention resolution + RRCConnectionSetup,
 * enb_msg4.h) goes out in subframe 5 of every frame until the UE's contention resolution timer expires: the DCI is
 * stored there, the PDSCH (the 6 centre PRBs) a live overlay synthesized on core 0 (enb_stream_sf5_live).
 * enb_stream.c does the rest. */
#ifndef ENB_M4_H_
#define ENB_M4_H_

#include <stdint.h>

#include "enb_frame.h"

/* Msg2 from storage: the cell offers 4 preambles (SIB2, set in *cell) and the stored subframe 0 carries a RAR
 * answering all 4 (RA-RNTI 2, DCI at CCE 8, PDSCH PRBs 28..31: enb_rar.h; one TC-RNTI), inside the response window
 * of a subframe-1 preamble; its DCI goes out only in the frame after a detection (enb_stream_sf0_more). Also the
 * PHICH (subframe 0) and the Msg4 DCI (subframe 5). Before enb_stream_build. 0 or -1. */
int enb_m4_setup(struct enb_cell *cell);

/* A test subscriber the tower authenticates (loaded over the console into RAM, never compiled in or logged), at most
 * two. The first card's PLMN becomes the tower's. Before enb_m4_setup. 0, -EACCES: not a card of a test or private
 * PLMN (tower_plmn), -ENOSPC: a third card, or one of another PLMN than the first. */
struct tower_sub;
int enb_m4_set_sub(const struct tower_sub *sub);

/* Set up (PRACH detector, fast-lock profiles of both carriers, detection task) and register the gap function with
 * enb_stream. After esp_sdr_init() and the crystal correction, before enb_stream_run(dl_mhz, ...). 0 or -1. */
int enb_m4_init(uint32_t dl_mhz, uint32_t ul_mhz, int rx_gain);

#endif /* ENB_M4_H_ */
