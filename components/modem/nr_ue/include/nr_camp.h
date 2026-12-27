/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* What follows from a 5G cell's broadcast: where to listen, when and where to send the preamble. Plain C, no radio. 15 kHz only. */
#ifndef NR_CAMP_H_
#define NR_CAMP_H_
#include <stdbool.h>
#include <stdint.h>

#include "nr_dl.h"
#include "nr_rrc.h"
#include "nr_sib1.h"
#include "nr_ul.h"

struct nr_camp {
	/* From the SSB, by the caller: its centre, its MIB. */
	int32_t ssb_khz;
	int pci, ssb, kssb, coreset0, ss0, first_pilot;	/* ssb: the block's index */
	/* nr_camp_ssb(): the listening set-up (LO near the middle of CORESET 0) and SIB1's place: this slot of 20 (from
	 * an even frame on), the second look one slot later. */
	struct nr_dl_slot rx;
	int sib1_slot;
	/* nr_camp_sib1() */
	struct nr_sib1 sib;
	int32_t up_khz;		/* the uplink bandwidth part's lower edge */
	int up_lo_mhz;		/* one LO for everything sent: near the middle of the first bandwidth part */
};
/* 0, or -1: a CORESET 0 this receiver does not read (only 48 blocks x 1 symbol), or no SIB1 here. */
int nr_camp_ssb(struct nr_camp *c);
/* 0, or -1: not a SIB1, or a cell this phone cannot use. */
int nr_camp_sib1(struct nr_camp *c, const uint8_t *data, int bytes);
/* A connected phone's own settings, as far as this phone can use them: a control region of 48 blocks x 1 symbol with a message on all of it (then
 * it does not matter whether it is interleaved), answers of format 1. */
struct nr_own {
	int region;			/* its first group of 6 blocks, -1: CORESET 0 */
	int places, every, offset, tries;	/* of the answers' set, 0: SIB1's; the scheduling request: slots, 0: none */
	struct nr_place place[9];	/* the set, then the scheduling request's */
};
/* 0, or -1: SIB1's settings go on, which the cell will not like. */
int nr_camp_own(const struct nr_ded *d, struct nr_own *o);
/* Where orders come: on 48 blocks from the initial bandwidth part's group of 6 `first` on; -1: on CORESET 0. */
void nr_camp_region(struct nr_camp *c, int first);
/* Is slot of frame sfn one for the preamble (format 0, 38.211 table 6.3.3.2-2)? */
bool nr_camp_prach_here(const struct nr_camp *c, int sfn, int slot);
/* The RNTI of the response to a preamble sent in slot. */
uint16_t nr_camp_ra_rnti(int slot);
/* What to add to prach_gen()'s preamble with the LO at up_lo_mhz. */
float nr_camp_prach_hz(const struct nr_camp *c);
#endif
