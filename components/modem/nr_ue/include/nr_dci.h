/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Orders of the phone's own search space: DCI 1_1 and 0_1 (38.212 7.3.1.2.2, 7.3.1.1.2). Their fields depend on the phone's own settings.
 * Plain C, no radio. One serving cell, one code word, one layer up. */
#ifndef NR_DCI_H_
#define NR_DCI_H_
#include "nr_rrc.h"

struct nr_order {
	bool uplink, ndi;
	int prb, prbs, row, mcs, rv, harq, dai, tpc;	/* blocks in the bandwidth part; row: of the time list that holds */
	int pucch, k1;		/* down: resource indicator, slots to the answer */
	int ports, seed;	/* antenna ports: the row of 7.3.1.2.2's or 7.3.1.1.2's table; which scrambling identity the pilots have */
	int srs, csi;		/* requests */
	bool data;		/* up: a block is wanted (else only reports) */
};
/* The bits of a format, or -1: settings this phone does not know. */
int nr_dci_bits(const struct nr_ded *d, const struct nr_sib1 *s, bool uplink);
/* bits: one a byte, nr_dci_bits() of them, of the format the first one names. 0, or -1: not an order for this phone. */
int nr_dci_read(const struct nr_ded *d, const struct nr_sib1 *s, const uint8_t *bits, struct nr_order *o);
/* The first CCEs of the candidates of `cces` CCEs in the phone's own space in this slot of the frame (38.213 10.1), without repeats: how many. all: the
 * control region's CCEs. */
int nr_dci_places(const struct nr_space *w, uint16_t rnti, int slot, int cces, int all, int out[8]);
#endif
