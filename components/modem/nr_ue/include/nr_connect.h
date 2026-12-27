/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The phone after Msg4: orders (DCI 1_0, 0_0 for its number) on CORESET 0 and answers on the common PUCCH, or on the control region and the
 * PUCCH of the phone's own settings (nr_ue's ded); a scheduling request, without one a random access, when it has something to say and gets no
 * order. One block at a time each way. The layers above: nr_l3's struct nr_ue. */
#ifndef NR_CONNECT_H_
#define NR_CONNECT_H_
#include "nr_access.h"
#include "nr_look.h"
#include "nr_ue.h"

struct nr_connection {
	struct nr_air *air;
	struct nr_ue *ue;	/* nr_ue_init() and nr_ue_cell() are the caller's; its context becomes this connection */
	int gain, msg3_gain;	/* the preamble's step; that of all else */
	/* To read. */
	uint16_t crnti;
	int slot;		/* the last one looked at: the milliseconds nr_ue's calls get */
	struct nr_access access;	/* the last one */
	struct {
		int blocks, repeats, unread;	/* down: new; again; heard but not read */
		int orders, again, late, odd, reports;	/* up: new; the last block again; not ready in time; not one this phone can send, those of them that want a channel report */
		int accesses, asked, requests;	/* tries for a connection; for an order while connected: random accesses, scheduling requests */
		int up_us, answer_us;		/* the longest from an order's or a block's slot to ready */
		int error;			/* the last of nr_ue_dl() */
	} n;
	/* Inside. */
	int advance, up_bytes, ordered, held, vain, begged;	/* without an order since: random accesses, scheduling requests */
	struct nr_own own;
	uint8_t changes;
	uint16_t down_ndi, down_any, up_ndi, up_any;	/* bit p: process p, its new-data bit, and whether it had a block at all */
	uint8_t up_harq;	/* the process of the block in up */
	bool wide;		/* orders come by the look */
	struct nr_look look;
	uint8_t up[256];
};
/* The random access with nr_ue's Msg3, up to `tries`; 0: connected, or the last error (-ETIMEDOUT: no cell answered). */
int nr_connect(struct nr_connection *c, int tries);
/* The next slot and whatever it asks for. 0; -ECONNRESET: the cell let go (after a refusal it may tell more: go on for a while); -ETIMEDOUT: nothing heard for seconds, no order after an
 * access the cell answered, or 10 it did not: nr_ue_lost(), then nr_connect() again. */
int nr_connection_step(struct nr_connection *c);
#endif
