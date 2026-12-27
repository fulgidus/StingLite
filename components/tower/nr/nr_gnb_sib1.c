/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The cell's numbers and its SIB1 (38.331, unaligned PER). The numbers stand once, in the message: struct nr_sib1 is read back from it. */
#include <string.h>

#include "nr_gnb.h"

static uint8_t *out;
static int at;

/* The next n bits. */
static void w(uint64_t v, int n)
{
	for (; n--; at++) out[at / 8] |= (uint8_t)((v >> n & 1) << (7 - at % 8));
}

static void carrier(int prbs)
{
	w(0, 3), w(0, 1);			/* one carrier */
	w(0, 12), w(0, 3), w((unsigned)prbs - 1, 9);	/* from point A on, 15 kHz */
}

static void bwp(int prb, int prbs)
{
	const int from = prbs - 1 <= 137 ? 275 * (prbs - 1) + prb : 275 * (276 - prbs) + 274 - prb;	/* 38.214 5.1.2.2.2 */
	w(0, 1), w((unsigned)from, 16), w(0, 3);
}

static void time_row(int k2, int symbol, int symbols)	/* type A; k2 < 0: K0, 0 */
{
	const int l = symbols - 1;
	w(k2 >= 0, 1);
	if (k2 >= 0) w((unsigned)k2, 6);
	w(0, 1), w((unsigned)(l <= 7 ? 14 * l + symbol : 14 * (14 - l) + 13 - symbol), 7);
}

int nr_gnb_init(struct nr_gnb *g, int pci, int prbs, const char *plmn)
{
	const size_t digits = strlen(plmn);
	if ((prbs != 52 && prbs != 106 && prbs != 160) || (digits != 5 && digits != 6) || strspn(plmn, "0123456789") != digits ||
	    (strncmp(plmn, "001", 3) && strncmp(plmn, "999", 3))) return -1;
	memset(g, 0, sizeof(*g));
	const int low = 6 * prbs - 10 - 120;	/* the SSB's centre lies 10 tones below the carrier's */
	g->pci = pci, g->prbs = prbs, g->kssb = low % 12, g->point_a = low / 12;
	g->block0 = g->point_a - 12;		/* 38.213 table 13-1, row 6 */
	/* 106 and 160 blocks are wider than the capture and the waveform (15.36 MHz): all that is sent and heard keeps the places of the 52. */
	g->up0 = (prbs - nr_gnb_up_prbs) / 2, g->own0 = prbs > 52 ? g->block0 / 6 * 6 : 0;

	out = g->sib1, at = 0;
	w(1, 2), w(0x490, 11);			/* SIB1: cell selection, serving cell, timers */
	w(0, 4), w(70 - 48, 6);			/* q-RxLevMin: -96 dBm: a modem on the cable reads about -81, a stranger about -140 */
	w(0, 2), w(0, 4), w(2, 3), w(0, 4), w(1, 1);	/* one network, with a tracking area */
	for (size_t i = 0; i < digits; i++) {
		if (i == 3) w(digits - 5, 1);
		w((unsigned)(plmn[i] - '0'), 4);
	}
	w(1, 24), w(1, 36), w(0, 1);		/* tracking area 1, cell 1, reserved: only cards of our network with access class 11 or 15 may come */

	w(8, 5);				/* serving cell: with an uplink */
	w(0, 1), w(0, 3), w(2, 2), w(0, 10);	/* band 1 */
	w((unsigned)g->point_a, 12);
	carrier(prbs);
	w(3, 3), bwp(0, prbs);			/* control, data */
	w(1, 1), w(0, 1), w(0xbb, 8);
	w(nr_gnb_coreset0, 4), w(6, 4);
	w(0, 2), w(0x37, 6), w(1, 6), w(0, 4), w(0, 4), w(0x2000, 14);	/* search space 1: CORESET 0, every slot, symbol 0 */
	w(0, 6), w(2, 3), w(1, 3), w(0, 3);	/* 2 looks at 4 CCEs, 1 at 8 */
	w(0, 1), w(0x10, 5), w(0, 1);		/* DCI 0_0 and 1_0 */
	w(0, 6), w(1, 6), w(1, 6);		/* SIB1: space 0; paging, random access: 1 */
	w(1, 1), w(0, 1), w(1, 1), w(1, 4);
	time_row(-1, 2, 12), time_row(-1, 2, 4);
	w(0, 1), w(0, 2);			/* modification period */
	w(0, 2), w(2, 2), w(0, 3), w(2, 2);	/* paging: 128 frames, one occasion each */

	w(0, 1), w(0xe, 4), w(0, 3), w(2, 2), w(0, 10);	/* uplink: band 1 */
	w((unsigned)(1000 * NR_GNB_UL_MHZ - 90 * prbs) / 5, 22);
	carrier(prbs);
	w(10 + 30, 6);				/* 10 dBm at most: enough on the cable */
	w(7, 4), bwp(g->up0, nr_gnb_up_prbs);			/* random access, data, control */
	w(1, 1), w(0, 1), w(0x60, 7);
	w(0, 1), w(16, 8), w(0, 2), w(4, 9), w(12, 4);	/* PRACH: slot 1 of every frame, blocks 4 to 9, zone 12 */
	w(202 - 100, 8), w(6, 4), w(1, 2), w(4, 3);	/* -100 dBm, 10 tries, 2 dB steps, window 10 slots */
	w(3, 6), w(3, 3), w(0, 4), w(7, 3);	/* 4 preambles; contention: 64 ms */
	w(0, 1), w(128, 10), w(0, 2);		/* root 128 */
	w(1, 1), w(0, 1), w(7, 4), w(nr_gnb_k2_rows - 1, 4);
	for (int i = 0; i < nr_gnb_k2_rows; i++) time_row(nr_gnb_k2 + i, 0, 14);
	w(5, 3), w(202 - 76, 8);		/* Msg3: 8 dB over the preamble; -76 dBm a block */
	w(1, 1), w(0, 1), w(5, 3), w(12, 4), w(0, 2), w(202 - 100, 8);	/* PUCCH set 12, no hopping of sequences */
	w(7, 3);				/* the timing holds for ever */
	w(0, 1), w(0x80, 8), w(2, 3), w(60 - 10, 7);	/* SSB 0 alone, every 20 ms, -10 dBm: 10 dB under full power, which counted as 0 */
	w(0, 1), w(5, 3), w(5, 3), w(5, 3), w(6, 3), w(3, 3), w(0, 3), w(5, 3);	/* T300 T301 T310 N310 T311 N311 T319 */
	g->sib1_bytes = (at + 7) / 8;
	return nr_sib1_parse(g->sib1, (size_t)g->sib1_bytes, &g->sib);
}
