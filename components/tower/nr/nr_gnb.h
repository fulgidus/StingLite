/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The ESP32-S3 as a small 5G cell (gNB): band n1, 15 kHz, one SSB. NR has no always-on signal: every slot is built from its tones when it
 * is due and fired once; between them the cell is silent or listens. Plain C but for nr_gnb.c. */
#ifndef NR_GNB_H_
#define NR_GNB_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "lte_phy_internal.h"	/* cplxf, struct lte_ul_symbol */
#include "nr_dl.h"
#include "nr_sib1.h"
#include "nr_ul.h"

#define NR_GNB_DL_MHZ 2140
#define NR_GNB_UL_MHZ 1950
#define NR_GNB_PCI 1
enum { nr_gnb_sib1_slot = 7, nr_gnb_prach_slot = 1, nr_gnb_sib1_max = 128 };	/* SIB1: even frames; PRACH: every frame */
enum { nr_gnb_window = 10, nr_gnb_k2 = 4, nr_gnb_k2_rows = 5, nr_gnb_coreset0 = 6 };	/* the response's window: more than 10 ms is not allowed, and a modem stops there; SIB1's uplink rows: K2 4 to 8, whole slots; CORESET 0: 48 blocks x 1 symbol */

struct nr_gnb {
	int pci, prbs;		/* 52, 106 (20 MHz) or 160 (30 MHz) */
	int up0;		/* where the uplink bandwidth part starts: 52 blocks in the carrier's middle; all blocks of the uplink count in it */
	int own0;		/* the carrier's block a connected phone's control region and blocks start at */
	int kssb, point_a;	/* the SSB's lowest tone and block in the carrier */
	int block0;		/* where CORESET 0 starts in the carrier */
	uint8_t sib1[nr_gnb_sib1_max];
	int sib1_bytes;
	struct nr_sib1 sib;	/* sib1 read back: what the phones know */
};
/* plmn: as a number of digits, "00101" or "999070". 0, or -1: another width, or no test network (MCC 001, 999). */
int nr_gnb_init(struct nr_gnb *g, int pci, int prbs, const char *plmn);

/* One slot on its way out. The control channel's and the SSB's tones lie in mem (16-byte aligned, 8 bytes a tone), a data block as coded
 * bits at its end: its tones are made on the way, on both cores. */
enum { nr_gnb_up_prbs = 52, nr_gnb_ssb_tones = 848, nr_gnb_tones = nr_gnb_ssb_tones + 24 * NR_CORESET0_PRB * 3 / 8 };	/* the most tones, then a block's 3 symbols of bits */
struct nr_gnb_slot {
	const struct nr_gnb *g;
	int slot, used;
	bool staged;		/* once: the tones have their turn, the same slot can go out again */
	cplxf *mem;		/* nr_gnb_tones */
	struct lte_ul_symbol s[14];	/* first_subcarrier: from the carrier's centre, the LO */
	struct nr_pusch data;	/* symbols 0: none */
	uint8_t *bits;
	int first;		/* the block's lowest tone in the carrier */
	uint8_t dci[42 + 24];	/* 42: a block field over 160 blocks; then the CRC */
	int dci_bits;
	bool own;		/* on the connected phone's control region 1 (48 blocks from own0 on, not interleaved), blocks count over the carrier; else CORESET 0 */
	uint16_t rnti;
};
void nr_gnb_begin(struct nr_gnb_slot *t, const struct nr_gnb *g, int slot, cplxf *mem);
void nr_gnb_ssb(struct nr_gnb_slot *t, int sfn);	/* slot 0 */
/* A block on symbols 2 to 5 with its DCI (1_0 on all 8 CCEs; NR_PG: rnti 0xfffe), its answer k1 slots later. bytes: padded. 0, or -1: does not fit. */
int nr_gnb_block(struct nr_gnb_slot *t, enum nr_kind kind, uint16_t rnti, bool ndi, int k1, const uint8_t *pdu, int bytes);
/* The same block again in another slot, its answer k1 slots later: mem's end must be untouched. */
void nr_gnb_again(struct nr_gnb_slot *t, int slot, int k1);
/* An uplink order (DCI 0_0) alone: nr_gnb_orders on this row of SIB1's list. */
void nr_gnb_order(struct nr_gnb_slot *t, uint16_t rnti, bool ndi, int row);
/* Into the DAC banks (nothing is sent): hz: the offset to add; counts: up to the last symbol in use. 0 or -errno. */
int nr_gnb_stage(struct nr_gnb_slot *t, float hz, size_t counts[3]);

/* The uplink. A capture of a slot: 16 MS/s words of the radio at the carrier's centre, whose word `start` (may lie between two) is the
 * slot's first; hz: the offset to take away. */
struct nr_gnb_heard {
	const uint32_t *words;
	int count, slot;
	float start, hz;
};
/* What the calls work in, 16-byte aligned: on the chip the two banks that hold nothing while the cell listens. */
struct nr_gnb_work {
	int16_t tones[14][2 * NR_TONES], room[2][NR_ROOM];
	uint8_t mem[NR_DL_MEM] __attribute__((aligned(16)));
	int8_t soft[NR_SOFT];
};
/* The blocks the cell orders: Msg3 (88 bits), and all others (116 bytes). */
struct nr_gnb_ordered { int prb, prbs, mcs; };
static const struct nr_gnb_ordered nr_gnb_msg3 = {20, 3, 0}, nr_gnb_orders = {20, 12, 4};
/* A whole slot. out: the block and 2 bytes. The bits of the block, 0: not read. pilots: how alike neighbouring pilots are (0 to 1): SNR / (1 + SNR), noise alone about 0.12; under 0.25 nothing is decoded. */
int nr_gnb_pusch(const struct nr_gnb *g, const struct nr_gnb_heard *h, uint16_t rnti, const struct nr_gnb_ordered *b, struct nr_gnb_work *w, uint8_t *out, float *pilots);
/* The answer to a block on PUCCH resource r: 1 yes, 0 no, -1 nothing heard; metric: the share of the power that is the answer (0 to 1). */
int nr_gnb_pucch(const struct nr_gnb *g, const struct nr_gnb_heard *h, int r, struct nr_gnb_work *w, float *metric);
/* The connected phones' own PUCCH: symbols 10 to 13 of block 0, shift 0 for the answer of the one that is served, nr_gnb_shift[] for each one's
 * scheduling request (or both at once: the answer there). Each: 1 yes, 0 no or a plain request, -1 nothing heard. metric: the answer's, the requests'. */
enum { nr_gnb_phones = 3 };	/* connections at once */
extern const uint8_t nr_gnb_shift[nr_gnb_phones];
struct nr_gnb_own { int answer, request[nr_gnb_phones]; float metric[1 + nr_gnb_phones]; };
struct nr_gnb_own nr_gnb_own_pucch(const struct nr_gnb *g, const struct nr_gnb_heard *h, struct nr_gnb_work *w);
/* The preamble detector's settings (LTE's, enb_prach.h). hz: as above; late_us: where a preamble without timing advance starts in its slot. */
struct enb_prach_cfg;
struct enb_prach;
/* enb_prach_front() with the S3's vector unit; words: from the slot's first, are changed. 0 or -1. */
int nr_gnb_prach_front(struct enb_prach *p, uint32_t *words, int n, float start);
void nr_gnb_prach(const struct nr_gnb *g, double hz, double late_us, struct enb_prach_cfg *c);
/* A preamble more than 20 us late: no phone of this cell is 3 km away, so it is the image of one far off in frequency; put right if one fits. */
struct enb_prach_det;
void nr_gnb_near(const struct nr_gnb *g, struct enb_prach_det *d);
/* A random access response: preamble rapid, timing advance, Msg3 as above on this row, its number. 8 bytes. */
void nr_gnb_rar(int rapid, int advance, int row, uint16_t tc_rnti, uint8_t out[8]);

/* The cell on the air (nr_gnb.c), after esp_sdr_init(): the loop on the calling core, for `seconds`; cores: nr_gnb_phones of them, each
 * after nr_core_init(); poll: called often when there is time, at most some 10 us (NULL: none). 0 or -errno. */
struct nr_core;
int nr_gnb_run(const struct nr_gnb *g, struct nr_core *cores, int gain, int rx_gain, uint32_t seconds, void (*poll)(void));

#endif
