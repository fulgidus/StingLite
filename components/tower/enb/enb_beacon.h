/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The tower's broadcast content, as a grid provider for enb_build_window_cb: PSS (symbol 6), SSS (symbol 5) and
 * CRS in subframes 0 and 5, the PBCH (MIB) in subframe 0, SIB1's PCFICH/PDCCH/PDSCH in subframe 5. One definition
 * shared by the transmitter (enb_stream.c) and the host tests (host/rx_host.c). */
#ifndef ENB_BEACON_H_
#define ENB_BEACON_H_

#include <stdint.h>

#include "enb_frame.h"
#include "enb_grid.h"
#include "enb_sib1.h"
#include "enb_sib2.h"

/* The cell's PHICH configuration (in the MIB, and it shapes the PDCCH REG map): Ng = 1, normal duration -- what
 * the S3 UE's 10 MHz path (components/modem) expects. */
#define ENB_PHICH_RES 2
#define ENB_PHICH_EXT 0

/* What SIB1 advertises: the test PLMN 001-01, TAC 1, band 1. enb_beacon_set_plmn: another PLMN (MCC and two-digit
 * MNC as the 3-octet BCD of the core's tower_net), before the subframes are built. */
extern struct enb_sib1_info enb_beacon_sib1_info;
void enb_beacon_set_plmn(const uint8_t plmn[3]);

struct enb_beacon {
	int nid1, nid2, sfbit;
	uint32_t pci;
	int sf, sfn;
	struct enb_mib mib;
	const struct enb_dl1a *si;                 /* the subframe's SI message (SIB1 in 5), or NULL */
	int (*more)(const void *ctx, int l, float *grid);   /* more channels (added to gf, as enb_dl1a_symbol), or NULL */
	const void *more_ctx;
	float *gf;                               /* 2 * ENB_FFT scratch */
};

/* Provider context for subframe which_sf of the cell; si from enb_beacon_sib1/2 for that subframe (or NULL), gf a
 * 2 * ENB_FFT float scratch. SFN 0. */
struct enb_beacon enb_beacon_ctx(const struct enb_cell *cell, int which_sf, const struct enb_dl1a *si, float *gf);

/* enb_grid_fn: fills symbol l of the context's subframe. */
int enb_beacon_provider(void *ctx, int l, float *gr, float *gi);

/* SIB2 goes in subframe 0 of every frame, so the SI window's frame always has it.
 * Subframe 0 is stored whole anyway (MIB), so it costs no memory, and an SI message may not use an MBSFN
 * subframe (36.331 5.2.1.2; SIB2 declares 1, 2, 3, 6, 7, 8). The S3 UE tries subframe 2 first but scans the
 * whole window (components/modem/phy10/phy10_si.c read_sib2). */
#define ENB_SIB2_SF 0

/* Encode this cell's SIB2 channels (ENB_SIB2_INFO_DEFAULT, subframe ENB_SIB2_SF). 0 or -1. */
int enb_beacon_sib2(struct enb_dl1a *s, const struct enb_cell *cell);

/* Encode this cell's SIB1 channels (enb_sib1_prepare with the beacon's PHICH and SIB1 content). 0 or -1. */
int enb_beacon_sib1(struct enb_dl1a *s, const struct enb_cell *cell);

#endif /* ENB_BEACON_H_ */
