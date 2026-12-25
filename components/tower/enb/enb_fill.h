/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* eNB "fill" subframes: the minimum a 2-port FDD cell must put on air in the subframes that carry no broadcast
 * (1, 2, 3, 4, 6, 7, 8, 9).
 *  - Subframes 1, 2, 3, 6, 7, 8 are declared MBSFN subframes in SIB2 (mbsfn-SubframeConfigList: n1, offset 0,
 *    oneFrame 111111). With no PMCH their MBSFN region is empty; CRS only in the non-MBSFN region (36.211 6.10.1.2),
 *    which for CFI 1 is symbol 0. Content: CRS ports 0+1 and the PCFICH (CFI 1) of symbol 0. PHICH/PDCCH silent
 *    (all-<NIL> PDCCH, no PHICH ACK/NACK), which is legal.
 *  - Subframes 4 and 9 cannot be MBSFN in FDD: CRS in symbols 0, 4, 7, 11 plus the PCFICH (CFI 1) in symbol 0.
 * Portable C (built on the PC by host/run.sh dl). */
#ifndef ENB_FILL_H_
#define ENB_FILL_H_

#include <stdint.h>

#include "enb_frame.h"
#include "enb_grid.h"

#define ENB_FILL_CFI     1     /* CFI of the fill subframes (36.211 Table 6.7-1: 1 or 2 allowed, 1 or 2 ports) */

/* Grid-provider context for one fill subframe. */
struct enb_fill {
	uint32_t pci;
	int sf, cfi;
};

/* 0, or -1 (bad subframe: 0 and 5 are the broadcast subframes). */
int enb_fill_ctx(struct enb_fill *c, const struct enb_cell *cell, int sf);

/* enb_grid_fn: CRS (+ PCFICH in symbol 0) of the context's subframe, written straight into gr/gi (no 8 KB
 * interleaved scratch, unlike enb_beacon_provider). */
int enb_fill_provider(void *ctx, int l, float *gr, float *gi);

#endif /* ENB_FILL_H_ */
