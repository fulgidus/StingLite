/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* eNB downlink resource grid: cell-specific reference signals (CRS, any subframe) and the PBCH (subframe 0),
 * laid into the 1024-bin OFDM frequency grid. The tower is a 2-port cell transmitted
 * on one antenna: both CRS ports and the SFBC-coded PBCH are summed onto the single RF output. Because the
 * two ports share one physical channel (h0 == h1 == h), the UE's Alamouti decode still inverts exactly.
 *
 * CRS go in symbols 0, 4, 7 and 11 of every subframe; the PBCH in symbols 7..10 of subframe 0. PSS (symbol 6)
 * and SSS (symbol 5) come from the caller's provider (enb_beacon.c); SIB1's channels from enb_sib1.c. */
#ifndef ENB_GRID_H_
#define ENB_GRID_H_

#include <stdint.h>

#include "enb_pbch.h"

/* Fill grid[2*1024] (interleaved float I,Q, zeroed by the callee) for OFDM symbol l (0..13) of subframe
 * `sf` of radio frame `sfn`, carrying CRS and PBCH for the cell. Symbols without CRS or PBCH stay zero.
 * `mib` must describe a 2-port 50-PRB cell. PSS/SSS are NOT added here. */
void enb_grid_symbol(const struct enb_mib *mib, uint32_t pci, int sf, int sfn, int l, float *grid);

/* CRS reference value count per OFDM symbol for 50 PRB (2 per PRB). */
#define ENB_NCRS 100

/* Port-0 CRS of one symbol: the ENB_NCRS reference values (interleaved I,Q in ref[2*ENB_NCRS]) and their
 * 1024-bin FFT indices kpos[ENB_NCRS]. port is 0 or 1 (port 1 is shifted 3 subcarriers). l is 0..13. */
void enb_crs_symbol(uint32_t pci, int sf, int l, int port, float *ref, int *kpos);

#endif /* ENB_GRID_H_ */
