/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* eNB PBCH (MIB) encoder: the exact inverse of the UE decoder MIB_DECODE in
 * common/lte_phy/dl_rar.c. Produces the 240 PBCH QPSK symbols a UE descrambles,
 * rate-dematches and Viterbi-decodes back to this MIB. Host-verified (host/run.sh dl). */
#ifndef ENB_PBCH_H_
#define ENB_PBCH_H_

#include <stdint.h>

/* The three MIB fields the UE recovers, plus the CRC-mask port count. */
struct enb_mib {
	int nprb;	/* bandwidth in PRB: 6, 15, 25, 50, 75 or 100 */
	int phich_ext;	/* PHICH duration: 0 normal, 1 extended */
	int phich_res;	/* PHICH Ng resource: 0..3 (1/6, 1/2, 1, 2) */
	int ports;	/* cell-specific antenna ports: 1, 2 or 4 (sets the CRC mask) */
};

/* Produce the 240 QPSK symbols (interleaved float I,Q) of the PBCH for radio frame `sfn`.
 * `out` has room for 2*240 floats; each component is +/- M_SQRT1_2.
 * Returns 0, or -1 on a bad argument (nprb/ports/phich_res out of range, sfn not in 0..1023).
 * Note: nprb=6, ports=1, phich_ext=0, phich_res=0, sfn in 0..3 makes the all-zero MIB word
 * the decoder rejects as degenerate (dl_rar.c). It is still a legal MIB, so this stays a 0 return. */
int enb_pbch_qpsk(const struct enb_mib *mib, uint32_t pci, int sfn, float *out);

#endif /* ENB_PBCH_H_ */
