/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* See enb_grid.h. Mirrors the UE decoder in components/common/lte_phy/dl_rar.c: crs_ref() (CRS c_init and
 * placement), grid_at() (used subcarrier -> FFT bin), and the PBCH RE map / Alamouti of MIB_DECODE. */

#include "enb_grid.h"

#include <math.h>
#include <string.h>

#include "srsran/phy/common/sequence.h"

#ifndef M_SQRT1_2
#define M_SQRT1_2 0.70710678118654752440
#endif

#define NFFT   1024
#define MAXPRB 110
#define PBCH_K0 264         /* first centre subcarrier of the 72 PBCH subcarriers (used_sc) */
#define PBCH_K1 336         /* one past the last */

/* used subcarrier u (0..599, DC skipped) -> FFT bin, inverse of the decoder's grid_at(). */
static inline int used_to_bin(int u) { return u < 300 ? NFFT - 300 + u : u - 300 + 1; }

/* Add value (re,im) to FFT bin for used subcarrier u. */
static inline void put(float *grid, int u, float re, float im)
{
	const int b = 2 * used_to_bin(u);
	grid[b] += re;
	grid[b + 1] += im;
}

void enb_crs_symbol(uint32_t pci, int sf, int l, int port, float *ref, int *kpos)
{
	const int ns = 2 * sf + (l >= 7 ? 1 : 0);          /* slot in the radio frame */
	const int lp = l - (l >= 7 ? 7 : 0);               /* symbol within the slot */
	const uint32_t c_init = 1024u * (7u * (ns + 1) + lp + 1) * (2u * pci + 1) + 2u * pci + 1u;
	float buf[2 * (MAXPRB - 50 + ENB_NCRS)];
	srsran_sequence_state_t st;
	srsran_sequence_state_init(&st, c_init);
	srsran_sequence_state_gen_f(&st, (float)M_SQRT1_2, buf, (uint32_t)(2 * (MAXPRB - 50 + ENB_NCRS)));
	/* port 0 uses v=0 at symbol l'=0 and v=3 at l'=4; port 1 is the other. shift = (v + pci%6) % 6. */
	const int v = ((lp == 0) ? 0 : 3) ^ (port ? 3 : 0);
	const int shift = (v + (int)(pci % 6)) % 6;
	for (int i = 0; i < ENB_NCRS; i++) {
		const int mp = i + (MAXPRB - 50);
		ref[2 * i] = buf[2 * mp];
		ref[2 * i + 1] = buf[2 * mp + 1];
		kpos[i] = 6 * i + shift;                    /* used subcarrier 0..594+shift */
	}
}

static int crs_symbol(int l) { const int lp = l - (l >= 7 ? 7 : 0); return lp == 0 || lp == 4; }

void enb_grid_symbol(const struct enb_mib *mib, uint32_t pci, int sf, int sfn, int l, float *grid)
{
	memset(grid, 0, sizeof(float) * 2 * NFFT);
	if (l < 0 || l > 13) return;

	/* CRS: ports 0 and 1 summed onto the one antenna (different subcarriers, no collision). */
	if (crs_symbol(l)) {
		float ref[2 * ENB_NCRS];
		int kp[ENB_NCRS];
		for (int port = 0; port < 2; port++) {
			enb_crs_symbol(pci, sf, l, port, ref, kp);
			for (int i = 0; i < ENB_NCRS; i++) put(grid, kp[i], ref[2 * i], ref[2 * i + 1]);
		}
	}

	/* PBCH: symbols 7..10 of subframe 0, SFBC across ports 0 and 1 summed onto one antenna. sfn < 0 leaves the
	 * PBCH out (it is then added live per frame, enb_pbch_live.c, so the SFN can count). */
	if (sf == 0 && sfn >= 0 && l >= 7 && l <= 10) {
		float qpsk[2 * 240];
		if (enb_pbch_qpsk(mib, pci, sfn, qpsk) != 0) return;
		const int vs3 = (int)(pci % 6) % 3;
		/* the decoder consumes d0,d1 in this exact order: l = 7..10 outer, k ascending, consecutive pairs */
		int si = 0;                               /* symbol index into qpsk, advanced only on the symbol l */
		for (int ll = 7; ll <= 10; ll++) {
			int ks[72], c = 0;
			for (int k = PBCH_K0; k < PBCH_K1; k++) {
				if ((ll == 7 || ll == 8) && (k % 3) == vs3) continue;   /* CRS / reserved REs */
				ks[c++] = k;
			}
			for (int p = 0; p + 1 < c; p += 2) {
				const float d0r = qpsk[2 * si], d0i = qpsk[2 * si + 1];
				const float d1r = qpsk[2 * si + 2], d1i = qpsk[2 * si + 3];
				si += 2;
				if (ll != l) continue;            /* only place this symbol's share */
				/* Standard Alamouti SFBC, ports 0 and 1 summed onto one antenna: port 0 sends (d0, d1) on
				 * the RE pair, port 1 sends (-conj(d1), conj(d0)); the sum is the decoder's exact inverse.
				 *   RE a = d0 - conj(d1) = (d0r - d1r, d0i + d1i)
				 *   RE b = d1 + conj(d0) = (d1r + d0r, d1i - d0i) */
				put(grid, ks[p], d0r - d1r, d0i + d1i);
				put(grid, ks[p + 1], d0r + d1r, -(d0i - d1i));
			}
		}
	}
}
