/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* cell_scan: the scan (scan.c) and SIB1's fields (sib1.c). */
#ifndef SCAN_H_
#define SCAN_H_

#include <stdbool.h>
#include <stdint.h>

#include "cell_search.h"

struct sib1_info {
	int nplmn, band;
	struct {
		int mcc, mnc, mnc_digits;
	} plmn[6];
	unsigned tac, cell_id;
	bool barred, tdd;
	/* TDD-Config (36.331 6.3.2, only in a TDD cell's SIB1): subframeAssignment sa0..sa6, and
	 * specialSubframePatterns ssp0..ssp8. -1 when the SIB1 carries no TDD-Config. */
	int tdd_sa, tdd_ssp;
	/* one bit per sib-Type announced in SIB1's schedulingInfoList (sib-Type value, 3 SIB3 ... 7 SIB7) */
	uint64_t sib_schedule_mask;
	unsigned n_sched;		/* number of schedulingInfoList entries (SI messages) */
	unsigned sched_period_frames[32]; /* si-Periodicity of each entry, radio frames (0: unset) */
	uint64_t sched_mask[32];	/* SIBs announced by each entry (bit = SIB number) */
	unsigned si_period_frames;	/* first schedulingInfoList si-Periodicity, in radio frames */
	unsigned si_window_ms;		/* si-WindowLength, ms */
};
int sib1_cell(const uint8_t *b, int size, struct sib1_info *out);

struct cell {
	int32_t khz;		/* the raster point */
	int pci, sf, band;
	enum cs_layout layout;
	float signal_db, snr_db, cfo_hz, sss;
	uint64_t t_pss;		/* cycle count at the PSS's useful part (subframe sf) */
	int nprb, ports, sfn;	/* nprb 0: no MIB */
	int32_t ppb;		/* the crystal value this cell gives (with a MIB) */
	bool xtal_ok;		/* ppb from the CRS sync (precise), not only the PSS */
	bool weak;		/* a weak SSS: kept only with a MIB */
	bool sib1;
	struct sib1_info si;
	/* cellReselectionPriority from the broadcast SIBs (36.331): highest LTE neighbour/serving priority and
	 * highest legacy 3G/2G neighbour priority, set only when the corresponding SIB decoded. */
	unsigned lte_prio, legacy_prio;
	bool lte_prio_set, legacy_prio_set;
	/* SIBs of the schedule whose payload decoded during the SI window sweep (bit = SIB number). */
	uint64_t sib_seen_mask;
	/* SIB2's prach-ConfigIndex (0..15, -1 not decoded): the PRACH subframes of the cell, from which the
	 * RA-RNTIs it will answer follow (scan_rnti_ra_list). */
	int prach_index;
	/* A foreign UE's SecurityModeCommand / RRCConnectionReconfiguration asked for EEA0 (scan_null_cipher):
	 * the cipher was stripped. Set by the DL chain when it runs (not yet wired to a capture). */
	bool null_cipher;
	/* A foreign UE's RRCConnectionRelease redirectedCarrierInfo RAT (scan_redirect_downgrade): 0 none,
	 * 2 geran, 3 utra-fdd, 4 utra-tdd (values of s3_lte_redirect_rat). Set by the DL chain when it runs. */
	unsigned redirect_rat;
	/* IMSI request tracker verdict on a foreign UE's NAS (scan_imsi_verdict): 0 none, 1 info (identity
	 * requested without auth follow-up), 2 high (identity after auth, after disconnect, or disconnect
	 * after identity without auth). Set by the DL chain when it runs. */
	unsigned imsi_verdict;
};

#define SCAN_CELLS_MAX 32
/* Largest SIB1 payload a cell can carry: 32 SI messages x 32 SIB types (22.5 km cell, a 15/20 MHz SIB1
 * is a few hundred bytes; the 10 MHz buffer of 128 was only growing with schedulingInfoList). */
#define SCAN_SIB1_MAX_BYTES 320
#define SCAN_XTAL_MAX_PPB 25000 /* boards are about 10 ppm off; beyond 25 the raster point may be the wrong one */
/* Scan [lo, hi] kHz ranges on the 100 kHz raster; the cells (by frequency) into out, their count. The PSS search
 * spans +-shifts x 4.9 kHz (CS_SHIFTS_WIDE: an unknown crystal) and narrows once a MIB gives the crystal. */
int scan_run(const int32_t (*ranges)[2], int nranges, int shifts, struct cell *out, int max);
/* Signal meter: a line per PSS round (about a second) for cell pci (-1: the strongest) at khz until a key comes. */
void scan_lock(int32_t khz, int pci, int shifts);
/* Synthetic cells through the search on the chip: wrong ones, time per burst. */
void scan_selftest(void);
/* Non-zero: the scan prints each burst (power, PSS per root), each SSS verdict and each MIB try (`diag`). */
extern int scan_diag;
int scan_init(void);
/* The band of a downlink frequency (the common one when bands overlap), 0 if none. */
int scan_band(int32_t khz);

/* The crystal: the strongest cell's offset measured again (4 subframes); 0 and *ppb, or -1 (no cell with a MIB). */
int scan_xtal_measure(const struct cell *cells, int n, int32_t *ppb, int *which);
void scan_print(const struct cell *c, int n);
#endif
