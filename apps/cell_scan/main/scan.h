/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* cell_scan: the scan (scan.c) and SIB1's fields (sib1.c). */
#ifndef SCAN_H_
#define SCAN_H_

#include <stdbool.h>
#include <stdint.h>

#include <esp_sdr/esp_sdr_rx.h>

#include "cell_search.h"
#include "known.h"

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
};

/* SIB1's schedulingInfoList: only needed while a cell's other SIBs are read, so it stays out of struct cell (the scan
 * keeps SCAN_CELLS_MAX of those in internal RAM, and the radio start needs a 24 KB block there). */
struct sib1_sched {
	/* one bit per sib-Type announced in SIB1's schedulingInfoList (sib-Type value, 3 SIB3 ... 7 SIB7) */
	uint64_t sib_schedule_mask;
	unsigned si_period_frames;	/* first schedulingInfoList si-Periodicity, in radio frames */
	unsigned si_window_ms;		/* si-WindowLength, ms */
	/* Per schedulingInfoList entry (SI message): its own si-Periodicity (frames, 0: unsupported) and the
	 * SIBs it announces. A cell can put SIB5 in a later entry with a longer period and its own slot. */
	unsigned n_sched;		/* number of entries, 1..32 */
	unsigned sched_period_frames[32];
	uint64_t sched_mask[32];
};
/* sched may be NULL. */
int sib1_cell(const uint8_t *b, int size, struct sib1_info *out, struct sib1_sched *sched);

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
	bool sib1_no_mem; /* 15/20 MHz: no memory for the decoder */
	uint8_t sib1_tries;	/* SIB1 subframes captured */
	int16_t sib1_rc;	/* the last one: its bytes, or -errno (scan_sib1_why) */
	struct sib1_info si;
	/* cellReselectionPriority from the broadcast SIBs (36.331): highest LTE neighbour/serving priority and
	 * highest legacy 3G/2G neighbour priority, set only when the corresponding SIB decoded. */
	uint8_t lte_prio, legacy_prio;
	bool lte_prio_set, legacy_prio_set;
	/* What the verdicts need of the schedule: its SIBs and those that decoded in the SI window sweep (bit = SIB
	 * number), its entries, and whether an SI window spills past its period. */
	uint16_t sib_schedule_mask, sib_seen_mask;
	uint8_t n_sched;
	bool si_overflow;
	bool sib16;		/* SIB1 announces SIB16: the cell broadcasts the time */
	/* SIB2's prach-ConfigIndex (0..15, -1 not decoded): the PRACH subframes of the cell, from which the
	 * RA-RNTIs it will answer follow (scan_rnti_ra_list). */
	int8_t prach_index;
	/* A foreign UE's SecurityModeCommand / RRCConnectionReconfiguration asked for EEA0 (scan_null_cipher):
	 * the cipher was stripped. Set by the DL chain when it runs (not yet wired to a capture). */
	bool null_cipher;
	/* A foreign UE's RRCConnectionRelease redirectedCarrierInfo RAT (scan_redirect_downgrade): 0 none,
	 * 2 geran, 3 utra-fdd, 4 utra-tdd (values of s3_lte_redirect_rat). Set by the DL chain when it runs. */
	uint8_t redirect_rat;
	/* IMSI request tracker verdict on a foreign UE's NAS (scan_imsi_verdict): 0 none, 1 info (identity
	 * requested without auth follow-up), 2 high (identity after auth, after disconnect, or disconnect
	 * after identity without auth). Set by the DL chain when it runs. */
	uint8_t imsi_verdict;
	uint32_t heard_s;	/* last heard: seconds since the start, 0: before it */
	uint8_t pass;		/* the scan (its low byte) that heard it last */
	uint8_t told;		/* the board's: 1 + the level its sound was for, 0: none yet */
	bool known;		/* it was in the known list when this scan found it */
};

#define SCAN_CELLS_MAX 32
/* 32 cells with the SI schedule inside took 14 KB more and scan_init() returned -ENOMEM on the board. */
_Static_assert(sizeof(struct cell) <= 200, "struct cell: too large for SCAN_CELLS_MAX of them in internal RAM");
/* Largest SIB1 payload a cell can carry: 32 SI messages x 32 SIB types (22.5 km cell, a 15/20 MHz SIB1
 * is a few hundred bytes; the 10 MHz buffer of 128 was only growing with schedulingInfoList). */
#define SCAN_SIB1_MAX_BYTES 320
#define SCAN_XTAL_MAX_PPB 25000 /* boards are about 10 ppm off; beyond 25 the raster point may be the wrong one */
/* Scan [lo, hi] kHz ranges in steps of step kHz (100: the whole raster); the cells (by frequency) into out, their count. The PSS search
 * spans +-shifts x 4.9 kHz (CS_SHIFTS_WIDE: an unknown crystal) and narrows once a MIB gives the crystal. */
int scan_run(const int32_t (*ranges)[2], int nranges, int step, int shifts, struct cell *out, int max);
/* The same from *next kHz on, with the n cells already in out (0 and 0: a whole scan). *next: where it stopped, to go
 * on from there later, or 0 when it reached the end. */
int scan_run_from(const int32_t (*ranges)[2], int nranges, int step, int shifts, struct cell *out, int n, int max,
		  int32_t *next);
/* The last scan_run_from() in numbers. again: points listened to longer for a signal near the noise; weak: those that
 * looked like a cell and gave no MIB; at_limit: those left with a signal still there and no cell number; images: dropped as
 * the image of a strong cell elsewhere; not_heard: the radio returned no capture. */
struct scan_stats {
	int points, not_tunable, not_heard, again, at_limit, weak, seconds, images;
};
extern struct scan_stats scan_stats;
/* The pass of a monitor, 1 for a single scan: later ones keep the table (n cells in out) and read its cells again. */
extern int scan_pass;
/* Listened to first; the caller keeps it from one start to the next. */
extern struct known scan_known;
/* Signal meter: a line per PSS round (about a second) for cell pci (-1: the strongest) at khz until a key comes. */
void scan_lock(int32_t khz, int pci, int shifts);
/* Synthetic cells through the search on the chip: wrong ones, time per burst. */
void scan_selftest(void);
/* Non-zero: the scan prints each burst (power, PSS per root), each SSS verdict and each MIB try (`diag`). */
extern int scan_diag;
/* false: 15 and 20 MHz cells stay at their MIB (a board's setting). */
extern bool scan_wide;
/* Read the SIB3/5/6/7 priorities (the cell reselection ones) in the SI window after SIB1: up to
 * SI_SWEEP_MAX extra captures per cell, a scan is slower with it. On by default (the fork shows
 * the priorities on the screen); `prio off` or the Cardputer's settings page turns it off. */
extern bool scan_prio;
/* Why SIB1 was not read, from a cell's sib1_rc; "read" when it was. */
const char *scan_sib1_why(const struct cell *c);
/* What scan_detect() makes the verdict from: the console, the screen, the sounds and the logs all use this. */
struct scan_signals scan_cell_signals(const struct cell *c);
/* A board's screen, or NULL: during a scan the point, how much of the ranges is done (0..1000) and the cells so far
 * (seen NULL, or the cell in the scan's table that was just added or read better), during a lock what is heard (n -1; seen->pci -1: nothing). Between captures, on the caller's task. */
extern void (*scan_progress)(int32_t khz, int n, int permille, struct cell *seen);
/* A board's keys, or NULL: called often between captures, also while a cell is being read. True: stop now; the reading
 * is dropped and sdr_console_input_getc() gives the stop (BUSY_STOP) to the scan or the lock. */
extern bool (*scan_poll)(void);
/* Between two scans: waits, and takes what is typed as during a scan. True: `stop`. */
bool scan_wait(uint32_t ms);
/* A line typed during a scan or a lock, other than `stop`: run between two blocks of points, never while a cell is read. */
extern void (*scan_command)(char *line);
/* The running scan: its cells so far, how much is done (0..1000). */
int scan_found(int *permille);
/* Memory and the PHY worker. mem: SCAN_FLOATS of the caller's, aligned to 8 bytes, or NULL (the heap). 0 or -errno. */
#define SCAN_FLOATS (2 * CS_PSS_FLOATS + 4 * 1024)
int scan_init(float *mem);
/* pss_init()'s w (CS_PSS_FLOATS) and 4 * 1024 floats: free between scans. */
extern float *scan_work[2];
int scan_tune(int32_t khz);
/* A burst at the first at + k * period_ms at least 2 ms ahead, on a clock that runs ppb high; *t0: its start (cycles).
 * 0 or -errno. */
int scan_capture(enum esp_sdr_rate rate, uint64_t at, uint32_t period_ms, int32_t ppb, struct esp_sdr_rx_burst *b, uint64_t *t0);
/* The 5G NR cells of a band (0: every band in reach) or at khz (0: the band): SSB, PCI, MIB; printed. */
void nr_scan(int band, int32_t khz, bool xtal_known);
/* The band of a downlink frequency (the common one when bands overlap), 0 if none. */
int scan_band(int32_t khz);

/* The crystal: the strongest cell's offset measured again (4 subframes); 0 and *ppb, or -1 (no cell with a MIB). */
int scan_xtal_measure(const struct cell *cells, int n, int32_t *ppb, int *which);
void scan_print(const struct cell *c, int n);
#endif
