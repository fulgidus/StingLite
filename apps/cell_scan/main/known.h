/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The cells and frequencies a scan listens to first: where a cell was read, and those its SIB5 names as neighbours. Plain C,
 * tested on the PC (tests/known_test.c); the board keeps them (board_known_*). */
#ifndef KNOWN_H_
#define KNOWN_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

enum { KNOWN_MAX = 32, KNOWN_LINE = 48, KNOWN_TEXT = KNOWN_MAX * 14 + 1 };

struct known_cell {
	int32_t khz;
	uint32_t seen;		/* last heard, UTC (Unix seconds); 0: never, or without a clock */
	int16_t pci;		/* -1: a neighbour's frequency, no cell heard there yet */
	uint8_t missed;		/* scans in a row that listened there and did not hear it */
	uint8_t flags;		/* KNOWN_* */
};
/* In this pass; in this scan; its date came from one cell only, which may send a wrong one: nothing is forgotten by it. */
enum { KNOWN_VISITED = 1, KNOWN_COVERED = 2, KNOWN_HEARD = 4, KNOWN_DOUBT = 8 };

struct known { /* the latest first */
	struct known_cell e[KNOWN_MAX];
	int16_t n;
	bool changed;		/* since it was kept */
};

/* A frequency (pci -1) or a cell there; what is already in it stays as it is. NULL: not in the radio's range. */
struct known_cell *known_add(struct known *k, int32_t khz, int pci);
/* This cell was read; now: UTC, 0 without a clock; sure: a clock to forget by (wall_clock_sure). */
void known_heard(struct known *k, int32_t khz, int pci, int64_t now, bool sure);
/* This cell is in the list: read before, not only named as a neighbour's frequency. */
bool known_cell(const struct known *k, int32_t khz, int pci);
/* A pass starts; scan: a new scan, not a monitor's next pass or a stopped scan that goes on. */
void known_begin(struct known *k, bool scan);
/* khz was listened to; captured: the radio did hear something there. */
void known_visited(struct known *k, int32_t khz, bool captured);
/* The scan ends: a miss for each one that it listened to and did not hear. */
void known_end(struct known *k);
/* Out go the cells last heard more than `days` ago when `now` can be trusted (0: it cannot), and, where no date can tell,
 * those missed `scans` times in a row. days or scans 0: never. How many went. */
int known_prune(struct known *k, int64_t now, int days, int scans);

/* A line of the card's file: "2680.0,60,2026-12-25 10:22:00,0\n" (UTC; a ? after the time: KNOWN_DOUBT). 0 or -1 (not such a line). */
extern const char known_head[];
void known_line(const struct known_cell *c, char out[KNOWN_LINE]);
int known_read_line(struct known *k, const char *line);
/* All in one string for the flash, "26800/60/0,26350/-1/2": 100 kHz units, PCI, misses; no dates. Older builds wrote
 * "26800,26350". _read_text() adds to what is there. */
void known_text(const struct known *k, char out[KNOWN_TEXT]);
void known_read_text(struct known *k, const char *text);

/* The two limits in use (a board's settings). */
extern int known_days, known_scans;

#endif
