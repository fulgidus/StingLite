/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The scan as lines of text for a log file (CSV). Pure C, host-tested (tests/scan_log_test.c). */
#ifndef SCAN_LOG_H_
#define SCAN_LOG_H_

#include <stdio.h>
#include <stddef.h>

#include "scan.h"
#include "scan_verdict.h"

/* Everything the scanner read of one cell. It says where the board was. */
extern const char scan_log_full_head[];
/* boot: a number made at each start, uptime_s since then: the board has no clock. Length, or -1 when cut. */
/* utc: Unix seconds, the last column; 0 (the clock is not set) leaves it empty. */
int scan_log_full(char *out, size_t size, const struct cell *c, enum scan_cell_verdict v, unsigned boot, unsigned uptime_s, int64_t utc);

/* Such a line back into a cell, as far as it holds one: enough for the screens and the verdict. It is cut into pieces.
 * False: not a line of this kind. */
bool scan_log_full_read(char *line, struct cell *c);

/* A whole scan in numbers, also an empty one: how much of it the radio really heard. */
extern const char scan_log_scan_head[];
int scan_log_scan(char *out, size_t size, const struct scan_stats *s, int cells, bool finished, unsigned boot, unsigned uptime_s, int64_t utc);

/* One line for a whole scan, only counts. No cell number, network, frequency, band, signal, time or order: nothing that
 * leads to a place or a person, not even two lines put together. */
extern const char scan_log_anon_head[];
int scan_log_anon(char *out, size_t size, const enum scan_cell_verdict *v, int n, bool finished);

/* The last `lines` lines of a file (0: all), for .csv after its first line, the columns' names. stop: ends it early. */
void scan_log_tail(FILE *f, bool csv, int lines, int (*out)(const char *fmt, ...), bool (*stop)(void));

#endif
