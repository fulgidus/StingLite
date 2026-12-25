/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The lab console of the 20 MHz example (app_main.c) and its attach (attach20.c). */
#ifndef MHZ20_CONSOLE_H_
#define MHZ20_CONSOLE_H_

#include <stdarg.h>
#include <stdint.h>

#include "lab_shell.h"

/* fmt, then a line end; through sdr_console (IDF's stdio path drops lines). */
void con_print(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
void con_vprint(const char *fmt, va_list ap);
/* The LTE code's output hook (the trace callback of lte_ue.h). */
void con_lte_out(void *arg, int level, const char *fmt, ...) __attribute__((format(printf, 3, 4)));

/* app_main.c: the build stamp (commit and dirty-diff hash). */
extern const char mhz20_build_stamp[];

/* The console's commands (lab_shell_run). */
extern const struct lab_shell mhz20_shell;

/* attach20.c, on the downlink LTE20_DL_MHZ: n attach attempts on the 20 MHz cell; gain: the TX gain step; window_ms:
 * one attempt's time; queries: DNS queries one after another on the bearer (0 stops at the bearer, 1 normally, more
 * a link test); the funnel line ends with the queries sent since boot. Returns the bearers. */
unsigned a20_attach(unsigned attempts, int gain, unsigned window_ms, unsigned queries);
/* The cell the command names (kHz, 0 none): a20_attach joins only that one and the lab build's MHZ20_JOIN_KHZ. */
void a20_allow(int32_t khz);
/* find20.c: the downlink for the next commands. */
void a20_carrier(int32_t khz);
/* a20_attach on the cell at dl_khz; 0: on the last good cell, then on the 20 MHz cells of a scan (the strongest first)
 * until one gives a bearer. */
void a20_join(int32_t dl_khz, unsigned attempts, int gain, unsigned window_ms, unsigned queries);

#endif /* MHZ20_CONSOLE_H_ */
