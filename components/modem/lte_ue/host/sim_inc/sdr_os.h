/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* sdr_os.h for phone10_sim.c: the clock is the simulation's. */
#ifndef SDR_OS_H_
#define SDR_OS_H_
#include <errno.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "sdr_util.h"

#define SDR_CYCLES_PER_US 240U
#define SDR_NOINLINE __attribute__((noinline))
#define SDR_RTC_NOINIT
uint64_t sdr_cycles64(void);
static inline uint32_t sdr_cycles32(void) { return (uint32_t)sdr_cycles64(); }
static inline uint32_t sdr_us_to_cycles(uint32_t us) { return us * SDR_CYCLES_PER_US; }
static inline uint32_t sdr_cycles_to_us(uint32_t cycles) { return cycles / SDR_CYCLES_PER_US; }
void sdr_sleep_us(uint32_t us);
void sdr_sleep_ms(uint32_t ms);
int sdr_console_printf(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
void sdr_random_fill(void *buf, size_t len);
static inline int sdr_console_vprintf(const char *fmt, va_list ap) { (void)fmt; (void)ap; return 0; }
#endif
