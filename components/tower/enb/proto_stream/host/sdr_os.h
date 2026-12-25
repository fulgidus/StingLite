/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Host stand-in for sdr_os.h, for host_stream_test.c only (single thread: atomics are plain, tasks never start). */
#ifndef SDR_OS_H_
#define SDR_OS_H_

#include <errno.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "sdkconfig.h"
#include "sdr_util.h"

#define SDR_CYCLES_PER_US 240U
#define SDR_NOINLINE __attribute__((noinline))
#define IRAM_ATTR
#define DRAM_ATTR

uint32_t sdr_cycles32(void);
uint64_t sdr_cycles64(void);
void *sdr_malloc(size_t n);
int sdr_console_printf(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
static inline uint32_t sdr_us_to_cycles(uint32_t us) { return us * SDR_CYCLES_PER_US; }
static inline void sdr_sleep_ms(uint32_t ms) { (void)ms; }

typedef long sdr_atomic_t;
typedef long sdr_atomic_val_t;
static inline sdr_atomic_val_t sdr_atomic_get(const sdr_atomic_t *t) { return *t; }
static inline sdr_atomic_val_t sdr_atomic_set(sdr_atomic_t *t, sdr_atomic_val_t v) { long o = *t; *t = v; return o; }

typedef struct sdr_sem { uint32_t initial, limit; } sdr_sem_t;
#define SDR_SEM_DEFINE(name, initial_count, count_limit) sdr_sem_t name = {.initial = (initial_count), .limit = (count_limit)}
static inline void sdr_sem_give(sdr_sem_t *s) { (void)s; }
static inline void sdr_sem_take(sdr_sem_t *s) { (void)s; }

#define SDR_TASK_PRIO_WORKER 0
typedef void (*sdr_task_fn_t)(void *arg);
typedef struct sdr_task { sdr_task_fn_t fn; } sdr_task_t;
typedef uint8_t sdr_task_stack_t;
#define SDR_TASK_STACK_DEFINE(name, bytes) sdr_task_stack_t name[(bytes)]
static inline int sdr_task_start_pinned(sdr_task_t *t, sdr_task_stack_t *s, size_t b, sdr_task_fn_t fn, int p, int c,
					const char *n)
{ (void)t; (void)s; (void)b; (void)fn; (void)p; (void)c; (void)n; return -ENOSYS; }

#endif /* SDR_OS_H_ */
