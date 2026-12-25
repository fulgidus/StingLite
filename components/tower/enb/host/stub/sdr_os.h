/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Host stand-in for components/common/sdr_os/include/sdr_os.h: only what lte_phy's downlink
 * decoder uses. Placed before the real include folder, so sdr_util.h still comes from there. */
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
#define SDR_RTC_NOINIT
#define IRAM_ATTR
#define DRAM_ATTR

/* Host: a cycle count derived from the monotonic clock (240 per us), as the S3's CCOUNT runs. */
uint32_t sdr_cycles32(void);
uint64_t sdr_cycles64(void);

/* Extern, not inline: dft_pruned.c #defines malloc to the arena before it includes this header. */
void *sdr_malloc(size_t n);

int sdr_console_printf(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
#define SDR_LOGE(fmt, ...) sdr_console_printf("E esp_sdr: " fmt "\n", ##__VA_ARGS__)
#define SDR_LOGI(fmt, ...) sdr_console_printf("I esp_sdr: " fmt "\n", ##__VA_ARGS__)

#endif /* SDR_OS_H_ */
