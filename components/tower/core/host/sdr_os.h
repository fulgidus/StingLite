/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Host stand-in for sdr_os.h: what tower_host.c uses (inet_test.c). */
#include <stddef.h>
#include <stdint.h>
int64_t sdr_uptime_ms(void);
void sdr_sleep_us(uint32_t us);
int sdr_console_getc(void);
int sdr_console_write(const char *s, size_t n);
int sdr_console_printf(const char *fmt, ...);
