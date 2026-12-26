/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The board's crystal correction (parts per billion) in NVS (namespace "board", key "xtal_ppb"), and other values of the
 * board by their key. Flash writes stall the CPU: store and clear only while the radio is idle. */
#ifndef BOARD_XTAL_H_
#define BOARD_XTAL_H_
#include <stddef.h>
#include <stdint.h>

/* 0 and *v, or -1 (nothing stored; *v unchanged). */
int board_value_load(const char *key, int32_t *v);
int board_value_store(const char *key, int32_t v);	/* 0 or -1 */

int board_text_load(const char *key, char *out, size_t size);
int board_text_store(const char *key, const char *text);
int board_value_clear(const char *key);			/* 0 or -1; also a text */
/* Entries (32 bytes each) of the NVS partition: used by anyone, in all, and used by this program. 0 or -1. */
int board_flash_use(size_t *used, size_t *total, size_t *ours);

int board_xtal_load(int32_t *ppb);
int board_xtal_store(int32_t ppb);	/* 0 or -1 */
int board_xtal_clear(void);		/* 0 or -1 */
#endif
