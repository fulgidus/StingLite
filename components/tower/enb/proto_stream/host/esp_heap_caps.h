/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Host stand-in: an unlimited heap (host_stream_test.c reports bytes and allocations instead). */
#ifndef ESP_HEAP_CAPS_H_
#define ESP_HEAP_CAPS_H_
#include <stddef.h>
#define MALLOC_CAP_INTERNAL 0
static inline size_t heap_caps_get_free_size(unsigned caps) { (void)caps; return (size_t)1 << 30; }
static inline size_t heap_caps_get_largest_free_block(unsigned caps) { (void)caps; return (size_t)1 << 30; }
#endif
