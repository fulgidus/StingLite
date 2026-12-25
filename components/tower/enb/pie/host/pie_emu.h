/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* A host interpreter for the ESP32-S3 PIE assembly of enb_pie.S: it reads the .S text and executes the functions
 * against host memory (build with -m32 so pointers are the S3's 32 bits). Semantics transcribed from the ESP32-S3
 * TRM v1.8 chapter 1.8 (EE.* operation listings); cycles counted with the operand pipeline stages of its table
 * 1.7-2 (issue B no earlier than D = max(SA - SB + 1, 0) cycles after A), one instruction a cycle otherwise,
 * zero-overhead loops. A model: board confirmation pending (test_app/). */
#ifndef PIE_EMU_H_
#define PIE_EMU_H_

#include <stdint.h>

struct pie_emu_stats {
	uint64_t insns, cycles, stalls;
};

/* Load the .S file (once). 0 or -1. */
int pie_emu_load(const char *path);
/* Run function `name` with a2 = arg; adds to *st when st. Aborts on an unknown instruction. */
void pie_emu_call(const char *name, uint32_t arg, struct pie_emu_stats *st);

#endif
