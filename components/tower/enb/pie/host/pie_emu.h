/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* A host interpreter for the ESP32-S3 PIE assembly of enb_pie.S: it reads the .S text and executes the functions
 * against host memory (build with -m32 so pointers are the S3's 32 bits). Semantics transcribed from the ESP32-S3
 * TRM v1.8 chapter 1.8 (EE.* operation listings); on the chip itself: test_app/. */
#ifndef PIE_EMU_H_
#define PIE_EMU_H_

#include <stdint.h>

/* Load the .S file (once). 0 or -1. */
int pie_emu_load(const char *path);
extern uint32_t pie_emu_more[4];	/* a3 to a6 */
/* Run function `name` with a2 = arg. Aborts on an unknown instruction. */
void pie_emu_call(const char *name, uint32_t arg);

#endif
