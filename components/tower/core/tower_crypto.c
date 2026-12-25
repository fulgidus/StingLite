/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The software AES block used by Milenage and lte_sec, for the tower firmware. The host tests
 * provide their own (so this file is firmware only). */
#include <errno.h>
#include <stdint.h>

#pragma push_macro("__must_check")
#undef __must_check
#include "crypto/common.h"   /* u8/u16/u32, which aes.h uses */
#include "crypto/aes.h"
#pragma pop_macro("__must_check")

/* Milenage's secure wipe (the UE side has it in s3_softsim.c; the tower links it here). */
void ss_memzero(void *ptr, size_t len)
{
	volatile uint8_t *byte = ptr;

	while (len--) *byte++ = 0;
}

int aes_128_encrypt_block(const uint8_t *key, const uint8_t *input, uint8_t *output)
{
	void *ctx = aes_encrypt_init(key, 16);

	if (!ctx) return -ENOMEM;
	aes_encrypt(ctx, input, output);
	aes_encrypt_deinit(ctx);
	return 0;
}
