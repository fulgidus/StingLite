/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The uplink builder on the PC: LTE's pack kernel in C (pie_ref.c's pie_dac_word()), and three banks. */
#include <stddef.h>
#include <stdint.h>

void pie_pack_uplink_words_flash(const int16_t *td, unsigned input, uint32_t *dst, unsigned count)
{
	for (; count; count--, input += 48) {
		const int16_t *s = td + 2 * (input / 125);
		const int f = (int)(input % 125);
		*dst++ = ((uint32_t)((s[0] * 16384 + 131 * (s[2] - s[0]) * f + (1 << 19)) >> 20) & 0x3ffU) |
			 ((uint32_t)((s[1] * 16384 + 131 * (s[3] - s[1]) * f + (1 << 19)) >> 20) & 0x3ffU) << 10;
	}
}

static uint32_t banks[3][16384] __attribute__((aligned(16)));
uint32_t *esp_sdr_tx_loop_buf(int b, size_t *words) { *words = 16384; return banks[b]; }
