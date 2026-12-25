/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Staging of a three-chunk waveform (a PRACH preamble in flash) into the three TX banks with a frequency
 * shift: shared by both cells (phy10's and lte20's PRACH). */
#include <errno.h>
#include <math.h>

#include <esp_sdr/msg3_real.h>

int lte_stage_waveform(const uint32_t *const chunks[3], const size_t counts[3], float offset_hz,
		       const size_t skips[2], size_t output_counts[3])
{
	const float step = (float)ESP_SDR_TAU * offset_hz * (1.0f / 40000000.0f);
	const float wr = cosf(step), wi = sinf(step);
	size_t start = 0;
	size_t skipped = skips ? skips[0] + skips[1] : 0;

	if (skipped >= counts[2]) return -EINVAL;
	esp_sdr_tx_cpu_own();
	for (size_t i = 0; i < 3; i++) {
		size_t capacity;
		volatile uint32_t *bank = esp_sdr_tx_loop_buf(i, &capacity);
		size_t count = i == 2 ? counts[i] - skipped : counts[i];

		if (bank == NULL || count > capacity) return -ENOSPC;
		output_counts[i] = count;
		float pr = cosf(step * (float)start), pi = sinf(step * (float)start);
		size_t source = i;
		size_t offset = i == 0 ? 0 : start - counts[0];
		if (i == 2) offset -= counts[1];
		for (size_t j = 0; j < count; j++) {
			if (offset == counts[source]) {
				source++;
				offset = 0;
			}
			uint32_t word = chunks[source][offset++];

			if (offset_hz != 0.0f) {
				int re = ((word & 1023U) ^ 512U) - 512;
				int im = (((word >> 10) & 1023U) ^ 512U) - 512;
				float rotated_re = (float)re * pr - (float)im * pi;
				float rotated_im = (float)re * pi + (float)im * pr;
				float next_pr = pr * wr - pi * wi;

				pi = pr * wi + pi * wr;
				pr = next_pr;
				word = esp_sdr_tx_word((int16_t)rotated_re, (int16_t)rotated_im);
			}
			bank[j] = word;
		}
		start += count;
		if (skips && i < 2) start += skips[i];
	}
	return 0;
}
