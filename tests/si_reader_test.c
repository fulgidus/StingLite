/* The SI window sweep period: frames per si-Periodicity come from SIB1. si-Periodicity 7 (a value the
 * 3-bit field can carry but a cell should not send) leaves si_period_frames 0, and a sweep that divides
 * by it (next_sf's `k % period`) crashes the board on a hostile cell. The sweep must skip such a cell.
 *
 * Host test for esp_sdr_si_period_ms(): 0 when the period is not supported (callers return early), the
 * period in ms (frames * 10) otherwise.
 *
 * Build and run:
 *   make -C tests si_reader_test && ./tests/si_reader_test
 */
#include <stdint.h>
#include <stdio.h>

#include "esp_sdr/dl_decode.h"

int main(void)
{
	int fail = 0;
	if (esp_sdr_si_period_ms(0) != 0) {
		printf("FAIL: unsupported period must give 0 (got %u)\n", esp_sdr_si_period_ms(0));
		fail++;
	}
	if (esp_sdr_si_period_ms(8) != 80 || esp_sdr_si_period_ms(64) != 640 ||
	    esp_sdr_si_period_ms(512) != 5120) {
		printf("FAIL: period ms (8->80, 64->640, 512->5120), got %u %u %u\n",
		       esp_sdr_si_period_ms(8), esp_sdr_si_period_ms(64), esp_sdr_si_period_ms(512));
		fail++;
	}
	if (esp_sdr_si_slot_ms(0, 1) != 0 || esp_sdr_si_slot_ms(1, 1) != 1 ||
	    esp_sdr_si_slot_ms(3, 20) != 60) {
		printf("FAIL: SI slot offsets (0/1/3 entries, w 1/1/20), got %u %u %u\n",
		       esp_sdr_si_slot_ms(0, 1), esp_sdr_si_slot_ms(1, 1), esp_sdr_si_slot_ms(3, 20));
		fail++;
	}
	if (fail) printf("%d FAILED\n", fail);
	else printf("si period ok\n");
	return fail ? 1 : 0;
}
