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
	/* The sweep phase: from frame SFN sfn, the window for slot slot_ms starts at slot_ms (mod period) in
	 * the SFN domain (36.331 5.2.1.2: x = (n-1)*w, window at SFN floor(x/10), subframe x mod 10). */
	if (esp_sdr_si_slot_phase(0, 8, 0) != 0 || esp_sdr_si_slot_phase(0, 8, 20) != 20 ||
	    esp_sdr_si_slot_phase(3, 8, 20) != 70 || esp_sdr_si_slot_phase(7, 8, 0) != 10) {
		printf("FAIL: SI phase from sfn (0/0->0, 0/20->20, 3/20->70, 7/0->10), got %u %u %u %u\n",
		       esp_sdr_si_slot_phase(0, 8, 0), esp_sdr_si_slot_phase(0, 8, 20),
		       esp_sdr_si_slot_phase(3, 8, 20), esp_sdr_si_slot_phase(7, 8, 0));
		fail++;
	}
	if (esp_sdr_si_slot_phase(20, 16, 40) != 0 || esp_sdr_si_slot_phase(0, 0, 0) != 0) {
		printf("FAIL: SI phase (20/16/40 -> 0, period 0 -> 0), got %u %u\n",
		       esp_sdr_si_slot_phase(20, 16, 40), esp_sdr_si_slot_phase(0, 0, 0));
		fail++;
	}
	/* SIB16 (made by hand from 36.331's ASN.1): 2026-12-25 10:22:00.37 UTC, with and without its other fields, behind a SIB12
	 * that is skipped; without a time; cut. */
	static const uint8_t t_full[] = {0x00, 0x42, 0x04, 0x2f, 0x75, 0x32, 0xaf, 0x91, 0x15, 0x91, 0x86, 0x00};
	static const uint8_t t_bare[] = {0x00, 0xc0, 0x01, 0x55, 0x54, 0x42, 0x03, 0x21, 0x75, 0x32, 0xaf, 0x91, 0x14, 0x00};
	static const uint8_t t_none[] = {0x00, 0x42, 0x00, 0x80, 0x00};
	struct esp_sdr_si_priority si;
	if (esp_sdr_si_scan(t_full, sizeof(t_full), &si) != 0 || si.utc_s != 1798194120 || si.seen_mask != 1ULL << 16) {
		printf("FAIL: SIB16 with every field: %lld\n", (long long)si.utc_s);
		fail++;
	}
	if (esp_sdr_si_scan(t_bare, sizeof(t_bare), &si) != 0 || si.utc_s != 1798194120) {
		printf("FAIL: SIB16 after a SIB12: %lld\n", (long long)si.utc_s);
		fail++;
	}
	if (esp_sdr_si_scan(t_none, sizeof(t_none), &si) != 0 || si.utc_s != 0) {
		printf("FAIL: SIB16 without a time\n");
		fail++;
	}
	for (size_t n = 1; n < sizeof(t_full) - 1; n++)
		if (esp_sdr_si_scan(t_full, n, &si) == 0 || si.utc_s != 0) {
			printf("FAIL: SIB16 cut at %u bytes\n", (unsigned)n);
			fail++;
		}
	if (fail) printf("%d FAILED\n", fail);
	else printf("si period ok\n");
	return fail ? 1 : 0;
}
