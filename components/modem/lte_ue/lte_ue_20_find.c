/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The 20 MHz cell's frequency, when none is named, found on the chip: the last cell that gave a bearer (NVS), then
 * apps/cell_scan's scan over the bands the radio reaches in both directions. Only cells of LTE_CELL_JOIN_KHZ are joined. */
#include <math.h>
#include <stdlib.h>

#include "lte20.h"
#include "lte_ue_priv.h"
#include "board_xtal.h"
#include "scan.h"

extern int32_t esp_sdr_fofs_khz; /* esp_sdr_priv.h: kHz on top of every whole-MHz tune */
static const char last_key[] = "cell20_khz";

/* Every tune of the 20 MHz path is in whole MHz; the rest goes on top of all of them: right for the uplink too, whose
 * distance to the downlink is whole MHz in every FDD band. */
void ue20_carrier(int32_t khz)
{
	LTE20_DL_MHZ = (uint16_t)((khz + 500) / 1000);
	esp_sdr_fofs_khz = khz - LTE20_DL_MHZ * 1000;
	esp_sdr_fastlock_reset(); /* it knows a tune by its MHz only */
}

static bool join_allowed(int32_t khz)
{
	char *end;

	for (const char *p = CONFIG_LTE_CELL_JOIN_KHZ; *p != '\0'; p = *end != '\0' ? end + 1 : end) {
		const long v = strtol(p, &end, 10);

		if (end == p) break;
		if (v == khz) return true;
	}
	return false;
}

/* A scan in transmit banks 2 (SCAN_FLOATS) and 1 (nothing is staged between sign-ins): its new 20 MHz cells we may
 * join behind khz[0..n), the strongest first, those without a MIB last. Returns the new n. */
static int look(const int32_t (*ranges)[2], int count, int step, int32_t *khz, int n, int max)
{
	size_t words;
	float *mem = (float *)esp_sdr_tx_loop_buf(2, &words);
	struct cell *c = (struct cell *)esp_sdr_tx_loop_buf(1, &words);
	int32_t ppb = 0;
	const bool known = board_xtal_load(&ppb) == 0;

	esp_sdr_fastlock_reset(); /* off */
	(void)esp_sdr_set_freq_corr_ppb(ppb);
	(void)esp_sdr_rx_set_gain(40);
	(void)esp_sdr_rx_set_lpf(48); /* the middle 10 MHz, as lte20_rx_sync() */
	const int found = scan_init(mem) ? 0 : scan_run(ranges, count, step, known ? 3 : CS_SHIFTS_WIDE, c, SCAN_CELLS_MAX);

	while (n < max) {
		float top = -1e9f;
		int best = -1;

		for (int i = 0; i < found; i++) {
			const float v = c[i].signal_db - (c[i].nprb ? 0.0f : 1000.0f);
			bool skip = c[i].layout != CS_FDD_NORMAL || (c[i].nprb && (c[i].nprb != LTE20_NPRB || c[i].ports != 2));

			for (int k = 0; k < n; k++) skip |= khz[k] == c[i].khz;
			if (!skip && v > top) top = v, best = i;
		}
		if (best < 0) break;
		if (join_allowed(c[best].khz)) {
			khz[n++] = c[best].khz;
			lte_print(lte_ue_get(), "a20: cell at %d kHz", (int)c[best].khz);
		} else {
			lte_print(lte_ue_get(), "a20: cell at %d kHz: not in LTE_CELL_JOIN_KHZ, not joined", (int)c[best].khz);
			c[best].layout = CS_FDD_EXT; /* not again */
			continue;
		}
		/* A board never measured: the attach starts from the crystal value this cell gives. */
		if (c[best].nprb && board_xtal_load(&ppb) != 0) (void)board_xtal_store(c[best].ppb);
	}
	return n;
}

/* Sign-ins on a cell before the next one's turn, and turns through the list before the board looks for more cells. */
enum { cell_tries = 4, list_turns = 3 };
static struct {
	int32_t khz[16];
	uint8_t n, at, tries, turns, looks;
} found;

int32_t ue20_cell(void)
{
	/* The centres a 20 MHz carrier can have (10 MHz inside the band's edges) where the uplink is tunable too (its PRACH
	 * LO, 7 MHz lower, from 1840 MHz): bands 7, 1 / 65 / 23, 2 / 25. */
	static const int32_t bands[][2] = {{2620000 + 10000, 2690000 - 10000}, {2120000, 2190000}, {1940000, 1985000}};
	int32_t last[1][2] = {{0, 0}};

	if (found.at >= found.n) found.at = 0, found.turns++;
	if (found.n == 0U || found.turns >= list_turns) { /* one look per call: lte_netif_stop() is heard in between */
		/* Looks 0-2: the last good cell, until heard; 3, 4: whole MHz (most carriers, a tenth of the time); 5: the whole
		 * 100 kHz raster. A look meets one PSS per point, and the lab cell is missed in 4 of 10: hence the repeats. The
		 * cells found before stay in the list. */
		(void)board_value_load(last_key, &last[0][0]);
		last[0][1] = last[0][0];
		if (found.looks > 5U) found.looks = 0;
		if (found.looks < 3U && (last[0][0] == 0 || found.n != 0U)) found.looks = 3;
		const unsigned k = found.looks++;

		found.turns = 0;
		found.n = (uint8_t)(k < 3U ? look(last, 1, 100, found.khz, found.n, ARRAY_SIZE(found.khz)) :
				    look(bands, ARRAY_SIZE(bands), k < 5U ? 1000 : 100, found.khz, found.n, ARRAY_SIZE(found.khz)));
	}
	return found.n ? found.khz[found.at] : 0;
}

void ue20_cell_done(bool good, bool never)
{
	int32_t last = 0;

	if (good) {
		found.tries = found.turns = 0;
		(void)board_value_load(last_key, &last);
		if (last != found.khz[found.at]) (void)board_value_store(last_key, found.khz[found.at]);
	} else if (never || ++found.tries >= cell_tries) {
		found.tries = 0;
		found.at++;
	}
}
