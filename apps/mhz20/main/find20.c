/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The 20 MHz cell's frequency, found on the chip: the last cell that gave a bearer (NVS), then apps/cell_scan's scan
 * over the bands the radio reaches in both directions. */
#include <math.h>

#include <esp_sdr/esp_sdr_rx.h>
#include <esp_sdr/esp_sdr_tx.h>

#include "lte20.h"
#include "lte_ue_priv.h"
#include "board_xtal.h"
#include "scan.h"

#include "console.h"

extern int32_t esp_sdr_fofs_khz; /* esp_sdr_priv.h: kHz on top of every whole-MHz tune */
static const char last_key[] = "cell20_khz";

/* Every tune of the 20 MHz path is in whole MHz; the rest goes on top of all of them: right for the uplink too, whose
 * distance to the downlink is whole MHz in every FDD band. */
void a20_carrier(int32_t khz)
{
	LTE20_DL_MHZ = (uint16_t)((khz + 500) / 1000);
	esp_sdr_fofs_khz = khz - LTE20_DL_MHZ * 1000;
	esp_sdr_fastlock_reset(); /* it knows a tune by its MHz only */
}

/* A scan in transmit banks 2 (exactly SCAN_FLOATS) and 1 (nothing is staged between commands): its new 20 MHz cells
 * behind khz[0..n), the strongest first, those without a MIB last. Returns the new n. */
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
		khz[n++] = c[best].khz;
		/* A board never measured: the attach starts from the crystal value this cell gives. */
		if (c[best].nprb && board_xtal_load(&ppb) != 0) (void)board_xtal_store(c[best].ppb);
	}
	return n;
}

void a20_join(int32_t dl_khz, unsigned attempts, int gain, unsigned window_ms, unsigned queries)
{
	/* The centres a 20 MHz carrier can have (10 MHz inside the band's edges) where the uplink is tunable too (its PRACH
	 * LO, 7 MHz lower, from 1840 MHz): bands 7, 1 / 65 / 23, 2 / 25. */
	static const int32_t bands[][2] = {{2620000 + 10000, 2690000 - 10000}, {2120000, 2190000}, {1940000, 1985000}};
	int32_t last[1][2] = {{0, 0}}, khz[16];
	int n = 0;

	if (!s3_softsim_loaded()) {
		con_print("a20 attach: no SIM profile loaded");
		return;
	}
	(void)board_value_load(last_key, &last[0][0]);
	last[0][1] = last[0][0];
	if (dl_khz) khz[n++] = dl_khz;
	/* Looks 0-2: the last good cell, until heard; 3, 4: whole MHz (most carriers, a tenth of the time); 5: the whole
	 * 100 kHz raster. A look meets one PSS per point, and the lab cell is missed in 4 of 10: hence the repeats. */
	for (int k = dl_khz ? 6 : last[0][0] ? 0 : 3, i = 0;; k++) {
		if (k < 3 && n == 0) n = look(last, 1, 100, khz, n, ARRAY_SIZE(khz));
		else if (k >= 3 && k < 6) n = look(bands, ARRAY_SIZE(bands), k < 5 ? 1000 : 100, khz, n, ARRAY_SIZE(khz));
		for (; i < n; i++) {
			con_print("a20: cell at %d kHz", (int)khz[i]);
			a20_carrier(khz[i]);
			if (a20_attach(attempts, gain, window_ms, queries) == 0U) continue;
			if (khz[i] != last[0][0]) (void)board_value_store(last_key, khz[i]);
			return;
		}
		if (k >= 5) break;
	}
	con_print("a20: no cell joined");
}
