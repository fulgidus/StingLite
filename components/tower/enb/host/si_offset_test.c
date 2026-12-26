/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The scanner's SIB1 reader (any-cell builds) on a weak 10 MHz cell: the carrier offset it is told is wrong, as a weak
 * cell's MIB gives it; the start is off; the copies add up; noise gives nothing. */
#include "rx_host.h"
#include "scan.h"   /* apps/cell_scan: sib1_cell() */

/* SIB1 within `tries` captures: the try, 0 without. */
static int read_sib1(double snr, double err, int off, int tries, int *grants)
{
	uint8_t msg[128];
	struct sib1_info s1 = {0};
	int at = 0;
	snr_db = snr;
	cfo_err_hz = err;
	esp_sdr_si_combine(true);
	for (int k = 1; k <= tries && !at; k++) {
		seed = (unsigned)k * 7919U;
		capture(RX_WORDS);
		esp_sdr_dl_set_cfo((float)cfo_hz);
		const int n = esp_sdr_si_from_capture(words, RX_WORDS, START_TOLD + off, 5, msg, sizeof(msg));
		if (n) ++*grants;
		if (n <= 0) continue;
		CHECK(sib1_cell(msg, n, &s1, NULL) == 0 && s1.band == 1 && s1.tac == 1, "a wrong SIB1, %d bytes", n);
		CHECK(fabs(esp_sdr_dl_get_cfo() - (cfo_hz + err)) < 150.0, "offset %.0f Hz, not %.0f", (double)esp_sdr_dl_get_cfo(),
		      cfo_hz + err);
		at = k;
	}
	esp_sdr_si_combine(false);
	return at;
}

int main(void)
{
	static const double err[] = {0, 300, -300, 700, -1300, 1500};
	int grants = 0;
	if (rx_init() != 0) return 1;
	CHECK(build_sf(5, 1, 0, NULL) == 0, "subframe 5");
	for (int i = 0; i < 6; i++) {
		const int good = read_sib1(10, err[i], 0, 1, &grants), weak = read_sib1(-3, err[i], i % 2 ? 20 : -20, 16, &grants);
		CHECK(good == 1, "10 dB, %.0f Hz off", err[i]);
		CHECK(weak > 0, "-3 dB, %.0f Hz off", err[i]);
		printf("%5.0f Hz off: at 10 dB try %d, at -3 dB try %d\n", err[i], good, weak);
	}
	grants = 0;
	CHECK(read_sib1(-40, 0, 0, 40, &grants) == 0 && grants == 0, "%d grants in noise", grants);
	printf("SIB1 with a wrong offset: %s\n", fails ? "FAIL" : "PASS");
	return fails != 0;
}
