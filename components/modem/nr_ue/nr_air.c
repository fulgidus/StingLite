/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Time, frequency and slots of one cell (nr_air.h). */
#include <errno.h>
#include <math.h>
#include <string.h>

#include <esp_sdr/esp_sdr.h>

#include "nr_air.h"
#include "sdr_os.h"

extern int32_t esp_sdr_fofs_khz;	/* esp_sdr_priv.h: kHz on top of the whole MHz */
enum { cyc_ms = 240000, lead = 164 };	/* a slot lies `lead` samples (15.36 MS/s) into its capture */
static const float cyc_sample = 15.625f;

uint64_t nr_air_cycle(const struct nr_air *l, int n)
{
	return l->t0 + (uint64_t)((int64_t)n * cyc_ms + (int64_t)n * cyc_ms * l->ppb / 1000000000);
}

float nr_air_up_hz(const struct nr_air *l, int mhz)
{
	return l->off * 1e6f * (float)mhz - (float)esp_sdr_lo_residual_at_hz((uint32_t)mhz);
}

static int tune(struct nr_air *l)
{
	const uint32_t mhz = (uint32_t)l->camp.rx.lo_khz / 1000U;
	esp_sdr_fastlock_reset();	/* it holds four frequencies: this one and three to send on */
	esp_sdr_fastlock_enable(1);
	esp_sdr_fastlock_set_settle(20);
	const int rc = esp_sdr_set_freq(mhz);
	sdr_sleep_ms(3);
	l->camp.rx.cfo_hz = l->off * 1e6f * (float)mhz - (float)esp_sdr_get_lo_residual_hz();
	return rc;
}

int nr_air_start(struct nr_air *l, uint64_t t_pss, int sfn, int half, float hz, int32_t corr_ppb)
{
	struct esp_sdr_rx_burst b;
	const int ssb = l->camp.ssb, symbol = ssb % 2 ? 8 : 2, slot = 5 * half + ssb / 2;	/* 38.213 4.1, case A */
	if (nr_camp_ssb(&l->camp)) return -ENOTSUP;
	l->off = hz / (1000.0f * (float)l->camp.ssb_khz);
	l->ppb = corr_ppb - (int32_t)lroundf(l->off * 1e9f);
	l->sfn0 = sfn, l->fixed = l->tuned = 0;
	l->t0 = t_pss - (uint64_t)((float)(80 + 1096 * symbol + (symbol >= 7) * 8) * cyc_sample) - (uint64_t)slot * cyc_ms;
	esp_sdr_fofs_khz = 0;	/* the search tunes between whole MHz */
	int rc = tune(l);
	if (rc == 0) rc = esp_sdr_rx_capture_at(ESP_SDR_RATE_16MSPS, ESP_SDR_SAMPLES_MAX, &b, 0, 0, NULL);
	if (rc == 0) nr_front_level(&l->camp.rx, b.words, (int)b.count);
	return rc;
}

int nr_air_next(const struct nr_air *l, uint32_t us)
{
	const int64_t ahead = (int64_t)(sdr_cycles64() + sdr_us_to_cycles(us) - l->t0);
	int n = (int)(ahead / cyc_ms);
	while ((int64_t)(nr_air_cycle(l, n) - l->t0) < ahead) n++;
	return n;
}

int nr_air_slot(struct nr_air *l, int n, uint16_t rnti, enum nr_kind kind, int8_t *bits, struct nr_answer *ack, struct nr_run *r, uint8_t *out)
{
	enum { mark_us = 80 };	/* the ring is prepared before it starts, which must not be late */
	const uint64_t at = nr_air_cycle(l, n) - (uint64_t)((float)lead * cyc_sample);
	const int64_t us = (int64_t)(at - sdr_cycles64()) / 240;
	if (us < mark_us) return -ETIME;
	if (us > 3000) sdr_sleep_us((uint32_t)us - 1500U);
	l->camp.rx.start = lead;
	l->camp.rx.slot = n % 10;
	const int rounds = nr_radio_slot(&l->camp.rx, rnti, kind, at, bits, ack, r, out);
	if (rounds < 0) return rounds;
	/* The clock does not jump, a single capture may: far off is believed when the next signal says the same, also without a message. More
	 * than a prefix off no message can be read any more. */
	enum { far = 10, same = 4 };
	const bool jump = fabsf(r->late) > far, sure = !jump || fabsf(r->late - l->seen) < same;
	if (!r->quiet) l->seen = r->late;
	if (jump && sure && !r->quiet && !r->found) l->t0 += (uint64_t)(int64_t)(r->late * cyc_sample), l->seen = 0;
	if (r->found) {	/* else it may be a neighbour's */
		l->late = r->late;
		if (sure) l->t0 += (uint64_t)(int64_t)(r->late * cyc_sample), l->seen = 0;
		/* A sample is 65.1 ns: what the clock was off a millisecond since the last time. */
		const int since = n - l->fixed;
		if (!jump && since >= 20 && since < 3000 && r->late != 0) {
			const uint64_t here = nr_air_cycle(l, n);
			const float step = 0.2f * r->late * 65104.0f / (float)since;
			l->ppb += (int32_t)fmaxf(-300, fminf(300, step));	/* one wrong look must not bend the clock */
			l->t0 += here - nr_air_cycle(l, n);	/* this slot stays where it is */
		}
		l->fixed = n;
		/* The frequency follows too: both ends warm up. Not next to an answer that has to go out: its banks are in use. */
		if (!ack) {
			const uint32_t mhz = (uint32_t)l->camp.rx.lo_khz / 1000U;
			const bool exact = bits && (r->npilot > 1 || kind == NR_SI);	/* nearly exact. Else in small steps: the board drifts some 20 Hz a second. */
			const float left = nr_radio_offset(r);
			l->off += (exact ? 0.8f * left : fmaxf(-40, fminf(40, 0.3f * left))) / (1e6f * (float)mhz);
			l->camp.rx.cfo_hz = l->off * 1e6f * (float)mhz - (float)esp_sdr_get_lo_residual_hz();
			l->tuned = n;
		}
	}
	return rounds;
}

int nr_air_sib1(struct nr_air *l, int looks, uint8_t *out)
{
	struct nr_run r = {0};
	memset(nr_radio_soft, 0, NR_SOFT);
	int n = nr_air_next(l, 3000);
	while (looks > 0) {
		const int look = (l->sfn0 * 10 + n) % 20 - l->camp.sib1_slot;
		if (look < 0 || look > 1) {
			n++;
			continue;
		}
		looks--;
		const int rounds = nr_air_slot(l, n, 0xffff, NR_SI, nr_radio_soft, NULL, &r, out);
		if (rounds > 0) return nr_camp_sib1(&l->camp, out, r.d.tbs / 8) || tune(l) ? -ENOTSUP : r.d.tbs / 8;
		if (rounds < 0 && rounds != -ETIME && rounds != -EIO) return rounds;	/* begun too late, as the first after a search may be: the next one */
		n = nr_air_next(l, 300);
	}
	return 0;
}
