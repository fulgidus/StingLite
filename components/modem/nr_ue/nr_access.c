/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Preamble, response, Msg3, Msg4 and its answer (nr_access.h): 38.213 8, 38.321 5.1. */
#include "sdkconfig.h"
#if CONFIG_NR_PHONE_ALLOW_TX
#include <errno.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include <esp_partition.h>
#include <esp_rom_crc.h>
#include <esp_sdr/esp_sdr.h>
#include <esp_sdr/msg3_real.h>
#include <esp_timer.h>

#include "nr_access.h"
#include "prach_gen.h"
#include "sdr_os.h"

/* The partition: the DAC words, then the key (written last). */
struct key {
	uint32_t version, crc;
	uint16_t root;
	uint8_t zone, rapid;
};
enum { version = 0x3152504eU, bytes = PRACH_GEN_WORDS * 4, erase = (bytes + sizeof(struct key) + 4095) & ~4095 };
static const uint32_t *stored;	/* the partition, mapped */

struct writer {
	const esp_partition_t *p;
	size_t at;
	uint32_t crc;
};
static int put(const uint32_t *words, unsigned count, void *arg)
{
	struct writer *w = arg;
	const size_t size = count * sizeof(*words);
	w->crc = esp_rom_crc32_le(w->crc, (const uint8_t *)words, size);
	w->at += size;
	return esp_partition_write(w->p, w->at - size, words, size) == ESP_OK ? 0 : -EIO;
}

int nr_access_prepare(struct nr_air *l, int rapid)
{
	const struct nr_sib1 *s = &l->camp.sib;
	const esp_partition_t *p = esp_partition_find_first(ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_ANY, "prach");
	esp_partition_mmap_handle_t handle;
	const void *map;
	if (rapid < 0 || rapid >= s->preambles || !p || p->size < erase) return -EINVAL;
	if (!stored) {
		if (esp_partition_mmap(p, 0, erase, ESP_PARTITION_MMAP_DATA, &map, &handle) != ESP_OK) return -EIO;
		stored = map;
	}
	const struct key *have = (const void *)(stored + PRACH_GEN_WORDS);
	struct key want = {version, have->crc, (uint16_t)s->prach_root, (uint8_t)s->prach_zone, (uint8_t)rapid};
	if (!memcmp(have, &want, sizeof(want)) && esp_rom_crc32_le(0, (const uint8_t *)stored, bytes) == have->crc) return 0;
	struct writer w = {.p = p};
	/* The generator works in banks 2 and 1, side by side. */
	int rc = esp_partition_erase_range(p, 0, erase) == ESP_OK ? 0 : -EIO;
	if (rc == 0) rc = prach_gen((struct prach_work *)esp_sdr_rx_ring_bank(2), want.root, want.zone, want.rapid, put, &w);
	want.crc = w.crc;
	if (rc == 0 && esp_partition_write(p, bytes, &want, sizeof(want)) != ESP_OK) rc = -EIO;
	return rc || memcmp(have, &want, sizeof(want)) ? rc ? rc : -EIO : 0;
}

/* When a frame for slot n starts: N_TA,offset (13 us) and the advance before the slot; 6 us for the way through the radio (4G's). */
uint32_t nr_send_cycle(const struct nr_air *l, int n, int advance)
{
	return (uint32_t)nr_air_cycle(l, n) - 3125U + 6U * 240U - 125U * (uint32_t)advance;
}

static uint32_t starts;	/* by the system timer: the cores' cycle counters differ */
static bool too_late(int l) { return (int32_t)((uint32_t)esp_timer_get_time() - starts) > l * 71; }

/* The staged banks at cycle at with the LO at mhz, the receiver back afterwards. *left_us: how long before they were ready. */
int nr_send(const struct nr_air *l, int mhz, const size_t counts[3], uint32_t at)
{
	enum { tune_us = 300 };
	const int enough = nr_frame_need(), symbol_us = enough > 7 ? 300 : 160;
	while ((int32_t)(at - sdr_cycles32()) > (tune_us + symbol_us) * 240 && nr_frame_help(0)) {
	}
	const int left = (int32_t)(at - sdr_cycles32()) / 240;
	if (left > 3000) sdr_sleep_us((uint32_t)left - 1500U);
	while ((int32_t)(at - sdr_cycles32()) > 600 * 240) {	/* the sender's carrier leaks: on just before */
	}
	starts = (uint32_t)esp_timer_get_time() + (uint32_t)((int32_t)(at - sdr_cycles32()) / 240);
	nr_frame_sent(too_late);
	int rc = esp_sdr_tx_loop_begin_on(ESP_SDR_RATE_40MSPS, (uint32_t)mhz);
	if (rc == 0) {
		esp_sdr_tx_cpu_own();
		while (nr_frame_done() < enough && (int32_t)(at - sdr_cycles32()) > 20 * 240) {
		}
		rc = nr_frame_done() < enough ? -ETIME : esp_sdr_tx_fire_frame(counts, at);
		const int back = esp_sdr_tx_loop_end_on((uint32_t)l->camp.rx.lo_khz / 1000U);
		if (rc == 0) rc = nr_frame_done() < 14 || nr_frame_stale() ? -ETIME : back;	/* sent unfinished */
	}
	nr_frame_join();
	return rc;
}

enum { aside = 7 };	/* MHz: a wide carrier has three LOs. A block is made at 15.36 MS/s and wants to be within some 4 MHz of one. */
static bool wide(const struct nr_air *l) { return l->camp.sib.up.prbs > 60; }

int nr_send_lo(const struct nr_air *l, const struct nr_pusch *p)
{
	const int up = l->camp.up_lo_mhz, from_up = l->camp.up_khz + 180 * p->prb + 90 * p->prbs - 1000 * up;	/* its middle */
	return !wide(l) || abs(from_up) < 500 * aside ? up : from_up < 0 ? up - aside : up + aside;
}

void nr_answer_for(const struct nr_air *l)
{
	const int up = l->camp.up_lo_mhz;
	nr_radio_answer = (struct nr_answer){.s = &l->camp.sib, .pci = l->camp.pci, .ack = true, .up_khz = l->camp.up_khz, .lo_khz = 1000 * up, .hz = (int32_t)lroundf(nr_air_up_hz(l, up))};
	for (unsigned int b = 0; b < 3; b++) nr_radio_answer.bank[b] = esp_sdr_rx_ring_bank(b);
}

static int send_preamble(const struct nr_air *l, int n)
{
	static const size_t chunk[3] = {16380, 16380, PRACH_GEN_WORDS - 2 * 16380}, hole[2] = {14, 14};
	const uint32_t *const words[3] = {stored, stored + 16380, stored + 2 * 16380};
	size_t counts[3];
	const int rc = lte_stage_waveform(words, chunk, nr_camp_prach_hz(&l->camp) + nr_air_up_hz(l, l->camp.up_lo_mhz), hole, counts);
	return rc ? rc : nr_send(l, l->camp.up_lo_mhz, counts, nr_send_cycle(l, n, 0));
}

static void reached(struct nr_access *a, int step) { a->step = step, a->at_ms[step] = sdr_uptime_ms(); }

/* Does the block hold our six bytes (UE contention resolution identity, LCID 62)? */
static bool is_ours(const uint8_t *b, int size, const uint8_t *ccch)
{
	for (int i = 0; i < size;) {
		const int lcid = b[i] & 63, wide = b[i] >> 6 & 1;
		if (lcid == 62) return i + 7 <= size && !memcmp(b + i + 1, ccch, 6);
		if (lcid == 63 || lcid > 32 || i + 2 + wide >= size) return false;
		i += 2 + wide + (wide ? b[i + 1] << 8 | b[i + 2] : b[i + 1]);
	}
	return false;
}

void nr_access(struct nr_air *l, struct nr_access *a)
{
	const struct nr_sib1 *s = &l->camp.sib;
	const int up = l->camp.up_lo_mhz;
	struct nr_run r = {0};
	size_t counts[3];
	a->step = NR_AT_NOTHING, a->error = 0, a->ours = false;
	/* Every frequency once, slowly: nr_air_start() has switched the quick changes on. */
	if (wide(l)) (void)esp_sdr_set_freq((uint32_t)(up - aside)), (void)esp_sdr_set_freq((uint32_t)(up + aside));
	(void)esp_sdr_set_freq((uint32_t)up);
	(void)esp_sdr_set_freq((uint32_t)l->camp.rx.lo_khz / 1000U);
	if ((a->error = esp_sdr_tx_set_gain(a->gain)) != 0) return;
	nr_radio_warm(s);
	int n = nr_air_next(l, 40000);
	while (!nr_camp_prach_here(&l->camp, (l->sfn0 + n / 10) % 1024, n % 10)) n++;
	const uint16_t ra_rnti = nr_camp_ra_rnti(n % 10);
	if ((a->error = send_preamble(l, n)) != 0) return;
	reached(a, NR_AT_PREAMBLE);

	/* The response, in the window that opens after the preamble. */
	uint8_t out[NR_BLOCK];
	int m = n + 1;
	for (; m <= n + s->ra_window_slots; m++) {
		memset(nr_radio_soft, 0, NR_SOFT);
		const int rounds = nr_air_slot(l, m, ra_rnti, NR_RA, nr_radio_soft, NULL, &r, out);
		if (rounds < 0 && rounds != -ETIME) a->error = rounds;
		if (rounds > 0 && nr_rar_find(out, r.d.tbs / 8, a->rapid, s->up.prbs, &a->rar) == 1) break;
	}
	if (m > n + s->ra_window_slots) return;
	reached(a, NR_AT_RESPONSE), a->error = 0;

	/* Msg3. */
	n = m + (a->rar.row < s->npusch ? s->pusch[a->rar.row].k : 0) + 2;
	a->msg3 = nr_msg3(&a->rar, s, l->camp.pci, l->camp.first_pilot, n % 10);
	if (a->msg3.tbs < 56) {
		a->error = -ENOTSUP;
		return;
	}
	uint8_t block[NR_BLOCK] = {0};
	if ((a->error = a->fill(a->context, block, (size_t)a->msg3.tbs / 8)) < 0) return;
	const int mhz = nr_send_lo(l, &a->msg3);
	if ((a->error = nr_radio_msg3(&a->msg3, block, 1000 * mhz, l->camp.up_khz, nr_air_up_hz(l, mhz), counts)) != 0) return;
	(void)esp_sdr_tx_set_gain(a->msg3_gain);
	if ((a->error = nr_send(l, mhz, counts, nr_send_cycle(l, n, a->rar.advance))) != 0) return;
	reached(a, NR_AT_MSG3);
	if (a->connected) return;

	/* Msg4 within the contention time; copies of one block add up. An answer that comes too late for its slot goes to the next copy,
	 * which needs no reading. */
	enum { quiet = 40 };
	static const size_t whole[3] = NR_FRAME_WORDS;
	nr_answer_for(l);
	memset(nr_radio_soft, 0, NR_SOFT);
	int tbs = 0, last = n + s->contention_sf;
	for (m = n + 1; m <= last; m++) {
		const int rounds = nr_air_slot(l, m, (uint16_t)a->rar.tc_rnti, NR_TC, a->ours ? NULL : nr_radio_soft, &nr_radio_answer, &r, a->block);
		if (rounds < 0 && rounds != -ETIME) a->error = rounds;
		if (rounds < 0 || !r.found) continue;
		if (r.d.uplink || (a->ours && (r.d.tbs != a->dci.tbs || r.d.ndi != a->dci.ndi))) {	/* Msg3 again; the cell goes on with another block */
			nr_frame_join();
			continue;
		}
		if (rounds == 0) {	/* not yet: another size is another block */
			if (tbs && tbs != r.d.tbs) memset(nr_radio_soft, 0, NR_SOFT);
			tbs = r.d.tbs;
			continue;
		}
		if (!a->ours) {
			reached(a, NR_AT_MSG4), a->error = 0, a->bytes = r.d.tbs / 8, a->dci = r.d;
			a->ours = is_ours(a->block, a->bytes, block + 1);
			if (!a->ours) return;	/* someone else's: no answer (38.321 5.1.5) */
			last = m + quiet;	/* the timer has done its work: copies may come later */
		}
		const int rc = nr_send(l, up, whole, nr_send_cycle(l, m + r.d.k1, a->rar.advance));	/* -ETIME: nothing was sent, a copy may come */
		if (rc == -ETIME) continue;
		if ((a->error = rc) == 0) reached(a, NR_AT_ANSWER);
		return;
	}
}
#endif
