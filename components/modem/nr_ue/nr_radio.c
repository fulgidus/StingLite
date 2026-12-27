/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* A slot on both cores (nr_radio.h): the capture runs through two banks, the third holds the tones and the decoder's memory. Core 1
 * changes the banks and transforms symbols in between, core 0 does whatever can be done. */
#include <string.h>

#include "esp_timer.h"

#include "lte_phy_internal.h"
#include "nr_look.h"
#include "nr_radio.h"
#include "sdr_os.h"

bool esp_sdr_rx_gain_refresh(void);	/* esp_sdr_priv.h */

static int16_t room[2][NR_ROOM] __attribute__((aligned(16)));
int8_t nr_radio_soft[NR_SOFT];
struct nr_answer nr_radio_answer;
nr_radio_capture_fn nr_radio_capture = esp_sdr_rx_capture_ring_at;

/* The symbols before each change: the control symbol alone, then as many as leave the core that changes the banks time for a transform. */
static const uint8_t part[] = {1, 6, 11, 14};
enum { parts = sizeof(part), transform_us = 330, reads_us = 90, touch_us = 40 };	/* a transform beside the capture takes up to 300, and reads the bank for the first third */

float nr_radio_offset(struct nr_run *r) { return nr_run_offset(r, room[1]); }

static struct esp_sdr_rx_ring ring;
static struct nr_answer *answer;	/* to be built, or NULL */
/* A block that is repeated often is read by core 0 from its first symbols, while the slot still arrives: the LDPC rounds, 0: not so, -1: not known yet. */
static long early, stopped;	/* stopped: the capture has left the banks */
static long touched;	/* parts of the sender's table that are in the cache */
static uint8_t *early_out;
static long block_over;	/* the decoder is done with bank 2 */

/* Something may have to be sent soon after this slot: the pauses fill the cache for it. */
static void pause(const struct nr_run *r)
{
	if ((r->kind != NR_RA && !answer) || __atomic_load_n(&touched, __ATOMIC_SEQ_CST) >= NR_TOUCHES) return;
	nr_frame_touch((int)__atomic_fetch_add(&touched, 1, __ATOMIC_SEQ_CST) % NR_TOUCHES);
}

static void finish(struct nr_run *r, int core)
{
	for (int did; (did = nr_run_step(r, room[core], false)) != NR_OVER;)
		if (did != NR_DID) pause(r);
}

/* The answer's first two banks are free as soon as all tones are there, the third after the decoder. */
static void answer_symbol(void *user, int l, unsigned worker)
{
	while (l >= 10 && !__atomic_load_n(&block_over, __ATOMIC_SEQ_CST)) {
	}
	nr_pucch_build(user, l, room[!worker]);
}

static void helper(void *arg)
{
	struct nr_run *r = arg;
	finish(r, 0);
	if (__atomic_load_n(&early, __ATOMIC_SEQ_CST) < 0) {
		const bool some = r->found && r->d.tbs && r->until < r->d.symbol + r->d.symbols;
		const int rounds = some ? nr_run_block(r, 12, early_out) : 0;
		const bool more = some && !rounds && nr_run_rest(r);
		__atomic_store_n(&early, rounds, __ATOMIC_SEQ_CST);
		if (more) finish(r, 0);
	}
	if (!answer || !r->found || !r->d.tbs) return;
	answer->r = nr_pucch_resource(r->d.cce, r->look ? ((const struct nr_look *)r->user)->wide.cces : NR_CORESET0_PRB / 6, r->d.pucch);
	answer->slot = (r->s->slot + r->d.k1) % 10;
	answer->own = answer->request >> r->d.k1 & 1 ? answer->set + answer->sets : answer->sets ? answer->set + r->d.pucch % answer->sets : NULL;
	nr_pucch_begin(answer, room[0]);
	while (!__atomic_load_n(&stopped, __ATOMIC_SEQ_CST)) {
	}
	nr_frame_begin(answer_symbol, answer);
	while (nr_frame_help(1)) {
	}
}

/* The bank that can be read now closes too soon for one more transform. */
static uint32_t closing;	/* by the system timer: the cores' cycle counters differ */
static bool closed(void) { return (int32_t)((uint32_t)esp_timer_get_time() - closing) > 0; }

static uint64_t due;	/* the cycle the capture should begin at */
static bool arrived(void *user, unsigned int k, uint32_t until)
{
	struct nr_run *r = user;
	const uint32_t *open = esp_sdr_rx_ring_bank(k % 2);	/* the engine has just left it, and comes back at the next change */
	/* A capture that began late has the slot earlier (some 90 cycles are usual); its beginning must be there. */
	const int32_t behind = k == 0 && due ? (int32_t)(uint32_t)(ring.t0 - due) : 0;
	if (behind) r->s->start -= (int)((float)behind / 15.625f + 0.5f);
	if (r->s->start < 0) ring.first = 1;
	if (k == 0 && r->look) r->s->first = ring.turn - (2U * ring.turn + 2U) / 5U;	/* word `turn` is sample 0.4 turn at 16 MS/s */
	closing = (uint32_t)esp_timer_get_time() + (uint32_t)((int32_t)(until - sdr_cycles32()) / (int32_t)SDR_CYCLES_PER_US) - reads_us;
	__atomic_store_n(&r->open, open, __ATOMIC_SEQ_CST);
	__atomic_store_n(&r->arrived, part[k], __ATOMIC_SEQ_CST);
	if (k + 1U == parts) return true;
	for (int32_t left; (left = (int32_t)(until - sdr_cycles32())) > (int32_t)sdr_us_to_cycles(touch_us);) {
		if ((__atomic_load_n(&r->done, __ATOMIC_SEQ_CST) >> NR_CONTROL & 1) && (!r->found || !r->d.tbs)) break;	/* nothing to wait for: the next slot is worth more */
		if (left > (int32_t)sdr_us_to_cycles(transform_us) && nr_run_step(r, room[1], true) == NR_DID) continue;
		pause(r);
	}
	__atomic_store_n(&r->open, NULL, __ATOMIC_SEQ_CST);
	/* No such DCI, or all symbols of its block are there. */
	return (__atomic_load_n(&r->done, __ATOMIC_SEQ_CST) >> NR_CONTROL & 1) &&
	       (!r->found || !r->soft || __atomic_load_n(&early, __ATOMIC_SEQ_CST) > 0 || r->d.symbol + r->d.symbols <= part[k]);
}

int nr_radio_slot(struct nr_dl_slot *s, uint16_t rnti, enum nr_kind kind, uint64_t at_cycle, int8_t *soft, struct nr_answer *ack, struct nr_run *r,
	       uint8_t *out)
{
	enum { wait_us = 20000, slack = 40, near_us = 100, cold_us = 400 };	/* cold: after a pause its start is no longer in the cache; beside other work it then took up to 190 */
	static uint64_t last;
	const uint32_t near = sdr_cycles64() - last > 2 * sdr_us_to_cycles(1000) ? cold_us : near_us;
	uint32_t at[parts];
	uint8_t *work = (uint8_t *)esp_sdr_rx_ring_bank(2);
	const uint32_t *bank[2] = {esp_sdr_rx_ring_bank(0), esp_sdr_rx_ring_bank(1)};
	_Static_assert(sizeof(*s->tones) * 14 + NR_DL_MEM <= 65536, "the work fits a bank");
	/* Changes in the middle of a prefix. */
	for (int k = 0; k < parts; k++) at[k] = (uint32_t)(nr_symbol_end(s, part[k] - 1) + (k + 1 < parts ? 38 : 0));
	s->tones = (void *)work;
	s->count = (int)at[parts - 1];
	if (r->look) {	/* the control symbol at 40 MS/s, and what follows counted on from there */
		const uint32_t wide = (uint32_t)nr_wide_words(2 * (s->start & ~1)) + 8U, narrow = (2U * wide + 2U) / 5U;
		at[0] = wide;
		for (int k = 1; k < parts; k++) at[k] += wide - narrow;
	}
	s->first = 0;	/* the engine starts at word 0; checked below */
	*r = (struct nr_run){.held = r->held, .look = r->look, .user = r->user, .s = s, .rnti = rnti, .kind = kind, .soft = soft, .mem = work + 14 * sizeof(*s->tones), .whole = work, .guarded = true, .closed = closed};
	for (int k = 0, l = 0; k < parts; k++)
		for (; l < part[k]; l++) r->words[l] = bank[k % 2];
	nr_frame_join();
	nr_frame_begin(NULL, NULL);
	answer = ack;
	if (ack) ack->ack = true;
	block_over = 0, touched = 0, stopped = 0;
	early = kind != NR_SI && soft ? -1 : 0, early_out = out, due = at_cycle;
	(void)esp_sdr_rx_gain_refresh();	/* else the capture does it, in its last microseconds */
	/* The other core waits by spinning: its time is somebody else's until the slot is near. */
	while ((int64_t)(at_cycle - sdr_cycles64()) > (int64_t)sdr_us_to_cycles(near)) {
	}
	sdr_phy_worker_submit(helper, r);
	const int rc = nr_radio_capture(r->look ? ESP_SDR_RATE_40MSPS : ESP_SDR_RATE_16MSPS, ESP_SDR_RATE_16MSPS, at, parts, slack, at_cycle, wait_us, arrived, r, &ring);
	last = sdr_cycles64();
	__atomic_store_n(&r->guarded, false, __ATOMIC_SEQ_CST);	/* the engine rests */
	__atomic_store_n(&r->arrived, 14, __ATOMIC_SEQ_CST);	/* also after a failure: the helper must end */
	__atomic_store_n(&stopped, 1, __ATOMIC_SEQ_CST);
	long read;
	while ((read = __atomic_load_n(&early, __ATOMIC_SEQ_CST)) < 0) (void)nr_run_step(r, room[1], false);
	finish(r, 1);
	const int rounds = rc != 0 || ring.first != 0 ? 0 : !soft ? r->found : read ? (int)read : nr_run_block(r, 12, out);
	if (ack && r->found && !rounds) ack->ack = false;	/* the symbols from 10 on have waited for it */
	__atomic_store_n(&block_over, 1, __ATOMIC_SEQ_CST);
	nr_frame_leave();
	if (!ack || rounds <= 0) nr_frame_join();	/* else nr_send() does */
	return rc ? rc : ring.first ? -EIO : rounds;
}

int nr_radio_msg3(const struct nr_pusch *p, const uint8_t *block, int32_t lo_khz, int32_t up_khz, float hz, size_t counts[3])
{
	enum { behind = 4 * (11404 + 1112 + 4) };	/* the last bank's words and a core's room (nr_frame_rooms()) */
	_Static_assert(behind + NR_UL_MEM <= 65536, "the bank has room");
	return nr_msg3_stage(p, block, lo_khz, up_khz, hz, (uint8_t *)esp_sdr_rx_ring_bank(2) + behind, counts);
}

void nr_radio_request(void)
{
	nr_frame_join();
	block_over = 1;
	nr_pucch_begin(&nr_radio_answer, room[1]);
	nr_frame_both(answer_symbol, &nr_radio_answer);
}

static int no_capture(enum esp_sdr_rate rate, enum esp_sdr_rate then, const uint32_t *at, unsigned int changes, uint32_t slack, uint64_t at_cycle, uint32_t max_wait_us,
		      esp_sdr_rx_ring_fn_t fn, void *user, struct esp_sdr_rx_ring *ring)
{
	(void)rate, (void)then, (void)at, (void)slack, (void)at_cycle, (void)max_wait_us;
	ring->first = 0;
	for (unsigned int k = 0; k < changes; k++)
		if (fn(user, k, sdr_cycles32() + sdr_us_to_cycles(300))) break;
	return 0;
}

void nr_radio_warm(const struct nr_sib1 *sib)
{
	static const struct nr_dci d = {.cces = 8, .prbs = 9, .symbol = 3, .symbols = 9, .tbs = 240};
	const struct nr_pusch p = {.prb = 10, .prbs = 3, .symbols = 14, .first_pilot = 3, .tbs = 144, .type_b = true};
	const nr_radio_capture_fn own = nr_radio_capture;
	struct nr_dl_slot s = {.start = 80, .tone0 = -288, .first_pilot = 3, .lo_khz = 2000000};
	struct nr_run r = {0};
	struct nr_rar rar;
	uint8_t out[160] = {0};
	size_t counts[3];
	nr_radio_capture = no_capture;
	(void)nr_radio_slot(&s, 1, NR_RA, 0, nr_radio_soft, NULL, &r, out);
	nr_radio_capture = own;
	nr_run_known(&r, &d);
	r.arrived = 14;
	sdr_phy_worker_submit(helper, &r);
	finish(&r, 1);
	sdr_phy_worker_join();
	(void)nr_run_block(&r, 1, out);
	(void)nr_rar_find(out, 30, 0, 106, &rar);
	(void)nr_radio_msg3(&p, out, 1902000, 1900000, 100, counts);
	nr_frame_join();
	if (!sib) return;
	nr_radio_answer = (struct nr_answer){.s = sib, .up_khz = 1900000, .lo_khz = nr_pucch_lo(sib, 1900000)};
	for (unsigned int b = 0; b < 3; b++) nr_radio_answer.bank[b] = esp_sdr_rx_ring_bank(b);
	nr_radio_request();
	nr_frame_join();
}
