/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The cell on the air: one loop, one thing at a time. Slots count from the start (slot 0 of frame 0). The SSB is never left out: what a
 * phone needs is planned around it, and around SIB1 if it can wait; listening for preambles fills what is left. */
#include <errno.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "esp_random.h"

#include <esp_sdr/esp_sdr.h>
#include <esp_sdr/esp_sdr_rx.h>
#include <esp_sdr/esp_sdr_tx.h>

#include "enb_prach.h"
#include "nr_core.h"
#include "nr_gnb.h"
#include "nr_ul.h"
#include "sdr_os.h"

#define P sdr_console_printf
enum { copies = 4, period = 200, block_most = 253, block_start = 133 };	/* bytes: 2024 bits is what the encoder makes */
/* Tenths of a slot a thing takes: before its slot starts (measured: 5 symbols 1.4 ms, coding a new block 1.6 more, a turn of the radio
 * 0.3), and from there on (what it sends; a capture and what is read from it). */
enum { lead_ssb = 17, lead_sib1 = 17, lead_block = 42, lead_response = 27, lead_again = 24, lead_order = 17, lead_listen = 5,
       air = 5, search = 32, msg3_time = 66, answer_time = 42, uplink_time = 84, core_most = 56,
       own_time = 22, request_time = 8 };	/* the phone's own PUCCH: its answer; a request in a slot listened to for preambles */
enum { settle_slots = 12 };	/* from Msg4's answer until the phone uses its own settings (38.331: 10 ms) */
static const float early_us = 20.0f, trigger_us = 7.5f;	/* a capture starts before its slot; from the trigger to the first sample (4G cell) */
/* Where an uplink slot starts in ours: our way out and in (4G cell: 8.3 us) less the 13 us a phone is early (n-TimingAdvanceOffset 25600). */
static const float uplink_us = 8.3f - 13.0f;

enum step { IDLE, RESPONSE, MSG3, BLOCK, ANSWER, GRANT, UPLINK, PAGE };
/* What the radio keeps of a connection. */
struct ue {
	struct nr_core *core;
	bool live;		/* Msg4 answered: the core has the connection */
	bool asked;		/* a scheduling request came, no block since */
	bool served;		/* the last step was a block down: who asks or has more is next */
	bool ndi_down, ndi_up;
	uint32_t own_from;	/* its own settings hold from this slot on */
	uint16_t rnti;
	int orders;		/* how often the last one went out without a block back */
	float late_us;		/* how late its uplink comes after the timing advance */
	uint8_t most;		/* its largest block, learnt from its answers */
};
static struct {
	const struct nr_gnb *g;
	struct nr_core *cores;
	struct ue ue[nr_gnb_phones], *u;	/* one a core; the one that step is for */
	struct ue *up_of;	/* whose block waits in up */
	bool stranger;		/* a device with none of our cards was refused: the cell ends */
	uint32_t asked_page;	/* the last frame the core was asked about */
	uint64_t t0;
	int64_t slip;		/* cycles a million slots are longer: the crystal's error */
	struct enb_prach det;
	cplxf *mem;		/* the tones of a slot on its way out */
	struct nr_gnb_slot sib1;	/* the one slot that never changes */
	struct nr_gnb_slot down;	/* the phone's block, for its repeats */
	float down_hz, up_hz;	/* what the radio's oscillator is off at either frequency */
	enum step step;		/* one phone's at a time */
	uint32_t slot, opened;	/* of step, 0: to be planned; of the preamble */
	int gap;		/* slots from step's sending to its listening */
	uint16_t tc_rnti;	/* of a response */
	int rapid, advance, copy, bytes;
	uint32_t next_ssb, next_sib1, heard;	/* the next ones to go out; the last slot listened to for preambles */
	float tc_late_us;	/* late_us of an access still open */
	uint8_t block[block_most + 1], up[134];	/* what goes down; what came up and waits for the core */
	int up_bytes;
	struct { uint32_t preambles, connected, blocks, repeats, lost, pages, missed, late, no_ssb, no_sib1; } n;
} c;

static uint64_t slot_at(uint32_t n) { return c.t0 + (uint64_t)n * 240000U + (uint64_t)((int64_t)n * c.slip / 1000000); }
/* Now, in tenths of a slot since slot 0. */
static int32_t tenths(void)
{
	const uint64_t t = sdr_cycles64();
	uint32_t n = t > c.t0 ? (uint32_t)((t - c.t0) / 240000U) : 0;
	while (n && slot_at(n) > t) n--;
	while (slot_at(n + 1) <= t) n++;
	return t < c.t0 ? -(int32_t)((c.t0 - t) / 24000U) : (int32_t)(10U * n + (uint32_t)(t - slot_at(n)) / 24000U);
}

/* Whether [from, to) leaves [w0, w1) of every period free. */
static bool beside(int32_t from, int32_t to, int32_t w0, int32_t w1)
{
	return ((from - w1) % period + period) % period + to - from <= period - (w1 - w0);
}
static bool possible(int32_t from, int32_t to, bool sib1)
{
	const int32_t s = 10 * nr_gnb_sib1_slot;
	return beside(from, to, -lead_ssb, air) && (!sib1 || beside(from, to, s - lead_sib1, s + air));
}

/* The next slot to send in, lead tenths of work before it, and to listen g0 to g1 slots later (into c.gap) with `after` tenths of work
 * from there on: beside the SSB always, beside SIB1 too unless that takes more than a period or goes past slot last. 0: none. */
static uint32_t plan(int lead, int g0, int g1, int after, uint32_t last)
{
	const uint32_t first = (uint32_t)(tenths() + lead + 10) / 10U;
	for (int sib1 = 1; sib1 >= 0; sib1--)
		for (uint32_t n = first; n < first + 21U && n <= last; n++)
			for (int g = g0; g <= g1; g++) {
				const int32_t at = 10 * (int32_t)n, then = at + 10 * g;
				if (!possible(at - lead, at + air, sib1) || !possible(then - lead_listen, then + after, sib1)) continue;
				c.gap = g;
				return n;
			}
	return 0;
}

/* Whether the next bank holds anything. A bank armed late stays silent and is counted: played late it would shift its symbols unseen. */
static enum esp_sdr_tx_slot next_bank(void *user, uint32_t k, uint32_t deadline)
{
	const size_t *counts = user;
	(void)deadline;
	return k < 2 && counts[k + 1] > ESP_SDR_SAMPLES_MIN ? ESP_SDR_TX_SLOT_PLAY : ESP_SDR_TX_SLOT_STOP;
}

/* Builds and fires. */
static int send(struct nr_gnb_slot *t, uint32_t n)
{
	size_t counts[3];
	esp_sdr_tx_cpu_own();
	int rc = nr_gnb_stage(t, -c.down_hz, counts);
	struct esp_sdr_tx_stream_stats played = {0};
	if (rc == 0) rc = esp_sdr_tx_fire_stream(counts, (uint32_t)slot_at(n), next_bank, counts, &played);
	c.n.late += played.late;
	c.n.missed += rc != 0;
	return rc;
}

/* Slot n of the uplink into bank 0; the radio is back on the downlink afterwards, banks 1 and 2 are free. */
static int listen(uint32_t n, float late_us, struct nr_gnb_heard *h)
{
	struct esp_sdr_rx_burst b;
	uint64_t t0;
	if (sdr_cycles64() + sdr_us_to_cycles(200) > slot_at(n)) return c.n.missed++, -ETIME;	/* too late to turn the radio */
	while (sdr_cycles64() + sdr_us_to_cycles(500) < slot_at(n)) {}	/* the capture call waits with interrupts off */
	(void)esp_sdr_tx_loop_end_on(NR_GNB_UL_MHZ);
	const int rc = esp_sdr_rx_capture_at(ESP_SDR_RATE_16MSPS, ESP_SDR_SAMPLES_MAX, &b, slot_at(n) - sdr_us_to_cycles((uint32_t)early_us), 3000, &t0);
	(void)esp_sdr_tx_loop_begin_on(ESP_SDR_RATE_40MSPS, NR_GNB_DL_MHZ);
	esp_sdr_tx_cpu_own();
	if (rc) return c.n.missed++, rc;
	*h = (struct nr_gnb_heard){.words = b.words, .count = (int)b.count, .slot = (int)(n % 10U), .hz = -c.up_hz,
				   .start = 16.0f * (late_us - trigger_us - (float)(int64_t)(t0 - slot_at(n)) / (float)SDR_CYCLES_PER_US)};
	return 0;
}

static struct nr_gnb_work *work(void)
{
	size_t words;
	return (struct nr_gnb_work *)esp_sdr_tx_loop_buf(2, &words);	/* bank 2, and bank 1 right behind it */
}

static bool own(const struct ue *u, uint32_t n) { return u->live && n >= u->own_from; }
static bool any_own(uint32_t n)
{
	bool any = false;
	for (int i = 0; i < nr_gnb_phones; i++) any |= own(&c.ue[i], n);
	return any;
}
/* Everybody's scheduling requests in a slot. */
static void requests(const struct nr_gnb_own *o, uint32_t n)
{
	for (int i = 0; i < nr_gnb_phones; i++) if (o->request[i] >= 0 && own(&c.ue[i], n)) c.ue[i].asked = true;
}

/* A slot in which preambles and scheduling requests may come. With a connected phone the cell searches for preambles 30, 50 ... slots after the last
 * search: even and odd frames in turn, as a phone may keep to one kind. */
static bool searches(uint32_t n) { return !any_own(n) || (n - c.heard > 10U && (n - c.heard) % 20U == 10U); }
/* In an odd frame the response must be out before the next SSB: that search has no time for requests, which come again. */
static bool asks(uint32_t n) { return any_own(n) && !(searches(n) && n / 10U % 2U); }
static int hearing_time(uint32_t n) { return (asks(n) ? request_time : 0) + (searches(n) ? search : 12); }
static void preamble(uint32_t n)
{
	struct nr_gnb_heard h;
	struct enb_prach_det d;
	struct nr_dl_slot level;
	if (listen(n, uplink_us, &h)) return;
	if (asks(n)) {
		struct nr_gnb_heard late = h;
		const struct ue *u = c.ue;
		while (!own(u, n)) u++;
		late.start += 16.0f * u->late_us;	/* the first one's; another's 1 us beside it costs a tenth */
		const struct nr_gnb_own o = nr_gnb_own_pucch(c.g, &late, work());
		requests(&o, n);
	}
	if (!searches(n)) return;
	nr_front_level(&level, h.words, 4096);
	c.det.dc_i = (int)(16.0f * level.dc_i), c.det.dc_q = (int)(16.0f * level.dc_q);
	const int found = nr_gnb_prach_front(&c.det, (uint32_t *)h.words, h.count, h.start) ? 0 : enb_prach_find(&c.det, &d, 1);
	c.heard = n;
	if (found < 1 && c.step == IDLE && n / 10U % 2U) {	/* a response in vain: when one is due its code must be in the cache */
		struct nr_gnb_slot t;
		uint8_t none[8] = {0};
		nr_gnb_begin(&t, c.g, 0, c.mem);
		(void)nr_gnb_block(&t, NR_RA, 0, false, 1, none, sizeof(none));
	}
	if (found > 0) nr_gnb_near(c.g, &d);
	if (found < 1 || d.metric < 400.0f /* noise alone: 30; our phones on the cable: over 10000; the rest is not for us */ || (c.step != IDLE && c.step != GRANT) || (int)d.rapid >= c.g->sib.preambles) return;
	c.n.preambles++;
	c.step = RESPONSE, c.slot = 0, c.opened = n;
	c.rapid = (int)d.rapid, c.advance = (int)d.ta, c.tc_late_us = (float)(d.delay_us - d.ta * ENB_PRACH_TA_US);
	P("prach: slot %lu preamble %u metric %.0f, %.2f us late, advance %u, %.0f Hz\n", (unsigned long)n, d.rapid, (double)d.metric, d.delay_us, d.ta, (double)d.cfo_hz);
}

/* An access or a connection ends; an access that fails leaves a connection alone. */
static void idle(const char *why)
{
	P("phone: %s in slot %lu, %lu slots after its preamble\n", why, (unsigned long)c.slot, (unsigned long)(c.slot - c.opened));
	c.step = IDLE;
}

/* The phone's step for slot n. */
static void phone(uint32_t n)
{
	struct nr_gnb_slot t;
	struct nr_gnb_heard h;
	uint8_t out[128];	/* nr_gnb_orders: 116 bytes and 2 */
	float metric = 0;
	c.slot = n;
	if (c.step == RESPONSE) {
		uint8_t rar[8];
		c.tc_rnti = c.tc_rnti < 0x4601 || c.tc_rnti > 0x4fff ? 0x4601 : c.tc_rnti + 1;
		nr_gnb_rar(c.rapid, c.advance, c.gap - 2 - nr_gnb_k2, c.tc_rnti, rar);
		nr_gnb_begin(&t, c.g, (int)(n % 10U), c.mem);
		c.slot = 0;		/* missed: another slot */
		if (!nr_gnb_block(&t, NR_RA, 1 + 14 * nr_gnb_prach_slot, false, 1, rar, sizeof(rar)) && !send(&t, n)) c.step = MSG3, c.slot = n + (uint32_t)c.gap;
	} else if (c.step == MSG3) {
		const int bits = listen(n, uplink_us + c.tc_late_us, &h) ? 0 : nr_gnb_pusch(c.g, &h, c.tc_rnti, &nr_gnb_msg3, work(), out, &metric);
		P("msg3: slot %lu, pilots %.2f, %d bits\n", (unsigned long)n, (double)metric, bits);
		if (!bits) return idle(metric < 0.25f ? "no Msg3 heard" : "Msg3 heard but not read");
		struct nr_core *core = NULL;
		const int what = nr_core_access(c.cores, nr_gnb_phones, out, (size_t)bits / 8, c.tc_rnti, n, &core);
		struct ue *const u = core ? &c.ue[core - c.cores] : NULL;
		if (u) u->late_us = c.tc_late_us;
		c.step = IDLE;
		if (what == NR_MSG3_CRNTI) return;	/* our phone asks for an uplink order: that order settles the contention (38.321 5.1.5) */
		c.bytes = what == NR_MSG3_REQUEST ? nr_core_msg4(core, NULL, 0) : 0;
		if (c.bytes <= 0 || c.bytes > block_most || nr_core_msg4(core, c.block, (size_t)c.bytes) <= 0) return idle("no request in Msg3");
		if (c.up_of == u) c.up_bytes = 0;	/* of the connection before */
		c.u = u, u->live = false, u->rnti = c.tc_rnti, u->ndi_down = true;
		c.copy = 0, c.step = BLOCK, c.slot = 0;
	} else if (c.step == BLOCK) {
		/* A repeat is the same version again: only the control channel and the pilots are new. */
		if (c.copy) {
			nr_gnb_again(&c.down, (int)(n % 10U), c.gap);
		} else {
			nr_gnb_begin(&c.down, c.g, (int)(n % 10U), c.mem);
			c.down.own = own(c.u, n);
			if (nr_gnb_block(&c.down, NR_TC, c.u->rnti, c.u->ndi_down, c.gap, c.block, c.bytes)) return idle("block does not fit");
		}
		c.slot = 0;		/* missed: another slot */
		if (!send(&c.down, n)) c.n.blocks++, c.n.repeats += c.copy > 0, c.step = ANSWER, c.slot = n + (uint32_t)c.gap;
	} else if (c.step == ANSWER) {
		int yes = -1;
		const bool heard = !listen(n, uplink_us + c.u->late_us, &h);
		if (heard && c.down.own) {
			const struct nr_gnb_own o = nr_gnb_own_pucch(c.g, &h, work());
			const int mine = o.request[c.u - c.ue];
			const bool slot = n % 10U == nr_gnb_prach_slot;
			yes = slot && mine >= 0 ? mine : o.answer;	/* with a request the answer comes on its resource */
			if (slot) requests(&o, n);
		} else if (heard) {
			yes = nr_gnb_pucch(c.g, &h, nr_pucch_resource(0, 8, 0), work(), &metric);
		}
		if (c.down.own && !c.copy) {	/* a "no": smaller blocks; full ones well: larger */
			uint8_t *const most = &c.u->most;
			if (!yes && *most > 60) *most -= *most / 4;
			if (yes > 0 && c.bytes == *most) *most = *most + 4 < block_most ? *most + 4 : block_most;
		}
		const bool again = yes <= 0 && ++c.copy < copies;
		c.step = again ? BLOCK : IDLE;
		if (again) return (void)(c.slot = 0);
		c.n.lost += yes <= 0;
		if (yes <= 0 && !c.u->live) idle("Msg4 never answered");
		else if (!c.u->live) {
			c.u->live = true, c.u->asked = false, c.u->ndi_up = false, c.u->orders = 0, c.u->own_from = n + settle_slots, c.n.connected++;
			c.u->most = block_start;
			P("phone: %d connected in slot %lu, %lu slots after its preamble\n", (int)(c.u - c.ue), (unsigned long)n, (unsigned long)(n - c.opened));
		}
	} else if (c.step == UPLINK) {
		const int bits = listen(n, uplink_us + c.u->late_us, &h) ? 0 : nr_gnb_pusch(c.g, &h, c.u->rnti, &nr_gnb_orders, work(), out, &metric);
		c.step = IDLE;
		if (bits || c.u->orders > 2) c.u->asked = false;
		if (bits) c.u->orders = 0, c.up_of = c.u, c.up_bytes = bits / 8, memcpy(c.up, out, (size_t)c.up_bytes);
	} else if (c.step == PAGE) {
		nr_gnb_begin(&t, c.g, (int)(n % 10U), c.mem);
		c.step = IDLE;
		if (!nr_gnb_block(&t, NR_PG, 0xfffe, false, 1, c.block, c.bytes) && !send(&t, n)) c.n.pages++;
	}
}

/* What a core says of itself when its state changes: what is in use, not what was asked for; both know NIA2 only. */
static void tell(const struct ue *u, uint8_t before, uint32_t n)
{
	const struct nr_core *core = u->core;
	if (core->state == before) return;
	P("core: %d state %u in slot %lu\n", (int)(u - c.ue), core->state, (unsigned long)n);
	if (core->state != NR_CORE_ACTIVE) return;
	const struct nr_nas_sec *k = &core->subs[core->who].nas;
	const struct nr_link *l = &core->link;
	P("keys: NAS cipher %d integrity %d, radio cipher %d down %d up integrity %d\n", k->on ? k->nea : 0, k->on ? 2 : 0, l->cipher_tx ? l->nea : 0, l->cipher_rx ? l->nea : 0,
	  l->secure ? 2 : 0);
}

/* No step for anybody: the next one, of the phones in turn. */
static void next_step(uint32_t n)
{
	if (c.up_bytes) {
		uint8_t dice[16];
		const uint8_t before = c.up_of->core->state;
		esp_fill_random(dice, sizeof(dice));
		const int rc = nr_core_ul(c.up_of->core, c.up, (size_t)c.up_bytes, n, dice);
		if (rc) P("core: %d says %d in state %u\n", (int)(c.up_of - c.ue), rc, before);
		c.up_bytes = 0;
		tell(c.up_of, before, n);
	}
	const int last = (int)(c.u - c.ue);
	for (int k = 1; k <= nr_gnb_phones && c.step == IDLE; k++) {
		struct ue *const u = &c.ue[(last + k) % nr_gnb_phones];
		if (!u->live) continue;
		const uint8_t before = u->core->state;
		nr_core_tick(u->core, n);
		if (!nr_core_live(u->core)) {
			tell(u, before, n);
			c.slot = n, u->live = false;
			idle("released");
			if (!u->core->strangers) P("phone: card %u, asked for texts %d, for calls %u; blocks up to %u bytes\n", u->core->who, u->core->subs[u->core->who].texts, u->core->ims, u->most);
			c.stranger |= u->core->strangers > 0;
			continue;
		}
		if (!own(u, n)) continue;	/* it changes its settings: later */
		size_t size = nr_core_waiting(u->core) + 16;
		if (size > u->most) size = u->most;
		c.bytes = !(u->served && (u->asked || u->core->more)) && nr_core_dl(u->core, c.block, size, n) > 0 ? (int)size : 0;
		if (c.bytes) c.u = u, c.step = BLOCK, c.slot = 0, c.copy = 0, u->ndi_down = !u->ndi_down, u->served = true;
		else if (u->asked || nr_core_grant(u->core)) c.u = u, c.step = GRANT, c.slot = 0, u->served = false;
		tell(u, before, n);
	}
}

static void order(uint32_t n)
{
	struct nr_gnb_slot t;
	nr_gnb_begin(&t, c.g, (int)(n % 10U), c.mem);
	t.own = own(c.u, n);
	if (!c.u->orders || c.u->orders > 3) c.u->ndi_up = !c.u->ndi_up, c.u->orders = 0;	/* else the same block again */
	nr_gnb_order(&t, c.u->rnti, c.u->ndi_up, c.gap - nr_gnb_k2);
	c.slot = 0;		/* missed: another slot */
	if (send(&t, n)) return;
	c.u->orders++;
	c.step = UPLINK, c.slot = n + (uint32_t)c.gap;
}

int nr_gnb_run(const struct nr_gnb *g, struct nr_core *cores, int gain, int rx_gain, uint32_t seconds, void (*poll)(void))
{
	struct enb_prach_cfg pc;
	size_t words;
	memset(&c, 0, sizeof(c));
	c.g = g, c.cores = cores, c.u = c.ue;
	for (int i = 0; i < nr_gnb_phones; i++) {
		cores[i].group = (uint8_t)(g->own0 / 6), cores[i].shift = (uint8_t)nr_gnb_shift[i];	/* the phones' own settings, nr_rrc_setup() */
		c.ue[i].core = &cores[i];
	}
	c.down_hz = (float)esp_sdr_lo_residual_at_hz(NR_GNB_DL_MHZ), c.up_hz = (float)esp_sdr_lo_residual_at_hz(NR_GNB_UL_MHZ);
	nr_gnb_prach(g, -c.up_hz, 0, &pc);
	c.mem = aligned_alloc(16, nr_gnb_tones * sizeof(cplxf));
	cplxf *kept = aligned_alloc(16, nr_gnb_tones * sizeof(cplxf));
	if (!c.mem || !kept || enb_prach_init(&c.det, &pc)) return -ENOMEM;
	nr_front_init();
	nr_gnb_begin(&c.sib1, g, nr_gnb_sib1_slot, kept);
	if (nr_gnb_block(&c.sib1, NR_SI, 0xffff, false, 1, g->sib1, g->sib1_bytes)) return -EINVAL;
	int rc = esp_sdr_rx_set_gain(rx_gain);
	if (rc == 0) rc = esp_sdr_tx_set_gain(gain);
	esp_sdr_fastlock_reset();
	esp_sdr_fastlock_enable(1);
	esp_sdr_fastlock_set_settle(20);	/* as the 4G cell */
	(void)esp_sdr_set_freq(NR_GNB_UL_MHZ);
	if (rc == 0) rc = esp_sdr_tx_loop_begin_on(ESP_SDR_RATE_40MSPS, NR_GNB_DL_MHZ);
	if (rc) return rc;
	const char *a = (const char *)esp_sdr_tx_loop_buf(1, &words), *b = (const char *)esp_sdr_tx_loop_buf(2, &words);
	if (a - b != 0x10000) return -EFAULT;	/* work() needs them side by side */
	c.slip = 240LL * esp_sdr_get_freq_corr_ppb();	/* 240000 cycles a slot x 1e6 slots x ppb / 1e9 */
	struct nr_gnb_slot warm;	/* the first SSB would be late with its code still in the flash */
	size_t counts[3];
	nr_gnb_begin(&warm, g, 0, c.mem);
	nr_gnb_ssb(&warm, 0);
	esp_sdr_tx_cpu_own();
	(void)nr_gnb_stage(&warm, 0, counts);
	c.t0 = sdr_cycles64() + sdr_us_to_cycles(20000);
	c.next_sib1 = nr_gnb_sib1_slot;
	uint32_t report = 5000;
	for (;;) {
		int32_t now = tenths();
		const uint32_t n = now > 0 ? (uint32_t)now / 10U : 0;
		if (n > 1000U * seconds || c.stranger) break;
		if (n > report) {
			const uint32_t v[10] = {c.n.preambles, c.n.connected, c.n.blocks, c.n.repeats, c.n.lost, c.n.pages, c.n.no_ssb, c.n.no_sib1, c.n.missed, c.n.late};
			P("nr_gnb: %lu s: preambles %lu, connected %lu | blocks %lu, repeated %lu, lost %lu, pages %lu | left out: SSB %lu, SIB1 %lu; missed %lu, late banks %lu\n",
			  (unsigned long)(n / 1000U), v[0], v[1], v[2], v[3], v[4], v[5], v[6], v[7], v[8], v[9]);
			report += 5000;
		}
		/* The connected phones' next step; at least every 40 slots the cell listens for others. */
		bool any_live = false;
		for (int i = 0; i < nr_gnb_phones; i++) any_live |= c.ue[i].live;
		if (any_live && c.step == IDLE && n < c.heard + 40U && 10 * (int32_t)c.next_ssb - lead_ssb > now + core_most) {	/* the core takes up to 3.5 ms, its lines in the log come on top */
			next_step(n);
			now = tenths();
		}
		/* A sleeping phone's message goes out in slot 0 of an odd frame: the core knows in which. */
		const uint32_t frame = (uint32_t)(now + lead_block + 20) / 200U * 2U + 1U;
		if (c.step == IDLE && frame != c.asked_page && 100 * (int32_t)frame - lead_block > now) {
			c.asked_page = frame;
			if (nr_core_page(cores, frame, c.block) == 8) c.step = PAGE, c.bytes = 8, c.slot = 10U * frame;
		}
		while (10 * (int32_t)c.next_ssb - lead_ssb + 2 < now) c.next_ssb += 20, c.n.no_ssb++;
		while (10 * (int32_t)c.next_sib1 - lead_sib1 + 2 < now) c.next_sib1 += 20, c.n.no_sib1++;
		const int32_t ssb = 10 * (int32_t)c.next_ssb - lead_ssb;
		int32_t sib1 = 10 * (int32_t)c.next_sib1 - lead_sib1, due = INT32_MAX;
		if (c.step == GRANT || c.step == RESPONSE || c.step == BLOCK || c.step == PAGE) {
			const int lead = c.step == GRANT ? lead_order : c.step == RESPONSE ? lead_response : c.step == BLOCK && c.copy ? lead_again : lead_block;
			if (!c.slot) c.slot = c.step == GRANT ? plan(lead, nr_gnb_k2 + 2 /* our phone needs the time */, nr_gnb_k2 + nr_gnb_k2_rows - 1, uplink_time, UINT32_MAX) : c.step == BLOCK ? plan(lead, own(c.u, n) ? 5 : 6, 8, own(c.u, n) ? own_time : answer_time, UINT32_MAX) :
						      plan(lead, 2 + nr_gnb_k2, 2 + nr_gnb_k2 + nr_gnb_k2_rows - 1, msg3_time, c.opened + nr_gnb_window);
			if (!c.slot) {
				idle("no time for the response");
				continue;
			}
			due = 10 * (int32_t)c.slot - lead;
		} else if (c.step != IDLE) {
			due = 10 * (int32_t)c.slot - lead_listen;
		}
		/* SIB1, and the first listening for preambles that is over before anything else begins. */
		if (sib1 < due && sib1 + lead_sib1 + air > due) sib1 = INT32_MAX;
		const int32_t first = due < ssb ? due : ssb;
		int32_t prach = ((now + lead_listen + 10 * (9 - nr_gnb_prach_slot) + 9) / 100) * 100 + 10 * nr_gnb_prach_slot - lead_listen;
		if (prach + lead_listen + hearing_time((uint32_t)(prach + lead_listen) / 10U) > (sib1 < first ? sib1 : first)) prach = INT32_MAX;
		int32_t start = first < sib1 ? first : sib1;
		if (prach < start) start = prach;
		if (start > now + 12) {
			if (poll) poll();
			sdr_sleep_us(1000);	/* the other tasks of this core */
			continue;
		}
		while (tenths() < start) {}
		if (start == due) {
			if (c.step == GRANT) order(c.slot);
			else phone(c.slot);
		} else if (start == ssb) {
			struct nr_gnb_slot t;
			nr_gnb_begin(&t, g, 0, c.mem);
			nr_gnb_ssb(&t, (int)(c.next_ssb / 10U % 1024U));
			c.n.no_ssb += send(&t, c.next_ssb) != 0;
			c.next_ssb += 20;
		} else if (start == sib1) {
			c.n.no_sib1 += send(&c.sib1, c.next_sib1) != 0;
			c.next_sib1 += 20;
		} else {
			preamble((uint32_t)(prach + lead_listen) / 10U);
		}
	}
	esp_sdr_tx_loop_end();
	free(c.mem);
	free(c.sib1.mem);
	enb_prach_free(&c.det);
	return c.stranger ? -ECONNREFUSED : 0;
}
