/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* PC only: the cell's loop (nr_gnb.c) on a clock that only moves by what each step takes on the chip (measured), with a phone and a core that
 * ask at random: no SSB may be left out. loop_test <seconds> [stranger] */
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <esp_sdr/esp_sdr.h>
#include <esp_sdr/esp_sdr_rx.h>
#include <esp_sdr/esp_sdr_tx.h>

#include "nr_core.h"
#include "nr_gnb.h"
#include "enb_prach.h"

static uint64_t now = 1000000;

static void take(double us) { now += (uint64_t)(us * 240); }
uint64_t sdr_cycles64(void) { return now += 60; }
uint32_t sdr_cycles32(void) { return (uint32_t)now; }
void sdr_sleep_us(uint32_t us) { now += 240ull * us; }
void esp_fill_random(void *p, size_t n) { memset(p, 0, n); }

/* The radio. */
enum { SSB = 1, SIB1, RAR, DATA, ORDER, PG };
static int by[7], what, ssbs, sib1s, late, last_ssb = -20, worst_ssb;
static uint32_t down_slot, up_slot;	/* of the last sending, capture */
static int answers[2], outside;	/* responses to preambles of even, odd frames; not 1 to 10 slots after theirs (38.331: 10 ms) */
static uint32_t heard_slot, rar_slot, block_slot, order_slot, due_k;	/* the last of a kind, and how much later its uplink is */
static uint32_t slot_of(uint64_t t);
int esp_sdr_tx_fire_stream(const size_t counts[3], uint32_t at, esp_sdr_tx_slot_fn_t fn, void *user, struct esp_sdr_tx_stream_stats *st)
{
	(void)st;
	const int32_t wait = (int32_t)(at - (uint32_t)now);
	if (wait <= 480) return late++, by[what]++, -62;
	now += (uint32_t)wait;
	down_slot = slot_of(now);
	if (what == RAR) rar_slot = down_slot, answers[heard_slot / 10 % 2]++, outside += down_slot - heard_slot - 1 > 9;
	*(what == DATA ? &block_slot : what == ORDER ? &order_slot : &(uint32_t){0}) = down_slot;
	if (what == PG && down_slot % 20 != 10) printf("a page in slot %u\n", down_slot), exit(1);
	if (what == SSB) {
		if (down_slot % 20) printf("SSB in slot %u\n", down_slot), exit(1);
		ssbs++;
		if ((int)down_slot - last_ssb > worst_ssb) worst_ssb = (int)down_slot - last_ssb;
		last_ssb = (int)down_slot;
	}
	if (what == SIB1 && (sib1s++, down_slot % 20 != 7)) printf("SIB1 in slot %u\n", down_slot), exit(1);
	uint32_t k = 0;
	do now += counts[k] * 6; while (fn(user, k++, 0) == ESP_SDR_TX_SLOT_PLAY);
	return 0;
}
int esp_sdr_rx_capture_at(enum esp_sdr_rate r, size_t n, struct esp_sdr_rx_burst *b, uint64_t at, uint32_t wait, uint64_t *t0)
{
	static uint32_t words[16384];
	(void)r;
	if (at > now + wait * 240ull) return -22;
	if (at > now) now = at;
	*t0 = now, up_slot = slot_of(now + 240 * 100), now += n * 15;
	*b = (struct esp_sdr_rx_burst){words, n};
	return 0;
}
int esp_sdr_tx_loop_end_on(uint32_t mhz) { (void)mhz; now += 160 * 240; return 0; }
int esp_sdr_tx_loop_begin_on(enum esp_sdr_rate r, uint32_t mhz) { (void)r, (void)mhz; now += 160 * 240; return 0; }
uint32_t *esp_sdr_tx_loop_buf(int b, size_t *w) { static uint32_t banks[3 * 16384] __attribute__((aligned(65536))); *w = 16384; return banks + 16384 * (2 - b); }
void esp_sdr_tx_cpu_own(void) {}
void esp_sdr_tx_loop_end(void) {}
int esp_sdr_rx_set_gain(int g) { (void)g; return 0; }
int esp_sdr_tx_set_gain(int g) { (void)g; return 0; }
void esp_sdr_fastlock_reset(void) {}
void esp_sdr_fastlock_enable(int on) { (void)on; }
void esp_sdr_fastlock_set_settle(uint32_t us) { (void)us; }
int esp_sdr_set_freq(uint32_t mhz) { (void)mhz; return 0; }
int32_t esp_sdr_get_freq_corr_ppb(void) { return -11108; }
int32_t esp_sdr_lo_residual_at_hz(uint32_t mhz) { (void)mhz; return 0; }

/* The physical layer: only its time. The phone: a preamble every now and then until it is connected, then answers and blocks, some lost. */

static int accesses, blocks_ok, orders_ok, wrong;
static bool msg4, loaded;		/* loaded: data always waits for every phone */
static uint32_t asked_at[nr_gnb_phones], unasked;	/* since when a phone asks for uplink; the longest until its order */
#define nr_gnb_begin(t, g, s, m) (void)(t)
#define nr_gnb_ssb(t, sfn) (what = SSB, take(60))
static int block(enum nr_kind k, int k1) { what = k == NR_SI ? SIB1 : k == NR_RA ? RAR : k == NR_TC ? DATA : PG; if (k == NR_TC) due_k = (uint32_t)k1; take(k == NR_TC ? 1600 : 900); return 0; }
#define nr_gnb_block(t, k, rnti, ndi, k1, p, n) block(k, k1)
#define nr_gnb_again(t, s, k) (what = DATA, due_k = (uint32_t)(k), take(520))
#define nr_gnb_order(t, rnti, ndi, row) (ordered(), what = ORDER, due_k = (uint32_t)(row) + 4, take(520))
#define nr_gnb_rar(r, a, row, rnti, out) (due_k = (uint32_t)(row) + 6)
static void ordered(void);
static bool hears(int i);	/* whether the cell takes a request of phone i in this slot */
static int stage(size_t counts[3])
{
	take(what == ORDER ? 600 : 1450), counts[0] = 14292, counts[1] = 3000, counts[2] = 256;
	return 0;
}
#define nr_gnb_stage(t, hz, counts) ((const void *)(t) == &c.sib1 ? what = SIB1 : 0, stage(counts))
static int heard(bool first, float *m)
{
	wrong += up_slot != (first ? rar_slot : order_slot) + due_k;
	const bool ok = rand() % 50 != 0;
	take(ok ? 3700 : 5500), *m = 0.9f;
	return ok ? (first ? 88 : 900) : 0;
}
#define nr_gnb_pusch(g, h, rnti, b, w, out, m) heard((b) == &nr_gnb_msg3, m)
static int answered(float *m)
{
	wrong += up_slot != block_slot + due_k;
	take(2800), *m = 0.9f;
	return rand() % 40 ? 1 : -1;
}
#define nr_gnb_pucch(g, h, r, w, m) answered(m)
/* The largest block each phone can read. blocks: sent first, not read; bytes. */
static const int reads[nr_gnb_phones] = {253, 190, 253};
static int blocks[nr_gnb_phones][2], sum[nr_gnb_phones];
static struct nr_gnb_own own_answer(bool due, int i, int bytes, int copy)
{
	const bool mine = due && up_slot == block_slot + due_k, can = bytes <= reads[i] && rand() % 60;
	wrong += due && !mine && up_slot % 10 != 1;	/* there it also listens for requests */
	take(700);
	if (mine && !copy) blocks[i][0]++, blocks[i][1] += !can, sum[i] += bytes;
	struct nr_gnb_own o = {.answer = can};
	for (int j = 0; j < nr_gnb_phones; j++) if (!(o.request[j] = rand() % 20 ? -1 : 0) && !asked_at[j] && hears(j)) asked_at[j] = up_slot;
	return o;
}
#define nr_gnb_own_pucch(g, h, w) own_answer(c.step == ANSWER, (int)(c.u - c.ue), c.bytes, c.copy)
#define enb_prach_init(d, cfg) 0
#define enb_prach_free(d) (void)(d)
#define nr_gnb_prach(g, hz, late, cfg) (void)(cfg)
#define nr_front_init() (void)0
#define nr_front_level(s, w, n) (void)(s)
static uint32_t searched[2], unheard[2];	/* even and odd frames: the last search for preambles, the longest time without one */
static int preambles(struct enb_prach_det *d) { const int odd = up_slot / 10 % 2; if (up_slot - searched[odd] > unheard[odd]) unheard[odd] = up_slot - searched[odd]; searched[odd] = up_slot; take(1800); *d = (struct enb_prach_det){.metric = 10000}; if (rand() % 30) return 0; accesses++, heard_slot = up_slot; return 1; }
#define nr_gnb_prach_front(d, w, n, s) 0
#define nr_gnb_near(g, d) (void)(d)
#define enb_prach_find(d, det, max) preambles(det)

/* The cores, one a phone: each lives 9 s. */
static uint32_t since[nr_gnb_phones], turn[nr_gnb_phones], longest;
static int more[nr_gnb_phones], full, at_once, pages;
static struct nr_core cores[nr_gnb_phones];
const uint8_t nr_gnb_shift[nr_gnb_phones] = {6, 3, 9};
static int served(const struct nr_core *k, uint32_t t) { const int i = (int)(k - cores); if (t - turn[i] > longest) longest = t - turn[i]; turn[i] = t; return i; }
int nr_core_access(struct nr_core *k, unsigned n, const uint8_t *mac, size_t size, uint16_t rnti, uint32_t t, struct nr_core **which)
{
	(void)mac, (void)size, (void)rnti;
	int i = 0, live = 0;
	take(100);
	for (unsigned j = 0; j < n; j++) live += k[j].state == NR_CORE_ACTIVE;
	if (live && rand() % 3 == 0) {
		while (k[i].state != NR_CORE_ACTIVE) i++;
		return *which = &k[i], more[i] = 1, NR_MSG3_CRNTI;
	}
	while (i < (int)n && k[i].state != NR_CORE_FREE) i++;
	if (i == (int)n) return full++, 0;
	if (live + 1 > at_once) at_once = live + 1;
	return *which = &k[i], since[i] = turn[i] = t, asked_at[i] = 0, more[i] = 2, k[i].state = NR_CORE_ACTIVE, NR_MSG3_REQUEST;
}
int nr_core_msg4(struct nr_core *k, uint8_t *mac, size_t n) { (void)k, (void)mac, (void)n; msg4 = true; return 22; }
int nr_core_ul(struct nr_core *k, const uint8_t *mac, size_t n, uint32_t t, const uint8_t r[16]) { (void)mac, (void)n, (void)t, (void)r; orders_ok++; take(rand() % 5 ? 300 : 3700); more[k - cores] = rand() % 3 == 0 ? 2 : 0; return 0; }
int nr_core_dl(struct nr_core *k, uint8_t *mac, size_t n, uint32_t t) { const int i = (int)(k - cores); (void)mac, (void)n, (void)t; if (!loaded && rand() % 8) return 0; blocks_ok++, more[i] |= rand() & 1; take(200); return 40; }
size_t nr_core_waiting(const struct nr_core *k) { (void)k; return 400; }
bool nr_core_grant(const struct nr_core *k) { return more[k - cores] > 0; }
static uint32_t stranger = UINT32_MAX;	/* from this slot on every phone turns out to be one */
void nr_core_tick(struct nr_core *k, uint32_t t) { served(k, t); k->more = more[k - cores] > 0; if (t > since[k - cores] + 9000) k->state = NR_CORE_FREE, k->strangers = t > stranger; }
int nr_core_page(struct nr_core *k, uint32_t frame, uint8_t out[8]) { (void)k; if (!(frame & 1)) exit(printf("asked for frame %u\n", frame)); memset(out, 0, 8); if (rand() % 40) return 0; return pages++, 8; }

int sdr_console_printf(const char *f, ...) { (void)f; return 0; }
#include "../nr_gnb.c"
static bool hears(int i) { return up_slot % 10 == nr_gnb_prach_slot && own(&c.ue[i], up_slot) && !c.ue[i].orders; }
static void ordered(void) { const int i = (int)(c.u - c.ue); if (asked_at[i] && down_slot - asked_at[i] > unasked) unasked = down_slot - asked_at[i]; asked_at[i] = 0; }

static uint32_t slot_of(uint64_t t)
{
	const uint32_t n = (uint32_t)((t - c.t0 + 24000) / 240000);
	uint32_t m = n;
	while (slot_at(m) + 24000 < t) m++;
	return m;
}

int main(int n, char **v)
{
	static struct nr_gnb g;
	const uint32_t s = n > 1 ? (uint32_t)atoi(v[1]) : 60;
	loaded = n > 2 && !strcmp(v[2], "load");
	if (n > 2 && !loaded) stranger = 20000;
	const int rc = nr_gnb_init(&g, 1, 52, "99970") ? 1 : nr_gnb_run(&g, cores, 17, 20, s, NULL);
	if (stranger < UINT32_MAX) return printf("loop, a stranger from second 20 on: ends with %d in slot %u\n", rc, down_slot), rc != -ECONNREFUSED || down_slot > 30000;
	if (rc) return 2;
	if (loaded) return printf("loop, data always waiting: %d blocks, %d orders answered, longest from a request to its order %u slots, sent late %d\n", blocks_ok, orders_ok, unasked, late), unasked > 400 || late;
	printf("loop, %u s: SSB %d (longest gap %d slots), SIB1 %d of %u; %d accesses, %u connected, %d at once, %d without a place, longest wait for a turn %u slots, %d blocks, %d orders answered, pages %d of %d; "
	       "sent late %d, wrong slot %d, missed %u; responses %d to even frames, %d to odd, %d outside the window; longest without a search: %u slots even, %u odd\n",
	       s, ssbs, worst_ssb, sib1s, 50 * s, accesses, (unsigned)c.n.connected, at_once, full, longest, blocks_ok, orders_ok, (int)c.n.pages, pages, late, wrong, (unsigned)c.n.missed, answers[0], answers[1], outside, unheard[0], unheard[1]);
	int bad = 0;
	for (int i = 0; i < nr_gnb_phones; i++) {
		const int n1 = blocks[i][0], mean = sum[i] / n1;
		printf("  phone %d reads %d bytes: %d blocks, mean %d bytes, not read %.1f %%\n", i, reads[i], n1, mean, 100. * blocks[i][1] / n1);
		bad += mean <= 133 || mean > reads[i] || blocks[i][1] * 100 > 8 * n1;	/* 133: where every phone starts */
	}
	return bad || worst_ssb > 20 || c.n.no_ssb || wrong || outside || late || !answers[1] || unheard[0] > 1000 || unheard[1] > 1000 || longest > 300;
}
