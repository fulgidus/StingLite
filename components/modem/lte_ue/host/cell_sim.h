/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* What phone10_sim.c and mhz20_sim.c share: simulated time, the cell with 8 ms HARQ and the tower's core behind it, the
 * radio and the broadcast. Each program adds its phone's decoders, its cells and its main. */
#include <errno.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/wait.h>
#include <unistd.h>

#include "enb_msg4.h"
#include "enb_sib2.h"
#include "lte_ue_priv.h"
#include "tower_conn.h"

enum { LAT = 1800, MS = 240000, RNTI = 0x100, NAIR = 4096, NO = -1 };

static struct config {
	const char *name;
	bool tower;
	int ppb, stored;	/* the crystal, and its stored correction */
	unsigned si_window;	/* ms */
	int sr_hold;		/* M4_SR_HOLD */
	double cost;		/* decode times, 1: as measured */
	unsigned loss;		/* % of the blocks each way */
	unsigned min_ok;	/* % of the runs with an answer (normal: attached) */
	unsigned grant;		/* the tower's grant in bytes, 0: 173 */
	unsigned up_loss;	/* mhz20: % more of the uplink lost: a phone that hears well and is heard badly */
	unsigned pin;		/* mhz20: the cell number the phone is pinned to, 0: none */
	bool hidden;		/* mhz20: the search sees a stronger neighbour with the same PSS root only */
	unsigned vanish;	/* mhz20: the cell is gone this long (ms) after the first link's start, for good */
	bool release;		/* phone10: the cell releases the first link after three answers; then a second link */
	bool no_order;		/* mhz20: requests go unheard once the timer has run out, and no PDCCH order says so */
	unsigned slip;		/* mhz20: the cell's clock steps by 5 us this often (ms, +-50 %): out of the phone's reach but for a new sync */
	unsigned moves;		/* mhz20: this long (ms) after a link's start the cell moves its preambles; and the phone must re-join */
	bool asks;		/* mhz20: a Reconfiguration moves the requests' place and sets CQI mode 3-1; then every 330 ms the cell wants a
				 * report and grants nothing else until it has one */
	bool shy;		/* mhz20: no uplink grant beside the timing commands (the phone re-joins every ~2 s); an unanswered poll is no end */
	bool deaf_signin;	/* mhz20: the timer runs out during the sign-in too, after one uplink block in ten: silence until a knock */
	unsigned false_ack;	/* mhz20: % of the uplink's data blocks the cell acknowledges and does not have */
	unsigned noisy;		/* mhz20: % of the control captures of idle subframes whose noise passes for a timing measure */
	bool no_regrant;	/* mhz20: after a NACK no new grant: the block is expected 8 ms on in the same place (36.321 5.4.2.2), as
				 * phone10_sim's normal cell does; and a missing PUSCH is a NACK */
} cfg;

/* What the child reports. */
struct result { bool attached, answered; unsigned packets, link_s, reused, tries, ms, rar, msg4, late_ul, ul; double drift, cfo;
	unsigned after_tx, after_cipher, old_key, rel_at_state, rel_done, rel_read;	/* attack probe: after the phone has read the release */
	unsigned stuck, astray;	/* mhz20: links with 15 s and more without an answer; preambles at a wrong frequency */
	unsigned grants, seen[8], links, broken;	/* mhz20: uplink grants; enum seen; links with an address; wrong bytes */
	unsigned blind_tx;	/* mhz20: transmissions while the phone's cell is not there */
	unsigned ta_sent, ta_acked, ta_dead, acks, blind, false_ack, link_ms; };
static struct result *res;
static bool verbose;
static bool moved;	/* the cell has moved its preambles by 4 blocks: a new valueTag */
static unsigned sr_resource = 11, sr_sf = 1;	/* the phone's place for its requests */
static unsigned long_s;	/* normal: a link of this many seconds, with the timing advance timer */

/* ---- the phone's packets ---- */
static uint32_t udp_pseudo(const uint8_t *ip, size_t size)	/* RFC 768: both addresses, the protocol, the length */
{
	uint32_t sum = 17 + (uint32_t)size;
	for (int i = 12; i < 20; i += 2) sum += (uint32_t)ip[i] << 8 | ip[i + 1];
	return sum;
}
/* The headers of an IPv4 UDP packet whose payload of size bytes is already at ip + 28; its length. */
static size_t udp_build(uint8_t *ip, const uint8_t from[4], const uint8_t to[4], unsigned sport, unsigned dport, unsigned id, size_t size)
{
	const size_t all = 28 + size;
	const uint8_t head[28] = {0x45, 0, (uint8_t)(all >> 8), (uint8_t)all, (uint8_t)(id >> 8), (uint8_t)id, 0x40, 0, 64, 17, [20] = (uint8_t)(sport >> 8), (uint8_t)sport,
				  (uint8_t)(dport >> 8), (uint8_t)dport, (uint8_t)((all - 20) >> 8), (uint8_t)(all - 20)};
	memcpy(ip, head, sizeof(head)), memcpy(ip + 12, from, 4), memcpy(ip + 16, to, 4);
	const uint16_t sum = s3_lte_inet_checksum(ip, 20, 0), udp = s3_lte_inet_checksum(ip + 20, all - 20, udp_pseudo(ip, all - 20));
	ip[10] = (uint8_t)(sum >> 8), ip[11] = (uint8_t)sum, ip[26] = (uint8_t)(udp >> 8), ip[27] = (uint8_t)udp;
	return all;
}
/* A whole UDP packet with both checksums right. */
static bool udp_ok(const uint8_t *ip, size_t size)
{
	return size >= 28 && ip[0] == 0x45 && (size_t)(ip[2] << 8 | ip[3]) == size && ip[9] == 17 && (size_t)(ip[24] << 8 | ip[25]) == size - 20 &&
	       !s3_lte_inet_checksum(ip, 20, 0) && !s3_lte_inet_checksum(ip + 20, size - 20, udp_pseudo(ip, size - 20));
}

/* The server behind the core: what it holds for the phone. */
static const uint8_t server[4] = {192, 0, 2, 1};
static struct { uint8_t ip[800]; size_t size; } line[8];
static unsigned put, taken;
/* A UDP packet of the phone comes back in one of size bytes. */
static void server_echo(const uint8_t *ip, size_t size, size_t back)
{
	if (!udp_ok(ip, size) || put - taken >= ARRAY_SIZE(line)) return;
	uint8_t *to = line[put % 8].ip;
	memset(to, 0, sizeof(line->ip));
	memcpy(to + 28, ip + 28, size - 28);
	line[put++ % 8].size = udp_build(to, server, ip + 12, 7, (unsigned)ip[20] << 8 | ip[21], 1, back - 28);
}
static size_t server_next(uint8_t *ip)
{
	if (taken == put) return 0;
	const unsigned k = taken++ % 8;
	memcpy(ip, line[k].ip, line[k].size);
	return line[k].size;
}

/* ---- time ---- */
static double now = 50e6, origin, t_start;
static double sf_start(long n) { return origin + n * (double)MS * (1.0 + cfg.ppb * 1e-9); }
static long sf_at(double t) { return lround((t - origin) / ((double)MS * (1.0 + cfg.ppb * 1e-9))); }
static void spend(double us) { now += us * 240.0; }
static void cpu(double us) { spend(us * cfg.cost * (0.9 + 0.2 * drand48())); }
uint64_t sdr_cycles64(void) { now += 30; return (uint64_t)now; }
void sdr_sleep_us(uint32_t us) { spend(us + 20); }
void sdr_random_fill(void *buf, size_t len) { for (size_t i = 0; i < len; i++) ((uint8_t *)buf)[i] = (uint8_t)lrand48(); }
static bool lost(void) { return (unsigned)(lrand48() % 100) < cfg.loss; }

/* ---- the cell, subframe by subframe ---- */
struct air {	/* what subframe n carried */
	bool dci0, dl, rar, msg4, ta;
	struct esp_sdr_ul_grant grant;
	int8_t phich;		/* NO none, 0 NACK, 1 ACK */
	uint8_t phich_rb;
	uint8_t mac[TOWER_CONN_BIG], size, ndi, pid;
	bool pdsch;
	bool order;		/* mhz20: a PDCCH order */
};
static struct air air[NAIR];
static struct { long n; int kind; struct esp_sdr_pusch_allocation a; uint8_t mac[200]; size_t size; int resource, rb; double off, cfo; } burst;
enum { b_none, b_prach, b_msg3, b_pusch, b_sr, b_ack };

static struct tower_link link_;
static bool ended(void);
static const struct tower_net net = {
	.plmn = {0x00, 0xf1, 0x10},
	.ue_ip = {10, 45, 0, 2}, .ip = {10, 45, 0, 1}, .tac = {0, 1}, .mme = {0, 1, 1}, .tmsi = {0xc0, 0, 0, 1},
	.t3412 = 0xe0, .cipher = true, .apn = "\3lab", .host = "\5tower\3lab",
};
static struct tower_sub sub = {.key = {1, 2, 3}, .opc = {4, 5, 6}, .amf = {0x80, 0}, .sqn = 32, .imsi = "001010000000002"};
static struct tower_conn conn = {.link = &link_, .net = &net, .subs = &sub, .count = 1};
static uint8_t identity[6], block[TOWER_CONN_BIG];
static struct {
	long done;		/* subframes played */
	double told;		/* the uplink's place at the last decoded block, for the SR's windows (us) */
	long rar, msg3, msg4_from, msg4_until, sr_until, grant, last_grant, dl_from, dl_until, ul_ready;
	uint8_t rx[200], ndi, ul_ndi[8], ul_tx[8];
	size_t rx_size;
	int dl_size;		/* of block */
	long due[8];		/* normal: the next PUSCH of the process */
	bool want, wake;	/* a grant is due; the tower's detect task runs */
	long want_at, dl_next;
	bool dl_acked;
	long ta_at, ta_ok;	/* normal: the command's first copy, the last ACK or Msg3 (NO: none yet) */
	bool ta_open;		/* this command is not acknowledged yet */
} c = {.done = -1, .rar = NO, .msg3 = NO, .msg4_from = NO, .grant = NO, .last_grant = NO, .ul_ready = NO, .ta_ok = NO};

/* enb_sib1.c's, without its encoders. */
int enb_riv(int n, int rb_start, int len)
{
	return len - 1 <= n / 2 ? n * (len - 1) + rb_start : n * (n - len + 1) + n - 1 - rb_start;
}

static void uplink(long f)
{
	uint8_t rnd[16];
	sdr_random_fill(rnd, sizeof(rnd));
	if (tower_conn_ul(&conn, (uint32_t)f, c.rx, c.rx_size, rnd) == TOWER_CONN_ATTACHED && !res->attached) {
		res->attached = true;
		res->ms = (unsigned)((now - t_start) / MS);
	}
}

static void put_dl(struct air *a, bool pdsch, int pid)
{
	a->dl = true;
	a->ndi = c.ndi;
	a->pid = (uint8_t)pid;
	a->pdsch = pdsch;
	a->size = (uint8_t)c.dl_size;
	memcpy(a->mac, block, (size_t)c.dl_size);
}

/* The timing advance timer of the normal cells measured: a command (88 bits) 4 ms after the SetupComplete (assumed: or
 * a knock's Msg3) and every 928 ms, five copies 8 ms apart, the first often 1 ms early, an uplink grant beside most; 1920 ms after
 * the last one acknowledged (HARQ-ACK on the PUSCH four subframes on) the cell drops the uplink until a Msg3. */
enum { ta_period = 928, ta_timer = 1920 };
static bool ta_copy(long n)
{
	const long d = n - c.ta_at;
	return c.ta_ok != NO && (d == -1 || d == 8 || d == 16 || d == 24 || d == 32);
}
static bool ta_dead(long n) { return long_s && c.ta_ok != NO && n > c.ta_ok + ta_timer; }
static bool block_read(void);	/* the block on air has been read */
static void ta_ul(long n, int got, bool ok)
{
	if (!long_s) return;
	if (got == b_msg3) c.ta_ok = NO;
	if (ok && c.ta_ok == NO && (got == b_msg3 || conn.phase > 1)) c.ta_ok = n, c.ta_at = n + 4 + ta_period, c.ta_open = true;
	if (ok && burst.a.ack_len && !burst.a.nack) {
		const struct air *a = &air[(n - 4) % NAIR];
		res->acks++;
		res->blind += !a->dl;
		if (a->dl && !a->ta) c.dl_acked = true;	/* the cell does not repeat it, read or not */
		res->false_ack += a->dl && !a->ta && !block_read();
		if (a->ta && c.ta_open) c.ta_open = false, c.ta_ok = n, res->ta_acked++;
	}
	if (c.ta_ok != NO && n > c.ta_at + 36) c.ta_at += ta_period, c.ta_open = true;
	res->ta_sent += c.ta_ok != NO && n == c.ta_at && !ta_dead(n);
	if (c.ta_ok != NO && n == c.ta_ok + ta_timer + 1) res->ta_dead++;
}

/* The cell of this program: the uplink burst of subframe n (got), what it sends in n. */
static void cell_ul(long n, int got);
static void cell_dl(long n, struct air *a);

/* A subframe's downlink is settled when it starts, its uplink when it is over. */
static void play(void)
{
	while (sf_start(c.done + 1) <= now) {
		const long n = ++c.done;
		struct air *a = &air[n % NAIR];
		if (n) cell_ul(n - 1, burst.n == n - 1 ? burst.kind : b_none);
		air[(n + 5) % NAIR].phich = NO;
		*a = (struct air){.phich = a->phich, .phich_rb = a->phich_rb};
		cell_dl(n, a);
	}
}

/* ---- the radio ---- */
static uint32_t bank[3][16384];
static struct { double t0; size_t count; } caps[256];
static unsigned ncaps;
static uint32_t mhz;
static struct { int kind; struct esp_sdr_pusch_allocation a; uint8_t mac[200]; size_t size; int resource, shift; double steps, hz; } st;
static double symbol_us = 625;	/* the render of one uplink symbol on one core */
static void (*sync_words)(uint32_t *words, size_t count, double t0);	/* mhz20: a capture for the cell search */
static float cfo;

int esp_sdr_set_freq(uint32_t f) { mhz = f; spend(60); return 0; }
uint32_t esp_sdr_get_freq(void) { return mhz; }
static int32_t corr;
int esp_sdr_set_freq_corr_ppb(int32_t ppb) { corr = ppb; return 0; }
int32_t esp_sdr_get_freq_corr_ppb(void) { return corr; }
int32_t esp_sdr_lo_residual_at_hz(uint32_t f) { (void)f; return 0; }
void esp_sdr_fastlock_enable(int on) { (void)on; }
void esp_sdr_fastlock_set_settle(uint32_t us) { (void)us; }
uint32_t esp_sdr_retune_settle_us(void) { return 300; }
int esp_sdr_rx_set_gain(int i) { (void)i; return 0; }
int esp_sdr_tx_set_gain(int i) { (void)i; return 0; }
uint32_t *esp_sdr_tx_loop_buf(int i, size_t *words) { *words = 16384; return bank[i]; }
void esp_sdr_tx_cpu_own(void) {}
int esp_sdr_tx_loop_begin_on(enum esp_sdr_rate r, uint32_t f) { (void)r; mhz = f; spend(150); return 0; }
int esp_sdr_tx_loop_end_on(uint32_t f) { mhz = f; spend(150); return 0; }
void esp_sdr_tx_loop_end(void) { spend(100); }

int esp_sdr_rx_capture_at(enum esp_sdr_rate rate, size_t count, struct esp_sdr_rx_burst *b, uint64_t at, uint32_t max_us,
			  uint64_t *t0)
{
	if ((double)at > now + max_us * 240.0) return -EINVAL;
	now = MAX(now, (double)at);
	const unsigned id = ncaps++ % 256U;
	caps[id].t0 = now;
	caps[id].count = count;
	bank[0][0] = 0x51000000U | id;
	*b = (struct esp_sdr_rx_burst){.words = bank[0], .count = count};
	if (t0) *t0 = (uint64_t)now;
	else if (sync_words) sync_words(bank[0], count, now);
	now += LAT + count * (rate == ESP_SDR_RATE_40MSPS ? 6.0 : 15.0);
	return 0;
}

/* The start of subframe n in a capture's 15.36 MS/s samples. */
static double at_sample(const uint32_t *w, long n) { return (sf_start(n) - caps[w[0] & 255U].t0 - LAT) / 15.625; }
/* Subframe n shows CRS in more than its control region, or a DCI. */
enum { cell_pci = 418 };
static long vanished = 1L << 40;	/* the cell's last subframe */
static bool lively(long n)
{
	if (n > vanished) return false;
	const int sf = (int)(n % 10);
	const struct air *a = &air[n % NAIR];
	return !cfg.tower || sf == 0 || sf == 5 || sf == 9 || a->dci0;
}

static int refine(const uint32_t *w, int nominal, int radius, bool *locked)
{
	play();
	const long n = sf_at(caps[w[0] & 255U].t0 + LAT + nominal * 15.625);
	const double s = at_sample(w, n);
	const bool ok = n >= 0 && fabs(s - nominal) <= radius * 0.96 && lively(n) && s > -40;
	if (locked) *locked = ok;
	cpu(150);
	return ok ? (int)lround(s) : nominal;
}
int esp_sdr_dl_refine_cp(const uint32_t *w, int n, int nominal) { (void)n; return refine(w, nominal, 224, NULL); }
int esp_sdr_dl_refine_cp_status(const uint32_t *w, int n, int nominal, int radius, bool edge, bool *locked)
{
	(void)n;
	(void)edge;
	return refine(w, nominal, radius, locked);
}
int esp_sdr_dl_refine_cp_tracked(const uint32_t *w, int n, int nominal, int *drift)
{
	(void)n;
	bool locked;
	int at = refine(w, nominal + *drift, ESP_SDR_DL_CP_TRACK_RADIUS, &locked);
	if (!locked) at = refine(w, nominal, ESP_SDR_DL_CP_WIDE_RADIUS, &locked);
	if (locked) *drift = at - nominal;
	return at;
}

/* The subframe a decoder sees at start, or NULL: wrong subframe, FFT start outside the CP, or cut (whole: the PDSCH). */
static const struct air *see(const uint32_t *w, int count, int start, int subframe, bool whole)
{
	play();
	const long n = sf_at(caps[w[0] & 255U].t0 + LAT + start * 15.625);
	if (n < 0 || n % 10 != subframe || n > c.done) return NULL;
	const double s = at_sample(w, n), e = start - s;
	if (e < -60 || e > 12 || s < -40 || mhz != (uint32_t)cell_dl_mhz) return NULL;
	const double need = whole ? cfg.tower ? 12500 : 6000 : 2300;	/* the tower's blocks use all of the subframe */
	return s + need <= count * 0.96 ? &air[n % NAIR] : NULL;
}

int esp_sdr_dl_sync(const uint32_t *w, int n, int *start, int *sf, float *coh, int *slot)
{
	(void)n;
	(void)slot;
	play();
	const long k = sf_at(caps[w[0] & 255U].t0 + LAT);
	cpu(35000);
	*start = (int)lround(at_sample(w, k)) + 3;	/* its 3-sample grid, as measured (refine: +131) */
	*sf = (int)(k % 10);
	*coh = lively(k) && esp_sdr_dl_get_pci() == 418 ? 0.95f : 0.5f;
	/* The CFO needs symbols 0 to 11 in the capture (the real sync on the tower's frame: up to 850 Hz off when cut, 2900
	 * on subframe 9's two symbols). */
	const double cut = *start < -5000 || *start > 7500 ? 850 : 0, wrong = cfg.tower && *sf == 9 ? 2900 : cut;
	cfo = (float)((cfg.ppb - corr) * -1e-3 * cell_dl_mhz + 40 * (drand48() - 0.5) + wrong * (2 * drand48() - 1));
	return 0;
}
void esp_sdr_dl_set_cfo(float hz) { cfo = hz; }
float esp_sdr_dl_get_cfo(void) { return cfo; }
int esp_sdr_dl_track_cfo(const uint32_t *w, int n, int start, int sf, float *coh)
{
	(void)w; (void)n; (void)start; (void)sf;
	cpu(5000);
	*coh = 0.95f;
	cfo = (float)((cfg.ppb - corr) * -1e-3 * cell_dl_mhz + 40 * (drand48() - 0.5));
	return 0;
}
/* The cell's number, which the phone must find: every encoder and the sync need the right one. */
static int pci = -1;
void esp_sdr_dl_set_pci(int n) { pci = n; }
int esp_sdr_dl_get_pci(void) { return pci; }
int esp_sdr_dl_find_pci(const uint32_t *w, int n)
{
	(void)n;
	play();
	const long k = sf_at(caps[w[0] & 255U].t0 + LAT);
	cpu(600000);
	pci = lively(k) && drand48() < 0.7 ? cell_pci : -1;
	return pci < 0 ? -1 : 0;
}
int esp_sdr_cell_regs_build(int n, int res, bool ext) { return n == cell_pci && res == 2 && !ext ? 0 : -1; }

static unsigned sfn_of(const uint32_t *w, int start)
{
	return cfg.tower ? 0 : (unsigned)(sf_at(caps[w[0] & 255U].t0 + LAT + start * 15.625) / 10 % 1024);
}
int esp_sdr_mib_decode(const uint32_t *w, int n, int start, struct esp_sdr_mib *mib)
{
	const struct air *a = see(w, n, start, 0, true);
	cpu(8000);
	*mib = (struct esp_sdr_mib){.ok = 1, .nprb = sync_words ? 100 : 50, .phich_res = 2, .ports = 2, .sfn = (int)sfn_of(w, start)};
	return a != NULL;
}
static void bits(uint8_t *out, unsigned *at, uint32_t v, unsigned n)
{
	while (n--) { out[*at / 8] |= (uint8_t)((v >> n & 1U) << (7 - *at % 8)); ++*at; }
}
static int si_message(int sf, unsigned sfn, uint8_t *out, size_t cap)
{
	memset(out, 0, cap);
	if (sf == 5 && sfn % 2 == 0) {	/* SIB1: 001-01, band 1, SIB2 every 16 frames */
		unsigned at = 0;
		const unsigned window = cfg.si_window == 2 ? 1 : 3;
		bits(out, &at, 1, 2); bits(out, &at, 0, 7); bits(out, &at, 1, 1); bits(out, &at, 0x001, 12);
		bits(out, &at, 0, 1); bits(out, &at, 0x01, 8); bits(out, &at, 1, 1); bits(out, &at, 1, 16); bits(out, &at, 1, 28);
		bits(out, &at, 1, 1); bits(out, &at, 0, 9); bits(out, &at, 0, 6); bits(out, &at, 0, 5); bits(out, &at, 1, 3);
		bits(out, &at, 0, 5); bits(out, &at, window, 3); bits(out, &at, moved ? 8 : 7, 5);
		return 25;
	}
	if (cfg.tower ? sf == 0 : sfn % 16 == 0 && sf == 2) {
		struct enb_sib2_info s = ENB_SIB2_INFO_DEFAULT;
		s.ra_preambles = cfg.tower ? 4 : 52;
		s.prach_freq_offset += moved ? 4 : 0;
		return enb_sib2_message(&s, out, (int)cap) > 0 ? 28 : 0;
	}
	return 0;
}
static int rar_message(unsigned first, uint8_t *out, size_t cap)
{
	struct enb_rar_entry e[4];
	for (unsigned i = 0; i < 4; i++)
		e[i] = (struct enb_rar_entry){.rapid = first + i, .ul_grant = (uint32_t)enb_rar_ul_grant(50, 4, 3, 0, 7, 0, 0),
					      .tc_rnti = RNTI, .ta = cfg.tower ? 0 : 5};
	res->rar++;
	return enb_rar_pdu(e, cfg.tower ? 4 : 1, NO, out, (int)cap);
}
static int msg4_message(uint8_t *out)
{
	struct enb_rrc_setup r = {.dsr_trans_max = 64};
	uint8_t sdu[ENB_RRC_SETUP_BYTES];
	res->msg4++;
	return enb_rrc_sr(12, 0, 10, 1, &r) != 0 || enb_rrc_setup_message(&r, sdu) < 0 ||
	       enb_msg4_pdu(identity, sdu, ENB_RRC_SETUP_BYTES, out, 19) != 0 ? 0 : 19;
}

/* ---- the uplink ---- */
static int fire(uint32_t target, uint32_t f)
{
	const double t = now + (double)(int32_t)(target - (uint32_t)(uint64_t)now);
	if (t < now + 480) return -ETIME;
	const long n = sf_at(t + LAT);
	/* Against the subframe on the true clock, less the place calibrated for this crystal (phy10_rach.c, 275 ms). */
	const double us = sync_words ? (t + LAT - sf_start(n)) / 240.0 - 8.75 : (t + LAT - sf_start(n)) / 240.0 + cfg.stored * 0.275e-3 - (st.kind == b_prach ? 6 : 3);
	const double off = us + (cfg.tower ? 0 : st.kind == b_prach ? 0 : 5 * 125 / 240.0);
	/* The uplink carrier, against the downlink's scaled by the duplex; the preamble's LO is 3 MHz (mhz20: 7) lower, its
	 * shift 180 kHz a PRB from PRB 7 of 50. */
	const double want = (cfg.ppb - corr) * -1e-3 * cell_ul_mhz;
	const int prach_lo = sync_words ? cell_ul_mhz - 7 : cell_prach_lo_mhz, rb = sync_words ? 7 + 25 : 7;
	const double hz = st.hz - want - (st.kind == b_prach ? (cell_ul_mhz - prach_lo) * 1e6 + (4 + (moved ? 4 : 0) - rb) * 180e3 : 0);
	res->ul++;
	res->blind_tx += (cfg.pin && cfg.pin != cell_pci) || n > vanished + 2600;	/* our cell is not there */
	if ((cfg.noisy || cfg.moves) && st.kind == b_prach && fabs(hz) > 625) st.kind = b_none, res->astray += cfg.noisy != 0;	/* over half a subcarrier: another preamble's place */
	if (st.kind >= b_msg3 && fabs(hz) > fabs(res->cfo)) res->cfo = hz;
	if (fabs(off) > fabs(res->drift)) res->drift = off;
	now = t + MS + 100 * 240;
	burst.n = NO;
	/* The session's CP lock moves the time base up to 8.4 us late (131 samples), as measured on a real cell. */
	if (st.kind != b_prach && (off < -4.0 || off > 9.0)) res->late_ul++;
	else if (f == (uint32_t)(st.kind == b_prach ? prach_lo : cell_ul_mhz) &&
		 (st.kind < b_msg3 || st.kind > b_pusch || (long)st.a.slot / 2 == n % 10)) {
		burst.n = n;
		burst.kind = st.kind;
		burst.a = st.a;
		burst.size = st.size;
		burst.rb = (int)st.a.rb_start + 25 + st.shift;
		burst.off = off;
		burst.cfo = hz;
		memcpy(burst.mac, st.mac, sizeof(st.mac));
	}
	if (ended() && (st.kind == b_pusch || st.kind == b_sr)) res->after_tx++;
	if (verbose) printf("  %9.2f ms sf %ld.%ld tx %d off %.2f us\n", now / MS, n / 10, n % 10, st.kind, off);
	/* The cell plays this subframe with the burst. */
	play();
	return 0;
}
int esp_sdr_tx_fire_frame(const size_t counts[3], uint32_t target) { (void)counts; return fire(target, mhz); }
int lte_stage_waveform(const uint32_t *const ch[3], const size_t n[3], float hz, const size_t skips[2], size_t out[3])
{
	(void)ch; (void)n; (void)skips; (void)out;
	st.kind = b_prach;
	st.hz = hz;
	spend(6000);
	return 0;
}
int esp_sdr_pucch1a_stage(const struct esp_sdr_pucch1a_config *p, bool ack, float hz, size_t counts[3])
{
	(void)counts;
	st.hz = hz;
	st.kind = ack ? b_ack : p->resource == sr_resource && p->subframe == sr_sf && p->pci == cell_pci ? b_sr : b_none;
	spend(ack ? 2600 : sync_words ? 4700 : 4000);
	return 0;
}
int esp_sdr_pusch_block_size(const struct esp_sdr_pusch_allocation *a)
{
	return a->rb_count == 1 && a->mcs == 0 ? 2 : a->rb_count == 3 && a->mcs == 0 ? 7 : a->rb_count == 3 && a->mcs == 2 ? 18 :
	       a->rb_count == 8 && a->mcs == 10 ? 173 : a->rb_count == 8 && a->mcs == 4 ? 69 :
	       a->rb_count == 8 && a->mcs == 2 ? 41 : a->rb_count == 3 && a->mcs == 5 ? 28 : -EINVAL;
}
int esp_sdr_pusch_encode_staged(const struct esp_sdr_pusch_allocation *a, const uint8_t *mac, size_t size)
{
	st.a = *a;
	st.shift = 0;
	st.kind = a->pci == cell_pci ? b_pusch : b_none;
	st.size = size;
	memcpy(st.mac, mac, size);
	spend(700 + 100 * a->rb_count);
	return 0;
}
int msg3_real_encode_request(const struct esp_sdr_pusch_allocation *a, const uint8_t *ccch)
{
	st.a = *a;
	st.kind = b_msg3;
	st.size = 6;
	memcpy(st.mac, ccch, 6);
	spend(1500);
	return 0;
}
int msg3_real_prepare_rach_request(const uint8_t *ccch) { (void)ccch; spend(3000); return 0; }
int msg3_real_prepare_dmrs(uint32_t l, uint32_t slot, uint32_t pci) { (void)l; (void)slot; (void)pci; return 0; }
/* 14 symbols of 625 us on one core, two cores. */
int msg3_real_stage_begin(float hz) { st.hz = hz; st.steps = 14; spend(90); return 0; }
int msg3_real_stage_finish_steps(void) { return (int)ceil(st.steps / 2); }
int msg3_real_stage_finish(void) { spend(st.steps / 2 * symbol_us + 80); st.steps = 0; return 0; }
void msg3_real_stage_until(uint32_t limit)
{
	while (st.steps > 0 && (int32_t)(limit - (uint32_t)(uint64_t)now) > symbol_us * 240) { spend(symbol_us); st.steps -= MIN(st.steps, 2.0); }
}
int msg3_real_stage_save_rx(size_t words) { (void)words; spend(60); return st.steps > 11 ? -EAGAIN : 0; }
void msg3_real_stage_restore_rx(size_t words) { (void)words; spend(70); }
void msg3_real_stage_capture_done(size_t words) { (void)words; st.steps -= MIN(st.steps, 2.0); }
void msg3_real_stage_cancel(void) {}
int msg3_real_stage_set_dmrs(unsigned n) { (void)n; spend(400); return 0; }
int msg3_real_stage_shift_rb_deadline(int d, uint32_t t) { (void)d; (void)t; spend(100); return 0; }
void msg3_real_stage_shift_join(void) {}
int msg3_real_fire_staged_at(uint32_t target, uint32_t f) { spend(200); return fire(target, f); }
int lte_phy_mem_init(void) { return 0; }
int esp_sdr_init(void) { return 0; }
int esp_sdr_rx_set_lpf(int code) { (void)code; return 0; }
int esp_sdr_tx_set_lpf(int i, int q) { (void)i; (void)q; return 0; }
void esp_sdr_fastlock_reset(void) {}
int sdr_phy_worker_start_on(int core) { (void)core; return 0; }
void esp_sdr_seq_pregen(void) {}

const struct lte_prach_fixture *lte_prach_preamble(struct lte_ue *ue)
{
	static const size_t len[3];
	static const uint32_t *chunks[3];
	static const struct lte_prach_fixture p = {.chunks = chunks, .lengths = len};
	(void)ue;
	return &p;
}
int phy10_prach_prepare(struct lte_ue *ue, unsigned root, unsigned zcz, unsigned rapid)
{
	(void)ue; (void)root; (void)zcz; (void)rapid;
	return 0;
}

/* Every key stream (key, COUNT, bearer, direction) may cipher one text only: a second call with it must undo the first. Never a wiped key. */
int __real_s3_lte_eea2(const uint8_t *key, uint32_t count, uint8_t bearer, uint8_t dir, const uint8_t *in, size_t bits, uint8_t *out);
/* Attack probe. The phone's link keys (seen when it clears them, as every sign-in does first), its sign-ins counted, the core's calls marked. */
static const struct s3_lte_as_sec *phone_as;
static unsigned epoch, in_cell;
static int rel_state = -1;	/* r<state>: release the first link when the core's attach state first is this */
static unsigned rel_ms;		/* t<ms>: that much later */
static double rel_due, rel_at;
static bool rel_done;
static bool ended(void) { return phone_as && phone_as->state == S3_LTE_AS_SEC_ENDED; }
void __real_s3_lte_as_sec_clear(struct s3_lte_as_sec *as);
void __wrap_s3_lte_as_sec_clear(struct s3_lte_as_sec *as);
void __wrap_s3_lte_as_sec_clear(struct s3_lte_as_sec *as) { if (!in_cell) phone_as = as; __real_s3_lte_as_sec_clear(as); }
void __real_s3_lte_srb1_session_start(void *s);
void __wrap_s3_lte_srb1_session_start(void *s);
void __wrap_s3_lte_srb1_session_start(void *s) { epoch++; __real_s3_lte_srb1_session_start(s); }
int __real_tower_conn_dl(struct tower_conn *c, uint32_t frame, uint8_t *mac);
int __wrap_tower_conn_dl(struct tower_conn *c, uint32_t frame, uint8_t *mac);
int __wrap_tower_conn_dl(struct tower_conn *c, uint32_t frame, uint8_t *mac)
{
	if (rel_state >= 0 && !rel_done) {
		if (!rel_due && (int)link_.state == rel_state) rel_due = now + rel_ms * MS + 1;
		if (rel_due && now >= rel_due) rel_done = true, rel_at = now, res->rel_done = 1, res->rel_at_state = link_.state, tower_attach_release(&link_);
	}
	if (rel_done && ended()) res->rel_read = 1;
	in_cell++;
	const int n = __real_tower_conn_dl(c, frame, mac);
	in_cell--;
	return n;
}
enum tower_conn_event __real_tower_conn_ul(struct tower_conn *c, uint32_t frame, const uint8_t *mac, size_t size, const uint8_t rand16[16]);
enum tower_conn_event __wrap_tower_conn_ul(struct tower_conn *c, uint32_t frame, const uint8_t *mac, size_t size, const uint8_t rand16[16]);
enum tower_conn_event __wrap_tower_conn_ul(struct tower_conn *c, uint32_t frame, const uint8_t *mac, size_t size, const uint8_t rand16[16])
{
	in_cell++;
	const enum tower_conn_event e = __real_tower_conn_ul(c, frame, mac, size, rand16);
	in_cell--;
	return e;
}
int __wrap_s3_lte_eea2(const uint8_t *key, uint32_t count, uint8_t bearer, uint8_t dir, const uint8_t *in, size_t bits, uint8_t *out);
int __wrap_s3_lte_eea2(const uint8_t *key, uint32_t count, uint8_t bearer, uint8_t dir, const uint8_t *in, size_t bits, uint8_t *out)
{
	static struct { uint8_t key[16], bearer, dir, plain[8], coded[8]; uint32_t count; } seen[1 << 16];
	static unsigned n;
	static const uint8_t wiped[16];
	res->reused += !memcmp(key, wiped, sizeof(wiped));
	{	/* attack probe: a key of an earlier sign-in in the phone's hands, any cipher call of the phone after the release */
		static struct { uint8_t key[16]; unsigned epoch; } known[1024];
		static unsigned nknown;
		unsigned k = 0;
		while (k < nknown && memcmp(known[k].key, key, 16)) k++;
		if (k == nknown && nknown < 1024) memcpy(known[nknown].key, key, 16), known[nknown++].epoch = epoch;
		else if (k < nknown && known[k].epoch != epoch && !in_cell) res->old_key++;
		if (!in_cell && ended()) res->after_cipher++;
	}
	uint8_t was[8] = {0};
	memcpy(was, in, MIN(bits / 8U, sizeof(was)));
	const int rc = __real_s3_lte_eea2(key, count, bearer, dir, in, bits, out);
	for (unsigned i = MIN(n, ARRAY_SIZE(seen)); i-- > 0;) {
		if (seen[i].count != count || seen[i].bearer != bearer || seen[i].dir != dir || memcmp(seen[i].key, key, 16)) continue;
		res->reused += memcmp(was, seen[i].coded, MIN(bits / 8U, 8U)) && memcmp(was, seen[i].plain, MIN(bits / 8U, 8U));
		return rc;
	}
	__typeof__(seen[0]) *e = &seen[n++ % ARRAY_SIZE(seen)];
	memcpy(e->key, key, 16);
	memcpy(e->plain, was, 8);
	memset(e->coded, 0, 8);
	memcpy(e->coded, out, MIN(bits / 8U, 8U));
	e->bearer = bearer; e->dir = dir; e->count = count;
	return rc;
}
/* Runs of the case in cfg, each a cold start in a process of its own. Returns how many crashed. */
static void child(unsigned seed);
static unsigned fork_runs(struct result *r, unsigned runs, unsigned seed0)
{
	unsigned crashed = 0;
	memset(r, 0, runs * sizeof(*r));
	for (unsigned i = 0; i < runs; i++) {
		res = &r[i];
		fflush(stdout);
		const pid_t pid = fork();
		if (pid == 0) { alarm(120); child(seed0 + i); }
		int status = 0;
		waitpid(pid, &status, 0);
		if (status) { crashed++; if (verbose) printf("run %u: status %#x\n", i, status); }
	}
	return crashed;
}
static int by_ms(const void *a, const void *b)
{
	return (int)((const struct result *)a)->ms - (int)((const struct result *)b)->ms;
}
