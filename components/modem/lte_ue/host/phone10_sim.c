/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Host simulation of the 10 MHz phone's timing: the real access, setup, session and phy10 code against a cell in
 * simulated time. The radio and the decoders are models: a capture or a burst takes its time on this board's cycle
 * counter, whose crystal is off; a decode costs CPU time and works only when the capture holds the subframe and the
 * FFT start is right. Two cells, both with the tower's core (tower_conn.c) behind them:
 *   tower   the project's S3 tower (enb_m4.c): RAR at +9, Msg4 in subframe 5 of four frames from Msg3 + 33, one uplink
 *           grant per SR (or polled downlink block) in subframe 2, two or three frames later, no PHICH, downlink blocks
 *           in subframe 5, pilots in symbols 0 and 4 of subframe 9; of a quiet connection's subframes 1 two in five
 *           listen for preambles
 *   normal  RAR at +4 or +5, Msg4 four subframes after Msg3, grants unasked and 3 to 8 ms after an SR, 8 ms HARQ
 *           with PHICH; its runs end when the core has the Attach Complete (they compare two versions of the phone)
 * Usage: phone10_sim [-v] [g<bytes of the tower's grant: 173, 69 or 41>] [p<pings a link must answer: 1>] [z<their bytes: 36>] [runs]. Each run is a cold start in a process of its own. Exit nonzero on failure. */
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
	unsigned grant;		/* the tower's grant in bytes, 0: 173 */
	unsigned min_ok;	/* % of the runs with an answered ping (normal: attached) */
} cfg;

/* What the child reports. */
struct result { bool attached, answered; unsigned packets, link_s, reused, tries, ms, rar, msg4, late_ul, ul; double drift, cfo;
	unsigned ta_sent, ta_acked, ta_dead, acks, blind, false_ack, link_ms; };
static struct result *res;
static bool verbose;
static unsigned long_s;	/* normal: a link of this many seconds, with the timing advance timer */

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
	uint8_t mac[TOWER_CONN_TBS], ndi, pid;
	bool pdsch;
};
static struct air air[NAIR];
static struct { long n; int kind; struct esp_sdr_pusch_allocation a; uint8_t mac[200]; size_t size; int resource; double off, cfo; } burst;
enum { b_none, b_prach, b_msg3, b_pusch, b_sr, b_ack };

static struct tower_link link_;
static const struct tower_net net = {
	.plmn = {0x00, 0xf1, 0x10},
	.ue_ip = {10, 45, 0, 2}, .ip = {10, 45, 0, 1}, .tac = {0, 1}, .mme = {0, 1, 1}, .tmsi = {0xc0, 0, 0, 1},
	.t3412 = 0xe0, .cipher = true, .apn = "\3lab", .host = "\5tower\3lab",
};
static struct tower_sub sub = {.key = {1, 2, 3}, .opc = {4, 5, 6}, .amf = {0x80, 0}, .sqn = 32, .imsi = "001010000000002"};
static struct tower_conn conn = {.link = &link_, .net = &net, .subs = &sub, .count = 1};
static uint8_t identity[6], block[TOWER_CONN_TBS];
static struct {
	long done;		/* subframes played */
	double told;		/* the uplink's place at the last decoded block, for the SR's windows (us) */
	long rar, msg3, msg4_from, msg4_until, sr_until, grant, last_grant, dl_from, dl_until, ul_ready;
	uint8_t rx[200], ndi, ul_ndi[8], ul_tx[8];
	size_t rx_size;
	long due[8];		/* normal: the next PUSCH of the process */
	bool want, wake;	/* a grant is due; the tower's detect task runs */
	long want_at, dl_next;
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
	memcpy(a->mac, block, sizeof(block));
}

/* As enb_m4.c: gap(), the detect task's schedule_grant(), send_msg4(), pump(). got: the uplink burst of subframe n. */
static void tower_ul(long n, int got)
{
	const long f = n / 10;
	const int sf = (int)(n % 10);
	if (sf == 1 && f >= c.msg4_until && c.grant != f) {
		const bool sr = c.sr_until > f || !tower_conn_preamble(&conn, (uint32_t)f);
		if (!sr && got == b_prach) c.rar = n + 9, c.msg3 = f + 3;
		if (sr && got == b_sr && fabs(burst.off - c.told) <= 4.0 && fabs(burst.cfo) <= 1400 && !lost()) {
			c.sr_until = f + cfg.sr_hold;
			c.want = true;
		}
		c.wake |= !c.want && c.ul_ready == NO;
	}
	/* Msg3's third transmission (8 ms HARQ of subframe 6 after the RAR): Msg4 on the overlay three frames on. */
	const bool heard3 = got == b_msg3 && sf == 2 && fabs(burst.cfo) <= 1400 && !lost();
	if (heard3) c.told = burst.off;
	const bool knock = heard3 && burst.mac[0] == S3_LTE_KNOCK_MARKER;	/* a C-RNTI CE: a grant, no Msg4 */
	if (knock) {
		c.want = true;
	} else if (heard3 && f >= c.msg4_until) {
		memcpy(identity, burst.mac, 6);
		c.msg4_from = f + 3;
		c.msg4_until = f + 7;
		c.sr_until = c.msg4_until + cfg.sr_hold;
		c.ndi = 0;
		c.dl_from = c.dl_until = 0;
		tower_conn_start(&conn);
	}
	if (sf == 6 && c.grant == f) {
		c.last_grant = f;
		c.grant = NO;
		if (got == b_pusch && burst.size == cfg.grant && fabs(burst.cfo) <= 1000 && !lost()) {
			c.told = burst.off;
			memcpy(c.rx, burst.mac, burst.size);
			c.rx_size = burst.size;
			c.ul_ready = f + 2;
		}
	}
	if (sf != 3) return;
	if (c.ul_ready == f) {
		c.ul_ready = NO;
		uplink(f);
		c.want |= conn.more;
		c.wake = true;
	}
	if (c.want && c.grant == NO) {
		c.want = false;
		c.grant = tower_conn_grant_frame((uint32_t)MAX(f + 2, c.msg4_until), (uint32_t)c.last_grant);
	}
	if (c.wake && c.grant == NO && c.msg3 < f && tower_conn_live(&conn) && f >= MAX(c.dl_until, c.msg4_until) &&
	    tower_conn_dl(&conn, (uint32_t)f, block) > 0) {
		c.ndi ^= 1;
		c.dl_from = f + 1;
		c.dl_until = f + 1 + TOWER_CONN_COPIES;
		/* A polled data block: the UE's STATUS gets a grant unasked, after the copies. */
		if ((block[3] & 0xa0U) == 0xa0U) c.grant = tower_conn_grant_frame((uint32_t)c.dl_until, (uint32_t)c.last_grant);
	}
	c.wake = false;
}

static void tower_dl(long n, struct air *a)
{
	const long f = n / 10;
	const int sf = (int)(n % 10);
	a->rar = c.rar == n;
	if (sf == 2 && c.grant == f) {
		a->dci0 = true;
		a->grant = (struct esp_sdr_ul_grant){.riv = 50 * 7 + 20, .cce = 8, .aggregation = 8,
							.mcs = cfg.grant == 173 ? 10 : cfg.grant == 69 ? 4 : 2, .ndi = 1};
	}
	if (sf == 5) {
		if (c.msg4_from != NO && f >= c.msg4_from && f < c.msg4_until) a->msg4 = true;
		else if (tower_conn_live(&conn)) put_dl(a, f >= c.dl_from && f < c.dl_until, 0);
	}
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
static void ta_ul(long n, int got, bool ok)
{
	if (!long_s) return;
	if (got == b_msg3) c.ta_ok = NO;
	if (ok && c.ta_ok == NO) c.ta_ok = n, c.ta_at = n + 4 + ta_period, c.ta_open = true;
	if (ok && burst.a.ack_len) {
		const struct air *a = &air[(n - 4) % NAIR];
		res->acks++;
		res->blind += !a->dl;
		res->false_ack += a->dl && !a->ta;	/* a data block nobody read is gone */
		if (a->ta && c.ta_open) c.ta_open = false, c.ta_ok = n, res->ta_acked++;
	}
	if (c.ta_ok != NO && n > c.ta_at + 36) c.ta_at += ta_period, c.ta_open = true;
	res->ta_sent += c.ta_ok != NO && n == c.ta_at && !ta_dead(n);
	if (c.ta_ok != NO && n == c.ta_ok + ta_timer + 1) res->ta_dead++;
}

/* Grants of 3 PRB, MCS 5 (28 bytes), 8 ms HARQ with PHICH; each downlink block five times, 8 ms apart. */
static void normal_ul(long n, int got)
{
	const int p = (int)(n % 8);
	if (ta_dead(n) && got != b_prach && got != b_msg3) got = b_none;
	if (got == b_prach) c.rar = n + 4 + lrand48() % 4 / 3;
	if (got == b_msg3 && burst.mac[0] == S3_LTE_KNOCK_MARKER) {
		c.want = true;
		c.want_at = n + 4 + lrand48() % 6;
		ta_ul(n, got, true);
	} else if (got == b_msg3 && !lost()) {
		ta_ul(n, got, false);
		memcpy(identity, burst.mac, 6);
		c.msg4_from = n + 4 + lrand48() % 3;
		c.msg4_until = c.msg4_from + 40;
		c.want = lrand48() % 10 < 7;	/* unasked */
		c.want_at = c.msg4_from + 8 + lrand48() % 8;
		memset(c.ul_tx, 0, sizeof(c.ul_tx));
		c.dl_from = c.dl_next = 0;
		tower_conn_start(&conn);
	}
	if (got == b_ack && (n - 4 - c.msg4_from) % 8 == 0) c.msg4_until = n;
	if (got == b_sr && !lost() && !c.want) c.want = true, c.want_at = n + 3 + lrand48() % 6;
	/* The process's PUSCH of this subframe, its PHICH four subframes on. */
	if (c.ul_tx[p] && c.due[p] == n) {
		struct air *f = &air[(n + 4) % NAIR];
		const bool ok = got == b_pusch && burst.size == 28 && !lost();
		f->phich = ok;
		f->phich_rb = 9;
		ta_ul(n, got, ok);
		if (ok) {
			memcpy(c.rx, burst.mac, burst.size);
			c.rx_size = burst.size;
			uplink(n / 10);
			c.ul_tx[p] = 0;
			if (conn.more) c.want = true, c.want_at = n + 5 + lrand48() % 8;
		} else if (c.ul_tx[p]++ == 5) {
			c.ul_tx[p] = 0;
		} else {
			c.due[p] = n + 8;
		}
	}
	if (got != b_pusch && got != b_msg3) ta_ul(n, b_none, false);
	if (tower_conn_live(&conn) && !ta_dead(n) && n >= c.dl_next && tower_conn_dl(&conn, (uint32_t)(n / 10), block) > 0) {
		c.ndi ^= 1;
		c.dl_from = n + 3 + lrand48() % 2;	/* the phases rach_ac_gate() listens on */
		c.dl_next = c.dl_from + 40;
	}
}

static void normal_dl(long n, struct air *a)
{
	const int q = (int)((n + 4) % 8);
	a->rar = c.rar == n;
	a->msg4 = c.msg4_from != NO && n >= c.msg4_from && n < c.msg4_until && (n - c.msg4_from) % 8 == 0;
	const bool ta = ta_copy(n) && c.ta_open && !ta_dead(n);
	if (ta && lrand48() % 10 < 7) c.want = true, c.want_at = n;
	if (ta_dead(n)) c.want = false;
	if (c.want && n >= c.want_at && !c.ul_tx[q]) {
		c.want = false;
		c.ul_tx[q] = 1;
		c.due[q] = n + 4;
		c.ul_ndi[q] ^= 1;
		a->dci0 = true;
		a->grant = (struct esp_sdr_ul_grant){.riv = 50 * 2 + 9, .cce = 2, .aggregation = 2, .mcs = 5, .ndi = c.ul_ndi[q]};
	}
	if (c.dl_from && n >= c.dl_from && n < c.dl_from + 40 && (n - c.dl_from) % 8 == 0) put_dl(a, true, 3);
	if (ta && !a->dl) {
		put_dl(a, true, 5);
		memcpy(a->mac, (const uint8_t[]){0x3d, 0x1f, 31, 0}, 4);	/* a TA command, padding */
		a->ta = true;
		a->ndi = c.ta_at / ta_period & 1;
	}
}

/* A subframe's downlink is settled when it starts, its uplink when it is over. */
static void play(void)
{
	while (sf_start(c.done + 1) <= now) {
		const long n = ++c.done;
		struct air *a = &air[n % NAIR];
		if (n) (cfg.tower ? tower_ul : normal_ul)(n - 1, burst.n == n - 1 ? burst.kind : b_none);
		air[(n + 5) % NAIR].phich = NO;
		*a = (struct air){.phich = a->phich, .phich_rb = a->phich_rb};
		(cfg.tower ? tower_dl : normal_dl)(n, a);
	}
}

/* ---- the radio ---- */
static uint32_t bank[3][16384];
static struct { double t0; size_t count; } caps[256];
static unsigned ncaps;
static uint32_t mhz;
static struct { int kind; struct esp_sdr_pusch_allocation a; uint8_t mac[200]; size_t size; int resource; double steps, hz; } st;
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
	(void)rate;
	if ((double)at > now + max_us * 240.0) return -EINVAL;
	now = MAX(now, (double)at);
	const unsigned id = ncaps++ % 256U;
	caps[id].t0 = now;
	caps[id].count = count;
	bank[0][0] = 0x51000000U | id;
	*b = (struct esp_sdr_rx_burst){.words = bank[0], .count = count};
	if (t0) *t0 = (uint64_t)now;
	now += LAT + count * 15.0;
	return 0;
}

/* The start of subframe n in a capture's 15.36 MS/s samples. */
static double at_sample(const uint32_t *w, long n) { return (sf_start(n) - caps[w[0] & 255U].t0 - LAT) / 15.625; }
/* Subframe n shows CRS in more than its control region, or a DCI. */
static bool lively(long n)
{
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
enum { cell_pci = 418 };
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
	*mib = (struct esp_sdr_mib){.ok = 1, .nprb = 50, .phich_res = 2, .ports = 2, .sfn = (int)sfn_of(w, start)};
	return a != NULL;
}
static void bits(uint8_t *out, unsigned *at, uint32_t v, unsigned n)
{
	while (n--) { out[*at / 8] |= (uint8_t)((v >> n & 1U) << (7 - *at % 8)); ++*at; }
}
int esp_sdr_si_from_capture(const uint32_t *w, int n, int start, int sf, uint8_t *out, size_t cap)
{
	const struct air *a = see(w, n, start, sf, true);
	const unsigned sfn = sfn_of(w, start);
	cpu(8000);
	memset(out, 0, cap);
	if (a && sf == 5 && sfn % 2 == 0) {	/* SIB1: 001-01, band 1, SIB2 every 16 frames */
		unsigned at = 0;
		const unsigned window = cfg.si_window == 2 ? 1 : 3;
		bits(out, &at, 1, 2); bits(out, &at, 0, 7); bits(out, &at, 1, 1); bits(out, &at, 0x001, 12);
		bits(out, &at, 0, 1); bits(out, &at, 0x01, 8); bits(out, &at, 1, 1); bits(out, &at, 1, 16); bits(out, &at, 1, 28);
		bits(out, &at, 1, 1); bits(out, &at, 0, 9); bits(out, &at, 0, 6); bits(out, &at, 0, 5); bits(out, &at, 1, 3);
		bits(out, &at, 0, 5); bits(out, &at, window, 3); bits(out, &at, 7, 5);
		return 25;
	}
	if (a && (cfg.tower ? sf == 0 : sfn % 16 == 0 && sf == 2)) {
		struct enb_sib2_info s = ENB_SIB2_INFO_DEFAULT;
		s.ra_preambles = cfg.tower ? 4 : 52;
		return enb_sib2_message(&s, out, (int)cap) > 0 ? 28 : 0;
	}
	return 0;
}
int esp_sdr_sib1_from_capture(const uint32_t *w, int n, uint8_t *out) { (void)w; (void)n; (void)out; cpu(40000); return 0; }

/* Times of a search without and with a DCI, and of a block (from board logs: ~5 ms a miss). */
int esp_sdr_rar_from_ra_capture(const uint32_t *w, int n, int start, int subframe, uint16_t rnti, uint8_t *out, size_t cap)
{
	start = refine(w, start, 224, NULL);
	const struct air *a = see(w, n, start, subframe, false);
	cpu(a && a->rar ? 6000 : 4500);
	if (!a || !a->rar || rnti != 2 || !see(w, n, start, subframe, true) || lost()) return 0;
	struct enb_rar_entry e[4];
	const unsigned first = cfg.tower ? 0 : 10;
	for (unsigned i = 0; i < 4; i++)
		e[i] = (struct enb_rar_entry){.rapid = first + i, .ul_grant = (uint32_t)enb_rar_ul_grant(50, 4, 3, 0, 7, 0, 0),
					      .tc_rnti = RNTI, .ta = cfg.tower ? 0 : 5};
	res->rar++;
	return enb_rar_pdu(e, cfg.tower ? 4 : 1, NO, out, (int)cap);
}
int esp_sdr_msg4_from_capture(const uint32_t *w, int n, int start, int subframe, uint16_t rnti, uint8_t *out, size_t cap,
			      int *cce)
{
	const struct air *a = see(w, n, start, subframe, false);
	*cce = NO;
	if (!a || !a->msg4 || rnti != RNTI) { cpu(4500); return 0; }
	*cce = 8;
	if (!see(w, n, start, subframe, true) || lost()) { cpu(14000); return 0; }
	cpu(6000);
	struct enb_rrc_setup r = {.dsr_trans_max = 64};
	uint8_t sdu[ENB_RRC_SETUP_BYTES];
	res->msg4++;
	return enb_rrc_sr(12, 0, 10, 1, &r) != 0 || enb_rrc_setup_message(&r, sdu) < 0 || cap < 19 ||
	       enb_msg4_pdu(identity, sdu, ENB_RRC_SETUP_BYTES, out, 19) != 0 ? 0 : 19;
}
int esp_sdr_phich_ack(const uint32_t *w, int n, int start, int subframe, unsigned rb, float *corr)
{
	const struct air *a = see(w, n, start, subframe, false);
	(void)corr;
	cpu(250);
	return a && a->phich != NO && a->phich_rb == rb ? a->phich : -ENOMSG;
}
int esp_sdr_ul_grant_from_capture_until(const uint32_t *w, int n, int start, int subframe, uint16_t rnti,
					struct esp_sdr_ul_grant *g, uint32_t deadline)
{
	const struct air *a = see(w, n, start, subframe, false);
	if (a && a->dci0 && rnti == RNTI && !lost()) { cpu(1100); *g = a->grant; return 1; }
	const bool pcfich = a && (!cfg.tower || lively(sf_at(caps[w[0] & 255U].t0 + LAT + start * 15.625)));
	cpu(!pcfich ? 700 : deadline ? 1300 : 2200);
	return !pcfich ? -ENOMSG : deadline ? -ESTALE : 0;
}
int esp_sdr_ul_grant_from_capture(const uint32_t *w, int n, int start, int subframe, uint16_t rnti, struct esp_sdr_ul_grant *g)
{
	return esp_sdr_ul_grant_from_capture_until(w, n, start, subframe, rnti, g, 0);
}
static bool (*skip)(const struct esp_sdr_dl_assignment *);
void esp_sdr_dl_crnti_set_skip(bool (*fn)(const struct esp_sdr_dl_assignment *)) { skip = fn; }
void esp_sdr_dl_crnti_set_fast(unsigned f) { (void)f; }
unsigned esp_sdr_dl_crnti_get_fast(void) { return 0; }
int esp_sdr_dl_crnti_from_capture(const uint32_t *w, int n, int start, unsigned sf, uint16_t rnti, uint8_t *out, size_t cap,
				  struct esp_sdr_dl_assignment *info)
{
	const struct air *a = see(w, n, start, (int)sf, true);
	(void)cap;
	*info = (struct esp_sdr_dl_assignment){0};
	if (!a || !(a->dl || a->msg4) || rnti != RNTI) { cpu(2500 + 2500 * drand48()); return -ENOMSG; }
	*info = (struct esp_sdr_dl_assignment){.format = ESP_SDR_DL_DCI_1A, .tbs = a->ta ? 88 : 408, .ndi = a->ndi, .harq_pid = a->pid, .cce = 8};
	if (skip && skip(info)) { cpu(2000); return -EALREADY; }
	cpu(9000);
	if (!a->dl || !a->pdsch || lost()) return -EBADMSG;
	memcpy(out, a->mac, sizeof(a->mac));
	return a->ta ? 11 : (int)sizeof(a->mac);
}

/* ---- the uplink ---- */
static int fire(uint32_t target, uint32_t f)
{
	const double t = now + (double)(int32_t)(target - (uint32_t)(uint64_t)now);
	if (t < now + 480) return -ETIME;
	const long n = sf_at(t + LAT);
	/* Against the subframe on the true clock, less the place calibrated for this crystal (phy10_rach.c, 275 ms). */
	const double us = (t + LAT - sf_start(n)) / 240.0 + cfg.stored * 0.275e-3 - (st.kind == b_prach ? 6 : 3);
	const double off = us + (cfg.tower ? 0 : st.kind == b_prach ? 0 : 5 * 125 / 240.0);
	/* The uplink carrier, against the downlink's scaled by the duplex; the preamble's LO is 3 MHz lower, its shift 180 kHz
	 * a PRB from PRB 7. */
	const double want = (cfg.ppb - corr) * -1e-3 * cell_ul_mhz;
	const double hz = st.hz - want - (st.kind == b_prach ? 3e6 + (4 - 7) * 180e3 : 0);
	res->ul++;
	if (st.kind >= b_msg3 && fabs(hz) > fabs(res->cfo)) res->cfo = hz;
	if (fabs(off) > fabs(res->drift)) res->drift = off;
	now = t + MS + 100 * 240;
	burst.n = NO;
	/* The session's CP lock moves the time base up to 8.4 us late (131 samples), as measured on a real cell. */
	if (st.kind != b_prach && (off < -4.0 || off > 9.0)) res->late_ul++;
	else if (f == (uint32_t)(st.kind == b_prach ? cell_prach_lo_mhz : cell_ul_mhz) &&
		 (st.kind < b_msg3 || st.kind > b_pusch || (long)st.a.slot / 2 == n % 10)) {
		burst.n = n;
		burst.kind = st.kind;
		burst.a = st.a;
		burst.size = st.size;
		burst.off = off;
		burst.cfo = hz;
		memcpy(burst.mac, st.mac, sizeof(st.mac));
	}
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
	st.kind = ack ? b_ack : p->resource == 11 && p->subframe == 1 && p->pci == cell_pci ? b_sr : b_none;
	spend(ack ? 2600 : 4000);
	return 0;
}
int esp_sdr_pusch_block_size(const struct esp_sdr_pusch_allocation *a)
{
	return a->rb_count == 8 && a->mcs == 10 ? 173 : a->rb_count == 8 && a->mcs == 4 ? 69 :
	       a->rb_count == 8 && a->mcs == 2 ? 41 : a->rb_count == 3 && a->mcs == 5 ? 28 : -EINVAL;
}
int esp_sdr_pusch_encode_staged(const struct esp_sdr_pusch_allocation *a, const uint8_t *mac, size_t size)
{
	st.a = *a;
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
int msg3_real_stage_finish(void) { spend(st.steps / 2 * 625 + 80); st.steps = 0; return 0; }
void msg3_real_stage_until(uint32_t limit)
{
	while (st.steps > 0 && (int32_t)(limit - (uint32_t)(uint64_t)now) > 625 * 240) { spend(625); st.steps -= MIN(st.steps, 2.0); }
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

/* ---- the phone's application: one ping to the tower ---- */
static unsigned sent, answers, pings = 1;	/* of this link; answers wanted */
static double ping_at, up_at;
static uint8_t ping_size = 36;
static void hold_up(void *arg, const uint8_t ip[4], const uint8_t dns[4])
{
	(void)arg; (void)ip; (void)dns;
	up_at = now;
	res->ta_sent = res->ta_acked = res->ta_dead = res->acks = res->blind = res->false_ack = 0;	/* of the link */
}
static size_t hold_ul(void *arg, uint8_t *b, size_t cap)
{
	static const uint8_t ping[] = {0x45, 0, 0, 36, 0, 1, 0x40, 0, 64, 1, 0, 0, 10, 45, 0, 2, 10, 45, 0, 1,
				       8, 0, 0, 0, 0, 7, 0, 1, 'n', 'o', 'm', 'o', 'd', 'e', 'm', '!'};
	(void)arg;
	if (sent > answers ? now - ping_at < 2e3 * MS : sent == pings) return 0;	/* one at a time, 2 s for the answer */
	if (long_s && sent && now - ping_at < 500.0 * MS) return 0;
	if (cap < ping_size) return 0;
	sent++;
	ping_at = now;
	memset(b, 0, ping_size);
	memcpy(b, ping, sizeof(ping));
	b[3] = ping_size;
	b[4] = (uint8_t)(sent >> 8); b[5] = (uint8_t)sent;	/* no two alike, else a reused key stream would not show */
	const uint16_t ip = s3_lte_inet_checksum(b, 20, 0), icmp = s3_lte_inet_checksum(b + 20, ping_size - 20U, 0);
	b[10] = (uint8_t)(ip >> 8); b[11] = (uint8_t)ip;
	b[22] = (uint8_t)(icmp >> 8); b[23] = (uint8_t)icmp;
	return ping_size;
}
static void hold_dl(void *arg, const uint8_t *ip, size_t size)
{
	(void)arg;
	answers += size == ping_size && ip[9] == 1 && ip[20] == 0;
	res->answered |= answers >= pings;
	if (answers > res->packets) res->packets = answers, res->link_s = (unsigned)((now - up_at) / MS / 1000);	/* the longest link */
}
/* Every key stream (key, COUNT, bearer, direction) may cipher one text only: a second call with it must undo the first. */
int __real_s3_lte_eea2(const uint8_t *key, uint32_t count, uint8_t bearer, uint8_t dir, const uint8_t *in, size_t bits, uint8_t *out);
int __wrap_s3_lte_eea2(const uint8_t *key, uint32_t count, uint8_t bearer, uint8_t dir, const uint8_t *in, size_t bits, uint8_t *out);
int __wrap_s3_lte_eea2(const uint8_t *key, uint32_t count, uint8_t bearer, uint8_t dir, const uint8_t *in, size_t bits, uint8_t *out)
{
	static struct { uint8_t key[16], bearer, dir, plain[8], coded[8]; uint32_t count; } seen[1 << 16];
	static unsigned n;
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
static bool over(void) { return long_s ? up_at && now - up_at > long_s * 1e3 * MS : cfg.tower ? res->answered : res->attached; }
static bool hold_keep(void *arg) { (void)arg; return !over(); }
static void trace(void *arg, int level, const char *fmt, ...)
{
	va_list ap;
	(void)arg;
	(void)level;
	spend(200);
	if (!verbose) return;
	va_start(ap, fmt);
	printf("  %9.2f ms ", now / MS);
	vprintf(fmt, ap);
	va_end(ap);
}

enum { max_tries = 100 };
static void child(unsigned seed)
{
	srand48((long)seed);
	origin = now - 240000.0 * 10 * drand48();
	for (unsigned i = 0; i < NAIR; i++) air[i].phich = NO;
	t_start = now;
	struct lte_ue *ue;
	const struct lte_ue_config config = {cfg.stored, 17, true, trace, NULL};
	struct lte_ue_sim sim;
	strcpy(sim.imsi, sub.imsi);
	memcpy(sim.k, sub.key, 16);
	memcpy(sim.opc, sub.opc, 16);
	const struct lte_ue_tower tower = {cell_dl_mhz * 1000U, UINT16_MAX, 10};
	const struct lte_ue_hold hold = {hold_up, hold_ul, hold_dl, hold_keep, NULL};
	if (lte_ue_start(&config, &ue) != 0 || lte_ue_load_sim(ue, &sim) != 0) _exit(2);
	while (!over() && res->tries < max_tries) {
		res->tries++;
		sent = answers = 0;
		const lte_ue_err_t err = lte_ue_hold(ue, &tower, &hold);
		if (long_s && up_at) {	/* the first link only */
			res->link_ms = (unsigned)((now - up_at) / MS);
			res->tries = max_tries;
		}
		if (verbose) printf("  try %u: %s, stage %d\n", res->tries, lte_ue_err_text(err), ue->status.stage);
		spend(res->tries % 10 ? 1000.0 * (lrand48() % 10) : 10e6);	/* the application's pause (lte_sockets) */
	}
	fflush(stdout);
	_exit(0);
}

static int by_ms(const void *a, const void *b)
{
	return (int)((const struct result *)a)->ms - (int)((const struct result *)b)->ms;
}

int main(int argc, char **argv)
{
	static const struct config all[] = {
		/* name, tower, crystal, stored, SI window, SR hold, decode time, loss %, least % answered */
		{"tower, crystal -20 ppm", true, -20000, -20000, 10, 10, 1.0, 0, 95},
		{"tower, stored value 3.2 ppm off", true, -20000, -23200, 10, 10, 1.0, 0, 95},
		{"tower, SI window 2 ms", true, -20000, -20000, 2, 10, 1.0, 0, 95},
		{"tower, 25 % of the blocks lost", true, -20000, -20000, 10, 10, 1.0, 25, 80},
		{"tower, decodes 1.4 x slower", true, -20000, -20000, 10, 10, 1.4, 10, 80},
		{"tower, decodes 0.6 x", true, -20000, -20000, 10, 10, 0.6, 10, 80},
		{"tower, SR heard for 3 frames only", true, -20000, -20000, 10, 3, 1.0, 10, 0},
		{"normal, crystal -10 ppm", false, -10000, -10000, 20, 0, 1.0, 0, 95},
		{"normal, crystal -6 ppm", false, -6000, -6000, 20, 0, 1.0, 0, 95},
		{"normal, crystal -20 ppm", false, -20000, -20000, 20, 0, 1.0, 0, 95},
		{"normal, 15 % of the blocks lost", false, -10000, -10000, 20, 0, 1.0, 15, 80},
	};
	unsigned runs = 40, grant = 173, failed = 0, only = 99, seed0 = 1;
	for (int i = 1; i < argc; i++) {
		if (!strcmp(argv[i], "-v")) verbose = true;
		else if (argv[i][0] == '-') only = (unsigned)atoi(argv[i] + 1);
		else if (argv[i][0] == 'g') grant = (unsigned)atoi(argv[i] + 1);
		else if (argv[i][0] == 'z') ping_size = (uint8_t)MAX(atoi(argv[i] + 1), 36);
		else if (argv[i][0] == 'p') pings = (unsigned)atoi(argv[i] + 1);
		else if (argv[i][0] == 'l') long_s = (unsigned)atoi(argv[i] + 1), pings = 0xffffU;
		else if (argv[i][0] == 's') seed0 = (unsigned)atoi(argv[i] + 1);
		else runs = (unsigned)atoi(argv[i]);
	}
	struct result *r = mmap(NULL, runs * sizeof(*r), PROT_READ | PROT_WRITE, MAP_SHARED | MAP_ANONYMOUS, -1, 0);
	if (r == MAP_FAILED) return 2;
	printf("%-36s %6s %8s %11s %10s %9s\n", "cell", "answer", "attach", "ms to it", "tries", "UL off, CFO; the longest link: packets, s");
	for (unsigned k = 0; k < ARRAY_SIZE(all); k++) {
		if (only != 99 && k != only) continue;
		cfg = all[k];
		cfg.grant = grant;
		memset(r, 0, runs * sizeof(*r));
		unsigned crashed = 0;
		for (unsigned i = 0; i < runs; i++) {
			res = &r[i];
			fflush(stdout);
			const pid_t pid = fork();
			if (pid == 0) { alarm(120); child(seed0 + i); }
			int status = 0;
			waitpid(pid, &status, 0);
			if (status) { crashed++; if (verbose) printf("run %u: status %#x\n", i, status); }
		}
		unsigned answered = 0, attached = 0, tries = 0, late = 0;
		double drift = 0, hz = 0;
		unsigned packets = ~0U, longest = 0, reused = 0;
		for (unsigned i = 0; i < runs; i++) {
			answered += r[i].answered;
			attached += r[i].attached;
			tries += r[i].tries;
			late += r[i].late_ul;
			packets = MIN(packets, r[i].packets);	/* of the worst run */
			longest = MAX(longest, r[i].link_s);
			reused += r[i].reused;
			if (fabs(r[i].drift) > fabs(drift)) drift = r[i].drift;
			if (fabs(r[i].cfo) > fabs(hz)) hz = r[i].cfo;
			if (!r[i].attached) r[i].ms = 999999;
		}
		qsort(r, runs, sizeof(*r), by_ms);
		const bool ok = !crashed && !reused && (cfg.tower ? answered : attached) * 100 >= cfg.min_ok * runs;
		failed += !ok;
		printf("%-36s %4u/%-3u %3u/%-3u %6u/%-6u %6.2f %6.1f us %5.0f Hz %4u late, %u in %u s%s %s", cfg.name, answered, runs, attached, runs,
		       r[runs / 2].ms, r[runs * 9 / 10].ms, (double)tries / runs, drift, hz, late, packets, longest, reused ? " KEY STREAM REUSED" : "", ok ? "ok" : "FAIL");
		printf(crashed ? " (%u crashed)\n" : "\n", crashed);
		if (!long_s) continue;
		unsigned whole = 0, t[8] = {0};
		for (unsigned i = 0; i < runs; i++) {
			const unsigned v[] = {r[i].link_ms, r[i].ta_sent, r[i].ta_acked, r[i].ta_dead, r[i].acks, r[i].blind, r[i].false_ack, r[i].packets};
			whole += r[i].link_ms >= long_s * 1000U;
			for (unsigned j = 0; j < 8; j++) t[j] += v[j];
		}
		printf("  links of %u s: %u/%u whole, mean %.1f s, %u answers; commands %u, acknowledged %u, timer ran out %u; ACKs %u, no block there %u, on unread data %u\n",
		       long_s, whole, runs, t[0] / 1e3 / runs, t[7], t[1], t[2], t[3], t[4], t[5], t[6]);
	}
	return failed != 0;
}
