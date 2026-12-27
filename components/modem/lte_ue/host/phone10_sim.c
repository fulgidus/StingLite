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
#include "cell_sim.h"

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
	    (c.dl_size = tower_conn_dl(&conn, (uint32_t)f, block)) > 0) {
		c.ndi ^= 1;
		c.dl_from = f + 1;
		c.dl_until = f + 1 + (long)tower_conn_copies(block);
		/* A polled data block: the UE's STATUS gets a grant unasked, after the copies. */
		if (tower_conn_polls(block)) c.grant = tower_conn_grant_frame((uint32_t)c.dl_until, (uint32_t)c.last_grant);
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

int esp_sdr_si_from_capture(const uint32_t *w, int n, int start, int sf, uint8_t *out, size_t cap)
{
	const struct air *a = see(w, n, start, sf, true);
	const unsigned sfn = sfn_of(w, start);
	cpu(8000);
	return a ? si_message(sf, sfn, out, cap) : 0;
}
int esp_sdr_sib1_from_capture(const uint32_t *w, int n, uint8_t *out) { (void)w; (void)n; (void)out; cpu(40000); return 0; }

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
	if (tower_conn_live(&conn) && !ta_dead(n) && n >= c.dl_next && (c.dl_size = tower_conn_dl(&conn, (uint32_t)(n / 10), block)) > 0) {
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

static bool block_read(void) { return false; }

static void cell_ul(long n, int got) { (cfg.tower ? tower_ul : normal_ul)(n, got); }
static void cell_dl(long n, struct air *a) { (cfg.tower ? tower_dl : normal_dl)(n, a); }

/* Times of a search without and with a DCI, and of a block (from board logs: ~5 ms a miss). */
int esp_sdr_rar_from_ra_capture(const uint32_t *w, int n, int start, int subframe, uint16_t rnti, uint8_t *out, size_t cap)
{
	start = refine(w, start, 224, NULL);
	const struct air *a = see(w, n, start, subframe, false);
	cpu(a && a->rar ? 6000 : 4500);
	if (!a || !a->rar || rnti != 2 || !see(w, n, start, subframe, true) || lost()) return 0;
	return rar_message(cfg.tower ? 0 : 10, out, cap);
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
	return cap < 19 ? 0 : msg4_message(out);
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
int esp_sdr_dl_crnti_from_capture(const uint32_t *w, int n, int start, unsigned sf, uint16_t rnti, uint8_t *out, size_t cap,
				  struct esp_sdr_dl_assignment *info)
{
	const struct air *a = see(w, n, start, (int)sf, true);
	(void)cap;
	*info = (struct esp_sdr_dl_assignment){0};
	if (!a || !(a->dl || a->msg4) || rnti != RNTI) { cpu(2500 + 2500 * drand48()); return -ENOMSG; }
	*info = (struct esp_sdr_dl_assignment){.format = ESP_SDR_DL_DCI_1A, .tbs = a->ta ? 88 : (uint16_t)(8 * a->size), .ndi = a->ndi, .harq_pid = a->pid, .cce = 8};
	if (skip && skip(info)) { cpu(2000); return -EALREADY; }
	cpu(9000);
	if (!a->dl || !a->pdsch || lost()) return -EBADMSG;
	memcpy(out, a->mac, a->size);
	return a->ta ? 11 : a->size;
}

/* ---- the phone's application: one ping to the tower ---- */
static unsigned sent, answers, pings = 1;	/* of this link; answers wanted */
static double ping_at, up_at;
static unsigned ups;	/* links with an address */
static bool let_go;	/* the cell has released the first one */
static uint8_t ping_size = 36;
static unsigned after_answers;	/* attack probe: answers on a link that began after the release */

/* d<n>: instead of pings, n UDP datagrams of 30 bytes to a server behind the core, four at a time; each comes back as a packet
 * of data_size bytes (the 10 MHz phone's RLC holds 512). The link's time from its address to the last one is its rate. */
enum { data_size = 458, data_window = 4, data_again = 5000 };
static unsigned data;
bool tower_host_on(void) { return data != 0; }
void tower_host_up(const uint8_t *ip, size_t size) { server_echo(ip, size, data_size); }
size_t tower_host_down(const uint8_t ue[4], uint8_t *ip, size_t capacity)
{
	(void)ue;
	return capacity < data_size ? 0 : server_next(ip);
}
static void hold_up(void *arg, const uint8_t ip[4], const uint8_t dns[4])
{
	(void)arg; (void)ip; (void)dns;
	up_at = now;
	ups++;
	taken = put;	/* what the server still held for the last link */
	if (rel_state >= 0) sent = answers = 0;
	res->ta_sent = res->ta_acked = res->ta_dead = res->acks = res->blind = res->false_ack = 0;	/* of the link */
}
static size_t hold_ul(void *arg, uint8_t *b, size_t cap)
{
	static const uint8_t ping[] = {0x45, 0, 0, 36, 0, 1, 0x40, 0, 64, 1, 0, 0, 10, 45, 0, 2, 10, 45, 0, 1,
				       8, 0, 0, 0, 0, 7, 0, 1, 'n', 'o', 'm', 'o', 'd', 'e', 'm', '!'};
	(void)arg;
	res->reused += lte_ue_get()->facts.rrc_release;	/* the phone has read the release: no packet may leave any more */
	if (data) {
		if (sent > answers && now - ping_at > data_again * MS) sent = answers;	/* asked again */
		if (sent == pings || sent - answers >= data_window || cap < 58) return 0;
		sent++;
		ping_at = now;
		memset(b + 28, (int)sent, 30);
		return udp_build(b, net.ue_ip, server, 50000, 7, sent + 256 * ups, 30);
	}
	if (sent > answers ? now - ping_at < 2e3 * MS : sent == pings && !cfg.release && rel_state < 0) return 0;	/* one at a time, 2 s for the answer */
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
	const bool one = data ? size == data_size && ip[9] == 17 : size == ping_size && ip[9] == 1 && ip[20] == 0;
	answers += one;
	after_answers += one && rel_done && up_at > rel_at;
	if (data && sent < answers) sent = answers;	/* a late answer to one asked again */
	if (data && answers >= pings && !res->answered) res->link_ms = (unsigned)((now - up_at) / MS);
	res->answered |= rel_state >= 0 ? after_answers >= 3 : cfg.release ? ups > 1 && answers >= 3 : answers >= pings;
	if (answers > res->packets) res->packets = answers, res->link_s = (unsigned)((now - up_at) / MS / 1000);	/* the longest link */
}
static bool over(void) { return long_s ? up_at && now - up_at > long_s * 1e3 * MS : rel_state >= 0 && !rel_done && now - t_start > 60e3 * MS ? true : cfg.tower || cfg.release || data || rel_state >= 0 ? res->answered : res->attached; }
static bool hold_keep(void *arg)
{
	(void)arg;
	if (cfg.release && ups == 1 && answers >= 3 && !let_go) let_go = true, tower_attach_release(&link_);
	return !over();
}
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

int main(int argc, char **argv)
{
	static const struct config all[] = {
		/* name, tower, crystal, stored, SI window, SR hold, decode time, loss %, least % answered (normal: attached) */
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
		{"tower, released, and back", true, -20000, -20000, 10, 10, 1.0, 0, 95, .release = true},
		{"normal, released, and back", false, -10000, -10000, 20, 0, 1.0, 0, 95, .release = true},
	};
	unsigned runs = 40, grant = 173, failed = 0, only = 99, seed0 = 1;
	for (int i = 1; i < argc; i++) {
		if (!strcmp(argv[i], "-v")) verbose = true;
		else if (argv[i][0] == '-') only = (unsigned)atoi(argv[i] + 1);
		else if (argv[i][0] == 'g') grant = (unsigned)atoi(argv[i] + 1);
		else if (argv[i][0] == 'z') ping_size = (uint8_t)MAX(atoi(argv[i] + 1), 36);
		else if (argv[i][0] == 'p') pings = (unsigned)atoi(argv[i] + 1);
		else if (argv[i][0] == 'd') data = pings = (unsigned)atoi(argv[i] + 1);
		else if (argv[i][0] == 'r') rel_state = atoi(argv[i] + 1);
		else if (argv[i][0] == 't') rel_ms = (unsigned)atoi(argv[i] + 1);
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
		const unsigned crashed = fork_runs(r, runs, seed0);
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
		unsigned at[5] = {0};
		for (unsigned i = 0; i < runs; i++) at[0] += r[i].after_tx, at[1] += r[i].after_cipher, at[2] += r[i].old_key, at[3] += r[i].rel_done, at[4] += r[i].rel_read;
		reused += at[0] + at[1] + at[2];
		const bool ok = !crashed && !reused && (cfg.tower || cfg.release || data || rel_state >= 0 ? answered : attached) * 100 >= cfg.min_ok * runs;
		failed += !ok;
		printf("%-36s %4u/%-3u %3u/%-3u %6u/%-6u %6.2f %6.1f us %5.0f Hz %4u late, %u in %u s%s %s", cfg.name, answered, runs, attached, runs,
		       r[runs / 2].ms, r[runs * 9 / 10].ms, (double)tries / runs, drift, hz, late, packets, longest, reused ? " KEYS MISUSED" : "", ok ? "ok" : "FAIL");
		printf(crashed ? " (%u crashed)\n" : "\n", crashed);
		if (rel_state >= 0 || getenv("ATTACK")) printf("  release in state %d + %u ms: done in %u runs, read by the phone in %u; after the phone read it: %u cipher calls, %u blocks sent; keys of an earlier sign-in used %u times\n", rel_state, rel_ms, at[3], at[4], at[1], at[0], at[2]);
		if (data) {	/* the links that brought all of it: their time, the rate of the middle one */
			unsigned n = 0;
			for (unsigned i = 0; i < runs; i++) if (r[i].answered) r[n++].ms = r[i].link_ms;
			qsort(r, n, sizeof(*r), by_ms);
			printf("  data: %u x %u bytes down in %u of %u runs; the link needed %u ms (middle), %u ms (9 of 10): %u bytes a second\n", data, (unsigned)data_size,
			       n, runs, n ? r[n / 2].ms : 0, n ? r[n * 9 / 10].ms : 0, n && r[n / 2].ms ? data * data_size * 1000U / r[n / 2].ms : 0);
		}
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
