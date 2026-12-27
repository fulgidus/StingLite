/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* nr_phone: the 5G phone, work in progress. The console is the "nr" task on core 1.
 * NR_PHONE_REAL (CMakeLists.txt): the build for a real card and a cell that is not ours. It knows the search, sib1 and one command that sends: try. */
#if NR_PHONE_REAL && !defined(S3_LTE_NAS_IMEISV)
#error "NR_PHONE_REAL: the private header must define S3_LTE_NAS_IMEISV"
#endif
#include <errno.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "esp_idf_version.h"
#include "esp_rom_crc.h"
#include "esp_system.h"

#include <esp_sdr/esp_sdr.h>
#include <esp_sdr/esp_sdr_rx.h>

#include "board_xtal.h"
#include "lab_shell.h"
#include "lte_phy_internal.h"
#include "nr_dl.h"
#include "nr_connect.h"
#include "nr_call.h"
#include "voice.h"
#include "nr_air.h"
#include "scan.h"
#include "sdr_os.h"

#define P sdr_console_printf
static const char build_stamp[] = LTE_BUILD_STAMP;
#if NR_BENCH
void bench(char **w, int n);
#endif

static bool g_stored;		/* the crystal value came from NVS */
static struct nr_air g_link;

static int g_gain = 60;	/* the receiver's */

static void search(int band, int32_t khz)
{
	esp_sdr_fastlock_enable(0);	/* it knows whole MHz only, the search tunes between them */
	/* The search captures in bank 0 only and works in the two others, which lie side by side. */
	_Static_assert(SCAN_FLOATS * sizeof(float) <= 2 * 65536, "the search fits two banks");
	(void)scan_init((float *)esp_sdr_rx_ring_bank(2));
	(void)esp_sdr_rx_set_gain(g_gain);
	nr_scan(band, khz, g_stored);
}

static int32_t khz_of(const char *mhz) { return (int32_t)(strtof(mhz, NULL) * 100.0f + 0.5f) * 10; }

/* sib1 <SSB MHz> [PCI] [times]: finds the cell, reads its SIB1. The message names a place: shown are its size, checksum and what the
 * phone needs of it. */
static int cmd_sib1(int32_t khz, int pci, int times)
{
	const struct nr_found *f = NULL;
	int n = 0, good = 0;
	/* The gain by the level of the SSB: 34 dB under full scale, some 0.8 dB a step. Lower, a weak cell drowns in the receiver's own noise; higher, a loaded one is cut off. */
	for (int looks = 3; looks; looks--) {
		const int before = g_gain;
		search(0, khz);
		f = nr_scan_found(&n);
		for (; n && (!f->c.mib || f->u != 1 || (pci >= 0 && f->c.pci != pci)); n--) f++;
		g_gain = n ? before + (int)(1.25f * (-34.0f - f->c.signal_db)) : 60;
		g_gain = g_gain < 40 ? 40 : g_gain > 70 ? 70 : g_gain;
		if (n && abs(g_gain - before) <= 8) break;
	}
	if (!n) {
		P("sib1: no such cell\n");
		return -1;
	}
	(void)esp_sdr_rx_set_gain(g_gain);
	g_link = (struct nr_air){.camp = {.ssb_khz = f->khz, .pci = f->c.pci, .ssb = f->c.ssb, .kssb = f->c.kssb, .coreset0 = f->c.coreset0, .ss0 = f->c.ss0, .first_pilot = f->c.dmrs}};
	int rc = nr_air_start(&g_link, f->t_pss, f->c.sfn, f->c.half, f->hz, esp_sdr_get_freq_corr_ppb());
	for (int i = 0; i < times && rc >= 0; i++) {
		uint8_t out[160];
		rc = nr_air_sib1(&g_link, 200, out);
		const struct nr_sib1 *s = &g_link.camp.sib;
		if (rc > 0) good++;
		if (rc > 0 && good == 1)
			P("sib1: PCI %d: %d bytes, checksum %08lx; uplink %d blocks from %ld kHz, preamble: index %d, block %d, %d numbers, zone %d; window %d, contention %d ms, "
			  "Msg3 rows %d, PUCCH set %d; lists %d networks%s\n", g_link.camp.pci, rc, (unsigned long)esp_rom_crc32_le(0, out, (uint32_t)rc), s->up.prbs, (long)g_link.camp.up_khz,
			  s->prach_index, s->prach_start, s->preambles, s->prach_zone, s->ra_window_slots, s->contention_sf, s->npusch, s->pucch_set, s->networks, s->reserved ? ", reserved for the operator" : "");
		else P("sib1: try %d: %d, late %.1f samples\n", i + 1, rc, (double)g_link.late);
	}
	P("sib1: %d of %d read, offset %.0f Hz, clock %ld ppb (%d)\n", good, times, (double)g_link.camp.rx.cfo_hz, (long)g_link.ppb, rc);
	return good ? 0 : -1;
}

#if CONFIG_NR_PHONE_ALLOW_TX
static struct s3_softsim_profile g_card;	/* never printed */
#ifndef NR_HOME_DIGITS	/* how many digits the code of the card's network has; the private header may say 3 */
#define NR_HOME_DIGITS 2
#endif
static uint8_t g_home = NR_HOME_DIGITS;
static struct s3_softsim_sequence g_sequence;
static struct nr_ue ue;
static struct nr_connection c;
enum { after_refusal_ms = 1000 };	/* the cell may say more: a release, where to go instead */
static const char *const names[] = {"idle", "set-up", "signing in", "secure", "registered", "online", "refused"};

/* What the network said beside its cause, as shapes: the numbers of its NAS messages, the refusal's elements by tag and size, its two waiting times, the release. */
static void told(const char *who)
{
	const uint8_t r = ue.release;
	P("%s: heard", who);
	for (int i = 0; i < ue.heard_n; i++) P(" %02x", ue.heard[i]);
	P("; refusal: %d bytes, %s, behind the cause (tag:bytes)", ue.refusal[0], !ue.refusal[0] ? "none taken" : ue.refusal[1] ? "signed" : "in the clear");
	for (size_t i = 2; i < sizeof(ue.refusal) && ue.refusal[i]; i += 2) P(" %02x:%d", ue.refusal[i], ue.refusal[i + 1]);
	if (ue.refusal[0]) P("; T3346 %ld s, T3502 %ld s (-1: not said, -2: off)", (long)ue.wait_s[0], (long)ue.wait_s[1]);
	P("; release %02x: %s%s%s%s\n", r,
	  !ue.released ? "none" : !(r & 0x20) ? "plain" : r & 0x80 ? "to LTE" : "to another 5G frequency", r & 0x10 ? ", cells' priorities" : "", r & 8 ? ", to inactive" : "", r & 4 ? ", this frequency put back" : "");
}

/* A new phone with the card in the cell of the last sib1: connected, its registration on the way. */
static int enter(int gain, int more, int tries, bool texts)
{
	const struct nr_sib1 *s = &g_link.camp.sib;
	const int rc = nr_access_prepare(&g_link, 0);
	memset(&ue, 0, sizeof(ue));
	ue.no_texts = !texts, ue.home_digits = g_home;
	nr_ue_init(&ue, &g_card, &g_sequence);
	nr_ue_cell(&ue, s->mcc, s->mnc, s->mnc_digits);
	c = (struct nr_connection){.air = &g_link, .ue = &ue, .gain = gain, .msg3_gain = more};
	return rc ? rc : nr_connect(&c, tries);
}
/* Signs off; what ended the connection. */
static int leave(void)
{
	int rc = nr_ue_leave(&ue);
	for (const int64_t t = sdr_uptime_ms(); rc == 0 && sdr_uptime_ms() - t < 1500;) rc = nr_connection_step(&c);
	return rc;
}
#endif

#if CONFIG_NR_PHONE_ALLOW_TX && !NR_PHONE_REAL
/* The card: only of a test network, since its number goes out unprotected. */
static bool hex16(const char *t, uint8_t out[16])
{
	for (int i = 0; i < 16; i++) {
		unsigned v;
		if (sscanf(t + 2 * i, "%2x", &v) != 1) return false;
		out[i] = (uint8_t)v;
	}
	return strlen(t) == 32;
}
static void cmd_card(char **w, int n)
{
	memset(&g_card, 0, sizeof(g_card));
	memset(&g_sequence, 0, sizeof(g_sequence));
	const bool test = !strncmp(w[1], "001", 3) || !strncmp(w[1], "999", 3);
	if (!test || strlen(w[1]) != 15 || !hex16(w[2], g_card.key) || !hex16(w[3], g_card.opc)) {
		memset(&g_card, 0, sizeof(g_card));
		P("card: refused (%s)\n", test ? "malformed" : "only test networks, MCC 001 and 999");
		return;
	}
	memcpy(g_card.imsi, w[1], 16);
	g_home = n > 4 ? (uint8_t)atoi(w[4]) : 0;
	P("card: ready\n");
}

/* Ping to the cell and one question to its name server, made by hand. */
static struct { int sent, answered, dns, last_ms, worst_ms; int64_t sum_ms, at[16]; } g_ping;
static uint16_t ones(const uint8_t *p, size_t n, uint32_t sum)
{
	for (size_t i = 0; i < n; i++) sum += i % 2 ? p[i] : (uint32_t)p[i] << 8;
	while (sum >> 16) sum = (sum & 0xffff) + (sum >> 16);
	return (uint16_t)~sum;
}
static int send_ip(struct nr_ue *u, uint8_t *p, size_t size, int protocol, const uint8_t to[4])
{
	static uint16_t id;
	const uint8_t head[12] = {0x45, 0, (uint8_t)(size >> 8), (uint8_t)size, (uint8_t)(++id >> 8), (uint8_t)id, 0, 0, 64, (uint8_t)protocol, 0, 0};
	memcpy(p, head, 12), memcpy(p + 12, u->ip, 4), memcpy(p + 16, to, 4);
	const uint16_t sum = ones(p, 20, 0);
	p[10] = (uint8_t)(sum >> 8), p[11] = (uint8_t)sum;
	return nr_ue_send_ip(u, p, size);
}
static int ping(struct nr_ue *u, const uint8_t to[4])
{
	uint8_t p[28 + 32] = {[20] = 8, [24] = 0x4e, [25] = 0x52};
	const int k = g_ping.sent;
	p[26] = (uint8_t)(k >> 8), p[27] = (uint8_t)k;
	for (int i = 28; i < 60; i++) p[i] = (uint8_t)i;
	const uint16_t sum = ones(p + 20, 40, 0);
	p[22] = (uint8_t)(sum >> 8), p[23] = (uint8_t)sum;
	const int rc = send_ip(u, p, sizeof(p), 1, to);
	if (rc == 0) g_ping.at[k % 16] = sdr_uptime_ms(), g_ping.sent++;
	return rc;
}
static int ask_name(struct nr_ue *u)
{
	static const uint8_t question[] = {0xc0, 0x00, 0, 53, 0, 0, 0, 0, 0xab, 0xcd, 1, 0, 0, 1, 0, 0, 0, 0, 0, 0, 5, 't', 'o', 'w', 'e', 'r', 3, 'l', 'a', 'b', 0, 0, 1, 0, 1};
	uint8_t p[20 + sizeof(question)] = {0};
	memcpy(p + 20, question, sizeof(question));
	p[25] = sizeof(question);	/* UDP's length; no checksum: allowed over IPv4 */
	return send_ip(u, p, sizeof(p), 17, u->dns);
}
#if CONFIG_AMR_NB	/* voice <0|1|2|3> [core]: from the next signin on: beside the radio, no call: 1: code and decode, 3: only code; 2: a call with the other card's phone; 4: with the PC
 * behind the cell (10.45.2.1, UDP port 4750) */
static int g_voice, g_voice_core;
static struct nr_call g_call;
static const uint8_t g_far[4] = {10, 45, 2, 1};
static int call_send(void *context, const uint8_t *p, size_t size)
{
	uint8_t q[20 + 8 + 4 + NR_CALL_BUNDLE * NR_CALL_FRAME] = {[20] = 4750 >> 8, 4750 & 255, 4750 >> 8, 4750 & 255, 0, (uint8_t)(8 + size)};	/* no checksum: allowed over IPv4 */
	if (g_voice != 4) return nr_ue_send_ip(context, p, size);
	if (size > 20 && nr_ue_waiting(context) > 250) return -EAGAIN;	/* speech: rather a gap than a queue that only delays */
	memcpy(q + 28, p, size);
	return send_ip(context, q, 28 + size, 17, g_far);
}
/* In every turn of the connected phone. The phone with the lower address calls, the other one answers. */
static void voice_step(struct nr_ue *u, bool online)
{
	static bool on;
	const uint32_t now = (uint32_t)sdr_uptime_ms();
	const bool want = online && ((g_voice & 1) || (g_voice && g_call.state == NR_CALL_TALKING));
	if (online && g_voice == 2 && g_call.state == NR_CALL_IDLE && !(u->ip[3] & 1) && now % 5000 < 20)
		(void)nr_call_dial(&g_call, (const uint8_t[]){u->ip[0], u->ip[1], u->ip[2], (uint8_t)(u->ip[3] + 1)}, now);
	if (online && g_voice == 4 && g_call.state == NR_CALL_IDLE && now % 5000 < 20) (void)nr_call_dial(&g_call, g_far, now);
	if (g_call.state == NR_CALL_RINGING) (void)nr_call_answer(&g_call, now);
	if (!(g_voice & 1)) nr_call_tick(&g_call, now);
	if (want && !on) P("voice: start %d\n", voice_start(g_voice_core, g_voice == 1 ? VOICE_ECHO : g_voice == 3 ? VOICE_TALK : VOICE_CALL)), on = true;
	if (on) voice_turn(&g_call);
	static uint32_t told;
	if (on && (!want || now - told > 10000)) {
		struct voice_stats s;
		voice_read(&s);
		told = now;
		P("voice: %lu frames, %lu us each, longest %lu, %lu begun too late, now %lu ms behind; heard %lu, missing %lu, level %lu; stack unused %lu | call: sent %lu, came %lu, missed %lu, late %lu, dropped %lu, there and back %u ms\n",
		  (unsigned long)s.frames, (unsigned long)s.us, (unsigned long)s.most_us, (unsigned long)s.late, (unsigned long)s.behind, (unsigned long)s.heard, (unsigned long)s.missing, (unsigned long)s.level, (unsigned long)s.stack,
		  (unsigned long)g_call.sent, (unsigned long)g_call.received, (unsigned long)g_call.missed, (unsigned long)g_call.late, (unsigned long)g_call.dropped, g_call.rtt_ms);
	}
	if (on && !online) nr_call_end(&g_call);
	if (on && !want) voice_stop(), on = false;
}
#endif
static void ip_in(void *context, const uint8_t *p, size_t size)
{
	(void)context;
#if CONFIG_AMR_NB
	const bool far = size > 28 && p[9] == 17 && !memcmp(p + 12, g_far, 4);
	if (nr_call_in(&g_call, far ? p + 28 : p, far ? size - 28 : size, (uint32_t)sdr_uptime_ms())) return;
#endif
	if (size >= 28 && p[9] == 1 && p[20] == 0) {
		const int k = p[26] << 8 | p[27], ms = (int)(sdr_uptime_ms() - g_ping.at[k % 16]);
		if (k >= g_ping.sent || g_ping.sent - k > 16) return;
		g_ping.answered++, g_ping.sum_ms += ms, g_ping.last_ms = ms;
		if (ms > g_ping.worst_ms) g_ping.worst_ms = ms;
	} else if (size >= 45 && p[9] == 17 && p[28] == 0xab && p[29] == 0xcd) {
		g_ping.dns = (p[31] & 15) == 0 && p[35] ? 1 : -1;
	}
}

/* signin <SSB MHz> <seconds> [preamble's step] [step]: search, SIB1, access, registration, then a ping a second and one DNS question; at
 * the end the phone signs off. */
static void cmd_signin(int32_t khz, int seconds, int gain, int more)
{
	if (!g_card.imsi[0]) {
		P("signin: no card\n");
		return;
	}
	const int64_t t0 = sdr_uptime_ms();
	if (cmd_sib1(khz, -1, 1) != 0) {
		P("signin: no cell; end\n");
		return;
	}
	const struct nr_sib1 *s = &g_link.camp.sib;
	if ((s->mcc != 1 && s->mcc != 999) || memcmp(g_card.imsi, s->mcc == 1 ? "001" : "999", 3)) {
		P("signin: refused: not the card's test network\n");
		return;
	}
	memset(&g_ping, 0, sizeof(g_ping));
#if CONFIG_AMR_NB
	g_call = (struct nr_call){.send = call_send, .context = &ue, .bundle = 14, .margin = 14};
	nr_call_init(&g_call);
#endif
	int rc = enter(gain, more, 5, true);
	ue.ip_in = ip_in;
	P("signin: access %d (%d tries, step %d) after %d ms\n", rc, c.n.accesses, (int)c.access.step, (int)(sdr_uptime_ms() - t0));
	int state = -1, lost = 0;
	int64_t online = 0, next = 0, asked = 0, end = sdr_uptime_ms() + 15000;	/* the longest a sign-in may take */
	while (rc == 0 && sdr_uptime_ms() < end) {
		rc = nr_connection_step(&c);
		const int64_t now = sdr_uptime_ms();
		if (rc == -ETIMEDOUT || (rc == -ECONNRESET && online && ue.state != NR_UE_REFUSED)) {	/* back: the cell anew, then a service request */
			P("signin: link lost (%d) after %d ms\n", rc, (int)(now - t0));
			lost++;
			nr_ue_lost(&ue);
			rc = cmd_sib1(khz, g_link.camp.pci, 1) ? -ENODEV : nr_connect(&c, 5);
			P("signin: back (%d) in %d ms\n", rc, (int)(sdr_uptime_ms() - now));
			next = sdr_uptime_ms();
			continue;
		}
		if (ue.state != state) {
			state = ue.state;
			P("signin: %s after %d ms%s\n", names[state], (int)(now - t0), state == NR_UE_REFUSED ? " (see cause)" : "");
			if (state == NR_UE_REFUSED) end = now + after_refusal_ms;
			if (state == NR_UE_ONLINE && !online) {
				P("signin: address %d.%d.%d.%d, name server %d.%d.%d.%d\n", ue.ip[0], ue.ip[1], ue.ip[2], ue.ip[3], ue.dns[0], ue.dns[1], ue.dns[2], ue.dns[3]);
				/* The algorithms in use, by their numbers (NEA, NIA; 0: none), never keys. We take no integrity but NIA2. */
				const struct nr_link *k = &ue.link;
				P("keys: NAS cipher %d integrity %d, radio cipher %d integrity %d (data bearer: integrity %d)\n", ue.nas.on ? ue.nas.nea : 0, ue.nas.on ? 2 : 0,
				  k->cipher_tx && k->cipher_rx ? k->nea : 0, k->secure ? 2 : 0, k->secure && k->rb[NR_DRB].cfg.integrity ? 2 : 0);
				online = now, next = now, end = now + 1000LL * seconds;
			}
		}
#if CONFIG_AMR_NB
		voice_step(&ue, state == NR_UE_ONLINE && now < end - 1500);
#endif
		if (state != NR_UE_ONLINE) continue;
		if (!g_ping.dns && now - asked > 3000 && ask_name(&ue) == 0) asked = now;
		if (now >= next && now < end - 1500) {
			(void)ping(&ue, ue.dns);
			next += 1000;
			if (g_ping.sent % 10 == 0)
				P("ping: %d sent, %d answered, last %d ms, worst %d; dns %d; late %.1f, clock %ld ppb\n", g_ping.sent, g_ping.answered, g_ping.last_ms, g_ping.worst_ms, g_ping.dns,
				  (double)g_link.late, (long)g_link.ppb);
		}
	}
#if CONFIG_AMR_NB
	voice_step(&ue, false);		/* also when the connection broke off */
#endif
	P("signin: %s (%d), cause %d/%d; pings %d of %d, mean %d ms, worst %d; dns %s; link lost %d times; down %d blocks, %d again, %d unread, error %d; up %d orders, %d again; %d too late, asked %d times by access, %d by request; "
	  "ready after an order %d us, after a block %d us; stack unused %u\n",
	  online ? "was online" : "NOT online", rc, ue.cause, ue.session_cause, g_ping.answered, g_ping.sent, g_ping.answered ? (int)(g_ping.sum_ms / g_ping.answered) : 0, g_ping.worst_ms,
	  g_ping.dns > 0 ? "answered" : g_ping.dns ? "refused" : "no answer", lost, c.n.blocks, c.n.repeats, c.n.unread, c.n.error, c.n.orders, c.n.again, c.n.late, c.n.asked, c.n.requests, c.n.up_us, c.n.answer_us,
	  (unsigned)uxTaskGetStackHighWaterMark(NULL));
	if (state == NR_UE_REFUSED) told("signin");
	if (rc == 0 && state != NR_UE_REFUSED) rc = leave();
	P("signin: signed off%s; end\n", rc == -ECONNRESET ? ", the cell let go" : "");
}
#endif
#if NR_PHONE_REAL
/* The card comes by the console's `softsim load`, which shows nothing of it; gone after the try and at every reset. */
static int sim_install(const char *hex, size_t len)
{
	memset(&g_sequence, 0, sizeof(g_sequence));
	return s3_softsim_decode(hex, len, &g_card);
}
static bool sim_loaded(void) { return g_card.imsi[0]; }
static const char *sim_clear(void)
{
	s3_softsim_profile_clear(&g_card);
	return "SoftSIM profile empty";
}

/* try <SSB MHz> <PCI>: one access, one registration, one data session without any data, signed off again. One a start: another one needs a
 * reset. It ends at the first refusal of any kind, at a lost link, or after 15 s. One line tells how far it came, with the standard's cause
 * numbers and nothing that names the card, the board, the network or the address. */
static void cmd_try(int32_t khz, int pci)
{
	static bool used;
	const char *how = "time is up";
	if (used || !sim_loaded() || !strcmp(S3_LTE_NAS_IMEISV, "0000000000000001")) {
		P("try: not started: %s; end\n", used ? "one try a start" : sim_loaded() ? "no device number in this build" : "no card");
		return;
	}
	if (cmd_sib1(khz, pci, 1) != 0 || g_link.camp.pci != pci) {
		P("try: not started: cell %d not read, nothing sent; end\n", pci);
		return;
	}
	used = true;
	int highest = 0, ups = 0, out = 0;
	uint8_t sizes[12];	/* of the first uplink orders */
	const int64_t t0 = sdr_uptime_ms();
	int rc = enter(8, 17, 1, false);	/* waiting texts would be taken here and lost for the card's owner */
	const int entered = rc;
	if (rc) how = "no connection";
	int64_t end = t0 + 15000, sent = 0, first = 0, refused = 0;	/* the last message of the set-up is through; the first block after it */
	while (rc == 0 && sdr_uptime_ms() < end) {
		rc = nr_connection_step(&c);
		const int64_t now = sdr_uptime_ms();
		if (ups < c.n.orders && ups++ < (int)sizeof(sizes)) sizes[ups - 1] = (uint8_t)c.up_bytes;	/* one order a step */
		if (!sent && !nr_ue_waiting(&ue)) sent = now, out = ups;
		if (!first && c.n.blocks) first = now;
		if (refused) continue;
		if (ue.state == NR_UE_REFUSED) {
			how = "refused by the network", refused = now, end = now + after_refusal_ms;
			continue;
		}
		if (ue.state > highest) highest = ue.state;
		if (ue.cause) {
			how = "stopped by the phone: the network's proof or its security is not right";
			break;
		}
		if (ue.resyncs > 1) {	/* before the second one goes out */
			how = "stopped: the card's count does not fit twice";
			break;
		}
		if (ue.session_cause) {
			how = "registered, data session refused";
			break;
		}
		if (ue.unable) {
			how = "stopped: the cell's settings are more than this phone can do";
			break;
		}
		if (ue.state == NR_UE_ONLINE) {
			how = "complete";
			break;
		}
		if (rc) how = rc == -ETIMEDOUT ? "link lost" : ue.released ? "released by the network" : "ended";
	}
	const int64_t over = sdr_uptime_ms(), *at = c.access.at_ms, times[] = {at[NR_AT_PREAMBLE], at[NR_AT_RESPONSE], at[NR_AT_MSG3], at[NR_AT_MSG4], at[NR_AT_ANSWER], sent, first, refused, ue.released ? over : 0};
	const int ms = (int)((refused ? refused : over) - t0), nas = ue.nas.on ? ue.nas.nea : 0, radio = ue.link.cipher_tx && ue.link.cipher_rx ? ue.link.nea : 0, secure = ue.link.secure ? 2 : 0;
	/* Signing off is only for a phone the network has let in. */
	const bool off = rc == 0 && ue.registered && ue.state >= NR_UE_SECURE && ue.state != NR_UE_REFUSED;
	if (off) (void)leave();
	P("try: ms to preamble, response, Msg3, Msg4, its answer, set-up out, first block, refusal, release:");
	for (size_t i = 0; i < sizeof(times) / sizeof(times[0]); i++) P(" %d", times[i] ? (int)(times[i] - t0) : -1);
	P("; set-up out with %d uplink orders, bytes of the first:", out);
	for (int i = 0; i < ups && i < (int)sizeof(sizes); i++) P(" %d", sizes[i]);
	P("\n");
	told("try");
	P("try: %s after %d ms; access %d, step %d (%d), furthest: %s; cause %d, session cause %d, count set right %d times; NAS cipher %d, radio cipher %d integrity %d; down %d blocks, %d again, %d unread, up %d orders, %d again, %d too late, %d not possible (%d want a channel report); error %d%s; end\n",
	  how, ms, entered, (int)c.access.step, c.access.error, names[highest], ue.cause, ue.session_cause, ue.resyncs, nas, radio, secure, c.n.blocks, c.n.repeats, c.n.unread, c.n.orders, c.n.again, c.n.late, c.n.odd, c.n.reports, c.n.error, off ? "; signed off" : "");
	memset(&ue, 0, sizeof(ue)), memset(&g_sequence, 0, sizeof(g_sequence));
	s3_softsim_profile_clear(&g_card);
}
#else
static int sim_install(const char *hex, size_t len) { (void)hex; (void)len; return -1; }
static bool sim_loaded(void) { return false; }
static const char *sim_clear(void) { return "no SIM in this firmware"; }
#endif

static bool run(char **w, int n)
{
#if CONFIG_NR_PHONE_ALLOW_TX && !NR_PHONE_REAL
	if (!strcmp(w[0], "card") && n >= 4) {
		cmd_card(w, n);
		return true;
	}
#if CONFIG_AMR_NB
	if (!strcmp(w[0], "voice") && n >= 2) {
		g_voice = atoi(w[1]), g_voice_core = n > 2 && atoi(w[2]);
		P("voice: %d on core %d from the next signin on\n", g_voice, g_voice_core);
		return true;
	}
#endif
	if (!strcmp(w[0], "signin") && n >= 3) {
		cmd_signin(khz_of(w[1]), atoi(w[2]), n > 3 ? atoi(w[3]) : 8, n > 4 ? atoi(w[4]) : 8);
		return true;
	}
#endif
#if NR_PHONE_REAL
	if (!strcmp(w[0], "try") && n == 3) {
		cmd_try(khz_of(w[1]), atoi(w[2]));
		return true;
	}
#endif
	if (!strcmp(w[0], "sib1") && n >= 2) {
		(void)cmd_sib1(khz_of(w[1]), n > 2 ? atoi(w[2]) : -1, n > 3 ? atoi(w[3]) : 1);
		return true;
	}
	if (!strcmp(w[0], "nr") && n <= 2) {
		search(n == 2 && atoi(w[1]) < 100 ? atoi(w[1]) : 0, n == 2 && atoi(w[1]) >= 100 ? khz_of(w[1]) : 0);
		return true;
	}
#if NR_BENCH
	if (!strcmp(w[0], "bench")) {
		bench(w, n);
		return true;
	}
#endif
	(void)w, (void)n;
	return false;
}

static void nr_task(void *arg)
{
	(void)arg;
	int32_t ppb = 0;
	g_stored = board_xtal_load(&ppb) == 0;
	int rc = sdr_phy_worker_start();
	if (rc == 0) rc = esp_sdr_set_freq_corr_ppb(ppb);
	if (rc == 0) rc = esp_sdr_init();
	if (rc == 0) rc = esp_sdr_rx_set_lpf(0);
	nr_front_init();
	P("nr_phone %s idf %s reset=%d: %s (%d); crystal %ld ppb (%s)\n", build_stamp, IDF_VER, (int)esp_reset_reason(), rc ? "start failed" : "ready", rc, (long)ppb,
	  g_stored ? "stored" : "not measured yet");
	static const struct lab_shell shell = {build_stamp, sim_install, sim_loaded, sim_clear, run};
	lab_shell_run(&shell);
}

void app_main(void)
{
	sdr_os_init();
	esp_log_set_vprintf(sdr_console_vprintf);
	if (xTaskCreatePinnedToCore(nr_task, "nr", 20480, NULL, 5, NULL, 1) != pdPASS) P("nr_phone: no memory for the task\n");
}
