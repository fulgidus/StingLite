/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* lte_sockets: LTE brought up like the Wi-Fi station example, then plain BSD sockets: getaddrinfo, a UDP and a
 * TCP DNS lookup, and UDP again after a link loss. Guide: docs/sockets.md. */
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "freertos/task.h"

#include "esp_event.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "lwip/netdb.h"
#include "lwip/sockets.h"

#include "lab_shell.h"
#include "lte_netif.h"
#include "sdr_os.h"

/* The lab's USB console (end of this file, not LTE API): starts its task (core 0, low priority): `version`,
 * `reset`, `softsim load|status|clear`, `link <minutes>`. ESP_LOG goes through the same writer from here on. */
void lab_console_start(void);
static volatile unsigned lab_minutes; /* the console's `link <minutes>`, typed before the SIM: hold a link instead of the steps */

#define HOST	   "example.com"
#define TRIES	   3
#define IP_WAIT_MS   120000 /* for an address: a few sign-ins */
#define IO_WAIT_S    10	    /* for one answer */

static const char *TAG = "lte_sockets";

static EventGroupHandle_t events;
#define GOT_IP_BIT  BIT0 /* the link has an address now */
#define STOPPED_BIT BIT1 /* the library is at rest */

static volatile unsigned losses; /* "lost ip" events so far */

static void on_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
	(void)arg;
	if (base == IP_EVENT && id == IP_EVENT_PPP_GOT_IP) {
		const ip_event_got_ip_t *event = data;
		ESP_LOGI(TAG, "got ip: " IPSTR, IP2STR(&event->ip_info.ip));
		xEventGroupSetBits(events, GOT_IP_BIT);
	} else if (base == IP_EVENT && id == IP_EVENT_PPP_LOST_IP) {
		xEventGroupClearBits(events, GOT_IP_BIT);
		losses++;
		ESP_LOGI(TAG, "lost ip");
	} else if (base == LTE_EVENT && id == LTE_EVENT_STARTED) {
		ESP_LOGI(TAG, "LTE started: the radio is up");
	} else if (base == LTE_EVENT && id == LTE_EVENT_CONNECTING) {
		const struct lte_event_connecting *event = data;
		ESP_LOGI(TAG, "signing in (try %u, %u failed in a row)", (unsigned)event->attempt, (unsigned)event->fails);
	} else if (base == LTE_EVENT && id == LTE_EVENT_CONNECTED) {
		const struct lte_event_connected *event = data;
		ESP_LOGI(TAG, "LTE connected: address " IPSTR ", DNS server " IPSTR, IP2STR(&event->ip), IP2STR(&event->dns));
	} else if (base == LTE_EVENT && id == LTE_EVENT_DISCONNECTED) {
		const struct lte_event_disconnected *event = data;
		char next[32] = "no new sign-in";
		if (event->retry) snprintf(next, sizeof(next), "next sign-in in %u ms", (unsigned)event->retry_in_ms);
		ESP_LOGI(TAG, "%s: %s (stage %d, %u in a row without an address); %s",
			 event->had_ip ? "link ended" :
			 event->reason == LTE_UE_ERR_PREAMBLE_MADE ? "sign-in paused" : "sign-in failed",
			 lte_ue_err_text(event->reason), (int)event->stage,
			 (unsigned)event->fails, next);
	} else if (base == LTE_EVENT && id == LTE_EVENT_STOPPED) {
		xEventGroupClearBits(events, GOT_IP_BIT);
		xEventGroupSetBits(events, STOPPED_BIT);
		ESP_LOGI(TAG, "LTE stopped");
	}
}

static uint32_t now_ms(void)
{
	return (uint32_t)pdTICKS_TO_MS(xTaskGetTickCount());
}

/* true once the link has an address; false when the library stopped or none came in IP_WAIT_MS. */
static bool wait_for_ip(void)
{
	const EventBits_t bits = xEventGroupWaitBits(events, GOT_IP_BIT | STOPPED_BIT, pdFALSE, pdFALSE,
						     pdMS_TO_TICKS(IP_WAIT_MS));
	return (bits & GOT_IP_BIT) && !(bits & STOPPED_BIT);
}

/* A DNS lookup of HOST's IPv4 address (29 bytes for example.com). */
static size_t dns_query(uint8_t *out, uint16_t id)
{
	const uint8_t head[12] = {(uint8_t)(id >> 8), (uint8_t)id, 0x01, 0x00, 0x00, 0x01}, tail[5] = {0, 0, 1, 0, 1};
	size_t size = sizeof(head);
	memcpy(out, head, sizeof(head));
	for (const char *p = HOST; *p;) {
		const size_t label = strcspn(p, ".");
		out[size++] = (uint8_t)label;
		memcpy(out + size, p, label);
		size += label;
		p += label + (p[label] == '.');
	}
	memcpy(out + size, tail, sizeof(tail));
	return size + sizeof(tail);
}

/* The DNS server the network gave (port 53), as a socket address. */
static bool dns_server(esp_netif_t *lte, struct sockaddr_in *to)
{
	esp_netif_dns_info_t dns;
	if (esp_netif_get_dns_info(lte, ESP_NETIF_DNS_MAIN, &dns) != ESP_OK || dns.ip.u_addr.ip4.addr == 0) {
		return false;
	}
	*to = (struct sockaddr_in){.sin_family = AF_INET, .sin_port = htons(53)};
	to->sin_addr.s_addr = dns.ip.u_addr.ip4.addr;
	return true;
}

/* 1. The name lookup. */
static bool try_lookup(esp_netif_t *lte)
{
	(void)lte;
	const struct addrinfo hints = {.ai_family = AF_INET, .ai_socktype = SOCK_DGRAM};
	struct addrinfo *res = NULL;
	const int err = getaddrinfo(HOST, NULL, &hints, &res);
	if (err != 0 || res == NULL) {
		ESP_LOGW(TAG, "getaddrinfo(%s) failed (%d)", HOST, err);
		return false;
	}
	ESP_LOGI(TAG, "getaddrinfo(%s): %s", HOST, inet_ntoa(((const struct sockaddr_in *)res->ai_addr)->sin_addr));
	freeaddrinfo(res);
	return true;
}

/* A lookup at the network's DNS server over our own socket: one datagram out, one back; or over TCP: connect, send, read
 * the whole answer (there every message starts with its length), close. */
static bool exchange(esp_netif_t *lte, int type)
{
	const bool tcp = type == SOCK_STREAM;
	struct sockaddr_in to;
	if (!dns_server(lte, &to)) return false;
	const int s = socket(AF_INET, type, 0);
	if (s < 0) return false;
	const struct timeval wait = {.tv_sec = IO_WAIT_S};
	(void)setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, &wait, sizeof(wait));
	(void)setsockopt(s, SOL_SOCKET, SO_SNDTIMEO, &wait, sizeof(wait));

	uint8_t tx[66], rx[512];
	const size_t query = dns_query(tx + 2, 0x4c54), size = tcp ? query + 2 : query;
	tx[0] = 0;
	tx[1] = (uint8_t)query;
	size_t got = 0, want = tcp ? 2 : 12;
	if (connect(s, (const struct sockaddr *)&to, sizeof(to)) == 0 &&	/* TCP: lwIP gives up after about 18 s */
	    send(s, tcp ? tx : tx + 2, size, 0) == (ssize_t)size) {
		while (got < want && got < sizeof(rx)) {
			const int n = recv(s, rx + got, sizeof(rx) - got, 0);
			if (n <= 0) break;	/* closed, lost, or IO_WAIT_S without data */
			got += (size_t)n;
			if (tcp && got >= 2) want = 2U + ((size_t)rx[0] << 8 | rx[1]);
		}
	}
	const bool ok = got >= want;
	if (ok) ESP_LOGI(TAG, "%s: sent %u bytes to %s:53, got %u bytes back", tcp ? "tcp" : "udp", (unsigned)size, inet_ntoa(to.sin_addr), (unsigned)got);
	else ESP_LOGW(TAG, "%s: no whole answer (%u bytes, errno %d)", tcp ? "tcp" : "udp", (unsigned)got, errno);
	close(s);
	return ok;
}

static bool try_udp(esp_netif_t *lte) { return exchange(lte, SOCK_DGRAM); }
static bool try_tcp(esp_netif_t *lte) { return exchange(lte, SOCK_STREAM); }

/* One exchange, up to TRIES times, each on a link with an address; a try cut short by the link's end is
 * repeated on the next link. One line with its time and the heap. */
static bool run(const char *name, esp_netif_t *lte, bool (*try_once)(esp_netif_t *lte))
{
	const uint32_t t0 = now_ms();
	bool ok = false;
	for (int left = TRIES, again = TRIES; left > 0 && !ok && wait_for_ip(); left--) {
		const unsigned before = losses;
		ok = try_once(lte);
		if (!ok && losses != before && again-- > 0) left++;
	}
	ESP_LOGI(TAG, "step %s: %s after %u ms; lowest free heap so far %u bytes", name, ok ? "OK" : "FAIL",
		 (unsigned)(now_ms() - t0), (unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL));
	return ok;
}

/* 4. Stop and start again: a link loss and the next address; a new socket then works. Old UDP sockets stay usable, TCP
 * connections are gone. */
static void run_after_link_loss(esp_netif_t *lte)
{
	lte_netif_stop(lte);
	if (!(xEventGroupWaitBits(events, STOPPED_BIT, pdTRUE, pdFALSE, pdMS_TO_TICKS(30000)) & STOPPED_BIT) ||
	    lte_netif_start(lte) != ESP_OK) {
		ESP_LOGW(TAG, "after link loss: the library did not stop and start again");
		return;
	}
	(void)run("udp on a new socket after the link loss", lte, try_udp);
}

/* A lookup over UDP every 10 s for so many minutes; what came of it. */
static void keep_link(esp_netif_t *lte, unsigned minutes)
{
	const uint32_t t0 = now_ms();
	const unsigned lost = losses;
	unsigned asked = 0, answered = 0, slowest = 0;
	while (now_ms() - t0 < minutes * 60000U && wait_for_ip()) {
		const uint32_t t = now_ms();
		asked++;
		if (try_udp(lte)) {
			answered++;
			if (now_ms() - t > slowest) slowest = now_ms() - t;
		}
		while (now_ms() - t < 10000U) vTaskDelay(pdMS_TO_TICKS(100));
	}
	ESP_LOGI(TAG, "link: %u s, %u lookups, %u answered, the slowest after %u ms; %u links lost", (unsigned)((now_ms() - t0) / 1000U),
		 asked, answered, slowest, losses - lost);
}

void app_main(void)
{
	events = xEventGroupCreate();
	ESP_ERROR_CHECK(esp_netif_init());
	ESP_ERROR_CHECK(esp_event_loop_create_default());

	const struct lte_netif_config config = LTE_NETIF_CONFIG_DEFAULT();
	esp_netif_t *lte = lte_netif_create(&config);
	if (lte == NULL) {
		ESP_LOGE(TAG, "no memory for the LTE interface");
		return;
	}
	ESP_ERROR_CHECK(esp_event_handler_instance_register(LTE_EVENT, ESP_EVENT_ANY_ID, on_event, NULL, NULL));
	ESP_ERROR_CHECK(esp_event_handler_instance_register(IP_EVENT, IP_EVENT_PPP_GOT_IP, on_event, NULL, NULL));
	ESP_ERROR_CHECK(esp_event_handler_instance_register(IP_EVENT, IP_EVENT_PPP_LOST_IP, on_event, NULL, NULL));

	/* The SIM: the lab sends it over USB after every reset; a product calls lte_netif_set_sim(&sim) here. */
	lab_console_start();
	if (!lte_netif_has_sim()) ESP_LOGI(TAG, "waiting for the SIM (scripts/load_sim.py)");
	while (!lte_netif_has_sim()) vTaskDelay(pdMS_TO_TICKS(200));

	uint32_t t0 = now_ms();
	const esp_err_t err = lte_netif_start(lte);
	if (err != ESP_OK) {
		ESP_LOGE(TAG, "lte_netif_start failed: %s", esp_err_to_name(err));
		return;
	}
	ESP_LOGI(TAG, "lte_netif_start returned after %u ms", (unsigned)(now_ms() - t0));
	const bool ip = wait_for_ip();
	ESP_LOGI(TAG, "step address: %s after %u ms", ip ? "OK" : "FAIL", (unsigned)(now_ms() - t0));
	if (lab_minutes) {
		keep_link(lte, lab_minutes);
	} else {
		(void)run("lookup", lte, try_lookup);
		(void)run("udp", lte, try_udp);
		(void)run("tcp", lte, try_tcp);
		run_after_link_loss(lte);
	}

	t0 = now_ms();
	lte_netif_stop(lte);
	const bool stopped = xEventGroupWaitBits(events, STOPPED_BIT, pdFALSE, pdFALSE, pdMS_TO_TICKS(30000)) & STOPPED_BIT;
	ESP_LOGI(TAG, "lte_netif_stop: %s after %u ms", stopped ? "stopped" : "NOT stopped", (unsigned)(now_ms() - t0));
	struct lte_netif_stats stats;
	lte_netif_stats(&stats);
	ESP_LOGI(TAG, "sign-ins %u, with an address %u (given up as silent %u), packets up %u down %u, dropped up %u down %u",
		 (unsigned)stats.links, (unsigned)stats.bearers, (unsigned)stats.silent, (unsigned)stats.ul,
		 (unsigned)stats.dl, (unsigned)stats.ul_drop, (unsigned)stats.dl_drop);
	ESP_LOGI(TAG, "internal heap: free %u, lowest %u bytes", (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
		 (unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL));
}

/* ---- The lab's USB console for the sockets example (not LTE API): version, reset, softsim load <n> | status |
 * clear (apps/lab_shell.c). A product loads its SIM with lte_netif_set_sim and needs none of this. ---- */

static int sim_install(const char *hex, size_t len)
{
	return lte_netif_set_sim_profile(hex, len) == ESP_OK ? 0 : -1;
}

static const char *sim_clear(void)
{
	return lte_netif_set_sim(NULL) == ESP_OK ? "SoftSIM profile empty" : "SoftSIM busy: the LTE library runs";
}

/* link <minutes>: before the SIM is loaded. */
static bool link_command(char **w, int n)
{
	if (n != 2 || strcmp(w[0], "link") != 0) return false;
	lab_minutes = (unsigned)atoi(w[1]);
	sdr_console_printf("after the SIM: a link of %u minutes, a lookup every 10 s\n", lab_minutes);
	return true;
}

static const struct lab_shell shell = {
	.stamp = LTE_BUILD_STAMP,	/* commit and dirty-diff hash (main/CMakeLists.txt) */
	.sim_install = sim_install, .sim_loaded = lte_netif_has_sim, .sim_clear = sim_clear, .run = link_command,
};

static void console_task(void *arg)
{
	(void)arg;
	lab_shell_run(&shell);
}

void lab_console_start(void)
{
	sdr_os_init();
	/* IDF's log lines through the console's writer: whole lines. */
	esp_log_set_vprintf(sdr_console_vprintf);
	if (xTaskCreatePinnedToCore(console_task, "console", 4096, NULL, 2, NULL, 0) != pdPASS) {
		sdr_console_printf("lte_sockets: no memory for the console task\n");
	}
}
