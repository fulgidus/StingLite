/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* cell_tower: the ESP32-S3 as an LTE cell tower (eNB). A band-1, 10 MHz cell: PSS/SSS, CRS, the PBCH with the MIB
 * (50 PRB, 2 antenna ports) and SIB2 in subframe 0, SIB1 (TAC 1, the PLMN of the first test card on the boot line) in
 * subframe 5. In between it hears the random access and the uplink of the cards' UEs and attaches them (enb_m4.h).
 * It transmits only in a build with CELL_TOWER_ALLOW_TX, and only after the boot line with a test card.
 *
 * The radio and its DAC staging run on a dedicated pinned core, like the UE apps. */

#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "esp_heap_caps.h"
#include "esp_idf_version.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "nvs_flash.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "enb_stream.h"
#include "enb_m4.h"
#include "enb_beacon.h"
#include "tower_core.h"
#include "s3_lte_sec.h"
#include "board_xtal.h"
#include "esp_sdr/esp_sdr.h"
#include "esp_sdr/esp_sdr_tx.h"
#include "sdr_os.h"

#define LTE_RADIO_CORE  1
#define LTE_STACK_BYTES 12288U   /* measured high-water mark leaves ~9 KB of 16 KB free; 12 KB keeps ~4.9 KB margin */
#define LTE_TASK_PRIO   (SDR_TASK_PRIO_BASE - SDR_TASK_PRIO_RADIO)

/* Band 1 downlink, EARFCN 300: the DAC-rate images at TOWER_DL_MHZ +/- 40 MHz land at 2100 and 2180 MHz, outside the
 * band's downlink (2110-2170 MHz), so a phone cannot camp on an image and send its uplink 40 MHz off. */
#define TOWER_DL_MHZ 2140U
#define M4_UL_MHZ    (TOWER_DL_MHZ - 190U)   /* band 1 duplex spacing: 1950 MHz (EARFCN 18300) */
#define M4_RX_GAIN   35
#ifndef TOWER_CRS_SF
#define TOWER_CRS_SF 0x200    /* the cell's CRS-only subframes (bits 4, 9): 9. Without it a phone's time and frequency
			       * loops run free, and it is lost 2 us (10 s) after each attach. 4 needs heap and staging time */
#endif
#define TOWER_PEAK   500         /* DAC amplitude of the strongest sample (<= 511) */
#define TOWER_GAIN   14          /* TX power ladder 0..17, 2 dB a step; enb_sib2.h's referenceSignalPower goes with it */

/* The carrier comes from this board's crystal correction (board_xtal NVS, as cell_scan measures and stores it): a
 * commercial UE only takes a carrier within ~4 ppm of its reference, which follows the last cell it camped on, even
 * over a modem reset, so never tune it against one modem alone.
 * The board is silent until its boot line: 'x' followed by ppb stores a correction measured another way (e.g.
 * "x-5000": the stream's slot count against the PC's NTP clock), 'x' alone shows it; 'r' with the test cards starts
 * the tower (enb_m4.h) for STREAM_SECONDS. */
#define STREAM_SECONDS 1800U

/* Parse 32 hex characters into 16 bytes. 0 or -1. */
static int hex16(const char *s, uint8_t out[16])
{
	for (int i = 0; i < 16; i++) {
		unsigned b;
		if (sscanf(s + 2 * i, "%2x", &b) != 1) return -1;
		out[i] = (uint8_t)b;
	}
	return 0;
}

static void tower_task(void *arg)
{
	(void)arg;
	int key = -1;
	for (unsigned idle = 0; key != 'x' && key != 'r'; key = sdr_console_getc()) {
		if (key >= 0) continue;
		if (idle++ % 20U == 0)   /* output is dropped until a USB host attaches: say it again */
			sdr_console_printf("cell_tower: silent. Start: r <IMSI> <K> <OPc>; crystal correction: x[<ppb>]\n");
		vTaskDelay(pdMS_TO_TICKS(250));
	}
#ifndef CONFIG_CELL_TOWER_ALLOW_TX
	if (key != 'x') {
		sdr_console_printf("cell_tower: REFUSED: transmit not allowed (menuconfig: cell_tower, CELL_TOWER_ALLOW_TX)\n");
		sdr_console_sync();
		vTaskDelete(NULL);
	}
#endif
	int subs = 0;
	struct tower_sub sub;
	/* The key may be followed by a crystal correction in ppb for this run ("r-5000"): overrides the stored one. */
	int32_t ppb = 0;
	const int stored = board_xtal_load(&ppb) == 0;
	(void)nvs_flash_deinit();   /* its page cache: the M4 receive path needs the heap */
	char num[12];
	int n = 0;
	for (int c, idle = 0; n < (int)sizeof(num) - 1 && idle < 4;) {
		c = sdr_console_getc();
		if (c < 0) { vTaskDelay(pdMS_TO_TICKS(50)); idle++; continue; }
		if (c != '-' && (c < '0' || c > '9')) break;
		num[n++] = (char)c;
	}
	num[n] = 0;
	if (n) ppb = (int32_t)atol(num);
	/* Test cards on the boot line after the ppb ("r<ppb> <IMSI> <K hex> <OPc hex>", then a second card the same
	 * way): piped in, never echoed or printed. RAM only, no NVS. Milenage AMF 0x8000, SQN starts at 32 (IND room;
	 * the AUTS resync corrects a stale value). */
	if (key == 'r') {
		char line[200], imsi[20], kh[40], oh[40];
		int sl = 0, used = 0, bad = 0;
		for (int c, idle = 0; sl < (int)sizeof(line) - 1 && idle < 20;) {
			c = sdr_console_getc();
			if (c < 0) { vTaskDelay(pdMS_TO_TICKS(50)); idle++; continue; }
			if (c == '\r' || c == '\n') break;
			line[sl++] = (char)c;
		}
		line[sl] = 0;
		const char *p = line;
		for (; !bad && sscanf(p, "%19s %39s %39s%n", imsi, kh, oh, &used) == 3; p += used) {
			memset(&sub, 0, sizeof(sub));
			strncpy(sub.imsi, imsi, sizeof(sub.imsi) - 1);
			sub.amf[0] = 0x80;
			sub.sqn = 32;
			bad = strlen(imsi) > 15 || strlen(kh) != 32 || strlen(oh) != 32 || hex16(kh, sub.key) || hex16(oh, sub.opc) ?
				      -EINVAL : enb_m4_set_sub(&sub);
			subs++;
		}
		if (!bad && p[strspn(p, " ")]) bad = -EINVAL, subs++;   /* a rest that is no card */
		wipe(line, sizeof(line));
		wipe(imsi, sizeof(imsi));
		wipe(kh, sizeof(kh));
		wipe(oh, sizeof(oh));
		wipe(&sub, sizeof(sub));
		if (bad) {   /* the card's number, never its content */
			sdr_console_printf("cell_tower: REFUSED: card %d %s. Nothing is transmitted.\n", subs,
					   bad == -EACCES ? "is not of a test (MCC 001) or private (MCC 999) PLMN" :
					   bad == -ENOSPC ? "does not fit: two cards at most, of one PLMN" : "is malformed");
			sdr_console_sync();
			vTaskDelete(NULL);
		}
	}
	if (key == 'x') {
		const int ok = n && labs((long)ppb) <= ESP_SDR_FREQ_CORR_MAX_PPB && board_xtal_store(ppb) == 0;
		sdr_console_printf("cell_tower: crystal %ld ppb %s\n", (long)ppb,
				   ok ? "stored" : n ? "NOT stored (bad value or NVS)" : stored ? "(stored)" : "(none stored)");
		sdr_console_sync();
		vTaskDelete(NULL);
	}
	if (subs <= 0) {   /* also after an unexpected reset: it has no boot line */
		sdr_console_printf("cell_tower: no card on the boot line (reset=%d). Nothing is transmitted.\n", (int)esp_reset_reason());
		sdr_console_sync();
		vTaskDelete(NULL);
	}
	sdr_console_printf("cell_tower m3 idf %s reset=%d core=%d ppb=%ld (%s), %d test cards (RAM), PLMN %03d-%02d\n", IDF_VER,
			   (int)esp_reset_reason(), LTE_RADIO_CORE, (long)ppb,
			   n ? "boot line" : stored ? "stored" : "NONE STORED: boot key x<ppb>",
			   subs, enb_beacon_sib1_info.mcc, enb_beacon_sib1_info.mnc);

	/* Build the beacon BEFORE esp_sdr_init(): the radio bring-up fragments the internal heap. */
	struct enb_cell cell = {.pci = ENB_PCI, .peak = TOWER_PEAK};
	const int64_t t0 = esp_timer_get_time();
	if (enb_m4_setup(&cell) != 0 || enb_stream_build(&cell, TOWER_CRS_SF, 1024) != 0) {
		sdr_console_printf("cell_tower: beacon build failed (heap_int_free=%u largest=%u)\n",
				   (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
				   (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL));
		sdr_console_sync();
		vTaskDelete(NULL);
	}
	sdr_console_printf("cell_tower: beacon built in %lld ms, heap_int_free=%u largest=%u\n",
			   (long long)((esp_timer_get_time() - t0) / 1000),
			   (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
			   (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL));

	int ret = esp_sdr_init();
	if (ret == 0) ret = esp_sdr_tx_set_lpf(0, 0);
	if (ret == 0 && ppb != 0) ret = esp_sdr_set_freq_corr_ppb(ppb);
	if (ret == 0) ret = enb_m4_init(TOWER_DL_MHZ, M4_UL_MHZ, M4_RX_GAIN);
	if (ret != 0) {
		sdr_console_printf("cell_tower: radio start failed (%d, heap_int_free=%u largest=%u)\n", ret,
				   (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
				   (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL));
		sdr_console_sync();
		vTaskDelete(NULL);
	}
	sdr_console_printf("cell_tower: PCI=%d DL=%u MHz gain=%d -- transmitting (heap_int_free=%u largest=%u min=%u)\n",
			   ENB_PCI, TOWER_DL_MHZ, TOWER_GAIN, (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
			   (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL),
			   (unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL));
	sdr_console_sync();

	ret = enb_stream_run(TOWER_DL_MHZ, TOWER_GAIN, STREAM_SECONDS);
	sdr_console_printf("cell_tower: stream ended (%d) heap_int_free=%u min=%u\n", ret,
			   (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
			   (unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL));
	vTaskDelete(NULL);
}

void app_main(void)
{
	sdr_os_init();
	if (xTaskCreatePinnedToCore(tower_task, "tower", LTE_STACK_BYTES, NULL, LTE_TASK_PRIO, NULL,
				    LTE_RADIO_CORE) != pdPASS)
		sdr_console_printf("cell_tower: no memory for the tower task\n");
}
