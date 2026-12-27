/* SPDX-License-Identifier: AGPL-3.0-or-later */
#include <stdio.h>
#include <string.h>

#include "esp32s3/rom/aes.h"
#include "esp_cpu.h"
#include "esp_crypto_lock.h"
#include "esp_crypto_periph_clk.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

void chip_case(int what, const uint8_t *k, const uint8_t *in, size_t n, uint8_t *out);
void soft_case(int what, const uint8_t *k, const uint8_t *in, size_t n, uint8_t *out);

enum { cases = 20, most = 1400, room = most + 80 };
static const char *const name[cases] = {"EEA2", "EIA2", "EIA2, odd bits", "HMAC", "HMAC, long key", "KDF", "K_ASME", "NAS key", "K_eNB", "AES block", "OPc", "Milenage f2-f4", "Milenage vector",
	"Milenage AUTS", "AS keys", "NAS from AKA", "NAS protect", "NAS unprotect", "SRB protect", "SRB unprotect"};
static SemaphoreHandle_t soft_lock;	/* the C code keeps its key in a static */
static struct core {
	uint8_t key[80], in[room], want[room], got[room];
	TaskHandle_t done;
	long calls, wrong[cases];
	int first[cases];	/* the first wrong one: length x 64 + alignments of result, input, key */
	uint32_t cycles;	/* EEA2 of 1400 bytes, the fastest */
} core[2] __attribute__((aligned(16)));

static void work(void *arg)
{
	struct core *c = arg;
	for (int what = 0; what < cases; what++)
		for (int n = 1; n <= 41; n++)
			for (int at = 0; at < 64; at++) {
				const int o = at & 3, i = at >> 2 & 3, k = at >> 4;
				const size_t size = n <= 40 ? (size_t)n : what == 16 || what == 17 ? 200 : most;
				memset(c->want, 0xee, size + 60), memset(c->got, 0xee, size + 60);
				xSemaphoreTake(soft_lock, portMAX_DELAY);
				soft_case(what, c->key + k, c->in + i, size, c->want + o);
				xSemaphoreGive(soft_lock);
				const uint32_t t = esp_cpu_get_cycle_count();
				chip_case(what, c->key + k, c->in + i, size, c->got + o);
				const uint32_t took = esp_cpu_get_cycle_count() - t;
				if (!what && n > 40 && took < c->cycles) c->cycles = took;
				c->calls++;
				if (memcmp(c->want, c->got, size + 60) && !c->wrong[what]++) c->first[what] = n * 64 + at;
			}
	xTaskNotifyGive(c->done);
	vTaskDelete(NULL);
}

/* The ROM's functions with nothing round them: which arguments they take off the word grid. Not a fault of ours: shows that the test would see one. */
static void rom_alone(void)
{
	static uint8_t in[20] __attribute__((aligned(4))), out[20] __attribute__((aligned(4))), key[20] __attribute__((aligned(4)));
	uint8_t want[16];
	esp_crypto_sha_aes_lock_acquire();
	esp_crypto_aes_enable_periph_clk(true);
	for (int what = 0; what < 3; what++)
		for (int off = 0; off < 4; off++) {
			int wrong = 0;
			unsigned bytes = 0;
			for (int r = 0; r < 100; r++) {
				uint8_t *const a = in + (what == 1 ? off : 0), *const b = out + (what == 0 ? off : 0), *const k = key + (what == 2 ? off : 0);
				uint32_t x[4], y[4];
				for (int i = 0; i < 16; i++) a[i] = (uint8_t)(r * 29 + i * 83), k[i] = (uint8_t)(r * 57 + i * 31);
				memcpy(x, k, 16), ets_aes_setkey_enc((uint8_t *)x, AES128);
				memcpy(x, a, 16), ets_aes_block((uint8_t *)x, (uint8_t *)y);
				memcpy(want, y, 16);
				ets_aes_setkey_enc(k, AES128);
				ets_aes_block(a, b);
				wrong += memcmp(b, want, 16) != 0;
				for (int i = 0; i < 16; i++) bytes |= (unsigned)(b[i] != want[i]) << i;
			}
			printf("sec ROM alone, %s at +%d: %3d of 100 blocks wrong, bytes 0x%04x\n", (const char *const[]){"result", "input", "key"}[what], off, wrong, bytes);
		}
	esp_crypto_aes_enable_periph_clk(false);
	esp_crypto_sha_aes_lock_release();
}

void app_main(void)
{
	static const uint8_t fips[16] = {0x69, 0xc4, 0xe0, 0xd8, 0x6a, 0x7b, 0x04, 0x30, 0xd8, 0xcd, 0xb7, 0x80, 0x70, 0xb4, 0xc5, 0x5a};	/* FIPS 197, C.1 */
	soft_lock = xSemaphoreCreateMutex();
	for (int round = 1;; round++) {
		long wrong = 0, calls = 0;
		uint8_t k[80] = {0}, in[80] = {0}, out[2][80];
		for (int i = 0; i < 16; i++) k[i] = (uint8_t)i, in[i] = (uint8_t)(17 * i);
		chip_case(9, k, in, 32, out[0]), soft_case(9, k, in, 32, out[1]);
		const int vector = memcmp(out[0], fips, 16) || memcmp(out[1], fips, 16);
		rom_alone();
		for (int c = 0; c < 2; c++) {
			memset(&core[c], 0, sizeof(core[c]));
			core[c].cycles = UINT32_MAX;
			for (int i = 0; i < room; i++) core[c].in[i] = (uint8_t)((37 + 2 * c) * i + 11 * round + (i >> 8));
			for (int i = 0; i < 80; i++) core[c].key[i] = (uint8_t)(91 * i + 5 * round + 77 * c);
			core[c].done = xTaskGetCurrentTaskHandle();
			xTaskCreatePinnedToCore(work, "work", 8192, &core[c], 5, NULL, c);
		}
		for (int c = 0; c < 2; c++) ulTaskNotifyTake(pdFALSE, portMAX_DELAY);
		for (int c = 0; c < 2; c++) {
			calls += core[c].calls;
			for (int w = 0; w < cases; w++) {
				const int f = core[c].first[w];
				wrong += core[c].wrong[w];
				if (core[c].wrong[w]) printf("sec core %d %-15s wrong %ld of %d, first: length %d, result +%d, input +%d, key +%d\n", c, name[w], core[c].wrong[w], 41 * 64, f / 64, f & 3, f >> 2 & 3, f >> 4 & 3);
			}
		}
		printf("sec EEA2 of %d bytes: %lu cycles\n", most, (unsigned long)core[0].cycles);
		printf("lte_sec_test: round %d, %ld calls on both cores, %ld wrong, FIPS 197 %s: %s\n", round, calls, wrong, vector ? "wrong" : "right", wrong || vector ? "FAIL" : "PASS");
		vTaskDelay(pdMS_TO_TICKS(1000));
	}
}
