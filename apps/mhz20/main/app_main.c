/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* mhz20: connect at 20 MHz (band 7). The "lte" task on core 1 runs the radio and console; the PHY worker
 * has core 0. At the end, the lab's USB console (commands run inline on the "lte" task; apps/lab_shell.c). */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "esp_idf_version.h"
#include "esp_system.h"

#include <esp_sdr/dl_decode.h>

#include "lte20.h"
#include "lte_ue.h"
#include "lte_phy_internal.h"
#include "s3_lte_nas.h"
#include "sdr_os.h"

#include "console.h"

/* The task watchdog checks the idle task of the other core only (sdkconfig.defaults). */
#define LTE_RADIO_CORE  1
#define LTE_STACK_BYTES 16384U
#define LTE_TASK_PRIO   (SDR_TASK_PRIO_BASE - SDR_TASK_PRIO_RADIO)

const char mhz20_build_stamp[] = LTE_BUILD_STAMP;

static int radio_start(void)
{
	const struct lte_ue_config config = LTE_UE_CONFIG_DEFAULT;

	esp_sdr_dl_set_cfo(0.0f);
	esp_sdr_fastlock_reset();
	(void)esp_sdr_set_freq_corr_ppb(config.xtal_ppb); /* the board's crystal (menuconfig) */
	int ret = esp_sdr_init();

	if (ret == 0) ret = esp_sdr_rx_set_lpf(0);
	if (ret == 0) ret = esp_sdr_tx_set_lpf(0, 0);
	if (ret != 0) con_print("mhz20: radio start failed (%d)", ret);
	return ret;
}

static int ue_start(void)
{
	struct lte_ue_config config = LTE_UE_CONFIG_DEFAULT;
	lte_ue_t *ue;

	config.trace = con_lte_out;
	const lte_ue_err_t err = lte_ue_start(&config, &ue);

	if (err != LTE_UE_OK) {
		con_print("mhz20: LTE start failed (%s)", lte_ue_err_text(err));
		return -1;
	}
	int ret = sdr_phy_worker_start_on(1 - LTE_RADIO_CORE);

	if (ret == 0) ret = lte20_init(); /* lte20's memory, taken at boot */
	if (ret != 0) con_print("mhz20: PHY start failed (%d)", ret);
	return ret;
}

static void lte_task(void *arg)
{
	(void)arg;
	con_print("mhz20 %s idf %s reset=%d core=%d", mhz20_build_stamp, IDF_VER, (int)esp_reset_reason(),
		  LTE_RADIO_CORE);
	sdr_console_sync();
	const int radio = radio_start();
	const int ue = ue_start();

	if (radio == 0 && ue == 0) con_print("mhz20: ready");
	lab_shell_run(&mhz20_shell);
}

void app_main(void)
{
	sdr_os_init();
	esp_log_set_vprintf(sdr_console_vprintf);
	if (xTaskCreatePinnedToCore(lte_task, "lte", LTE_STACK_BYTES, NULL, LTE_TASK_PRIO, NULL, LTE_RADIO_CORE) !=
	    pdPASS) {
		sdr_console_printf("mhz20: no memory for the lte task\n");
	}
}

/* ---- The lab console: version, heap, reset, softsim load <n> | status | clear, a20 attach (attach20.c). ---- */

static char print_buf[1024]; /* one formatted print; longer ones take sdr_console's heap path */

void con_vprint(const char *fmt, va_list ap)
{
	va_list copy;

	va_copy(copy, ap);
	const int n = vsnprintf(print_buf, sizeof(print_buf), fmt, copy);
	va_end(copy);
	if (n < 0) return;
	if ((size_t)n < sizeof(print_buf)) (void)sdr_console_write(print_buf, (size_t)n);
	else (void)sdr_console_vprintf(fmt, ap);
}

void con_print(const char *fmt, ...)
{
	va_list ap;

	va_start(ap, fmt);
	con_vprint(fmt, ap);
	va_end(ap);
	(void)sdr_console_write("\n", 1);
}

void con_lte_out(void *arg, int level, const char *fmt, ...)
{
	va_list ap;

	(void)arg;
	(void)level;
	va_start(ap, fmt);
	con_vprint(fmt, ap);
	va_end(ap);
}

static const char *sim_clear(void)
{
	s3_softsim_clear();
	return "SoftSIM profile empty";
}

static int32_t khz_of(const char *mhz) { return (int32_t)(strtof(mhz, NULL) * 10.0f + 0.5f) * 100; }

/* heap; a20 attach [n] [gain] [window_ms] [dl_mhz] [queries] i-am-cabled: the
 * last word confirms the board is on the cabled link. dl_mhz: the cell's downlink, to 0.1 MHz; without it (or 0): the
 * board finds the cell. queries: DNS queries per attempt (default 1); 0 stops
 * at the bearer. */
static bool run(char **w, int n)
{
	if (n == 1 && !strcmp(w[0], "heap")) {
		con_print("heap int_free=%u int_min=%u int_largest=%u",
			  (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
			  (unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL),
			  (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL));
		return true;
	}
	if (n < 2 || strcmp(w[0], "a20") != 0 || strcmp(w[1], "attach") != 0) return false;
	w += 2;
	n -= 2;
	if (n < 1 || strcmp(w[n - 1], "i-am-cabled") != 0) {
		con_print("a20 attach refused: needs the cabled link, end the command with i-am-cabled");
		return true;
	}
	n--;
	a20_allow(n > 3 ? khz_of(w[3]) : 0);
	const unsigned queries = n > 4 ? (unsigned)strtoul(w[4], NULL, 10) : 1;

	a20_join(n > 3 ? khz_of(w[3]) : 0, n > 0 ? (unsigned)strtol(w[0], NULL, 0) : 1, n > 1 ? (int)strtol(w[1], NULL, 0) : 4,
		 n > 2 ? (unsigned)strtol(w[2], NULL, 0) : 4000, queries);
	return true;
}

const struct lab_shell mhz20_shell = {
	.stamp = mhz20_build_stamp,
	.sim_install = s3_softsim_install, .sim_loaded = s3_softsim_loaded, .sim_clear = sim_clear, .run = run,
};
