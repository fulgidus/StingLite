/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* sdr_console: the USB-Serial-JTAG FIFO, or the UART FIFO, written directly (sdr_os.h). */

#include <stdio.h>
#include <stdlib.h>

#include "sdr_os.h"

#include "sdkconfig.h"

/* Console transport. Default: the S3's native USB (USB-Serial-JTAG FIFO). Boards whose USB-C goes through a USB-UART
 * bridge (CH343, CP2102: UART0 on GPIO43/44) select CONFIG_ESP_CONSOLE_UART instead; IDF's startup sets the UART up at
 * CONFIG_ESP_CONSOLE_UART_BAUDRATE, and this file only feeds its FIFO. */
#if CONFIG_ESP_CONSOLE_UART
#include "hal/uart_ll.h"
#define CON_UART UART_LL_GET_HW(CONFIG_ESP_CONSOLE_UART_NUM)
static ALWAYS_INLINE bool con_hw_writable(void) { return uart_ll_get_txfifo_len(CON_UART) > 0U; }
static ALWAYS_INLINE void con_hw_write(uint8_t c) { uart_ll_write_txfifo(CON_UART, &c, 1U); }
static ALWAYS_INLINE void con_hw_flush(void) { /* a UART sends on its own */ }
static ALWAYS_INLINE int con_hw_getc(void)
{
	uint8_t c;

	if (uart_ll_get_rxfifo_len(CON_UART) == 0U) return -1;
	uart_ll_read_rxfifo(CON_UART, &c, 1U);
	return c;
}
#else
#include "esp_private/periph_ctrl.h"
#include "hal/usb_serial_jtag_ll.h"
#include "soc/rtc_cntl_struct.h"
#define CON_USB 1
static ALWAYS_INLINE bool con_hw_writable(void) { return usb_serial_jtag_ll_txfifo_writable(); }
static ALWAYS_INLINE void con_hw_write(uint8_t c) { usb_serial_jtag_ll_write_txfifo(&c, 1); }
static ALWAYS_INLINE void con_hw_flush(void) { usb_serial_jtag_ll_txfifo_flush(); }
static ALWAYS_INLINE int con_hw_getc(void)
{
	uint8_t c;

	return usb_serial_jtag_ll_read_rxfifo(&c, 1) == 1U ? c : -1;
}
#endif

void sdr_console_claim(void)
{
#if CON_USB
	if (!RTCCNTL.usb_conf.sw_hw_usb_phy_sel || !RTCCNTL.usb_conf.sw_usb_phy_sel) return;
	PERIPH_RCC_ATOMIC() {
		usb_serial_jtag_ll_enable_bus_clock(true);
		usb_serial_jtag_ll_reset_register();
	}
	usb_serial_jtag_ll_phy_enable_external(false);
	usb_serial_jtag_ll_phy_enable_pad(true);
#endif
}

#define CON_PACKET  64U     /* USB full-speed bulk packet = the FIFO size */
#define CON_GONE_US 500000U /* FIFO full this long: the host is gone */
#define CON_LINE    160U    /* stack buffer of sdr_console_vprintf() */

static SDR_MUTEX_DEFINE(con_mutex);
static bool con_dropped;       /* a byte of the current write was dropped */
static uint32_t con_pkt;       /* bytes in the packet being filled */
static bool con_last_full;     /* the last packet went out full: the transfer needs an empty packet */
static bool con_gone;

/* The log hook may still run from an interrupt or with the scheduler stopped: no lock there. */
static bool con_lock(void)
{
	if (xPortInIsrContext() || xTaskGetSchedulerState() != taskSCHEDULER_RUNNING) return false;
	sdr_mutex_lock(&con_mutex);
	return true;
}

static void con_unlock(bool locked)
{
	if (locked) sdr_mutex_unlock(&con_mutex);
}

/* Room for one byte; false (host gone) after CON_GONE_US without room. esp_timer clock: a task may change core
 * while it waits. */
static ALWAYS_INLINE bool con_room(void)
{
	int64_t t0;
	uint32_t waited;

	if (con_hw_writable()) return true;
	if (con_gone) return false;
	t0 = esp_timer_get_time();
	do {
		waited = (uint32_t)(esp_timer_get_time() - t0);
		if (con_hw_writable()) return true;
	} while (waited < CON_GONE_US);
	con_gone = true;
	return false;
}

static ALWAYS_INLINE void con_flush(void)
{
	con_hw_flush();
	con_pkt = 0U;
}

static ALWAYS_INLINE void con_put(uint8_t c)
{
	if (!con_room()) {
		con_dropped = true;
		return;
	}
	con_hw_write(c);
	/* The hardware sends a full FIFO by itself. */
	con_last_full = ++con_pkt == CON_PACKET;
	if (con_last_full) con_pkt = 0U;
	if (c != '\n') return;
	if (con_pkt > 0U) {
		con_flush();
	} else if (con_last_full) {
		/* The packet before went out full: an empty packet ends the transfer. */
		if (con_room()) con_flush();
		con_last_full = false;
	}
}

static void (*con_tap)(const char *buf, size_t len);

void sdr_console_set_tap(void (*fn)(const char *buf, size_t len)) { con_tap = fn; }

IRAM_ATTR int sdr_console_write(const char *buf, size_t len)
{
	bool locked = con_lock();

	if (con_gone && con_hw_writable()) {
		con_gone = false;
		con_pkt = 0U;
		con_last_full = false;
	}
	for (size_t i = 0; i < len; i++) {
		if (buf[i] == '\n') con_put('\r');
		con_put((uint8_t)buf[i]);
	}
	const bool dropped = con_dropped;
	con_dropped = false;
	con_unlock(locked);
	if (locked && con_tap) con_tap(buf, len);
	return dropped ? -1 : 0;
}

void sdr_console_sync(void)
{
	bool locked = con_lock();

	if (con_gone && con_hw_writable()) con_gone = false;
	if (!con_gone) {
		con_flush();
		if (con_room()) con_flush();
		con_last_full = false;
	}
	con_unlock(locked);
}

int sdr_console_vprintf(const char *fmt, va_list ap)
{
	char line[CON_LINE];
	va_list again;
	int n;

	va_copy(again, ap);
	n = vsnprintf(line, sizeof(line), fmt, ap);
	if (n >= 0 && (size_t)n < sizeof(line)) {
		(void)sdr_console_write(line, (size_t)n);
	} else if (n >= 0) {
		/* Longer than the stack buffer: format it again on the heap, so the line stays whole. */
		char *big = malloc((size_t)n + 1U);

		if (big != NULL) {
			(void)vsnprintf(big, (size_t)n + 1U, fmt, again);
			(void)sdr_console_write(big, (size_t)n);
			free(big);
		} else {
			(void)sdr_console_write(line, sizeof(line) - 1U);
			(void)sdr_console_write("\n", 1U);
		}
	}
	va_end(again);
	return n;
}

int sdr_console_printf(const char *fmt, ...)
{
	va_list ap;
	int n;

	va_start(ap, fmt);
	n = sdr_console_vprintf(fmt, ap);
	va_end(ap);
	return n;
}

int sdr_console_getc(void)
{
	return con_hw_getc();
}

/* The shell's input source (sdr_os.h): a hook when set (the Cardputer ADV keyboard), NULL otherwise. */
static int (*getc_hook)(void);

void sdr_console_set_getc(int (*fn)(void))
{
	getc_hook = fn;
}

int sdr_console_input_getc(void)
{
	if (getc_hook != NULL) return getc_hook();
	return sdr_console_getc();
}
