/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* See tower_host.h. */
#ifdef TOWER_HOST
#include "tower_host.h"

#include <stdio.h>
#include <string.h>

#include "sdr_os.h"

void (*tower_host_console)(uint8_t c);
enum { gone = 30 };
static unsigned unanswered = gone;	/* Our questions, one a second, since the PC's last answer; gone: the path is off */

static uint32_t now(void) { return (uint32_t)sdr_uptime_ms(); }

bool tower_host_on(void) { return unanswered < gone; }

void tower_host_up(const uint8_t *ip, size_t size)
{
	for (size_t at = 0; at < size; at += 24) {
		char line[56];
		int n = snprintf(line, sizeof(line), at ? "ip-" : "ip+");
		for (size_t i = at; i < size && i < at + 24; i++) n += snprintf(line + n, 3, "%02x", ip[i]);
		line[n++] = '\n';
		(void)sdr_console_write(line, (size_t)n);
	}
}

size_t tower_host_down(const uint8_t ue[4], uint8_t *ip, size_t capacity)
{
	static uint8_t in[2 + TOWER_HOST_MTU];
	static size_t got;		/* bytes of an answer that are here */
	static uint32_t since, asked;	/* ms: the last one came; the last question, 0: it is answered */
	size_t size = 0;
	/* The port holds 64 bytes, the rest of a packet follows within microseconds. */
	for (int c, idle = 0; got < 2 || got < (size = 2 + ((size_t)in[0] << 8 | in[1]));) {
		if ((c = sdr_console_getc()) < 0) {
			if (!got || ++idle > 50) break;
			sdr_sleep_us(10);
			continue;
		}
		since = now();
		idle = 0;
		if (!got && c > TOWER_HOST_MTU >> 8) {	/* No size begins like this */
			if (tower_host_console) tower_host_console((uint8_t)c);
		} else if (got < sizeof(in)) in[got++] = (uint8_t)c;
	}
	bool whole = got >= 2 && got == size;
	if (whole && size > 2 && (in[2] != 0x45 || ((size_t)in[4] << 8 | in[5]) != size - 2)) {	/* Out of step: a new start */
		while (sdr_console_getc() >= 0) sdr_sleep_us(10);
		whole = false;
		got = 0;
	}
	const bool ours = whole && size > 2 && size - 2 <= capacity && !memcmp(in + 2 + 16, ue, 4);
	if (ours) memcpy(ip, in + 2, size - 2);
	if (whole) unanswered = 0;
	/* A packet for another phone waits a second for it; so does the rest of a broken one. */
	if (ours || (whole && size == 2) || (got && now() - since > 1000)) got = asked = 0;
	if (!got && (!asked || now() - asked > 1000)) {
		(void)sdr_console_printf("ip? %d\n", TOWER_HOST_MTU);
		asked = now();
		unanswered += unanswered < gone;
	}
	return ours ? size - 2 : 0;
}
#endif
