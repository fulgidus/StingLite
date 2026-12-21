/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The lab's USB console line editor and its common commands (lab_shell.h). */
#include <ctype.h>
#include <stdlib.h>
#include <string.h>

#include "esp_system.h"

#include "lab_shell.h"
#include "sdr_os.h"

#define PROMPT "lte> "
enum { line_max = 640, words_max = 8, profile_hex_max = 512 };	/* as scripts/load_sim.py */

static char line[line_max];
static size_t expected;	/* hex characters of the pending SIM upload, 0 = none */

static void put(const char *text)
{
	(void)sdr_console_write(text, strlen(text));
	(void)sdr_console_write("\n", 1);
}

static void prompt(void)
{
	(void)sdr_console_write(PROMPT, sizeof(PROMPT) - 1);
	sdr_console_sync();
}

/* The SIM profile line (NULL: Ctrl-C). */
static void sim_line(const struct lab_shell *app, const char *hex, size_t len)
{
	if (!hex) put("SoftSIM upload canceled");
	else if (len == expected && app->sim_install(hex, len) == 0) put("SoftSIM profile loaded");
	else put("SoftSIM profile rejected");
	expected = 0;
}

static void run(const struct lab_shell *app, char *text)
{
	char *w[words_max], *save = NULL;
	int n = 0;

	for (char *t = strtok_r(text, " \t", &save); t && n < words_max; t = strtok_r(NULL, " \t", &save)) w[n++] = t;
	if (n == 0) return;
	const bool sim = n >= 2 && !strcmp(w[0], "softsim");

	if (n == 1 && !strcmp(w[0], "version")) {
		put(app->stamp);
	} else if (n == 1 && !strcmp(w[0], "reset")) {
		put("reset: restarting");
		sdr_console_sync();
		vTaskDelay(pdMS_TO_TICKS(20));
		esp_restart();
	} else if (sim && n == 3 && !strcmp(w[1], "load")) {
		char *end;
		const unsigned long len = strtoul(w[2], &end, 10);
		if (!isdigit((unsigned char)w[2][0]) || *end || !len || len > profile_hex_max || len % 2) {
			put("SoftSIM expects an even hex length from 2 to 512");
			return;
		}
		expected = len;
		put("SoftSIM ready");
	} else if (sim && n == 2 && !strcmp(w[1], "status")) {
		put(app->sim_loaded() ? "SoftSIM profile loaded" : "SoftSIM profile empty");
	} else if (sim && n == 2 && !strcmp(w[1], "clear")) {
		put(app->sim_clear());
	} else if (!app->run(w, n)) {
		(void)sdr_console_write(w[0], strlen(w[0]));
		put(": command not found");
	}
}

void lab_shell_run(const struct lab_shell *app)
{
	size_t len = 0, received = 0;	/* received counts past the buffer: a too long line is refused */
	bool after_cr = false, echoed = false;

	prompt();
	for (;;) {
		const int ch = sdr_console_input_getc();
		if (ch < 0) {
			if (echoed) sdr_console_sync();
			echoed = false;
			vTaskDelay(pdMS_TO_TICKS(10));
			continue;
		}
		if (ch == '\n' && after_cr) {
			after_cr = false;
			continue;
		}
		after_cr = ch == '\r';
		if (ch == '\r' || ch == '\n') {
			line[len] = '\0';
			if (expected) {
				sim_line(app, line, received);
			} else {
				(void)sdr_console_write("\n", 1);
				if (received >= sizeof(line)) put("line too long");
				else run(app, line);
			}
			memset(line, 0, sizeof(line));	/* a data line holds the SIM keys */
			len = received = 0;
			echoed = false;
			if (!expected) prompt();
		} else if (ch == 0x03) {	/* Ctrl-C */
			memset(line, 0, sizeof(line));
			len = received = 0;
			(void)sdr_console_write("\n", 1);
			if (expected) sim_line(app, NULL, 0);
			prompt();
			echoed = false;
		} else if ((ch == 0x08 || ch == 0x7f) && !expected) {
			if (len && received == len) {
				len--;
				received--;
				(void)sdr_console_write("\b \b", 3);
				echoed = true;
			}
		} else if (ch >= 0x20 || ch == '\t') {
			if (received < sizeof(line) - 1) line[len++] = (char)ch;
			received++;
			if (!expected) {
				const char c = (char)ch;
				(void)sdr_console_write(&c, 1);
				echoed = true;
			}
		}
	}
}
