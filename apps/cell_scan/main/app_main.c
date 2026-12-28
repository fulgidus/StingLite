/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* cell_scan: receive only. Lists the LTE cells the board hears (scan.c) and measures the board's crystal against
 * them; console commands on the "scan" task (core 1). */
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "esp_attr.h"
#include "esp_idf_version.h"
#include "esp_heap_caps.h"
#include "esp_system.h"

#include <esp_sdr/esp_sdr.h>

#include "board.h"
#include "board_xtal.h"
#include "lte_phy_internal.h"   /* pusch_arena_init() */

#include "lab_shell.h"
#include "lte_phy_internal.h"
#include "scan.h"
#include "scan_saved.h"
#include "sdr_os.h"
#include "verdict_led.h"
#include "wall_clock.h"

#define SCAN_CORE 1
#define P sdr_console_printf

static const char build_version[] = LTE_BUILD_VERSION;			/* what people see: UTC date and time */
static const char build_stamp[] = LTE_BUILD_VERSION " " LTE_BUILD_STAMP;	/* `version` and the start line: also the commit */
/* In RTC RAM, which nothing else uses here: the radio and the scan buffers need the internal RAM in large blocks. */
static RTC_DATA_ATTR struct cell g_cells[SCAN_CELLS_MAX];
static int g_n = -1;		/* cells of the last scan, -1: none yet */
static int32_t g_next_khz;	/* where a stopped scan of every band goes on, 0: nothing to go on with */
static bool g_resume;		/* the screen's scan key: go on from there */
static bool g_stored;		/* the crystal value came from NVS */
static bool g_monitor;		/* the setting: a full scan starts again when it ends */
static int g_start_rc = -1;	/* scan_task's start: 0 once the radio and the scan buffers are up */

/* Every FDD band the radio reaches (1840-2780 MHz), as kHz ranges. */
static const int32_t all_ranges[][2] = {
	{1840000, 1880000}, {1930000, 2020000}, {2110000, 2200000}, {2350000, 2360000}, {2620000, 2690000},
};

static int32_t mhz_to_khz(const char *s) { return (int32_t)lroundf(strtof(s, NULL) * 10.0f) * 100; }

/* After a scan: the crystal measured again on the strongest cell; stored when new or off by more than the tolerance
 * (cells drift a little). Flash is written here, with the radio idle. */
static void calibrate(void)
{
	enum { tolerance_ppb = 1000 };
	int32_t ppb, stored;
	int which;
	if (scan_xtal_measure(g_cells, g_n, &ppb, &which) != 0) return;
	if (labs(ppb) > SCAN_XTAL_MAX_PPB) {
		P("crystal: %ld ppb is beyond +-%d ppm: not used (check the board, or scan with `ppb` set near it)\n",
		  (long)ppb, SCAN_XTAL_MAX_PPB / 1000);
		return;
	}
	const bool have = board_xtal_load(&stored) == 0;
	const bool store = !have || labs(stored - ppb) > tolerance_ppb;
	P("crystal: %ld ppb (cell at %ld.%ld MHz, PCI %d)", (long)ppb, (long)(g_cells[which].khz / 1000),
	  (long)(g_cells[which].khz % 1000 / 100), g_cells[which].pci);
	if (!store) {
		P(", stored %ld ppb is within %d ppb: kept\n", (long)stored, tolerance_ppb);
		ppb = stored;
	} else {
		g_stored = board_xtal_store(ppb) == 0;
		if (!g_stored) { /* the flash is full: what is ours and can go, goes */
			board_make_room();
			g_stored = board_xtal_store(ppb) == 0;
		}
		P("%s\n", g_stored ? ", stored" : ", NOT stored (NVS error)");
	}
	(void)esp_sdr_set_freq_corr_ppb(ppb);
}

static bool once_more; /* `monitor`: again until `stop`, whatever the setting */

/* ranges[0..count-1] from `next` (0: the start); every: all the bands. pass > 1: a monitor goes on. */
static void scan_passes(const int32_t (*ranges)[2], int count, bool every, int32_t next, int pass)
{
	g_next_khz = 0;
	for (scan_pass = pass;; scan_pass++) {
		/* Only the first pass is kept over a restart: a monitor would wear the flash. */
		board_scan_start(g_cells, every && scan_pass == 1, next != 0 || scan_pass > 1);
		g_n = scan_run_from(ranges, count, 100, g_stored ? 3 : CS_SHIFTS_WIDE, g_cells, next || scan_pass > 1 ? g_n : 0,
				    SCAN_CELLS_MAX, &next);
		if (every) g_next_khz = next;
		scan_print(g_cells, g_n);
		if (scan_pass == 1 || !g_stored) calibrate();
		board_crystal(esp_sdr_get_freq_corr_ppb(), g_stored);
		(void)known_prune(&scan_known, wall_clock_sure(), known_days, known_scans);
		if (scan_known.changed) board_known_save();
		board_paused(g_next_khz);
		board_scan_done(g_cells, g_n);
		if (next || !(once_more || (every && board_monitor(g_monitor)))) break;
		P("monitor: pass %d done, again, until `stop`\n", scan_pass);
		const struct scan_place m = {.n = (int16_t)g_n, .pass = scan_pass, .once = once_more, .from_khz = every ? 0 : ranges[0][0],
					     .to_khz = every ? 0 : ranges[0][1]};
		if (board_nap(&m)) break;
	}
	scan_pass = 1;
}

/* After a start that ended a monitor's deep sleep. */
static void monitor_goes_on(const struct scan_place *p)
{
	const int32_t r[1][2] = {{p->from_khz, p->to_khz}};
	const bool every = p->from_khz == 0;
	g_n = p->n;
	once_more = p->once;
	board_busy(true);
	scan_passes(every ? all_ranges : r, every ? (int)(sizeof(all_ranges) / sizeof(all_ranges[0])) : 1, every, 0, (int)p->pass + 1);
	board_busy(false);
	once_more = false;
}

/* scan | scan <band> | scan <from MHz> <to MHz> */
static void cmd_scan(char **w, int n)
{
	int32_t r[1][2];
	const int32_t (*ranges)[2] = all_ranges;
	int count = sizeof(all_ranges) / sizeof(all_ranges[0]);
	if (n == 3) {
		r[0][0] = mhz_to_khz(w[1]);
		r[0][1] = mhz_to_khz(w[2]);
		ranges = (const int32_t (*)[2])r, count = 1;
	} else if (n == 2) {
		const int band = atoi(w[1]);
		r[0][0] = r[0][1] = 0;
		for (int32_t k = 1840000; k <= 2780000; k += 100)
			if (scan_band(k) == band) {
				if (!r[0][0]) r[0][0] = k;
				r[0][1] = k;
			}
		if (!r[0][0]) {
			P("scan: band %d is not an FDD band this radio reaches\n", band);
			return;
		}
		ranges = (const int32_t (*)[2])r, count = 1;
	}
	scan_passes(ranges, count, n == 1, n == 1 && g_resume ? g_next_khz : 0, 1);
}

/* monitor on | off: the setting; monitor [from to]: scans again and again until `stop`, the setting stays as it is. */
static void cmd_monitor(char **w, int n)
{
	if (n == 2 && (!strcmp(w[1], "on") || !strcmp(w[1], "off"))) {
		g_monitor = !strcmp(w[1], "on");
		(void)board_value_store("ui_monitor", g_monitor);
		board_monitor_set(g_monitor);
		P("monitor: %s\n", g_monitor ? "on: a full scan starts again when it ends, until `stop`" : "off");
		return;
	}
	if (n == 2) {
		P("usage: monitor [on | off | <from MHz> <to MHz>]\n");
		return;
	}
	w[0] = "scan";
	once_more = true;
	cmd_scan(w, n);
	once_more = false;
}

/* known: the cells and frequencies a scan listens to first; known clear: forget them; known <MHz> <PCI>: what is kept of one. */
static void cmd_known(char **w, int n)
{
	if (n == 2 && !strcmp(w[1], "clear")) {
		memset(&scan_known, 0, sizeof(scan_known));
		board_known_clear();
	} else if (n == 3) {
		board_known_print(mhz_to_khz(w[1]), atoi(w[2]));
		return;
	} else if (n == 2) {
		P("usage: known [clear | <MHz> <PCI>]\n");
		return;
	}
	if (!scan_known.n) P("known: none yet\n");
	for (int i = 0; i < scan_known.n; i++) {
		const struct known_cell *c = &scan_known.e[i];
		char pci[12] = "neighbour", when[WALL_CLOCK_TEXT + 5] = "no date";
		if (c->pci >= 0) (void)snprintf(pci, sizeof(pci), "PCI %d", c->pci);
		if (c->seen) {
			wall_clock_text(c->seen, when);
			(void)strcat(when, c->flags & KNOWN_DOUBT ? " UTC?" : " UTC");
		}
		P("known: %4ld.%ld MHz  %-9s  last heard %s, missed by %u scans\n", (long)(c->khz / 1000), (long)(c->khz % 1000 / 100), pci, when,
		  c->missed);
	}
}

/* settime: what to send; settime <time>: sets the clock. */
static void cmd_settime(char **w, int n)
{
	static const char *const by[] = {"not set", "from the USB port", "from a cell"};
	char now[WALL_CLOCK_TEXT] = "";
	if (n > 1) {
		const int64_t t = wall_clock_words(w + 1, n - 1);
		if (t < 0) P("settime: not a time this understands\n");
		else wall_clock_set(t);
	}
	const int64_t t = wall_clock();
	if (t) wall_clock_text(t, now);
	P("settime: the clock is %s%s%s%s\n", t ? now : "", t ? " UTC, " : "", by[wall_clock_from()],
	  wall_clock_from() == WALL_CLOCK_CELL && !wall_clock_sure() ? " (one cell only: not used to forget cells)" : "");
	if (n > 1 && wall_clock_from() == WALL_CLOCK_USB) return;
	P("  The USB port does not tell the time: the computer has to send it. With this console open, in another terminal:\n"
	  "    echo \"settime $(date +%%s)\" > /dev/ttyACM0\n");
	P("  or typed here, UTC:                    settime 2026-12-25 10:22\n"
	  "  or typed here, local, hours from UTC:  settime 2026-12-25 11:22 +1\n"
	  "  It lasts until the power goes. A cell that broadcasts the time (SIB16) sets it by itself.\n");
}

/* "off", "never" or 0: 0; else whole seconds up to max; -1: neither. */
static int rest_seconds(const char *w, int max)
{
	char *end;
	if (!strcmp(w, "off") || !strcmp(w, "never")) return 0;
	const long v = strtol(w, &end, 10);
	return end != w && !*end && v >= 0 && v <= max ? (int)v : -1;
}

/* screen: the times; screen dim|off <seconds | never> */
static void cmd_screen(char **w, int n)
{
	const int s = n == 3 ? rest_seconds(w[2], 300) : -1;
	bool ok = n == 1;
	for (int i = 0; i < UI_LIGHT_TIMES && n == 3 && !ok; i++) ok = s == ui_light_times[i] && (!strcmp(w[1], "dim") || !strcmp(w[1], "off"));
	if (!board_has_screen()) P("screen: this board has none\n");
	else if (!ok) P("usage: screen [dim | off  <never | 5 | 10 | 15 | 20 | 30 | 60 | 120 | 180 | 300>]\n");
	else {
		if (n == 3) board_screen_set(w[1][0] == 'd' ? s : -1, w[1][0] == 'o' ? s : -1);
		board_rest_print();
	}
}

/* pause: the monitor's; pause <seconds | off> [deep | light], pause deep | light */
static void cmd_pause(char **w, int n)
{
	const char *const how = n > 1 ? w[n - 1] : "";
	const int deep = !strcmp(how, "deep") ? 1 : !strcmp(how, "light") ? 0 : -1;
	const bool timed = n == 3 || (n == 2 && deep < 0);
	const int s = timed ? rest_seconds(w[1], BOARD_NAP_MAX) : -1;
	if (!board_has_screen()) P("pause: not on this board\n");
	else if ((timed && (s < 0 || (s > 0 && s < 5))) || (n == 3 && deep < 0)) P("usage: pause [off | <5 to %d seconds>] [deep | light]\n", BOARD_NAP_MAX);
	else {
		if (n > 1) board_pause_set(s, deep);
		board_rest_print();
	}
}

static void cmd_help(void)
{
	static const char *const lines[] = {
		"scan                    every band; `scan 7` one band, `scan 2620 2690` from-to in MHz; `stop` ends it",
		"stop                    ends a scan, a monitor or a lock; so do Ctrl-C and the Cardputer's G0",
		"monitor [from to]       the same scan again and again; `monitor on|off` for every full scan",
		"pause [<s>|off] [deep|light]  a monitor's pause after each scan, and its sleep (Cardputer); G0 wakes it, USB is off",
		"screen dim|off <s>|never      when the Cardputer's screen dims and goes off without a key",
		"screenshot              the Cardputer's screen as a PNG in base64, for scripts/screenshot.py",
		"known [clear]           the cells a scan listens to first, and when they were last heard",
		"known <MHz> <PCI>       what the SD card keeps of one of them",
		"cells                   the table of the last scan again",
		"logs [file [lines]]     the SD card's files; the last 40 lines of one, or that many (0: all); any key stops",
		"lock <MHz> [PCI]        signal meter on one cell",
		"diag <MHz>              one frequency, every step printed",
		"nr [band | MHz]         5G cells",
		"xtal [set <ppb>|clear]  the correction of the board's crystal",
		"settime [time]          sets the clock, or says how",
		"selftest                the search on made-up cells",
		"gain <dB>, ppb <n>      receiver gain, crystal correction until the restart",
		"prio [on|off]           SIB3/5/6/7 priorities in the SI window (slower; on by default)",
		"status                  what runs, the cells so far, the clock",
		"heap                    free memory and flash",
		"version, reset, help",
		"While a scan runs, those that only show something, settime, screen, pause and monitor on|off work too.",
	};
	for (size_t i = 0; i < sizeof(lines) / sizeof(lines[0]); i++) P("  %s\n", lines[i]);
}

/* xtal: show stored crystal; xtal set <ppb>: store and apply; xtal clear: forget it. */
static void cmd_xtal(char **w, int n)
{
	int32_t ppb;
	if (n == 3 && !strcmp(w[1], "set")) {
		char *end;
		const long v = strtol(w[2], &end, 10);
		if (*end != '\0' || labs(v) > ESP_SDR_FREQ_CORR_MAX_PPB) {
			P("xtal set: give the correction in ppb, within +-%d\n", ESP_SDR_FREQ_CORR_MAX_PPB);
			return;
		}
		ppb = (int32_t)v;
		int stored = board_xtal_store(ppb);
		if (stored != 0) {
			board_make_room();
			stored = board_xtal_store(ppb);
		}
		if (stored == 0) g_stored = true;
		P("xtal set: %ld ppb %s\n", (long)ppb, stored == 0 ? "stored and in use" : "in use, store failed");
		(void)esp_sdr_set_freq_corr_ppb(ppb);
	} else if (n == 2 && !strcmp(w[1], "clear")) {
		g_stored = false;
		(void)esp_sdr_set_freq_corr_ppb(0); /* a wrong value typed by hand must not spoil the next scan */
		P("xtal: %s\n", board_xtal_clear() == 0 ? "cleared; the next scan measures it again" : "clear failed");
	} else if (n == 1) {
		if (board_xtal_load(&ppb) == 0)
			P("xtal: %ld ppb (stored)\n", (long)ppb);
		else
			P("xtal: nothing stored yet; a scan that finds a cell measures it\n");
	} else {
		P("usage: xtal [set <ppb> | clear]\n");
	}
}

/* nr | nr <band> | nr <MHz> */
static void cmd_nr(char **w, int n)
{
	const float v = n == 2 ? strtof(w[1], NULL) : 0.0f;
	nr_scan(v < 1000.0f ? (int)v : 0, v < 1000.0f ? 0 : (int32_t)lroundf(v * 1000.0f), g_stored);
}

/* The commands that need the radio or the scan buffers (scan_init). */
static bool needs_radio(const char *c)
{
	return !strcmp(c, "scan") || !strcmp(c, "monitor") || !strcmp(c, "nr") || !strcmp(c, "lock") || !strcmp(c, "selftest") ||
	       !strcmp(c, "diag") || !strcmp(c, "gain");
}

static bool run(char **w, int n);

/* The quick actions the screen's keys fire (Cardputer): the same commands as the console. */
static void ui_scan(void)
{
	char *w[] = {"scan"};
	g_resume = true;
	(void)run(w, 1);
	g_resume = false;
}

static void ui_scan_new(void)
{
	char *w[] = {"scan"};
	(void)run(w, 1);
}

static void ui_lock(void)
{
	/* the strongest cell of the last scan, or the band 1 centre when there is none yet */
	int best = 0;
	if (g_start_rc != 0) return;
	for (int i = 1; i < g_n; i++)
		if (g_cells[i].signal_db > g_cells[best].signal_db) best = i;
	board_state()->page = UI_PAGE_METER;
	board_busy(true);
	board_lock_start();
	scan_lock(g_n > 0 ? g_cells[best].khz : 2140000, g_n > 0 ? g_cells[best].pci : -1, g_stored ? 3 : CS_SHIFTS_WIDE);
	board_busy(false);
}

static void ui_xtal(void)
{
	char *w[] = {"xtal"};
	board_state()->page = UI_PAGE_DIAG;
	(void)run(w, 1);
}

static void ui_diag(void)
{
	char heap[48], gain[24];
	(void)snprintf(gain, sizeof(gain), "40   stack left %u", (unsigned)uxTaskGetStackHighWaterMark(NULL));
	/* The block that sound and the SD card can use: the largest internal one is often the 8 KB of RTC RAM, out of DMA's reach. */
	(void)snprintf(heap, sizeof(heap), "%u free, dma %u/%u", (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
		       (unsigned)heap_caps_get_free_size(MALLOC_CAP_DMA), (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_DMA));
	board_diag_info(build_version, heap, gain);
	board_state()->page = UI_PAGE_DIAG;
}

static void ui_reset(void)
{
	esp_restart();
}

static void cmd_status(bool busy)
{
	int permille;
	const int found = scan_found(&permille);
	char now[WALL_CLOCK_TEXT] = "not set";
	if (wall_clock()) wall_clock_text(wall_clock(), now);
	if (busy) P("status: the radio works; pass %d, %d.%d %% done, %d cells so far\n", scan_pass, permille / 10, permille % 10, found);
	else if (g_next_khz) P("status: a scan stopped at %ld.%ld MHz can go on; %d cells\n", (long)(g_next_khz / 1000), (long)(g_next_khz % 1000 / 100), g_n);
	else P("status: nothing runs; %d cells in the last scan\n", g_n < 0 ? 0 : g_n);
	if (board_has_screen()) board_rest_print();
	P("status: monitor %s, clock %s%s, %d known cells\n", board_monitor(g_monitor) ? "on" : "off", now, wall_clock() ? " UTC" : "", scan_known.n);
}

static bool run_command(char **w, int n)
{
	if (g_start_rc != 0 && needs_radio(w[0])) { /* a failed start leaves the buffers NULL: say so, don't crash */
		P("%s: not available, the start failed (%d); see the lines printed after reset\n", w[0], g_start_rc);
		return true;
	}
	if (!strcmp(w[0], "scan") && n <= 3) cmd_scan(w, n);
	else if (!strcmp(w[0], "monitor") && n <= 3) cmd_monitor(w, n);
	else if (!strcmp(w[0], "known") && n <= 3) cmd_known(w, n);
	else if (!strcmp(w[0], "stop") && n == 1) P("stop: nothing runs\n");
	else if (!strcmp(w[0], "status") && n == 1) cmd_status(false);
	else if (!strcmp(w[0], "cells") && n == 1) {
		if (g_n > 0) scan_print(g_cells, g_n);
		else P("cells: %s\n", g_n == 0 ? "the last scan found none" : "no scan since the start; `logs full.csv` may have the earlier ones");
	}
	else if (!strcmp(w[0], "logs") && n <= 3) {
		if (n > 1 && (strchr(w[1], '/') || w[1][0] == '.' || strlen(w[1]) > 15)) P("logs: a file name from the list\n");
		else board_logs(n > 1 ? w[1] : NULL, n > 2 ? atoi(w[2]) : 40);
	}
	else if (!strcmp(w[0], "screenshot") && n == 1) board_shot();
	else if (!strcmp(w[0], "lock") && (n == 2 || n == 3)) {
		board_lock_start();
		scan_lock(mhz_to_khz(w[1]), n == 3 ? atoi(w[2]) : -1, g_stored ? 3 : CS_SHIFTS_WIDE);
	}
	else if (!strcmp(w[0], "nr") && n <= 2) cmd_nr(w, n);
	else if (!strcmp(w[0], "xtal")) cmd_xtal(w, n);
	else if (!strcmp(w[0], "settime") && n <= 4) cmd_settime(w, n);
	else if (!strcmp(w[0], "screen") && n <= 3) cmd_screen(w, n);
	else if (!strcmp(w[0], "pause") && n <= 3) cmd_pause(w, n);
	else if (!strcmp(w[0], "help") || !strcmp(w[0], "?")) cmd_help();
	else if (!strcmp(w[0], "selftest")) scan_selftest();
	else if (!strcmp(w[0], "diag") && n == 2) { /* one raster point, every step printed; the crystal is not stored */
		const int32_t k = mhz_to_khz(w[1]), r[1][2] = {{k, k}};
		scan_diag = 1;
		g_next_khz = 0; /* it uses the same table of cells */
		board_paused(0);
		board_scan_start(g_cells, false, false);
		P("diag: ppb %ld\n", (long)esp_sdr_get_freq_corr_ppb());
		g_n = scan_run(r, 1, 100, g_stored ? 3 : CS_SHIFTS_WIDE, g_cells, SCAN_CELLS_MAX);
		scan_diag = 0;
		scan_print(g_cells, g_n);
		if (scan_known.changed) board_known_save();
	}
	else if (!strcmp(w[0], "gain") && n == 2) P("gain %s: %d\n", w[1], esp_sdr_rx_set_gain(atoi(w[1])));
	else if (!strcmp(w[0], "prio")) { /* the SIB3/5/6/7 priorities sweep, slower: on by default here */
		if (n == 2 && (!strcmp(w[1], "on") || !strcmp(w[1], "off"))) scan_prio = !strcmp(w[1], "on");
		P("prio %s\n", scan_prio ? "on (SIB3/5/6/7 after SIB1, slower scan)" : "off");
	}
	else if (!strcmp(w[0], "ppb") && n == 2) P("ppb %s: %d\n", w[1], esp_sdr_set_freq_corr_ppb(atoi(w[1])));
	else if (!strcmp(w[0], "heap")) {
		size_t used, total, ours;
		P("heap int_free=%u int_min=%u int_largest=%u psram_free=%u stack_unused=%u\n",
		  (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
		  (unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL),
		  (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL),
		  (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM), (unsigned)uxTaskGetStackHighWaterMark(NULL));
		if (board_flash_use(&used, &total, &ours) == 0)
			P("flash %u of %u entries used, %u of them by this program\n", (unsigned)used, (unsigned)total, (unsigned)ours);
	}
	else return false;
	return true;
}

/* A line typed while the radio works, between two blocks of points: what only shows something, and settings. */
static void busy_command(char *line)
{
	static const char *const others[] = {"scan", "lock", "diag", "nr", "selftest", "gain", "ppb", "xtal", "known", "prio"};
	char *w[4], *save = NULL;
	int n = 0, permille;

	for (char *t = strtok_r(line, " \t", &save); t && n < 4; t = strtok_r(NULL, " \t", &save)) w[n++] = t;
	if (n == 0) return;
	const char *const c = w[0];
	if (n == 1 && !strcmp(c, "version")) P("%s\n", build_stamp);
	else if (n == 1 && !strcmp(c, "reset")) esp_restart();
	else if (n == 1 && !strcmp(c, "status")) cmd_status(true);
	else if (n == 1 && !strcmp(c, "cells")) {
		const int found = scan_found(&permille);
		if (found > 0) scan_print(g_cells, found);
		else P("cells: none so far\n");
	} else if (((n == 1 || n == 3) && !strcmp(c, "known")) || (n == 1 && (!strcmp(c, "xtal") || !strcmp(c, "heap") || !strcmp(c, "screenshot"))) || !strcmp(c, "help") || !strcmp(c, "?") ||
		   !strcmp(c, "logs") || !strcmp(c, "settime") || !strcmp(c, "screen") || !strcmp(c, "pause") ||
		   (n == 2 && !strcmp(c, "monitor") && (!strcmp(w[1], "on") || !strcmp(w[1], "off")))) {
		(void)run_command(w, n);
	} else {
		bool radio = !strcmp(c, "monitor");
		for (size_t i = 0; i < sizeof(others) / sizeof(others[0]); i++) radio |= !strcmp(c, others[i]);
		P(radio ? "%s: not while the radio works; `stop` first\n" : "%s: command not found\n", c);
	}
}

static bool run(char **w, int n)
{
	board_busy(true);
	const bool known = run_command(w, n);
	board_crystal(esp_sdr_get_freq_corr_ppb(), g_stored);
	board_busy(false);
	return known;
}

static int no_sim(const char *hex, size_t len) { (void)hex; (void)len; return -1; }
static bool sim_none(void) { return false; }
static const char *sim_clear(void) { return "no SIM in this firmware"; }

static void scan_task(void *arg)
{
	(void)arg;
	sdr_console_claim();
	P("cell_scan %s idf %s reset=%d (receive only)\n", build_stamp, IDF_VER, (int)esp_reset_reason());
	/* Reserve the 27 KB PUSCH/MIB arena now, on the fresh heap: the S3's internal DRAM fragments after
	 * esp_sdr_init() and the arena's lazy init (first MIB decode) would then fail to find a contiguous block. */
	if (pusch_arena_init() != 0) P("cell_scan: MIB arena reserve failed\n");
	int32_t ppb = 0;
	g_stored = board_xtal_load(&ppb) == 0;
	/* The decoders' 27 KB work arena first, while the internal heap is still in one piece. */
	int rc = pusch_arena_init();
	if (rc == 0) rc = esp_sdr_set_freq_corr_ppb(ppb);
	if (rc == 0) rc = esp_sdr_init();
	if (rc == 0) rc = esp_sdr_rx_set_lpf(0);
	if (rc == 0) rc = esp_sdr_rx_set_gain(40);
	if (rc == 0) rc = scan_init(NULL);
	if (rc == 0) verdict_led_init();
	int32_t on;
	g_monitor = board_value_load("ui_monitor", &on) == 0 && on != 0;
	g_start_rc = rc;
	scan_command = busy_command;
	/* After the scan's buffers, which need the heap in one piece; also after a failed start, to show it. */
	static const struct board_actions actions = {.scan = ui_scan, .scan_new = ui_scan_new, .lock = ui_lock,
						     .xtal = ui_xtal, .diag = ui_diag, .reset = ui_reset};
	board_display_init(&actions);
	if (board_getc_hook()) sdr_console_set_getc(board_getc_hook());
	if (rc != 0) P("cell_scan: start failed (%d)\n", rc);
	else P("cell_scan: ready; crystal %ld ppb (%s). `help` lists the commands\n", (long)ppb, g_stored ? "stored" : "not measured yet");
	if (rc == 0) verdict_led_startup(); /* the fast rainbow once the console is up */
	if (rc != 0) {
		char why[32];
		(void)snprintf(why, sizeof(why), "start failed (%d)", rc);
		board_message(why);
	}
	board_crystal(ppb, g_stored);
	board_diag_info(build_version, "press d", "40");
	board_known_load();
	struct scan_place nap = {0};
	const bool again = rc == 0 && board_nap_over(g_cells, SCAN_CELLS_MAX, &nap);
	if (rc == 0 && !again) {
		if (nap.pass > 0) g_n = nap.n; /* a monitor that ended in its pause */
		int kept = -1;
		g_next_khz = board_scan_restore(g_cells, SCAN_CELLS_MAX, &kept);
		if (g_next_khz) g_n = kept;
		const esp_reset_reason_t why = esp_reset_reason();
		if (why == ESP_RST_PANIC || why == ESP_RST_INT_WDT || why == ESP_RST_TASK_WDT || why == ESP_RST_BROWNOUT)
			board_message(why == ESP_RST_BROWNOUT ? "restarted: low battery" : "restarted after a crash");
	}
	if (again) {
		board_started_again();
		monitor_goes_on(&nap);
	} else {
		board_started();
	}
	board_frame();
	static const struct lab_shell shell = {build_stamp, no_sim, sim_none, sim_clear, run};
	lab_shell_run(&shell);
}

void app_main(void)
{
	sdr_os_init();
	esp_log_set_vprintf(sdr_console_vprintf);
	if (xTaskCreatePinnedToCore(scan_task, "scan", 16384, NULL, 5, NULL, SCAN_CORE) != pdPASS)
		P("cell_scan: no memory for the task\n");
}
