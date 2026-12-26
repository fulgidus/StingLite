/* The log lines of a scan: the full one holds all, the anonymous one nothing that leads to a place or a person. */
#include <stdarg.h>
#include <errno.h>
#include <stdio.h>
#include <string.h>

#include "scan_log.h"

static int fail;
#define CHECK(c, what) do { if (!(c)) { printf("FAIL: %s\n", what); fail++; } } while (0)

static int fields(const char *s)
{
	int n = 1;
	for (; *s; s++) n += *s == ',';
	return n;
}

static char g_out[600];
static int out(const char *fmt, ...)
{
	va_list ap;
	const size_t at = strlen(g_out);
	va_start(ap, fmt);
	const int n = vsnprintf(g_out + at, sizeof(g_out) - at, fmt, ap);
	va_end(ap);
	return n;
}
static bool never(void) { return false; }

int main(void)
{
	struct cell a = {.khz = 1842500, .band = 3, .pci = 123, .signal_db = -12.3f, .snr_db = 15.2f, .nprb = 100, .ports = 2, .sfn = 77,
			 .sib1 = true, .sib1_tries = 1, .sib1_rc = 28, .prach_index = 3, .lte_prio = 6, .lte_prio_set = true};
	a.si.nplmn = 2, a.sib16 = true, a.sib_schedule_mask = 0x68;
	a.si.plmn[0].mcc = 1, a.si.plmn[0].mnc = 1, a.si.plmn[0].mnc_digits = 2;
	a.si.plmn[1].mcc = 999, a.si.plmn[1].mnc = 70, a.si.plmn[1].mnc_digits = 3;
	a.si.tac = 4242, a.si.cell_id = 1234567, a.si.band = 3;
	char line[400];

	CHECK(scan_log_full(line, sizeof(line), &a, SCAN_CELL_CLEAN, 0xabcd, 61, 1798302357) > 0, "full line fits");
	CHECK(fields(line) == fields(scan_log_full_head), "full: a value for each column");
	CHECK(strstr(line, ",001-01 999-070,4242,1234567,3,0,") && strstr(line, ",clean,2026-12-26 16:25:57\n") && strstr(line, ",read,1,28,") && strstr(line, ",0x10068,"), "full: SIB1");
	struct cell r;
	char again[400], cut[400];
	a.legacy_prio = 2, a.legacy_prio_set = true, a.sib_seen_mask = 0x6c, a.n_sched = 4, a.si_overflow = true, a.si.barred = true, a.redirect_rat = 2, a.imsi_verdict = 1;
	(void)scan_log_full(line, sizeof(line), &a, SCAN_CELL_CLEAN, 0xabcd, 61, 1798302357);
	(void)strcpy(cut, line);
	CHECK(scan_log_full_read(cut, &r) && scan_log_full(again, sizeof(again), &r, SCAN_CELL_CLEAN, 0xabcd, 61, 1798302357) > 0 && !strcmp(line, again),
	      "a line read back makes the same line");
	(void)strcpy(cut, scan_log_full_head);
	CHECK(!scan_log_full_read(cut, &r), "the columns' names are not a cell");
	(void)strcpy(cut, "abcd,61,1842.5,3,123,-12");
	CHECK(!scan_log_full_read(cut, &r), "a cut line is not a cell");
	(void)scan_log_full(line, sizeof(line), &(struct cell){.khz = 2680000, .band = 7, .pci = 60, .prach_index = -1, .sib1_tries = 16, .sib1_rc = -EIO}, SCAN_CELL_NOT_READ, 1, 1, 0);
	(void)strcpy(cut, line);
	CHECK(scan_log_full_read(cut, &r) && !r.sib1 && !r.lte_prio_set && r.prach_index == -1 && scan_log_full(again, sizeof(again), &r, SCAN_CELL_NOT_READ, 1, 1, 0) > 0 &&
	      !strcmp(line, again), "an unread cell read back");
	struct cell b = {.khz = 1842500, .pci = 5, .nprb = 100, .ports = 2, .sib1_tries = 8, .sib1_rc = -EBADMSG};
	CHECK(scan_log_full(line, sizeof(line), &b, SCAN_CELL_NOT_READ, 1, 1, 0) > 0 && fields(line) == fields(scan_log_full_head),
	      "full: an unread cell has every column");
	CHECK(strstr(line, "SIB1: checksum wrong,8,") && strstr(line, ",not read,\n") && !strstr(line, "clean"), "unread is not clean, and says why");
	b.sib1_no_mem = true;
	CHECK(!strcmp(scan_sib1_why(&b), "SIB1: no memory"), "why: memory");
	b.sib1_no_mem = false;
	CHECK(scan_log_full(line, 40, &a, SCAN_CELL_CLEAN, 1, 1, 0) == -1, "a cut line is refused");

	/* The anonymous line gets the verdicts, never the cells. */
	const enum scan_cell_verdict v[2] = {SCAN_CELL_REDIRECT, SCAN_CELL_NOT_READ};
	CHECK(scan_log_anon(line, sizeof(line), v, 2, true) > 0, "anon: a line");
	CHECK(!strcmp(line, "finished,2,1,0,0,0,0,1,0,0\n"), "anon: the counts");
	CHECK(fields(line) == fields(scan_log_anon_head), "anon: a value for each column");

	const struct scan_stats st = {.points = 3005, .not_tunable = 217, .not_heard = 4, .again = 9, .weak = 2, .seconds = 380, .at_limit = 3, .images = 5};
	CHECK(scan_log_scan(line, sizeof(line), &st, 0, true, 0xabcd, 400, 1798302357) > 0 && fields(line) == fields(scan_log_scan_head) &&
	      !strcmp(line, "0000abcd,400,finished,3005,217,4,9,2,0,380,3,5,2026-12-26 16:25:57\n"), "an empty scan has its line");
	CHECK(scan_log_scan(line, 20, &st, 0, true, 1, 1, 0) == -1, "scan: a cut line is refused");

	/* The last lines of a file, also ones longer than the buffer and a last one without its end. */
	FILE *f = tmpfile();
	char wide[301];
	memset(wide, 'x', 300), wide[300] = '\0';
	fprintf(f, "head,a\none\n%s\nthree\nfour", wide);
	const struct { bool csv; int lines; const char *want; } tail[] = {{true, 2, "head,a\nthree\nfour\n"}, {false, 1, "four\n"}, {true, 99, NULL}, {false, 0, NULL}};
	for (size_t i = 0; i < sizeof(tail) / sizeof(tail[0]); i++) {
		rewind(f);
		g_out[0] = '\0';
		scan_log_tail(f, tail[i].csv, tail[i].lines, out, never);
		CHECK(tail[i].want ? !strcmp(g_out, tail[i].want) : strlen(g_out) == 7 + 4 + 301 + 6 + 5, "tail");
	}
	fclose(f);

	printf(fail ? "%d FAILED\n" : "scan log ok\n", fail);
	return fail ? 1 : 0;
}
