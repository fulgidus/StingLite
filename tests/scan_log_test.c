/* The log lines of a scan: the full one holds all, the anonymous one nothing that leads to a place or a person. */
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

int main(void)
{
	struct cell a = {.khz = 1842500, .band = 3, .pci = 123, .signal_db = -12.3f, .snr_db = 15.2f, .nprb = 100, .ports = 2, .sfn = 77,
			 .sib1 = true, .sib1_tries = 1, .sib1_rc = 28, .prach_index = 3, .lte_prio = 6, .lte_prio_set = true};
	a.si.nplmn = 2;
	a.si.plmn[0].mcc = 1, a.si.plmn[0].mnc = 1, a.si.plmn[0].mnc_digits = 2;
	a.si.plmn[1].mcc = 999, a.si.plmn[1].mnc = 70, a.si.plmn[1].mnc_digits = 3;
	a.si.tac = 4242, a.si.cell_id = 1234567, a.si.band = 3;
	char line[400], other[400];

	CHECK(scan_log_full(line, sizeof(line), &a, SCAN_CELL_CLEAN, 0xabcd, 61) > 0, "full line fits");
	CHECK(fields(line) == fields(scan_log_full_head), "full: a value for each column");
	CHECK(strstr(line, ",001-01 999-070,4242,1234567,3,0,") && strstr(line, ",clean\n") && strstr(line, ",read,1,28,"), "full: SIB1");
	struct cell b = {.khz = 1842500, .pci = 5, .nprb = 100, .ports = 2, .sib1_tries = 8, .sib1_rc = -EBADMSG};
	CHECK(scan_log_full(line, sizeof(line), &b, SCAN_CELL_CLEAN, 1, 1) > 0 && fields(line) == fields(scan_log_full_head),
	      "full: an unread cell has every column");
	CHECK(strstr(line, "SIB1: checksum wrong,8,") && strstr(line, ",not read\n") && !strstr(line, "clean"), "unread is not clean, and says why");
	b.sib1_no_mem = true;
	CHECK(!strcmp(scan_sib1_why(&b), "SIB1: no memory"), "why: memory");
	b.sib1_no_mem = false;
	CHECK(scan_log_full(line, 40, &a, SCAN_CELL_CLEAN, 1, 1) == -1, "a cut line is refused");

	/* The same verdicts in another town: the anonymous line does not change with anything else. */
	struct cell here[2] = {a, b}, there[2] = {{.sib1 = true, .khz = 2655000, .pci = 9, .band = 7}, {.khz = 1930000}};
	there[0].si.tac = 9, there[0].si.cell_id = 10, there[0].si.nplmn = 1, there[0].si.plmn[0].mcc = 208;
	const enum scan_cell_verdict v[2] = {SCAN_CELL_REDIRECT, SCAN_CELL_CLEAN};
	CHECK(scan_log_anon(line, sizeof(line), here, v, 2, true) > 0 && scan_log_anon(other, sizeof(other), there, v, 2, true) > 0 &&
	      !strcmp(line, other), "anon: only the verdicts count");
	CHECK(!strcmp(line, "finished,2,1,0,0,0,0,1,0,0\n"), "anon: the counts");
	CHECK(fields(line) == fields(scan_log_anon_head), "anon: a value for each column");

	const struct scan_stats st = {.points = 3005, .not_tunable = 217, .not_heard = 4, .again = 9, .weak = 2, .seconds = 380, .at_limit = 3, .images = 5};
	CHECK(scan_log_scan(line, sizeof(line), &st, 0, true, 0xabcd, 400) > 0 && fields(line) == fields(scan_log_scan_head) &&
	      !strcmp(line, "0000abcd,400,finished,3005,217,4,9,2,0,380,3,5\n"), "an empty scan has its line");
	CHECK(scan_log_scan(line, 20, &st, 0, true, 1, 1) == -1, "scan: a cut line is refused");

	printf(fail ? "%d FAILED\n" : "scan log ok\n", fail);
	return fail ? 1 : 0;
}
