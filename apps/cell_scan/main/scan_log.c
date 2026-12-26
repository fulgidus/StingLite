/* SPDX-License-Identifier: AGPL-3.0-or-later */
#include "scan_log.h"

#include "wall_clock.h"

#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

const char scan_log_full_head[] =
	"boot,uptime_s,mhz,band,pci,signal_db,snr_db,offset_hz,clock_ppb,width_prb,ports,sfn,sib1,sib1_tries,sib1_rc,plmn,tac,"
	"cell_id,sib1_band,barred,tdd,si_messages,sibs_scheduled,sibs_read,si_overflow,lte_prio,legacy_prio,prach_index,"
	"null_cipher,redirect_rat,imsi_request,verdict,utc\n";

const char scan_log_anon_head[] = "scan,cells,not_read,clean,hint,legacy_only,downgrade,redirect,identity_asked,cipher_stripped\n";

const char scan_log_scan_head[] = "boot,uptime_s,scan,points,not_tunable,not_heard,listened_again,not_confirmed,cells,seconds,at_limit,images,utc\n";

static const char *when(int64_t utc, char out[WALL_CLOCK_TEXT])
{
	out[0] = 0;
	if (utc) wall_clock_text(utc, out);
	return out;
}

int scan_log_scan(char *out, size_t size, const struct scan_stats *s, int cells, bool finished, unsigned boot, unsigned uptime_s, int64_t utc)
{
	char at[WALL_CLOCK_TEXT];
	const int len = snprintf(out, size, "%08x,%u,%s,%d,%d,%d,%d,%d,%d,%d,%d,%d,%s\n", boot, uptime_s, finished ? "finished" : "stopped",
				 s->points, s->not_tunable, s->not_heard, s->again, s->weak, cells, s->seconds, s->at_limit, s->images, when(utc, at));
	return len > 0 && (size_t)len < size ? len : -1;
}

const char *scan_sib1_why(const struct cell *c)
{
	if (c->sib1) return "read";
	if (c->sib1_no_mem || c->sib1_rc == -ENOMEM) return "SIB1: no memory";
	if (!c->sib1_tries) return c->nprb ? "SIB1 not tried" : "no MIB";
	switch (c->sib1_rc) {
	case -ENOLCK: return "SIB1: no timing lock";
	case -EIO: return "SIB1: control not readable";
	case -ENOMSG: return "SIB1: no grant found";
	case -EBADMSG: return "SIB1: checksum wrong";
	case -ETIME:
	case -ETIMEDOUT: return "SIB1: capture late";
	default: return c->sib1_rc > 0 ? "SIB1: fields not understood" : "SIB1 not decoded";
	}
}

static int whole(int len, size_t size) { return len > 0 && (size_t)len < size ? len : -1; }

int scan_log_full(char *out, size_t size, const struct cell *c, enum scan_cell_verdict v, unsigned boot, unsigned uptime_s, int64_t utc)
{
	char plmn[72] = "", id[48] = ",,,", lte[4] = "", legacy[4] = "", now[WALL_CLOCK_TEXT];
	size_t at = 0;

	if (c->sib1) {
		for (int i = 0; i < c->si.nplmn && i < 6 && at + 12 < sizeof(plmn); i++)
			at += (size_t)snprintf(plmn + at, sizeof(plmn) - at, "%s%03d-%0*d", i ? " " : "", c->si.plmn[i].mcc,
					       c->si.plmn[i].mnc_digits, c->si.plmn[i].mnc);
		(void)snprintf(id, sizeof(id), "%u,%u,%d,%d", c->si.tac, c->si.cell_id, c->si.band, c->si.barred);
	}
	if (c->lte_prio_set) (void)snprintf(lte, sizeof(lte), "%u", (unsigned)c->lte_prio);
	if (c->legacy_prio_set) (void)snprintf(legacy, sizeof(legacy), "%u", (unsigned)c->legacy_prio);
	const int len = snprintf(
		out, size, "%08x,%u,%ld.%ld,%d,%d,%.1f,%.1f,%.0f,%ld,%d,%d,%d,%s,%u,%d,%s,%s,%d,%u,0x%x,0x%x,%d,%s,%s,%d,%d,%u,%u,%s,%s\n",
		boot, uptime_s, (long)(c->khz / 1000), (long)(c->khz % 1000 / 100), c->band, c->pci, (double)c->signal_db,
		(double)c->snr_db, (double)c->cfo_hz, (long)c->ppb, c->nprb, c->ports, c->sfn, scan_sib1_why(c), c->sib1_tries,
		c->sib1_rc, plmn, id, c->layout != CS_FDD_NORMAL, c->n_sched, c->sib_schedule_mask | (c->sib16 ? 1U << 16 : 0U), c->sib_seen_mask,
		c->si_overflow, lte, legacy, c->prach_index, c->null_cipher, c->redirect_rat, c->imsi_verdict,
		scan_cell_verdict_name(v), when(utc, now));
	return whole(len, size);
}

bool scan_log_full_read(char *line, struct cell *c)
{
	enum { MHZ = 2, BAND, PCI, SIGNAL, SNR, CFO, PPB, PRB, PORTS, SFN, WHY, TRIES, RC, PLMN, TAC, ID, SIB1_BAND, BARRED, TDD, N_SCHED,
	       SCHED, SEEN, OVERFLOWS, LTE, LEGACY, PRACH, CIPHER, REDIRECT, IMSI, VERDICT, UTC, FIELDS };
	char *f[FIELDS];
	int n = 0;
	long mhz, tenth;

	for (char *p = line; p && n < FIELDS; n++) {
		f[n] = p;
		p = strchr(p, ',');
		if (p) *p++ = '\0';
	}
	memset(c, 0, sizeof(*c));
	if (n != FIELDS || sscanf(f[MHZ], "%ld.%1ld", &mhz, &tenth) != 2 || mhz < 1000 || mhz > 9999) return false;
#define INT(i) ((int)strtol(f[i], NULL, 10))
	c->khz = (int32_t)(mhz * 1000 + tenth * 100);
	c->band = INT(BAND), c->pci = INT(PCI), c->nprb = INT(PRB), c->ports = INT(PORTS), c->sfn = INT(SFN);
	if (c->pci < 0 || c->pci > 503) return false;
	c->signal_db = strtof(f[SIGNAL], NULL), c->snr_db = strtof(f[SNR], NULL), c->cfo_hz = strtof(f[CFO], NULL);
	c->ppb = (int32_t)strtol(f[PPB], NULL, 10);
	c->sib1 = !strcmp(f[WHY], "read");
	c->sib1_no_mem = !strcmp(f[WHY], "SIB1: no memory");
	c->sib1_tries = (uint8_t)INT(TRIES), c->sib1_rc = (int16_t)INT(RC);
	for (char *p = f[PLMN]; c->sib1 && *p && c->si.nplmn < 6;) {
		int mcc, mnc, at = 0, from = 0;
		if (sscanf(p, "%d-%n%d%n", &mcc, &from, &mnc, &at) != 2) break;
		c->si.plmn[c->si.nplmn].mcc = mcc;
		c->si.plmn[c->si.nplmn].mnc = mnc;
		c->si.plmn[c->si.nplmn++].mnc_digits = at - from;
		p += at;
		while (*p == ' ') p++;
	}
	c->si.tac = (unsigned)strtoul(f[TAC], NULL, 10), c->si.cell_id = (unsigned)strtoul(f[ID], NULL, 10);
	c->si.band = INT(SIB1_BAND), c->si.barred = INT(BARRED) != 0;
	c->si.tdd_sa = c->si.tdd_ssp = -1;
	c->si.tdd = INT(TDD) != 0;
	c->layout = c->si.tdd ? CS_TDD_NORMAL : CS_FDD_NORMAL;
	c->n_sched = (uint8_t)INT(N_SCHED);
	const unsigned long sched = strtoul(f[SCHED], NULL, 16);
	c->sib_schedule_mask = (uint16_t)sched, c->sib16 = (sched >> 16 & 1) != 0;
	c->sib_seen_mask = (uint16_t)strtoul(f[SEEN], NULL, 16);
	c->si_overflow = INT(OVERFLOWS) != 0;
	c->lte_prio_set = f[LTE][0] != '\0', c->lte_prio = (uint8_t)INT(LTE);
	c->legacy_prio_set = f[LEGACY][0] != '\0', c->legacy_prio = (uint8_t)INT(LEGACY);
	c->prach_index = (int8_t)INT(PRACH);
	c->null_cipher = INT(CIPHER) != 0, c->redirect_rat = (uint8_t)INT(REDIRECT), c->imsi_verdict = (uint8_t)INT(IMSI);
#undef INT
	return true;
}

int scan_log_anon(char *out, size_t size, const enum scan_cell_verdict *v, int n, bool finished)
{
	static const enum scan_cell_verdict kinds[] = {SCAN_CELL_CLEAN, SCAN_CELL_HINT, SCAN_CELL_LEGACY_ONLY,
						       SCAN_CELL_DOWNGRADE, SCAN_CELL_REDIRECT, SCAN_CELL_IDENTITY_ASKED,
						       SCAN_CELL_CIPHER_STRIPPED};
	enum { nkinds = sizeof(kinds) / sizeof(kinds[0]) };
	int count[nkinds] = {0}, unread = 0;

	for (int i = 0; i < n; i++) {
		unread += v[i] == SCAN_CELL_NOT_READ;
		for (int k = 0; k < nkinds; k++) count[k] += v[i] == kinds[k];
	}
	return whole(snprintf(out, size, "%s,%d,%d,%d,%d,%d,%d,%d,%d,%d\n", finished ? "finished" : "stopped", n, unread, count[0],
			      count[1], count[2], count[3], count[4], count[5], count[6]), size);
}

void scan_log_tail(FILE *f, bool csv, int lines, int (*out)(const char *fmt, ...), bool (*stop)(void))
{
	char part[128];
	long skip = 0, at = 0;
	bool start = true;

	if (lines > 0) {
		while (fgets(part, sizeof(part), f)) skip += strchr(part, '\n') != NULL || feof(f);
		skip -= lines;
		rewind(f);
	}
	while (fgets(part, sizeof(part), f) && !(start && stop())) {
		if (at >= skip || (csv && at == 0)) (void)out("%s", part);
		start = strchr(part, '\n') != NULL;
		at += start;
	}
	if (!start) (void)out("\n");
}
