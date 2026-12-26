/* SPDX-License-Identifier: AGPL-3.0-or-later */
#include "known.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "wall_clock.h"

int known_days = 7, known_scans = 10;

const char known_head[] = "mhz,pci,last_heard_utc,missed_scans\n";

static void drop(struct known *k, int i)
{
	k->n--;
	memmove(&k->e[i], &k->e[i + 1], sizeof(k->e[0]) * (size_t)(k->n - i));
	k->changed = true;
}

struct known_cell *known_add(struct known *k, int32_t khz, int pci)
{
	if (khz < 1840000 || khz > 2780000) return NULL;
	for (int i = 0; i < k->n; i++) {
		struct known_cell *c = &k->e[i];
		if (pci < 0 ? c->khz == khz : c->pci == pci && labs(c->khz - khz) <= 300) return c; /* it may show a point or two off */
	}
	for (int i = 0; i < k->n; i++)
		if (k->e[i].khz == khz && k->e[i].pci < 0) { /* the neighbour has a number now */
			k->e[i].pci = (int16_t)pci;
			k->changed = true;
			return &k->e[i];
		}
	if (k->n == KNOWN_MAX) { /* the one missed most goes, then the oldest */
		int out = 0;
		for (int i = 1; i < k->n; i++)
			if (k->e[i].missed > k->e[out].missed || (k->e[i].missed == k->e[out].missed && k->e[i].seen <= k->e[out].seen)) out = i;
		drop(k, out);
	}
	memmove(&k->e[1], &k->e[0], sizeof(k->e[0]) * (size_t)k->n);
	k->e[0] = (struct known_cell){.khz = khz, .pci = (int16_t)pci};
	k->n++;
	k->changed = true;
	return &k->e[0];
}

void known_heard(struct known *k, int32_t khz, int pci, int64_t now, bool sure)
{
	struct known_cell *c = known_add(k, khz, pci);
	if (!c) return;
	if (c->missed || c->khz != khz || now) k->changed = true;
	c->khz = khz;
	c->missed = 0;
	c->flags |= KNOWN_HEARD;
	if (!now) return;
	c->seen = (uint32_t)now;
	c->flags = (uint8_t)(sure ? c->flags & ~KNOWN_DOUBT : c->flags | KNOWN_DOUBT);
}

void known_begin(struct known *k, bool scan)
{
	for (int i = 0; i < k->n; i++) k->e[i].flags &= (uint8_t)~(scan ? KNOWN_VISITED | KNOWN_COVERED | KNOWN_HEARD : KNOWN_VISITED);
}

void known_visited(struct known *k, int32_t khz, bool captured)
{
	for (int i = 0; i < k->n; i++)
		if (k->e[i].khz == khz) k->e[i].flags |= captured ? KNOWN_VISITED | KNOWN_COVERED : KNOWN_VISITED;
}

void known_end(struct known *k)
{
	for (int i = 0; i < k->n; i++) {
		struct known_cell *c = &k->e[i];
		if (!(c->flags & KNOWN_COVERED) || (c->flags & KNOWN_HEARD) || c->missed == UINT8_MAX) continue;
		c->missed++;
		k->changed = true;
	}
}

int known_prune(struct known *k, int64_t now, int days, int scans)
{
	const int was = k->n;
	for (int i = k->n - 1; i >= 0; i--) {
		const struct known_cell *c = &k->e[i];
		const bool dated = now > 0 && c->seen && !(c->flags & KNOWN_DOUBT) && (int64_t)c->seen <= now + 86400; /* a date to come is a wrong one */
		if (dated ? days > 0 && now - (int64_t)c->seen > (int64_t)days * 86400 : scans > 0 && c->missed >= scans) drop(k, i);
	}
	return was - k->n;
}

void known_line(const struct known_cell *c, char out[KNOWN_LINE])
{
	char when[WALL_CLOCK_TEXT] = "";
	if (c->seen) wall_clock_text(c->seen, when);
	(void)snprintf(out, KNOWN_LINE, "%ld.%ld,%d,%s%s,%u\n", (long)(c->khz / 1000), (long)(c->khz % 1000 / 100), c->pci, when,
		       c->seen && (c->flags & KNOWN_DOUBT) ? "?" : "", c->missed);
}

int known_read_line(struct known *k, const char *line)
{
	long mhz, tenth;
	int pci, at = 0;
	if (sscanf(line, "%ld.%1ld,%d,%n", &mhz, &tenth, &pci, &at) != 3 || !at || mhz < 1000 || mhz > 9999 || tenth < 0 || pci < -1 || pci > 503)
		return -1;
	int y, mo, d, h, mi, s;
	int64_t seen = 0;
	if (sscanf(line + at, "%4d-%2d-%2d %2d:%2d:%2d", &y, &mo, &d, &h, &mi, &s) == 6) seen = wall_clock_utc(y, mo, d, h, mi, s);
	const char *comma = strchr(line + at, ',');
	const long missed = comma ? strtol(comma + 1, NULL, 10) : 0;
	if (k->n == KNOWN_MAX) return -1; /* the file is in order: what is first matters most */
	const int32_t khz = (int32_t)(mhz * 1000 + tenth * 100);
	const int n = k->n;
	struct known_cell *c = known_add(k, khz, pci);
	if (!c) return -1;
	if (k->n > n) { /* a new one is put first: to the end with it */
		const struct known_cell moved = k->e[0];
		memmove(&k->e[0], &k->e[1], sizeof(moved) * (size_t)n);
		k->e[n] = moved;
		c = &k->e[n];
	}
	if (seen > 0) {
		c->seen = (uint32_t)seen;
		if (strchr(line + at, '?')) c->flags |= KNOWN_DOUBT;
	}
	c->missed = (uint8_t)(missed < 0 ? 0 : missed > UINT8_MAX ? UINT8_MAX : missed);
	return 0;
}

void known_text(const struct known *k, char out[KNOWN_TEXT])
{
	size_t at = 0;
	out[0] = '\0';
	for (int i = 0; i < k->n; i++)
		at += (size_t)snprintf(out + at, KNOWN_TEXT - at, "%s%ld/%d/%u", at ? "," : "", (long)(k->e[i].khz / 100), k->e[i].pci, k->e[i].missed);
}

void known_read_text(struct known *k, const char *text)
{
	while (*text) {
		long tenths = 0;
		int pci = -1;
		unsigned missed = 0;
		char line[KNOWN_LINE];
		const int got = sscanf(text, "%ld/%d/%u", &tenths, &pci, &missed);
		if (got >= 1 && tenths >= 10000 && tenths <= 99999) {
			(void)snprintf(line, sizeof(line), "%ld.%ld,%d,,%u\n", tenths / 10, tenths % 10, got >= 2 ? pci : -1, got == 3 ? missed & 255U : 0U);
			const int n = k->n;
			bool have = false;
			for (int i = 0; i < n; i++) have |= k->e[i].khz == tenths * 100 && (got < 2 || pci < 0 || k->e[i].pci == pci);
			if (!have) (void)known_read_line(k, line);
		}
		const char *next = strchr(text, ',');
		if (!next) break;
		text = next + 1;
	}
}

bool known_cell(const struct known *k, int32_t khz, int pci)
{
	for (int i = 0; i < k->n; i++)
		if (k->e[i].pci == pci && labs((long)(k->e[i].khz - khz)) <= 300) return true; /* a weak one may show a point or two beside */
	return false;
}
