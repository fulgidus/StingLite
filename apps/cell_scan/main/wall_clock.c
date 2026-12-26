/* SPDX-License-Identifier: AGPL-3.0-or-later */
#include "wall_clock.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* 2026 to 2073: anything else is a mistake, a cell's or a hand's. */
#define FIRST 1767225600LL
#define LAST 3281472000LL

#if defined(ESP_PLATFORM)
#include <sys/time.h>
#include "esp_attr.h"
/* The system's time goes on over a restart, not over a power cut: so does this. */
static RTC_NOINIT_ATTR struct clock_state { uint32_t magic; int32_t khz; uint8_t from, sure; } g_clock;
static int64_t system_now(void)
{
	struct timeval tv;
	return gettimeofday(&tv, NULL) == 0 ? (int64_t)tv.tv_sec : 0;
}
static void system_set(int64_t t) { (void)settimeofday(&(struct timeval){.tv_sec = (time_t)t}, NULL); }
#else
static struct clock_state { uint32_t magic; int32_t khz; uint8_t from, sure; } g_clock;
int64_t wall_clock_test_now; /* the PC tests' clock */
static int64_t system_now(void) { return wall_clock_test_now; }
static void system_set(int64_t t) { wall_clock_test_now = t; }
#endif
enum { magic = 0x51c10c4 };

static bool possible(int64_t t) { return t >= FIRST && t < LAST; }

int64_t wall_clock(void)
{
	const int64_t t = g_clock.magic == magic ? system_now() : 0;
	return possible(t) ? t : 0;
}

enum wall_clock_from wall_clock_from(void) { return wall_clock() ? (enum wall_clock_from)g_clock.from : WALL_CLOCK_NONE; }
int64_t wall_clock_sure(void) { return g_clock.sure ? wall_clock() : 0; }

static void set(int64_t t, enum wall_clock_from from, int32_t khz)
{
	system_set(t);
	g_clock = (struct clock_state){.magic = magic, .khz = khz, .from = (uint8_t)from, .sure = from == WALL_CLOCK_USB};
}

void wall_clock_set(int64_t unix_s)
{
	if (possible(unix_s)) set(unix_s, WALL_CLOCK_USB, 0);
}

bool wall_clock_cell(int64_t unix_s, int32_t khz)
{
	if (!possible(unix_s)) return false;
	const int64_t now = wall_clock();
	if (!now) {
		set(unix_s, WALL_CLOCK_CELL, khz);
		return true;
	}
	if (g_clock.from == WALL_CLOCK_CELL && labs((long)(g_clock.khz - khz)) > 1000 && llabs(unix_s - now) <= 60) g_clock.sure = 1;
	return false;
}

/* Days since 1970-01-01 of a Gregorian date. */
static int64_t days_of(int y, int m, int d)
{
	y -= m <= 2;
	const int era = y / 400, yoe = y - era * 400, doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
	return (int64_t)era * 146097 + yoe * 365 + yoe / 4 - yoe / 100 + doy - 719468;
}

int64_t wall_clock_utc(int y, int m, int d, int h, int min, int s)
{
	static const uint8_t len[] = {31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
	if (y < 1970 || y > 2105 || m < 1 || m > 12 || h < 0 || h > 23 || min < 0 || min > 59 || s < 0 || s > 59) return -1;
	const bool leap = (y % 4 == 0 && y % 100 != 0) || y % 400 == 0;
	if (d < 1 || d > len[m - 1] + (m == 2 && leap)) return -1;
	return days_of(y, m, d) * 86400 + h * 3600 + min * 60 + s;
}

void wall_clock_text(int64_t t, char out[WALL_CLOCK_TEXT])
{
	const int64_t z = t / 86400 + 719468;
	const int left = (int)(t % 86400), era = (int)(z / 146097), doe = (int)(z % 146097);
	const int yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365, doy = doe - (365 * yoe + yoe / 4 - yoe / 100), mp = (5 * doy + 2) / 153;
	const int m = mp < 10 ? mp + 3 : mp - 9;
	(void)snprintf(out, WALL_CLOCK_TEXT, "%04u-%02u-%02u %02u:%02u:%02u", (unsigned)(yoe + era * 400 + (m <= 2)) % 10000U, (unsigned)m % 100U,
		       (unsigned)(doy - (153 * mp + 2) / 5 + 1) % 100U, (unsigned)(left / 3600) % 100U, (unsigned)(left / 60 % 60), (unsigned)(left % 60));
}

int64_t wall_clock_words(char *const *w, int n)
{
	int y, m, d, h, min, s = 0, end = 0;
	int64_t t = -1;
	if (n == 1) {
		char *stop;
		t = strtoll(w[0], &stop, 10);
		if (*stop) return -1;
	} else if (n == 2 || n == 3) {
		if (sscanf(w[0], "%4d-%2d-%2d%n", &y, &m, &d, &end) != 3 || w[0][end]) return -1;
		end = 0;
		if (sscanf(w[1], "%2d:%2d%n", &h, &min, &end) != 2 || !end) return -1;
		if (w[1][end]) {
			const char *rest = w[1] + end;
			end = 0;
			if (sscanf(rest, ":%2d%n", &s, &end) != 1 || rest[end]) return -1;
		}
		t = wall_clock_utc(y, m, d, h, min, s);
		if (t >= 0 && n == 3) {
			char *stop;
			const float hours = strtof(w[2], &stop);
			if (stop == w[2] || *stop || !(hours >= -12.0f && hours <= 14.0f)) return -1;
			t -= (int64_t)(hours * 3600.0f);
		}
	}
	return possible(t) ? t : -1;
}
