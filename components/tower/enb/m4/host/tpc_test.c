/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* enb_tpc.h against a phone that adds every command (36.213 5.1.1.1): the level ends inside the window, one step for
 * one level heard, no more than ENB_TPC_UP_MAX up. Build and run: ../../host/run.sh tpc */
#include <stdio.h>

#include "enb_tpc.h"

static int fails;
#define CHECK(c) do { if (!(c)) { printf("FAIL line %d: %s\n", __LINE__, #c); fails++; } } while (0)

/* n grants to a phone heard at start dB; the level after them. */
static float run(struct enb_tpc *t, float start, int n, int loud_until)
{
	static const int db[4] = {-1, 0, 1, 3};
	float level = start;
	for (int i = 0; i < n; i++) {
		enb_tpc_heard(t, level, i < loud_until);
		const int f = enb_tpc_next(t, 10.0f, 20.0f);
		level += (float)db[f];
		CHECK(enb_tpc_next(t, 10.0f, 20.0f) == ENB_TPC_HOLD);   /* a second DCI with nothing new heard: 0 dB */
	}
	return level;
}

int main(void)
{
	struct enb_tpc t = {0};
	CHECK(enb_tpc_next(&t, 10.0f, 20.0f) == ENB_TPC_HOLD);   /* nothing heard yet */
	CHECK(run(&t, 30.0f, 30, 0) == 20.0f && t.net == -10);   /* down to the window's top, and no further */
	t = (struct enb_tpc){0};
	CHECK(run(&t, 6.0f, 30, 0) == 10.0f && t.net == 4);      /* up to its bottom */
	t = (struct enb_tpc){0};
	CHECK(run(&t, 15.0f, 30, 0) == 15.0f && t.net == 0);     /* inside: left alone */
	t = (struct enb_tpc){0};
	CHECK(run(&t, 0.0f, 30, 0) == (float)ENB_TPC_UP_MAX && t.net == ENB_TPC_UP_MAX);   /* a wrong level costs this much */
	t = (struct enb_tpc){0};
	CHECK(run(&t, 15.0f, 8, 3) == 12.0f && t.net == -3);     /* a loud capture: down, whatever the level */
	t = (struct enb_tpc){0};   /* grants that bring nothing (-9 dB read) cost ENB_TPC_UP_MAX, and a good level takes it back */
	for (int i = 0; i < 20; i++) {
		enb_tpc_heard(&t, -9.0f, false);
		CHECK(enb_tpc_next(&t, 10.0f, 20.0f) == ENB_TPC_HOLD + (i < ENB_TPC_UP_MAX));
	}
	CHECK(run(&t, 16.0f + (float)ENB_TPC_UP_MAX, 30, 0) == 20.0f && t.net == 4);
	t = (struct enb_tpc){0};
	CHECK(run(&t, 100.0f, 60, 0) == 100.0f - (float)ENB_TPC_DOWN_MAX);
	printf(fails ? "FAIL\n" : "PASS\n");
	return fails != 0;
}
