/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Closed-loop power control of one channel of one phone: the TPC field of the next DCI from the level heard last.
 * Accumulated commands (36.213 5.1.1.1 for the PUSCH by DCI 0, 5.1.2.1 for the PUCCH by DCI 1A); both read the field
 * as 0: -1 dB, 1: 0 dB, 2: +1 dB, 3: +3 dB. A phone adds every DCI it hears, so one level heard gives one step. */
#ifndef ENB_TPC_H_
#define ENB_TPC_H_

#include <stdbool.h>
#include <stdint.h>

#define ENB_TPC_HOLD 1      /* the field for 0 dB */
#define ENB_TPC_UP_MAX 6    /* dB a connection is asked up in all: what a wrong level can cost */
#define ENB_TPC_FLOOR -3.0f /* below this nothing was sent (the phone missed its grant): no reason for more power */
#define ENB_TPC_DOWN_MAX 40 /* ... and down: past a phone's range nothing happens */

struct enb_tpc {
	float level;   /* heard last, in the unit of the window */
	bool fresh;    /* ... and not answered yet */
	bool loud;     /* its capture came near the receiver's full scale: down, whatever the level */
	int8_t net;    /* dB asked for since the connection began */
};

static inline void enb_tpc_heard(struct enb_tpc *t, float level, bool loud)
{
	if (level < ENB_TPC_FLOOR && !loud) return;
	t->level = level;
	t->loud = loud;
	t->fresh = true;
}

/* The field for a DCI that goes out now: down above hi, up below lo, else (and with nothing heard since the last) 0 dB. */
static inline int enb_tpc_next(struct enb_tpc *t, float lo, float hi)
{
	int d = 0;
	if (t->fresh) d = t->loud || t->level > hi ? -(t->net > -ENB_TPC_DOWN_MAX) : t->level < lo && t->net < ENB_TPC_UP_MAX;
	t->fresh = false;
	t->net = (int8_t)(t->net + d);
	return ENB_TPC_HOLD + d;
}

#endif /* ENB_TPC_H_ */
