/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The first access to a cell whose SIB1 is read. Only in a build that may transmit (CONFIG_NR_PHONE_ALLOW_TX). */
#ifndef NR_ACCESS_H_
#define NR_ACCESS_H_
#include "nr_air.h"

/* Makes the preamble for the cell once and keeps it in the flash partition "prach" (seconds; no radio meanwhile). 0 or -errno. */
int nr_access_prepare(struct nr_air *l, int rapid);

struct nr_access {
	int rapid, gain, msg3_gain;	/* the preamble; the sender's steps, 0 (weakest) to 17: for it, for Msg3 and the answer */
	/* Msg3's block of size bytes (at least 7: its first element with 6 bytes): its size, or -errno. */
	int (*fill)(void *context, uint8_t *mac, size_t size);
	void *context;
	bool connected;		/* Msg3 names a phone the cell knows: stop after it, the cell's next order settles it */
	/* What came of it: the step reached, and the first error. */
	enum { NR_AT_NOTHING, NR_AT_PREAMBLE, NR_AT_RESPONSE, NR_AT_MSG3, NR_AT_MSG4, NR_AT_ANSWER } step;
	int64_t at_ms[6];	/* when (sdr_uptime_ms()), up to step */
	int error;
	struct nr_rar rar;
	struct nr_pusch msg3;
	int bytes;			/* Msg4's size */
	struct nr_dci dci;		/* Msg4's */
	uint8_t block[NR_BLOCK];	/* Msg4 */
	bool ours;			/* the contention went to us */
};
/* One try. */
void nr_access(struct nr_air *l, struct nr_access *a);

/* For the connection after it (nr_connect.c): when a frame for slot n starts; the staged banks sent then with the LO at mhz, the receiver
 * back afterwards (-ETIME: too late, nothing was sent); the LO for a block (up_lo_mhz or 7 MHz beside it). */
uint32_t nr_send_cycle(const struct nr_air *l, int n, int advance);
int nr_send(const struct nr_air *l, int mhz, const size_t counts[3], uint32_t at);
void nr_answer_for(const struct nr_air *l);	/* nr_radio_answer for this cell: a yes on SIB1's places */
int nr_send_lo(const struct nr_air *l, const struct nr_pusch *p);
#endif
