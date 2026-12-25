/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Host simulation of the 20 MHz uplink rule (s3_lte_ul_pick, as apps/mhz20's session loop calls it) against an
 * eNodeB whose RLC polls SRB1 and the bearer at once. Per 1 ms: uplink grants (8-40 ms apart while we owe, gaps
 * that end in a knock and hold the polls), lost blocks both ways. The bearer's downlink: the reply to each DNS query, first a 1-byte
 * segment with poll in 54% of cases (the full reply after our NACK), re-polled every 150-600 ms until our STATUS
 * covers it; no STATUS for 1.4 s and the eNodeB stops the bearer (dead for the rest of the attempt).
 * SRB1 busy (its resends and polls in flight): it owes at a grant with chance srb1_load, for a while after each
 * bearer poll (both polled at once). Rules: SRB1 first (current), the bearer's STATUS first, and both in one block
 * (the STATUS rides in an SRB1 block with room; not built: one transmitter per block today). Numbers per case:
 * replies, dead bearers, delay from a STATUS due to sent, SRB1 grants lent to the bearer. Seeded: same draws. */
#include <stdio.h>
#include <stdlib.h>

#include "s3_lte_attach.h"

#define MAX(a, b) ((a) > (b) ? (a) : (b))

enum rule { cur, first, both, rules };
static const char *const rule_name[rules] = {"SRB1 first (now)", "STATUS first", "both in one block"};

struct scenario {
	const char *name;
	double srb1_load;	/* SRB1 busy (its resends): chance it owes at a grant; 0: only the eNodeB's SRB1 polls */
	double p_long;		/* chance SRB1 stays busy busy_lo..busy_hi ms from a bearer poll, else 0..300 ms */
	unsigned busy_lo, busy_hi;
	double ul_loss, busy_ul_loss, dl_loss;	/* blocks lost after HARQ; busy_ul_loss while SRB1 is busy */
	double p_seg;		/* chance a reply comes first as its 1-byte segment with poll (measured 0.54) */
	unsigned poll_lo, poll_hi, max_tx;	/* the eNodeB's poll spacing, ms; its transmissions before it stops */
	double outage;		/* chance per reply of a grant gap of 1.0-1.5 s starting at its first poll */
	double room;		/* both in one block: chance the SRB1 block has room for the STATUS */
	int force_ack_loss;	/* the first STATUS that would ACK the reply is lost (round 14's dead bearer) */
	int queries;
};

struct tally {
	unsigned queries, answered, dead, srb1_owed, srb1_given, ack_lost;
	unsigned delay_n, delay_over;
	double delay_sum;
};

static double u(void) { return drand48(); }
static unsigned span(unsigned lo, unsigned hi) { return lo + (unsigned)(drand48() * (hi - lo + 1)); }

/* One attempt. The eNodeB's bearer is one RLC entity; reply k answers query k (bit k of sent, got). Each poll is a
 * transmission of the unacknowledged reply; the eNodeB stops the bearer at its max_tx-th (maxRetxThreshold; 0: when
 * 1.4 s pass from the first poll). Our STATUS acknowledges when we hold every reply sent (the polls stop), else it
 * NACKs: the reply goes again at once (a transmission), whole with chance 0.9. The next query starts once its reply
 * is in, or 4 s after the start; the attempt goes on until the eNodeB has its acknowledgement. */
static void attempt(const struct scenario *sc, enum rule r, struct tally *t)
{
	enum { end = 30000, giveup_ms = 1400 };
	unsigned now = 0, next_grant = span(8, 40), gap_end = 0, q = 0, q_start = 0, busy_until = 0, tx = 0;
	unsigned srb1_poll_at = span(300, 1500), reply_at = 0, first_poll = 0, next_poll = 0, due_since = 0;
	unsigned sent = 0, got = 0;
	bool query_owed = true, dead = false, srb1_unit = false, polling = false, status_due = false, ack_lost = false;

	while (now < end && !dead && (q < (unsigned)sc->queries || polling)) {
		now++;
		if (now >= srb1_poll_at) { /* the eNodeB's SRB1 poll: one STATUS owed */
			srb1_unit = true;
			srb1_poll_at = now + span(500, 1500);
		}
		if (reply_at && now == reply_at) { /* the reply, ~300 ms after the query went */
			sent |= 1U << q;
			if (!polling) first_poll = now, tx = 0;
			tx++;
			polling = true;
			next_poll = now + span(sc->poll_lo, sc->poll_hi);
			busy_until = now + (u() < sc->p_long ? span(sc->busy_lo, sc->busy_hi) : span(0, 300));
			if (u() < sc->outage) gap_end = now + span(1000, 1500);
			if (u() >= sc->dl_loss) {
				if (u() >= sc->p_seg) got |= 1U << q; /* else only its first byte, with the poll */
				if (!status_due) due_since = now;
				status_due = true;
			}
		}
		if (polling && now >= next_poll) { /* the re-poll, or the end of the bearer */
			tx++;
			dead = sc->max_tx ? tx > sc->max_tx : now - first_poll > giveup_ms;
			next_poll = now + span(sc->poll_lo, sc->poll_hi);
			if (!dead && u() >= sc->dl_loss && !status_due) {
				status_due = true;
				due_since = now;
			}
		}
		const bool srb1 = srb1_unit || (now < busy_until && u() < sc->srb1_load);
		const double ul_loss = now < busy_until ? sc->busy_ul_loss : sc->ul_loss;

		if (now < gap_end) { /* no grant until the knock; the eNodeB's polls wait too (seen in #3) */
			next_grant = gap_end + span(100, 400);
			next_poll = MAX(next_poll, next_grant + span(sc->poll_lo, sc->poll_hi));
		}
		if (!dead && now >= next_grant && (srb1 || status_due || query_owed)) {
			const enum s3_lte_ul_rb rb = s3_lte_ul_pick(false, srb1, true, status_due, r == first);
			bool status_now = false;

			next_grant = now + span(8, 40);
			t->srb1_owed += srb1;
			if (rb == S3_LTE_UL_DRB) {
				t->srb1_given += srb1;
				if (status_due) {
					status_now = true;
				} else if (query_owed && q < (unsigned)sc->queries && u() >= ul_loss) {
					query_owed = false;
					reply_at = now + span(250, 350);
				}
			} else {
				srb1_unit = false;
				status_now = r == both && status_due && u() < sc->room;
			}
			if (status_now) {
				const bool all = got == sent, lose = sc->force_ack_loss && all && !ack_lost;

				status_due = false;
				t->delay_sum += now - due_since;
				t->delay_n++;
				t->delay_over += now - due_since > 300;
				ack_lost |= lose;
				t->ack_lost += lose;
				if (polling && !lose && u() >= ul_loss) {
					if (all) {
						polling = false;
					} else { /* our NACK: the missing replies again at once, polled */
						dead = sc->max_tx && ++tx > sc->max_tx;
						if (u() >= sc->dl_loss && u() < 0.9) got = sent;
						status_due = !dead;
						due_since = now;
					}
				}
			}
		}
		if (q < (unsigned)sc->queries && ((got >> q & 1U) || now >= q_start + 4000)) { /* the next query */
			q++;
			q_start = now;
			query_owed = true;
			reply_at = 0;
		}
	}
	t->queries += (unsigned)sc->queries; /* the ones a dead bearer never got count as lost */
	t->answered += (unsigned)__builtin_popcount(got);
	t->dead += dead;
}

int main(void)
{
	/* SRB1 load, p_long, busy ms, losses up / up while busy / down, 1-byte first, polls ms, max_tx, gaps, room, ACK
	 * lost, queries. The (d) and r14 rows illustrate the mechanism with assumed values; the others vary them. */
	static const struct scenario cases[] = {
		/* (d) 1, r14_r19dbg_2 #0 q5: the reply only as its 1-byte segment, polls 78-204 ms apart, 7 of them, SRB1
		 * taking every grant (58) from the poll on. */
		{"(d)1 replay: 1-byte reply, SRB1 owes 1.5-2.5 s", 1.0, 1.0, 1500, 2500, 0, 0, 0, 1.0, 80, 210, 7, 0, 0.7,
		 0, 3},
		/* (d) 2, #3 q0: no grant from 0.3 s after the poll until a knock 1.3 s later, SRB1 first after it. */
		{"(d)2 replay: 1-byte reply, grant gap, SRB1 busy", 1.0, 1.0, 1500, 2000, 0, 0, 0, 1.0, 100, 170, 7, 1.0, 0.7,
		 0, 3},
		{"(d)2 with our blocks lost 50% while SRB1 busy", 1.0, 1.0, 1500, 2000, 0, 0.5, 0, 1.0, 100, 170, 7, 1.0, 0.7,
		 0, 3},
		{"r14 dead bearer: our ACK lost, SRB1 busy", 1.0, 1.0, 800, 2000, 0, 0, 0, 0.54, 150, 600, 7, 0, 0.7, 1, 3},
		{"r14 dead bearer: our ACK lost, SRB1 free", 0.0, 0.0, 0, 0, 0, 0, 0, 0.54, 150, 600, 7, 0, 0.7, 1, 3},
		{"r19-like 6 q: long busy 3%, load 1.0", 1.0, 0.03, 1500, 2500, 0.02, 0.02, 0.02, 0.54, 150, 600, 7, 0.01,
		 0.7, 0, 6},
		{"r19-like 6 q: long busy 3%, load 0.6", 0.6, 0.03, 1500, 2500, 0.02, 0.02, 0.02, 0.54, 150, 600, 7, 0.01,
		 0.7, 0, 6},
		{"r19-like 6 q, eNB stop at 1.4 s (time model)", 1.0, 0.03, 1500, 2500, 0.02, 0.02, 0.02, 0.54, 150, 600, 0,
		 0.01, 0.7, 0, 6},
		{"harsh 6 q: long busy 20%, loss 5/10%, gaps 10%", 1.0, 0.20, 1500, 2500, 0.05, 0.05, 0.10, 0.54, 150, 600, 7,
		 0.10, 0.7, 0, 6},
		{"no SRB1 load 6 q: loss 5/10%, gaps 10%", 0.0, 0.0, 0, 0, 0.05, 0.05, 0.10, 0.54, 150, 600, 7, 0.10, 0.7, 0,
		 6},
	};



	printf("%-50s %-18s %8s %7s %9s %8s %9s %8s\n", "case", "rule", "answered", "dead", "STATUS ms", ">300 ms",
	       "SRB1 lent", "ACK lost");
	printf("(answered: of all queries; dead: attempts whose bearer the eNodeB stopped; STATUS ms: due to sent;\n"
	       " SRB1 lent: grants SRB1 wanted that the bearer took)\n");
	for (size_t c = 0; c < sizeof(cases) / sizeof(cases[0]); c++) {
		for (int r = 0; r < rules; r++) {
			struct tally t = {0};

			srand48(1234 + (long)c); /* the same draws for every rule */
			for (int a = 0; a < 20000; a++) attempt(&cases[c], (enum rule)r, &t);
			printf("%-50s %-18s %7.1f%% %6.1f%% %9.0f %7.1f%% %8.1f%% %8u\n", r ? "" : cases[c].name, rule_name[r],
			       100.0 * t.answered / t.queries, 100.0 * t.dead / 20000,
			       t.delay_n ? t.delay_sum / t.delay_n : 0.0, t.delay_n ? 100.0 * t.delay_over / t.delay_n : 0.0,
			       t.srb1_owed ? 100.0 * t.srb1_given / t.srb1_owed : 0.0, t.ack_lost);
		}
	}
	return 0;
}
