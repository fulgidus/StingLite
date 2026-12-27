/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* A test call between two of our phones on our own cell: speech frames and four small messages, through the data session but without IP, UDP and
 * RTP: their 40 bytes would cost a second block for every packet. A packet begins with 0xa and the other phone's number (the last four bits of
 * its address); the cell exchanges it for the sender's (nr_core.c, relay). Not what a commercial phone calls with (that is SIP, IMS and RTP).
 * The speech coder is the caller's: a frame is 20 ms in 12 bytes (AMR at 4.75 kbit/s, without its first byte). No heap, no clock, no log.
 * now: free running milliseconds. */
#ifndef NR_CALL_H_
#define NR_CALL_H_
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

enum { NR_CALL_FRAME = 12, NR_CALL_MS = 20, NR_CALL_AHEAD = 64, NR_CALL_BUNDLE = 16 };
enum nr_call_state { NR_CALL_IDLE, NR_CALL_DIALING, NR_CALL_RINGING, NR_CALL_TALKING };

struct nr_call {
	/* Set by the owner. */
	int (*send)(void *context, const uint8_t *packet, size_t size);	/* nr_ue_send_ip(); 0: taken */
	void *context;
	uint8_t bundle;			/* frames a packet, 1 to 16: more cost delay, fewer cost air */
	uint8_t margin;			/* frames kept in hand against packets that come late */
	/* To read. */
	uint8_t state;
	uint16_t rtt_ms;		/* a packet there and back, the last one measured; 0: none yet */
	uint32_t sent, received, missed, late, dropped;	/* frames: sent, come, not there when due, come after that, left out to catch up */
	/* Inside. */
	uint8_t other;			/* the other phone's number */
	uint16_t id;
	uint32_t clock, due, heard, told, dialed;	/* frames sent, the next one to play; when: the last packet, the last message, the call's begin */
	uint32_t have[NR_CALL_AHEAD / 32];	/* which of the frames ahead are there */
	uint8_t ahead[NR_CALL_AHEAD][NR_CALL_FRAME];
	uint8_t filled, empty;		/* frames of our next packet; of theirs missed in a row */
	bool playing;
	uint8_t out[NR_CALL_BUNDLE * NR_CALL_FRAME];
};

/* send, context, bundle and margin stay. */
void nr_call_init(struct nr_call *c);
int nr_call_dial(struct nr_call *c, const uint8_t other[4], uint32_t now);	/* its address */
int nr_call_answer(struct nr_call *c, uint32_t now);	/* while it rings */
void nr_call_end(struct nr_call *c);
/* A received packet: whether it was the call's. */
bool nr_call_in(struct nr_call *c, const uint8_t *packet, size_t size, uint32_t now);
void nr_call_tick(struct nr_call *c, uint32_t now);	/* some times a second */
/* Every 20 ms while talking: a coded frame to send; the next one to play, false: none came, conceal it. */
void nr_call_talk(struct nr_call *c, const uint8_t frame[NR_CALL_FRAME]);
bool nr_call_listen(struct nr_call *c, uint8_t frame[NR_CALL_FRAME]);
#endif
