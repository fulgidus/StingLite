/* SPDX-License-Identifier: AGPL-3.0-or-later */
#include "nr_call.h"

#include <errno.h>
#include <string.h>

enum { DIAL = 1, RING, ACCEPT, BYE, PROBE, ECHO };
/* A message: 0xa, whom; 0x80 + kind; call (2); time (4). Speech: 0xa, whom; the call's last 7 bits; the first frame's number (2); the frames. */
enum { message = 8, head = 4, again_ms = 500, probe_ms = 2000, give_up_ms = 30000, silent_ms = 8000, far_behind = 25 };

static void put16(uint8_t *p, unsigned v) { p[0] = (uint8_t)(v >> 8), p[1] = (uint8_t)v; }
static unsigned get16(const uint8_t *p) { return (unsigned)p[0] << 8 | p[1]; }
static uint32_t get32(const uint8_t *p) { return (uint32_t)get16(p) << 16 | get16(p + 2); }

static void tell(struct nr_call *c, uint8_t kind, uint32_t time)
{
	uint8_t p[message] = {0xa0 | c->other, 0x80 | kind};
	put16(p + 2, c->id), put16(p + 4, time >> 16), put16(p + 6, time & 0xffff);
	(void)c->send(c->context, p, sizeof(p));
}

void nr_call_init(struct nr_call *c)
{
	memset(&c->state, 0, sizeof(*c) - offsetof(struct nr_call, state));
	if (!c->bundle || c->bundle > NR_CALL_BUNDLE) c->bundle = NR_CALL_BUNDLE;
}

static void start(struct nr_call *c, uint8_t state, uint8_t other, unsigned id, uint32_t now)
{
	nr_call_init(c);
	c->state = state, c->other = other & 15, c->id = (uint16_t)id, c->told = c->heard = c->dialed = now;
}

int nr_call_dial(struct nr_call *c, const uint8_t other[4], uint32_t now)
{
	if (c->state != NR_CALL_IDLE) return -EBUSY;
	start(c, NR_CALL_DIALING, other[3], now ^ now >> 16, now);
	tell(c, DIAL, now);
	return 0;
}

int nr_call_answer(struct nr_call *c, uint32_t now)
{
	if (c->state != NR_CALL_RINGING) return -EPROTO;
	c->state = NR_CALL_TALKING, c->told = c->heard = now;
	tell(c, ACCEPT, now);
	return 0;
}

void nr_call_end(struct nr_call *c)
{
	if (c->state != NR_CALL_IDLE) tell(c, BYE, 0);	/* lost: the next PROBE asks for it */
	c->state = NR_CALL_IDLE;
}

static bool there(const struct nr_call *c, uint32_t frame) { return c->have[frame / 32 % (NR_CALL_AHEAD / 32)] >> frame % 32 & 1; }
static void mark(struct nr_call *c, uint32_t frame, bool on)
{
	uint32_t *const w = &c->have[frame / 32 % (NR_CALL_AHEAD / 32)];
	*w = on ? *w | 1UL << frame % 32 : *w & ~(1UL << frame % 32);
}

static void speech(struct nr_call *c, const uint8_t *p, size_t n)
{
	uint32_t frame = c->due + (uint32_t)(int16_t)(get16(p + 2) - c->due);	/* the 16 bits, the nearest */
	for (p += head, n -= head; n >= NR_CALL_FRAME; p += NR_CALL_FRAME, n -= NR_CALL_FRAME, frame++) {
		if (!c->playing) c->playing = true, c->due = frame - c->margin;	/* so many misses first: the hand fills */
		const uint32_t ahead = frame - c->due;
		if (ahead >= NR_CALL_AHEAD) {
			if (ahead >> 31) c->late++;
			else c->playing = false;		/* far off: begin anew with the next packet */
			continue;
		}
		if (!there(c, frame)) c->received++;
		memcpy(c->ahead[frame % NR_CALL_AHEAD], p, NR_CALL_FRAME);
		mark(c, frame, true);
	}
}

bool nr_call_in(struct nr_call *c, const uint8_t *p, size_t size, uint32_t now)
{
	if (size < 2 || p[0] >> 4 != 0xa) return false;
	const uint8_t from = p[0] & 15;
	const bool known = c->state != NR_CALL_IDLE && from == c->other;
	if (!(p[1] & 0x80)) {
		if (!known || size < head || c->state != NR_CALL_TALKING || p[1] != (c->id & 0x7f)) return true;
		c->heard = now;
		speech(c, p, size);
		return true;
	}
	if (size < message) return true;
	const unsigned id = get16(p + 2);
	const uint8_t kind = p[1] & 0x7f;
	if (kind == PROBE && c->state == NR_CALL_IDLE) c->other = from, c->id = (uint16_t)id, tell(c, BYE, 0);	/* it did not hear that we hung up */
	if (kind == DIAL && c->state == NR_CALL_IDLE) start(c, NR_CALL_RINGING, from, id, now), tell(c, RING, now);
	if (from != c->other || c->state == NR_CALL_IDLE || id != c->id) return true;
	c->heard = now;
	switch (kind) {
	case DIAL: tell(c, c->state == NR_CALL_TALKING ? ACCEPT : RING, now); break;	/* our answer was lost */
	case ACCEPT: if (c->state == NR_CALL_DIALING) c->state = NR_CALL_TALKING; break;
	case BYE: c->state = NR_CALL_IDLE; break;
	case PROBE: tell(c, ECHO, get32(p + 4)); break;
	case ECHO: c->rtt_ms = (uint16_t)(now - get32(p + 4)); break;
	default: break;
	}
	return true;
}

void nr_call_tick(struct nr_call *c, uint32_t now)
{
	if (c->state == NR_CALL_IDLE) return;
	if (c->state == NR_CALL_TALKING ? now - c->heard > silent_ms : now - c->dialed > give_up_ms) nr_call_end(c);
	else if (now - c->told >= (c->state == NR_CALL_DIALING ? again_ms : probe_ms)) {
		c->told = now;
		if (c->state != NR_CALL_RINGING) tell(c, c->state == NR_CALL_DIALING ? DIAL : PROBE, now);
	}
}

void nr_call_talk(struct nr_call *c, const uint8_t frame[NR_CALL_FRAME])
{
	if (c->state != NR_CALL_TALKING) return;
	memcpy(c->out + c->filled * NR_CALL_FRAME, frame, NR_CALL_FRAME);
	c->clock++;
	if (++c->filled < c->bundle) return;
	uint8_t p[head + sizeof(c->out)] = {0xa0 | c->other, c->id & 0x7f};
	put16(p + 2, (c->clock - c->filled) & 0xffff);
	memcpy(p + head, c->out, c->filled * NR_CALL_FRAME);
	if (c->send(c->context, p, head + (size_t)c->filled * NR_CALL_FRAME) == 0) c->sent += c->filled;
	c->filled = 0;
}

bool nr_call_listen(struct nr_call *c, uint8_t frame[NR_CALL_FRAME])
{
	if (!c->playing) return false;
	unsigned hand = 0;
	for (unsigned i = 0; i < NR_CALL_AHEAD; i++) hand += there(c, c->due + i);
	if (hand > c->margin + 2U * c->bundle) mark(c, c->due++, false), c->dropped++;	/* the delay has grown: one frame less */
	const bool here = there(c, c->due);
	if (here) memcpy(frame, c->ahead[c->due % NR_CALL_AHEAD], NR_CALL_FRAME);
	mark(c, c->due++, false);
	if (here) return c->empty = 0, true;
	c->missed++;
	if (++c->empty >= far_behind) c->playing = false, c->empty = 0, memset(c->have, 0, sizeof(c->have));	/* a long hole: begin anew */
	return false;
}
