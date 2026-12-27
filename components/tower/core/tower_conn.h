/* SPDX-License-Identifier: AGPL-3.0-or-later */
#ifndef TOWER_CONN_H_
#define TOWER_CONN_H_

/* One UE's RRC connection from its RRCConnectionSetupComplete on, by the frozen sequence of tower_attach.h: which
 * subscriber, the authentication (tower_core.h, tower_dl.h), then tower_attach up to the release. It says which SRB
 * block goes out when the downlink is free and whether the UE needs another uplink grant. No radio, no log, no clock
 * but the caller's frame count: the tower's detect task (enb_m4.c) and the host chain test run this same code. */

#include "tower_attach.h"

enum {
	TOWER_CONN_TBS = 51,	/* A DL block until the attach is complete (TBS 408), */
	TOWER_CONN_BIG = 153,	/* ... and after it (TBS 1224) */
	TOWER_CONN_COPIES = 3,	/* Frames a DL block is on air (blind repeats, combined by the UE): tower_conn_copies */
	TOWER_CONN_GRANT_LEAD = 1,	/* Frames from the UE's SR, or its block with more to send, to its grant */
	TOWER_CONN_POLL = 20,	/* Frames without the UE's answer before the last PDU goes again (t-PollRetransmit) */
	TOWER_CONN_POLL_DATA = 12,	/* ... once attached: a phone's STATUS is here within 9 to 11 */
	TOWER_CONN_POLLS = 4,	/* ... so often, then the connection is given up (before ATTACH: auth, setup) */
	TOWER_CONN_HOLD = 1000,	/* Attached: frames of silence tolerated before give-up, so a UE in a fade has time
				 * to come back by random access (its C-RNTI Msg3) and keep the attach */
	TOWER_CONN_SPREAD = 5,	/* ... and in that hold, after so many resends, one goes only every so many polls */
	TOWER_CONN_STUCK = 500,	/* Attached, the UE is heard, but it does not acknowledge the oldest packet: the release;
				 * it comes back by itself */
	TOWER_CONN_IDLE = 30000,	/* Frames without uplink data before the release: a new attach costs more */
	TOWER_CONN_QUIET = 10,	/* Frames without an uplink block from which some subframes 1 listen for preambles */
	TOWER_CONN_PROBE = 1000,	/* Frames without an uplink block before a poll asks whether the UE is there */
};

enum tower_conn_event {
	TOWER_CONN_NONE,
	TOWER_CONN_CHALLENGE,	/* A subscriber fits: its Authentication Request follows */
	TOWER_CONN_REFUSED,	/* None does (any more): the reject, then the release */
	TOWER_CONN_RES_OK,	/* RES right: the attach begins */
	TOWER_CONN_RES_BAD,	/* RES wrong: only the release */
	TOWER_CONN_RESYNC,	/* Synch failure: the same subscriber once more */
	TOWER_CONN_ATTACHED,
	TOWER_CONN_BADMSG,	/* Neither Authentication Response nor Failure: release, and the caller logs why */
};

struct tower_conn {
	struct tower_link *link;	/* Caller-owned, as subs[count] and net */
	const struct tower_net *net;
	struct tower_sub *subs;
	uint8_t count;
	uint8_t phase;			/* 0: waits for the SetupComplete */
	uint8_t k, failed, who;		/* Authentication Requests so far, MAC failures, subs[who] */
	uint8_t polls, probes;		/* In a row: resends, probes without an answer */
	bool request, more;		/* Owed: a new Authentication Request; the UE: more to send */
	uint8_t req_size, req[255];	/* The Attach Request: a phone's is 90 to 170 bytes */
	struct tower_av av;
	uint8_t bad_hdr, bad_m0, bad_m1, bad_len;	/* The refused NAS (outer header, inner 2 bytes, size): for the log */
	uint8_t last_cause;	/* This connection's last Authentication Failure, 0 none: for the log */
	int16_t ul_rc;		/* tower_attach_ul's result for the last uplink block of an attached link */
	uint32_t dl_frame, ul_frame, heard;	/* The last block down, up with data of its own, up with any */
	uint32_t moved;		/* The oldest packet that waits for its ACK became that in this frame: */
	uint16_t oldest;	/* ... its first SN, 0xffff: none */
};

/* A new RRC connection (its Msg4 goes out): the last one is forgotten. link, net, subs and count stay. */
void tower_conn_start(struct tower_conn *c);

/* True from the first piece of the SetupComplete until the release is through or the UE is given up: the UE sends
 * SRs, not preambles. */
bool tower_conn_live(const struct tower_conn *c);

/* Is subframe 1 of this frame for preambles, not for the SR? Without a connection always. With one, two frames in five
 * once the UE is quiet: a UE that lost the link or got no answer to its SRs comes back by random access only (TS 36.321
 * 5.4.4), up to 10 preambles 1 to 4 frames apart, and any such spacing meets this pattern within five. */
static inline bool tower_conn_preamble(const struct tower_conn *c, uint32_t frame)
{
	return !tower_conn_live(c) || ((int32_t)(frame - c->heard) >= TOWER_CONN_QUIET && frame % 5U < 2U);
}

/* A decoded Msg3 (7 bytes): TOWER_MSG3_REQUEST for an RRCConnectionRequest (00, then the message: UL-CCCH c1's second
 * choice, TS 36.331 6.2.1), which starts a connection; TOWER_MSG3_CRNTI for the C-RNTI element with rnti, a connected
 * UE's access; 0 for anything else, such as a re-establishment request or another C-RNTI. */
enum { TOWER_MSG3_REQUEST = 1, TOWER_MSG3_CRNTI };
int tower_conn_msg3(const uint8_t *mac, size_t size, uint16_t rnti);

/* After TOWER_CONN_REFUSED: what the UE sent and why it goes, for the log. No identity. */
const char *tower_conn_refusal(const struct tower_conn *c);

/* One decoded UL-SCH MAC PDU. rand16: fresh entropy for a challenge. Afterwards c->more says whether to grant again. */
enum tower_conn_event tower_conn_ul(struct tower_conn *c, uint32_t frame, const uint8_t *mac, size_t size,
				    const uint8_t rand16[16]);

/* The downlink is free: the next block into mac[TOWER_CONN_BIG], or 0. Every block is a new transport block (the
 * caller toggles its NDI); a STATUS and data never share one. */
int tower_conn_dl(struct tower_conn *c, uint32_t frame, uint8_t *mac);

/* Frames this DL block is on air: one for the data bearer, where the RLC repairs a lost block (the UE's STATUS, or
 * the poll again after TOWER_CONN_POLL_DATA frames) and three copies of each would triple a ping's way down. */
/* The block asks for the phone's STATUS: a data PDU with the poll bit, behind the length of one or two bytes. */
static inline bool tower_conn_polls(const uint8_t *mac) { return (mac[mac[1] & 0x80U ? 4 : 3] & 0xa0U) == 0xa0U; }
static inline unsigned tower_conn_copies(const uint8_t *mac) { return (mac[0] & 0x1fU) == TOWER_DRB_LCID ? 1U : TOWER_CONN_COPIES; }

/* The frame for an uplink grant wanted at frame at, the last one having been in frame last: on another UL HARQ process
 * (2 * frame + 6 mod 8) than the last grant's, whose block may still be on its way through the decoder. */
static inline uint32_t tower_conn_grant_frame(uint32_t at, uint32_t last) { return at + ((at & 3U) == (last & 3U)); }

#endif
