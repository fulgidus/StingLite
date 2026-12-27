/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The 5G cell above the radio, for one phone each struct nr_core: RRC and a whole core network in small (registration with 5G-AKA, one IPv4 session, ping and
 * DNS answers, text messages). Unknown cards are refused, integrity is always on, nothing is forwarded. What the cell gives out is LTE's
 * struct tower_net (tower_attach.h). No heap, no radio, no clock, no log. now: free running milliseconds. */
#ifndef NR_CORE_H_
#define NR_CORE_H_
#include "nr_link.h"
#include "nr_nas.h"
#include "tower_attach.h"

/* A card and what the core remembers of its phone between connections. */
struct nr_sub {
	struct tower_sub card;
	struct nr_nas_sec nas;
	bool registered, texts;		/* texts: the phone asked for text messages over NAS */
	uint8_t session, calls;		/* its data session's number, that of a session "ims"; 0: none */
	uint8_t text_ref;
	struct nr_core *at;		/* the last connection its phone proved itself on */
	bool wanted;			/* somebody has a packet for it: page it */
	uint8_t pages;			/* how often in a row */
};

/* The text message that waits for a card's phone, as it will go out. */
struct nr_box {
	char number[21];		/* the card's phone number, set by the owner */
	uint8_t size, cp[190];
};

enum nr_core_state {
	NR_CORE_FREE,
	NR_CORE_MSG4,		/* Msg3 is here: send Msg4 */
	NR_CORE_SETUP,		/* waits for the RRCSetupComplete */
	NR_CORE_IDENTITY, NR_CORE_AUTH, NR_CORE_NAS_SECURITY, NR_CORE_RRC_SECURITY,
	NR_CORE_ACCEPT,		/* registered or served: the last answers */
	NR_CORE_ACTIVE,
	NR_CORE_CLOSING,	/* the release goes out behind the last answer */
	NR_CORE_OVER,		/* free the C-RNTI */
};
enum { NR_CORE_SIGN_IN_MS = 10000, NR_CORE_IDLE_MS = 30000, NR_CORE_PAGES = 10 };	/* longest sign-in; silence before the release; pages without an answer */

struct nr_core {
	/* Set by the owner. */
	uint16_t crnti;			/* the RAR's TC-RNTI, before its Msg3 comes */
	uint8_t group, shift;		/* the phone's own radio settings, nr_rrc_setup() */
	void (*text_in)(void *context, unsigned who, const char *to, const char *text);	/* a phone's text for the cell itself */
	void *context;
	struct nr_box *boxes;		/* one a card: texts go between our own cards, nowhere else. NULL, as it comes: they do not */
	const char *console;		/* the cell's own number; NULL: none */
	/* A phone's session "ims" is accepted with this address for its call server, and the network says that it carries voice; its packets go to
	 * the PC (TOWER_HOST) and nowhere else. NULL, as it comes, or NR_RX_BYTES under NR_RX_TWO: such a session is refused. */
	const uint8_t *call_server;
	bool relay;			/* packets go between our own phones, for the test call: not repeated if the radio loses them. false, as it comes: they do not */
	/* To read. */
	uint8_t state, cause;		/* cause: why a phone was refused (5GMM) */
	uint8_t who;			/* subs[who], from NR_CORE_AUTH on */
	uint8_t failures;		/* wrong or out of order authentication answers of this connection */
	uint8_t strangers;		/* refused because the card is none of ours, since nr_core_init() */
	uint8_t ims;			/* the phone asked for a session "ims", of type 1: IPv4, 2: IPv6, 3: both; 0: it did not */
	/* Inside. */
	struct nr_link link;
	const struct tower_net *net;
	struct nr_sub *subs;
	uint8_t count;
	uint8_t request[6];
	uint8_t rand[16], res_star[16], kamf[32], fresh[16];
	uint8_t transaction, ksi, caps_size, caps[8];	/* the phone's algorithms */
	bool service;			/* this is a service request */
	bool set_up, srb2;		/* SRB2 and the data bearer are there; NAS goes on SRB2 */
	bool more;			/* the phone said it has more to send */
	uint8_t empty;			/* its blocks in a row without anything: after a few it has to ask */
	bool let_go, off;		/* the RRCRelease is built; or none is needed: the phone has switched off */
	bool texting;			/* its box's text is out; again only in the next connection */
	uint32_t kgnb_count, heard, since;
};

/* A lab cell's settings: 10.45.0.1 is the cell, 10.45.0.2 the first card's phone; tracking area 1, name "lab"; ciphering on. Test network
 * codes only (MCC 001, 999), else -EACCES. */
int nr_net_init(struct tower_net *net, int mcc, int mnc);
void nr_core_init(struct nr_core *c, const struct tower_net *net, struct nr_sub *subs, unsigned count);
enum { NR_MSG3_REQUEST = 1, NR_MSG3_CRNTI };
/* The decoded Msg3, for n connections (each after nr_core_init() with the same net, subs and count; all belong to one task). NR_MSG3_REQUEST: a new
 * connection, *which, on tc_rnti: send Msg4; NR_MSG3_CRNTI: the connected phone of *which wants a grant; 0: not for us, or no place. */
int nr_core_access(struct nr_core *cores, unsigned n, const uint8_t *mac, size_t size, uint16_t tc_rnti, uint32_t now, struct nr_core **which);
/* The Msg4 block of size bytes; mac NULL: how many it takes at least. Call once, repeats are the same block. */
int nr_core_msg4(struct nr_core *c, uint8_t *mac, size_t size);
/* A block of the phone. fresh: 16 new random bytes each time. 0 or the last error; no error changes the state. */
int nr_core_ul(struct nr_core *c, const uint8_t *mac, size_t size, uint32_t now, const uint8_t fresh[16]);
/* The next block of size bytes (16 or more), or 0: nothing to send. */
int nr_core_dl(struct nr_core *c, uint8_t *mac, size_t size, uint32_t now);
size_t nr_core_waiting(const struct nr_core *c);
bool nr_core_grant(const struct nr_core *c);	/* the phone has, or owes, something */
void nr_core_tick(struct nr_core *c, uint32_t now);
static inline bool nr_core_live(const struct nr_core *c) { return c->state != NR_CORE_FREE && c->state != NR_CORE_OVER; }
/* A text from the cell's console to a card's number, wherever its phone is: it waits in the card's box (size 0 again: the phone has it).
 * 0; -ENOENT: no such number, or no boxes; -EBUSY: one waits there already; -EINVAL: too long. Any connection will do. */
int nr_core_text(struct nr_core *c, const char *to, const char *from, const char *text);
/* The paging message for this radio frame, if one is due: 8 bytes, else 0. To be asked once for every odd frame, a little ahead; the
 * message goes out in the frame's slot 0 on the P-RNTI. Right for SIB1's paging of 128 frames, one occasion a frame, search space 1, and one SSB in even frames. */
int nr_core_page(struct nr_core *c, uint32_t frame, uint8_t out[8]);
void nr_core_release(struct nr_core *c);
#endif
