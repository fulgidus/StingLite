/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The 5G phone above the radio: from Msg3 to IP packets and text messages. Decoded blocks in, full blocks out; no heap, no radio, no clock,
 * no log. now: free running milliseconds. All calls from one task. */
#ifndef NR_UE_H_
#define NR_UE_H_
#include "nr_link.h"
#include "nr_nas.h"
#include "s3_lte_nas.h"		/* the soft SIM */

enum nr_ue_state {
	NR_UE_IDLE,		/* no connection */
	NR_UE_SETUP,		/* Msg3 is out */
	NR_UE_SIGN_IN,		/* connected: registration or service request on its way */
	NR_UE_SECURE,		/* the network has proven itself, NAS security is on */
	NR_UE_REGISTERED,	/* registered; the data session is asked for */
	NR_UE_ONLINE,		/* address and data bearer are there */
	NR_UE_REFUSED,		/* the network said no (cause). One that cannot prove itself: cause 20 (wrong key), 26 (no 5G challenge), 23,
				 * 24 (its security command), the state stays NR_UE_SIGN_IN */
};

struct nr_ue {
	/* Set by the owner, kept by nr_ue_init(). Callbacks may be NULL. */
	void (*ip_in)(void *context, const uint8_t *ip, size_t size);
	void (*text_in)(void *context, const char *from, const char *text);
	bool (*can)(void *context, const struct nr_ded *ded);	/* whether the radio can do these settings; asked before the network is told yes */
	void *context;
	const char *dnn;		/* the data network's name in length-prefixed labels ("\3lab"), NULL: the network's own choice */
	uint8_t home_digits;		/* how many digits of the card's number are its network's code: 2 or 3; 0: 2, but at home as many as the cell says */
	uint8_t network;		/* which of SIB1's networks nr_ue_cell() names: 0 the first one */
	bool no_texts;			/* ask for no text messages; one that comes all the same is not acknowledged, so the network keeps it */
	/* To read. */
	uint8_t state, cause;		/* enum nr_ue_state; the network's cause (5GMM, or 5GSM with session_cause) */
	uint8_t session_cause;
	uint8_t resyncs;		/* challenges of this connection answered with AUTS: the card's count did not fit */
	uint8_t text_state;		/* the last text sent: enum nr_text_kind: _MESSAGE on its way, _REPORT delivered, _FAILED */
	uint8_t ip[4], dns[4];
	uint16_t mtu;
	bool registered;		/* keys and number are good: the next connection is a service request */
	bool released;			/* the network ended the last connection */
	bool unable;			/* we ended it: the network's settings are more than this phone can do */
	uint8_t release;		/* ... and how: struct nr_rrc's */
	uint8_t refusal[16];		/* the shape of its refusal, never what it holds: its length, second byte (0: not signed), then tag and length of each element behind the cause */
	int32_t wait_s[2];		/* T3346 and T3502 of the refusal, seconds; -1: not said, -2: switched off */
	uint8_t heard[12], heard_n;	/* this connection's NAS messages by their numbers, in order; one that was not taken: 0x80 more, then the byte behind it (a cause, the identity asked for) */
	struct nr_ded ded;		/* the radio settings of this connection (nr_rrc.h); there false: only SIB1's common ones */
	uint8_t ded_changes;		/* counts up with every message that brings some */
	struct nr_link link;
	/* Inside. */
	const struct s3_softsim_profile *sim;
	struct s3_softsim_sequence *sequence;
	struct nr_nas_sec nas;		/* the keys in use; on: proven by a Security Mode Command after a challenge of this card */
	uint8_t proven[32], proven_ksi;	/* K_AMF of the challenge this card has answered in this connection, not in use yet; counts if has_proven */
	bool has_proven;
	char sn_name[NR_SN_NAME];
	uint8_t mnc_digits;
	uint32_t kgnb_count;		/* the uplink NAS count K_gNB comes from */
	uint8_t request[6];		/* Msg3's message: Msg4 names it */
	uint8_t guti[11], slice[9];	/* slice: length and value of the first allowed one */
	uint8_t text_ref;
	bool sms, session;
	bool paged;			/* this connection answers a page */
	bool leaving;			/* signed off: over when the cell has the message */
};

void nr_ue_init(struct nr_ue *u, const struct s3_softsim_profile *sim, struct s3_softsim_sequence *sequence);
void nr_ue_cell(struct nr_ue *u, int mcc, int mnc, int mnc_digits);	/* the network to sign in to, one of SIB1's; before the first Msg3 */
/* Msg3 of size bytes (7 or more). Returns size or -errno. A repeat is the same block. */
int nr_ue_msg3(struct nr_ue *u, const uint8_t random[5], uint8_t *mac, size_t size);
/* Msg3 of a phone that is connected already (it asks for a grant). */
int nr_ue_crnti(uint8_t *mac, size_t size, uint16_t crnti);
/* A block for the TC-RNTI. 1: ours, connected; 0: another phone's; -ECONNREFUSED: RRCReject; other: bad. */
int nr_ue_msg4(struct nr_ue *u, const uint8_t *mac, size_t size, uint32_t now);
/* A block for the C-RNTI. 0, or the last error; no error changes the state. */
int nr_ue_dl(struct nr_ue *u, const uint8_t *mac, size_t size, uint32_t now);
/* Fill a grant of size bytes. Returns the bytes used, 0: only padding (send it all the same). */
int nr_ue_ul(struct nr_ue *u, uint8_t *mac, size_t size, uint32_t now);
static inline size_t nr_ue_waiting(const struct nr_ue *u) { return nr_link_waiting(&u->link); }
void nr_ue_tick(struct nr_ue *u, uint32_t now);
/* 0, -EAGAIN (full), -EMSGSIZE, -ENOTCONN (no connection: a service request, nr_ue_msg3(), brings the bearer back) */
int nr_ue_send_ip(struct nr_ue *u, const uint8_t *ip, size_t size);
int nr_ue_send_text(struct nr_ue *u, const char *number, const char *text);
int nr_ue_leave(struct nr_ue *u);	/* deregistration, switched off: no answer follows */
/* A message of the paging channel: whether it calls this phone; then nr_ue_msg3(). Where to listen (38.304 7.1): UE_ID is nr_ue_id(). */
bool nr_ue_paged(struct nr_ue *u, const uint8_t *msg, size_t n);
unsigned nr_ue_id(const struct nr_ue *u);
void nr_ue_lost(struct nr_ue *u);	/* the radio link is gone; registration and address stay */
#endif
