/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* 5G's layer 2 of one connection, the same code for both ends: MAC blocks (TS 38.321), RLC acknowledged and unacknowledged (38.322),
 * PDCP (38.323) for SRB1, SRB2 and one data bearer. No heap, no clock of its own. */
#ifndef NR_LINK_H_
#define NR_LINK_H_
#include "nr_rrc.h"
#include "nr_sec.h"

/* Room: the largest packet with its headers; what waits for a missing piece; what waits for its turn or its acknowledgement. The whole
 * component and whoever includes this must agree: Kconfig, on a PC -D. */
#ifdef ESP_PLATFORM
#include "sdkconfig.h"
#define NR_SDU_BYTES CONFIG_NR_SDU_BYTES
#define NR_RX_BYTES CONFIG_NR_RX_BYTES
#define NR_TX_BYTES CONFIG_NR_TX_BYTES
#endif
#ifndef NR_SDU_BYTES
#define NR_SDU_BYTES 1536
#endif
#ifndef NR_RX_BYTES
#define NR_RX_BYTES 2560
#endif
#ifndef NR_TX_BYTES
#define NR_TX_BYTES 2560
#endif
enum { NR_RX_TWO = 480 + 2 * (NR_SDU_BYTES + 48) };	/* NR_RX_BYTES must be so much for two data bearers, or they can block each other */
enum { NR_SRB_ROOM = 480 };	/* of each store the data bearer leaves so much to the signalling, of what comes in half of it to SRB1 alone */

enum { NR_SRB1, NR_SRB2, NR_DRB, NR_DRB2, NR_BEARERS };	/* the second data bearer: the cell's, for a session "ims" */
struct nr_rb {
	struct nr_bearer_cfg cfg;	/* tx and rx: as this end sees them; lcid 0: not there */
	uint32_t tx_count, rx_count;	/* PDCP: the next counts */
	uint32_t tx_sn, rx_next, rx_high;	/* RLC: next to give; lowest missing, highest seen + 1 */
	uint32_t poll_at, gap_at, status_at;	/* when: poll again, tell of a hole; the last status */
	bool polled, status, tail;	/* waiting for an answer to a poll; owing a status; which also names a missing end */
	uint32_t part_sn;		/* the part of a message sent last: it goes again when a poll stays without an answer */
	uint16_t part_from, part_to;
	uint16_t skip;			/* the cell, a message too long for us: so much of rx_next came and is dropped */
	uint8_t gap;		/* 1: a hole, 2: a message without its end */
	uint8_t tries;
};
struct nr_link {
	bool net;			/* the cell's end */
	bool secure, cipher_tx, cipher_rx;	/* integrity is on; ciphered each way */
	bool failed;			/* the other end does not answer polls any more */
	uint8_t nea;
	uint8_t k_rrc_int[16], k_rrc_enc[16], k_up_int[16], k_up_enc[16];
	struct nr_rb rb[NR_BEARERS];
	/* Called with every PDCP message, checked and deciphered, in order; it may change bytes and call nr_link_room(). */
	int (*deliver)(void *context, unsigned rb, uint8_t *sdu, size_t size);
	void *context;
	/* RLC: bytes from..to of message sn are to go again, as the other end's last status says. */
	struct { uint32_t sn; uint16_t from, to; uint8_t rb; } again[12];
	uint8_t repeats;
	uint16_t tx_used, rx_used;
	uint8_t tx[NR_TX_BYTES] __attribute__((aligned(4)));	/* pieces: a head, then bytes */
	uint8_t rx[NR_RX_BYTES] __attribute__((aligned(4)));
	uint8_t work[NR_SDU_BYTES];
};

/* deliver and context stay, all else is as new. */
void nr_link_reset(struct nr_link *l, bool net);
/* cfg as the phone sees it. A bearer that is there already keeps its counts. */
void nr_link_bearer(struct nr_link *l, unsigned rb, const struct nr_bearer_cfg *cfg);
/* The keys of K_gNB; nothing is switched on. */
void nr_link_keys(struct nr_link *l, const uint8_t kamf[32], uint32_t ul_nas_count, uint8_t nea);

/* Send: write up to *size bytes where room() says (NULL: none), then commit how many. commit returns 0 or -errno and passes a negative
 * size on. */
uint8_t *nr_link_room(struct nr_link *l, unsigned rb, size_t *size);
int nr_link_commit(struct nr_link *l, unsigned rb, int size);
/* The NAS message of n bytes at nas + NR_NAS_HEADER, protected (type 0: plain), in an information transfer. */
int nr_link_nas(struct nr_link *l, struct nr_nas_sec *sec, unsigned rb, uint8_t type, unsigned transaction, uint8_t *nas, size_t n);
/* Inside deliver(), before security is on: the integrity of the message at hand with the keys that are there now. 0 or -EACCES. */
int nr_link_check(const struct nr_link *l, unsigned rb, uint8_t *sdu, size_t size);

/* A whole block of size bytes: status, repeats, new data, a buffer report (phone), padding. Returns the bytes used, 0: nothing but
 * padding (the cell may drop the block). */
int nr_link_tx(struct nr_link *l, uint8_t *mac, size_t size, uint32_t now);
bool nr_link_busy(const struct nr_link *l, unsigned rb);	/* a message is not acknowledged yet */
size_t nr_link_waiting(const struct nr_link *l);
void nr_link_tick(struct nr_link *l, uint32_t now);

/* One received block. *in: its control elements. Returns 0 or the last error of what it carried. */
struct nr_mac_in {
	int ta, crnti, report;		/* -1: none; report: bytes the phone still has */
	bool data;			/* something for a bearer */
	const uint8_t *identity, *ccch;	/* contention resolution (6 bytes); the common channel's message */
	size_t ccch_size;
};
int nr_link_rx(struct nr_link *l, const uint8_t *mac, size_t size, uint32_t now, struct nr_mac_in *in);
/* Only the control elements and the common channel (Msg3, Msg4). */
int nr_mac_read(bool downlink, const uint8_t *mac, size_t size, struct nr_mac_in *in);
#endif
