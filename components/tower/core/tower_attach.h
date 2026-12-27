/* SPDX-License-Identifier: AGPL-3.0-or-later */
#ifndef TOWER_ATTACH_H_
#define TOWER_ATTACH_H_

/* The network side of one UE around its authentication: who may attach; after it NAS and RRC security mode, ESM
 * Information Request (when the UE asks for it), RRCConnectionReconfiguration with the Attach Accept (SRB2, one
 * AM DRB, one IPv4 address), then ping and DNS answers from the tower's own address and a refusal at once for any
 * other traffic (nothing is forwarded), detach, tracking area update and the connection's release.
 * MAC PDUs in, MAC PDUs out; one DL SDU at a time, cut into AMD PDUs that fit the block. Integrity is always
 * EIA2 after the security mode step. Caller-owned state, no heap, no log, no radio, no clock. */

#include "tower_core.h"
#include "s3_lte_dl.h"
#include "s3_lte_sec.h"
#ifdef TOWER_HOST
#include "tower_host.h"
#endif

/* What the tower gives out; must outlive the link. */
struct tower_net {
	uint8_t plmn[3];	/* As in SIB1 (tower_plmn): the TAI's, the GUTI's and K_ASME's serving network */
	uint8_t ue_ip[4];	/* The first card's; card k of subs has the last octet + k, always the same */
	uint8_t ip[4];		/* The tower: DNS server and ping target */
	uint8_t tac[2];		/* As in SIB1 */
	uint8_t mme[3];		/* GUTI: MME group id, MME code */
	uint8_t tmsi[4];	/* ... and so for the GUTI, which names the card when it comes back */
	uint8_t t3412;		/* GPRS timer octet (TS 24.008 10.5.7.3); 0xe0: no periodic update */
	bool cipher;		/* EEA2 when the UE has it, else EEA0 */
	const char *apn;	/* For a UE that names none; length-prefixed labels, "\3lab" (at most 32 bytes) */
	const char *host;	/* The one name DNS resolves, to ip: "\5tower\3lab" */
};

enum tower_attach_state {
	TOWER_ATTACH_IDLE = 0,
	TOWER_ATTACH_NAS_SMC,	/* Waits for the NAS Security Mode Complete */
	TOWER_ATTACH_RRC_SMC,	/* ... the RRC SecurityModeComplete */
	TOWER_ATTACH_ESM_INFO,	/* ... the ESM Information Response */
	TOWER_ATTACH_RECONF,	/* ... ReconfigurationComplete and Attach Complete, in any order */
	TOWER_ATTACH_ACTIVE,	/* Attached: the DRB answers */
	TOWER_ATTACH_CLOSING,	/* Rejected (cause), detached or idle: the last answer, then the release */
	TOWER_ATTACH_RELEASED,	/* RRCConnectionRelease built; over when tower_attach_retry() is false */
};

enum {
	TOWER_DRB_LCID = 3, TOWER_EBI = 5,
#ifdef TOWER_HOST	/* Internet through the PC (tower_host.h): whole packets of its MTU, which the phone is told */
	TOWER_SDU_BYTES = TOWER_HOST_MTU + 2,
	TOWER_QUEUE_BYTES = TOWER_HOST_MTU + 2 + 448,
#else
	TOWER_SDU_BYTES = 256,	/* PDCP PDU, each way (ping -s up to 226) */
	TOWER_QUEUE_BYTES = 448,	/* IP packets that wait for the downlink: five pings, which come together at a burst's end */
#endif
	TOWER_TX_PDUS = 16,	/* AMD PDUs of one SDU */
	TOWER_UL_BYTES = 173,	/* The largest uplink block granted (TBS 1384) */
	TOWER_REFUSAL_BYTES = 160,	/* ... and no refusal joins when more than this would wait: three RSTs */
};

/* The receivers' buffers. sdu: only what comes in pieces; the most is a SetupComplete with the largest Attach Request
 * taken (255 octets, tower_conn.h): PDCP 5, RRC 86 bits before the NAS message; an IP packet is refused by its head
 * from 255 on. hold: one full PDU ahead of a lost one (2 octets of length, no MAC subheader); a second one is NACKed. */
_Static_assert(S3_LTE_RLC_SDU_BYTES >= 5 + (86 + 8 * 255 + 7) / 8 && S3_LTE_RLC_SDU_BYTES >= TOWER_SDU_BYTES, "sdu[]");
_Static_assert(S3_LTE_RLC_HOLD_BYTES >= 2 + TOWER_UL_BYTES - 1, "hold[]");

struct tower_bearer {
	struct s3_lte_rlc_am_rx rx;
	uint16_t tx_sn;			/* Next DL AMD SN */
	uint32_t dl_count, ul_count;	/* Next PDCP COUNTs */
};

struct tower_link {
	const struct tower_net *net;
	uint8_t who;			/* The card in subs; the caller sets it between init and begin, 0 if there is one */
	uint8_t state;			/* enum tower_attach_state */
	uint8_t cause;			/* EMM cause of the UE's Security Mode Reject or of our reject */
	uint8_t txn, done, eea;
	uint8_t pti, pdn_type;		/* From the PDN Connectivity Request */
	bool combined, esm_info, nas_on;
	uint8_t apn[33];		/* Length, labels: the UE's or net's */
	uint8_t kasme[32], k_int[16], k_enc[16];	/* K_ASME goes once K_eNB is used */
	uint32_t nas_dl, nas_ul;	/* Next NAS COUNTs */
	uint8_t next[24], next_size;	/* Plain NAS answers that wait for tx, each behind its size: one of every kind fits */
	struct s3_lte_as_sec as;
	struct tower_bearer rb[TOWER_DRB_LCID];	/* By LCID - 1: SRB1, SRB2, DRB */
	struct {
		uint8_t lcid, pdus;		/* AMD PDUs built so far */
		uint16_t resend;		/* Bit k: PDU k goes again */
		uint16_t first, size;		/* SN of PDU 0; SDU bytes, 0: idle */
		uint16_t end[TOWER_TX_PDUS];	/* SDU offset where PDU k ends */
		uint8_t sdu[TOWER_SDU_BYTES];
	} tx;
	uint16_t waiting;		/* Bytes of queue in use: packets behind their length; the work area follows */
	uint8_t queue[TOWER_QUEUE_BYTES + TOWER_SDU_BYTES];
};

/* FROZEN interface. One RRC connection, k = Authentication Requests sent on it so far:
 *   SetupComplete:          init(1, 0, 1, 0); who = initial(failed 0)
 *   who >= 0:               authenticate subs[who] with ksi (tower_core.h, tower_dl.h)
 *     Failure, cause 20:    init(1 + k, k, 1 + k, k); who = initial(failed + 1)
 *     Failure, cause 21:    tower_emm_auth_failure(), the same subs[who] again
 *     Response, RES right:  init(1 + k, k, 1 + k, k); link->who = who; begin()
 *   then until RELEASED and retry() is false: ul() for each UL block, dl() for each DL chance, retry() on a timer.
 * The UE bars the cell after three failures in a row of any cause, or when no new request follows a failure within
 * 15 s (TS 24.301 5.4.2.7): after two failures only the retry of a synch failure may still go out. */

/* Start: *t is wiped. SRB1's next RLC SN and PDCP COUNT each way (above: one PDU per message). */
void tower_attach_init(struct tower_link *t, const struct tower_net *net, uint16_t ul_sn, uint16_t dl_sn,
		       uint32_t ul_count, uint32_t dl_count);

/* The NAS message of the RRCConnectionSetupComplete; failed: challenges the UE answered with a MAC failure so far.
 * Returns the index in subs[count] to authenticate, with *ksi: the IMSI's; for a GUTI the card it names
 * (another network's: the first), after a failure the next one, at most two. Else -ECONNREFUSED, state CLOSING, and tower_attach_dl() has the answer: Attach Reject 11 to another IMSI, 9
 * when no subscriber is left, a reject 9 to TAU and Service Request, its accept to a detach. */
int tower_attach_initial(struct tower_link *t, const struct tower_sub *subs, unsigned count, unsigned failed,
			 const uint8_t *nas, size_t size, uint8_t *ksi);

/* After a verified Authentication Response: queue the NAS Security Mode Command. req: the Attach Request NAS
 * (capabilities, PTI). Returns 0, -EBADMSG or -ENOTSUP (no EIA2: reject the UE). */
int tower_attach_begin(struct tower_link *t, const uint8_t *req, size_t size, const struct tower_av *av);

/* Attach Reject, then the release. */
void tower_attach_reject(struct tower_link *t, uint8_t cause);

/* Inactivity, or the tower gives up: release the connection. */
void tower_attach_release(struct tower_link *t);

/* One decoded UL-SCH MAC PDU: runs the sequence and queues the next message. Returns 0 or the last SDU's
 * error, which changes no state: -EACCES (MAC, replay), -EPROTO (not expected now), -EBADMSG, -EMSGSIZE. */
int tower_attach_ul(struct tower_link *t, const uint8_t *mac, size_t size);

/* The next DL MAC PDU, exactly size bytes (the TBS, 16 or more): a due STATUS, else a NACKed or the next AMD PDU
 * (never both: the S3 phone reads one SRB1 SDU per block). Returns size, 0 with nothing to send, or -ENOSPC.
 * Every call makes a new transport block. */
int tower_attach_dl(struct tower_link *t, uint8_t *mac, size_t size);

/* t-PollRetransmit ran out: send the last AMD PDU again with a poll. False: nothing waits for an ACK. */
bool tower_attach_retry(struct tower_link *t);

/* An IPv4 packet of card who's phone becomes its answer in place (ping, DNS, a refusal). Returns its size, 0 for none. The 5G cell uses it too. */
size_t tower_answer_ip(const struct tower_net *net, unsigned who, uint8_t *ip, size_t size, size_t capacity);

#endif
