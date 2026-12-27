/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* 5G's key chain (TS 33.501 annex A) over lte_sec: the ciphers are LTE's (128-NEA2 = 128-EEA2, 128-NIA2 = 128-EIA2, annex D). */
#ifndef NR_SEC_H_
#define NR_SEC_H_
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "s3_lte_sec.h"

enum { NR_SN_NAME = 33 };	/* "5G:mnc001.mcc001.3gppnetwork.org" and its end */
void nr_sn_name(int mcc, int mnc, char out[NR_SN_NAME]);

/* From the card's CK, IK, RES (8) and AUTN's SQN xor AK: RES* and the keys down to K_AMF. The caller wipes *k. */
struct nr_chain { uint8_t res_star[16], kamf[32]; };
void nr_chain(const uint8_t ck[16], const uint8_t ik[16], const uint8_t rand[16], const uint8_t res[8], const uint8_t sqn_ak[6],
	      const char *sn_name, const char *imsi, const uint8_t abba[2], struct nr_chain *k);

enum { NR_KEY_NAS_ENC = 1, NR_KEY_NAS_INT, NR_KEY_RRC_ENC, NR_KEY_RRC_INT, NR_KEY_UP_ENC, NR_KEY_UP_INT };	/* A.8 */
void nr_alg_key(const uint8_t key[32], uint8_t type, uint8_t algorithm, uint8_t out[16]);
void nr_kgnb(const uint8_t kamf[32], uint32_t ul_nas_count, uint8_t out[32]);

/* One PDCP PDU in place: head bytes stay clear, body follows, then 4 bytes of MAC over head and body, ciphered with
 * the body. k_enc NULL: not ciphered. seal: 0 or -EIO; open: also -EACCES, a wrong MAC. */
int nr_seal(const uint8_t *k_int, const uint8_t *k_enc, uint32_t count, uint8_t bearer, uint8_t direction, uint8_t *pdu, size_t head, size_t body);
int nr_open(const uint8_t *k_int, const uint8_t *k_enc, uint32_t count, uint8_t bearer, uint8_t direction, uint8_t *pdu, size_t head, size_t body);

/* The NAS security context (TS 24.501 4.4): header 7e, type, MAC (4), sequence number; the message starts at msg + 7. */
enum { NR_NAS_HEADER = 7 };
struct nr_nas_sec {
	uint8_t kamf[32], k_int[16], k_enc[16];
	uint32_t tx, rx;	/* the next counts */
	uint8_t ksi, nea;
	bool on;
};
/* K_AMF is set: the NAS keys, counts from 0. */
void nr_nas_sec_start(struct nr_nas_sec *s, uint8_t nea);
/* type: 1 integrity, 2 and ciphered, 3, 4 the same with a new context. Returns the whole size or -errno. */
int nr_nas_seal(struct nr_nas_sec *s, bool downlink, uint8_t type, uint8_t *msg, size_t size);
/* size: the whole message. Returns the plain message's size, -EACCES (MAC, replay) or -EBADMSG; the count moves only on success. */
int nr_nas_open(struct nr_nas_sec *s, bool downlink, uint8_t *msg, size_t size);
#endif
