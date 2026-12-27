/* SPDX-License-Identifier: AGPL-3.0-or-later */
#ifndef S3_LTE_SEC_H_
#define S3_LTE_SEC_H_

/* EPS security (TS 33.401): the KDF (TS 33.220 annex B), 128-EIA2, 128-EEA2 and the NAS security context
 * (TS 24.301 4.4), over the chip's AES and SHA. No logging, no key copies: temporaries are wiped. */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* HMAC-SHA-256 (RFC 2104) of msg under key. */
void s3_lte_hmac_sha256(const uint8_t *key, size_t key_size, const uint8_t *msg, size_t size,
			uint8_t out[32]);

/* TS 33.220 B.2.0 KDF: HMAC-SHA-256(key, FC || P0 || L0 || P1 || L1); p1 may be NULL. Parameters <= 16 bytes. */
void s3_lte_kdf(const uint8_t *key, size_t key_size, uint8_t fc, const uint8_t *p0, size_t l0,
		const uint8_t *p1, size_t l1, uint8_t out[32]);

/* Serving network identity (PLMN ID, TS 24.301 9.9.3.32 / 33.401 A.2). Returns 0 or -EINVAL. */
int s3_lte_serving_network(unsigned mcc, unsigned mnc, unsigned mnc_digits, uint8_t out[3]);

/* K_ASME (TS 33.401 A.2): KDF(CK || IK, 0x10, SN id, SQN xor AK). */
void s3_lte_kasme(const uint8_t ck[16], const uint8_t ik[16], const uint8_t sn_id[3],
		  const uint8_t sqn_xor_ak[6], uint8_t kasme[32]);

/* Algorithm type distinguishers (TS 33.401 A.7). */
enum { S3_LTE_ALG_NAS_ENC = 0x01, S3_LTE_ALG_NAS_INT = 0x02 };

/* K_NASenc / K_NASint (TS 33.401 A.7): low 128 bits of KDF(K_ASME, 0x15, distinguisher, algorithm). */
void s3_lte_nas_key(const uint8_t kasme[32], uint8_t distinguisher, uint8_t algorithm,
		    uint8_t key[16]);

/* 128-EIA2 (TS 33.401 B.2.3): CMAC over COUNT || BEARER || DIRECTION || 0^26 || MESSAGE, first 32 bits.
 * Returns 0. */
int s3_lte_eia2(const uint8_t key[16], uint32_t count, uint8_t bearer, uint8_t direction,
		const uint8_t *msg, size_t bits, uint8_t mac[4]);

/* 128-EEA2 (TS 33.401 B.1.3): AES-CTR; in and out may be the same; trailing bits zeroed. Returns 0. */
int s3_lte_eea2(const uint8_t key[16], uint32_t count, uint8_t bearer, uint8_t direction,
		const uint8_t *in, size_t bits, uint8_t *out);

/* NAS security context */

enum s3_lte_nas_sec_state {
	S3_LTE_NAS_SEC_NONE = 0,	/* No K_ASME. */
	S3_LTE_NAS_SEC_PENDING = 1,	/* Fresh K_ASME from AKA, COUNTs 0, awaiting the SMC. */
	S3_LTE_NAS_SEC_ACTIVE = 2,	/* SMC accepted: keys and algorithms in use. */
};

enum { S3_LTE_NAS_DIR_UL = 0, S3_LTE_NAS_DIR_DL = 1, S3_LTE_NAS_BEARER = 0 };

/* Security algorithm identities (TS 24.301 9.9.3.23). */
enum { S3_LTE_EEA0 = 0, S3_LTE_EEA2 = 2, S3_LTE_EIA2 = 2 };

/* Deciphered DL NAS (an Attach Accept stays well below this). */
enum { S3_LTE_NAS_SEC_PLAIN_BYTES = 256 };

struct s3_lte_nas_sec {
	uint8_t kasme[32];
	uint8_t k_int[16];
	uint8_t k_enc[16];
	uint32_t ul_count;	/* Next UL NAS COUNT (24 bits: overflow << 8 | SQN). */
	uint32_t dl_count;	/* Next expected DL NAS COUNT. */
	uint8_t state;		/* enum s3_lte_nas_sec_state */
	uint8_t ksi;		/* NAS key set identifier (TSC and KSI) of the K_ASME. */
	uint8_t eea, eia;	/* Selected algorithms once active. */
	/* Configuration, set by the owner; kept by s3_lte_nas_sec_clear(). */
	uint8_t sn_id[3];	/* Serving network identity for K_ASME. */
	uint8_t ue_eea, ue_eia;	/* UE network capability octets sent in the Attach Request. */
	/* Work buffer for a deciphered DL message (off the Milenage stack); wiped after each use. */
	uint8_t plain[S3_LTE_NAS_SEC_PLAIN_BYTES];
};

/* Wipe keys, COUNTs and state (configuration fields stay). */
void s3_lte_nas_sec_clear(struct s3_lte_nas_sec *sec);

/* After AKA: K_ASME from CK/IK, sec->sn_id and SQN xor AK; COUNTs reset, state PENDING. The caller wipes CK/IK. */
void s3_lte_nas_sec_from_aka(struct s3_lte_nas_sec *sec, const uint8_t ck[16],
			     const uint8_t ik[16], const uint8_t sqn_xor_ak[6], uint8_t ksi);

/* DL NAS COUNT a received SQN octet stands for, from the next expected COUNT. */
uint32_t s3_lte_nas_dl_count_estimate(uint32_t next, uint8_t sqn);

/* Verify (and decipher, types 2 and 4) a protected DL NAS message into plain; DL COUNT advances only after the MAC
 * checks. Returns the length, -EACCES, -EKEYREJECTED (no context), -ENOTSUP, -EBADMSG or -ENOSPC. */
int s3_lte_nas_unprotect(struct s3_lte_nas_sec *sec, const uint8_t *nas, size_t size,
			 uint8_t *plain, size_t capacity);

/* MAC check only (header types 1-4); nothing changes. Errors as s3_lte_nas_unprotect(). */
int s3_lte_nas_verify(const struct s3_lte_nas_sec *sec, const uint8_t *nas, size_t size);

/* Protect a plain UL NAS message (header type 1-4) at NAS COUNT ul_count, then advanced. Returns size + 6 or
 * -errno. */
int s3_lte_nas_protect(struct s3_lte_nas_sec *sec, uint8_t header, const uint8_t *plain,
		       size_t size, uint8_t *out, size_t capacity);

/* AS security (TS 33.401 7.2, A.3, A.7; TS 36.323 5.6, 5.7) */

/* K_eNB (A.3): KDF(K_ASME, 0x11, UL NAS COUNT as four octets). */
void s3_lte_kenb(const uint8_t kasme[32], uint32_t ul_nas_count, uint8_t kenb[32]);

/* AS key distinguishers (A.7), derived from K_eNB by s3_lte_nas_key(). */
enum { S3_LTE_ALG_RRC_ENC = 0x03, S3_LTE_ALG_RRC_INT = 0x04, S3_LTE_ALG_UP_ENC = 0x05 };

enum s3_lte_as_sec_state {
	S3_LTE_AS_SEC_NONE = 0,
	S3_LTE_AS_SEC_ACTIVE = 1,	/* RRC SecurityModeCommand verified. */
	S3_LTE_AS_SEC_ENDED = 2,	/* Released, keys wiped: nothing is sent or taken, protected or plain, until the next sign-in. */
};

/* SRBs: PDCP bearer = RB identity - 1. */
enum { S3_LTE_SRB1_BEARER = 0, S3_LTE_SRB2_BEARER = 1 };

struct s3_lte_as_sec {
	uint8_t k_rrc_int[16];
	uint8_t k_rrc_enc[16];
	uint8_t k_up_enc[16];	/* For the DRB (later). */
	uint8_t state;		/* enum s3_lte_as_sec_state */
	uint8_t eea, eia;	/* RRC algorithm identities (0 EEA0, 2 EEA2 / 2 EIA2). */
	bool dl_cipher;		/* After the SMC: DL SRB PDUs are ciphered (EEA2). */
	bool ul_cipher;		/* After SecurityModeComplete: UL SRB PDUs are ciphered. */
};

void s3_lte_as_sec_clear(struct s3_lte_as_sec *as);

/* K_eNB, then K_RRCint, K_RRCenc and K_UPenc into as; K_eNB is not kept. */
void s3_lte_as_sec_derive(struct s3_lte_as_sec *as, const uint8_t kasme[32],
			  uint32_t ul_nas_count, uint8_t eea, uint8_t eia);

/* SRB PDCP data PDU in place: SN, RRC message, MAC-I (EIA2), then EEA2 over message and MAC-I when ciphering.
 * unprotect: the reverse, -EACCES on a MAC-I mismatch. Returns 0 or -errno. */
int s3_lte_pdcp_srb_protect(const struct s3_lte_as_sec *as, uint8_t bearer, uint32_t count,
			    bool cipher, uint8_t *pdu, size_t size);
int s3_lte_pdcp_srb_unprotect(const struct s3_lte_as_sec *as, uint8_t bearer, uint32_t count,
			      bool decipher, uint8_t *pdu, size_t size);

/* PDCP COUNT (HFN << sn_bits | SN) a received SN stands for, from the next expected COUNT. */
uint32_t s3_lte_pdcp_count_estimate(uint32_t next, unsigned sn, unsigned sn_bits);

/* Zero key material (volatile: not optimised away). */
static inline void wipe(void *bytes, size_t size)
{
	volatile uint8_t *p = bytes;
	while (size--) *p++ = 0;
}

#endif
