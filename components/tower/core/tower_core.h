/* SPDX-License-Identifier: AGPL-3.0-or-later */
#ifndef TOWER_CORE_H_
#define TOWER_CORE_H_

/* Network-side EPS mobility management for the tower: a mini MME + HSS, the mirror of the UE's
 * s3_lte_nas.c. It parses the uplink Attach Request, runs the Milenage HSS (vector generation and
 * SQN resynchronisation), builds the downlink Authentication Request and verifies the uplink
 * Authentication Response. Pure: Milenage and aes_128_encrypt_block() come from the caller's
 * component; no key is logged and temporaries are wiped. */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* One configured test subscriber. Keys stay in private/ or on the board, never in logs. */
struct tower_sub {
	char imsi[16];		/* 15-digit IMSI the Attach Request must carry. */
	uint8_t key[16];	/* Milenage K. */
	uint8_t opc[16];	/* Milenage OPc. */
	uint8_t amf[2];		/* Authentication management field (separation bit set, 0x8000). */
	uint64_t sqn;		/* Next 48-bit HSS sequence number (SEQ << 5 | IND). */
};

/* A parsed Attach Request (TS 24.301 8.2.4). Lives only for the call; never stored or logged. */
struct tower_attach {
	char imsi[16];		/* From a type-1 (IMSI) EPS mobile identity, else empty. */
	uint8_t eea, eia;	/* UE network capability first octets. */
	bool imsi_identity;	/* The mobile identity was an IMSI (not a GUTI). */
};

/* One EPS authentication vector from the HSS. */
struct tower_av {
	uint8_t rand[16];
	uint8_t autn[16];
	uint8_t xres[8];
	uint8_t kasme[32];
	uint8_t ksi;
};

/* The PLMN a card belongs to, as the 3-octet BCD of SIB1's, the TAI's and K_ASME's serving network (001-01 = 00 f1 10):
 * the IMSI's MCC and a two-digit MNC. Only the test (001) and private (999) country codes, so that no operator's
 * code is ever sent. 0 or -EACCES. */
int tower_plmn(const char *imsi, uint8_t plmn[3]);

/* Parse a plain uplink Attach Request. Returns 0, -EPROTONOSUPPORT (not an Attach Request) or
 * -EBADMSG. Does not match the IMSI against a subscriber. */
int tower_emm_parse_attach(const uint8_t *nas, size_t size, struct tower_attach *out);

/* Is this the configured subscriber? Constant-time, no logging of a mismatch. */
bool tower_sub_match(const struct tower_sub *sub, const struct tower_attach *att);

/* HSS: an EPS authentication vector for ksi from rand16 (16 bytes of caller entropy) and the
 * 3-octet BCD serving network sn_id; advances sub->sqn. Returns 0 or -errno. */
int tower_hss_vector(struct tower_sub *sub, uint8_t ksi, const uint8_t rand16[16],
		     const uint8_t sn_id[3], struct tower_av *av);

/* Build the downlink Authentication Request NAS (07 52 ...). Returns its length (36) or -ENOSPC. */
int tower_emm_auth_request(const struct tower_av *av, uint8_t *out, size_t capacity);

/* Verify an uplink Authentication Response (07 53 len RES) against av->xres (constant time).
 * Returns 1 on a match, 0 on a mismatch, or -EBADMSG. */
int tower_emm_verify_auth_response(const struct tower_av *av, const uint8_t *nas, size_t size);

/* Parse an uplink Authentication Failure (07 5c cause [30 0e AUTS]); *cause gets the EMM cause.
 * For synch failure (cause 21) with an AUTS, recover sub->sqn from av->rand via Milenage and
 * return 1 (re-vector with a fresh RAND). Returns 0 for other causes (reject the attach) or
 * -EBADMSG. */
int tower_emm_auth_failure(struct tower_sub *sub, const struct tower_av *av,
			   const uint8_t *nas, size_t size, uint8_t *cause);

#endif
