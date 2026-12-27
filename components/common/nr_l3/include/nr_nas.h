/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* What the phone's and the cell's side of 5G's NAS (TS 24.501) share: message numbers, elements, identities, text messages. */
#ifndef NR_NAS_H_
#define NR_NAS_H_
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

enum {
	NR_5GMM = 0x7e, NR_5GSM = 0x2e,
	NR_REG_REQUEST = 0x41, NR_REG_ACCEPT, NR_REG_COMPLETE, NR_REG_REJECT, NR_DEREG_REQUEST, NR_DEREG_ACCEPT, NR_DEREG_REQUEST_NET, NR_DEREG_ACCEPT_NET,
	NR_SERVICE_REQUEST = 0x4c, NR_SERVICE_REJECT, NR_SERVICE_ACCEPT, NR_CONFIG_UPDATE = 0x54, NR_CONFIG_COMPLETE,
	NR_AUTH_REQUEST = 0x56, NR_AUTH_RESPONSE, NR_AUTH_REJECT, NR_AUTH_FAILURE, NR_IDENTITY_REQUEST = 0x5b, NR_IDENTITY_RESPONSE,
	NR_SEC_COMMAND = 0x5d, NR_SEC_COMPLETE, NR_SEC_REJECT, NR_UL_TRANSPORT = 0x67, NR_DL_TRANSPORT,
	NR_SESSION_REQUEST = 0xc1, NR_SESSION_ACCEPT, NR_SESSION_REJECT, NR_SESSION_RELEASE = 0xd3, NR_SESSION_RELEASED,
};
enum { NR_IA2_BIT = 0x20, NR_EA0_EA2_BITS = 0xa0, NR_NAS_BYTES = 288 };	/* 5G-EA0, EA2; the longest message we write, with a text of 160 letters */

/* The element iei among the optional ones at p (24.007 11.2.4): its value and *n, or NULL. Half-octet ones (iei 0x80 and more): *n = 0, the
 * value is the octet itself. */
/* The element at p: its size, 0: broken or none; its value begins behind head bytes. */
size_t nr_ie_size(const uint8_t *p, size_t left, size_t *head);
const uint8_t *nr_ie(const uint8_t *p, size_t left, uint8_t iei, size_t *n);

/* Digits as half octets, low one first, 0xf at the end of an odd number. Returns the bytes. */
size_t nr_bcd(uint8_t *out, const char *digits, size_t n);
void nr_digits(const uint8_t *bcd, size_t digits, char *out);

/* The SUCI without protection ("null scheme": the number is readable on the air; for test cards) as a 5GS mobile identity, 13 bytes at most;
 * and back: false for any other identity. */
size_t nr_suci(const char *imsi, int mnc_digits, uint8_t *out);
bool nr_suci_imsi(const uint8_t *id, size_t n, char imsi[16]);

/* Text messages: the payload of a NAS transport (type 2) is a CP message of TS 24.011, in it RP and the TPDU of TS 23.040. 7 bit letters. */
enum nr_text_kind { NR_TEXT_NONE, NR_TEXT_MESSAGE, NR_TEXT_CP_ACK, NR_TEXT_REPORT, NR_TEXT_FAILED };
struct nr_text {
	uint8_t kind, ti, ref;
	char number[21], text[161];
	uint8_t header, protocol, coding, user_size;	/* as they came, for nr_text_forward(): user points into the message read */
	const uint8_t *user;
};
size_t nr_text_write(bool from_cell, uint8_t ti, uint8_t ref, const char *center, const char *number, const char *text, uint8_t *out, size_t capacity);
/* A phone's message t on its way to another phone, any letters, parts of a long one too. */
size_t nr_text_forward(const struct nr_text *t, const char *from, uint8_t *out, size_t capacity);
size_t nr_text_answer(bool from_cell, uint8_t kind, uint8_t ti, uint8_t ref, uint8_t cause, uint8_t out[7]);	/* CP-ACK or the report; cause: why not */
void nr_text_read(bool from_cell, const uint8_t *cp, size_t n, struct nr_text *t);
#endif
