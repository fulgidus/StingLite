/* SPDX-License-Identifier: AGPL-3.0-or-later */
#include "nr_sec.h"

#include <errno.h>
#include <string.h>

void nr_sn_name(int mcc, int mnc, char out[NR_SN_NAME])
{
	memcpy(out, "5G:mnc000.mcc000.3gppnetwork.org", NR_SN_NAME);	/* two-digit network codes get a zero in front (24.501 9.12.1) */
	for (int i = 2; i >= 0; i--, mcc /= 10, mnc /= 10) out[6 + i] = (char)('0' + mnc % 10), out[13 + i] = (char)('0' + mcc % 10);
}

struct part { const void *p; size_t n; };

/* TS 33.220 B.2 with up to three parameters. */
static void kdf(const uint8_t *key, uint8_t fc, struct part a, struct part b, struct part c, uint8_t out[32])
{
	const struct part all[3] = {a, b, c};
	uint8_t s[1 + 34 + 18 + 18] = {fc};
	size_t n = 1;
	for (unsigned i = 0; i < 3 && all[i].p; i++) {
		memcpy(s + n, all[i].p, all[i].n);
		n += all[i].n;
		s[n++] = 0;
		s[n++] = (uint8_t)all[i].n;
	}
	s3_lte_hmac_sha256(key, 32, s, n, out);
	wipe(s, sizeof(s));
}

void nr_chain(const uint8_t ck[16], const uint8_t ik[16], const uint8_t rand[16], const uint8_t res[8], const uint8_t sqn_ak[6],
	      const char *sn_name, const char *imsi, const uint8_t abba[2], struct nr_chain *k)
{
	const struct part name = {sn_name, strlen(sn_name)}, none = {0};
	uint8_t key[32], out[32];
	memcpy(key, ck, 16);
	memcpy(key + 16, ik, 16);
	kdf(key, 0x6b, name, (struct part){rand, 16}, (struct part){res, 8}, out);
	memcpy(k->res_star, out + 16, 16);
	kdf(key, 0x6a, name, (struct part){sqn_ak, 6}, none, out);	/* K_AUSF */
	kdf(out, 0x6c, name, none, none, key);				/* K_SEAF */
	kdf(key, 0x6d, (struct part){imsi, strlen(imsi)}, (struct part){abba, 2}, none, k->kamf);
	wipe(key, sizeof(key));
	wipe(out, sizeof(out));
}

void nr_alg_key(const uint8_t key[32], uint8_t type, uint8_t algorithm, uint8_t out[16])
{
	uint8_t h[32];
	kdf(key, 0x69, (struct part){&type, 1}, (struct part){&algorithm, 1}, (struct part){0}, h);
	memcpy(out, h + 16, 16);
	wipe(h, sizeof(h));
}

void nr_kgnb(const uint8_t kamf[32], uint32_t count, uint8_t out[32])
{
	const uint8_t c[4] = {(uint8_t)(count >> 24), (uint8_t)(count >> 16), (uint8_t)(count >> 8), (uint8_t)count}, access = 1;	/* 3GPP */
	kdf(kamf, 0x6e, (struct part){c, 4}, (struct part){&access, 1}, (struct part){0}, out);
}

int nr_seal(const uint8_t *k_int, const uint8_t *k_enc, uint32_t count, uint8_t bearer, uint8_t direction, uint8_t *pdu, size_t head, size_t body)
{
	int rc = s3_lte_eia2(k_int, count, bearer, direction, pdu, 8 * (head + body), pdu + head + body);
	if (rc == 0 && k_enc) rc = s3_lte_eea2(k_enc, count, bearer, direction, pdu + head, 8 * (body + 4), pdu + head);
	return rc;
}

int nr_open(const uint8_t *k_int, const uint8_t *k_enc, uint32_t count, uint8_t bearer, uint8_t direction, uint8_t *pdu, size_t head, size_t body)
{
	uint8_t mac[4] = {0}, diff = 0;
	int rc = k_enc ? s3_lte_eea2(k_enc, count, bearer, direction, pdu + head, 8 * (body + 4), pdu + head) : 0;
	if (rc == 0) rc = s3_lte_eia2(k_int, count, bearer, direction, pdu, 8 * (head + body), mac);
	for (unsigned i = 0; i < 4; i++) diff |= mac[i] ^ pdu[head + body + i];
	return rc ? rc : diff ? -EACCES : 0;
}

enum { nas_bearer = 1 };	/* the NAS connection over 3GPP access (33.501 6.4.3.1) */

void nr_nas_sec_start(struct nr_nas_sec *s, uint8_t nea)
{
	nr_alg_key(s->kamf, NR_KEY_NAS_INT, S3_LTE_EIA2, s->k_int);
	nr_alg_key(s->kamf, NR_KEY_NAS_ENC, nea, s->k_enc);
	s->tx = s->rx = 0;
	s->nea = nea;
	s->on = true;
}

static int nas_cipher(const struct nr_nas_sec *s, uint32_t count, bool downlink, uint8_t *msg, size_t size)
{
	if (msg[1] % 2 || s->nea != S3_LTE_EEA2) return 0;	/* types 2 and 4 are ciphered */
	return s3_lte_eea2(s->k_enc, count, nas_bearer, downlink, msg + NR_NAS_HEADER, 8 * (size - NR_NAS_HEADER), msg + NR_NAS_HEADER);
}

int nr_nas_seal(struct nr_nas_sec *s, bool downlink, uint8_t type, uint8_t *msg, size_t size)
{
	if (!s->on) return -EPROTO;
	const uint32_t count = s->tx;
	size += NR_NAS_HEADER;
	msg[0] = 0x7e;
	msg[1] = type;
	msg[6] = (uint8_t)count;
	int rc = nas_cipher(s, count, downlink, msg, size);
	if (rc == 0) rc = s3_lte_eia2(s->k_int, count, nas_bearer, downlink, msg + 6, 8 * (size - 6), msg + 2);
	s->tx = (count + 1) & 0xffffffU;
	return rc ? rc : (int)size;
}

int nr_nas_open(struct nr_nas_sec *s, bool downlink, uint8_t *msg, size_t size)
{
	if (size < NR_NAS_HEADER + 3 || msg[0] != 0x7e || msg[1] < 1 || msg[1] > 4) return -EBADMSG;
	if (!s->on) return -EPROTO;
	/* An old sequence number reads as the next 256 counts: its MAC fails. */
	const uint32_t count = s3_lte_nas_dl_count_estimate(s->rx, msg[6]);
	uint8_t mac[4], diff = 0;
	int rc = s3_lte_eia2(s->k_int, count, nas_bearer, downlink, msg + 6, 8 * (size - 6), mac);
	for (unsigned i = 0; i < 4; i++) diff |= mac[i] ^ msg[2 + i];
	if (rc == 0 && diff) rc = -EACCES;
	if (rc == 0) rc = nas_cipher(s, count, downlink, msg, size);
	if (rc) return rc;
	s->rx = (count + 1) & 0xffffffU;
	return (int)(size - NR_NAS_HEADER);
}
