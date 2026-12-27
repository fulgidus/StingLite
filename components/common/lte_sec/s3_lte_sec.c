/* SPDX-License-Identifier: AGPL-3.0-or-later */
#include "s3_lte_sec.h"

#include <errno.h>
#include <string.h>

/* aes_open() to aes_close(): one key, one caller at a time; sha256(): of a || b. */
#ifdef ESP_PLATFORM
/* The chip's hardware by its ROM's functions. The lock is the one ESP-IDF's own users of it take (mbedTLS): a mutex, so not from an interrupt. */
#include "esp32s3/rom/aes.h"
#include "esp32s3/rom/sha.h"
#include "esp_crypto_lock.h"
#include "esp_crypto_periph_clk.h"

/* What the unit works on, under the lock: the ROM fetches a result by memcpy, which reads single bytes for an address off the word grid, and the unit's
 * registers give whole words only. (Key, input and SHA may lie anywhere: test_app.) */
static uint32_t aes_io[4];

static void aes_open(const uint8_t key[16])
{
	esp_crypto_sha_aes_lock_acquire();
	esp_crypto_aes_enable_periph_clk(true);
	ets_aes_setkey_enc(key, AES128);
}
static void aes_block(const uint8_t in[16], uint8_t out[16])
{
	memcpy(aes_io, in, 16);
	ets_aes_block((const uint8_t *)aes_io, (uint8_t *)aes_io);
	memcpy(out, aes_io, 16);
}
static void aes_close(void)
{
	static const uint8_t none[16];
	ets_aes_setkey_enc(none, AES128);
	wipe(aes_io, sizeof(aes_io));
	esp_crypto_aes_enable_periph_clk(false);
	esp_crypto_sha_aes_lock_release();
}
static void sha256(const uint8_t *a, size_t a_size, const uint8_t *b, size_t b_size, uint8_t out[32])
{
	SHA_CTX s;
	esp_crypto_sha_aes_lock_acquire();
	esp_crypto_sha_enable_periph_clk(true);
	ets_sha_init(&s, SHA2_256);
	ets_sha_starts(&s, 0);
	ets_sha_update(&s, a, a_size, false);
	ets_sha_update(&s, b, b_size, false);
	ets_sha_finish(&s, out);
	esp_crypto_sha_enable_periph_clk(false);
	esp_crypto_sha_aes_lock_release();
	wipe(&s, sizeof(s));
}
#else
#include "host/sec_soft.h"
#endif

/* For Milenage (third_party/onomondo-uicc). */
int aes_128_encrypt_block(const uint8_t *key, const uint8_t *in, uint8_t *out)
{
	aes_open(key);
	aes_block(in, out);
	aes_close();
	return 0;
}
void ss_memzero(void *bytes, size_t size) { wipe(bytes, size); }

static void put_be32(uint8_t *b, uint32_t v)
{
	for (unsigned i = 0; i < 4; i++) b[i] = (uint8_t)(v >> (24 - 8 * i));
}

void s3_lte_hmac_sha256(const uint8_t *key, size_t key_size, const uint8_t *msg, size_t size,
			uint8_t out[32])
{
	uint8_t pad[64] = {0};
	if (key_size > sizeof(pad)) {
		sha256(key, key_size, NULL, 0, pad);
	} else {
		memcpy(pad, key, key_size);
	}
	for (unsigned i = 0; i < sizeof(pad); i++) pad[i] ^= 0x36;
	sha256(pad, sizeof(pad), msg, size, out);
	for (unsigned i = 0; i < sizeof(pad); i++) pad[i] ^= 0x36 ^ 0x5c;
	sha256(pad, sizeof(pad), out, 32, out);
	wipe(pad, sizeof(pad));
}

void s3_lte_kdf(const uint8_t *key, size_t key_size, uint8_t fc, const uint8_t *p0, size_t l0,
		const uint8_t *p1, size_t l1, uint8_t out[32])
{
	const uint8_t *p[2] = {p0, p1};
	const size_t l[2] = {l0, l1};
	uint8_t s[1 + 2 * (16 + 2)] = {fc};
	size_t n = 1;
	for (unsigned i = 0; i < 2 && p[i]; i++) {
		memcpy(s + n, p[i], l[i]);
		n += l[i];
		s[n++] = (uint8_t)(l[i] >> 8);
		s[n++] = (uint8_t)l[i];
	}
	s3_lte_hmac_sha256(key, key_size, s, n, out);
	wipe(s, sizeof(s));
}

int s3_lte_serving_network(unsigned mcc, unsigned mnc, unsigned mnc_digits, uint8_t out[3])
{
	if (mcc > 999 || (mnc_digits != 2 && mnc_digits != 3) ||
	    mnc >= (mnc_digits == 2 ? 100U : 1000U)) {
		return -EINVAL;
	}
	unsigned n3 = mnc_digits == 3 ? mnc % 10 : 0xf;
	if (mnc_digits == 2) mnc *= 10;
	out[0] = (uint8_t)(mcc / 10 % 10 << 4 | mcc / 100);
	out[1] = (uint8_t)(n3 << 4 | mcc % 10);
	out[2] = (uint8_t)(mnc / 10 % 10 << 4 | mnc / 100);
	return 0;
}

void s3_lte_kasme(const uint8_t ck[16], const uint8_t ik[16], const uint8_t sn_id[3],
		  const uint8_t sqn_xor_ak[6], uint8_t kasme[32])
{
	uint8_t key[32];
	memcpy(key, ck, 16);
	memcpy(key + 16, ik, 16);
	s3_lte_kdf(key, sizeof(key), 0x10, sn_id, 3, sqn_xor_ak, 6, kasme);
	wipe(key, sizeof(key));
}

void s3_lte_nas_key(const uint8_t kasme[32], uint8_t distinguisher, uint8_t algorithm,
		    uint8_t key[16])
{
	uint8_t out[32];
	s3_lte_kdf(kasme, 32, 0x15, &distinguisher, 1, &algorithm, 1, out);
	memcpy(key, out + 16, 16);
	wipe(out, sizeof(out));
}

/* EIA2 and EEA2 */

/* COUNT || BEARER || DIRECTION || zeros: the EIA2 prefix (first 8 bytes) and the initial EEA2 counter block. */
static void count_block(uint8_t b[16], uint32_t count, uint8_t bearer, uint8_t direction)
{
	memset(b, 0, 16);
	put_be32(b, count);
	b[4] = (uint8_t)((bearer & 0x1f) << 3 | (direction & 1) << 2);
}

static void cmac_double(uint8_t b[16])
{
	uint8_t carry = b[0] >> 7;
	for (unsigned i = 0; i < 15; i++) b[i] = (uint8_t)(b[i] << 1 | b[i + 1] >> 7);
	b[15] = (uint8_t)(b[15] << 1) ^ (carry ? 0x87 : 0);
}

int s3_lte_eia2(const uint8_t key[16], uint32_t count, uint8_t bearer, uint8_t direction,
		const uint8_t *msg, size_t bits, uint8_t mac[4])
{
	/* AES-CMAC (RFC 4493) over the 8-byte prefix and the message bits. */
	uint8_t x[16], sub[16] = {0};
	const size_t bytes = (bits + 7) / 8, tail = bits % 8;
	unsigned at = 8;
	count_block(x, count, bearer, direction);
	aes_open(key);
	aes_block(sub, sub);
	for (size_t i = 0; i < bytes; i++) {
		if (at == 16) {
			aes_block(x, x);
			at = 0;
		}
		x[at++] ^= msg[i];
	}
	cmac_double(sub);
	if (tail) {
		x[at - 1] ^= (uint8_t)((msg[bytes - 1] & 0xffU >> tail) ^ 0x80U >> tail);
	} else if (at < 16) {
		x[at] ^= 0x80;
	}
	if (tail || at < 16) cmac_double(sub);
	for (unsigned i = 0; i < 16; i++) x[i] ^= sub[i];
	aes_block(x, x);
	aes_close();
	memcpy(mac, x, 4);
	wipe(sub, sizeof(sub));
	wipe(x, sizeof(x));
	return 0;
}

int s3_lte_eea2(const uint8_t key[16], uint32_t count, uint8_t bearer, uint8_t direction,
		const uint8_t *in, size_t bits, uint8_t *out)
{
	uint8_t counter[16], stream[16];
	size_t bytes = (bits + 7) / 8;
	count_block(counter, count, bearer, direction);
	aes_open(key);
	for (size_t at = 0; at < bytes; at += 16) {
		aes_block(counter, stream);
		for (size_t i = at; i < at + 16 && i < bytes; i++) out[i] = in[i] ^ stream[i - at];
		for (int i = 15; i >= 0 && ++counter[i] == 0; i--) {
		}
	}
	aes_close();
	if (bits % 8) out[bytes - 1] &= (uint8_t)(0xff00U >> (bits % 8));
	wipe(stream, sizeof(stream));
	wipe(counter, sizeof(counter));
	return 0;
}

/* EIA2 MAC of msg compared with expected: 0, -EACCES or -EIO. */
static int eia2_check(const uint8_t key[16], uint32_t count, uint8_t bearer, uint8_t direction,
		      const uint8_t *msg, size_t size, const uint8_t expected[4])
{
	uint8_t mac[4] = {0}, diff = 0;
	int rc = s3_lte_eia2(key, count, bearer, direction, msg, 8 * size, mac);
	for (unsigned i = 0; i < 4; i++) diff |= mac[i] ^ expected[i];
	return rc ? rc : diff ? -EACCES : 0;
}

/* -EKEYREJECTED when not active, -ENOTSUP unless EIA2 with EEA0 or EEA2. */
static int ready(bool active, uint8_t eea, uint8_t eia)
{
	if (!active) return -EKEYREJECTED;
	return eia == S3_LTE_EIA2 && (eea == S3_LTE_EEA0 || eea == S3_LTE_EEA2) ? 0 : -ENOTSUP;
}

/* NAS security context */

void s3_lte_nas_sec_clear(struct s3_lte_nas_sec *sec)
{
	wipe(sec, offsetof(struct s3_lte_nas_sec, sn_id)); /* Keys, COUNTs, state and algorithms. */
	wipe(sec->plain, sizeof(sec->plain));
	sec->ksi = 7;
}

void s3_lte_nas_sec_from_aka(struct s3_lte_nas_sec *sec, const uint8_t ck[16],
			     const uint8_t ik[16], const uint8_t sqn_xor_ak[6], uint8_t ksi)
{
	/* sqn_xor_ak may point into sec->plain, which clearing wipes. */
	uint8_t sqn[6];
	memcpy(sqn, sqn_xor_ak, sizeof(sqn));
	s3_lte_nas_sec_clear(sec);
	s3_lte_kasme(ck, ik, sec->sn_id, sqn, sec->kasme);
	wipe(sqn, sizeof(sqn));
	sec->ksi = ksi;
	sec->state = S3_LTE_NAS_SEC_PENDING;
}

uint32_t s3_lte_nas_dl_count_estimate(uint32_t next, uint8_t sqn)
{
	next &= 0xffffffU;
	uint32_t count = (next & 0xffff00U) | sqn;
	if (count < next) count += 0x100U;
	return count & 0xffffffU;
}

enum { emm_discriminator = 0x07, header_size = 6 };

/* Header, keys (algorithms eea and sec->eia), room for the message and its MAC at the DL COUNT *count. */
static int nas_dl_check(const struct s3_lte_nas_sec *sec, const uint8_t *nas, size_t size, uint8_t eea,
			size_t room, uint32_t *count)
{
	if (size < header_size + 1 || (nas[0] & 0x0fU) != emm_discriminator || nas[0] >> 4 > 4) return -EBADMSG;
	if (nas[0] >> 4 == 0) return -ENOTSUP;
	int rc = ready(sec->state == S3_LTE_NAS_SEC_ACTIVE, eea, sec->eia);
	if (rc) return rc;
	if (room < size - header_size) return -ENOSPC;
	*count = s3_lte_nas_dl_count_estimate(sec->dl_count, nas[5]);
	return eia2_check(sec->k_int, *count, S3_LTE_NAS_BEARER, S3_LTE_NAS_DIR_DL, nas + 5, size - 5, nas + 1);
}

/* Header types 2 and 4 are ciphered (EEA2); otherwise a copy. */
static int nas_cipher(const struct s3_lte_nas_sec *sec, unsigned header, uint32_t count, uint8_t direction,
		      const uint8_t *in, size_t size, uint8_t *out)
{
	if (header % 2 || sec->eea != S3_LTE_EEA2) {
		memcpy(out, in, size);
		return 0;
	}
	return s3_lte_eea2(sec->k_enc, count, S3_LTE_NAS_BEARER, direction, in, 8 * size, out);
}

int s3_lte_nas_unprotect(struct s3_lte_nas_sec *sec, const uint8_t *nas, size_t size,
			 uint8_t *plain, size_t capacity)
{
	uint32_t count;
	int rc = nas_dl_check(sec, nas, size, sec->eea, capacity, &count);
	if (rc == 0) {
		rc = nas_cipher(sec, nas[0] >> 4, count, S3_LTE_NAS_DIR_DL, nas + header_size,
				size - header_size, plain);
	}
	if (rc) return rc;
	sec->dl_count = (count + 1U) & 0xffffffU;
	return (int)(size - header_size);
}

int s3_lte_nas_verify(const struct s3_lte_nas_sec *sec, const uint8_t *nas, size_t size)
{
	uint32_t count;
	return nas_dl_check(sec, nas, size, S3_LTE_EEA0, SIZE_MAX, &count); /* EIA2 is all it needs. */
}

int s3_lte_nas_protect(struct s3_lte_nas_sec *sec, uint8_t header, const uint8_t *plain,
		       size_t size, uint8_t *out, size_t capacity)
{
	if (header < 1 || header > 4 || size == 0) return -EINVAL;
	int rc = ready(sec->state == S3_LTE_NAS_SEC_ACTIVE, sec->eea, sec->eia);
	if (rc) return rc;
	if (capacity < size + header_size) return -ENOSPC;

	uint32_t count = sec->ul_count & 0xffffffU;
	out[0] = (uint8_t)(header << 4 | emm_discriminator);
	out[5] = (uint8_t)count;
	rc = nas_cipher(sec, header, count, S3_LTE_NAS_DIR_UL, plain, size, out + header_size);
	if (rc == 0) {
		rc = s3_lte_eia2(sec->k_int, count, S3_LTE_NAS_BEARER, S3_LTE_NAS_DIR_UL, out + 5,
				 8 * (size + 1), out + 1);
	}
	if (rc) {
		wipe(out, size + header_size);
		return rc;
	}
	sec->ul_count = (count + 1U) & 0xffffffU;
	return (int)(size + header_size);
}

/* AS security */

void s3_lte_kenb(const uint8_t kasme[32], uint32_t ul_nas_count, uint8_t kenb[32])
{
	uint8_t count[4];
	put_be32(count, ul_nas_count);
	s3_lte_kdf(kasme, 32, 0x11, count, sizeof(count), NULL, 0, kenb);
}

void s3_lte_as_sec_clear(struct s3_lte_as_sec *as)
{
	wipe(as, sizeof(*as));
}

void s3_lte_as_sec_derive(struct s3_lte_as_sec *as, const uint8_t kasme[32],
			  uint32_t ul_nas_count, uint8_t eea, uint8_t eia)
{
	uint8_t kenb[32];
	s3_lte_kenb(kasme, ul_nas_count, kenb);
	s3_lte_nas_key(kenb, S3_LTE_ALG_RRC_INT, eia, as->k_rrc_int);
	s3_lte_nas_key(kenb, S3_LTE_ALG_RRC_ENC, eea, as->k_rrc_enc);
	s3_lte_nas_key(kenb, S3_LTE_ALG_UP_ENC, eea, as->k_up_enc);
	wipe(kenb, sizeof(kenb));
	as->eea = eea;
	as->eia = eia;
}

enum { pdcp_srb_header = 1, pdcp_mac_i = 4 };

static int pdcp_check(const struct s3_lte_as_sec *as, size_t size)
{
	if (size <= pdcp_srb_header + pdcp_mac_i) return -EINVAL;
	return ready(as->state == S3_LTE_AS_SEC_ACTIVE, as->eea, as->eia);
}

int s3_lte_pdcp_srb_protect(const struct s3_lte_as_sec *as, uint8_t bearer, uint32_t count,
			    bool cipher, uint8_t *pdu, size_t size)
{
	int rc = pdcp_check(as, size);
	size_t body = size - pdcp_mac_i;
	if (rc == 0) rc = s3_lte_eia2(as->k_rrc_int, count, bearer, S3_LTE_NAS_DIR_UL, pdu, 8 * body, pdu + body);
	if (rc == 0 && cipher && as->eea == S3_LTE_EEA2) {
		rc = s3_lte_eea2(as->k_rrc_enc, count, bearer, S3_LTE_NAS_DIR_UL, pdu + pdcp_srb_header,
				 8 * (size - pdcp_srb_header), pdu + pdcp_srb_header);
	}
	return rc;
}

int s3_lte_pdcp_srb_unprotect(const struct s3_lte_as_sec *as, uint8_t bearer, uint32_t count,
			      bool decipher, uint8_t *pdu, size_t size)
{
	int rc = pdcp_check(as, size);
	if (rc == 0 && decipher && as->eea == S3_LTE_EEA2) {
		rc = s3_lte_eea2(as->k_rrc_enc, count, bearer, S3_LTE_NAS_DIR_DL, pdu + pdcp_srb_header,
				 8 * (size - pdcp_srb_header), pdu + pdcp_srb_header);
	}
	size_t body = size - pdcp_mac_i;
	return rc ? rc : eia2_check(as->k_rrc_int, count, bearer, S3_LTE_NAS_DIR_DL, pdu, body, pdu + body);
}

uint32_t s3_lte_pdcp_count_estimate(uint32_t next, unsigned sn, unsigned sn_bits)
{
	uint32_t modulus = 1UL << sn_bits;
	uint32_t count = (next & ~(modulus - 1U)) | (sn & (modulus - 1U));
	if (count < next) count += modulus;
	return count;
}
