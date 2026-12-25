/* SPDX-License-Identifier: AGPL-3.0-or-later */

#include "s3_lte_nas.h"

#include <ctype.h>
#include <errno.h>
#include <string.h>

#include <onomondo/utils/ss_profile.h>

#pragma push_macro("__must_check")
#undef __must_check
#include "milenage/milenage_usim.h"
#include "crypto/aes.h"
#include "crypto/aes_wrap.h"
#pragma pop_macro("__must_check")
#include "uicc/utils.h"

static size_t hex2bin(const char *hex, size_t hexlen, uint8_t *buf, size_t buflen)
{
	if (hexlen % 2 != 0 || buflen < hexlen / 2) return 0;
	for (size_t i = 0; i < hexlen; i++) {
		char c = hex[i];
		uint8_t v;

		if (c >= '0' && c <= '9') {
			v = (uint8_t)(c - '0');
		} else if (c >= 'a' && c <= 'f') {
			v = (uint8_t)(c - 'a' + 10);
		} else if (c >= 'A' && c <= 'F') {
			v = (uint8_t)(c - 'A' + 10);
		} else {
			return 0;
		}
		buf[i / 2] = (uint8_t)(i % 2 ? (buf[i / 2] << 4) | v : v);
	}
	return hexlen / 2;
}

/* Check framing and the required LTE records before decoding. */
static int check_profile_tlv(const char *hex, size_t len)
{
	const unsigned int required = (1U << (KI_TAG - IMSI_TAG + 1)) - 1U;
	unsigned int seen = 0;

	if (len > UINT16_MAX || len % 2 != 0) return -EINVAL;
	for (size_t i = 0; i < len; i++) {
		if (!isxdigit((unsigned char)hex[i])) return -EINVAL;
	}

	for (size_t offset = 0; offset < len;) {
		uint8_t header[2];

		if (len - offset < 4 || hex2bin(hex + offset, 4, header, sizeof(header)) != 2) return -EINVAL;
		uint8_t tag = header[0];
		uint8_t count = header[1];

		offset += 4 + count;
		if (offset > len || count % 2 != 0) return -EINVAL;
		if ((tag == CRC32_TAG || tag == END_TAG) && offset != len) return -EINVAL;
		if (tag == END_TAG && count != 0) return -EINVAL;
		if (tag >= IMSI_TAG && tag <= KI_TAG) {
			unsigned int field = 1U << (tag - IMSI_TAG);

			if (seen & field) return -EINVAL;
			seen |= field;
		}
	}

	return seen == required ? 0 : -EINVAL;
}

static int decode_bcd_digits(const uint8_t *data, size_t first, size_t count, char *text)
{
	for (size_t i = 0; i < count; i++) {
		size_t nibble = first + i;
		uint8_t digit = (data[nibble / 2] >> ((nibble % 2) * 4)) & 0xf;

		if (digit > 9) return -EINVAL;
		text[i] = '0' + digit;
	}
	text[count] = '\0';
	return 0;
}

static int decode_identity(const struct ss_profile *decoded, struct s3_softsim_profile *profile)
{
	uint8_t imsi[IMSI_LEN / 2];
	uint8_t iccid[ICCID_LEN / 2];

	if (hex2bin((const char *)decoded->_3F00_7ff0_6f07, IMSI_LEN, imsi, sizeof(imsi)) !=
		    sizeof(imsi) ||
	    hex2bin((const char *)decoded->_3F00_2FE2, ICCID_LEN, iccid, sizeof(iccid)) !=
		    sizeof(iccid)) {
		return -EINVAL;
	}
	if (imsi[0] < 4 || imsi[0] >= sizeof(imsi) || (imsi[1] & 0x7) != 1) return -EINVAL;
	size_t imsi_len = imsi[0] * 2 - ((imsi[1] & 8) ? 1 : 2);
	size_t iccid_len = ICCID_LEN - ((iccid[sizeof(iccid) - 1] >> 4) == 0xf);
	int rc = decode_bcd_digits(imsi, 3, imsi_len, profile->imsi);

	if (rc == 0) rc = decode_bcd_digits(iccid, 0, iccid_len, profile->iccid);
	return rc;
}

int s3_softsim_decode(const char *hex, size_t len, struct s3_softsim_profile *profile)
{
	struct ss_profile decoded;

	s3_softsim_profile_clear(profile);
	if (check_profile_tlv(hex, len) != 0 || ss_profile_from_string(len, hex, &decoded) != 0) return -EINVAL;

	int rc = decode_identity(&decoded, profile);

	if (rc == 0 && hex2bin((const char *)&decoded._3F00_A001[KEY_SIZE], KEY_SIZE,
			       profile->opc, sizeof(profile->opc)) == sizeof(profile->opc)) {
		memcpy(profile->key, decoded.k, sizeof(profile->key));
	} else {
		s3_softsim_profile_clear(profile);
		rc = -EINVAL;
	}
	ss_profile_wipe(&decoded);
	return rc;
}

void s3_softsim_profile_clear(struct s3_softsim_profile *profile)
{
	ss_memzero(profile, sizeof(*profile));
}

int s3_softsim_authenticate(const struct s3_softsim_profile *profile,
			   struct s3_softsim_sequence *sequence, const uint8_t rand[16],
			   const uint8_t autn[16], struct s3_softsim_response *response)
{
	struct milenage_key_data keys = {0};
	struct milenage_seq_data state = {.delta = 1ULL << 28};
	struct milenage_result result = {0};
	int rc;

	_Static_assert(sizeof(sequence->slots) == sizeof(state.seq), "SQN slots");
	ss_memzero(response, sizeof(*response));
	memcpy(keys.k, profile->key, sizeof(keys.k));
	memcpy(keys.opc, profile->opc, sizeof(keys.opc));
	memcpy(state.seq, sequence->slots, sizeof(state.seq));

	switch (milenage_usim_check(&keys, &state, &result, rand, autn)) {
	case 0:
		memcpy(sequence->slots, state.seq, sizeof(state.seq));
		memcpy(response->res, result.res, sizeof(response->res));
		memcpy(response->ck, result.ck, sizeof(response->ck));
		memcpy(response->ik, result.ik, sizeof(response->ik));
		rc = 0;
		break;
	case -2:
		memcpy(response->auts, result.auts, sizeof(response->auts));
		rc = -EAGAIN;
		break;
	case -3:
		rc = -EACCES;
		break;
	default:
		rc = -EIO;
		break;
	}

	ss_memzero(&keys, sizeof(keys));
	ss_memzero(&result, sizeof(result));
	return rc;
}

void ss_memzero(void *ptr, size_t len)
{
	volatile uint8_t *byte = ptr;

	while (len--) *byte++ = 0;
}

/* Software AES for Milenage and NAS/AS security. */
int aes_128_encrypt_block(const uint8_t *key, const uint8_t *input, uint8_t *output)
{
	void *ctx = aes_encrypt_init(key, 16);

	if (!ctx) return -ENOMEM;
	aes_encrypt(ctx, input, output);
	aes_encrypt_deinit(ctx);
	return 0;
}
