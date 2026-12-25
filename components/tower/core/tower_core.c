/* SPDX-License-Identifier: AGPL-3.0-or-later */
#include "tower_core.h"
#include "s3_lte_sec.h"

#include <errno.h>
#include <string.h>

#pragma push_macro("__must_check")
#undef __must_check
#include "milenage/milenage.h"
#pragma pop_macro("__must_check")

enum {
	emm_pd = 0x07,			/* Plain NAS, EPS mobility management. */
	attach_request = 0x41,
	auth_request = 0x52,
	auth_response = 0x53,
	auth_failure = 0x5c,
	auts_iei = 0x30,
	auts_size = 14,
	mobile_identity_imsi = 0x01,	/* Type of identity, low 3 bits of the first octet. */
	emm_cause_synch_failure = 21,
	milenage_ind_len = 5,		/* SQN = SEQ << 5 | IND (32 slots); matches milenage_usim. */
	auth_request_size = 36,
};

/* Decode the BCD digits of an EPS mobile identity (first nibble is the type) into text. */
static int decode_imsi(const uint8_t *id, size_t len, char *imsi, size_t cap)
{
	if (len < 1 || cap < 16) return -EBADMSG;
	bool odd = id[0] & 0x08U;
	size_t digits = len * 2 - 1 - (odd ? 0 : 1);
	if (digits == 0 || digits > 15) return -EBADMSG;
	imsi[0] = '0' + (id[0] >> 4);
	for (size_t i = 1; i < digits; i++) {
		uint8_t nibble = (i & 1) ? (id[1 + (i - 1) / 2] & 0x0fU)
					 : (id[1 + (i - 1) / 2] >> 4);
		if (nibble > 9) return -EBADMSG;
		imsi[i] = '0' + nibble;
	}
	imsi[digits] = '\0';
	return 0;
}

int tower_emm_parse_attach(const uint8_t *nas, size_t size, struct tower_attach *out)
{
	if (!nas || !out) return -EINVAL;
	memset(out, 0, sizeof(*out));
	if (size < 4) return -EBADMSG;	/* [3] (EPS mobile identity length) is read below. */
	if (nas[0] != emm_pd) return -EPROTONOSUPPORT;	/* Plain EMM only. */
	if (nas[1] != attach_request) return -EPROTONOSUPPORT;

	/* [2] EPS attach type + NAS KSI; [3] EPS mobile identity (LV). */
	size_t id_len = nas[3];
	if (id_len < 1 || (size_t)4 + id_len > size) return -EBADMSG;
	const uint8_t *id = nas + 4;
	if ((id[0] & 0x07U) == mobile_identity_imsi) {
		if (decode_imsi(id, id_len, out->imsi, sizeof(out->imsi)) != 0) return -EBADMSG;
		out->imsi_identity = true;
	}

	/* UE network capability (LV) follows the mobile identity. */
	size_t cap_at = 4 + id_len;
	if (cap_at + 1 >= size) return -EBADMSG;
	size_t cap_len = nas[cap_at];
	if (cap_len < 2 || cap_at + 1 + cap_len > size) return -EBADMSG;
	out->eea = nas[cap_at + 1];
	out->eia = nas[cap_at + 2];
	return 0;
}

int tower_plmn(const char *imsi, uint8_t plmn[3])
{
	if (strncmp(imsi, "001", 3) != 0 && strncmp(imsi, "999", 3) != 0) return -EACCES;
	if (imsi[3] < '0' || imsi[3] > '9' || imsi[4] < '0' || imsi[4] > '9') return -EACCES;
	plmn[0] = (uint8_t)((imsi[1] & 15) << 4 | (imsi[0] & 15));
	plmn[1] = (uint8_t)(0xf0 | (imsi[2] & 15));
	plmn[2] = (uint8_t)((imsi[4] & 15) << 4 | (imsi[3] & 15));
	return 0;
}

bool tower_sub_match(const struct tower_sub *sub, const struct tower_attach *att)
{
	if (!sub || !att || !att->imsi_identity) return false;
	/* Constant-time over the fixed IMSI field: no early out on the first wrong digit. */
	uint8_t diff = 0;
	for (size_t i = 0; i < sizeof(sub->imsi); i++)
		diff |= (uint8_t)(sub->imsi[i] ^ att->imsi[i]);
	return diff == 0;
}

static void store_sqn48(uint8_t out[6], uint64_t sqn)
{
	for (int i = 5; i >= 0; i--) { out[i] = (uint8_t)sqn; sqn >>= 8; }
}

static uint64_t load_sqn48(const uint8_t in[6])
{
	uint64_t v = 0;
	for (int i = 0; i < 6; i++) v = (v << 8) | in[i];
	return v;
}

int tower_hss_vector(struct tower_sub *sub, uint8_t ksi, const uint8_t rand16[16],
		     const uint8_t sn_id[3], struct tower_av *av)
{
	if (!sub || !rand16 || !sn_id || !av) return -EINVAL;
	uint8_t sqn[6], ik[16], ck[16];
	size_t res_len = sizeof(av->xres);

	memset(av, 0, sizeof(*av));
	store_sqn48(sqn, sub->sqn);
	memcpy(av->rand, rand16, 16);
	/* HSS vector: AUTN = (SQN ^ AK) || AMF || MAC, XRES, CK, IK. */
	milenage_generate(sub->opc, sub->amf, sub->key, sqn, rand16, av->autn, ik, ck,
			  av->xres, &res_len);
	if (res_len != sizeof(av->xres)) { wipe(ik, 16); wipe(ck, 16); return -EIO; }

	/* K_ASME (TS 33.401 A.2); SQN ^ AK is the first six AUTN octets. */
	s3_lte_kasme(ck, ik, sn_id, av->autn, av->kasme);
	av->ksi = ksi & 0x07U;
	wipe(ik, 16);
	wipe(ck, 16);
	wipe(sqn, sizeof(sqn));
	sub->sqn++;	/* IND cycles 0..31, SEQ increments on wrap: strictly rising per slot. */
	return 0;
}

int tower_emm_auth_request(const struct tower_av *av, uint8_t *out, size_t capacity)
{
	if (!av || !out) return -EINVAL;
	if (capacity < auth_request_size) return -ENOSPC;
	out[0] = emm_pd;
	out[1] = auth_request;
	out[2] = av->ksi & 0x07U;	/* NAS KSI, spare half octet 0. */
	memcpy(out + 3, av->rand, 16);
	out[19] = 16;			/* AUTN (LV). */
	memcpy(out + 20, av->autn, 16);
	return auth_request_size;
}

int tower_emm_verify_auth_response(const struct tower_av *av, const uint8_t *nas, size_t size)
{
	if (!av || !nas) return -EINVAL;
	if (size < 3 || nas[0] != emm_pd || nas[1] != auth_response) return -EBADMSG;
	size_t res_len = nas[2];
	if (res_len != sizeof(av->xres) || 3 + res_len > size) return -EBADMSG;
	uint8_t diff = 0;
	for (size_t i = 0; i < sizeof(av->xres); i++)
		diff |= (uint8_t)(av->xres[i] ^ nas[3 + i]);
	return diff == 0 ? 1 : 0;
}

int tower_emm_auth_failure(struct tower_sub *sub, const struct tower_av *av,
			   const uint8_t *nas, size_t size, uint8_t *cause)
{
	if (!sub || !av || !nas || !cause) return -EINVAL;
	if (size < 3 || nas[0] != emm_pd || nas[1] != auth_failure) return -EBADMSG;
	*cause = nas[2];
	if (*cause != emm_cause_synch_failure) return 0;	/* Reject the attach. */
	/* AUTS IE (30 0e <14 bytes>). */
	if (size < 3 + 2 + auts_size || nas[3] != auts_iei || nas[4] != auts_size) return -EBADMSG;

	uint8_t sqn_ms[6];
	if (milenage_auts(sub->opc, sub->key, av->rand, nas + 5, sqn_ms) != 0) return -EBADMSG;
	/* Jump ahead of the UE's highest SEQ, IND back to 0. */
	uint64_t seq = load_sqn48(sqn_ms) >> milenage_ind_len;
	sub->sqn = (seq + 1) << milenage_ind_len;
	wipe(sqn_ms, sizeof(sqn_ms));
	return 1;
}
