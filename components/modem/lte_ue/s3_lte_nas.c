/* SPDX-License-Identifier: AGPL-3.0-or-later */
#include "s3_lte_nas.h"

#include <errno.h>
#include <string.h>

uint8_t s3_lte_ue_band = 1;

enum {
	emm_discriminator = 0x07,
	protected_header = 6,	/* Security header type, MAC, sequence number. */
	auth_request_size = 36,
	auts_iei = 0x30,
	auts_size = 14,
	imeisv_request_iei = 0xc0,
	nonce_ue_iei = 0x55,
	nonce_mme_iei = 0x56,
	mobile_identity_iei = 0x23,
	imeisv_ie_size = 11,
	esm_discriminator = 0x02,
	apn_iei = 0x28,
	pco_iei = 0x27,
};

/* Parse a downlink EMM message (protected ones by inner type, unverified). Returns 0, -EBADMSG or
 * -EPROTONOSUPPORT (not EMM). */
static int nas_parse(const uint8_t *nas, size_t size, struct s3_lte_nas_dl *msg)
{
	*msg = (struct s3_lte_nas_dl){0};
	if (size < 2) return -EBADMSG;
	if ((nas[0] & 0x0fU) != emm_discriminator) return -EPROTONOSUPPORT;

	msg->security = nas[0] >> 4;
	const uint8_t *plain = nas;
	if (msg->security >= 1 && msg->security <= 4) {
		plain += protected_header;
		size = size > protected_header ? size - protected_header : 0;
		/* Types 2 and 4 cipher the inner message: report no type. */
		if (msg->security == 2 || msg->security == 4) return size ? 0 : -EBADMSG;
		if (size < 2 || plain[0] != emm_discriminator) return -EBADMSG;
	} else if (msg->security != 0) {
		return -EBADMSG;
	}
	msg->type = plain[1];

	switch (msg->type) {
	case S3_LTE_EMM_AUTHENTICATION_REQUEST:
		/* KSI and spare half octet, RAND (V), AUTN (LV). */
		if (size < auth_request_size || plain[19] != 16) return -EBADMSG;
		msg->ksi = plain[2] & 0x0fU;
		msg->rand = plain + 3;
		msg->autn = plain + 20;
		break;
	case S3_LTE_EMM_IDENTITY_REQUEST:
		if (size < 3) return -EBADMSG;
		break;
	case S3_LTE_EMM_SECURITY_MODE_COMMAND:
		/* Algorithms, NAS KSI, replayed UE security capabilities (LV, 2-5 octets), optional IEs. */
		if (size < 7 || plain[4] < 2 || plain[4] > 5 || size < 5U + plain[4]) return -EBADMSG;
		msg->eea = (plain[2] >> 4) & 0x07U;
		msg->eia = plain[2] & 0x07U;
		msg->smc_ksi = plain[3] & 0x0fU;
		msg->ue_caps = plain + 5;
		for (size_t at = 5U + plain[4]; at < size;) {
			uint8_t iei = plain[at];
			if ((iei & 0xf0U) == imeisv_request_iei) {
				msg->imeisv_request = iei & 0x07U;
				at++;
			} else if (iei & 0x80U) {
				at++;		/* Other type 1 IE. */
			} else if (iei == nonce_ue_iei || iei == nonce_mme_iei) {
				at += 5;	/* TV, four octets. */
			} else if (at + 1 < size) {
				at += 2U + plain[at + 1];	/* TLV: HashMME, additional capability. */
			} else {
				break;
			}
		}
		break;
	default:
		break;
	}
	return 0;
}

/* 07 53 <RES length> <RES>. */
static int auth_response(const uint8_t res[8], uint8_t *out, size_t capacity)
{
	if (capacity < 3 + 8) return -ENOSPC;
	out[0] = emm_discriminator;
	out[1] = S3_LTE_EMM_AUTHENTICATION_RESPONSE;
	out[2] = 8;
	memcpy(out + 3, res, 8);
	return 3 + 8;
}

/* 07 5c <cause> [30 0e <AUTS>], AUTS for cause 21 only. */
static int auth_failure(uint8_t cause, const uint8_t *auts, uint8_t *out)
{
	out[0] = emm_discriminator;
	out[1] = S3_LTE_EMM_AUTHENTICATION_FAILURE;
	out[2] = cause;
	if (!auts) return 3;
	out[3] = auts_iei;
	out[4] = auts_size;
	memcpy(out + 5, auts, auts_size);
	return 5 + auts_size;
}

/* Answer an unciphered Authentication Request with the SoftSIM: Response or Failure. response keeps RES/CK/IK (caller
 * wipes). Returns the UL NAS length, -ENOTSUP for other messages or -errno. */
static int answer_auth(const struct s3_softsim_profile *profile, struct s3_softsim_sequence *sequence,
		       struct s3_softsim_response *response, const struct s3_lte_nas_dl *msg, uint8_t *out, size_t capacity)
{
	/* Integrity of a protected request is not checked. */
	if (msg->type != S3_LTE_EMM_AUTHENTICATION_REQUEST) return -ENOTSUP;
	/* Fail before the SIM consumes the SQN, or a retry reads as a replay. */
	if (capacity < 5 + auts_size) return -ENOSPC;
	/* EPS needs the AMF separation bit (TS 33.401 6.1.1). */
	if (!(msg->autn[6] & 0x80U)) return auth_failure(S3_LTE_EMM_CAUSE_NON_EPS_AUTH, NULL, out);
	const int rc = s3_softsim_authenticate(profile, sequence, msg->rand, msg->autn, response);
	return rc == 0 ? auth_response(response->res, out, capacity) :
	       rc == -EAGAIN ? auth_failure(S3_LTE_EMM_CAUSE_SYNCH_FAILURE, response->auts, out) :
	       rc == -EACCES ? auth_failure(S3_LTE_EMM_CAUSE_MAC_FAILURE, NULL, out) : rc;
}

/* Mobile identity IE with the IMEISV (TS 24.008 10.5.1.4). */
static size_t imeisv_ie(uint8_t *out)
{
	static const char digits[] = S3_LTE_NAS_IMEISV;
	_Static_assert(sizeof(digits) == 17, "IMEISV needs 16 digits");
	out[0] = mobile_identity_iei;
	out[1] = imeisv_ie_size - 2;
	out[2] = (uint8_t)((digits[0] - '0') << 4 | 0x03U);
	for (unsigned i = 1; i < 16; i += 2) {
		unsigned high = i + 1 < 16 ? (unsigned)(digits[i + 1] - '0') : 0x0fU;
		out[3 + i / 2] = (uint8_t)(high << 4 | (unsigned)(digits[i] - '0'));
	}
	return imeisv_ie_size;
}

static int security_mode_reject(struct s3_lte_nas_dl *msg, uint8_t cause, uint8_t *out)
{
	out[0] = emm_discriminator;
	out[1] = S3_LTE_EMM_SECURITY_MODE_REJECT;
	out[2] = cause;
	msg->cause = cause;
	return 3;
}

/* Answer a Security Mode Command (TS 24.301 5.4.3): derive K_NASint/K_NASenc, verify the MAC, KSI and the replayed
 * capabilities. Success: context active, Security Mode Complete (header type 4); else a plain Security Mode Reject. */
static int security_mode(struct s3_lte_nas_sec *sec, const uint8_t *nas, size_t size,
			 struct s3_lte_nas_dl *msg, uint8_t *out, size_t capacity)
{
	if (capacity < protected_header + 2 + imeisv_ie_size) return -ENOSPC;
	msg->cause = 0;
	msg->integrity = S3_LTE_NAS_MAC_UNCHECKED;
	/* Integrity protected: type 3 (new context) or 1 (current context). */
	if ((msg->security != 3 && msg->security != 1) || size <= protected_header) {
		return security_mode_reject(msg, S3_LTE_EMM_CAUSE_SEC_MODE_REJECTED, out);
	}
	if (sec->state == S3_LTE_NAS_SEC_NONE || msg->smc_ksi != sec->ksi) {
		msg->integrity = S3_LTE_NAS_MAC_NO_CONTEXT;
		return security_mode_reject(msg, S3_LTE_EMM_CAUSE_SEC_MODE_REJECTED, out);
	}
	/* 128-EIA2 only, EEA0 or 128-EEA2, as advertised in the Attach Request. */
	if (msg->eia != S3_LTE_EIA2 || (msg->eea != S3_LTE_EEA0 && msg->eea != S3_LTE_EEA2) ||
	    !(sec->ue_eea & (0x80U >> msg->eea)) || !(sec->ue_eia & (0x80U >> msg->eia))) {
		return security_mode_reject(msg, S3_LTE_EMM_CAUSE_SEC_MODE_REJECTED, out);
	}

	uint8_t k_int[16], k_enc[16], mac[4];
	s3_lte_nas_key(sec->kasme, S3_LTE_ALG_NAS_INT, msg->eia, k_int);
	s3_lte_nas_key(sec->kasme, S3_LTE_ALG_NAS_ENC, msg->eea, k_enc);
	/* Type 3 takes a new context into use (DL COUNT from 0); type 1 continues the current one. */
	uint32_t count = s3_lte_nas_dl_count_estimate(
		msg->security == 3 || sec->state == S3_LTE_NAS_SEC_PENDING ? 0 : sec->dl_count,
		nas[5]);
	int rc = s3_lte_eia2(k_int, count, S3_LTE_NAS_BEARER, S3_LTE_NAS_DIR_DL, nas + 5,
			     8 * (size - 5), mac);
	uint8_t diff = 0;
	for (unsigned i = 0; i < 4; i++) diff |= mac[i] ^ nas[1 + i];
	if (rc == 0 && diff == 0) {
		msg->integrity = S3_LTE_NAS_MAC_OK;
		if (msg->ue_caps[0] != sec->ue_eea || msg->ue_caps[1] != sec->ue_eia) {
			rc = security_mode_reject(msg, S3_LTE_EMM_CAUSE_UE_SEC_CAP_MISMATCH, out);
		} else {
			memcpy(sec->k_int, k_int, sizeof(k_int));
			memcpy(sec->k_enc, k_enc, sizeof(k_enc));
			sec->eea = msg->eea;
			sec->eia = msg->eia;
			if (sec->state == S3_LTE_NAS_SEC_PENDING) {
				sec->ul_count = 0;
				sec->dl_count = 0;
			}
			sec->state = S3_LTE_NAS_SEC_ACTIVE;
			if (((count + 1U) & 0xffffffU) > sec->dl_count) sec->dl_count = (count + 1U) & 0xffffffU;
			uint8_t plain[2 + imeisv_ie_size];
			size_t n = 0;
			plain[n++] = emm_discriminator;
			plain[n++] = S3_LTE_EMM_SECURITY_MODE_COMPLETE;
			if (msg->imeisv_request == 1) n += imeisv_ie(plain + n);
			rc = s3_lte_nas_protect(sec, 4, plain, n, out, capacity);
		}
	} else if (rc == 0) {
		msg->integrity = S3_LTE_NAS_MAC_FAIL;
		rc = security_mode_reject(msg, S3_LTE_EMM_CAUSE_SEC_MODE_REJECTED, out);
	}
	wipe(k_int, sizeof(k_int));
	wipe(k_enc, sizeof(k_enc));
	return rc;
}

/* Plain ESM Information Response (TS 24.301 8.3.14) with the APN and a request for the DNS server. Returns its length. */
static int esm_information_response(uint8_t pti, uint8_t *out)
{
	static const char apn[] = S3_LTE_NAS_APN;
	/* PCO (TS 24.008 10.5.6.3): PPP config protocol, DNS server IPv4 request. */
	static const uint8_t pco_dns[] = {pco_iei, 4, 0x80, 0x00, 0x0d, 0x00};
	_Static_assert(6 + 3 + (sizeof(apn) > 1 ? 2 + sizeof(apn) : 0) + sizeof(pco_dns) <= S3_LTE_NAS_REPLY_BYTES,
		       "S3_LTE_NAS_APN too long for the SRB1 reply PDU");
	size_t n = 0;
	out[n++] = esm_discriminator; /* EPS bearer identity 0. */
	out[n++] = pti;
	out[n++] = S3_LTE_ESM_INFORMATION_RESPONSE;
	if (sizeof(apn) > 1) {	/* each dot-separated label behind its length (TS 23.003 9.1) */
		out[n++] = apn_iei;
		out[n++] = sizeof(apn);
		for (const char *c = apn; *c; c += *c == '.') {
			const size_t label = strcspn(c, ".");
			out[n++] = (uint8_t)label;
			memcpy(out + n, c, label);
			n += label;
			c += label;
		}
	}
	memcpy(out + n, pco_dns, sizeof(pco_dns));
	return (int)(n + sizeof(pco_dns));
}

/* Optional IE length at p (TS 24.007 11.2.4), 0 if it does not fit. */
static size_t optional_ie_size(const uint8_t *p, size_t left)
{
	uint8_t iei = p[0];
	size_t n;
	if (iei & 0x80U) {
		n = 1;					/* Type 1 (half octet IEI) or type 2. */
	} else if (iei == 0x32 || iei == 0x58 || iei == 0x13 || iei == 0x53 || iei == 0x17 ||
		   iei == 0x59) {
		n = iei == 0x13 ? 6 : 2;		/* TV: LLC SAPI, ESM cause, LAI, EMM cause, T3402, T3423 */
	} else if ((iei & 0xf0U) == 0x70) {
		n = left >= 3 ? 3U + ((size_t)p[1] << 8 | p[2]) : 0;	/* TLV-E */
	} else {
		n = left >= 2 ? 2U + p[1] : 0;		/* TLV */
	}
	return n <= left ? n : 0;
}

/* Protocol configuration options (TS 24.008 10.5.6.3): the IPv4 DNS server. */
static void pco_dns(const uint8_t *pco, size_t size, struct s3_lte_bearer *bearer)
{
	for (size_t at = 1; at + 3 <= size;) {
		unsigned id = (unsigned)pco[at] << 8 | pco[at + 1];
		size_t length = pco[at + 2];
		if (at + 3 + length > size) break;
		if (id == 0x000d && length == 4 && !(bearer->flags & S3_LTE_BEARER_DNS)) {
			memcpy(bearer->dns, pco + at + 3, 4);
			bearer->flags |= S3_LTE_BEARER_DNS;
		}
		at += 3 + length;
	}
}

/* Parse a plain Attach Accept and its Activate Default EPS Bearer Context Request into bearer.
 * Returns 0, -EBADMSG or -ENOTSUP. */
static int attach_accept(const uint8_t *nas, size_t size, struct s3_lte_bearer *bearer)
{
	if (size < 7 || nas[0] != emm_discriminator || nas[1] != S3_LTE_EMM_ATTACH_ACCEPT) return -EBADMSG;
	struct s3_lte_drb drb = bearer->drb;
	uint8_t keep = bearer->flags & S3_LTE_BEARER_SRB2;
	*bearer = (struct s3_lte_bearer){.drb = drb, .flags = keep};
	/* T3412 (V), TAI list (LV), ESM message container (LV-E). */
	size_t at = 4;
	at += 1U + nas[at];
	if (at + 2 > size) return -EBADMSG;
	size_t esm_size = (size_t)nas[at] << 8 | nas[at + 1];
	const uint8_t *esm = nas + at + 2;
	if (at + 2 + esm_size > size || esm_size < 3) return -EBADMSG;
	if ((esm[0] & 0x0fU) != esm_discriminator) return -EBADMSG;
	if (esm[2] != S3_LTE_ESM_ACTIVATE_DEFAULT_BEARER_REQUEST) return -ENOTSUP;
	bearer->ebi = esm[0] >> 4;
	bearer->pti = esm[1];
	/* EPS QoS (LV), APN (LV), PDN address (LV), then optional IEs. */
	size_t e = 3;
	if (e + 2 > esm_size || esm[e] == 0 || e + 1 + esm[e] > esm_size) return -EBADMSG;
	e += 1U + esm[e];
	if (e + 1 > esm_size || e + 1 + esm[e] > esm_size) return -EBADMSG;
	e += 1U + esm[e];
	if (e + 2 > esm_size || e + 1 + esm[e] > esm_size) return -EBADMSG;
	size_t pdn_length = esm[e];
	bearer->pdn_type = esm[e + 1] & 0x07U;
	/* IPv4 (5 octets) or IPv4v6 (IPv6 interface identifier, then IPv4). */
	if (bearer->pdn_type == 1 && pdn_length >= 5) {
		memcpy(bearer->ipv4, esm + e + 2, 4);
		bearer->flags |= S3_LTE_BEARER_IPV4;
	} else if (bearer->pdn_type == 3 && pdn_length >= 13) {
		memcpy(bearer->ipv4, esm + e + 10, 4);
		bearer->flags |= S3_LTE_BEARER_IPV4;
	}
	e += 1U + pdn_length;
	while (e < esm_size) {
		size_t n = optional_ie_size(esm + e, esm_size - e);
		if (n == 0) break;
		if (esm[e] == pco_iei && n > 3) pco_dns(esm + e + 2, n - 2, bearer);
		e += n;
	}
	bearer->flags |= S3_LTE_BEARER_ACCEPTED;
	return 0;
}

static int attach_complete(const struct s3_lte_bearer *bearer, uint8_t *out)
{
	out[0] = emm_discriminator;
	out[1] = 0x43; /* Attach Complete */
	out[2] = 0;
	out[3] = 3;    /* ESM message container: Activate Default EPS Bearer Context Accept */
	out[4] = (uint8_t)(bearer->ebi << 4 | esm_discriminator);
	out[5] = bearer->pti;
	out[6] = S3_LTE_ESM_ACTIVATE_DEFAULT_BEARER_ACCEPT;
	return 7;
}

int s3_lte_nas_answer_sec(const uint8_t *nas, size_t size,
			  const struct s3_softsim_profile *profile,
			  struct s3_softsim_sequence *sequence, struct s3_lte_nas_sec *sec,
			  struct s3_lte_bearer *bearer, struct s3_lte_nas_dl *msg, uint8_t *auth,
			  uint8_t *reply, size_t capacity)
{
	struct s3_softsim_response response = {0};
	int n = nas_parse(nas, size, msg);
	if (n) return n;

	/* Other protected messages: verify (and decipher), then handle as plain. */
	const uint8_t *body = nas;
	size_t body_size = size;
	bool deciphered = false;
	if (sec && msg->security >= 1 && msg->security <= 4 &&
	    msg->type != S3_LTE_EMM_SECURITY_MODE_COMMAND) {
		uint8_t security = msg->security;
		int plain = s3_lte_nas_unprotect(sec, nas, size, sec->plain, sizeof(sec->plain));
		uint8_t integrity = plain >= 0 ? S3_LTE_NAS_MAC_OK : plain == -EACCES ?
			S3_LTE_NAS_MAC_FAIL : plain == -EKEYREJECTED ? S3_LTE_NAS_MAC_NO_CONTEXT :
			S3_LTE_NAS_MAC_UNCHECKED;
		if (plain < 0) {
			msg->integrity = integrity;
			/* An integrity-only Authentication Request is processed without a valid context (TS 24.301 4.4.4.2). */
			if (msg->type != S3_LTE_EMM_AUTHENTICATION_REQUEST) return plain;
		} else {
			deciphered = true;
			body = sec->plain;
			body_size = (size_t)plain;
			n = nas_parse(body, body_size, msg);
			bool esm = n == -EPROTONOSUPPORT && body_size >= 3 &&
				   (body[0] & 0x0fU) == esm_discriminator;
			if (esm) {
				msg->type = body[2]; /* ESM message type. */
				n = -ENOTSUP;
			}
			msg->security = security;
			msg->integrity = integrity;
			if (esm && msg->type == S3_LTE_ESM_INFORMATION_REQUEST) {
				/* Same PTI, bearer 0, ciphered like the request; built in sec->plain. */
				n = esm_information_response(body[1], sec->plain);
				n = s3_lte_nas_protect(sec, 2, sec->plain, (size_t)n, reply, capacity);
				if (n > 0 && auth) *auth = S3_LTE_NAS_ESM_INFO_RESPONSE;
			} else if (n == 0 && msg->type == S3_LTE_EMM_ATTACH_ACCEPT) {
				n = bearer ? attach_accept(body, body_size, bearer) : -ENOTSUP;
				if (n == 0) n = attach_complete(bearer, sec->plain);
				if (n > 0) n = s3_lte_nas_protect(sec, 2, sec->plain, (size_t)n, reply, capacity);
				if (n > 0 && auth) *auth = S3_LTE_NAS_ATTACH_COMPLETE;
			} else if (n == 0 && msg->type == S3_LTE_EMM_ATTACH_REJECT) {
				msg->cause = body_size >= 3 ? body[2] : 0;
				n = 0;
			} else if (n == 0 && msg->type != S3_LTE_EMM_AUTHENTICATION_REQUEST) {
				n = -ENOTSUP;
			}
			if (n || msg->type != S3_LTE_EMM_AUTHENTICATION_REQUEST) goto out;
		}
	}

	if (msg->type == S3_LTE_EMM_ATTACH_REJECT && !deciphered) {
		msg->cause = size >= 3 ? nas[2] : 0;
		return 0;
	}

	if (msg->type == S3_LTE_EMM_SECURITY_MODE_COMMAND) {
		n = sec ? security_mode(sec, nas, size, msg, reply, capacity) : -ENOTSUP;
		if (n > 0 && auth) *auth = msg->cause ? S3_LTE_NAS_SMC_REJECT : S3_LTE_NAS_SMC_COMPLETE;
		goto out;
	}

	/* The same RAND again before the security mode (our answer was lost): the stored RES without the USIM, whose
	 * SQN check would fail, and K_ASME stays (TS 24.301 5.4.2.4). */
	static uint8_t last[16 + 8];
	if (msg->type == S3_LTE_EMM_AUTHENTICATION_REQUEST && sec && sec->state == S3_LTE_NAS_SEC_PENDING &&
	    sec->ksi == msg->ksi && msg->rand && !memcmp(msg->rand, last, 16)) {
		n = auth_response(last + 16, reply, capacity);
		if (n > 0 && auth) *auth = S3_LTE_NAS_AUTH_OK;
		goto out;
	}
	n = answer_auth(profile, sequence, &response, msg, reply, capacity);
	if (n > 0) {
		bool ok = reply[1] == S3_LTE_EMM_AUTHENTICATION_RESPONSE;
		if (auth) *auth = ok ? S3_LTE_NAS_AUTH_OK : reply[2];
		/* Keep K_ASME, never CK/IK: AUTN starts with SQN xor AK. */
		if (ok && sec) s3_lte_nas_sec_from_aka(sec, response.ck, response.ik, msg->autn, msg->ksi);
		if (ok) memcpy(last, msg->rand, 16), memcpy(last + 16, response.res, 8);
	}
	wipe(&response, sizeof(response));
out:
	if (deciphered) {
		wipe(sec->plain, sizeof(sec->plain));
		msg->rand = msg->autn = msg->ue_caps = NULL;
	}
	return n;
}

/* SRB1 session */

static uint8_t reply_kind(uint8_t auth)
{
	switch (auth) {
	case S3_LTE_NAS_AUTH_OK: return S3_LTE_REPLY_AUTH_RESPONSE;
	case S3_LTE_NAS_AUTH_MAC_FAIL:
	case S3_LTE_NAS_AUTH_SYNC_FAIL:
	case S3_LTE_NAS_AUTH_NON_EPS: return S3_LTE_REPLY_AUTH_FAILURE;
	case S3_LTE_NAS_SMC_COMPLETE: return S3_LTE_REPLY_NAS_SMC_COMPLETE;
	case S3_LTE_NAS_SMC_REJECT: return S3_LTE_REPLY_NAS_SMC_REJECT;
	case S3_LTE_NAS_ESM_INFO_RESPONSE: return S3_LTE_REPLY_ESM_INFO_RESPONSE;
	case S3_LTE_NAS_ATTACH_COMPLETE: return S3_LTE_REPLY_ATTACH_COMPLETE;
	default: return S3_LTE_REPLY_NONE;
	}
}

void s3_lte_srb1_session_start(struct s3_lte_srb1_session *s)
{
	s3_lte_nas_sec_clear(&s->nas);
	s3_lte_as_sec_clear(&s->as);
	wipe(&s->bearer, sizeof(s->bearer));
	wipe(&s->ded, sizeof(s->ded));
	wipe(s->followup, sizeof(s->followup));
	wipe(s->nas_pdu, sizeof(s->nas_pdu));
	s->dl_count = 0;
	s->ul_count[0] = 1; /* SN 0: RRCConnectionSetupComplete */
	s->ul_count[1] = 0;
	s->followup_kind = s->followup_srb = s->followup_size = 0;
}

/* SRB PDCP PDU at the SRB's next UL COUNT, protected (and ciphered) when AS security is on. */
static int srb_pdu(struct s3_lte_srb1_session *s, unsigned srb, const uint8_t *rrc, size_t n,
		   bool cipher, uint8_t *out, size_t capacity)
{
	if (n == 0 || n + 5 > 0xff) return -EINVAL;
	if (capacity < n + 5) return -ENOSPC;
	uint32_t count = s->ul_count[srb - 1];
	out[0] = (uint8_t)(count & 31U);
	memmove(out + 1, rrc, n);
	memset(out + 1 + n, 0, 4);
	if (s->as.state != S3_LTE_AS_SEC_NONE) {	/* ended: refused there */
		int rc = s3_lte_pdcp_srb_protect(&s->as, (uint8_t)(srb - 1), count,
						 cipher && s->as.ul_cipher, out, n + 5);
		if (rc) {
			wipe(out, n + 5);
			return rc;
		}
	}
	s->ul_count[srb - 1] = count + 1U;
	return (int)(n + 5);
}

int s3_lte_rrc_ul_information_transfer(const uint8_t *nas, size_t size, uint8_t *out, size_t capacity)
{
	size_t pos = 0;
	if (size > 127 || size + 3 > capacity) return -ENOSPC;
	memset(out, 0, size + 3);
	/* c1, ulInformationTransfer, criticalExtensions c1, r8, no nonCriticalExtension, dedicatedInfoNAS: 11 bits; length. */
	write_bits(out, &pos, S3_LTE_RRC_UL_INFORMATION_TRANSFER << 6, 11);
	write_bits(out, &pos, size, 8);
	for (size_t i = 0; i < size; i++) write_bits(out, &pos, nas[i], 8);
	return (int)size + 3;
}

/* ULInformationTransfer: SRB2 once set up (TS 36.331 5.6.2.2) if possible, else SRB1. */
static int ul_nas(struct s3_lte_srb1_session *s, const uint8_t *nas, size_t size,
		  uint8_t *srb, uint8_t *out, size_t capacity)
{
	uint8_t rrc[S3_LTE_NAS_REPLY_BYTES + 4];
	int n = s3_lte_rrc_ul_information_transfer(nas, size, rrc, sizeof(rrc));
	if (n < 0) return n;
	*srb = (s->bearer.flags & S3_LTE_BEARER_SRB2) && s->srb2_tx ? 2 : 1;
	n = srb_pdu(s, *srb, rrc, (size_t)n, true, out, capacity);
	wipe(rrc, sizeof(rrc));
	return n;
}

static unsigned peek_bits(const uint8_t *bytes, size_t bit, unsigned count)
{
	unsigned value = 0;
	for (unsigned i = 0; i < count; i++, bit++) value = value << 1 | ((bytes[bit / 8] >> (7 - bit % 8)) & 1U);
	return value;
}

/* With measConfig/mobilityControlInfo ahead, find the NAS list by its first PDU's verifying NAS MAC. */
static void reconfig_find_nas(struct s3_lte_srb1_session *s, const uint8_t *rrc, size_t size,
			      struct s3_lte_rrc_reconfig *rc)
{
	enum { header_bits = 17 };
	size_t bits = 8 * size;
	for (size_t bit = header_bits + 4; bit + 8 + 8 * 7 <= bits; bit++) {
		unsigned first = peek_bits(rrc, bit, 8);
		size_t length = first, data = bit + 8;
		if (first & 0x80U) {
			if ((first & 0x40U) || bit + 16 > bits) continue;
			length = peek_bits(rrc, bit, 16) & 0x3fffU;
			data = bit + 16;
		}
		if (length < 7 || length > sizeof(s->nas_pdu) || data + 8 * length > bits) continue;
		unsigned header = peek_bits(rrc, data, 8);
		if (header != 0x27 && header != 0x17) continue;
		int n = s3_lte_uper_octets(rrc, size, bit, s->nas_pdu, sizeof(s->nas_pdu));
		if (n > 0 && s3_lte_nas_verify(&s->nas, s->nas_pdu, (size_t)n) == 0 &&
		    s3_lte_rrc_reconfig_nas_at(rrc, size, bit, rc) == 0) {
			return;
		}
	}
	rc->nas_count = 0;
}

static int rrc_security_mode(struct s3_lte_srb1_session *s, uint8_t *pdcp, size_t size,
			     uint32_t count, struct s3_lte_srb1_event *ev, uint8_t *out,
			     size_t capacity)
{
	struct s3_lte_rrc_smc smc;
	int rc = s3_lte_rrc_security_mode_command(pdcp + 1, size - 5, &smc);
	if (rc) return rc;
	bool ok = s->as.state == S3_LTE_AS_SEC_ACTIVE; /* A repeat: verified above. */
	if (!ok && s->nas.state == S3_LTE_NAS_SEC_ACTIVE && smc.eia == S3_LTE_EIA2 &&
	    (smc.eea == S3_LTE_EEA0 || smc.eea == S3_LTE_EEA2)) {
		/* K_eNB uses the UL NAS COUNT the MME chose: try the newest first; MAC-I tells which. */
		uint32_t next = s->nas.ul_count;
		for (unsigned tries = 0; tries < 4 && next > 0 && !ok; tries++) {
			uint32_t candidate = --next;
			s3_lte_as_sec_derive(&s->as, s->nas.kasme, candidate, smc.eea, smc.eia);
			s->as.state = S3_LTE_AS_SEC_ACTIVE;
			ok = s3_lte_pdcp_srb_unprotect(&s->as, S3_LTE_SRB1_BEARER, count, false, pdcp,
						       size) == 0;
			if (!ok) s3_lte_as_sec_clear(&s->as);
		}
	}
	uint8_t rrc_reply[2];
	(void)s3_lte_rrc_ul_simple(ok ? S3_LTE_RRC_UL_SECURITY_MODE_COMPLETE :
				   S3_LTE_RRC_UL_SECURITY_MODE_FAILURE, smc.transaction, rrc_reply,
				   sizeof(rrc_reply));
	if (!ok) s3_lte_as_sec_clear(&s->as); /* Failure: sent as before the SMC. */
	int n = srb_pdu(s, 1, rrc_reply, sizeof(rrc_reply), false, out, capacity);
	if (n > 0) {
		ev->reply = ok ? S3_LTE_REPLY_RRC_SMC_COMPLETE : S3_LTE_REPLY_RRC_SMC_FAILURE;
		/* Ciphering for all later messages both ways (TS 36.331 5.3.4.3). */
		if (ok) s->as.dl_cipher = s->as.ul_cipher = s->as.eea == S3_LTE_EEA2;
	}
	return n;
}

static int rrc_reconfiguration(struct s3_lte_srb1_session *s,
			       const struct s3_softsim_profile *profile,
			       struct s3_softsim_sequence *sequence, const uint8_t *rrc,
			       size_t rrc_size, struct s3_lte_srb1_event *ev,
			       struct s3_lte_nas_dl *msg, uint8_t *auth, uint8_t *out,
			       size_t capacity)
{
	struct s3_lte_rrc_reconfig rc;
	int ret = s3_lte_rrc_reconfiguration(rrc, rrc_size, &rc);
	if (ret) return ret;
	if ((rc.present & S3_LTE_RECONF_NAS) && !rc.nas_count) reconfig_find_nas(s, rrc, rrc_size, &rc);
	ev->nas = rc.nas_count;
	if (rc.rrcd_bit) {
		struct s3_lte_rrc_rrcd rrcd;
		if (s3_lte_rrc_radio_resource_config(rrc, rrc_size, rc.rrcd_bit, &rrcd) == 0) {
			if (rrcd.srb2) s->bearer.flags |= S3_LTE_BEARER_SRB2;
			if (rrcd.ded.n) {	/* SR and CQI: used in hold mode only (lte_ue_session.c rach_sr) */
				struct s3_lte_ded *d = &s->ded;
				d->n += d->n < UINT8_MAX;
				if (rrcd.ded.aperiodic) d->aperiodic = rrcd.ded.aperiodic;
				if (rrcd.ded.beta) d->beta = rrcd.ded.beta;
				if (rrcd.ded.sr) {
					d->sr = 1;
					d->sr_resource = rrcd.ded.sr_resource;
					d->sr_index = rrcd.ded.sr_index;
				}
				if (rrcd.ded.cqi) {
					d->cqi = 1;
					d->ri = rrcd.ded.ri;
					d->cqi_resource = rrcd.ded.cqi_resource;
					d->cqi_pmi_index = rrcd.ded.cqi_pmi_index;
					d->ri_index = rrcd.ded.ri_index;
				}
			}
			if (rrcd.drb.parsed) s->bearer.drb = rrcd.drb;
		}
	}
	uint8_t complete[2];
	(void)s3_lte_rrc_ul_simple(S3_LTE_RRC_UL_RECONFIGURATION_COMPLETE, rc.transaction, complete,
				   sizeof(complete));
	int n = srb_pdu(s, 1, complete, sizeof(complete), true, out, capacity);
	if (n <= 0) return n;
	ev->reply = S3_LTE_REPLY_RECONFIG_COMPLETE;
	if (!rc.nas_count) return n;

	int length = s3_lte_uper_octets(rrc, rrc_size, rc.nas_bit, s->nas_pdu, sizeof(s->nas_pdu));
	if (length <= 0) return n;
	uint8_t reply[S3_LTE_NAS_REPLY_BYTES], code = 0xff;
	int m = s3_lte_nas_answer_sec(s->nas_pdu, (size_t)length, profile, sequence, &s->nas,
				      &s->bearer, msg, &code, reply, sizeof(reply));
	if (auth) *auth = code;
	if (m > 0) {
		m = ul_nas(s, reply, (size_t)m, &s->followup_srb, s->followup, sizeof(s->followup));
		if (m > 0) {
			s->followup_size = (uint8_t)m;
			s->followup_kind = reply_kind(code);
			ev->followup = s->followup_kind;
		}
	}
	wipe(reply, sizeof(reply));
	return n;
}

int s3_lte_srb1_answer(struct s3_lte_srb1_session *s, const struct s3_softsim_profile *profile,
		       struct s3_softsim_sequence *sequence, uint8_t *pdcp, size_t size,
		       struct s3_lte_srb1_event *ev, struct s3_lte_nas_dl *msg, uint8_t *auth,
		       uint8_t *out, size_t capacity)
{
	*ev = (struct s3_lte_srb1_event){.rrc = -1, .srb = 1};
	*msg = (struct s3_lte_nas_dl){0};
	if (size < 6 || size > 0xffff) {
		ev->rrc = -EBADMSG;
		return -EBADMSG;
	}
	uint32_t count = s3_lte_pdcp_count_estimate(s->dl_count, pdcp[0] & 31U, 5);
	if (s->as.state != S3_LTE_AS_SEC_NONE) {
		int rc = s3_lte_pdcp_srb_unprotect(&s->as, S3_LTE_SRB1_BEARER, count, s->as.dl_cipher,
						   pdcp, size);
		if (rc) return rc;
	}
	const uint8_t *rrc = pdcp + 1;
	size_t rrc_size = size - 5;
	struct s3_lte_rrc_dl header;
	int nas = s3_lte_rrc_dl_dcch(rrc, rrc_size, &header, s->nas_pdu, sizeof(s->nas_pdu));
	if (nas == -EBADMSG || nas == -EINVAL) {
		ev->rrc = (int8_t)nas;
		return nas;
	}
	ev->rrc = (int8_t)header.message;
	s->dl_count = count + 1U;

	int n;
	uint8_t code = 0xff;
	switch (header.message) {
	case S3_LTE_RRC_DL_INFORMATION_TRANSFER: {
		if (nas <= 0) {
			n = nas;
			break;
		}
		uint8_t reply[S3_LTE_NAS_REPLY_BYTES];
		ev->nas = 1;
		n = s3_lte_nas_answer_sec(s->nas_pdu, (size_t)nas, profile, sequence, &s->nas,
					  &s->bearer, msg, &code, reply, sizeof(reply));
		if (n > 0) {
			ev->reply = reply_kind(code);
			n = ul_nas(s, reply, (size_t)n, &ev->srb, out, capacity);
		}
		wipe(reply, sizeof(reply));
		break;
	}
	case S3_LTE_RRC_DL_SECURITY_MODE_COMMAND:
		n = rrc_security_mode(s, pdcp, size, count, ev, out, capacity);
		break;
	case S3_LTE_RRC_DL_UE_CAPABILITY_ENQUIRY: {
		uint8_t transaction, rats, rrc_reply[24];
		n = s3_lte_rrc_ue_capability_enquiry(rrc, rrc_size, &transaction, &rats);
		if (n) break;
		n = s3_lte_rrc_ue_capability_information(transaction, s3_lte_ue_band, rats & 1U,
							 rrc_reply, sizeof(rrc_reply));
		if (n > 0) n = srb_pdu(s, 1, rrc_reply, (size_t)n, true, out, capacity);
		if (n > 0) ev->reply = S3_LTE_REPLY_UE_CAPABILITY;
		break;
	}
	case S3_LTE_RRC_DL_CONNECTION_RECONFIGURATION:
		n = rrc_reconfiguration(s, profile, sequence, rrc, rrc_size, ev, msg, &code, out,
					capacity);
		break;
	case S3_LTE_RRC_DL_CONNECTION_RELEASE:
		s3_lte_as_sec_clear(&s->as);
		s->as.state = S3_LTE_AS_SEC_ENDED;
		n = 0;
		break;
	default:
		n = -ENOTSUP;
		break;
	}
	if (auth && code != 0xff) *auth = code;
	wipe(s->nas_pdu, sizeof(s->nas_pdu));
	if (n <= 0) ev->reply = S3_LTE_REPLY_NONE;
	return n;
}

int s3_lte_srb1_followup(struct s3_lte_srb1_session *s, struct s3_lte_srb1_event *ev,
			 uint8_t *out, size_t capacity)
{
	*ev = (struct s3_lte_srb1_event){.rrc = -1, .srb = 1};
	if (!s->followup_size) return 0;
	if (capacity < s->followup_size) return -ENOSPC;
	int n = s->followup_size;
	memcpy(out, s->followup, (size_t)n);
	ev->reply = s->followup_kind;
	ev->srb = s->followup_srb;
	wipe(s->followup, sizeof(s->followup));
	s->followup_size = s->followup_kind = 0;
	return n;
}
