/* SPDX-License-Identifier: AGPL-3.0-or-later */
#ifndef S3_LTE_NAS_H_
#define S3_LTE_NAS_H_

/* EPS mobility management (TS 24.301) for the attach, and its uplink SRB1 framing. */

#include "s3_lte_dl.h"
#include "s3_lte_sec.h"

/* The soft SIM: profile, provisioning, attach request and authentication (s3_softsim.c,
 * s3_softsim_provision.c). */

struct s3_softsim_profile {
	char imsi[16];
	char iccid[21];
	uint8_t key[16];
	uint8_t opc[16];
};

struct s3_softsim_sequence {
	uint64_t slots[32];
};

struct s3_softsim_response {
	uint8_t res[8];
	uint8_t ck[16];
	uint8_t ik[16];
	uint8_t auts[14];
};

/* Accepts the hex TLV from softsim next. Clears profile on failure. */
int s3_softsim_decode(const char *hex, size_t len, struct s3_softsim_profile *profile);
void s3_softsim_profile_clear(struct s3_softsim_profile *profile);

/* SIM state (s3_softsim_provision.c). Install: hex TLV (even length, at most S3_SOFTSIM_HEX_MAX) becomes the
 * profile with fresh SQN state and session; -EINVAL keeps the old one. Clear: empties all. */
#define S3_SOFTSIM_HEX_MAX 512
int s3_softsim_install(const char *hex, size_t len);
/* The same for a decoded profile. */
void s3_softsim_set(const struct s3_softsim_profile *profile);
bool s3_softsim_loaded(void);
void s3_softsim_clear(void);

/* Build the initial SRB1 message from the loaded profile (pdn_pco: see s3_lte_attach_request). */
int s3_softsim_prepare_attach(uint8_t transaction, bool pdn_pco, uint8_t *out, size_t capacity);

/* Serialized per sequence state; the updated state is persisted before a response is released.
 * Returns 0 with RES/CK/IK, -EAGAIN with AUTS, -EACCES on MAC mismatch, -EIO on crypto failure. */
int s3_softsim_authenticate(const struct s3_softsim_profile *profile,
			   struct s3_softsim_sequence *sequence, const uint8_t rand[16],
			   const uint8_t autn[16], struct s3_softsim_response *response);

/* EMM message types (TS 24.301 table 9.8.1). */
enum s3_lte_emm_type {
	S3_LTE_EMM_ATTACH_ACCEPT = 0x42,
	S3_LTE_EMM_ATTACH_REJECT = 0x44,
	S3_LTE_EMM_AUTHENTICATION_REQUEST = 0x52,
	S3_LTE_EMM_AUTHENTICATION_RESPONSE = 0x53,
	S3_LTE_EMM_AUTHENTICATION_REJECT = 0x54,
	S3_LTE_EMM_IDENTITY_REQUEST = 0x55,
	S3_LTE_EMM_AUTHENTICATION_FAILURE = 0x5c,
	S3_LTE_EMM_SECURITY_MODE_COMMAND = 0x5d,
	S3_LTE_EMM_SECURITY_MODE_COMPLETE = 0x5e,
	S3_LTE_EMM_SECURITY_MODE_REJECT = 0x5f,
	S3_LTE_EMM_INFORMATION = 0x61,
};

/* ESM message types (TS 24.301 table 9.8.2). */
enum s3_lte_esm_type {
	S3_LTE_ESM_ACTIVATE_DEFAULT_BEARER_REQUEST = 0xc1,
	S3_LTE_ESM_ACTIVATE_DEFAULT_BEARER_ACCEPT = 0xc2,
	S3_LTE_ESM_PDN_CONNECTIVITY_REJECT = 0xd1,
	S3_LTE_ESM_INFORMATION_REQUEST = 0xd9,
	S3_LTE_ESM_INFORMATION_RESPONSE = 0xda,
};

/* Largest UL NAS message in the 40-byte SRB1 reply: PDCP 1 + ULInformationTransfer (19 + 8n bits) + MAC-I 4. */
enum { S3_LTE_NAS_REPLY_BYTES = 32 };

/* APN for the ESM Information Response (TS 24.301 6.6.1.3), dotted labels. Empty: omitted, the network applies
 * the default APN. At most 14 characters (S3_LTE_NAS_REPLY_BYTES). */
#ifndef S3_LTE_NAS_APN
#define S3_LTE_NAS_APN ""
#endif

/* Nonzero: the ESM Information Response asks for the IPv4 DNS server (PCO container 0x000d). */
#ifndef S3_LTE_NAS_PCO_DNS
#define S3_LTE_NAS_PCO_DNS 1
#endif

/* EMM causes for an Authentication Failure. */
enum {
	S3_LTE_EMM_CAUSE_MAC_FAILURE = 20,
	S3_LTE_EMM_CAUSE_SYNCH_FAILURE = 21,
	S3_LTE_EMM_CAUSE_NON_EPS_AUTH = 26,	/* AMF separation bit clear. */
	/* Security Mode Reject causes (TS 24.301 5.4.3.5). */
	S3_LTE_EMM_CAUSE_UE_SEC_CAP_MISMATCH = 23,
	S3_LTE_EMM_CAUSE_SEC_MODE_REJECTED = 24,
};

/* UE network capability of our Attach Request (TS 24.301 9.9.3.34): EEA0, 128-EEA2, 128-EIA2; the SMC
 * must replay these. */
enum { S3_LTE_NAS_UE_EEA = 0xa0, S3_LTE_NAS_UE_EIA = 0x20 };

/* IMEISV for the Security Mode Complete: 14 IMEI digits + 2-digit SV. Default is a fake test value. */
#ifndef S3_LTE_NAS_IMEISV
#define S3_LTE_NAS_IMEISV "0000000000000001"
#endif

/* Integrity check outcome of a received protected message, for logs. */
enum s3_lte_nas_integrity {
	S3_LTE_NAS_MAC_UNCHECKED = 0,
	S3_LTE_NAS_MAC_OK = 1,
	S3_LTE_NAS_MAC_FAIL = 2,
	S3_LTE_NAS_MAC_NO_CONTEXT = 3,	/* No K_ASME / no active context. */
};

struct s3_lte_nas_dl {
	uint8_t type;		/* enum s3_lte_emm_type of the plain message. */
	uint8_t security;	/* Security header type; 0 for a plain message. */
	uint8_t ksi;		/* NAS key set identifier (Authentication Request). */
	const uint8_t *rand;	/* Authentication Request: 16 bytes. */
	const uint8_t *autn;	/* Authentication Request: 16 bytes. */
	uint8_t eea, eia;	/* Selected NAS security algorithms. */
	uint8_t smc_ksi;	/* NAS key set identifier of the SMC. */
	uint8_t imeisv_request;	/* IMEISV request IE value (1: requested). */
	const uint8_t *ue_caps;	/* Replayed UE security capabilities (EEA, EIA first). */
	uint8_t sqn;		/* NAS sequence number of a protected message. */
	uint8_t integrity;	/* enum s3_lte_nas_integrity */
	uint8_t cause;		/* Security Mode Reject cause sent, or 0. */
	uint8_t identity_type;	/* Identity Request: requested identity type (TS 24.301 9.9.3.4:
				 * 1 IMSI, 2 IMEI, 3 IMEISV, ...) */
};

/* Parse a downlink EMM message (protected ones by inner type, unverified). Returns 0, -EBADMSG or
 * -EPROTONOSUPPORT (not EMM). */
int s3_lte_nas_parse(const uint8_t *nas, size_t size, struct s3_lte_nas_dl *msg);

/* 07 53 <RES length> <RES>. Returns the NAS length or a negative errno. */
int s3_lte_nas_auth_response(const uint8_t *res, size_t res_size, uint8_t *out,
			     size_t capacity);

/* 07 5c <cause> [30 0e <AUTS>]. AUTS is required for cause 21 only. */
int s3_lte_nas_auth_failure(uint8_t cause, const uint8_t auts[14], uint8_t *out,
			    size_t capacity);

/* UL-DCCH ULInformationTransfer-r8 carrying dedicatedInfoNAS (UPER). */
int s3_lte_rrc_ul_information_transfer(const uint8_t *nas, size_t size, uint8_t *out,
				       size_t capacity);

/* Answer an unciphered Authentication Request with the SoftSIM: Response, or Failure (synch failure with AUTS,
 * MAC failure, cause 26 without the AMF separation bit). response keeps RES/CK/IK (caller wipes); the caller
 * persists sequence before sending. Returns the UL NAS length, -ENOTSUP for other messages or -errno. */
int s3_lte_nas_handle_dl(const uint8_t *nas, size_t size,
			 const struct s3_softsim_profile *profile,
			 struct s3_softsim_sequence *sequence,
			 struct s3_softsim_response *response, struct s3_lte_nas_dl *msg,
			 uint8_t *out, size_t capacity);

/* Outcome of an answered Authentication Request, for logs. */
enum s3_lte_nas_auth {
	S3_LTE_NAS_AUTH_OK = 0,			/* Authentication Response */
	S3_LTE_NAS_AUTH_MAC_FAIL = S3_LTE_EMM_CAUSE_MAC_FAILURE,
	S3_LTE_NAS_AUTH_SYNC_FAIL = S3_LTE_EMM_CAUSE_SYNCH_FAILURE,
	S3_LTE_NAS_AUTH_NON_EPS = S3_LTE_EMM_CAUSE_NON_EPS_AUTH,
	S3_LTE_NAS_SMC_COMPLETE = 0x40,		/* Security Mode Complete */
	S3_LTE_NAS_SMC_REJECT = 0x41,		/* Security Mode Reject, msg->cause */
	S3_LTE_NAS_ESM_INFO_RESPONSE = 0x42,	/* ESM Information Response */
	S3_LTE_NAS_ATTACH_COMPLETE = 0x43,	/* Attach Complete (Attach Accept stored) */
};

/* Answer a Security Mode Command (TS 24.301 5.4.3): derive K_NASint/K_NASenc, verify the MAC, KSI and the
 * replayed capabilities. Success: context active, Security Mode Complete (header type 4); else a plain
 * Security Mode Reject (cause 23 or 24). Returns the UL NAS length or -errno. */
int s3_lte_nas_security_mode(struct s3_lte_nas_sec *sec, const uint8_t *nas, size_t size,
			     struct s3_lte_nas_dl *msg, uint8_t *out, size_t capacity);

/* Default EPS bearer of the attach (TS 24.301 8.2.1, 8.3.6) and its DRB. */
enum {
	S3_LTE_BEARER_ACCEPTED = 0x01,	/* Attach Accept with a default bearer request parsed */
	S3_LTE_BEARER_IPV4 = 0x02,	/* ipv4 valid */
	S3_LTE_BEARER_DNS = 0x04,	/* dns valid (PCO container 0x000d) */
	S3_LTE_BEARER_SRB2 = 0x08,	/* The reconfiguration added SRB2 */
	S3_LTE_BEARER_RRCD_SHIFT = 4,	/* flags >> 4: its s3_lte_rrc_rrcd.present bits */
};

struct s3_lte_bearer {
	uint8_t flags;			/* S3_LTE_BEARER_* */
	uint8_t ebi, pti, pdn_type;
	uint8_t ipv4[4], dns[4];
	struct s3_lte_drb drb;		/* From radioResourceConfigDedicated; drb.parsed */
};

/* Parse a plain Attach Accept and its Activate Default EPS Bearer Context Request into bearer.
 * Returns 0, -EBADMSG or -ENOTSUP. */
int s3_lte_nas_attach_accept(const uint8_t *nas, size_t size, struct s3_lte_bearer *bearer);

/* This session's Reconfiguration SR/CQI, NULL before one came. */
const struct s3_lte_ded *s3_softsim_ded(void);

/* Plain Attach Complete with the Activate Default EPS Bearer Context Accept. Returns the NAS length (7). */
int s3_lte_nas_attach_complete(const struct s3_lte_bearer *bearer, uint8_t *out, size_t capacity);

/* Answer a DL NAS message with the SoftSIM and NAS security context (sec may be NULL); the reply goes to reply,
 * *auth gets enum s3_lte_nas_auth. Handles Authentication, SMC, protected messages, ESM Information Request
 * and Attach Accept/Reject (cause in msg->cause). Returns the NAS length, 0 none, or -errno. */
int s3_lte_nas_answer_sec(const uint8_t *nas, size_t size,
			  const struct s3_softsim_profile *profile,
			  struct s3_softsim_sequence *sequence, struct s3_lte_nas_sec *sec,
			  struct s3_lte_bearer *bearer, struct s3_lte_nas_dl *msg, uint8_t *auth,
			  uint8_t *reply, size_t capacity);

/* SRB1 session: RRC and NAS from RRC connection setup to the default bearer */

/* Band advertised in UECapabilityInformation: the 10 MHz cell's (band 1 by default). */
#ifndef S3_LTE_UE_BAND
#define S3_LTE_UE_BAND 1
#endif

/* What a reply (or follow-up) PDU carries. */
enum s3_lte_srb_reply {
	S3_LTE_REPLY_NONE = 0,
	S3_LTE_REPLY_AUTH_RESPONSE,
	S3_LTE_REPLY_AUTH_FAILURE,
	S3_LTE_REPLY_NAS_SMC_COMPLETE,
	S3_LTE_REPLY_NAS_SMC_REJECT,
	S3_LTE_REPLY_ESM_INFO_RESPONSE,
	S3_LTE_REPLY_RRC_SMC_COMPLETE,
	S3_LTE_REPLY_RRC_SMC_FAILURE,
	S3_LTE_REPLY_UE_CAPABILITY,
	S3_LTE_REPLY_RECONFIG_COMPLETE,
	S3_LTE_REPLY_ATTACH_COMPLETE,
	S3_LTE_REPLY_UDP_DNS,	/* Not SRB: the DNS query on the default bearer (s3_lte_up.c) */
};

/* One received SRB1 PDCP PDU, for logs. Never holds keys or message content. */
struct s3_lte_srb1_event {
	int8_t rrc;		/* enum s3_lte_rrc_dl_message, or a negative errno */
	uint8_t transaction;
	uint8_t dl_sn;		/* PDCP SN received */
	uint8_t check;		/* PDCP MAC-I: enum s3_lte_nas_integrity */
	uint8_t eea, eia;	/* RRC SecurityModeCommand algorithms */
	uint8_t info;		/* Reconfiguration: S3_LTE_RECONF_* bits; enquiry: RAT mask */
	uint8_t nas;		/* NAS PDUs carried (1, or the reconfiguration's list count) */
	uint8_t reply;		/* enum s3_lte_srb_reply of the reply PDU */
	uint8_t followup;	/* enum s3_lte_srb_reply waiting in s3_lte_srb1_followup() */
	uint8_t ul_sn;		/* PDCP SN of the reply */
	uint8_t srb;		/* SRB of the reply (1, or 2) */
};

enum { S3_LTE_SRB_FOLLOWUP_BYTES = 40 };

struct s3_lte_srb1_session {
	struct s3_lte_nas_sec nas;
	struct s3_lte_as_sec as;
	struct s3_lte_bearer bearer;
	/* Reconfigurations' SR and CQI (merged, later wins) */
	struct s3_lte_ded ded;
	uint32_t dl_count;	/* Next expected SRB1 DL PDCP COUNT */
	uint32_t ul_count[2];	/* Next UL PDCP COUNT on SRB1, SRB2 */
	/* The owner can send on SRB2; else ULInformationTransfer stays on SRB1. */
	bool srb2_tx;
	uint8_t followup_kind, followup_srb, followup_sn, followup_size;
	uint8_t followup[S3_LTE_SRB_FOLLOWUP_BYTES];
	uint8_t nas_pdu[S3_LTE_NAS_SEC_PLAIN_BYTES];	/* Aligned copy of a DL NAS PDU */
};

/* A new RRC connection: all cleared, UL SRB1 COUNT starts at 1. nas.sn_id, nas.ue_eea/ue_eia, srb2_tx stay. */
void s3_lte_srb1_session_start(struct s3_lte_srb1_session *s);

/* Answer one received SRB1 PDCP PDU (deciphered in place): DLInformationTransfer (NAS), SecurityModeCommand
 * (K_eNB, then EEA2 both ways), UECapabilityEnquiry, RRCConnectionReconfiguration (DRB, Attach Accept; Attach
 * Complete as the follow-up), RRCConnectionRelease. With AS security every PDU is verified first (-EACCES).
 * Returns the reply length, 0 none, -ENOTSUP or -errno. */
int s3_lte_srb1_answer(struct s3_lte_srb1_session *s, const struct s3_softsim_profile *profile,
		       struct s3_softsim_sequence *sequence, uint8_t *pdcp, size_t size,
		       struct s3_lte_srb1_event *ev, struct s3_lte_nas_dl *msg, uint8_t *auth,
		       uint8_t *out, size_t capacity);

/* The follow-up PDU (Attach Complete) once the reply has gone: copied to out and cleared. Returns its length,
 * 0 none, or -ENOSPC. */
int s3_lte_srb1_followup(struct s3_lte_srb1_session *s, struct s3_lte_srb1_event *ev,
			 uint8_t *out, size_t capacity);

/* Firmware only: s3_lte_srb1_answer()/followup() with the loaded profile and the RTC-memory session.
 * -ENODATA without a profile. */
int s3_softsim_answer_srb1(uint8_t *pdcp, size_t size, struct s3_lte_srb1_event *ev,
			   struct s3_lte_nas_dl *msg, uint8_t *auth, uint8_t *out,
			   size_t capacity);
int s3_softsim_srb1_followup(struct s3_lte_srb1_event *ev, uint8_t *out, size_t capacity);

/* The default bearer of the last attach, or NULL. */
const struct s3_lte_bearer *s3_softsim_bearer(void);

/* The serving cell's PLMN (SIB1, first entry) for K_ASME (default LTE_CELL_MCC/MNC). Returns 0 or -EINVAL. */
int s3_softsim_set_serving_plmn(unsigned mcc, unsigned mnc, unsigned mnc_digits);

#endif
