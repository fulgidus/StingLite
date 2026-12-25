/* SPDX-License-Identifier: AGPL-3.0-or-later */
#ifndef S3_LTE_DL_H_
#define S3_LTE_DL_H_

/* Downlink SRB1 path: MAC demux (TS 36.321 6.1.2), RLC AM (36.322), PDCP for SRBs (36.323), DL-DCCH header
 * (36.331). Pure logic: no radio, no allocation. */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* MAC */

enum {
	S3_LTE_LCID_CCCH = 0,
	S3_LTE_LCID_SRB1 = 1,
	S3_LTE_LCID_SRB2 = 2,
	S3_LTE_LCID_CONTENTION = 28,
	S3_LTE_LCID_TA = 29,
	S3_LTE_LCID_DRX = 30,
	S3_LTE_LCID_PADDING = 31,
};

enum { S3_LTE_DL_MAX_SDUS = 4 };

struct s3_lte_dl_sdu {
	const uint8_t *bytes; /* Points into the MAC PDU. */
	uint16_t size;
	uint8_t lcid;
};

struct s3_lte_dl_mac {
	struct s3_lte_dl_sdu sdu[S3_LTE_DL_MAX_SDUS];
	uint8_t sdus;
	bool ta_present;
	uint8_t ta_command; /* Six-bit TA command */
};

/* Split a DL-SCH MAC PDU into SDUs (LCID 0-10) and CEs. Returns the SDU count or -EBADMSG / -E2BIG. */
int s3_lte_dl_mac_demux(const uint8_t *pdu, size_t size, struct s3_lte_dl_mac *mac);

/* The SRB1 SDU of a demuxed MAC PDU, or NULL when it carries none. */
static inline const struct s3_lte_dl_sdu *s3_lte_dl_srb1(const struct s3_lte_dl_mac *mac)
{
	for (unsigned i = 0; i < mac->sdus; i++)
		if (mac->sdu[i].lcid == S3_LTE_LCID_SRB1) return &mac->sdu[i];
	return NULL;
}

/* RLC AM, ten-bit SN */

/* Reassembly buffer for a segmented SDU (an RRCConnectionReconfiguration with the Attach Accept), and out-of-order
 * PDUs waiting for a gap. The tower's build sets its own (components/tower/core/CMakeLists.txt). */
#ifndef S3_LTE_RLC_SDU_BYTES
#define S3_LTE_RLC_SDU_BYTES 512
#endif
#ifndef S3_LTE_RLC_HOLD_BYTES
#define S3_LTE_RLC_HOLD_BYTES 384
#endif

enum {
	S3_LTE_RLC_SN_MOD = 1024,
	S3_LTE_RLC_RX_WINDOW = 32,	/* SNs tracked beyond VR(R). */
	S3_LTE_RLC_MAX_NACKS = 8,
};

static inline bool s3_lte_rlc_is_data(const uint8_t *pdu, size_t size)
{
	return size > 0 && (pdu[0] & 0x80U);
}

/* One AMD PDU or segment (RF = 1, 36.322 6.2.1.5); a whole PDU has so = 0 and lsf = true. */
enum { S3_LTE_RLC_MAX_LIS = 8, S3_LTE_RLC_SO_END = 0x7fff };
struct s3_lte_rlc_amd {
	const uint8_t *data;	/* Data field, points into the PDU */
	size_t size;
	uint16_t sn;
	uint16_t so;		/* Segment offset: data[0] is byte so of the PDU's data field */
	uint16_t li[S3_LTE_RLC_MAX_LIS];	/* Length indicators */
	uint8_t lis, fi;	/* FI bit 1: first octet does not start an SDU; bit 0: last does not end one */
	bool poll;
	bool segment;		/* RF = 1 */
	bool lsf;		/* The data field ends with the PDU's last byte */
};

/* Parse an AMD PDU or AMD PDU segment header. Returns 0 or -EBADMSG. */
int s3_lte_rlc_amd_parse(const uint8_t *pdu, size_t size, struct s3_lte_rlc_amd *amd);

/* Drop the first skip bytes of amd's data (already taken from an earlier segment). Returns the bytes left. */
size_t s3_lte_rlc_amd_trim(struct s3_lte_rlc_amd *amd, size_t skip);

struct s3_lte_rlc_am_rx {
	uint16_t vr_r;		/* Next in-sequence SN. */
	uint8_t vr_h;		/* Highest received SN + 1, as an offset from VR(R). */
	bool status_needed;	/* A poll arrived; send a STATUS PDU. */
	bool sdu_open;		/* sdu[] holds the start of an unfinished SDU. */
	uint16_t sdu_size;
	uint16_t hold_size;
	uint32_t held;		/* Bit k: SN VR(R) + k sits in hold[]. */
	uint16_t seg_so;	/* Bytes of SN VR(R)'s data field taken from segments so far. */
	uint8_t sdu[S3_LTE_RLC_SDU_BYTES];
	uint8_t hold[S3_LTE_RLC_HOLD_BYTES];
};

/* Called once per reassembled RLC SDU, in order; the bytes are valid during the call only. */
typedef void (*s3_lte_rlc_deliver)(void *context, const uint8_t *sdu, size_t size);

/* Accept one AMD PDU or segment; duplicates, out-of-window PDUs and segments past a gap are dropped (the
 * STATUS asks again). Returns the SDUs delivered, or -EBADMSG. */
int s3_lte_rlc_am_rx_pdu(struct s3_lte_rlc_am_rx *rx, const uint8_t *pdu, size_t size,
			 s3_lte_rlc_deliver deliver, void *context);

struct s3_lte_rlc_status {
	uint16_t ack_sn;
	uint8_t nacks;
	uint16_t nack_sn[S3_LTE_RLC_MAX_NACKS];
	bool segment[S3_LTE_RLC_MAX_NACKS];	/* SOstart/SOend present. */
	uint16_t so_start[S3_LTE_RLC_MAX_NACKS], so_end[S3_LTE_RLC_MAX_NACKS];
};

/* Parse a STATUS PDU from the peer. -E2BIG beyond S3_LTE_RLC_MAX_NACKS. */
int s3_lte_rlc_status_parse(const uint8_t *pdu, size_t size, struct s3_lte_rlc_status *status);

/* Encode a STATUS PDU (zero padded to octets). Returns its length. */
int s3_lte_rlc_status_encode(const struct s3_lte_rlc_status *status, uint8_t *out,
			     size_t capacity);

/* STATUS PDU for this receiver: ACK_SN = VR(H), a NACK per missing SN in [VR(R), VR(H)) (VR(R) NACKed whole).
 * Does not clear status_needed: do that once it is on the air. */
int s3_lte_rlc_am_status(const struct s3_lte_rlc_am_rx *rx, uint8_t *out, size_t capacity);

/* RRC DL-DCCH */

/* DL-DCCH-MessageType c1 alternatives (TS 36.331, pycrate order). */
enum s3_lte_rrc_dl_message {
	S3_LTE_RRC_DL_CSFB_PARAMETERS_RESPONSE = 0,
	S3_LTE_RRC_DL_INFORMATION_TRANSFER = 1,
	S3_LTE_RRC_DL_HANDOVER_FROM_EUTRA_PREPARATION = 2,
	S3_LTE_RRC_DL_MOBILITY_FROM_EUTRA = 3,
	S3_LTE_RRC_DL_CONNECTION_RECONFIGURATION = 4,
	S3_LTE_RRC_DL_CONNECTION_RELEASE = 5,
	S3_LTE_RRC_DL_SECURITY_MODE_COMMAND = 6,
	S3_LTE_RRC_DL_UE_CAPABILITY_ENQUIRY = 7,
	S3_LTE_RRC_DL_COUNTER_CHECK = 8,
	S3_LTE_RRC_DL_UE_INFORMATION_REQUEST = 9,
	S3_LTE_RRC_DL_MESSAGE_CLASS_EXTENSION = 16,	/* Not a c1 message. */
};

struct s3_lte_rrc_dl {
	uint8_t message;	/* enum s3_lte_rrc_dl_message */
	uint8_t transaction;	/* rrc-TransactionIdentifier of c1 messages. */
};

/* RRC SecurityModeCommand-r8: securityAlgorithmConfig (TS 36.331 6.3.3). */
struct s3_lte_rrc_smc {
	uint8_t transaction;
	uint8_t eea;	/* CipheringAlgorithm-r12: 0 eea0, 1 eea1, 2 eea2, 3 eea3; 0xff extension. */
	uint8_t eia;	/* IntegrityProtAlgorithm: 0 eia0, 1 eia1, 2 eia2, 3 eia3; 0xff extension. */
};
int s3_lte_rrc_security_mode_command(const uint8_t *rrc, size_t size, struct s3_lte_rrc_smc *smc);

/* UECapabilityEnquiry-r8: bit k of *rats set when RAT-Type k is requested. */
int s3_lte_rrc_ue_capability_enquiry(const uint8_t *rrc, size_t size, uint8_t *transaction,
				     uint8_t *rats);

/* RRCConnectionReconfiguration-r8 presence bits (in ASN.1 order). */
enum {
	S3_LTE_RECONF_MEAS_CONFIG = 0x01,
	S3_LTE_RECONF_MOBILITY = 0x02,
	S3_LTE_RECONF_NAS = 0x04,
	S3_LTE_RECONF_RADIO_RESOURCE = 0x08,
	S3_LTE_RECONF_SECURITY_HO = 0x10,
	S3_LTE_RECONF_EXTENSION = 0x20,
};

struct s3_lte_rrc_reconfig {
	uint8_t transaction;
	uint8_t present;	/* S3_LTE_RECONF_* */
	uint8_t nas_count;	/* dedicatedInfoNASList entries, 0 if not located */
	/* Bit offsets into the RRC message, 0 when not located. */
	uint16_t nas_bit;	/* Length determinant of the first NAS PDU. */
	uint16_t rrcd_bit;	/* radioResourceConfigDedicated. */
};

/* Decode the header and presence bits, and locate the NAS list and radioResourceConfigDedicated when they follow
 * directly. Returns 0, -ENOTSUP or -EBADMSG. */
int s3_lte_rrc_reconfiguration(const uint8_t *rrc, size_t size, struct s3_lte_rrc_reconfig *rc);

/* Take the dedicatedInfoNASList whose first PDU's length determinant is at nas_bit. Returns 0 or -EBADMSG. */
int s3_lte_rrc_reconfig_nas_at(const uint8_t *rrc, size_t size, size_t nas_bit,
			       struct s3_lte_rrc_reconfig *rc);

/* UPER OCTET STRING (< 16384) at bit: copy to out. Returns the length, -EBADMSG or -ENOSPC. */
int s3_lte_uper_octets(const uint8_t *bytes, size_t size, size_t bit, uint8_t *out,
		       size_t capacity);

enum s3_lte_rlc_mode {
	S3_LTE_RLC_NONE = 0,
	S3_LTE_RLC_AM = 1,
	S3_LTE_RLC_UM_BI = 2,
	S3_LTE_RLC_UM_UL = 3,
	S3_LTE_RLC_UM_DL = 4,
};

/* First DRB-ToAddMod (TS 36.331 6.3.2); fields keep their ASN.1 index, 0xff absent. */
struct s3_lte_drb {
	uint8_t parsed;		/* 1: decoded */
	uint8_t drb_id, lcid;
	uint8_t rlc_mode;	/* enum s3_lte_rlc_mode */
	uint8_t pdcp_sn_bits;	/* 12 for AM, 7 or 12 for UM */
	uint8_t lcg;
};

/* The SR and periodic CQI/RI of a physicalConfigDedicated (TS 36.331 6.3.2; 36.213 tables 10.1.5-1, 7.2.2-1A/1B);
 * a flag is 1 when its setup came. */
struct s3_lte_ded {
	uint8_t n;		/* physicalConfigDedicated read (a session: Reconfigurations that carried one) */
	uint8_t sr, cqi, ri;
	uint8_t sr_index;	/* I_SR */
	uint16_t sr_resource;	/* n(1)PUCCH,SRI */
	uint16_t cqi_resource, cqi_pmi_index, ri_index;
};

struct s3_lte_rrc_rrcd {
	bool srb2;		/* srb-ToAddModList adds SRB2 */
	uint8_t drbs;		/* drb-ToAddModList entries */
	/* 8 drb-ToReleaseList, 4 mac-MainConfig, 2 sps-Config, 1 physicalConfigDedicated */
	uint8_t present;
	struct s3_lte_drb drb;
	struct s3_lte_ded ded;	/* ded.n 1: physicalConfigDedicated read */
};

/* Decode radioResourceConfigDedicated at bit: the first DRB (out->drb.parsed) and the SR/CQI (out->ded.n).
 * Returns 0, -ENOTSUP or -EBADMSG. */
int s3_lte_rrc_radio_resource_config(const uint8_t *rrc, size_t size, size_t bit,
				     struct s3_lte_rrc_rrcd *out);

/* RRC UL-DCCH */

/* UL-DCCH-MessageType c1 alternatives. */
enum s3_lte_rrc_ul_message {
	S3_LTE_RRC_UL_RECONFIGURATION_COMPLETE = 2,
	S3_LTE_RRC_UL_SECURITY_MODE_COMPLETE = 5,
	S3_LTE_RRC_UL_SECURITY_MODE_FAILURE = 6,
	S3_LTE_RRC_UL_UE_CAPABILITY_INFORMATION = 7,
	S3_LTE_RRC_UL_INFORMATION_TRANSFER = 9,
};

/* ReconfigurationComplete, SecurityModeComplete or SecurityModeFailure (r8, two octets). */
int s3_lte_rrc_ul_simple(uint8_t message, uint8_t transaction, uint8_t *out, size_t capacity);

/* Minimal Release 8 UE-EUTRA-Capability: category 1, FDD band `band`, no ROHC, FGIs 0, no other RAT. */
int s3_lte_ue_eutra_capability(unsigned band, uint8_t *out, size_t capacity);

/* UECapabilityInformation-r8 with an E-UTRA container (eutra) or an empty list. */
int s3_lte_rrc_ue_capability_information(uint8_t transaction, unsigned band, bool eutra,
					 uint8_t *out, size_t capacity);

/* Decode a DL-DCCH header; a DLInformationTransfer's NAS PDU goes to nas (returns its length). Others:
 * -ENOTSUP with msg filled in; -EBADMSG truncated, -ENOSPC too long. */
int s3_lte_rrc_dl_dcch(const uint8_t *rrc, size_t size, struct s3_lte_rrc_dl *msg,
		       uint8_t *nas, size_t capacity);

/* SRB1 receive path of one RRC connection */

enum { S3_LTE_SRB1_PDU_QUEUE_BYTES = 640 };

/* RLC AM receiver; its PDCP PDUs are queued whole for s3_lte_srb1_rx_peek() (may be ciphered). Zero it to
 * start. */
struct s3_lte_srb1_rx {
	struct s3_lte_rlc_am_rx rlc;
	uint8_t pdus;		/* PDCP PDUs queued */
	uint16_t queue_used;
	uint8_t queue[S3_LTE_SRB1_PDU_QUEUE_BYTES];	/* [length:2][PDU] records */
};

/* Oldest queued PDCP PDU (deciphered in place), or NULL. */
uint8_t *s3_lte_srb1_rx_peek(struct s3_lte_srb1_rx *rx, size_t *size);

/* Drop the oldest queued PDU (wiped). */
void s3_lte_srb1_rx_pop(struct s3_lte_srb1_rx *rx);

enum s3_lte_srb1_rx_kind {	/* Bits: one MAC PDU may hold both. */
	S3_LTE_SRB1_RX_NONE = 0,	/* No SRB1 SDU in the MAC PDU. */
	S3_LTE_SRB1_RX_DATA = 1,	/* AMD PDU. */
	S3_LTE_SRB1_RX_STATUS = 2,	/* Valid STATUS PDU for our uplink. */
};

/* What one MAC PDU did, for logs. Never holds message content. */
struct s3_lte_srb1_rx_result {
	uint8_t kind;		/* enum s3_lte_srb1_rx_kind bits */
	int8_t rlc;		/* SDUs delivered, or a negative errno (-ENOTSUP: RF=1 segment). */
	struct s3_lte_rlc_status status;	/* For s3_lte_srb1_acked() */
	int8_t ta;		/* Timing advance command, -1 if absent. */
};

/* Demux one DL-SCH MAC PDU and run all its SRB1 SDUs through RLC; PDCP PDUs are queued in rx.
 * Returns the SDU count or -errno for a bad MAC PDU; other errors only in result. */
int s3_lte_srb1_rx_mac(struct s3_lte_srb1_rx *rx, const uint8_t *pdu, size_t size,
		       struct s3_lte_srb1_rx_result *result);

/* Foreign UE DL chain (no own connection): the same framing, but the RLC stream is someone else's
 * (the first AMD PDU sets VR(R) to its SN) and the RRC message is decoded by its header only, not by
 * our own UE states.
 *
 * DL-CCCH-Message (36.331): c1 CHOICE of rrcConnectionReestablishment (0), ...ReestablishmentReject (1),
 * ...Reject (2), ...Setup (3); each carries a 2-bit rrc-TransactionIdentifier. */
enum s3_lte_rrc_dl_ccch_message {
	S3_LTE_RRC_CCCH_REESTABLISHMENT = 0,
	S3_LTE_RRC_CCCH_REESTABLISHMENT_REJECT = 1,
	S3_LTE_RRC_CCCH_REJECT = 2,
	S3_LTE_RRC_CCCH_SETUP = 3,
};
struct s3_lte_rrc_dl_ccch {
	uint8_t message;	/* enum s3_lte_rrc_dl_ccch_message */
	uint8_t transaction;	/* rrc-TransactionIdentifier */
};
/* Parse a DL-CCCH RRC message (the LCID 0 SDU of a CCCH transmission, e.g. RRCConnectionSetup). */
int s3_lte_rrc_dl_ccch(const uint8_t *rrc, size_t size, struct s3_lte_rrc_dl_ccch *msg);

/* Header only of any DL-DCCH message (message type + transaction), whatever the message is. */
int s3_lte_rrc_dl_dcch_header(const uint8_t *rrc, size_t size, struct s3_lte_rrc_dl *msg);

/* One foreign UE's downlink: the SRB1 RLC AM receiver (free-running) and what it produced. */
struct s3_lte_foreign_dl {
	struct s3_lte_rlc_am_rx srb1;
	bool srb1_synced;	/* the first AMD PDU set VR(R) to its SN */
	uint8_t srb1_sdu[S3_LTE_RLC_SDU_BYTES];	/* last reassembled RLC SDU (PDCP PDU) */
	size_t srb1_sdu_size;
	bool srb1_sdu_ready;
};
enum {
	S3_LTE_FOREIGN_NONE = 0,
	S3_LTE_FOREIGN_CCCH,	/* LCID 0: RRC DL-CCCH (RRCConnectionSetup for the T-CRNTI) */
	S3_LTE_FOREIGN_DCCH,	/* LCID 1: RLC AM -> PDCP -> RRC DL-DCCH */
};
struct s3_lte_foreign_result {
	uint8_t kind;		/* enum above */
	struct s3_lte_rrc_dl_ccch ccch;	/* kind == CCCH */
	struct s3_lte_rrc_dl dcch;	/* kind == DCCH (header) */
	int rlc;		/* s3_lte_rlc_am_rx_foreign() return */
	bool ready;		/* an RRC message decoded */
	/* The RRC message bytes (PDCP header stripped), valid until the next call on the same rx. */
	const uint8_t *rrc;
	size_t rrc_size;
};
/* One MAC PDU of a foreign UE (decoded with its C-RNTI): MAC demux, the CCCH SDU as RRC DL-CCCH, or
 * the SRB1 SDU through the sync'ed RLC AM receiver to a PDCP PDU and its RRC DL-DCCH header. */
int s3_lte_foreign_dl_mac(struct s3_lte_foreign_dl *rx, const uint8_t *pdu, size_t size,
			  struct s3_lte_foreign_result *result);

/* SecurityConfigHO of RRCConnectionReconfiguration (36.331 6.3.2): the AS algorithms offered in a
 * handover. eea: 0 eea0 (no ciphering), 1 eea1, 2 eea2; 0xff extension (not decoded). */
struct s3_lte_rrc_sec {
	uint8_t eea;
	uint8_t eia;
};
/* Parse the securityConfigHO of an RRCConnectionReconfiguration whose earlier optional fields
 * (measConfig, mobilityControlInfo, dedicatedInfoNASList, radioResourceConfigDedicated) are absent or
 * not in the way: returns 0 and *sec when securityConfigHO follows the presence bits directly,
 * -ENOTSUP when the message cannot be reached here, -EBADMSG when malformed, -ENODATA when the message
 * has no securityConfigHO. */
int s3_lte_rrc_reconfig_security(const uint8_t *rrc, size_t size, struct s3_lte_rrc_sec *sec);

/* Null cipher (Rayhunter null_cipher): the security config asks for EEA0 (cipheringAlgorithm 0 = no
 * ciphering) — eea == 0 with the config present (eea_set). A clean config (eea != 0) returns false. */
bool s3_lte_sec_null_cipher(bool eea_set, unsigned eea);

/* Is this foreign DL-DCCH message a null cipher? SecurityModeCommand or RRCConnectionReconfiguration
 * whose cipheringAlgorithm is EEA0. */
bool s3_lte_foreign_null_cipher(const struct s3_lte_foreign_result *result);

/* Connection redirect (Rayhunter connection_redirect_2g_downgrade): RRCConnectionRelease with
 * redirectedCarrierInfo pointing at GERAN or UTRA (36.331 RedirectedCarrierInfo: eutra, geran,
 * utra-FDD, utra-TDD, cdma2000-HRPD, cdma2000-1xRTT). */
enum s3_lte_redirect_rat {
	S3_LTE_REDIRECT_NONE = 0,
	S3_LTE_REDIRECT_EUTRA,
	S3_LTE_REDIRECT_GERAN,
	S3_LTE_REDIRECT_UTRA_FDD,
	S3_LTE_REDIRECT_UTRA_TDD,
	S3_LTE_REDIRECT_CDMA_HRPD,
	S3_LTE_REDIRECT_CDMA_1XRTT,
};
struct s3_lte_rrc_redirect {
	uint8_t transaction;
	uint8_t rat;	/* enum s3_lte_redirect_rat, NONE when no redirectedCarrierInfo */
};
/* Parse an RRCConnectionRelease: the release cause and, when present, redirectedCarrierInfo (its RAT;
 * the ARFCN itself is not decoded). Returns 0 or -EBADMSG / -ENOTSUP. */
int s3_lte_rrc_release_redirect(const uint8_t *rrc, size_t size, struct s3_lte_rrc_redirect *out);

/* The redirect RAT of a decoded foreign DL-DCCH message, or S3_LTE_REDIRECT_NONE when the message is
 * not a RRCConnectionRelease or carries no redirectedCarrierInfo. */
uint8_t s3_lte_foreign_redirect(const struct s3_lte_foreign_result *result);

/* Append count bits of value MSB first at bit *pos (out zeroed beforehand). */
static inline void write_bits(uint8_t *out, size_t *pos, unsigned value, unsigned count)
{
	while (count--) {
		if ((value >> count) & 1U) out[*pos / 8] |= 0x80U >> (*pos % 8);
		(*pos)++;
	}
}

#endif
