/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* 2G-downgrade verdict from the broadcast SIB priorities (36.331 cellReselectionPriority).
 *
 * A cell that tells the UE to prefer a legacy (3G/2G) neighbour over LTE is the condition an IMSI catcher
 * relies on. This file only reads the two priorities the SIB decoders produced and states the verdict; it
 * has no radio code so it can be tested on the PC with the same golden inputs as the parsers. */
#ifndef SCAN_VERDICT_H_
#define SCAN_VERDICT_H_

#include <stdbool.h>
#include <stdint.h>

#include "cell_search.h" /* enum cs_layout */

enum scan_downgrade {
	SCAN_DOWNGRADE_NONE = 0,	/* nothing to say: no priority, or legacy does not beat LTE */
	SCAN_DOWNGRADE_LEGACY_ONLY,	/* legacy neighbours advertised, no LTE priority */
	SCAN_DOWNGRADE_PREFERS_LEGACY,	/* legacy priority beats the best LTE priority: the 2G-downgrade indicator */
};

/* Verdict for one cell from the decoded priorities. set flags say whether each priority was decoded at all
 * (priority 0 is a valid cellReselectionPriority and says "not preferred"). */
enum scan_downgrade scan_downgrade_verdict(bool lte_prio_set, unsigned lte_prio,
					   bool legacy_prio_set, unsigned legacy_prio);

/* Short machine-readable tag for JSON and logs ("none", "legacy only", "prefers legacy"). */
const char *scan_downgrade_name(enum scan_downgrade v);

/* SIB1-level heuristic (Rayhunter's incomplete_sib): a SIB1 whose schedulingInfoList has fewer than two
 * entries is flagged as "incomplete" (a real eNB normally announces several SI messages; a rogue one
 * often only announces SIB1 or one message). This is an informational hint, not a standard violation:
 * 36.331 allows 1..32 entries. Host-buildable, pure function of the decoded SIB1. */
bool scan_sib1_incomplete(unsigned n_sched);

/* SIB1 anomaly flags, informational like incomplete_sib: each is a hint that the cell's SIB1 is odd.
 *   MULTI_PLMN: more than one PLMN in the PLMN-IdentityList (a normal cell broadcasts its operator; a
 *               multi-PLMN list is how a cell advertises several networks at once)
 *   BARRED_SI:  cellBarred=barred while the SIB1 still schedules SI (a barred cell should not serve UEs)
 *   TAC:        tracking area code is 0x0000 or 0xffff (odd reserved-looking values)
 * An empty mask means no anomaly. Host-buildable. */
enum scan_sib1_anomaly {
	SCAN_SIB1_ANOM_MULTI_PLMN = 1U << 0,
	SCAN_SIB1_ANOM_BARRED_SI = 1U << 1,
	SCAN_SIB1_ANOM_TAC = 1U << 2,
};
unsigned scan_sib1_anomalies(bool decoded, unsigned n_sched, unsigned nplmn, bool barred, unsigned tac);

/* SI schedule consistency (36.331 5.2.1.2): the SI windows of the messages in schedulingInfoList are laid
 * out back to back — message i's window starts at x = i*w (w = si-WindowLength, in subframes) inside its
 * own period T_i (si-Periodicity, in frames * 10 ms) — and "the SI-windows of different SI messages do
 * not overlap". Flags when some message's window starts at/after its period's end or spills past it
 * (i*w + w > T_i), i.e. the schedule wraps onto another message / past the period boundary.
 *   period_frames: per-entry si-Periodicity in radio frames (n_sched entries; 0 = unset).
 *   window_ms:     the common si-WindowLength, in subframes (== ms). */
enum scan_si_schedule_anomaly {
	SCAN_SI_ANOM_NONE = 0,
	SCAN_SI_ANOM_WINDOW_OVERFLOW = 1U << 0,	/* i*w + w > T_i: the SI window spills past its period */
};
unsigned scan_si_schedule_anomalies(unsigned n_sched, unsigned window_ms, const unsigned *period_frames);

/* Announced-but-unseen SI: bits of sib_schedule_mask (bit = SIB number, 3..7) whose SIB was announced in
 * the schedule but did not decode in the SI window sweep (seen_mask has the bits that did). Only the
 * SIBs we can decode (3, 5, 6, 7) count; other announced types (4, 8, 9, ...) are not ours to check.
 * Returns the mask of SIB numbers announced-but-unseen (0: nothing to say). */
uint64_t scan_si_unseen(uint64_t announced_mask, uint64_t seen_mask);
/* The same as a hint: only from a cell heard well (SNR 10 dB up). On a weak one a SIB is missed by the radio, not by
 * the cell. */
bool scan_si_unseen_counts(uint64_t announced_mask, uint64_t seen_mask, float snr_db);

/* Soft priority hints (not the downgrade verdict): the broadcast priorities decoded are legal in
 * 36.331 (0..7, 0 = lowest priority) but some combinations read as "this cell's priorities are
 * odd" — informational only, never a verdict on their own.
 *   LEGACY_ZERO:   a legacy (SIB6/7) priority was decoded and is 0 (legacy carriers announced but
 *                  explicitly at the lowest priority).
 *   LTE_ZERO:      an LTE priority was decoded and is 0 while a legacy priority is present > 0
 *                  (LTE explicitly deprioritised; a weaker "prefer legacy" than prefers legacy).
 * An empty mask means nothing odd. Host-buildable. */
enum scan_priority_hint {
	SCAN_PRIO_HINT_NONE = 0,
	SCAN_PRIO_HINT_LEGACY_ZERO = 1U << 0,
	SCAN_PRIO_HINT_LTE_ZERO = 1U << 1,
};
unsigned scan_priority_hints(bool lte_prio_set, unsigned lte_prio,
			     bool legacy_prio_set, unsigned legacy_prio);

/* Cell identity checks (not the downgrade verdict): the downlink frequency implies a band, and a cell's
 * SIB1 names its own freqBandIndicator; the two must agree. PCI is 0..503 (36.331 physCellId).
 *   SCAN_ID_ANOM_BAND:   the band of the tuned kHz (scan_band_of_khz) differs from the SIB1 band
 *                        (both non-zero: a dummy/unknown band means nothing to compare)
 *   SCAN_ID_ANOM_PCI:    a PCI outside 0..503
 * Host-buildable. */
enum scan_identity_anomaly {
	SCAN_ID_ANOM_NONE = 0,
	SCAN_ID_ANOM_BAND = 1U << 0,
	SCAN_ID_ANOM_PCI = 1U << 1,
};
unsigned scan_cell_identity_anomalies(int32_t khz, unsigned sib1_band, int pci);

/* The FDD band for a downlink frequency in kHz (the S3's table: 1840-2780 MHz), 0 if none covers it. */
int scan_band_of_khz(int32_t khz);
/* The downlink frequency of an EARFCN (36.101 table 5.7.3-1) in the bands the S3 tunes, 0 for any other. */
int32_t scan_khz_of_earfcn(unsigned earfcn);
/* The other way, in the band that scan_band_of_khz() names; -1 where it names none. */
int32_t scan_earfcn_of_khz(int32_t khz);

/* A cell is "flagged" (the pocket LED amber) when any soft hint applies: incomplete SIB1, a SIB1
 * anomaly other than MULTI_PLMN (operators sharing a network: common, shown but no hint), an SI schedule anomaly, an announced-but-unseen SIB, a priority hint or an identity check. */
bool scan_cell_flagged(bool sib1_incomplete, unsigned sib1_anom, unsigned si_anom, bool si_unseen,
		       unsigned prio_hints, unsigned id_anom);

/* A MIB candidate decoded from one frame of a cell (36.331 MIB: bandwidth, PHICH config, SFN, antenna
 * ports). nprb <= 0 or ports not in {1,2,4} is a failed attempt. */
struct scan_mib_vote {
	int nprb, ports, phich_res, phich_ext, sfn;
};

/* Combine the MIB decodes of several frames of one cell (a weak cell's single-frame decode fails or
 * returns a bad candidate): an attempt set is accepted when at least `min_agree` (>= 2) attempts agree on
 * the same cell identity (nprb, ports, phich_res, phich_ext — the SFN differs per frame), and *out gets
 * that identity with the SFN of the agreeing attempt. Returns true when accepted; false when the
 * attempts disagree (no majority) or none is valid. `min_agree` <= 0 means 2 (a single attempt is never
 * enough to confirm a weak cell). Host-buildable. */
bool scan_mib_combine(const struct scan_mib_vote *v, int n, int min_agree, struct scan_mib_vote *out);

/* RNTI chase (36.321 5.1.4 / 5.1.5): the RNTIs a UE uses when it does random access on a cell.
 *   RA-RNTI = 1 + t_id + 10 * f_id (t_id the first subframe of the preamble, 0..9; f_id its frequency
 *   offset, 0..5; on FDD there is one PRACH resource so f_id = 0).
 *   The RAR for that RA-RNTI is a MAC PDU (36.321 6.2.2): a one-byte subheader E|T|RAPID (T=1: RAR entry,
 *   T=0: backoff indicator), a 6-byte RAR payload (R|TA, UL grant, T-CRNTI).
 *   When RRCConnectionSetup (DL-CCCH, in clear) comes back addressed to the T-CRNTI, the contention is
 *   resolved and the T-CRNTI becomes the UE's C-RNTI — the setup payload carries no RNTI, the PDCCH
 *   address is the RNTI.
 * Host-buildable, pure functions; the encoded RAR bytes are the golden vectors. */
uint16_t scan_rnti_ra_rnti(unsigned t_id, unsigned f_id);

/* The T-CRNTI of the first RAR entry in a RAR MAC PDU whose RAPID matches `rapid`, 0 when the PDU is
 * malformed or carries no such entry. */
uint16_t scan_rnti_rar_tcrnti(const uint8_t *pdu, size_t len, unsigned rapid);

/* The RNTIs a cell's PRACH configuration (SIB2 `prach-ConfigIndex`, 36.211 table 5.7.1-2, FDD format 0)
 * produces: the t_id of each subframe with a PRACH opportunity at SFN parity even (parity 0) or odd
 * (parity 1), as RA-RNTIs (1 + t_id; f_id is 0 on FDD). Returns how many entries were written (<= cap). */
unsigned scan_rnti_ra_list(unsigned prach_index, unsigned sfn_parity, uint16_t *out, unsigned cap);

/* Null cipher verdict (Rayhunter `null_cipher`): a decoded SecurityModeCommand (or an
 * RRCConnectionReconfiguration securityConfigHO) asked the UE for cipheringAlgorithm EEA0 — TS 33.401:
 * EEA0 is the null cipher, no encryption. `eea_set` separates "no algorithm decoded" from "eea = 0". */
bool scan_null_cipher(bool eea_set, unsigned eea);

/* Connection redirect verdict (Rayhunter connection_redirect_2g_downgrade): an RRCConnectionRelease
 * that sends the UE to GERAN or UTRA (the legacy RATs) instead of another LTE carrier. `rat` is the
 * s3_lte_redirect_rat code (1 eutra, 2 geran, 3 utra-fdd, 4 utra-tdd, 5/6 cdma): 0 none. Host-buildable. */
bool scan_redirect_downgrade(unsigned rat);

/* Short tag of a redirect RAT ("eutra", "geran", "utra-fdd", "utra-tdd", "cdma-hrpd", "cdma-1xrtt",
 * "none" for 0/unknown). */
const char *scan_redirect_name(unsigned rat);

/* IMSI request tracker (Rayhunter imsi_requested): a NAS Identity Request for the IMSI or IMEI outside
 * a valid attach sequence. Passive DL view: what the eNB sends. Events:
 *   SCAN_IMSI_AUTH        an Authentication Request or an Attach Accept (authentication started/ok)
 *   SCAN_IMSI_IDENTITY    a NAS Identity Request (only IMSI/IMEI count: see scan_imsi_is_imsi_type)
 *   SCAN_IMSI_DISCONNECT  Attach Reject or RRCConnectionRelease (the connection is dropped)
 *   SCAN_IMSI_OTHER       any other message (only advances the timeout counter)
 * Verdicts, as Rayhunter's chain:
 *   HIGH  identity requested after authentication was seen; identity requested after a disconnect
 *         without an attach in between; disconnect after an identity request without authentication
 *   INFO  identity requested and no authentication followed within SCAN_IMSI_TIMEOUT messages
 * Host-buildable, pure state machine. */
enum scan_imsi_event {
	SCAN_IMSI_OTHER = 0,
	SCAN_IMSI_AUTH,
	SCAN_IMSI_IDENTITY,
	SCAN_IMSI_DISCONNECT,
};
enum scan_imsi_verdict {
	SCAN_IMSI_NONE = 0,
	SCAN_IMSI_INFO,
	SCAN_IMSI_HIGH,
};
enum { SCAN_IMSI_TIMEOUT = 50 };
struct scan_imsi_tracker {
	uint8_t auth_seen;	/* an auth (request/accept) was seen since the last identity request */
	uint8_t pending;	/* an identity request is waiting for its authentication */
	uint8_t disconnected;	/* a disconnect was seen and no attach after it */
	uint16_t since_identity;	/* messages since the pending identity request */
};
/* identity_type is the NAS Identity Request's type (1 IMSI, 2 IMEI, 3 IMEISV, ...): IMSI and IMEI
 * count as an identity request (Rayhunter: IMSI or IMEI), IMEISV does not (it is routine). */
bool scan_imsi_is_imsi_type(unsigned identity_type);
void scan_imsi_init(struct scan_imsi_tracker *t);
/* Feed one DL message; returns the verdict it triggers (SCAN_IMSI_NONE most of the time). */
enum scan_imsi_verdict scan_imsi_on(struct scan_imsi_tracker *t, enum scan_imsi_event ev);

/* The event of a DL EMM NAS message by its TS 24.301 message-type byte and, for an Identity Request,
 * its identity type: 0x52 Authentication Request and 0x42 Attach Accept are AUTH; 0x44 Attach Reject
 * is DISCONNECT; 0x55 Identity Request is IDENTITY when the type is IMSI (1) or IMEI (2), else OTHER;
 * everything else OTHER. */
enum scan_imsi_event scan_imsi_event_for_nas(unsigned emm_type, unsigned identity_type);

/* The detection engine: one verdict per cell, worst finding first (a state machine over the signals
 * the scanner collected for the cell — the broadcast hints and the downlink of a UE):
 *   clean            read (SIB1), nothing to say
 *   not_read         its SIB1 was not read: nothing found says nothing about it
 *   hint             a soft hint only (incomplete SIB1, SIB1/SI/priority/identity anomalies), amber
 *   legacy_only      legacy neighbours advertised, no LTE priority (the weak downgrade hint), amber
 *   downgrade        legacy priority beats the LTE one (the 2G-downgrade indicator), red
 *   redirect         an RRCConnectionRelease sent the UE to GERAN/UTRA, red
 *   identity_asked   a NAS IMSI/IMEI request outside a valid attach sequence, red
 *   cipher_stripped  a SecurityModeCommand / securityConfigHO asking EEA0 (null cipher), red
 * Precedence (worst first): cipher_stripped > identity_asked > redirect > downgrade > legacy_only >
 * hint > not_read > clean. Host-buildable, pure. */
enum scan_cell_verdict {
	SCAN_CELL_CLEAN = 0,
	SCAN_CELL_NOT_READ,
	SCAN_CELL_HINT,
	SCAN_CELL_LEGACY_ONLY,
	SCAN_CELL_DOWNGRADE,
	SCAN_CELL_REDIRECT,
	SCAN_CELL_IDENTITY_ASKED,
	SCAN_CELL_CIPHER_STRIPPED,
};
enum { SCAN_CELL_VERDICTS = SCAN_CELL_CIPHER_STRIPPED + 1 };
struct scan_signals {
	bool unread;		/* the SIB1 was not read */
	bool hint;		/* a soft hint (scan_cell_flagged) */
	bool legacy_only;	/* scan_downgrade_verdict == SCAN_DOWNGRADE_LEGACY_ONLY */
	bool downgrade;		/* scan_downgrade_verdict == SCAN_DOWNGRADE_PREFERS_LEGACY */
	unsigned redirect_rat;	/* s3_lte_redirect_rat of a redirect (0: none) */
	bool imsi_high;		/* scan_imsi_on returned SCAN_IMSI_HIGH */
	bool null_cipher;	/* scan_null_cipher: EEA0 asked */
};
/* The verdict of one cell from its signals (severity order above). */
enum scan_cell_verdict scan_detect(const struct scan_signals *s);
/* Short tag of a cell verdict ("clean", "not read", "hint", "legacy only", "downgrade", "redirect",
 * "identity asked", "cipher stripped"). */
const char *scan_cell_verdict_name(enum scan_cell_verdict v);
/* The worst verdict among n cells (any_cell false: no cell -> SCAN_CELL_CLEAN and *any_cell false). */
enum scan_cell_verdict scan_detect_worst(const enum scan_cell_verdict *v, int n);
/* The tag of the worst verdict for the scan summary: "none" when no cell was heard. */
const char *scan_worst_name(const enum scan_cell_verdict *v, int n);

/* Which MIB shapes the scanner can get details (SIB1, PLMN, priorities) for. One decision function so a
 * cell that is out of reach is *named* with its reason instead of looking like "no SIB1 (weak?)".
 *   OK      50 PRB (10 MHz), 2 antenna ports, normal CP, FDD — the PHY path built for it
 *   NO_MIB  nprb 0 (no MIB decoded)
 *   TDD     tdd layout (the PHY path is FDD)
 *   EXT_CP  extended CP (the PHY path is normal CP)
 *   WIDTH   nprb != 50 (1.4 / 3 / 5 / 15 / 20 MHz)
 *   PORTS   antenna ports != 2 (1 or 4)
 * Precedence follows the scan line's historical order: layout, then no MIB, then width, then ports. */
enum scan_details_reason {
	SCAN_DETAILS_OK = 0,
	SCAN_DETAILS_TDD,
	SCAN_DETAILS_EXT_CP,
	SCAN_DETAILS_NO_MIB,
	SCAN_DETAILS_WIDTH,
	SCAN_DETAILS_PORTS,
};
enum scan_details_reason scan_mib_accept(int nprb, int ports, enum cs_layout layout);
/* The sentence the scan line prints for a refused cell (NULL when OK). */
const char *scan_details_text(enum scan_details_reason r);
/* Details reachable with this MIB? true only for SCAN_DETAILS_OK. */
static inline bool scan_mib_ok(int nprb, int ports, enum cs_layout layout)
{
	return scan_mib_accept(nprb, ports, layout) == SCAN_DETAILS_OK;
}

#endif
