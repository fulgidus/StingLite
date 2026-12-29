/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The 2G-downgrade verdict, the SIB1/SI/priority hints and the cell identity checks (scan_verdict.h).
 * Host-buildable: no ESP-IDF dependency. */
#include <stddef.h>

#include "scan_verdict.h"

int scan_band_of_khz(int32_t khz)
{
	/* FDD downlink bands the S3 tunes (1840-2780 MHz): band, first and last MHz x 10. Order breaks the
	 * overlaps the way the scanner always did (the common band first: 2 before 25, 1 before 4/66). */
	static const struct { uint8_t band; uint16_t lo, hi; } bands[] = {
		{3, 18050, 18800}, {2, 19300, 19900}, {25, 19300, 19950}, {70, 19950, 20200}, {1, 21100, 21700},
		{4, 21100, 21550}, {66, 21100, 22000}, {23, 21800, 22000}, {30, 23500, 23600}, {7, 26200, 26900},
	};
	for (size_t i = 0; i < sizeof(bands) / sizeof(bands[0]); i++)
		if (khz >= bands[i].lo * 100 && khz <= bands[i].hi * 100) return bands[i].band;
	return 0;
}

int32_t scan_khz_of_earfcn(unsigned earfcn)
{
	static const struct { uint16_t first, last; int32_t khz; } bands[] = { /* 1, 2, 3, 4, 7, 23, 25, 30 */
		{0, 599, 2110000}, {600, 1199, 1930000}, {1200, 1949, 1805000}, {1950, 2399, 2110000},
		{2750, 3449, 2620000}, {7500, 7699, 2180000}, {8040, 8689, 1930000}, {9770, 9869, 2350000},
	};
	for (size_t i = 0; i < sizeof(bands) / sizeof(bands[0]); i++)
		if (earfcn >= bands[i].first && earfcn <= bands[i].last)
			return bands[i].khz + 100 * (int32_t)(earfcn - bands[i].first);
	return 0;
}

int32_t scan_earfcn_of_khz(int32_t khz)
{
	static const struct { int band; int32_t first, khz; } bands[] = {
		{1, 0, 2110000}, {2, 600, 1930000}, {3, 1200, 1805000}, {4, 1950, 2110000}, {7, 2750, 2620000}, {23, 7500, 2180000},
		{25, 8040, 1930000}, {30, 9770, 2350000}, {66, 66436, 2110000}, {70, 68336, 1995000},
	};
	const int band = scan_band_of_khz(khz);
	for (size_t i = 0; i < sizeof(bands) / sizeof(bands[0]); i++)
		if (bands[i].band == band) return bands[i].first + (khz - bands[i].khz) / 100;
	return -1;
}

enum scan_downgrade scan_downgrade_verdict(bool lte_prio_set, unsigned lte_prio,
					   bool legacy_prio_set, unsigned legacy_prio)
{
	if (!legacy_prio_set) return SCAN_DOWNGRADE_NONE;
	if (!lte_prio_set) return SCAN_DOWNGRADE_LEGACY_ONLY;
	return legacy_prio > lte_prio ? SCAN_DOWNGRADE_PREFERS_LEGACY : SCAN_DOWNGRADE_NONE;
}

const char *scan_downgrade_name(enum scan_downgrade v)
{
	switch (v) {
	case SCAN_DOWNGRADE_LEGACY_ONLY: return "legacy only";
	case SCAN_DOWNGRADE_PREFERS_LEGACY: return "prefers legacy";
	default: return "none";
	}
}

bool scan_sib1_incomplete(unsigned n_sched)
{
	return n_sched < 2;
}

unsigned scan_sib1_anomalies(bool decoded, unsigned n_sched, unsigned nplmn, bool barred, unsigned tac)
{
	if (!decoded) return 0;
	unsigned a = 0;
	if (nplmn > 1) a |= SCAN_SIB1_ANOM_MULTI_PLMN;
	if (barred && n_sched > 0) a |= SCAN_SIB1_ANOM_BARRED_SI;
	if (tac == 0 || tac == 0xffffU) a |= SCAN_SIB1_ANOM_TAC;
	return a;
}

unsigned scan_si_schedule_anomalies(unsigned n_sched, unsigned window_ms, const unsigned *period_frames)
{
	if (!window_ms || !period_frames) return SCAN_SI_ANOM_NONE;
	unsigned flags = SCAN_SI_ANOM_NONE;
	for (unsigned i = 0; i < n_sched; i++) {
		const unsigned t = period_frames[i] * 10U; /* radio frames -> subframes */
		if (!t) continue; /* entry without a period: nothing to compare */
		const unsigned x = i * window_ms; /* this message's window starts at x (subframes) */
		if (x + window_ms > t) flags |= SCAN_SI_ANOM_WINDOW_OVERFLOW;
	}
	return flags;
}

uint64_t scan_si_unseen(uint64_t announced_mask, uint64_t seen_mask)
{
	/* Only the SIB numbers the scanner decodes: SIB3, SIB5, SIB6, SIB7 (bits 3, 5, 6, 7). */
	static const uint64_t ours = (1ULL << 3) | (1ULL << 5) | (1ULL << 6) | (1ULL << 7);
	return announced_mask & ours & ~seen_mask;
}

bool scan_si_unseen_counts(uint64_t announced_mask, uint64_t seen_mask, float snr_db)
{
	return snr_db >= 10.0f && scan_si_unseen(announced_mask, seen_mask) != 0;
}

unsigned scan_priority_hints(bool lte_prio_set, unsigned lte_prio,
			     bool legacy_prio_set, unsigned legacy_prio)
{
	unsigned h = SCAN_PRIO_HINT_NONE;
	if (legacy_prio_set && legacy_prio == 0) h |= SCAN_PRIO_HINT_LEGACY_ZERO;
	if (lte_prio_set && lte_prio == 0 && legacy_prio_set && legacy_prio > 0) h |= SCAN_PRIO_HINT_LTE_ZERO;
	return h;
}

unsigned scan_cell_identity_anomalies(int32_t khz, unsigned sib1_band, int pci)
{
	unsigned a = SCAN_ID_ANOM_NONE;
	const int band_of_freq = scan_band_of_khz(khz);
	if (band_of_freq && sib1_band && (unsigned)band_of_freq != sib1_band) a |= SCAN_ID_ANOM_BAND;
	if (pci < 0 || pci > 503) a |= SCAN_ID_ANOM_PCI;
	return a;
}

bool scan_cell_flagged(bool sib1_incomplete, unsigned sib1_anom, unsigned si_anom, bool si_unseen,
		       unsigned prio_hints, unsigned id_anom)
{
	return sib1_incomplete || (sib1_anom & ~(unsigned)SCAN_SIB1_ANOM_MULTI_PLMN) || si_anom || si_unseen || prio_hints || id_anom;
}

static bool mib_vote_valid(const struct scan_mib_vote *v)
{
	return v->nprb > 0 && (v->ports == 1 || v->ports == 2 || v->ports == 4);
}

bool scan_mib_combine(const struct scan_mib_vote *v, int n, int min_agree, struct scan_mib_vote *out)
{
	if (min_agree <= 0) min_agree = 2;
	for (int i = 0; i < n; i++) {
		if (!mib_vote_valid(&v[i])) continue;
		int agree = 0, last = i;
		for (int j = i; j < n; j++) {
			if (mib_vote_valid(&v[j]) && v[j].nprb == v[i].nprb && v[j].ports == v[i].ports &&
			    v[j].phich_res == v[i].phich_res && v[j].phich_ext == v[i].phich_ext) {
				agree++;
				last = j;
			}
		}
		if (agree >= min_agree) {
			if (out) *out = v[last];
			return true;
		}
	}
	return false;
}

/* RNTI chase: the RNTIs a UE uses in random access (36.321 5.1.4/5.1.5), host-buildable. */

uint16_t scan_rnti_ra_rnti(unsigned t_id, unsigned f_id)
{
	if (t_id > 9 || f_id > 5) return 0;
	return (uint16_t)(1U + t_id + 10U * f_id);
}

/* RAR MAC PDU (36.321 6.2.2): subheaders back to back (E = more, T = 1 RAR entry / 0 backoff indicator,
 * RAPID = 6 bits), then the 6-byte payload of each RAR entry in order: TA (11 bits across payload[0] and
 * payload[1]), UL grant (20 bits), T-CRNTI (16 bits) = payload[4] << 8 | payload[5].
 * Same layout as esp_sdr_rar_parse (components/lte_phy/mac_pdu.c); the copy here is standalone so
 * scan_verdict.c builds on the PC without the PHY. */
uint16_t scan_rnti_rar_tcrnti(const uint8_t *pdu, size_t len, unsigned rapid)
{
	if (!pdu || len < 2) return 0;
	size_t nhead = 0, nrar = 0;
	for (;;) {
		if (nhead >= len) return 0;
		const uint8_t h = pdu[nhead++];
		if (h & 0x40U) nrar++;
		if (!(h & 0x80U)) break;
	}
	if (nrar == 0 || len - nhead < 6 * nrar) return 0;
	const uint8_t *pay = pdu + nhead;
	for (size_t i = 0; i < nhead; i++) {
		const uint8_t h = pdu[i];
		if (!(h & 0x40U)) continue; /* backoff indicator header: no payload */
		const unsigned rap = h & 0x3fU;
		if (rap == rapid || rapid == 0x3fU) return (uint16_t)((uint16_t)pay[4] << 8 | pay[5]);
		pay += 6;
	}
	return 0;
}

/* FDD format 0 PRACH subframes per configuration index (36.211 table 5.7.1-2), bit i = subframe i; the
 * same table as esp_sdr_prach_format0_opportunity (components/lte_phy/system_info.c). */
static const uint16_t prach_subframes[16] = {
	0x002, 0x010, 0x080, 0x002, 0x010, 0x080, 0x042, 0x084,
	0x108, 0x092, 0x124, 0x248, 0x155, 0x2aa, 0x3ff, 0x200,
};

unsigned scan_rnti_ra_list(unsigned prach_index, unsigned sfn_parity, uint16_t *out, unsigned cap)
{
	if (prach_index >= 16 || ((sfn_parity & 1U) && (prach_index < 3 || prach_index == 15))) return 0;
	unsigned n = 0;
	for (unsigned sf = 0; sf < 10; sf++) {
		if (!((prach_subframes[prach_index] >> sf) & 1U)) continue;
		if (n < cap && out) out[n] = scan_rnti_ra_rnti(sf, 0);
		n++;
	}
	return n < cap ? n : cap;
}

bool scan_null_cipher(bool eea_set, unsigned eea)
{
	return eea_set && eea == 0; /* EEA0: cipheringAlgorithm 0, no ciphering */
}

bool scan_redirect_downgrade(unsigned rat)
{
	return rat == 2 || rat == 3 || rat == 4; /* geran, utra-fdd, utra-tdd: not an LTE carrier */
}

const char *scan_redirect_name(unsigned rat)
{
	static const char *const names[] = { "none", "eutra", "geran", "utra-fdd", "utra-tdd", "cdma-hrpd",
					     "cdma-1xrtt" };
	return rat < sizeof(names) / sizeof(names[0]) ? names[rat] : "none";
}

/* IMSI request tracker (Rayhunter imsi_requested), DL view. */

bool scan_imsi_is_imsi_type(unsigned identity_type)
{
	return identity_type == 1 || identity_type == 2; /* IMSI, IMEI (IMEISV = 3 is routine) */
}

void scan_imsi_init(struct scan_imsi_tracker *t)
{
	if (t) *t = (struct scan_imsi_tracker){0};
}

enum scan_imsi_verdict scan_imsi_on(struct scan_imsi_tracker *t, enum scan_imsi_event ev)
{
	if (!t) return SCAN_IMSI_NONE;
	switch (ev) {
	case SCAN_IMSI_IDENTITY:
		if (t->auth_seen) return SCAN_IMSI_HIGH;	/* identity requested after auth */
		if (t->disconnected) return SCAN_IMSI_HIGH;	/* identity requested without an attach */
		t->pending = 1;
		t->since_identity = 0;
		return SCAN_IMSI_NONE;
	case SCAN_IMSI_AUTH:
		t->auth_seen = 1;
		t->pending = 0;
		t->disconnected = 0;
		return SCAN_IMSI_NONE;
	case SCAN_IMSI_DISCONNECT:
		if (t->pending && !t->auth_seen) {	/* disconnect after identity, no auth */
			t->disconnected = 1;
			t->pending = 0;
			return SCAN_IMSI_HIGH;
		}
		t->disconnected = 1;
		t->pending = 0;
		return SCAN_IMSI_NONE;
	default: /* OTHER */
		if (t->pending && !t->auth_seen && ++t->since_identity >= SCAN_IMSI_TIMEOUT) {
			t->pending = 0;
			t->since_identity = 0;
			return SCAN_IMSI_INFO;
		}
		return SCAN_IMSI_NONE;
	}
}

enum scan_imsi_event scan_imsi_event_for_nas(unsigned emm_type, unsigned identity_type)
{
	switch (emm_type) {
	case 0x52:	/* S3_LTE_EMM_AUTHENTICATION_REQUEST */
	case 0x42:	/* S3_LTE_EMM_ATTACH_ACCEPT */
		return SCAN_IMSI_AUTH;
	case 0x44:	/* S3_LTE_EMM_ATTACH_REJECT */
		return SCAN_IMSI_DISCONNECT;
	case 0x55:	/* S3_LTE_EMM_IDENTITY_REQUEST */
		return scan_imsi_is_imsi_type(identity_type) ? SCAN_IMSI_IDENTITY : SCAN_IMSI_OTHER;
	default:
		return SCAN_IMSI_OTHER;
	}
}

/* Detection engine: one verdict per cell, worst finding first. */

enum scan_cell_verdict scan_detect(const struct scan_signals *s)
{
	if (!s) return SCAN_CELL_CLEAN;
	if (s->null_cipher) return SCAN_CELL_CIPHER_STRIPPED;
	if (s->imsi_high) return SCAN_CELL_IDENTITY_ASKED;
	if (scan_redirect_downgrade(s->redirect_rat)) return SCAN_CELL_REDIRECT;
	if (s->downgrade) return SCAN_CELL_DOWNGRADE;
	if (s->legacy_only) return SCAN_CELL_LEGACY_ONLY;
	if (s->hint) return SCAN_CELL_HINT;
	if (s->unread) return SCAN_CELL_NOT_READ;
	return SCAN_CELL_CLEAN;
}

const char *scan_cell_verdict_name(enum scan_cell_verdict v)
{
	switch (v) {
	case SCAN_CELL_CIPHER_STRIPPED: return "cipher stripped";
	case SCAN_CELL_IDENTITY_ASKED: return "identity asked";
	case SCAN_CELL_REDIRECT: return "redirect";
	case SCAN_CELL_DOWNGRADE: return "downgrade";
	case SCAN_CELL_LEGACY_ONLY: return "legacy only";
	case SCAN_CELL_HINT: return "hint";
	case SCAN_CELL_NOT_READ: return "not read";
	default: return "clean";
	}
}

enum scan_cell_verdict scan_detect_worst(const enum scan_cell_verdict *v, int n)
{
	enum scan_cell_verdict worst = SCAN_CELL_CLEAN;
	for (int i = 0; i < n; i++)
		if (v[i] > worst) worst = v[i];
	return worst;
}

const char *scan_worst_name(const enum scan_cell_verdict *v, int n)
{
	return n > 0 ? scan_cell_verdict_name(scan_detect_worst(v, n)) : "none";
}

enum scan_details_reason scan_mib_accept(int nprb, int ports, enum cs_layout layout)
{
	if (layout == CS_TDD_NORMAL || layout == CS_TDD_EXT) return SCAN_DETAILS_TDD;
	if (layout == CS_FDD_EXT) return SCAN_DETAILS_EXT_CP;
	if (nprb <= 0) return SCAN_DETAILS_NO_MIB;
	/* 10 MHz (50 PRB) any 2/4 ports; 15/20 MHz (75/100 PRB) any 2/4 ports (needs PSRAM, checked by the caller). */
	if (nprb != 50 && nprb != 75 && nprb != 100) return SCAN_DETAILS_WIDTH;
	if (ports == 1) return SCAN_DETAILS_PORTS;
	return SCAN_DETAILS_OK;
}

const char *scan_details_text(enum scan_details_reason r)
{
	switch (r) {
	case SCAN_DETAILS_TDD: return "TDD: not supported";
	case SCAN_DETAILS_EXT_CP: return "extended CP: not supported";
	case SCAN_DETAILS_NO_MIB: return "no MIB (weak?)";
	case SCAN_DETAILS_WIDTH: return "details: 10, 15 and 20 MHz cells only for now";
	case SCAN_DETAILS_PORTS: return "details: 2- and 4-port cells only for now";
	case SCAN_DETAILS_OK: return "no SIB1 (weak?)";
	}
	return "no SIB1 (weak?)";
}
