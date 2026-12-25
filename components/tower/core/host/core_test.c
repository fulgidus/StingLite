/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Host peer test for the tower network-side EMM (tower_core) against the UE SoftSIM's real USIM
 * engine (onomondo milenage_usim_check -- the exact Milenage the chip runs for Authentication; the
 * test's ue_authenticate() mirrors s3_softsim_authenticate line for line). The HSS vector, the
 * Authentication Request, the Authentication Response check and the SQN resync run end to end.
 *
 * Keys are the 3GPP TS 35.208 Test Set 1 published values, NOT a real SIM. The Authentication
 * Request bytes are also written for an independent tshark (nas-eps) decode in build.sh. */

#include "tower_core.h"
#include "tower_dl.h"
#include "s3_lte_sec.h"

#pragma push_macro("__must_check")
#undef __must_check
#include "milenage/milenage_usim.h"
#include "crypto/aes.h"
#pragma pop_macro("__must_check")

#include <stdio.h>
#include <string.h>
#include <errno.h>

/* Provided to Milenage and lte_sec (the firmware uses s3_softsim.c / tower_crypto.c). */
int aes_128_encrypt_block(const uint8_t *key, const uint8_t *input, uint8_t *output)
{
	void *ctx = aes_encrypt_init(key, 16);
	if (!ctx) return -ENOMEM;
	aes_encrypt(ctx, input, output);
	aes_encrypt_deinit(ctx);
	return 0;
}
void ss_memzero(void *ptr, size_t len)
{
	volatile uint8_t *b = ptr;
	while (len--) *b++ = 0;
}

static int failures;
static void check(int ok, const char *name)
{
	printf("  %-46s %s\n", name, ok ? "ok" : "FAIL");
	if (!ok) failures++;
}
static int hex(const char *s, uint8_t *out, size_t n)
{
	for (size_t i = 0; i < n; i++) {
		unsigned v;
		if (sscanf(s + 2 * i, "%2x", &v) != 1) return -1;
		out[i] = (uint8_t)v;
	}
	return 0;
}

/* The UE SoftSIM's USIM response (mirror of s3_softsim_authenticate): 0 with RES/CK/IK, -EAGAIN
 * with AUTS, -EACCES on a MAC mismatch. */
static int ue_authenticate(const uint8_t k[16], const uint8_t opc[16], uint64_t slots[32],
			   const uint8_t rand[16], const uint8_t autn[16],
			   uint8_t res[8], uint8_t ck[16], uint8_t ik[16], uint8_t auts[14])
{
	struct milenage_key_data keys = {0};
	struct milenage_seq_data state = {.delta = 1ULL << 28};
	struct milenage_result r = {0};
	memcpy(keys.k, k, 16);
	memcpy(keys.opc, opc, 16);
	memcpy(state.seq, slots, sizeof(state.seq));
	switch (milenage_usim_check(&keys, &state, &r, rand, autn)) {
	case 0:
		memcpy(slots, state.seq, sizeof(state.seq));
		memcpy(res, r.res, 8); memcpy(ck, r.ck, 16); memcpy(ik, r.ik, 16);
		return 0;
	case -2: memcpy(auts, r.auts, 14); return -EAGAIN;
	case -3: return -EACCES;
	default: return -EIO;
	}
}

/* The UE's Attach Request on the wire (TS 24.301 8.2.4): the exact bytes s3_lte_attach.c packs. */
static size_t build_attach_request(const char *imsi, uint8_t *out)
{
	uint8_t nas[22] = {
		0x07, 0x41, 0x71,
		8, 0x09, 0, 0, 0, 0, 0, 0, 0,	/* EPS mobile identity: odd IMSI. */
		2, 0xa0, 0x20,			/* UE network capability: EEA0/EEA2, EIA2. */
		0, 5, 0x02, 0x01, 0xd0, 0x11, 0xd1,
	};
	nas[4] |= (uint8_t)(imsi[0] - '0') << 4;
	for (unsigned i = 1; i < 15; i += 2)
		nas[5 + i / 2] = (imsi[i] - '0') | ((imsi[i + 1] - '0') << 4);
	memcpy(out, nas, sizeof(nas));
	return sizeof(nas);
}

/* Write n MSB-first UPER bits of val into buf at bitpos; returns the new bit position. */
static size_t bw(uint8_t *buf, size_t bitpos, uint32_t val, unsigned n)
{
	for (unsigned i = 0; i < n; i++)
		if ((val >> (n - 1 - i)) & 1U) buf[(bitpos + i) >> 3] |= (uint8_t)(0x80U >> ((bitpos + i) & 7U));
	return bitpos + n;
}

/* RRCConnectionSetupComplete-r8 with an OPTIONAL registeredMME before the NAS. mme: 0 none, 1 present
 * without plmn-Identity, 2 present with plmn + 2-digit MNC, 3 present with plmn + 3-digit MNC. */
static size_t build_sc_mme(const uint8_t *nas, size_t n, int mme, uint8_t *out)
{
	memset(out, 0, 160);
	size_t p = 0;
	p = bw(out, p, 0, 1); p = bw(out, p, 4, 4);		/* message c1 = rrcConnectionSetupComplete */
	p = bw(out, p, 0, 2); p = bw(out, p, 0, 1); p = bw(out, p, 0, 2);	/* txid, critExt c1, -r8 */
	p = bw(out, p, mme ? 1 : 0, 1); p = bw(out, p, 0, 1); p = bw(out, p, 0, 3);	/* regMME?, nonCrit?, PLMN 1 */
	if (mme) {
		if (mme == 1) {
			p = bw(out, p, 0, 1);			/* plmn-Identity absent */
		} else {
			p = bw(out, p, 1, 1); p = bw(out, p, 1, 1); p = bw(out, p, 0x001, 12);	/* plmn, mcc 0-0-1 */
			if (mme == 2) { p = bw(out, p, 0, 1); p = bw(out, p, 0x01, 8); }		/* mnc 0-1 */
			else { p = bw(out, p, 1, 1); p = bw(out, p, 0x012, 12); }		/* mnc 0-1-2 */
		}
		p = bw(out, p, 0x8001, 16); p = bw(out, p, 0x01, 8);	/* mmegi, mmec: made up */
	}
	p = bw(out, p, 0, 1); p = bw(out, p, n, 7);		/* dedicatedInfoNAS length (short form) */
	for (size_t i = 0; i < n; i++) p = bw(out, p, nas[i], 8);
	return (p + 7) / 8;
}

int main(void)
{
	printf("=== tower_core peer test (TS 35.208 Set 1, UE USIM peer) ===\n");

	struct tower_sub sub = { .amf = {0x80, 0x00}, .sqn = 32 };
	strcpy(sub.imsi, "001010000000001");
	hex("465b5ce8b199b49faa5f0a2ee238a6bc", sub.key, 16);
	hex("cd63cb71954a9f4e48a5994e37a02baf", sub.opc, 16);	/* OPc from OP, Set 1. */
	uint64_t ue_slots[32] = {0};				/* Fresh UE. */

	uint8_t sn_id[3];
	check(s3_lte_serving_network(1, 1, 2, sn_id) == 0 &&
	      sn_id[0] == 0x00 && sn_id[1] == 0xf1 && sn_id[2] == 0x10, "serving network 001-01 = 00f110");
	/* The tower's PLMN comes from the card: test and private codes only, as the phone side encodes them. */
	uint8_t plmn[3], sn_999[3];
	check(tower_plmn("001010000000001", plmn) == 0 && !memcmp(plmn, sn_id, 3), "card 001-01: PLMN 00 f1 10");
	check(tower_plmn("999700000000001", plmn) == 0 && s3_lte_serving_network(999, 70, 2, sn_999) == 0 &&
	      !memcmp(plmn, sn_999, 3) && plmn[0] == 0x99 && plmn[1] == 0xf9 && plmn[2] == 0x07, "card 999-70: PLMN 99 f9 07");
	check(tower_plmn("208930000000001", plmn) == -EACCES && tower_plmn("310260000000001", plmn) == -EACCES &&
	      tower_plmn("002010000000001", plmn) == -EACCES && tower_plmn("9997", plmn) == -EACCES &&
	      tower_plmn("", plmn) == -EACCES && tower_plmn("001x1", plmn) == -EACCES, "other and malformed IMSIs refused");
	{	/* K_ASME for 999-70, for kasme_check.py's independent calculation (TS 35.208 Set 1: public values). */
		struct tower_sub s = sub;
		struct tower_av v;
		uint8_t r[16];
		hex("23553cbe9637a89d218ae64dae47bf35", r, 16);
		check(tower_hss_vector(&s, 0, r, sn_999, &v) == 0, "HSS vector for 999-70");
		FILE *k = fopen("kasme_99970.txt", "w");
		const struct { const uint8_t *p; size_t n; } out[] = {{s.key, 16}, {s.opc, 16}, {v.rand, 16}, {v.autn, 16},
								      {sn_999, 3}, {v.xres, 8}, {v.kasme, 32}};
		for (size_t i = 0; k && i < sizeof(out) / sizeof(out[0]); i++) {
			for (size_t j = 0; j < out[i].n; j++) fprintf(k, "%02x", out[i].p[j]);
			fputc(i + 1 < sizeof(out) / sizeof(out[0]) ? ' ' : '\n', k);
		}
		if (k) fclose(k);
	}

	/* 1. Attach Request parse + subscriber match. */
	uint8_t att_nas[32];
	size_t att_len = build_attach_request(sub.imsi, att_nas);
	struct tower_attach att;
	check(tower_emm_parse_attach(att_nas, att_len, &att) == 0, "parse Attach Request");
	check(att.imsi_identity && strcmp(att.imsi, sub.imsi) == 0, "Attach Request IMSI parsed");
	check(att.eea == 0xa0 && att.eia == 0x20, "Attach Request UE network capability");
	check(tower_sub_match(&sub, &att), "configured subscriber matches");
	struct tower_attach other = att;
	strcpy(other.imsi, "001010000000002");
	check(!tower_sub_match(&sub, &other), "wrong IMSI rejected");
	uint8_t notattach[4] = {0x07, 0x52, 0x00, 0x00};
	check(tower_emm_parse_attach(notattach, 4, &att) == -EPROTONOSUPPORT, "non-Attach rejected");

	/* 2. HSS vector -> Authentication Request -> UE USIM -> Authentication Response. */
	uint8_t rand1[16];
	hex("23553cbe9637a89d218ae64dae47bf35", rand1, 16);	/* Set 1 RAND. */
	struct tower_av av;
	check(tower_hss_vector(&sub, 0, rand1, sn_id, &av) == 0, "HSS vector");

	uint8_t areq[40];
	int areq_len = tower_emm_auth_request(&av, areq, sizeof(areq));
	check(areq_len == 36 && areq[0] == 0x07 && areq[1] == 0x52 && areq[19] == 16 &&
	      memcmp(areq + 3, av.rand, 16) == 0 && memcmp(areq + 20, av.autn, 16) == 0,
	      "Authentication Request built (36 B)");

	uint8_t res[8], ck[16], ik[16], auts[14];
	int ar = ue_authenticate(sub.key, sub.opc, ue_slots, areq + 3, areq + 20, res, ck, ik, auts);
	check(ar == 0, "UE USIM accepts (RES/CK/IK)");
	check(memcmp(res, av.xres, 8) == 0, "UE RES == HSS XRES");

	uint8_t aresp[12];	/* 07 53 08 <RES8>. */
	aresp[0] = 0x07; aresp[1] = 0x53; aresp[2] = 8; memcpy(aresp + 3, res, 8);
	check(tower_emm_verify_auth_response(&av, aresp, 11) == 1, "HSS verifies Authentication Response");
	aresp[3] ^= 1;
	check(tower_emm_verify_auth_response(&av, aresp, 11) == 0, "tampered RES rejected");

	/* K_ASME agrees with an independent UE-side derivation from the same CK/IK. */
	uint8_t kasme_ue[32];
	s3_lte_kasme(ck, ik, sn_id, av.autn, kasme_ue);
	check(memcmp(kasme_ue, av.kasme, 32) == 0, "K_ASME agrees UE/HSS");

	/* 3. SQN resync. Replay a stale HSS SQN: the UE returns an AUTS, the HSS recovers and re-vectors. */
	sub.sqn = 32;			/* Stale: the UE already advanced slot 0 above. */
	struct tower_av av2;
	check(tower_hss_vector(&sub, 0, rand1, sn_id, &av2) == 0, "HSS stale vector");
	int ar2 = ue_authenticate(sub.key, sub.opc, ue_slots, av2.rand, av2.autn, res, ck, ik, auts);
	check(ar2 == -EAGAIN, "UE detects stale SQN (AUTS)");
	uint8_t afail[21];		/* 07 5c 21 30 0e <AUTS14>. */
	afail[0] = 0x07; afail[1] = 0x5c; afail[2] = 21; afail[3] = 0x30; afail[4] = 14;
	memcpy(afail + 5, auts, 14);
	uint8_t cause = 0;
	check(tower_emm_auth_failure(&sub, &av2, afail, 19, &cause) == 1 && cause == 21,
	      "HSS resync from AUTS");
	uint8_t rand3[16];
	hex("000102030405060708090a0b0c0d0e0f", rand3, 16);
	struct tower_av av3;
	check(tower_hss_vector(&sub, 0, rand3, sn_id, &av3) == 0, "HSS re-vector after resync");
	int ar3 = ue_authenticate(sub.key, sub.opc, ue_slots, av3.rand, av3.autn, res, ck, ik, auts);
	check(ar3 == 0 && memcmp(res, av3.xres, 8) == 0, "UE accepts re-vectored challenge");

	/* 4. Downlink SRB1 build for the Auth Request + the STATUS that ACKs the UE's SetupComplete. */
	uint8_t rrc[64];
	int rrc_len = tower_rrc_dl_information_transfer(0, areq, areq_len, rrc, sizeof(rrc));
	check(rrc_len == 39, "DLInformationTransfer(Auth Request) built (39 B)");
	uint8_t pdcp[80];
	int pdcp_len = tower_pdcp_srb1_dl(0, rrc, rrc_len, pdcp, sizeof(pdcp));
	check(pdcp_len == rrc_len + 5 && pdcp[0] == 0, "PDCP SRB1 DL (SN 0, zero MAC-I)");
	uint8_t amd[96];
	int amd_len = tower_rlc_amd(0, true, pdcp, pdcp_len, amd, sizeof(amd));
	check(amd_len == pdcp_len + 2 && (amd[0] & 0xe0U) == 0xa0U, "RLC AMD data PDU, poll set");
	uint8_t mac_auth[64];
	int tbs408 = 51, tbs504 = 63;
	check(tower_mac_dl_srb1(amd, amd_len, tbs408, mac_auth) == tbs408,
	      "Auth Request MAC PDU fits TBS 408 (51 B)");

	/* STATUS + Auth in one PDU is 5 (subheaders) + 2 (STATUS) + 46 (AMD) = 53 > 51: two SF5 PDUs at
	 * TBS 408 (STATUS first), or one at TBS 504. */
	int combined = 5 + 2 + amd_len;
	check(combined == 53 && combined > tbs408 && combined <= tbs504,
	      "STATUS+Auth = 53 B: split at TBS 408 (STATUS first), or one at TBS 504");

	/* 5. registeredMME before dedicatedInfoNAS: a UE with a GUTI sends it. Recover the NAS whatever the
	 * optional fields -- the old reader assumed a fixed bit position and read mid-registeredMME. A
	 * commercial modem sends the layout of mme=2. */
	const char *mme_name[] = {"no registeredMME", "registeredMME without PLMN",
				  "registeredMME + PLMN (2-digit MNC)", "registeredMME + PLMN (3-digit MNC)"};
	for (int mme = 0; mme <= 3; mme++) {
		uint8_t rrc[160], out[160];
		size_t rl = build_sc_mme(att_nas, att_len, mme, rrc);
		int ol = tower_rrc_setup_complete_nas(rrc, rl, out, sizeof(out));
		check(ol == (int)att_len && memcmp(out, att_nas, att_len) == 0, mme_name[mme]);
	}
	/* Security-protected Attach (integrity-only, 0x17 + 4-byte MAC + SN): the reader returns the whole NAS;
	 * the SF5 handler strips the 6-byte header before parse_attach (as tower_attach_begin does). */
	{
		uint8_t sec[128] = {0x17, 0xDE, 0xAD, 0xBE, 0xEF, 0x02};	/* header + MAC + SN, then the Attach */
		memcpy(sec + 6, att_nas, att_len);
		uint8_t rrc[160], out[128];
		size_t rl = build_sc_mme(sec, att_len + 6, 2, rrc);
		int ol = tower_rrc_setup_complete_nas(rrc, rl, out, sizeof(out));
		struct tower_attach att3;
		check(ol == (int)att_len + 6 && out[0] == 0x17 &&
		      tower_emm_parse_attach(out + 6, (size_t)ol - 6, &att3) == 0 && att3.imsi_identity,
		      "registeredMME + integrity-protected NAS: recovered, header-stripped, parses");
	}

	/* The UE's Auth Response (RES of the last, av3, challenge), wrapped as the UL-DCCH
	 * ULInformationTransfer the chip sends, parsed back. */
	uint8_t arsp[11] = {0x07, 0x53, 8};
	memcpy(arsp + 3, res, 8);
	uint8_t uinf[64] = {0x48, 0, 0};		/* 11-bit header; length at bit 11, NAS at bit 19. */
	size_t pos = 11;
	for (int i = 7; i >= 0; i--, pos++)
		if ((11u >> i) & 1u) uinf[pos / 8] |= (uint8_t)(0x80u >> (pos % 8));
	for (size_t j = 0; j < sizeof(arsp); j++)
		for (int i = 7; i >= 0; i--, pos++)
			if ((arsp[j] >> i) & 1u) uinf[pos / 8] |= (uint8_t)(0x80u >> (pos % 8));
	size_t ub = (pos + 7) / 8;
	uint8_t gnas[40];
	int gl = tower_rrc_ul_information_nas(uinf, ub, gnas, sizeof(gnas));
	check(gl == 11 && gnas[0] == 0x07 && gnas[1] == 0x53 &&
	      tower_emm_verify_auth_response(&av3, gnas, gl) == 1,
	      "UL DCCH ingest recovers the Authentication Response (RES verifies)");

	/* Emit the Authentication Request NAS and the RRC DLInformationTransfer for tshark. */
	FILE *f = fopen("auth_request.txt", "w");
	if (f) {
		fprintf(f, "000000");
		for (int i = 0; i < areq_len; i++) fprintf(f, " %02x", areq[i]);
		fprintf(f, "\n");
		fclose(f);
	}
	f = fopen("dl_dcch.txt", "w");
	if (f) {
		fprintf(f, "000000");
		for (int i = 0; i < rrc_len; i++) fprintf(f, " %02x", rrc[i]);
		fprintf(f, "\n");
		fclose(f);
	}
	/* The UL-DCCH RRCConnectionSetupComplete with registeredMME (mme=2, as a commercial modem's) for tshark. */
	f = fopen("ul_dcch_regmme.txt", "w");
	if (f) {
		uint8_t rrc_mme[160];
		size_t rl = build_sc_mme(att_nas, att_len, 2, rrc_mme);
		fprintf(f, "000000");
		for (size_t i = 0; i < rl; i++) fprintf(f, " %02x", rrc_mme[i]);
		fprintf(f, "\n");
		fclose(f);
	}

	printf("\n%s (%d checks failed)\n", failures ? "tower_core: FAIL" : "tower_core: PASS", failures);
	return failures ? 1 : 0;
}
