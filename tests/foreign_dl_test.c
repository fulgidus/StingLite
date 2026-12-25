/* Foreign UE DL chain (components/modem/lte_ue/s3_lte_dl.c, s3_lte_foreign_dl_mac): MAC demux -> CCCH
 * (RRC DL-CCCH, RRCConnectionSetup) or SRB1 -> RLC AM (free-running, first PDU sets VR(R)) -> PDCP ->
 * RRC DL-DCCH header. Host-side, no ESP-IDF and no radio.
 *
 * Golden RRC payloads encoded with asn1tools from tests/vectors/rrc_8_6_0.asn (TS 36.331, 3GPP V8.12.0):
 *   DL-CCCH rrcConnectionSetup (transaction 1, empty RadioResourceConfigDedicated)  -> 68 00 00
 *   DL-DCCH securityModeCommand (transaction 0, eea0/eia2)                         -> 30 00 20
 *   DL-DCCH rrcConnectionRelease (transaction 2, releaseCause other)               -> 2c 02
 * The MAC PDUs wrap them as DL-SCH subheaders do (a last subheader is E=0: no length field, the SDU
 * runs to the end): header byte R|R|E|LCID (E bit 0x20 off = last, implicit length):
 *   CCCH: [0x00 (LCID 0, E=0), <3 bytes RRC>]
 *   SRB1: [0x01 (LCID 1, E=0), <2-byte AMD PDU header>, <1-byte PDCP header>, <3 bytes RRC>]
 * AMD PDU 10-bit SN 1, D/C=1, E=0: header 0x80 0x01; PDCP SRB header 0x00 (SN 0).
 *
 * Build and run (from the repo root, no ESP-IDF and no radio):
 *   cc -std=c11 -O0 -Wall -Wextra -I components/modem/lte_ue tests/foreign_dl_test.c components/modem/lte_ue/s3_lte_dl.c \
 *      -o /tmp/foreign_dl_test && /tmp/foreign_dl_test
 */
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "s3_lte_dl.h"

static const uint8_t RRC_SETUP[] = { 0x68, 0x00, 0x00 };
static const uint8_t RRC_SMC[] = { 0x30, 0x00, 0x20 };		/* securityModeCommand eea0/eia2 */
static const uint8_t RRC_SMC_EEA2[] = { 0x30, 0x02, 0x20 };	/* securityModeCommand eea2/eia2 */
static const uint8_t RRC_RELEASE[] = { 0x2c, 0x02 };
/* RRCConnectionRelease (transaction 2): redirectedCarrierInfo choice from the ASN.1 (eutra, geran,
 * utra-FDD, utra-TDD), and the same release without one. */
static const uint8_t RRC_REL_EUTRA[] = { 0x2c, 0x22, 0x01, 0x89, 0xc0 };
static const uint8_t RRC_REL_GERAN[] = { 0x2c, 0x22, 0x24, 0x00, 0x18, 0x02, 0x01, 0x00, 0x60 };
static const uint8_t RRC_REL_UTRA_FDD[] = { 0x2c, 0x22, 0x54, 0xe6, 0x00 };
static const uint8_t RRC_REL_UTRA_TDD[] = { 0x2c, 0x22, 0x73, 0xa1, 0x00 };
static const uint8_t RRC_RECONF_EEA0[] = { 0x22, 0x01, 0x10, 0x20 };	/* securityConfigHO eea0/eia2 */
static const uint8_t RRC_RECONF_EEA2[] = { 0x22, 0x01, 0x12, 0x20 };	/* securityConfigHO eea2/eia2 */

int main(void)
{
	int fail = 0;

	/* DL-CCCH golden: RRCConnectionSetup, transaction 1 */
	struct s3_lte_rrc_dl_ccch ccch;
	if (s3_lte_rrc_dl_ccch(RRC_SETUP, sizeof(RRC_SETUP), &ccch) != 0 ||
	    ccch.message != S3_LTE_RRC_CCCH_SETUP || ccch.transaction != 1) {
		printf("FAIL: DL-CCCH RRCConnectionSetup (message %u, txn %u)\n", ccch.message, ccch.transaction);
		fail++;
	}
	if (s3_lte_rrc_dl_ccch(NULL, 0, &ccch) == 0) {
		printf("FAIL: empty CCCH must not parse\n");
		fail++;
	}

	/* DL-DCCH header golden: SecurityModeCommand (6, txn 0) and ConnectionRelease (5, txn 2) */
	struct s3_lte_rrc_dl hdr;
	if (s3_lte_rrc_dl_dcch_header(RRC_SMC, sizeof(RRC_SMC), &hdr) != 0 ||
	    hdr.message != S3_LTE_RRC_DL_SECURITY_MODE_COMMAND || hdr.transaction != 0) {
		printf("FAIL: DL-DCCH SecurityModeCommand header (msg %u txn %u)\n", hdr.message, hdr.transaction);
		fail++;
	}
	if (s3_lte_rrc_dl_dcch_header(RRC_RELEASE, sizeof(RRC_RELEASE), &hdr) != 0 ||
	    hdr.message != S3_LTE_RRC_DL_CONNECTION_RELEASE || hdr.transaction != 2) {
		printf("FAIL: DL-DCCH ConnectionRelease header (msg %u txn %u)\n", hdr.message, hdr.transaction);
		fail++;
	}

	/* MAC: a CCCH SDU (LCID 0) is the RRC DL-CCCH message itself: the RRCConnectionSetup for the
	 * T-CRNTI of a foreign UE starting random access. */
	struct s3_lte_foreign_dl rx;
	memset(&rx, 0, sizeof(rx));
	const uint8_t mac_ccch[] = { 0x00, 0x68, 0x00, 0x00 };
	struct s3_lte_foreign_result res;
	if (s3_lte_foreign_dl_mac(&rx, mac_ccch, sizeof(mac_ccch), &res) != 0 ||
	    res.kind != S3_LTE_FOREIGN_CCCH || !res.ready || res.ccch.message != S3_LTE_RRC_CCCH_SETUP ||
	    res.ccch.transaction != 1) {
		printf("FAIL: foreign MAC CCCH -> RRCConnectionSetup\n");
		fail++;
	}

	/* MAC: an SRB1 SDU (LCID 1) is an AMD PDU; the first one syncs VR(R) to its SN (here 1), its SDU
	 * is a PDCP PDU whose 1-byte header comes off before the RRC DL-DCCH header. */
	memset(&rx, 0, sizeof(rx));
	const uint8_t mac_srb1[] = { 0x01, 0x80, 0x01, 0x00, 0x30, 0x00, 0x20 };
	if (s3_lte_foreign_dl_mac(&rx, mac_srb1, sizeof(mac_srb1), &res) != 0 ||
	    res.kind != S3_LTE_FOREIGN_DCCH || !res.ready ||
	    res.dcch.message != S3_LTE_RRC_DL_SECURITY_MODE_COMMAND || res.dcch.transaction != 0) {
		printf("FAIL: foreign MAC SRB1 -> RLC AM -> PDCP -> SecurityModeCommand\n");
		fail++;
	}

	/* the next SRB1 PDU with SN 2 (the stream continues) delivers its RRC too */
	const uint8_t mac_srb1_next[] = { 0x01, 0x80, 0x02, 0x00, 0x2c, 0x02 };
	if (s3_lte_foreign_dl_mac(&rx, mac_srb1_next, sizeof(mac_srb1_next), &res) != 0 ||
	    res.kind != S3_LTE_FOREIGN_DCCH || !res.ready ||
	    res.dcch.message != S3_LTE_RRC_DL_CONNECTION_RELEASE || res.dcch.transaction != 2) {
		printf("FAIL: second SRB1 PDU (SN 2) -> ConnectionRelease\n");
		fail++;
	}

	/* a MAC PDU with only a Timing Advance CE (LCID 29, no SDU) yields nothing and does not crash */
	memset(&rx, 0, sizeof(rx));
	const uint8_t mac_ta[] = { 0x1d, 0x00 };
	if (s3_lte_foreign_dl_mac(&rx, mac_ta, sizeof(mac_ta), &res) != 0 ||
	    res.kind != S3_LTE_FOREIGN_NONE) {
		printf("FAIL: TA only -> none\n");
		fail++;
	}

	/* null cipher: the SecurityModeCommand / securityConfigHO asking for EEA0 */
	struct s3_lte_rrc_sec sec;
	if (s3_lte_rrc_reconfig_security(RRC_RECONF_EEA0, sizeof(RRC_RECONF_EEA0), &sec) != 0 ||
	    sec.eea != 0 || sec.eia != 2) {
		printf("FAIL: securityConfigHO eea0/eia2 (rc ok, eea %u eia %u)\n", sec.eea, sec.eia);
		fail++;
	}
	if (s3_lte_rrc_reconfig_security(RRC_RECONF_EEA2, sizeof(RRC_RECONF_EEA2), &sec) != 0 ||
	    sec.eea != 2 || sec.eia != 2) {
		printf("FAIL: securityConfigHO eea2/eia2 (eea %u eia %u)\n", sec.eea, sec.eia);
		fail++;
	}
	if (!s3_lte_sec_null_cipher(true, 0) || s3_lte_sec_null_cipher(true, 2) || s3_lte_sec_null_cipher(false, 0)) {
		printf("FAIL: null cipher rule (eea_set, eea)\n");
		fail++;
	}
	struct s3_lte_rrc_smc smc;
	if (s3_lte_rrc_security_mode_command(RRC_SMC, sizeof(RRC_SMC), &smc) != 0 || smc.eea != 0 ||
	    s3_lte_rrc_security_mode_command(RRC_SMC_EEA2, sizeof(RRC_SMC_EEA2), &smc) != 0 || smc.eea != 2) {
		printf("FAIL: SecurityModeCommand cipheringAlgorithm (eea0 / eea2)\n");
		fail++;
	}

	/* end to end in the foreign chain: an SRB1 PDU carrying the EEA0 SecurityModeCommand is a null
	 * cipher, the EEA2 one is not, and an RRCConnectionReconfiguration with securityConfigHO eea0 is. */
	memset(&rx, 0, sizeof(rx));
	const uint8_t mac_smc_eea0[] = { 0x01, 0x80, 0x01, 0x00, 0x30, 0x00, 0x20 };
	if (s3_lte_foreign_dl_mac(&rx, mac_smc_eea0, sizeof(mac_smc_eea0), &res) != 0 ||
	    !res.ready || !s3_lte_foreign_null_cipher(&res)) {
		printf("FAIL: foreign SMC eea0 -> null cipher\n");
		fail++;
	}
	memset(&rx, 0, sizeof(rx));
	const uint8_t mac_smc_eea2[] = { 0x01, 0x80, 0x01, 0x00, 0x30, 0x02, 0x20 };
	if (s3_lte_foreign_dl_mac(&rx, mac_smc_eea2, sizeof(mac_smc_eea2), &res) != 0 ||
	    !res.ready || s3_lte_foreign_null_cipher(&res)) {
		printf("FAIL: foreign SMC eea2 -> not null cipher\n");
		fail++;
	}
	memset(&rx, 0, sizeof(rx));
	const uint8_t mac_reconf_eea0[] = { 0x01, 0x80, 0x01, 0x00, 0x22, 0x01, 0x10, 0x20 };
	if (s3_lte_foreign_dl_mac(&rx, mac_reconf_eea0, sizeof(mac_reconf_eea0), &res) != 0 ||
	    !res.ready || !s3_lte_foreign_null_cipher(&res)) {
		printf("FAIL: foreign reconfiguration securityConfigHO eea0 -> null cipher\n");
		fail++;
	}
	memset(&rx, 0, sizeof(rx));
	const uint8_t mac_reconf_eea2[] = { 0x01, 0x80, 0x01, 0x00, 0x22, 0x01, 0x12, 0x20 };
	if (s3_lte_foreign_dl_mac(&rx, mac_reconf_eea2, sizeof(mac_reconf_eea2), &res) != 0 ||
	    !res.ready || s3_lte_foreign_null_cipher(&res)) {
		printf("FAIL: foreign reconfiguration securityConfigHO eea2 -> not null cipher\n");
		fail++;
	}
	/* a ConnectionRelease is not a null cipher */
	memset(&rx, 0, sizeof(rx));
	if (s3_lte_foreign_dl_mac(&rx, mac_srb1_next, sizeof(mac_srb1_next), &res) != 0 ||
	    s3_lte_foreign_null_cipher(&res)) {
		printf("FAIL: ConnectionRelease -> not null cipher\n");
		fail++;
	}

	/* connection redirect: the RRCConnectionRelease's redirectedCarrierInfo RAT */
	const struct {
		const uint8_t *rrc;
		size_t len;
		uint8_t want;
		const char *what;
	} rels[] = {
		{ RRC_RELEASE, sizeof(RRC_RELEASE), S3_LTE_REDIRECT_NONE, "release with no redirect" },
		{ RRC_REL_EUTRA, sizeof(RRC_REL_EUTRA), S3_LTE_REDIRECT_EUTRA, "redirect eutra" },
		{ RRC_REL_GERAN, sizeof(RRC_REL_GERAN), S3_LTE_REDIRECT_GERAN, "redirect geran" },
		{ RRC_REL_UTRA_FDD, sizeof(RRC_REL_UTRA_FDD), S3_LTE_REDIRECT_UTRA_FDD, "redirect utra-fdd" },
		{ RRC_REL_UTRA_TDD, sizeof(RRC_REL_UTRA_TDD), S3_LTE_REDIRECT_UTRA_TDD, "redirect utra-tdd" },
	};
	for (size_t i = 0; i < sizeof(rels) / sizeof(rels[0]); i++) {
		struct s3_lte_rrc_redirect rr;
		const int rc = s3_lte_rrc_release_redirect(rels[i].rrc, rels[i].len, &rr);
		if (rc != 0 || rr.rat != rels[i].want || rr.transaction != 2) {
			printf("FAIL: %s (rc %d rat %u txn %u)\n", rels[i].what, rc, rr.rat, rr.transaction);
			fail++;
		}
	}

	/* end to end: a foreign SRB1 PDU carrying the ConnectionRelease with a GERAN redirect */
	memset(&rx, 0, sizeof(rx));
	const uint8_t mac_rel_geran[] = { 0x01, 0x80, 0x01, 0x00, 0x2c, 0x22, 0x24, 0x00,
					  0x18, 0x02, 0x01, 0x00, 0x60 };
	if (s3_lte_foreign_dl_mac(&rx, mac_rel_geran, sizeof(mac_rel_geran), &res) != 0 || !res.ready ||
	    s3_lte_foreign_redirect(&res) != S3_LTE_REDIRECT_GERAN || s3_lte_foreign_null_cipher(&res)) {
		printf("FAIL: foreign ConnectionRelease geran -> redirect geran, not a null cipher\n");
		fail++;
	}
	memset(&rx, 0, sizeof(rx));
	const uint8_t mac_rel_eutra[] = { 0x01, 0x80, 0x01, 0x00, 0x2c, 0x22, 0x01, 0x89, 0xc0 };
	if (s3_lte_foreign_dl_mac(&rx, mac_rel_eutra, sizeof(mac_rel_eutra), &res) != 0 || !res.ready ||
	    s3_lte_foreign_redirect(&res) != S3_LTE_REDIRECT_EUTRA) {
		printf("FAIL: foreign ConnectionRelease eutra -> redirect eutra\n");
		fail++;
	}
	/* a SecurityModeCommand is not a redirect */
	memset(&rx, 0, sizeof(rx));
	if (s3_lte_foreign_dl_mac(&rx, mac_smc_eea0, sizeof(mac_smc_eea0), &res) != 0 ||
	    s3_lte_foreign_redirect(&res) != S3_LTE_REDIRECT_NONE) {
		printf("FAIL: SecurityModeCommand is not a redirect\n");
		fail++;
	}

	if (fail) printf("%d FAILED\n", fail);
	else printf("foreign dl chain ok\n");
	return fail ? 1 : 0;
}
