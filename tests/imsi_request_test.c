/* IMSI request tracker (scan_verdict.c, scan_imsi_on) and the NAS Identity Request parse
 * (components/modem/lte_ue/s3_lte_nas.c: s3_lte_nas_parse identity_type). Host-side, no ESP-IDF, no radio.
 *
 * Golden NAS/RRC payloads encoded with asn1tools from tests/vectors/rrc_8_6_0.asn (TS 36.331 V8.12.0)
 * and built as TS 24.301 EMM plain messages (security header 0 | protocol discriminator 7):
 *   DL-DCCH dlInformationTransfer carrying NAS Identity Request IMSI  -> 08 00 18 3a a8 08
 *   NAS Identity Request: 07 55 01 (plain)  /  IMEI: 07 55 02  /  IMEISV: 07 55 03
 *   NAS Authentication Request: 07 52 ...  /  Attach Accept: 07 42 ...
 *
 * Build and run (from the repo root, no ESP-IDF and no radio):
 *   cc -std=c11 -O0 -Wall -Wextra -I tests -I apps/cell_scan/main -I components/modem/lte_ue \
 *      tests/imsi_request_test.c apps/cell_scan/main/scan_verdict.c components/modem/lte_ue/s3_lte_dl.c \
 *      components/modem/lte_ue/s3_lte_nas.c components/common/lte_sec/s3_lte_sec.c -o /tmp/imsi_request_test
 * The linker needs two symbols of the softsim (not exercised here); they are stubbed in this file.
 */
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "s3_lte_dl.h"
#include "s3_lte_nas.h"
#include "scan_verdict.h"

/* stubs for the softsim symbols s3_lte_nas.c / s3_lte_sec.c reference (never called here) */
int aes_128_encrypt_block(const uint8_t *k, const uint8_t *i, uint8_t *o) { (void)k; (void)i; (void)o; return 0; }
int s3_softsim_authenticate(const struct s3_softsim_profile *profile, struct s3_softsim_sequence *sequence,
			    const uint8_t rand[16], const uint8_t autn[16], struct s3_softsim_response *response)
{ (void)profile; (void)sequence; (void)rand; (void)autn; (void)response; return -1; }

/* the RRC DL-DCCH message (dlInformationTransfer) that carries the NAS Identity Request IMSI */
static const uint8_t RRC_DLINFO_IDREQ[] = { 0x08, 0x00, 0x18, 0x3a, 0xa8, 0x08 };
static const uint8_t NAS_IDREQ_IMSI[] = { 0x07, 0x55, 0x01 };
static const uint8_t NAS_IDREQ_IMEI[] = { 0x07, 0x55, 0x02 };
static const uint8_t NAS_IDREQ_IMEISV[] = { 0x07, 0x55, 0x03 };
/* TS 24.301 EMM Authentication Request (36 bytes): 07 52 | KSI+spare | RAND (16) | len 16 | AUTN (16) */
static uint8_t NAS_AUTH_REQ[36];
static void make_auth_req(void)
{
	NAS_AUTH_REQ[0] = 0x07;
	NAS_AUTH_REQ[1] = 0x52;
	NAS_AUTH_REQ[2] = 0x00;	/* KSI and spare half octet */
	for (int i = 3; i < 19; i++) NAS_AUTH_REQ[i] = (uint8_t)(0xa0 + i);
	NAS_AUTH_REQ[19] = 16;	/* AUTN length */
	for (int i = 20; i < 36; i++) NAS_AUTH_REQ[i] = (uint8_t)(0xb0 + i);
}

static enum scan_imsi_event event_of(const uint8_t *nas, size_t len, bool *is_imsi_type)
{
	struct s3_lte_nas_dl m;
	*is_imsi_type = false;
	if (s3_lte_nas_parse(nas, len, &m) != 0) return SCAN_IMSI_OTHER;
	const enum scan_imsi_event ev = scan_imsi_event_for_nas(m.type, m.identity_type);
	*is_imsi_type = ev == SCAN_IMSI_IDENTITY;
	return ev;
}

int main(void)
{
	int fail = 0;
	make_auth_req();

	/* NAS parse: the Identity Request carries the requested identity type */
	struct s3_lte_nas_dl m;
	if (s3_lte_nas_parse(NAS_IDREQ_IMSI, sizeof(NAS_IDREQ_IMSI), &m) != 0 ||
	    m.type != S3_LTE_EMM_IDENTITY_REQUEST || m.identity_type != 1) {
		printf("FAIL: NAS Identity Request IMSI type (type %u id %u)\n", m.type, m.identity_type);
		fail++;
	}
	if (s3_lte_nas_parse(NAS_IDREQ_IMEI, sizeof(NAS_IDREQ_IMEI), &m) != 0 || m.identity_type != 2 ||
	    s3_lte_nas_parse(NAS_IDREQ_IMEISV, sizeof(NAS_IDREQ_IMEISV), &m) != 0 || m.identity_type != 3) {
		printf("FAIL: NAS Identity Request IMEI / IMEISV type\n");
		fail++;
	}
	if (!scan_imsi_is_imsi_type(1) || !scan_imsi_is_imsi_type(2) || scan_imsi_is_imsi_type(3) ||
	    scan_imsi_is_imsi_type(0)) {
		printf("FAIL: only IMSI (1) and IMEI (2) count, IMEISV (3) does not\n");
		fail++;
	}

	/* the RRC DLInformationTransfer golden carries the NAS Identity Request (IMSI) through s3_lte_rrc_dl_dcch */
	uint8_t nas[64];
	struct s3_lte_rrc_dl hdr;
	const int n = s3_lte_rrc_dl_dcch(RRC_DLINFO_IDREQ, sizeof(RRC_DLINFO_IDREQ), &hdr, nas, sizeof(nas));
	if (n != 3 || memcmp(nas, NAS_IDREQ_IMSI, 3) != 0 || hdr.message != S3_LTE_RRC_DL_INFORMATION_TRANSFER) {
		printf("FAIL: DL-DCCH dlInformationTransfer carrying the NAS Identity Request\n");
		fail++;
	}

	/* the rule's NAS message-type constants match TS 24.301 (s3_lte_nas.h enum) */
	if (S3_LTE_EMM_AUTHENTICATION_REQUEST != 0x52 || S3_LTE_EMM_ATTACH_ACCEPT != 0x42 ||
	    S3_LTE_EMM_ATTACH_REJECT != 0x44 || S3_LTE_EMM_IDENTITY_REQUEST != 0x55) {
		printf("FAIL: TS 24.301 EMM message types moved\n");
		fail++;
	}

	/* the state machine */
	struct scan_imsi_tracker t;
	scan_imsi_init(&t);

	/* a plain identity request (no auth yet, no disconnect): not yet suspicious */
	bool imsi = false;
	enum scan_imsi_event ev = event_of(NAS_IDREQ_IMSI, sizeof(NAS_IDREQ_IMSI), &imsi);
	if (ev != SCAN_IMSI_IDENTITY || !imsi || scan_imsi_on(&t, ev) != SCAN_IMSI_NONE) {
		printf("FAIL: identity request alone is not suspicious\n");
		fail++;
	}
	/* authentication follows: the attach sequence is valid */
	ev = event_of(NAS_AUTH_REQ, sizeof(NAS_AUTH_REQ), &imsi);
	if (ev != SCAN_IMSI_AUTH || scan_imsi_on(&t, ev) != SCAN_IMSI_NONE) {
		printf("FAIL: auth after identity -> valid\n");
		fail++;
	}
	/* an identity request after authentication is suspicious */
	ev = event_of(NAS_IDREQ_IMSI, sizeof(NAS_IDREQ_IMSI), &imsi);
	if (scan_imsi_on(&t, ev) != SCAN_IMSI_HIGH) {
		printf("FAIL: identity requested after auth -> HIGH\n");
		fail++;
	}

	/* identity request then disconnect without auth: the Rayhunter chain */
	scan_imsi_init(&t);
	ev = event_of(NAS_IDREQ_IMSI, sizeof(NAS_IDREQ_IMSI), &imsi);
	(void)scan_imsi_on(&t, ev);
	if (scan_imsi_on(&t, SCAN_IMSI_DISCONNECT) != SCAN_IMSI_HIGH) {
		printf("FAIL: disconnect after identity without auth -> HIGH\n");
		fail++;
	}
	/* an identity request after that disconnect (no attach in between) is suspicious too */
	if (scan_imsi_on(&t, SCAN_IMSI_IDENTITY) != SCAN_IMSI_HIGH) {
		printf("FAIL: identity requested after disconnect -> HIGH\n");
		fail++;
	}

	/* identity request and then no auth within SCAN_IMSI_TIMEOUT messages -> INFO */
	scan_imsi_init(&t);
	scan_imsi_on(&t, SCAN_IMSI_IDENTITY);
	enum scan_imsi_verdict v = SCAN_IMSI_NONE;
	for (int i = 0; i < SCAN_IMSI_TIMEOUT - 1; i++) {
		v = scan_imsi_on(&t, SCAN_IMSI_OTHER);
		if (v != SCAN_IMSI_NONE) {
			printf("FAIL: INFO fired too early at %d\n", i + 1);
			fail++;
			break;
		}
	}
	if (scan_imsi_on(&t, SCAN_IMSI_OTHER) != SCAN_IMSI_INFO) {
		printf("FAIL: INFO after SCAN_IMSI_TIMEOUT messages without auth\n");
		fail++;
	}

	/* an IMEISV request is routine: it is not an identity event (event_of maps it to OTHER) */
	ev = event_of(NAS_IDREQ_IMEISV, sizeof(NAS_IDREQ_IMEISV), &imsi);
	if (ev != SCAN_IMSI_OTHER || imsi) {
		printf("FAIL: IMEISV request is not an IMSI request\n");
		fail++;
	}

	if (fail) printf("%d FAILED\n", fail);
	else printf("imsi request ok\n");
	return fail ? 1 : 0;
}
