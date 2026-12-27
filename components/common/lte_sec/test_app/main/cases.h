/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Every function of lte_sec that uses AES or SHA, and Milenage on it. Compiled twice: chip.c, soft.c. */
#include "s3_lte_sec.c"
#include "milenage/milenage.c"

/* Function `what` on key k (65 bytes), input in (n bytes, at least 32), result at out (n + 60 bytes, the last one the return code). */
void CASE(int what, const uint8_t *k, const uint8_t *in, size_t n, uint8_t *out)
{
	const size_t few = n < 16 ? n : 16;
	struct s3_lte_nas_sec nas = {.k_int = {1, 2, 3}, .k_enc = {4, 5, 6}, .state = S3_LTE_NAS_SEC_ACTIVE, .eea = S3_LTE_EEA2, .eia = S3_LTE_EIA2};
	struct s3_lte_as_sec as = {.k_rrc_int = {7, 8, 9}, .k_rrc_enc = {10, 11, 12}, .state = S3_LTE_AS_SEC_ACTIVE, .eea = S3_LTE_EEA2, .eia = S3_LTE_EIA2};
	size_t size = 8;
	int rc = 0;
	switch (what) {
	case 0: s3_lte_eea2(k, 7, 1, 0, in, 8 * n - 3, out); break;
	case 1: s3_lte_eia2(k, 7, 1, 0, in, 8 * n, out); break;
	case 2: s3_lte_eia2(k, 7, 1, 1, in, 8 * n - 3, out); break;
	case 3: s3_lte_hmac_sha256(k, 16, in, n, out); break;
	case 4: s3_lte_hmac_sha256(k, 65, in, n, out); break;
	case 5: s3_lte_kdf(k, 32, 0x10, in, few, in + few, 16, out); break;
	case 6: s3_lte_kasme(k, k + 17, in, in + 3, out); break;
	case 7: s3_lte_nas_key(k, 2, (uint8_t)n, out); break;
	case 8: s3_lte_kenb(k, n, out); break;
	case 9: aes_128_encrypt_block(k, in, out); break;
	case 10: milenage_opc_gen(out, k, in); break;
	case 11: milenage_f2345(k + 17, k, in, out, out + 8, out + 24, NULL, NULL); break;	/* RES, CK, IK side by side */
	case 12: milenage_generate(k + 17, in + 16, k, in + 18, in, out, out + 33, out + 16, out + 50, &size); break;
	case 13: rc = milenage_auts(k + 17, k, in, in + 16, out); break;
	case 14:
		s3_lte_as_sec_derive(&as, k, n, S3_LTE_EEA2, S3_LTE_EIA2);
		memcpy(out, &as, 3 * 16);
		break;
	case 15:
		s3_lte_nas_sec_from_aka(&nas, k, k + 17, in, 1);
		memcpy(out, nas.kasme, sizeof(nas.kasme));
		break;
	case 16: rc = s3_lte_nas_protect(&nas, 2, in, n, out, n + 6); break;
	case 17:	/* a downlink message made here, its check, its text */
		out[0] = 0x27, out[5] = 0;
		s3_lte_eea2(nas.k_enc, 0, 0, 1, in, 8 * n, out + 6);
		s3_lte_eia2(nas.k_int, 0, 0, 1, out + 5, 8 * (n + 1), out + 1);
		rc = s3_lte_nas_verify(&nas, out, n + 6) == 0 && s3_lte_nas_unprotect(&nas, out, n + 6, out + 6, n) == (int)n && memcmp(out + 6, in, n) == 0;
		if (!rc) out[0] = 0xff;
		break;
	case 18:
		memmove(out + 1, in, n), out[0] = 3;
		rc = s3_lte_pdcp_srb_protect(&as, 0, 3, true, out, n + 5);
		break;
	case 19:
		memmove(out + 1, in, n), out[0] = 3;
		s3_lte_eia2(as.k_rrc_int, 3, 0, 1, out, 8 * (n + 1), out + n + 1);
		s3_lte_eea2(as.k_rrc_enc, 3, 0, 1, out + 1, 8 * (n + 4), out + 1);
		rc = s3_lte_pdcp_srb_unprotect(&as, 0, 3, true, out, n + 5);
		break;
	}
	out[n + 59] = (uint8_t)rc;
}
