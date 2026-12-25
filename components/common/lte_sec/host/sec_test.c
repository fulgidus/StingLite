/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Host verification of components/common/lte_sec against PUBLISHED test vectors only -- never against our own
 * encoders, which would hide a shared mistake (as a self-consistent 7-PRB PUSCH did). Sources:
 *   - HMAC-SHA-256:  RFC 4231 test cases 1 and 2.
 *   - 128-EIA2:      3GPP TS 33.401 Annex C (the AES-CMAC integrity test set; via Open5GS's security-test.c).
 *   - 128-EEA2:      3GPP TS 33.401 Annex C (the AES-CTR ciphering test set; via Open5GS's security-test.c).
 *   - KDF chain:     an independent implementation (srsRAN test_security_kdf.cc) for K_ASME, K_NASenc/int, K_eNB,
 *                    K_RRCenc/int and K_UPenc -- its K_ASME uses MCC 001 / MNC 01 (our test PLMN 001-01).
 *   - MILENAGE:      3GPP TS 35.208 Test Set 1 (f1, f1*, f2, f3, f4, f5, f5* and OPc; the shared onomondo-uicc code).
 * The AES block itself is the onomondo-uicc AES (aes-internal*.c), the same one the chip links, pinned underneath
 * all of the above by its use in the published EIA2/EEA2/MILENAGE answers. */

#include "s3_lte_sec.h"
#include "milenage.h"
#include "aes.h"
#include <stdio.h>
#include <string.h>
#include <stdint.h>
#include <stddef.h>

/* lte_sec and milenage call these; the chip's s3_softsim.c provides them, the host test provides its own. */
int aes_128_encrypt_block(const uint8_t *key, const uint8_t *in, uint8_t *out)
{
	void *ctx = aes_encrypt_init(key, 16);
	if (!ctx) return -1;
	aes_encrypt(ctx, in, out);
	aes_encrypt_deinit(ctx);
	return 0;
}
void ss_memzero(void *p, size_t n) { volatile uint8_t *v = p; while (n--) *v++ = 0; }

static int fails;

static int hx(int c) { return c >= '0' && c <= '9' ? c - '0' : c >= 'a' && c <= 'f' ? c - 'a' + 10
			    : c >= 'A' && c <= 'F' ? c - 'A' + 10 : -1; }
/* Parse hex (spaces ignored) into buf; returns the byte count. */
static size_t unhex(const char *s, uint8_t *buf, size_t cap)
{
	size_t n = 0;
	int hi = -1;
	for (; *s; s++) {
		int v = hx((unsigned char)*s);
		if (v < 0) continue;
		if (hi < 0) hi = v;
		else { if (n < cap) buf[n++] = (uint8_t)(hi << 4 | v); hi = -1; }
	}
	return n;
}

static void check(const char *name, const uint8_t *got, const char *want_hex, size_t n)
{
	uint8_t want[128];
	size_t wn = unhex(want_hex, want, sizeof(want));
	int ok = wn == n && memcmp(got, want, n) == 0;
	printf("  %-34s %s\n", name, ok ? "ok" : "MISMATCH");
	if (!ok) {
		fails++;
		printf("    want "); for (size_t i = 0; i < wn; i++) printf("%02x", want[i]);
		printf("\n    got  "); for (size_t i = 0; i < n; i++) printf("%02x", got[i]);
		printf("\n");
	}
}

/* --- RFC 4231 HMAC-SHA-256 --- */
static void test_hmac(void)
{
	printf("RFC 4231 HMAC-SHA-256:\n");
	uint8_t key[64], msg[64], out[32];
	size_t kn, mn;

	kn = unhex("0b0b0b0b0b0b0b0b0b0b0b0b0b0b0b0b0b0b0b0b", key, sizeof(key));
	mn = unhex("4869205468657265", msg, sizeof(msg));   /* "Hi There" */
	s3_lte_hmac_sha256(key, kn, msg, mn, out);
	check("test case 1", out, "b0344c61d8db38535ca8afceaf0bf12b881dc200c9833da726e9376c2e32cff7", 32);

	kn = unhex("4a656665", key, sizeof(key));            /* "Jefe" */
	mn = unhex("7768617420646f2079612077616e7420666f72206e6f7468696e673f", msg, sizeof(msg));
	s3_lte_hmac_sha256(key, kn, msg, mn, out);
	check("test case 2", out, "5bdcc146bf60754e6a042426089575c75a003f089d2739839dec58b964ec3843", 32);
}

/* --- 128-EIA2 / 128-EEA2 (TS 33.401 Annex C) --- */
static void test_eia2_eea2(void)
{
	printf("3GPP TS 33.401 128-EIA2 / 128-EEA2:\n");
	uint8_t key[16], buf[128], out[128], mac[4];

	unhex("d3c5d592327fb11c4035c6680af8c6d1", key, sizeof(key));
	unhex("484583d5afe082ae", buf, sizeof(buf));
	s3_lte_eia2(key, 0x398a59b4, 0x1a, 1, buf, 64, mac);
	check("128-EIA2 MAC", mac, "b93787e6", 4);

	static const char *plain =
		"7ec61272743bf1614726446a6c38ced166f6ca76eb5430044286346cef130f92"
		"922b03450d3a9975e5bd2ea0eb55ad8e1b199e3ec4316020e9a1b285e7627953"
		"59b7bdfd39bef4b2484583d5afe082aee638bf5fd5a606193901a08f4ab41aab"
		"9b134880";
	static const char *cipher =
		"5961605353c64bdca15b195e288553a910632506d6200aa790c4c806c99904cf"
		"2445cc50bb1cf168a49673734e081b57e324ce5259c0e78d4cd97b870976503c"
		"0943f2cb5ae8f052c7b7d392239587b8956086bcab18836042e2e6ce42432a17"
		"105c53d3";
	size_t n = unhex(plain, buf, sizeof(buf));
	unhex("2bd6459f82c440e0952c49104805ff48", key, sizeof(key));
	s3_lte_eea2(key, 0xc675a64b, 0x0c, 1, buf, 8 * n, out);
	check("128-EEA2 ciphertext", out, cipher, n);
	/* EEA2 is its own inverse: deciphering the ciphertext restores the plaintext. */
	s3_lte_eea2(key, 0xc675a64b, 0x0c, 1, out, 8 * n, out);
	check("128-EEA2 decipher round trip", out, plain, n);
}

/* --- KDF chain vs an independent implementation (srsRAN), PLMN 001-01 --- */
static void test_kdf(void)
{
	printf("EPS KDF chain (srsRAN vectors, PLMN 001-01):\n");
	uint8_t ck[16], ik[16], ak[6], sqn[6], snid[3], axs[6], kasme[32], key[16];

	unhex("7bc15d69309cf3ec5d324404edd6f0f9", ck, sizeof(ck));
	unhex("c15d69309cf3ec5d324404edd6f0f97b", ik, sizeof(ik));
	unhex("5d69309cf3ec", ak, sizeof(ak));
	unhex("0000000012d9", sqn, sizeof(sqn));
	for (int i = 0; i < 6; i++) axs[i] = sqn[i] ^ ak[i];
	if (s3_lte_serving_network(1, 1, 2, snid) != 0) { fails++; printf("  serving_network FAILED\n"); }
	check("serving network id 001-01", snid, "00f110", 3);
	s3_lte_kasme(ck, ik, snid, axs, kasme);
	check("K_ASME", kasme, "d5ef4d8f332669022 95d42f322a2f2cf11fb2ccc124c09b4d88d361597037990", 32);

	/* K_NASenc (distinguisher 0x01, EEA0) and K_NASint (0x02, EIA1): the low 128 bits of the KDF output. */
	s3_lte_nas_key(kasme, S3_LTE_ALG_NAS_ENC, 0 /*EEA0*/, key);
	check("K_NASenc (low 128)", key, "e4cf7fecbad4b8c37db4a190e119225c", 16);
	s3_lte_nas_key(kasme, S3_LTE_ALG_NAS_INT, 1 /*EIA1*/, key);
	check("K_NASint (low 128)", key, "b79408e243dd367dc8c6392295b3b451", 16);

	/* K_eNB and the AS keys use a different K_ASME in the srsRAN vectors. */
	unhex("6144c681d1bea9dae1b8cf6cd10a686341db8046a1e7a9ab4d1ea0e33c994ac0", kasme, sizeof(kasme));
	uint8_t kenb[32];
	s3_lte_kenb(kasme, 0, kenb);
	check("K_eNB", kenb, "c4c7bc798ab94e3d354cd6608e79aa92f5569df46519507850051e36f018ca5f", 32);

	/* s3_lte_as_sec_derive does K_eNB then the RRC and UP keys (low 128 bits), with EEA0 / 128-EIA2. */
	struct s3_lte_as_sec as;
	s3_lte_as_sec_derive(&as, kasme, 0, 0 /*EEA0*/, 2 /*128-EIA2*/);
	check("K_RRCenc (low 128)", as.k_rrc_enc, "86a27578 8b6f36a5b9b810f5d472a24b", 16);
	check("K_RRCint (low 128)", as.k_rrc_int, "fa1d6d1940f1d879cf0189342a8d73c2", 16);
	check("K_UPenc  (low 128)", as.k_up_enc,  "9c3c92e1ddc0c8c5706cbb8f955e8263", 16);
}

/* --- MILENAGE (TS 35.208 Test Set 1), the shared onomondo-uicc code --- */
static void test_milenage(void)
{
	printf("3GPP TS 35.208 MILENAGE Test Set 1:\n");
	uint8_t k[16], rand[16], sqn[6], amf[2], op[16], opc[16];
	uint8_t mac_a[8], mac_s[8], res[16], ck[16], ik[16], ak[6], akstar[6];
	size_t res_len = 0;
	(void)res_len;

	unhex("465b5ce8b199b49faa5f0a2ee238a6bc", k, sizeof(k));
	unhex("23553cbe9637a89d218ae64dae47bf35", rand, sizeof(rand));
	unhex("ff9bb4d0b607", sqn, sizeof(sqn));
	unhex("b9b9", amf, sizeof(amf));
	unhex("cdc202d5123e20f62b6d676ac72cb318", op, sizeof(op));

	milenage_opc_gen(opc, k, op);
	check("OPc", opc, "cd63cb71954a9f4e48a5994e37a02baf", 16);
	milenage_f1(opc, k, rand, sqn, amf, mac_a, mac_s);
	check("f1  MAC-A", mac_a, "4a9ffac354dfafb3", 8);
	check("f1* MAC-S", mac_s, "01cfaf9ec4e871e9", 8);
	milenage_f2345(opc, k, rand, res, ck, ik, ak, akstar);
	check("f2  RES", res, "a54211d5e3ba50bf", 8);
	check("f3  CK",  ck,  "b40ba9a3c58b2a05bbf0d987b21bf8cb", 16);
	check("f4  IK",  ik,  "f769bcd75104460412767271 1c6d3441", 16);
	check("f5  AK",  ak,  "aa689c648370", 6);
	check("f5* AKstar", akstar, "451e8beca43b", 6);
}

int main(void)
{
	test_hmac();
	test_eia2_eea2();
	test_kdf();
	test_milenage();
	printf("\nlte_sec: %s (%d checks failed)\n", fails ? "FAIL" : "PASS", fails);
	return fails ? 1 : 0;
}
