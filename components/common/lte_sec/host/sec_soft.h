/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* For the PC, in place of the chip's hardware: Onomondo's AES (third_party) and SHA-256 in C. Included by s3_lte_sec.c. */
void *aes_encrypt_init(const uint8_t *key, size_t size);
void aes_encrypt(void *aes, const uint8_t *in, uint8_t *out);
void aes_encrypt_deinit(void *aes);

static void *aes;
static void aes_open(const uint8_t key[16]) { aes = aes_encrypt_init(key, 16); }
static void aes_block(const uint8_t in[16], uint8_t out[16]) { aes_encrypt(aes, in, out); }
static void aes_close(void) { aes_encrypt_deinit(aes); }

/* SHA-256 (FIPS 180-4) */

struct sha256 {
	uint32_t h[8];
	uint8_t block[64];
	uint64_t length;	/* Bytes hashed. */
};

static const uint32_t sha256_k[64] = {
	0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4,
	0xab1c5ed5, 0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3, 0x72be5d74, 0x80deb1fe,
	0x9bdc06a7, 0xc19bf174, 0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc, 0x2de92c6f,
	0x4a7484aa, 0x5cb0a9dc, 0x76f988da, 0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7,
	0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967, 0x27b70a85, 0x2e1b2138, 0x4d2c6dfc,
	0x53380d13, 0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85, 0xa2bfe8a1, 0xa81a664b,
	0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070, 0x19a4c116,
	0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f, 0x682e6ff3,
	0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208, 0x90befffa, 0xa4506ceb, 0xbef9a3f7,
	0xc67178f2,
};

static inline uint32_t ror(uint32_t x, unsigned n)
{
	return (x >> n) | (x << (32 - n));
}

static void sha256_compress(struct sha256 *s)
{
	uint32_t w[16], v[8];
	memcpy(v, s->h, sizeof(v));
	for (unsigned i = 0; i < 64; i++) {
		uint32_t *wi = &w[i & 15];
		if (i < 16) {
			const uint8_t *b = s->block + 4 * i;
			*wi = (uint32_t)b[0] << 24 | (uint32_t)b[1] << 16 | (uint32_t)b[2] << 8 | b[3];
		} else {
			uint32_t w15 = w[(i - 15) & 15], w2 = w[(i - 2) & 15];
			*wi += (ror(w15, 7) ^ ror(w15, 18) ^ (w15 >> 3)) + w[(i - 7) & 15] +
			       (ror(w2, 17) ^ ror(w2, 19) ^ (w2 >> 10));
		}
		uint32_t e = v[4], a = v[0];
		uint32_t t1 = v[7] + (ror(e, 6) ^ ror(e, 11) ^ ror(e, 25)) + ((e & v[5]) ^ (~e & v[6])) +
			      sha256_k[i] + *wi;
		uint32_t t2 = (ror(a, 2) ^ ror(a, 13) ^ ror(a, 22)) + ((a & v[1]) ^ (a & v[2]) ^ (v[1] & v[2]));
		memmove(v + 1, v, 7 * sizeof(v[0]));
		v[4] += t1;
		v[0] = t1 + t2;
	}
	for (unsigned i = 0; i < 8; i++) s->h[i] += v[i];
	wipe(w, sizeof(w));
	wipe(v, sizeof(v));
}

static void sha256_update(struct sha256 *s, const uint8_t *data, size_t size)
{
	while (size--) {
		s->block[s->length++ % 64] = *data++;
		if (s->length % 64 == 0) sha256_compress(s);
	}
}

/* SHA-256 of a || b. */
static void sha256(const uint8_t *a, size_t a_size, const uint8_t *b, size_t b_size, uint8_t out[32])
{
	static const uint32_t iv[8] = {0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a,
				       0x510e527f, 0x9b05688c, 0x1f83d9ab, 0x5be0cd19};
	static const uint8_t pad[64] = {0x80};
	struct sha256 s = {.length = 0};
	memcpy(s.h, iv, sizeof(iv));
	sha256_update(&s, a, a_size);
	sha256_update(&s, b, b_size);
	uint8_t bits[8];
	for (unsigned i = 0; i < 8; i++) bits[i] = (uint8_t)(s.length << 3 >> (56 - 8 * i));
	sha256_update(&s, pad, ((55 - s.length) & 63) + 1);
	sha256_update(&s, bits, sizeof(bits));
	for (unsigned i = 0; i < 8; i++) for (unsigned k = 0; k < 4; k++) out[4 * i + k] = (uint8_t)(s.h[i] >> (24 - 8 * k));
	wipe(&s, sizeof(s));
}
