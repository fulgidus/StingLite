/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* eNB PBCH (MIB) encoder, the exact inverse of MIB_DECODE in common/lte_phy/dl_rar.c:
 *   24-bit MIB -> CRC16 masked by the port count -> 40-bit block ->
 *   tail-biting K=7 conv code (0133/0171/0165) -> 120 coded bits ->
 *   rate-match to 480 (4 circular reps via CONV_PERM) -> scramble (PCI seed,
 *   segment sfn%4) -> 240 QPSK (I,Q). The decoder sums the 4 reps per frame, so one
 *   frame is independently decodable; the segment carries the SFN's 2 LSBs. */
#include "enb_pbch.h"

#include "srsran/phy/common/sequence.h"

#ifndef M_SQRT1_2
#define M_SQRT1_2 0.70710678118654752440
#endif

/* --- kept bit-identical to the decoder's helpers in dl_rar.c --- */
static const uint8_t CONV_PERM[32] = {1,17,9,25,5,21,13,29,3,19,11,27,7,23,15,31,
				      0,16,8,24,4,20,12,28,2,18,10,26,6,22,14,30};
static int parity7(unsigned v) { v &= 0x7F; v ^= v >> 4; v ^= v >> 2; v ^= v >> 1; return v & 1; }

static unsigned dl_crc16(const uint8_t *bits, int length)
{
	unsigned crc = 0;
	for (int i = 0; i < length; i++) {
		unsigned feedback = ((crc >> 15) & 1U) ^ bits[i];
		crc = ((crc << 1) & 0xffffU) ^ (feedback ? 0x1021U : 0);
	}
	return crc;
}

/* nprb -> the MIB 3-bit bandwidth field (inverse of the decoder's bw[6] table). -1 if unsupported. */
static int nprb_to_bw(int nprb)
{
	static const int bw[6] = {6, 15, 25, 50, 75, 100};
	for (int i = 0; i < 6; i++)
		if (bw[i] == nprb) return i;
	return -1;
}

/* Rate-match write map: circular-buffer position i (0..119) -> coded-bit index 3*info+stream.
 * Built exactly as the decoder's wmap (24 leading dummies, columns read via CONV_PERM). */
static void pbch_wmap(int wmap[120])
{
	int nw = 0;
	for (int j = 0; j < 3; j++)
		for (int col = 0; col < 32; col++)
			for (int row = 0; row < 2; row++) {
				int idx = row * 32 + CONV_PERM[col] - 24;	/* 24 dummies first */
				if (idx >= 0) wmap[nw++] = 3 * idx + j;
			}
}

/* Tail-biting rate-1/3 K=7 convolutional encode: 40 info bits -> c[3*i + stream].
 * State is the 6 newest input bits (newest at bit 5); reg7 = (bit<<6)|state and
 * new state = (bit<<5)|(state>>1) -- derived from the decoder's trellis so c[3*i+j]
 * matches the j-th stream of its branch table. Tail-biting: preload the last 6 bits. */
static void pbch_conv(const uint8_t in[40], uint8_t c[120])
{
	unsigned state = 0;
	for (int i = 34; i < 40; i++)
		state = (state >> 1) | ((unsigned)in[i] << 5);
	for (int i = 0; i < 40; i++) {
		unsigned reg = ((unsigned)in[i] << 6) | state;
		c[3 * i + 0] = parity7(reg & 0133U);
		c[3 * i + 1] = parity7(reg & 0171U);
		c[3 * i + 2] = parity7(reg & 0165U);
		state = (state >> 1) | ((unsigned)in[i] << 5);
	}
}

int enb_pbch_qpsk(const struct enb_mib *mib, uint32_t pci, int sfn, float *out)
{
	int bw = nprb_to_bw(mib->nprb);
	unsigned qmask;
	switch (mib->ports) {
	case 1: qmask = 0x0000u; break;
	case 2: qmask = 0xFFFFu; break;
	case 4: qmask = 0x5555u; break;
	default: return -1;
	}
	if (bw < 0 || mib->phich_res < 0 || mib->phich_res > 3 || mib->phich_ext < 0 ||
	    mib->phich_ext > 1 || sfn < 0 || sfn > 1023)
		return -1;

	/* 1. 24-bit MIB word v, MSB-first into bits[0..23]; low 10 bits (incl. SFN LSBs) stay 0. */
	unsigned v = 0;
	v |= ((unsigned)bw & 7U) << 21;
	v |= ((unsigned)mib->phich_ext & 1U) << 20;
	v |= ((unsigned)mib->phich_res & 3U) << 18;
	v |= (((unsigned)sfn >> 2) & 0xFFU) << 10;
	uint8_t bits[40];
	for (int i = 0; i < 24; i++)
		bits[i] = (v >> (23 - i)) & 1U;

	/* 2. CRC16 over the 24 bits, XOR the port mask, append MSB-first -> 40-bit block. */
	unsigned crc = dl_crc16(bits, 24) ^ qmask;
	for (int i = 0; i < 16; i++)
		bits[24 + i] = (crc >> (15 - i)) & 1U;

	/* 3. Tail-biting conv encode -> 120 coded bits. */
	uint8_t c[120];
	pbch_conv(bits, c);

	/* 4. Rate-match: the frame is 4 circular copies of the 120-bit buffer. */
	int wmap[120];
	pbch_wmap(wmap);

	/* 5. Scramble: gen_f with value M_SQRT1_2 writes seq[e]*M_SQRT1_2 (seq = 1-2*chip).
	 *    Advance to segment sfn%4 (each call overwrites `out`). */
	srsran_sequence_state_t st;
	srsran_sequence_state_init(&st, pci);
	for (int s = 0; s <= sfn % 4; s++)
		srsran_sequence_state_gen_f(&st, (float)M_SQRT1_2, out, 480);

	/* 6. QPSK: a data bit of 1 flips the scrambled symbol. out[2k]=I, out[2k+1]=Q. */
	for (int e = 0; e < 480; e++)
		if (c[wmap[e % 120]])
			out[e] = -out[e];

	return 0;
}
