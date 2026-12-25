/* SPDX-License-Identifier: AGPL-3.0-or-later */
#include "tower_dl.h"

#include <errno.h>
#include <string.h>

enum { srb1_lcid = 1, padding_lcid = 31 };

static void put_bits(uint8_t *b, size_t *pos, unsigned v, int n)
{
	for (int i = n - 1; i >= 0; i--, (*pos)++)
		if ((v >> i) & 1U) b[*pos / 8] |= (uint8_t)(0x80U >> (*pos % 8));
}

int tower_rrc_dl_information_transfer(uint8_t transaction, const uint8_t *nas, size_t size,
				      uint8_t *out, size_t cap)
{
	if (!nas || !out || size == 0 || size > 127 || transaction > 3) return -EINVAL;
	/* DL-DCCH-Message: c1, dlInformationTransfer, dlInformationTransfer-r8, dedicatedInfoNAS. The
	 * NAS octets are bit-packed from bit 21 (UPER, unaligned). Mirror of s3_lte_rrc_dl_dcch(). */
	size_t need = (21 + size * 8 + 7) / 8;
	if (cap < need) return -ENOSPC;
	memset(out, 0, need);
	size_t pos = 0;
	put_bits(out, &pos, 0, 1);		/* c1 (not messageClassExtension) */
	put_bits(out, &pos, 1, 4);		/* dlInformationTransfer (index 1) */
	put_bits(out, &pos, transaction, 2);
	put_bits(out, &pos, 0, 1);		/* criticalExtensions c1 */
	put_bits(out, &pos, 0, 2);		/* dlInformationTransfer-r8 */
	put_bits(out, &pos, 0, 1);		/* nonCriticalExtension absent */
	put_bits(out, &pos, 0, 2);		/* dedicatedInfoType: dedicatedInfoNAS */
	put_bits(out, &pos, (unsigned)size, 8);	/* OCTET STRING length (< 128) */
	for (size_t i = 0; i < size; i++) put_bits(out, &pos, nas[i], 8);
	return (int)need;
}

int tower_pdcp_srb1_dl(uint8_t sn, const uint8_t *rrc, size_t size, uint8_t *out, size_t cap)
{
	if (!rrc || !out) return -EINVAL;
	if (cap < size + 5) return -ENOSPC;
	out[0] = sn & 0x1fU;			/* 5-bit PDCP SN, D/C reserved 0. */
	memcpy(out + 1, rrc, size);
	memset(out + 1 + size, 0, 4);		/* MAC-I: zero before AS security (as the UE's UL). */
	return (int)size + 5;
}

int tower_rlc_amd(unsigned sn, bool poll, const uint8_t *sdu, size_t size, uint8_t *out, size_t cap)
{
	if (!sdu || !out || sn > 1023 || size > 2043) return -EINVAL;
	if (cap < size + 2) return -ENOSPC;
	/* D/C=1 data, RF=0, P, FI=00 (one complete SDU), E=0, SN (10 bits). */
	out[0] = (uint8_t)(0x80U | (poll ? 0x20U : 0U) | (sn >> 8));
	out[1] = (uint8_t)sn;
	memcpy(out + 2, sdu, size);
	return (int)size + 2;
}

int tower_mac_dl_srb1(const uint8_t *rlc, size_t rlc_len, size_t tbs_bytes, uint8_t *out)
{
	if (!rlc || !out || rlc_len > 32767) return -EINVAL;
	/* One SRB1 SDU, then padding: subheader [R R E=1 LCID=1][F=0 L] + padding subheader
	 * [R R E=0 LCID=31], then the SDU and zero padding (TS 36.321 6.1.2). */
	size_t two_byte_l = rlc_len >= 128;
	size_t hdr = (two_byte_l ? 3 : 2) + 1;		/* SDU subheader + padding subheader. */
	if (hdr + rlc_len > tbs_bytes) return -ENOSPC;
	memset(out, 0, tbs_bytes);
	size_t at = 0;
	out[at++] = 0x20U | srb1_lcid;			/* E=1, LCID 1. */
	if (two_byte_l) { out[at++] = (uint8_t)(0x80U | (rlc_len >> 8)); out[at++] = (uint8_t)rlc_len; }
	else out[at++] = (uint8_t)rlc_len;		/* F=0, 7-bit L. */
	out[at++] = padding_lcid;			/* E=0, LCID 31: padding to the end. */
	memcpy(out + at, rlc, rlc_len);
	return (int)tbs_bytes;
}

/* Fixed MAC control-element payload sizes (TS 36.321 6.1.3); 0 = SDU or unknown. */
static size_t ce_size(uint8_t lcid)
{
	switch (lcid) {
	case 28:		/* Truncated BSR. */
	case 29: return 1;	/* Short BSR. */
	case 30: return 3;	/* Long BSR. */
	case 27: return 2;	/* C-RNTI. */
	case 26: return 1;	/* PHR. */
	default: return 0;
	}
}

int tower_mac_ul_sdu(const uint8_t *pdu, size_t size, uint8_t want, const uint8_t **sdu, size_t *sdu_len)
{
	struct { uint8_t lcid; size_t len; bool to_end; } sh[8];
	size_t n = 0, p = 0;
	for (;;) {
		if (p >= size || n == 8) return -EBADMSG;
		uint8_t b = pdu[p++], e = b & 0x20U, lcid = b & 0x1fU;
		size_t len = 0; bool to_end = false;
		if (lcid >= 1 && lcid <= 10) {		/* An SDU. */
			if (e) {			/* F and L follow. */
				if (p >= size) return -EBADMSG;
				bool f = pdu[p] & 0x80U; len = pdu[p++] & 0x7fU;
				if (f) { if (p >= size) return -EBADMSG; len = (len << 8) | pdu[p++]; }
			} else to_end = true;		/* Last SDU: runs to the end. */
		} else if (lcid == 31) {
			to_end = !e;			/* Padding: to the end when last, else the 1 or 2 octets in front. */
		} else {
			len = ce_size(lcid);
		}
		sh[n].lcid = lcid; sh[n].len = len; sh[n].to_end = to_end; n++;
		if (!e) break;
	}
	for (size_t i = 0; i < n; i++) {
		size_t len = sh[i].to_end ? (size > p ? size - p : 0) : sh[i].len;
		if (p + len > size) return -EBADMSG;
		if (sh[i].lcid == want) { *sdu = pdu + p; *sdu_len = len; return 0; }
		p += len;
		if (sh[i].to_end) break;
	}
	return -EBADMSG;
}

unsigned tower_mac_ul_wants(const uint8_t *macpdu, size_t size)
{
	const uint8_t *p;
	size_t n;
	unsigned wants = 0;
	if (!macpdu) return 0;
	for (uint8_t lcid = 3; lcid; lcid--)
		if (tower_mac_ul_sdu(macpdu, size, lcid, &p, &n) == 0 && n) wants |= TOWER_UL_DATA;
	if (tower_mac_ul_sdu(macpdu, size, 1, &p, &n) == 0 && n >= 2 && (p[0] & 0xa0U) == 0xa0U) wants |= TOWER_UL_POLL;
	if (tower_mac_ul_sdu(macpdu, size, 28, &p, &n) == 0 ||
	    (tower_mac_ul_sdu(macpdu, size, 29, &p, &n) == 0 && (p[0] & 0x3fU)) ||
	    (tower_mac_ul_sdu(macpdu, size, 30, &p, &n) == 0 && (p[0] | p[1] | p[2]))) wants |= TOWER_UL_MORE;
	/* A block full of data, no room even for a padding BSR: more is waiting (a phone's own traffic fills its queue,
	 * and the pings wait behind it for the next SR, 2.6 s on). */
	else if ((wants & TOWER_UL_DATA) && tower_mac_ul_sdu(macpdu, size, 29, &p, &n) && tower_mac_ul_sdu(macpdu, size, 30, &p, &n) &&
		 tower_mac_ul_sdu(macpdu, size, 31, &p, &n)) wants |= TOWER_UL_MORE;
	return wants;
}

/* Read n (<= 16) UPER bits, MSB-first, at *pos of buf[len]; advances *pos, sets *err past the end. */
static uint32_t rrc_bits(const uint8_t *buf, size_t len, size_t *pos, unsigned n, int *err)
{
	uint32_t v = 0;
	for (unsigned i = 0; i < n; i++) {
		size_t b = *pos + i;
		if (b >= len * 8) { *err = 1; return 0; }
		v = (v << 1) | ((buf[b >> 3] >> (7 - (b & 7))) & 1U);
	}
	*pos += n;
	return v;
}

int tower_rrc_setup_complete_nas(const uint8_t *rrc, size_t rrc_len, uint8_t *nas, size_t cap)
{
	/* UL-DCCH RRCConnectionSetupComplete-r8 (UPER): a 10-bit message header, then the r8-IEs --
	 * registeredMME present bit, nonCriticalExtension present bit, selectedPLMN-Identity (3 bits),
	 * the OPTIONAL registeredMME, then dedicatedInfoNAS as a length-prefixed OCTET STRING. The NAS
	 * lands at bit 23 only when registeredMME is absent; a UE with a GUTI sends registeredMME
	 * (plmn-Identity, 16-bit MMEGI, 8-bit MMEC), so decode it to find the NAS whatever the state. */
	size_t p = 0;
	int err = 0;
	if (rrc_bits(rrc, rrc_len, &p, 1, &err) != 0) return -EBADMSG;		/* message: c1 */
	if (rrc_bits(rrc, rrc_len, &p, 4, &err) != 4) return -EBADMSG;		/* rrcConnectionSetupComplete */
	rrc_bits(rrc, rrc_len, &p, 2, &err);					/* rrc-TransactionIdentifier */
	if (rrc_bits(rrc, rrc_len, &p, 1, &err) != 0) return -EBADMSG;		/* criticalExtensions: c1 */
	if (rrc_bits(rrc, rrc_len, &p, 2, &err) != 0) return -EBADMSG;		/* -r8 */
	unsigned reg = rrc_bits(rrc, rrc_len, &p, 1, &err);			/* registeredMME present */
	rrc_bits(rrc, rrc_len, &p, 1, &err);					/* nonCriticalExtension present */
	rrc_bits(rrc, rrc_len, &p, 3, &err);					/* selectedPLMN-Identity (1..6) */
	if (reg) {
		if (rrc_bits(rrc, rrc_len, &p, 1, &err)) {			/* plmn-Identity present */
			if (rrc_bits(rrc, rrc_len, &p, 1, &err)) p += 12;	/* mcc: 3 digits */
			p += rrc_bits(rrc, rrc_len, &p, 1, &err) ? 12 : 8;	/* mnc: 3 or 2 digits */
		}
		p += 16 + 8;							/* mmegi + mmec */
	}
	size_t nas_len = rrc_bits(rrc, rrc_len, &p, 1, &err) ?			/* OCTET STRING length determinant */
			 rrc_bits(rrc, rrc_len, &p, 15, &err) : rrc_bits(rrc, rrc_len, &p, 7, &err);
	if (err || nas_len == 0 || nas_len > cap || p + nas_len * 8 > rrc_len * 8) return -EBADMSG;
	for (size_t i = 0; i < nas_len; i++) nas[i] = (uint8_t)rrc_bits(rrc, rrc_len, &p, 8, &err);
	return err ? -EBADMSG : (int)nas_len;
}

int tower_rrc_ul_information_nas(const uint8_t *rrc, size_t rrc_len, uint8_t *nas, size_t cap)
{
	/* UL-DCCH ULInformationTransfer (mirror of s3_lte_rrc_ul_information_transfer): 11 header bits
	 * (c1, ulInformationTransfer=9, critExt c1/r8, dedicatedInfoNAS), an 8-bit length (NAS < 128),
	 * then the NAS from bit 19. */
	if (rrc_len < 3 || rrc[0] != 0x48 || (rrc[1] & 0xe0U)) return -EBADMSG;
	size_t nas_len = ((rrc[1] & 0x1fU) << 3) | (rrc[2] >> 5);
	if (nas_len == 0 || 2 + nas_len >= rrc_len || nas_len > cap) return -EBADMSG;
	for (size_t i = 0; i < nas_len; i++)
		nas[i] = (uint8_t)((rrc[2 + i] << 3) | (rrc[3 + i] >> 5));
	return (int)nas_len;
}
