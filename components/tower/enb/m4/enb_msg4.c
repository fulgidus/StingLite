/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* See enb_msg4.h. The RRC fields mirror the S3 UE's reader (lte_phy/mac_pdu.c rrc_setup); UPER as enb_sib2.c: a
 * SEQUENCE starts with its extension bit (if it has "...") and one presence bit per OPTIONAL field, a CHOICE is its
 * index, a constrained INTEGER is value - lower bound in the fewest bits that hold the range. */
#include "enb_msg4.h"

#include <string.h>

static void put_bits(uint8_t *b, int *pos, unsigned v, int n)
{
	for (int i = n - 1; i >= 0; i--, (*pos)++)
		if ((v >> i) & 1U) b[*pos / 8] |= (uint8_t)(0x80U >> (*pos % 8));
}

int enb_rrc_sr(int n1_pucch_an, int ue, int period_ms, int offset, struct enb_rrc_setup *r)
{
	static const uint8_t first[5] = {0, 5, 15, 35, 75};   /* I_SR of offset 0 for period 5 << i */
	int i = 0;
	while (i < 5 && 5 << i != period_ms) i++;
	if (!r || i == 5 || offset < 0 || offset >= period_ms || ue < 0 || ue >= n1_pucch_an) return -1;
	r->sr_resource = n1_pucch_an - 1 - ue;
	r->sr_index = first[i] + offset;
	return 0;
}

int enb_rrc_setup_message(const struct enb_rrc_setup *r, uint8_t out[ENB_RRC_SETUP_BYTES])
{
	int dsr = 0, pos = 0;
	while (r && dsr < 5 && 4 << dsr != r->dsr_trans_max) dsr++;
	if (!r || dsr == 5 || (unsigned)r->transaction > 3 || (unsigned)r->sr_resource > 2047 || (unsigned)r->sr_index > 155)
		return -1;
	memset(out, 0, ENB_RRC_SETUP_BYTES);
	put_bits(out, &pos, 3, 3);         /* DL-CCCH-MessageType c1 (0): rrcConnectionSetup (3 of 4) */
	put_bits(out, &pos, (unsigned)r->transaction, 2);
	put_bits(out, &pos, 0, 6);         /* criticalExtensions c1: rrcConnectionSetup-r8 (1 + 3 bits);
					    * nonCriticalExtension absent; RadioResourceConfigDedicated's extension bit */
	put_bits(out, &pos, 0x25, 6);      /* srb-ToAddModList, mac-MainConfig, physicalConfigDedicated present (no DRBs, SPS) */
	put_bits(out, &pos, 0, 1);         /* srb-ToAddModList: 1 entry */
	put_bits(out, &pos, 3, 3);         /* SRB-ToAddMod: extension bit, rlc-Config and logicalChannelConfig present */
	put_bits(out, &pos, 0, 1);         /*   srb-Identity 1 */
	put_bits(out, &pos, 3, 2);         /*   rlc-Config defaultValue, logicalChannelConfig defaultValue */
	put_bits(out, &pos, 1, 1);         /* mac-MainConfig defaultValue */
	put_bits(out, &pos, 1, 11);        /* physicalConfigDedicated: extension bit, of 10 fields schedulingRequestConfig */
	put_bits(out, &pos, 1, 1);         /*   SchedulingRequestConfig setup */
	put_bits(out, &pos, (unsigned)r->sr_resource, 11);   /* sr-PUCCH-ResourceIndex */
	put_bits(out, &pos, (unsigned)r->sr_index, 8);       /* sr-ConfigIndex */
	put_bits(out, &pos, (unsigned)dsr, 3);               /* dsr-TransMax n4..n64 */
	return (pos + 7) / 8;
}

int enb_msg4_pdu(const uint8_t identity[6], const uint8_t *sdu, int n, uint8_t *out, int len)
{
	const int spare = len - 8 - n;   /* beyond the two subheaders, the CE and the SDU */
	if (!identity || !sdu || !out || n < 1 || n > 127 || spare < 0) return -1;
	memset(out, 0, (size_t)len);
	int h = spare <= 2 ? spare : 0;
	memset(out, 0x3f, (size_t)h);    /* E, LCID 11111: padding */
	out[h++] = 0x3c;                 /* E, LCID 11100: UE Contention Resolution Identity */
	if (spare > 2) {                 /* CCCH with F/L, then the last subheader: padding */
		out[h++] = 0x20;
		out[h++] = (uint8_t)n;
		out[h++] = 0x1f;
	} else {
		out[h++] = 0x00;         /* CCCH, the last subheader: no length */
	}
	memcpy(out + h, identity, 6);
	memcpy(out + h + 6, sdu, (size_t)n);
	return 0;
}

/* The PDU for g's TBS into pdu; the TBS, or -1. */
static int msg4_pdu(const struct enb_dl1a_grant *g, const uint8_t identity[6], const struct enb_rrc_setup *r,
		    uint8_t pdu[ENB_SI_TBS_MAX / 8])
{
	uint8_t sdu[ENB_RRC_SETUP_BYTES];
	const int n = enb_rrc_setup_message(r, sdu), tbs = enb_dl1a_tbs(g);
	return n < 0 || tbs < 0 || tbs > ENB_SI_TBS_MAX || enb_msg4_pdu(identity, sdu, n, pdu, tbs / 8) != 0 ? -1 : tbs;
}

int enb_msg4_pdsch(struct enb_dl1a *s, const uint8_t identity[6], const struct enb_rrc_setup *r, void *work)
{
	uint8_t pdu[ENB_SI_TBS_MAX / 8];
	const int tbs = msg4_pdu(&s->g, identity, r, pdu);
	return tbs < 0 ? -1 : enb_dl1a_pdsch(s, pdu, tbs, work);
}
