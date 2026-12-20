/* SPDX-License-Identifier: AGPL-3.0-or-later */
#include "s3_lte_dl.h"

#include <errno.h>
#include <string.h>

/* Unaligned big-endian bit fields, as UPER and the RLC headers use them. */
struct bit_reader {
	const uint8_t *bytes;
	size_t bits, pos;
	bool truncated;
};

static unsigned read_bits(struct bit_reader *in, unsigned count)
{
	if (count > in->bits - in->pos) {
		in->truncated = true;
		in->pos = in->bits;
		return 0;
	}
	unsigned value = 0;
	while (count--) {
		size_t bit = in->pos++;
		value = (value << 1) | ((in->bytes[bit / 8] >> (7 - bit % 8)) & 1U);
	}
	return value;
}

/* MAC */

enum { max_subheaders = 12 };

int s3_lte_dl_mac_demux(const uint8_t *pdu, size_t size, struct s3_lte_dl_mac *mac)
{
	if (!pdu || !mac) return -EINVAL;
	*mac = (struct s3_lte_dl_mac){0};

	struct { uint8_t lcid; uint16_t length; } sub[max_subheaders];
	unsigned count = 0;
	size_t cursor = 0, fixed = 0;
	bool implicit = false;
	uint8_t header;

	do {
		if (cursor == size || (pdu[cursor] & 0xc0U) != 0) return -EBADMSG;
		header = pdu[cursor++];
		unsigned lcid = header & 0x1fU;
		size_t length;

		if (lcid <= 10) {
			if (!(header & 0x20U)) {
				implicit = true; /* The final SDU runs to the end. */
				length = 0;
			} else {
				if (cursor == size) return -EBADMSG;
				length = pdu[cursor] & 0x7fU;
				if (pdu[cursor++] & 0x80U) {
					if (cursor == size) return -EBADMSG;
					length = (length << 8) | pdu[cursor++];
				}
			}
		} else {
			switch (lcid) {
			case 26: case S3_LTE_LCID_DRX: case S3_LTE_LCID_PADDING: length = 0; break;
			case 27: case S3_LTE_LCID_TA: length = 1; break;
			case S3_LTE_LCID_CONTENTION: length = 6; break;
			default: return -EBADMSG;
			}
		}
		if (count == max_subheaders) return -E2BIG;
		sub[count].lcid = lcid;
		sub[count++].length = length;
		fixed += length;
	} while (header & 0x20U);

	if (fixed > size - cursor) return -EBADMSG;
	if (implicit) {
		if (fixed == size - cursor) return -EBADMSG;
		sub[count - 1].length = size - cursor - fixed;
	}

	const uint8_t *payload = pdu + cursor;
	for (unsigned i = 0; i < count; i++) {
		unsigned lcid = sub[i].lcid;
		if (lcid <= 10) {
			if (mac->sdus == S3_LTE_DL_MAX_SDUS) return -E2BIG;
			mac->sdu[mac->sdus++] = (struct s3_lte_dl_sdu){
				.bytes = payload, .size = sub[i].length, .lcid = lcid,
			};
		} else if (lcid == S3_LTE_LCID_TA) {
			mac->ta_present = true;
			mac->ta_command = payload[0] & 0x3fU;
		}
		payload += sub[i].length;
	}
	return mac->sdus;
}

const struct s3_lte_dl_sdu *s3_lte_dl_srb1(const struct s3_lte_dl_mac *mac)
{
	for (unsigned i = 0; i < mac->sdus; i++) {
		if (mac->sdu[i].lcid == S3_LTE_LCID_SRB1) return &mac->sdu[i];
	}
	return NULL;
}

/* RLC AM */

enum { max_lis = S3_LTE_RLC_MAX_LIS, hold_record = 2 };

int s3_lte_rlc_amd_parse(const uint8_t *pdu, size_t size, struct s3_lte_rlc_amd *amd)
{
	if (!pdu || size < 3 || !(pdu[0] & 0x80U)) return -EBADMSG;
	/* RF: a resegmented AMD PDU segment, with LSF and SO after the SN. */
	amd->segment = pdu[0] & 0x40U;
	if (amd->segment && size < 5) return -EBADMSG;
	amd->lsf = !amd->segment || (pdu[2] & 0x80U);
	amd->so = amd->segment ? (uint16_t)(((pdu[2] & 0x7fU) << 8) | pdu[3]) : 0;
	amd->poll = pdu[0] & 0x20U;
	amd->fi = (pdu[0] >> 3) & 3U;
	amd->sn = ((pdu[0] & 3U) << 8) | pdu[1];
	amd->lis = 0;

	struct bit_reader in = {.bytes = pdu, .bits = size * 8, .pos = amd->segment ? 32 : 16};
	bool extension = pdu[0] & 0x04U;
	size_t total = 0;
	while (extension) {
		if (amd->lis == max_lis) return -EBADMSG;
		unsigned field = read_bits(&in, 12);
		if (in.truncated || (field & 0x7ffU) == 0) return -EBADMSG;
		extension = field >> 11;
		amd->li[amd->lis++] = field & 0x7ffU;
		total += field & 0x7ffU;
	}
	size_t header = (in.pos + 7) / 8;
	if (header + total >= size || amd->so + (size - header) > S3_LTE_RLC_SO_END) return -EBADMSG;
	amd->data = pdu + header;
	amd->size = size - header;
	return 0;
}

size_t s3_lte_rlc_amd_trim(struct s3_lte_rlc_amd *amd, size_t skip)
{
	while (skip && amd->size) {
		size_t first = amd->lis ? amd->li[0] : amd->size;
		size_t cut = skip < first ? skip : first;
		amd->data += cut;
		amd->size -= cut;
		amd->so = (uint16_t)(amd->so + cut);
		skip -= cut;
		if (cut < first) {
			if (amd->lis) amd->li[0] = (uint16_t)(first - cut);
			amd->fi |= 2U;	/* Now starts inside an SDU. */
		} else if (amd->lis) {
			memmove(amd->li, amd->li + 1, (size_t)(amd->lis - 1) * sizeof(amd->li[0]));
			amd->lis--;
			amd->fi &= 1U;
		}
	}
	return amd->size;
}

static int reassemble(struct s3_lte_rlc_am_rx *rx, const struct s3_lte_rlc_amd *amd,
		      s3_lte_rlc_deliver deliver, void *context)
{
	const uint8_t *data = amd->data;
	size_t left = amd->size;
	int delivered = 0;

	for (unsigned i = 0; i <= amd->lis; i++) {
		size_t length = i < amd->lis ? amd->li[i] : left;
		bool starts = i > 0 || !(amd->fi & 2U);
		bool ends = i < amd->lis || !(amd->fi & 1U);

		if (starts) rx->sdu_open = false; /* The previous SDU never ended. */
		if (!starts && !rx->sdu_open) {
		} else if (starts && ends) {
			if (deliver) deliver(context, data, length);
			delivered++;
		} else {
			size_t base = starts ? 0 : rx->sdu_size;
			if (base + length > sizeof(rx->sdu)) {
				rx->sdu_open = false;
			} else {
				memcpy(rx->sdu + base, data, length);
				rx->sdu_size = base + length;
				rx->sdu_open = !ends;
				if (ends) {
					if (deliver) deliver(context, rx->sdu, rx->sdu_size);
					delivered++;
				}
			}
		}
		data += length;
		left -= length;
	}
	return delivered;
}

static void advance(struct s3_lte_rlc_am_rx *rx)
{
	rx->vr_r = (rx->vr_r + 1U) % S3_LTE_RLC_SN_MOD;
	rx->held >>= 1;
	if (rx->vr_h) rx->vr_h--;
}

static uint16_t record_size(const uint8_t *record)
{
	return (record[0] << 8) | record[1];
}

static uint8_t *held_pdu(struct s3_lte_rlc_am_rx *rx)
{
	for (size_t at = 0; at < rx->hold_size; at += hold_record + record_size(rx->hold + at)) {
		uint8_t *pdu = rx->hold + at + hold_record;
		if ((((pdu[0] & 3U) << 8) | pdu[1]) == rx->vr_r) return rx->hold + at;
	}
	return NULL;
}

int s3_lte_rlc_am_rx_pdu(struct s3_lte_rlc_am_rx *rx, const uint8_t *pdu, size_t size,
			 s3_lte_rlc_deliver deliver, void *context)
{
	struct s3_lte_rlc_amd amd;
	if (!rx) return -EINVAL;
	int rc = s3_lte_rlc_amd_parse(pdu, size, &amd);
	if (rc) return rc;
	if (amd.poll) rx->status_needed = true;

	unsigned offset = (amd.sn + S3_LTE_RLC_SN_MOD - rx->vr_r) % S3_LTE_RLC_SN_MOD;
	if (offset >= S3_LTE_RLC_RX_WINDOW || (rx->held >> offset) & 1U) {
		return 0; /* Duplicate, or beyond what we can track. */
	}
	if (offset > 0) {
		/* Segments of a later SN are not held: the STATUS PDU NACKs that SN. */
		if (amd.segment) return 0;
		if (rx->hold_size + hold_record + size > sizeof(rx->hold)) return 0;
		uint8_t *record = rx->hold + rx->hold_size;
		record[0] = size >> 8;
		record[1] = (uint8_t)size;
		memcpy(record + hold_record, pdu, size);
		rx->hold_size += hold_record + size;
		rx->held |= 1UL << offset;
		if (offset + 1U > rx->vr_h) rx->vr_h = offset + 1U;
		return 0;
	}

	/* SN VR(R), whole or a segment: take the bytes from seg_so on, in order. */
	if (!rx->vr_h) rx->vr_h = 1;
	size_t end = amd.so + amd.size;
	if (amd.so > rx->seg_so || end <= rx->seg_so) return 0; /* A byte gap, or nothing new. */
	s3_lte_rlc_amd_trim(&amd, rx->seg_so - amd.so);
	int delivered = reassemble(rx, &amd, deliver, context);
	if (!amd.lsf) {
		rx->seg_so = (uint16_t)end;
		return delivered;
	}
	rx->seg_so = 0;
	advance(rx);
	while (rx->held & 1U) {
		uint8_t *record = held_pdu(rx);
		if (!record || s3_lte_rlc_amd_parse(record + hold_record, record_size(record), &amd)) {
			return -EFAULT; /* Not reachable: held PDUs were parsed on entry. */
		}
		delivered += reassemble(rx, &amd, deliver, context);
		size_t used = hold_record + record_size(record);
		size_t after = rx->hold + rx->hold_size - (record + used);
		memmove(record, record + used, after);
		rx->hold_size -= used;
		advance(rx);
	}
	return delivered;
}

int s3_lte_rlc_status_parse(const uint8_t *pdu, size_t size, struct s3_lte_rlc_status *status)
{
	if (!pdu || !status || size < 2) return -EBADMSG;
	struct bit_reader in = {.bytes = pdu, .bits = size * 8};
	*status = (struct s3_lte_rlc_status){0};
	if (read_bits(&in, 4) != 0) return -EBADMSG; /* D/C = control, CPT = STATUS. */
	status->ack_sn = read_bits(&in, 10);
	bool more = read_bits(&in, 1);
	while (more) {
		if (status->nacks == S3_LTE_RLC_MAX_NACKS) return -E2BIG;
		unsigned i = status->nacks++;
		status->nack_sn[i] = read_bits(&in, 10);
		more = read_bits(&in, 1);
		status->segment[i] = read_bits(&in, 1);
		if (status->segment[i]) {
			status->so_start[i] = read_bits(&in, 15);
			status->so_end[i] = read_bits(&in, 15);
		}
		if (in.truncated) return -EBADMSG;
	}
	return in.truncated ? -EBADMSG : 0;
}

int s3_lte_rlc_status_encode(const struct s3_lte_rlc_status *status, uint8_t *out,
			     size_t capacity)
{
	if (!status || !out || status->nacks > S3_LTE_RLC_MAX_NACKS ||
	    status->ack_sn >= S3_LTE_RLC_SN_MOD) return -EINVAL;
	size_t bits = 15;
	for (unsigned i = 0; i < status->nacks; i++) bits += 12 + (status->segment[i] ? 30 : 0);
	size_t bytes = (bits + 7) / 8;
	if (bytes > capacity) return -ENOSPC;

	memset(out, 0, bytes);
	size_t pos = 4; /* D/C = 0, CPT = 000. */
	write_bits(out, &pos, status->ack_sn, 10);
	write_bits(out, &pos, status->nacks != 0, 1);
	for (unsigned i = 0; i < status->nacks; i++) {
		write_bits(out, &pos, status->nack_sn[i] % S3_LTE_RLC_SN_MOD, 10);
		write_bits(out, &pos, i + 1U < status->nacks, 1);
		write_bits(out, &pos, status->segment[i], 1);
		if (status->segment[i]) {
			write_bits(out, &pos, status->so_start[i], 15);
			write_bits(out, &pos, status->so_end[i], 15);
		}
	}
	return bytes;
}

int s3_lte_rlc_am_status(const struct s3_lte_rlc_am_rx *rx, uint8_t *out, size_t capacity)
{
	if (!rx) return -EINVAL;
	struct s3_lte_rlc_status status = {0};
	unsigned reported = rx->vr_h;
	for (unsigned k = 0; k < rx->vr_h; k++) {
		if ((rx->held >> k) & 1U) continue;
		if (status.nacks == S3_LTE_RLC_MAX_NACKS) {
			reported = k; /* ACK_SN may stop at the first unlisted gap. */
			break;
		}
		status.nack_sn[status.nacks++] = (rx->vr_r + k) % S3_LTE_RLC_SN_MOD;
	}
	status.ack_sn = (rx->vr_r + reported) % S3_LTE_RLC_SN_MOD;
	return s3_lte_rlc_status_encode(&status, out, capacity);
}

/* RRC */

int s3_lte_rrc_dl_dcch(const uint8_t *rrc, size_t size, struct s3_lte_rrc_dl *msg,
		       uint8_t *nas, size_t capacity)
{
	if (!rrc || !msg || (capacity && !nas)) return -EINVAL;
	struct bit_reader in = {.bytes = rrc, .bits = size * 8};

	*msg = (struct s3_lte_rrc_dl){.message = S3_LTE_RRC_DL_MESSAGE_CLASS_EXTENSION};
	if (read_bits(&in, 1)) return in.truncated ? -EBADMSG : -ENOTSUP;
	msg->message = read_bits(&in, 4);
	msg->transaction = read_bits(&in, 2);
	if (in.truncated) return -EBADMSG;
	if (msg->message != S3_LTE_RRC_DL_INFORMATION_TRANSFER) return -ENOTSUP;

	/* criticalExtensions c1, dlInformationTransfer-r8. */
	if (read_bits(&in, 1) || read_bits(&in, 2)) return in.truncated ? -EBADMSG : -ENOTSUP;
	/* The nonCriticalExtension bit; that extension follows the NAS PDU. */
	read_bits(&in, 1);
	if (read_bits(&in, 2) != 0) return in.truncated ? -EBADMSG : -ENOTSUP; /* Not NAS. */

	/* OCTET STRING length determinant, X.691 11.9.3.6/11.9.3.7. */
	size_t length = read_bits(&in, 8);
	if (length & 0x80U) {
		if (length & 0x40U) return in.truncated ? -EBADMSG : -ENOTSUP; /* Fragmented. */
		length = ((length & 0x3fU) << 8) | read_bits(&in, 8);
	}
	if (in.truncated || length == 0 || length * 8 > in.bits - in.pos) return -EBADMSG;
	if (length > capacity) return -ENOSPC;
	for (size_t i = 0; i < length; i++) nas[i] = read_bits(&in, 8);
	return length;
}

/* Normally small non-negative whole number (X.691 10.6): extension indices. */
static unsigned read_small(struct bit_reader *in)
{
	if (!read_bits(in, 1)) return read_bits(in, 6);
	in->truncated = true; /* >= 64: never used by these messages. */
	return 0;
}

/* Length determinant (X.691 10.9.3.6-8), no fragmentation. */
static size_t read_length(struct bit_reader *in)
{
	size_t length = read_bits(in, 8);
	if (length & 0x80U) {
		if (length & 0x40U) {
			in->truncated = true;
			return 0;
		}
		length = ((length & 0x3fU) << 8) | read_bits(in, 8);
	}
	return length;
}

static void skip_bits(struct bit_reader *in, size_t count)
{
	if (count > in->bits - in->pos) {
		in->truncated = true;
		in->pos = in->bits;
	} else {
		in->pos += count;
	}
}

/* Extension additions of a SEQUENCE (X.691 19.7): bitmap length, bitmap, open types. */
static void skip_extensions(struct bit_reader *in)
{
	unsigned count = read_small(in) + 1U;
	unsigned present = 0;
	for (unsigned i = 0; i < count; i++) present += read_bits(in, 1);
	while (present-- && !in->truncated) skip_bits(in, 8 * read_length(in));
}

/* Unknown extension alternative of a CHOICE (X.691 23.8): index, open type. */
static void skip_choice_extension(struct bit_reader *in)
{
	(void)read_small(in);
	skip_bits(in, 8 * read_length(in));
}

static int dl_dcch_header(struct bit_reader *in, unsigned message, uint8_t *transaction)
{
	if (read_bits(in, 1) || read_bits(in, 4) != message) return in->truncated ? -EBADMSG : -EINVAL;
	*transaction = read_bits(in, 2);
	if (read_bits(in, 1)) return in->truncated ? -EBADMSG : -ENOTSUP; /* criticalExtensionsFuture */
	return in->truncated ? -EBADMSG : 0;
}

int s3_lte_rrc_security_mode_command(const uint8_t *rrc, size_t size, struct s3_lte_rrc_smc *smc)
{
	if (!rrc || !smc) return -EINVAL;
	struct bit_reader in = {.bytes = rrc, .bits = size * 8};
	*smc = (struct s3_lte_rrc_smc){0};
	int rc = dl_dcch_header(&in, S3_LTE_RRC_DL_SECURITY_MODE_COMMAND, &smc->transaction);
	if (rc) return rc;
	if (read_bits(&in, 2)) return in.truncated ? -EBADMSG : -ENOTSUP; /* c1: r8, spares */
	(void)read_bits(&in, 1);	/* nonCriticalExtension present */
	(void)read_bits(&in, 1);	/* SecurityConfigSMC extension bit (additions follow) */
	smc->eea = read_bits(&in, 1) ? 0xff : read_bits(&in, 3);
	if (smc->eea == 0xff) (void)read_small(&in);
	smc->eia = read_bits(&in, 1) ? 0xff : read_bits(&in, 3);
	return in.truncated ? -EBADMSG : 0;
}

int s3_lte_rrc_ue_capability_enquiry(const uint8_t *rrc, size_t size, uint8_t *transaction,
				     uint8_t *rats)
{
	if (!rrc || !transaction || !rats) return -EINVAL;
	struct bit_reader in = {.bytes = rrc, .bits = size * 8};
	*rats = 0;
	int rc = dl_dcch_header(&in, S3_LTE_RRC_DL_UE_CAPABILITY_ENQUIRY, transaction);
	if (rc) return rc;
	if (read_bits(&in, 2)) return in.truncated ? -EBADMSG : -ENOTSUP;
	(void)read_bits(&in, 1);	/* nonCriticalExtension present */
	unsigned count = read_bits(&in, 3) + 1U;
	for (unsigned i = 0; i < count; i++) {
		if (read_bits(&in, 1)) {
			(void)read_small(&in); /* Extension RAT: not ours. */
			continue;
		}
		*rats |= (uint8_t)(1U << read_bits(&in, 3));
	}
	return in.truncated ? -EBADMSG : 0;
}

int s3_lte_uper_octets(const uint8_t *bytes, size_t size, size_t bit, uint8_t *out,
		       size_t capacity)
{
	if (!bytes || (capacity && !out)) return -EINVAL;
	struct bit_reader in = {.bytes = bytes, .bits = size * 8, .pos = bit};
	if (bit > in.bits) return -EBADMSG;
	size_t length = read_length(&in);
	if (in.truncated || length * 8 > in.bits - in.pos) return -EBADMSG;
	if (length > capacity) return -ENOSPC;
	for (size_t i = 0; i < length; i++) out[i] = read_bits(&in, 8);
	return (int)length;
}

int s3_lte_rrc_reconfig_nas_at(const uint8_t *rrc, size_t size, size_t nas_bit,
			       struct s3_lte_rrc_reconfig *rc)
{
	if (!rrc || !rc || nas_bit < 4) return -EINVAL;
	struct bit_reader in = {.bytes = rrc, .bits = size * 8, .pos = nas_bit - 4};
	unsigned count = read_bits(&in, 4) + 1U;
	if (count > 11) return -EBADMSG; /* maxDRB */
	for (unsigned i = 0; i < count; i++) {
		size_t length = read_length(&in);
		if (in.truncated || length == 0) return -EBADMSG;
		skip_bits(&in, 8 * length);
	}
	if (in.truncated) return -EBADMSG;
	rc->nas_count = (uint8_t)count;
	rc->nas_bit = (uint16_t)nas_bit;
	rc->rrcd_bit = (rc->present & S3_LTE_RECONF_RADIO_RESOURCE) ? (uint16_t)in.pos : 0;
	return 0;
}

int s3_lte_rrc_reconfiguration(const uint8_t *rrc, size_t size, struct s3_lte_rrc_reconfig *rc)
{
	if (!rrc || !rc || size >= 8192) return -EINVAL;
	struct bit_reader in = {.bytes = rrc, .bits = size * 8};
	*rc = (struct s3_lte_rrc_reconfig){0};
	int ret = dl_dcch_header(&in, S3_LTE_RRC_DL_CONNECTION_RECONFIGURATION, &rc->transaction);
	if (ret) return ret;
	if (read_bits(&in, 3)) return in.truncated ? -EBADMSG : -ENOTSUP; /* c1: r8, spares */
	for (unsigned i = 0; i < 6; i++) rc->present |= (uint8_t)(read_bits(&in, 1) << i);
	if (in.truncated) return -EBADMSG;
	if (rc->present & (S3_LTE_RECONF_MEAS_CONFIG | S3_LTE_RECONF_MOBILITY)) return 0;
	if (rc->present & S3_LTE_RECONF_NAS) return s3_lte_rrc_reconfig_nas_at(rrc, size, in.pos + 4, rc);
	if (rc->present & S3_LTE_RECONF_RADIO_RESOURCE) rc->rrcd_bit = (uint16_t)in.pos;
	return 0;
}

/* RLC-Config (TS 36.331 6.3.2). */
static void read_rlc_config(struct bit_reader *in, struct s3_lte_drb *drb)
{
	if (read_bits(in, 1)) {
		skip_choice_extension(in);
		drb->rlc_mode = S3_LTE_RLC_NONE;
		return;
	}
	unsigned mode = read_bits(in, 2);
	drb->rlc_mode = (uint8_t)(S3_LTE_RLC_AM + mode);
	/* am: UL-AM (t-PollRetransmit, pollPDU, pollByte, maxRetxThreshold), t-Reordering, t-StatusProhibit;
	 * um-Bi-Directional: two SN field lengths, t-Reordering; um-Uni-Directional-UL / -DL. */
	static const uint8_t bits[4] = {16 + 5 + 6, 2 + 5, 1, 1 + 5};
	skip_bits(in, bits[mode]);
}

static void read_lc_config(struct bit_reader *in, struct s3_lte_drb *drb)
{
	bool extended = read_bits(in, 1);
	if (read_bits(in, 1)) { /* ul-SpecificParameters */
		bool lcg = read_bits(in, 1);
		skip_bits(in, 4 + 4 + 3); /* priority, prioritisedBitRate, bucketSizeDuration */
		drb->lcg = lcg ? read_bits(in, 2) : 0xff;
	}
	if (extended) skip_extensions(in);
}

static void read_pdcp_config(struct bit_reader *in, struct s3_lte_drb *drb)
{
	bool extended = read_bits(in, 1);
	bool discard = read_bits(in, 1), am = read_bits(in, 1), um = read_bits(in, 1);
	skip_bits(in, (discard ? 3U : 0U) + am); /* discardTimer, statusReportRequired */
	if (um) drb->pdcp_sn_bits = read_bits(in, 1) ? 12 : 7;
	if (read_bits(in, 1)) { /* headerCompression rohc */
		bool rohc_extended = read_bits(in, 1);
		if (read_bits(in, 1)) skip_bits(in, 14); /* maxCID */
		skip_bits(in, 9);
		if (rohc_extended) skip_extensions(in);
	}
	if (extended) skip_extensions(in);
}

/* MAC-MainConfig (only skipped: physicalConfigDedicated follows it). False if it does not decode. */
static bool skip_mac_main(struct bit_reader *in)
{
	static const uint8_t long_drx_bits[16] = {4, 5, 5, 6, 6, 7, 7, 8, 8, 9, 9, 10, 10, 11, 11, 12};
	if (read_bits(in, 1)) return !in->truncated; /* defaultValue */
	const bool extended = read_bits(in, 1);
	const unsigned fields = read_bits(in, 3); /* ul-SCH-Config, drx-Config, phr-Config */
	if (fields & 4U) {
		const unsigned ul = read_bits(in, 2); /* maxHARQ-Tx, periodicBSR-Timer */
		skip_bits(in, ((ul & 2U) ? 4U : 0U) + ((ul & 1U) ? 4U : 0U) + 3U + 1U);
	}
	if ((fields & 2U) && read_bits(in, 1)) { /* drx-Config setup */
		const bool short_drx = read_bits(in, 1);
		skip_bits(in, 4U + 5U + 3U);
		skip_bits(in, long_drx_bits[read_bits(in, 4)]);
		if (short_drx) skip_bits(in, 4U + 4U);
	}
	skip_bits(in, 3); /* timeAlignmentTimerDedicated */
	if ((fields & 1U) && read_bits(in, 1)) skip_bits(in, 8); /* phr-Config setup */
	if (extended) skip_extensions(in);
	return !in->truncated;
}

static void skip_tpc(struct bit_reader *in)
{
	if (!read_bits(in, 1)) return;
	skip_bits(in, 16);
	skip_bits(in, read_bits(in, 1) ? 5U : 4U);
}

/* PhysicalConfigDedicated root (its extension additions are not read: nothing after them is needed). */
static bool read_phys(struct bit_reader *in, struct s3_lte_ded *d)
{
	static const uint8_t codebook_bits[8] = {2, 4, 6, 64, 4, 16, 4, 16};
	(void)read_bits(in, 1);
	const unsigned f = read_bits(in, 10);
	if (f & 0x200U) skip_bits(in, 3); /* pdsch p-a */
	if (f & 0x100U) { /* pucch: tdd-AckNackFeedbackMode present, ackNackRepetition */
		const bool tdd = read_bits(in, 1);
		if (read_bits(in, 1)) skip_bits(in, 2U + 11U);
		if (tdd) skip_bits(in, 1);
	}
	if (f & 0x080U) skip_bits(in, 12); /* pusch beta offsets */
	if (f & 0x040U) { /* uplinkPowerControlDedicated */
		const bool filter = read_bits(in, 1);
		skip_bits(in, 14);
		if (filter) {
			if (read_bits(in, 1)) return false; /* filterCoefficient extension value */
			skip_bits(in, 4);
		}
	}
	if (f & 0x020U) skip_tpc(in);
	if (f & 0x010U) skip_tpc(in);
	if (f & 0x008U) { /* cqi-ReportConfig */
		const unsigned cqi = read_bits(in, 2);
		if (cqi & 2U) skip_bits(in, 3); /* cqi-ReportModeAperiodic */
		skip_bits(in, 3);		 /* nomPDSCH-RS-EPRE-Offset */
		if ((cqi & 1U) && read_bits(in, 1)) {
			const bool ri = read_bits(in, 1);
			d->cqi = 1;
			d->cqi_resource = (uint16_t)read_bits(in, 11);
			d->cqi_pmi_index = (uint16_t)read_bits(in, 10);
			if (read_bits(in, 1)) skip_bits(in, 2); /* subbandCQI k */
			if (ri) {
				d->ri = 1;
				d->ri_index = (uint16_t)read_bits(in, 10);
			}
			skip_bits(in, 1); /* simultaneousAckNackAndCQI */
		}
	}
	if ((f & 0x004U) && read_bits(in, 1)) skip_bits(in, 24); /* soundingRS-UL-ConfigDedicated setup */
	if ((f & 0x002U) && !read_bits(in, 1)) { /* antennaInfo explicitValue */
		const bool codebook = read_bits(in, 1);
		skip_bits(in, 3); /* transmissionMode */
		if (codebook) skip_bits(in, codebook_bits[read_bits(in, 3)]);
		if (read_bits(in, 1)) skip_bits(in, 1); /* ue-TransmitAntennaSelection setup */
	}
	if ((f & 0x001U) && read_bits(in, 1)) {
		d->sr = 1;
		d->sr_resource = (uint16_t)read_bits(in, 11);
		d->sr_index = (uint8_t)read_bits(in, 8);
		skip_bits(in, 3); /* dsr-TransMax */
	}
	return !in->truncated;
}

/* After the DRB list: drb-ToReleaseList, mac-MainConfig, physicalConfigDedicated. */
static void read_ded(struct bit_reader *in, struct s3_lte_rrc_rrcd *out)
{
	if (out->present & 8U) skip_bits(in, 5U * (read_bits(in, 4) + 1U));
	if ((out->present & 4U) && !skip_mac_main(in)) return;
	if ((out->present & 2U) || !(out->present & 1U) || in->truncated) return;
	struct s3_lte_ded d = {0};
	if (read_phys(in, &d)) {
		d.n = 1;
		out->ded = d;
	}
}

static void read_drb(struct bit_reader *in, struct s3_lte_drb *drb)
{
	*drb = (struct s3_lte_drb){.lcg = 0xff};
	bool extended = read_bits(in, 1);
	bool eps = read_bits(in, 1), pdcp = read_bits(in, 1), rlc = read_bits(in, 1);
	bool lcid = read_bits(in, 1), lc = read_bits(in, 1);
	if (eps) skip_bits(in, 4); /* eps-BearerIdentity */
	drb->drb_id = (uint8_t)(read_bits(in, 5) + 1U);
	if (pdcp) read_pdcp_config(in, drb);
	if (rlc) read_rlc_config(in, drb);
	if (lcid) drb->lcid = (uint8_t)(read_bits(in, 3) + 3U);
	if (lc) read_lc_config(in, drb);
	if (extended) skip_extensions(in);
}

int s3_lte_rrc_radio_resource_config(const uint8_t *rrc, size_t size, size_t bit,
				     struct s3_lte_rrc_rrcd *out)
{
	if (!rrc || !out) return -EINVAL;
	struct bit_reader in = {.bytes = rrc, .bits = size * 8, .pos = bit};
	*out = (struct s3_lte_rrc_rrcd){0};
	(void)read_bits(&in, 1); /* Extension bit: additions come after the root. */
	bool srbs = read_bits(&in, 1), drbs = read_bits(&in, 1);
	/* drb-ToReleaseList, mac-MainConfig, sps-Config, physicalConfigDedicated */
	out->present = (uint8_t)read_bits(&in, 4);
	if (srbs) {
		unsigned count = read_bits(&in, 1) + 1U;
		for (unsigned i = 0; i < count && !in.truncated; i++) {
			struct s3_lte_drb scratch = {0};
			bool extended = read_bits(&in, 1);
			bool rlc = read_bits(&in, 1), lc = read_bits(&in, 1);
			if (read_bits(&in, 1)) out->srb2 = true; /* srb-Identity 2 */
			if (rlc && !read_bits(&in, 1)) read_rlc_config(&in, &scratch);
			if (lc && !read_bits(&in, 1)) read_lc_config(&in, &scratch);
			if (extended) skip_extensions(&in);
		}
	}
	if (in.truncated) return -EBADMSG;
	if (!drbs) {
		read_ded(&in, out);
		return 0;
	}
	out->drbs = (uint8_t)(read_bits(&in, 4) + 1U);
	struct s3_lte_drb *drb = &out->drb;
	read_drb(&in, drb);
	if (in.truncated) return -EBADMSG;
	if (drb->rlc_mode == S3_LTE_RLC_AM) drb->pdcp_sn_bits = 12; /* TS 36.323 6.2.3 */
	drb->parsed = 1;
	/* The other DRBs only to reach what follows. */
	for (unsigned i = 1; i < out->drbs && !in.truncated; i++) {
		struct s3_lte_drb scratch;
		read_drb(&in, &scratch);
	}
	if (!in.truncated) read_ded(&in, out);
	return 0;
}

int s3_lte_rrc_ul_simple(uint8_t message, uint8_t transaction, uint8_t *out, size_t capacity)
{
	if (!out || transaction > 3 ||
	    (message != S3_LTE_RRC_UL_RECONFIGURATION_COMPLETE &&
	     message != S3_LTE_RRC_UL_SECURITY_MODE_COMPLETE &&
	     message != S3_LTE_RRC_UL_SECURITY_MODE_FAILURE)) {
		return -EINVAL;
	}
	if (capacity < 2) return -ENOSPC;
	out[0] = out[1] = 0;
	size_t pos = 0;
	write_bits(out, &pos, 0, 1);
	write_bits(out, &pos, message, 4);
	write_bits(out, &pos, transaction, 2);
	write_bits(out, &pos, 0, 2);
	return 2;
}

int s3_lte_ue_eutra_capability(unsigned band, uint8_t *out, size_t capacity)
{
	enum { bits = 88 };
	if (!out || band < 1 || band > 64) return -EINVAL;
	if (capacity < bits / 8) return -ENOSPC;
	memset(out, 0, bits / 8);
	size_t pos = 0;
	write_bits(out, &pos, 0x2, 2);	/* featureGroupIndicators present, no nonCriticalExtension */
	write_bits(out, &pos, 0, 1 + 3);	/* accessStratumRelease rel8 */
	write_bits(out, &pos, 1 - 1, 3);	/* ue-Category 1 */
	write_bits(out, &pos, 0, 1 + 1 + 9);	/* pdcp: no extension, default contexts, no ROHC */
	write_bits(out, &pos, 0, 2);	/* phyLayerParameters: no antenna selection, no UE-RS */
	write_bits(out, &pos, 0, 6);	/* rf: one band */
	write_bits(out, &pos, band - 1U, 6);
	write_bits(out, &pos, 0, 1);	/* halfDuplex FALSE */
	write_bits(out, &pos, 0, 6);	/* meas: one band */
	write_bits(out, &pos, 0, 1);	/* no interRAT-BandList */
	write_bits(out, &pos, 0, 6);	/* one interFreqBandList entry */
	write_bits(out, &pos, 1, 1);	/* interFreqNeedForGaps TRUE */
	write_bits(out, &pos, 0, 16);	/* featureGroupIndicators: none */
	write_bits(out, &pos, 0, 16);
	write_bits(out, &pos, 0, 7);	/* interRAT-Parameters: none */
	return pos == bits ? bits / 8 : -EFAULT;
}

int s3_lte_rrc_ue_capability_information(uint8_t transaction, unsigned band, bool eutra,
					 uint8_t *out, size_t capacity)
{
	uint8_t capability[16];
	int n = eutra ? s3_lte_ue_eutra_capability(band, capability, sizeof(capability)) : 0;
	if (n < 0) return n;
	if (!out || transaction > 3) return -EINVAL;
	size_t bits = 16 + (eutra ? 4 + 8 + 8 * (size_t)n : 0);
	size_t bytes = (bits + 7) / 8;
	if (capacity < bytes) return -ENOSPC;
	memset(out, 0, bytes);
	size_t pos = 0;
	write_bits(out, &pos, 0, 1);
	write_bits(out, &pos, S3_LTE_RRC_UL_UE_CAPABILITY_INFORMATION, 4);
	write_bits(out, &pos, transaction, 2);
	write_bits(out, &pos, 0, 1 + 3);	/* criticalExtensions c1, ueCapabilityInformation-r8 */
	write_bits(out, &pos, 0, 1);	/* no nonCriticalExtension */
	write_bits(out, &pos, eutra ? 1 : 0, 4); /* ue-CapabilityRAT-ContainerList size */
	if (eutra) {
		write_bits(out, &pos, 0, 1 + 3);	/* rat-Type eutra */
		write_bits(out, &pos, (unsigned)n, 8);
		for (int i = 0; i < n; i++) write_bits(out, &pos, capability[i], 8);
	}
	return (int)bytes;
}

/* SRB1 receive path */

/* Runs inside the RLC call: the PDCP PDU is queued whole, no NAS processing here. */
static void srb1_deliver(void *context, const uint8_t *sdu, size_t size)
{
	struct s3_lte_srb1_rx *rx = context;
	if (rx->queue_used + 2U + size > sizeof(rx->queue) || size > 0xffffU) return;
	uint8_t *record = rx->queue + rx->queue_used;
	record[0] = (uint8_t)(size >> 8);
	record[1] = (uint8_t)size;
	memcpy(record + 2, sdu, size);
	rx->queue_used += (uint16_t)(2U + size);
	rx->pdus++;
}

int s3_lte_srb1_rx_mac(struct s3_lte_srb1_rx *rx, const uint8_t *pdu, size_t size,
		       struct s3_lte_srb1_rx_result *result)
{
	if (!rx || !result) return -EINVAL;
	*result = (struct s3_lte_srb1_rx_result){.sn = -1, .ta = -1, .nack_sn = -1};
	struct s3_lte_dl_mac mac;
	int sdus = s3_lte_dl_mac_demux(pdu, size, &mac);
	if (sdus < 0) return sdus;
	if (mac.ta_present) result->ta = (int8_t)mac.ta_command;
	const struct s3_lte_dl_sdu *srb1 = s3_lte_dl_srb1(&mac);
	if (!srb1 || srb1->size == 0) return sdus;

	if (!s3_lte_rlc_is_data(srb1->bytes, srb1->size)) {
		struct s3_lte_rlc_status status;
		result->kind = S3_LTE_SRB1_RX_STATUS;
		int rc = s3_lte_rlc_status_parse(srb1->bytes, srb1->size, &status);
		result->rlc = (int8_t)rc;
		if (rc == 0) {
			result->sn = (int16_t)status.ack_sn;
			result->nacks = status.nacks;
			if (status.nacks) result->nack_sn = (int16_t)status.nack_sn[0];
		}
		return sdus;
	}
	result->kind = S3_LTE_SRB1_RX_DATA;
	result->rlc = (int8_t)s3_lte_rlc_am_rx_pdu(&rx->rlc, srb1->bytes, srb1->size, srb1_deliver, rx);
	return sdus;
}

uint8_t *s3_lte_srb1_rx_peek(struct s3_lte_srb1_rx *rx, size_t *size)
{
	if (!rx || !rx->pdus || rx->queue_used < 2) return NULL;
	if (size) *size = (size_t)rx->queue[0] << 8 | rx->queue[1];
	return rx->queue + 2;
}

void s3_lte_srb1_rx_pop(struct s3_lte_srb1_rx *rx)
{
	if (!rx || !rx->pdus || rx->queue_used < 2) return;
	size_t used = 2U + ((size_t)rx->queue[0] << 8 | rx->queue[1]);
	if (used > rx->queue_used) used = rx->queue_used;
	memmove(rx->queue, rx->queue + used, rx->queue_used - used);
	memset(rx->queue + rx->queue_used - used, 0, used);
	rx->queue_used -= (uint16_t)used;
	rx->pdus--;
}

/* Foreign UE DL chain (s3_lte_dl.h): someone else's downlink RRC, host-buildable framing only. */

int s3_lte_rrc_dl_ccch(const uint8_t *rrc, size_t size, struct s3_lte_rrc_dl_ccch *msg)
{
	if (!rrc || !msg || size < 1) return -EINVAL;
	struct bit_reader in = {.bytes = rrc, .bits = size * 8};
	if (read_bits(&in, 1)) return in.truncated ? -EBADMSG : -ENOTSUP; /* messageClassExtension */
	msg->message = (uint8_t)read_bits(&in, 2);
	msg->transaction = (uint8_t)read_bits(&in, 2);
	/* RRCConnectionSetup-r8: criticalExtensions c1 -> rrcConnectionSetup-r8 (index 0). */
	if (read_bits(&in, 1) || read_bits(&in, 3) != 0) return in.truncated ? -EBADMSG : -ENOTSUP;
	return in.truncated ? -EBADMSG : 0;
}

int s3_lte_rrc_dl_dcch_header(const uint8_t *rrc, size_t size, struct s3_lte_rrc_dl *msg)
{
	if (!rrc || !msg || size < 1) return -EINVAL;
	struct bit_reader in = {.bytes = rrc, .bits = size * 8};
	*msg = (struct s3_lte_rrc_dl){.message = S3_LTE_RRC_DL_MESSAGE_CLASS_EXTENSION};
	if (read_bits(&in, 1)) return in.truncated ? -EBADMSG : -ENOTSUP;
	msg->message = (uint8_t)read_bits(&in, 4);
	msg->transaction = (uint8_t)read_bits(&in, 2);
	return in.truncated ? -EBADMSG : 0;
}

static void foreign_deliver(void *context, const uint8_t *sdu, size_t size)
{
	struct s3_lte_foreign_dl *rx = context;
	if (size > sizeof(rx->srb1_sdu)) size = sizeof(rx->srb1_sdu);
	memcpy(rx->srb1_sdu, sdu, size);
	rx->srb1_sdu_size = size;
	rx->srb1_sdu_ready = true;
}

int s3_lte_foreign_dl_mac(struct s3_lte_foreign_dl *rx, const uint8_t *pdu, size_t size,
			  struct s3_lte_foreign_result *result)
{
	if (!rx || !result || !pdu) return -EINVAL;
	*result = (struct s3_lte_foreign_result){0};
	struct s3_lte_dl_mac mac;
	int sdus = s3_lte_dl_mac_demux(pdu, size, &mac);
	if (sdus < 0) return sdus;

	/* LCID 0: the CCCH SDU is the RRC message itself (RRCConnectionSetup answered to the T-CRNTI). */
	for (unsigned i = 0; i < mac.sdus; i++) {
		if (mac.sdu[i].lcid != S3_LTE_LCID_CCCH) continue;
		result->kind = S3_LTE_FOREIGN_CCCH;
		result->rrc = mac.sdu[i].bytes;
		result->rrc_size = mac.sdu[i].size;
		const int rc = s3_lte_rrc_dl_ccch(mac.sdu[i].bytes, mac.sdu[i].size, &result->ccch);
		result->ready = rc == 0;
		return rc == 0 ? 0 : rc;
	}

	/* LCID 1: SRB1, an RLC AM PDU; its SDU is a PDCP PDU, then the RRC DL-DCCH header. */
	const struct s3_lte_dl_sdu *srb1 = s3_lte_dl_srb1(&mac);
	if (!srb1 || srb1->size == 0) return sdus;
	if (!s3_lte_rlc_is_data(srb1->bytes, srb1->size)) return sdus; /* STATUS PDU: not ours to answer */

	/* Foreign stream: the first AMD PDU sets VR(R) to its SN (we don't know where the UE's SN
	 * stream started). */
	if (!rx->srb1_synced) {
		struct s3_lte_rlc_amd amd;
		if (s3_lte_rlc_amd_parse(srb1->bytes, srb1->size, &amd) != 0) return -EBADMSG;
		rx->srb1.vr_r = amd.sn;
		rx->srb1_synced = true;
	}
	rx->srb1_sdu_ready = false;
	result->kind = S3_LTE_FOREIGN_DCCH;
	result->rlc = s3_lte_rlc_am_rx_pdu(&rx->srb1, srb1->bytes, srb1->size, foreign_deliver, rx);
	if (!rx->srb1_sdu_ready || rx->srb1_sdu_size < 2) return 0; /* no whole SDU yet (a segment) */
	/* SRB PDCP header: 1 byte (SN 5 bits); before security there is no MAC-I. */
	result->rrc = rx->srb1_sdu + 1;
	result->rrc_size = rx->srb1_sdu_size - 1;
	const int rc = s3_lte_rrc_dl_dcch_header(result->rrc, result->rrc_size, &result->dcch);
	result->ready = rc == 0;
	return rc == 0 ? 0 : rc;
}

/* Null cipher: a SecurityModeCommand / SecurityConfigHO asking for EEA0 (no ciphering). */

bool s3_lte_sec_null_cipher(bool eea_set, unsigned eea)
{
	return eea_set && eea == 0; /* eea0: cipheringAlgorithm 0 = no ciphering */
}

int s3_lte_rrc_reconfig_security(const uint8_t *rrc, size_t size, struct s3_lte_rrc_sec *sec)
{
	if (!rrc || !sec || size < 1) return -EINVAL;
	struct bit_reader in = {.bytes = rrc, .bits = size * 8};
	uint8_t txn;
	if (dl_dcch_header(&in, S3_LTE_RRC_DL_CONNECTION_RECONFIGURATION, &txn) != 0) return -ENOTSUP;
	if (read_bits(&in, 3)) return in.truncated ? -EBADMSG : -ENOTSUP; /* c1: r8, spares */
	uint8_t present = 0;
	for (unsigned i = 0; i < 6; i++) present |= (uint8_t)(read_bits(&in, 1) << i);
	if (in.truncated) return -EBADMSG;
	if (present & ~S3_LTE_RECONF_SECURITY_HO) return -ENOTSUP; /* fields in the way: not reached here */
	if (!(present & S3_LTE_RECONF_SECURITY_HO)) return -ENODATA;
	/* SecurityConfigHO ::= SEQUENCE { handoverType CHOICE { intraLTE SEQ { securityAlgorithmConfig
	 * OPTIONAL, ...}, interRAT SEQ { securityAlgorithmConfig, ... } }, ... } */
	if (read_bits(&in, 1)) return in.truncated ? -EBADMSG : -ENOTSUP; /* SecurityConfigHO extension */
	if (read_bits(&in, 1)) return -ENOTSUP; /* interRAT: NAS security param, not decoded here */
	if (!read_bits(&in, 1)) return -ENODATA; /* no securityAlgorithmConfig in this intraLTE */
	sec->eea = read_bits(&in, 1) ? 0xff : (uint8_t)read_bits(&in, 3);
	if (sec->eea == 0xff) (void)read_small(&in);
	sec->eia = read_bits(&in, 1) ? 0xff : (uint8_t)read_bits(&in, 3);
	if (sec->eia == 0xff) (void)read_small(&in);
	return in.truncated ? -EBADMSG : 0;
}

bool s3_lte_foreign_null_cipher(const struct s3_lte_foreign_result *result)
{
	if (!result || !result->ready || !result->rrc) return false;
	if (result->dcch.message == S3_LTE_RRC_DL_SECURITY_MODE_COMMAND) {
		struct s3_lte_rrc_smc smc;
		if (s3_lte_rrc_security_mode_command(result->rrc, result->rrc_size, &smc) != 0) return false;
		return s3_lte_sec_null_cipher(smc.eea != 0xff, smc.eea);
	}
	if (result->dcch.message == S3_LTE_RRC_DL_CONNECTION_RECONFIGURATION) {
		struct s3_lte_rrc_sec sec;
		if (s3_lte_rrc_reconfig_security(result->rrc, result->rrc_size, &sec) != 0) return false;
		return s3_lte_sec_null_cipher(sec.eea != 0xff, sec.eea);
	}
	return false;
}

/* RRCConnectionRelease (36.331 6.2.2): releaseCause (2 bits), optional preamble (3 bits: redirectedCarrierInfo,
 * idleModeMobilityControlInfo, nonCriticalExtension), then the RedirectedCarrierInfo CHOICE (3 bits). */
int s3_lte_rrc_release_redirect(const uint8_t *rrc, size_t size, struct s3_lte_rrc_redirect *out)
{
	if (!rrc || !out || size < 1) return -EINVAL;
	struct bit_reader in = {.bytes = rrc, .bits = size * 8};
	uint8_t txn;
	int rc = dl_dcch_header(&in, S3_LTE_RRC_DL_CONNECTION_RELEASE, &txn);
	if (rc) return rc == -EINVAL ? -ENOTSUP : rc;
	*out = (struct s3_lte_rrc_redirect){.transaction = txn, .rat = S3_LTE_REDIRECT_NONE};
	if (read_bits(&in, 2)) return in.truncated ? -EBADMSG : -ENOTSUP; /* c1: r8, spares */
	const bool redir = read_bits(&in, 1) != 0, idle = read_bits(&in, 1) != 0;
	(void)read_bits(&in, 1); /* nonCriticalExtension */
	(void)read_bits(&in, 2); /* releaseCause (loadBalancingTAUrequired, other, spare2, spare1) */
	(void)idle;
	if (in.truncated) return -EBADMSG;
	if (!redir) return 0;
	if (read_bits(&in, 1)) return in.truncated ? -EBADMSG : -ENOTSUP; /* RedirectedCarrierInfo extension */
	const unsigned rat = read_bits(&in, 3);
	if (in.truncated || rat > 5) return in.truncated ? -EBADMSG : -ENOTSUP;
	out->rat = (uint8_t)(S3_LTE_REDIRECT_EUTRA + rat);
	return 0;
}

uint8_t s3_lte_foreign_redirect(const struct s3_lte_foreign_result *result)
{
	if (!result || !result->ready || !result->rrc) return S3_LTE_REDIRECT_NONE;
	if (result->dcch.message != S3_LTE_RRC_DL_CONNECTION_RELEASE) return S3_LTE_REDIRECT_NONE;
	struct s3_lte_rrc_redirect rel;
	if (s3_lte_rrc_release_redirect(result->rrc, result->rrc_size, &rel) != 0) return S3_LTE_REDIRECT_NONE;
	return rel.rat;
}
