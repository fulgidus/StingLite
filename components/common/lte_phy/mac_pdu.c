/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* CCCH request, MAC contention resolution, and random access response framing. */
#include <errno.h>
#include <string.h>
#include "esp_sdr/dl_decode.h"
#include "lte_phy_internal.h"

static const uint8_t rrc_ccch[ESP_SDR_MSG3_CCCH_BYTES] = {0x51, 0x12, 0x23, 0x34, 0x45, 0x56};

void esp_sdr_msg3_request(uint8_t ccch[ESP_SDR_MSG3_CCCH_BYTES], const uint8_t random_id[5])
{
  /* Release 8 UL-CCCH, randomValue identity and mo-Signalling cause. */
  ccch[0] = 0x50U | (random_id[0] >> 4);
  for (unsigned i = 1; i < 5; i++) ccch[i] = (uint8_t)(random_id[i - 1] << 4) | (random_id[i] >> 4);
  ccch[5] = (uint8_t)(random_id[4] << 4) | 6U;
}

int esp_sdr_msg3_mac_pdu(uint8_t *out, uint32_t tbs_bytes, const uint8_t *ccch)
{
  if (out == NULL || tbs_bytes < sizeof(rrc_ccch) + 1) return -EINVAL;

  if (ccch != NULL && ccch[0] == 0x3B) {
    /* Knock Msg3: ccch = {0x3B, C-RNTI hi, lo, short BSR}: C-RNTI MAC CE (LCID 27) and short BSR (LCID 29),
     * TS 36.321 6.1.3.2, 6.1.3.1; 7 bytes: two padding subheaders first, larger: padding last. */
    static const uint8_t fit[] = {0x3f, 0x3f, 0x3b, 0x1d}, more[] = {0x3b, 0x3d, 0x1f};
    const size_t header = tbs_bytes == 7 ? sizeof(fit) : sizeof(more);
    memcpy(out, tbs_bytes == 7 ? fit : more, header);
    memcpy(out + header, ccch + 1, 3);
    memset(out + header + 3, 0, tbs_bytes - header - 3);
    return 0;
  }
  size_t spare = tbs_bytes - sizeof(rrc_ccch) - 1;
  if (spare <= 2) {
    /* TS 36.321 §6.1.2: one or two padding subheaders precede the final SDU. */
    memset(out, 0x3f, spare);
    out[spare] = 0x00;
    memcpy(out + spare + 1, ccch ? ccch : rrc_ccch, sizeof(rrc_ccch));
  } else {
    /* With a following padding subheader, CCCH needs its explicit F/L octet. */
    out[0] = 0x20;
    out[1] = sizeof(rrc_ccch);
    out[2] = 0x1f;
    memcpy(out + 3, ccch ? ccch : rrc_ccch, sizeof(rrc_ccch));
    memset(out + 3 + sizeof(rrc_ccch), 0, spare - 2);
  }
  return 0;
}

struct dl_ccch_sdu {
  const uint8_t *bytes;
  size_t size;
  uint8_t ta_command;
  bool ta_present;
};

static int msg4_contention(const uint8_t *pdu, size_t size, const uint8_t *request,
                           struct dl_ccch_sdu *ccch)
{
  if (pdu == NULL || size == 0) return -EINVAL;

  size_t cursor = 0;
  size_t payload_size = 0;
  size_t identity = SIZE_MAX;
  size_t ta_offset = SIZE_MAX;
  size_t ccch_offset = SIZE_MAX;
  size_t ccch_size = 0;
  bool implicit_ccch = false;
  uint8_t header;

  do {
    if (cursor == size || (pdu[cursor] & 0xc0U) != 0) return -EBADMSG;
    header = pdu[cursor++];
    unsigned lcid = header & 0x1fU;
    size_t length = 0;

    if (lcid <= 10) {
      if (lcid == 0) {
        if (ccch && ccch_offset != SIZE_MAX) return -EBADMSG;
        ccch_offset = payload_size;
      }
      if (!(header & 0x20U)) {
        implicit_ccch = lcid == 0;
        break; /* The final SDU has an implicit length. */
      }
      if (cursor == size) return -EBADMSG;
      uint8_t encoded = pdu[cursor++];
      length = encoded & 0x7fU;
      if (encoded & 0x80U) {
        if (cursor == size) return -EBADMSG;
        length = (length << 8) | pdu[cursor++];
      }
      if (lcid == 0) ccch_size = length;
    } else if (lcid == 28 && identity == SIZE_MAX) {
      identity = payload_size;
      length = sizeof(rrc_ccch);
    } else if (lcid == 29) {
      if (ta_offset != SIZE_MAX) return -EBADMSG;
      ta_offset = payload_size;
      length = 1; /* Timing Advance Command. */
    } else if (lcid != 30 && lcid != 31) {
      return -EBADMSG;
    }
    if (length > size - payload_size) return -EBADMSG;
    payload_size += length;
  } while (header & 0x20U);

  if (payload_size > size - cursor) return -EBADMSG;
  if (identity == SIZE_MAX ||
      memcmp(pdu + cursor + identity, request ? request : rrc_ccch, sizeof(rrc_ccch)) != 0) {
    return 0;
  }
  if (ccch && ccch_offset != SIZE_MAX) {
    ccch->bytes = pdu + cursor + ccch_offset;
    ccch->size = implicit_ccch ? size - cursor - ccch_offset : ccch_size;
  }
  if (ccch && ta_offset != SIZE_MAX) {
    ccch->ta_present = true;
    ccch->ta_command = pdu[cursor + ta_offset] & 0x3fU;
  }
  return 1;
}

int esp_sdr_msg4_matches_request(const uint8_t *pdu, size_t size, const uint8_t *request)
{
  return msg4_contention(pdu, size, request, NULL);
}

static bool rrc_srb1(struct rrc_bits *in, struct esp_sdr_rrc_setup_sr *sr)
{
  if (rrc_read(in, 1) || rrc_read(in, 1)) return false; /* One SRB and no extensions. */
  unsigned fields = rrc_read(in, 2);
  if (rrc_read(in, 1)) return false; /* SRB identity 1. */
  sr->t_poll_ms = 45; /* SRB1 default (TS 36.331 9.2.1.1) */
  if ((fields & 2) && !rrc_read(in, 1)) {
    if (rrc_read(in, 3) != 0) return false; /* Root RLC-Config AM. */
    unsigned t = rrc_read(in, 6); /* t-PollRetransmit: ms5..ms250 by 5, ms300..ms500 by 50 */
    sr->t_poll_ms = (uint16_t)(t < 50 ? 5 * (t + 1) : t < 55 ? 50 * (t - 44) : 500);
    rrc_read(in, 21); /* Other AM timers and poll thresholds. */
  }
  if ((fields & 1) && !rrc_read(in, 1)) {
    if (rrc_read(in, 1)) return false;
    if (rrc_read(in, 1)) {
      unsigned group = rrc_read(in, 1);
      rrc_read(in, 11); /* Priority, bit rate and bucket size. */
      if (group) sr->srb1_lcg = rrc_read(in, 2);
    }
  }
  return true;
}

static bool rrc_mac_main(struct rrc_bits *in, struct esp_sdr_rrc_setup_sr *sr)
{
  if (rrc_read(in, 1)) return true; /* Default configuration. */
  if (rrc_read(in, 1)) return false;
  unsigned fields = rrc_read(in, 3);
  if (fields & 4) {
    unsigned ul_fields = rrc_read(in, 2);
    if (ul_fields & 2) rrc_read(in, 4); /* maxHARQ-Tx. */
    if (ul_fields & 1) rrc_read(in, 4); /* periodicBSR-Timer. */
    rrc_read(in, 3); /* retxBSR-Timer. */
    if (rrc_read(in, 1)) return false; /* TTI bundling requires a different scheduler. */
  }
  if ((fields & 2) && rrc_read(in, 1)) return false; /* DRX setup. */
  rrc_read(in, 3); /* timeAlignmentTimerDedicated. */
  if ((fields & 1) && rrc_read(in, 1)) rrc_read(in, 8); /* PHR setup. */
  return true;
}

static bool rrc_physical_setup(struct rrc_bits *in, struct esp_sdr_rrc_setup_sr *sr)
{
  if (rrc_read(in, 1)) return false;
  unsigned fields = rrc_read(in, 10);
  if (fields & 0x200) rrc_read(in, 3); /* PDSCH p-a. */
  if (fields & 0x100) {
    if (rrc_read(in, 1) || rrc_read(in, 1)) return false; /* Bundling or ACK repetition. */
  }
  if (fields & 0x080) rrc_read(in, 12); /* PUSCH beta offsets. */
  if (fields & 0x040) {
    unsigned filter = rrc_read(in, 1);
    rrc_read(in, 14); /* Dedicated power offsets and accumulation flags. */
    if (filter) {
      if (rrc_read(in, 1)) return false;
      rrc_read(in, 4);
    }
  }
  if ((fields & 0x020) && rrc_read(in, 1)) return false; /* PUCCH TPC setup. */
  if ((fields & 0x010) && rrc_read(in, 1)) return false; /* PUSCH TPC setup. */
  if (fields & 0x008) {
    unsigned cqi = rrc_read(in, 2);
    if (cqi & 2) rrc_read(in, 3); /* Aperiodic mode. */
    rrc_read(in, 3); /* RS EPRE offset. */
    if ((cqi & 1) && rrc_read(in, 1)) {
      unsigned ri = rrc_read(in, 1);
      sr->cqi_present = true;
      rrc_read(in, 11); /* n(2)PUCCH. */
      sr->cqi_pmi_index = rrc_read(in, 10);
      sr->cqi_subband = rrc_read(in, 1);
      if (sr->cqi_subband) rrc_read(in, 2); /* Subband k. */
      if (ri) {
        sr->ri_present = true;
        sr->ri_index = rrc_read(in, 10);
      }
      rrc_read(in, 1); /* simultaneousAckNackAndCQI. */
    }
  }
  if ((fields & 0x004) && rrc_read(in, 1)) return false; /* Dedicated SRS setup. */
  if ((fields & 0x002) && !rrc_read(in, 1)) {
    static const uint8_t codebook_bits[] = {2, 4, 6, 64, 4, 16, 4, 16};
    unsigned codebook = rrc_read(in, 1);
    rrc_read(in, 3); /* transmissionMode. */
    if (codebook) {
      unsigned count = codebook_bits[rrc_read(in, 3)];
      rrc_read(in, count);
    }
    if (rrc_read(in, 1)) return false; /* UE antenna selection setup. */
  }
  if ((fields & 1) && rrc_read(in, 1)) {
    sr->sr_present = true;
    sr->resource = rrc_read(in, 11);
    sr->index = rrc_read(in, 8);
    rrc_read(in, 3); /* dsr-TransMax. */
  }
  return true;
}

static int rrc_setup(const struct dl_ccch_sdu *ccch, struct esp_sdr_rrc_setup_sr *sr)
{
  struct rrc_bits in = {.bytes = ccch->bytes, .bits = ccch->size * 8};
  if (rrc_read(&in, 3) != 3) return in.truncated ? -EBADMSG : -ENOTSUP;
  sr->transaction = rrc_read(&in, 2);
  if (rrc_read(&in, 6)) return -ENOTSUP; /* Release 8 and no sequence extensions. */
  unsigned fields = rrc_read(&in, 6);
  bool supported = (fields & 0x20) && !(fields & 0x1a) && rrc_srb1(&in, sr) &&
                   (!(fields & 4) || rrc_mac_main(&in, sr)) &&
                   (!(fields & 1) || rrc_physical_setup(&in, sr));
  if (in.truncated) return -EBADMSG;
  if (!supported) return -ENOTSUP;
  unsigned padding = in.bits - in.pos;
  return padding <= 7 && rrc_read(&in, padding) == 0 ? 1 : -EBADMSG;
}

int esp_sdr_msg4_setup_request(const uint8_t *pdu, size_t size, const uint8_t *request,
                              struct esp_sdr_rrc_setup_sr *sr)
{
  if (!sr) return -EINVAL;
  struct dl_ccch_sdu ccch = {0};
  int ret = msg4_contention(pdu, size, request, &ccch);
  if (ret != 1) return ret;
  *sr = (struct esp_sdr_rrc_setup_sr){
    .ta_command = ccch.ta_command,
    .ta_present = ccch.ta_present,
  };
  return ccch.bytes ? rrc_setup(&ccch, sr) : -ENODATA;
}

int esp_sdr_rar_parse_with_backoff(const uint8_t *pdu, size_t len, struct esp_sdr_rar *rars,
                                  size_t capacity, unsigned *backoff_ms)
{
  static const uint16_t backoff[] = {
    0, 10, 20, 30, 40, 60, 80, 120, 160, 240, 320, 480, 960, 960, 960, 960,
  };
  if (pdu == NULL || len == 0) return -EINVAL;

  size_t headers = 0;
  size_t entries = 0;
  unsigned backoff_time = 0;
  uint8_t header;

  /* Subheaders come before the payloads; a backoff header has no payload. */
  do {
    if (headers == len) return -EBADMSG;
    header = pdu[headers++];
    if (header & 0x40U) {
      entries++;
    } else {
      if (headers != 1) return -EBADMSG;
      backoff_time = backoff[header & 0x0fU];
    }
  } while (header & 0x80U);

  if (entries > (len - headers) / 6U) return -EBADMSG;
  if (entries > capacity || (entries != 0 && rars == NULL)) return -ENOSPC;
  if (backoff_ms) *backoff_ms = backoff_time;

  const uint8_t *payload = pdu + headers;
  for (size_t i = 0; i < headers; i++) {
    header = pdu[i];
    if (header & 0x40U) {
      *rars++ = (struct esp_sdr_rar){
        .ul_grant = ((uint32_t)(payload[1] & 0x0fU) << 16) |
                    ((uint32_t)payload[2] << 8) | payload[3],
        .timing_advance = ((uint16_t)(payload[0] & 0x7fU) << 4) | (payload[1] >> 4),
        .temp_crnti = ((uint16_t)payload[4] << 8) | payload[5],
        .rapid = header & 0x3fU,
      };
      payload += 6;
    }
  }
  return (int)entries;
}

int esp_sdr_rar_parse(const uint8_t *pdu, size_t len, struct esp_sdr_rar *rars, size_t capacity)
{
  return esp_sdr_rar_parse_with_backoff(pdu, len, rars, capacity, NULL);
}
