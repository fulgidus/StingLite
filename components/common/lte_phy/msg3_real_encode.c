/*
 * SPDX-FileCopyrightText: Copyright (C) 2013-2026 Software Radio Systems Limited
 * SPDX-License-Identifier: AGPL-3.0-or-later
 *
 * On-device PUSCH encoder (Msg3 and later grants), ported from srsRAN: CRC24A, turbo, rate match, scramble,
 * modulate, DFT precode, DM-RS, IFFT+CP; then 15.36 -> 40 MS/s linear interpolation (pie_pack_uplink_words_flash).
 * Derived from srsRAN 4G: tcod_encode_adapted is srsRAN's srsran_tcod_encode (turbocoder.c), trimmed; the other
 * steps call this folder's srsRAN-derived files or were written for this project.
 */
#include <string.h>
#include <math.h>
#include <complex.h>
#include <errno.h>

#include "sdr_os.h"

#include <esp_sdr/dl_decode.h>
#include <esp_sdr/msg3_real.h>

#include "srsran/phy/fec/crc.h"
#include "srsran/phy/fec/cbsegm.h"
#include "srsran/phy/fec/turbo/turbocoder.h"
#include "srsran/phy/fec/turbo/tc_interl.h"
#include "srsran/phy/fec/turbo/rm_turbo.h"
#include "srsran/phy/phch/ra.h"
#include "srsran/phy/common/sequence.h"
#include "srsran/phy/common/zc_sequence.h"
#include "srsran/phy/modem/modem_table.h"
#include "srsran/phy/modem/mod.h"
#include "srsran/phy/utils/bit.h"

#include "lte_phy_internal.h"

#define SRSRAN_NRE 12
#define N_IFFT     768 /* this cell's N_ifft_ul (50 PRB, 15kHz*768=11.52 MHz) */

static uint8_t tcod_encode_adapted(uint8_t* input, uint8_t* output, uint32_t long_cb,
                                    const uint16_t* per)
{
  uint8_t reg1_0 = 0, reg1_1 = 0, reg1_2 = 0, reg2_0 = 0, reg2_1 = 0, reg2_2 = 0;
  uint32_t k = 0;
  for (uint32_t i = 0; i < long_cb; i++) {
    uint8_t bit = input[i];
    output[k++] = input[i];
    uint8_t in  = bit ^ (reg1_2 ^ reg1_1);
    uint8_t out = reg1_2 ^ (reg1_0 ^ in);
    reg1_2 = reg1_1; reg1_1 = reg1_0; reg1_0 = in;
    output[k++] = out;
    bit = input[per[i]];
    in  = bit ^ (reg2_2 ^ reg2_1);
    out = reg2_2 ^ (reg2_0 ^ in);
    reg2_2 = reg2_1; reg2_1 = reg2_0; reg2_0 = in;
    output[k++] = out;
  }
  for (int j = 0; j < 3; j++) {
    uint8_t bit = reg1_2 ^ reg1_1;
    output[k++] = bit;
    uint8_t in  = bit ^ (reg1_2 ^ reg1_1);
    uint8_t out = reg1_2 ^ (reg1_0 ^ in);
    reg1_2 = reg1_1; reg1_1 = reg1_0; reg1_0 = in;
    output[k++] = out;
  }
  for (int j = 0; j < 3; j++) {
    uint8_t bit = reg2_2 ^ reg2_1;
    output[k++] = bit;
    uint8_t in  = bit ^ (reg2_2 ^ reg2_1);
    uint8_t out = reg2_2 ^ (reg2_0 ^ in);
    reg2_2 = reg2_1; reg2_1 = reg2_0; reg2_0 = in;
    output[k++] = out;
  }
  return 0;
}

/* n_PN(n_s): eight Gold sequence bits per slot (36.211 5.5.2.1.1). */
static uint32_t pusch_n_prs(uint32_t n_id_cell, uint32_t delta_ss, uint32_t n_s)
{
  uint32_t seed = ((n_id_cell / 30U) << 5) + ((n_id_cell % 30U) + delta_ss) % 30U;
  srsran_sequence_state_t sequence;
  srsran_sequence_state_init(&sequence, seed);
  srsran_sequence_state_advance(&sequence, 8U * 7U * n_s);
  return (sequence.x1 ^ sequence.x2) & 0xffU;
}

/* Too big for a stack frame and must live from the encode to the renders: one heap block (lte_phy_mem_init). */
static msg3_stream_state_t *g_msg3_state;
static bool                g_msg3_ready;

/* n_DMRS^(2) for the DCI 0 cyclic shift field (36.211 Table 5.5.2.1.1-1). */
static const uint8_t pusch_n_dmrs2[8] = {0, 6, 3, 4, 2, 8, 10, 9};

struct pusch_dmrs_rec {
  uint8_t l_crbs, slot, n_dmrs;
  uint16_t pci;
};
static struct pusch_dmrs_rec pusch_dmrs;

/* Pilot cache: the last (group, width) base sequence, n_PN of the last (PCI, slot), and dst's key; keys stored
 * inverted so a zeroed cache holds none. */
struct pusch_dmrs_cache {
  uint32_t base_nkey, prs_nkey, last_nkey;
  uint8_t n_prs[2];
  cplxf base[96];
};
static struct pusch_dmrs_cache dmrs_live;

/* n_cs = (n_DMRS^(1) + n_DMRS^(2) + n_PN(n_s)) mod 12 per slot (36.211 5.5.2.1.1), n_DMRS^(1) = 0, delta_ss = 0;
 * n_dmrs is the DCI field. */
static srsran_crc_t *crc24a_live; /* the live encode's CRC table, built once */

int lte_phy_mem_init(void)
{
  if (pusch_arena_init() != 0) return -ENOMEM;
  if (crc24a_live == NULL) {
    srsran_crc_t *crc = sdr_malloc(sizeof(*crc));
    if (crc == NULL) return -ENOMEM;
    srsran_crc_init(crc, 0x1864CFB, 24);
    crc24a_live = crc;
  }
  if (g_msg3_state == NULL) {
    g_msg3_state = sdr_malloc(sizeof(*g_msg3_state));
    if (g_msg3_state == NULL) return -ENOMEM;
    memset(g_msg3_state, 0, sizeof(*g_msg3_state));
  }
  return 0;
}

static int pusch_fill_dmrs(struct pusch_dmrs_cache *c, cplxf (*dst)[96], struct pusch_dmrs_rec *rec,
                           uint32_t l_crbs, uint32_t slot, uint32_t pci, uint32_t n_dmrs)
{
  static const cplxf twiddle[12] = {
    1, 0.8660254f + 0.5f * I, 0.5f + 0.8660254f * I, I,
    -0.5f + 0.8660254f * I, -0.8660254f + 0.5f * I, -1,
    -0.8660254f - 0.5f * I, -0.5f - 0.8660254f * I, -I,
    0.5f - 0.8660254f * I, 0.8660254f - 0.5f * I,
  };
  if (n_dmrs >= ARRAY_SIZE(pusch_n_dmrs2) || l_crbs < 1U || l_crbs > 8U || pci > 503U) return -EINVAL;
  uint32_t first_slot = 2U * ((slot / 2U) % 10U);
  /* l_crbs <= 8 (bits 0-3), first_slot <= 18 (bits 8-12), the field in bits 13-15. */
  uint32_t key = (pci << 16) | (n_dmrs << 13) | (first_slot << 8) | l_crbs;

  rec->l_crbs = (uint8_t)l_crbs;
  rec->slot = (uint8_t)first_slot;
  rec->pci = (uint16_t)pci;
  rec->n_dmrs = (uint8_t)n_dmrs;
  if (key == ~c->last_nkey) return 0;
  /* No group or sequence hopping: both slots use the same base sequence with different cyclic shifts. */
  uint32_t group = pci % 30U;
  uint32_t base_key = (group << 8) | l_crbs;
  if (base_key != ~c->base_nkey) {
    if (srsran_zc_sequence_generate_lte(group, 0U, 0.0f, l_crbs, c->base)) return -EINVAL;
    c->base_nkey = ~base_key;
  }
  uint32_t prs_key = (pci << 8) | first_slot;
  if (prs_key != ~c->prs_nkey) {
    for (uint32_t i = 0; i < 2U; i++) c->n_prs[i] = (uint8_t)(pusch_n_prs(pci, 0U, first_slot + i) % 12U);
    c->prs_nkey = ~prs_key;
  }
  for (uint32_t i = 0; i < 2U; i++) {
    uint32_t n_cs = (pusch_n_dmrs2[n_dmrs] + c->n_prs[i]) % 12U;
    unsigned phase = 0;
    for (unsigned tone = 0; tone < l_crbs * SRSRAN_NRE; tone++) {
      dst[i][tone] = c->base[tone] * twiddle[phase];
      phase += n_cs;
      if (phase >= ARRAY_SIZE(twiddle)) phase -= ARRAY_SIZE(twiddle);
    }
  }
  c->last_nkey = ~key;
  return 0;
}

static int msg3_prepare_dmrs(uint32_t l_crbs, uint32_t slot, uint32_t pci, uint32_t n_dmrs)
{
  if (lte_phy_mem_init() != 0) return -ENOMEM;
  return pusch_fill_dmrs(&dmrs_live, g_msg3_state->dmrs, &pusch_dmrs, l_crbs, slot, pci, n_dmrs);
}

/* 36.213 Table 8.6.3-3 beta_offset^CQI in eighths, indexed by betaOffset-CQI-Index. */
static const uint8_t beta_cqi_eighths[16] = {
  0, 0, 9, 10, 11, 13, 14, 16, 18, 20, 23, 25, 28, 32, 40, 50,
};

static bool pusch_cqi_valid(const struct esp_sdr_pusch_allocation *grant)
{
  return grant->cqi_len == 0U ||
         (grant->cqi_len <= 11U && grant->beta_cqi_index >= 2U && grant->beta_cqi_index <= 15U &&
          grant->cqi_bits < (1U << grant->cqi_len));
}

/* 36.212 5.2.2.6 Q'_CQI (L = 0 for O <= 11, N_symb = 12); betas are multiples of 1/8, so integer math matches
 * srsRAN's float ceil. K: the single code block's size with CRC and filler. */
static uint32_t pusch_cqi_q_prime(uint32_t O, uint32_t beta_index, uint32_t M, uint32_t K,
                                  uint32_t q_prime_ri)
{
  uint64_t num = (uint64_t)O * M * 12U * beta_cqi_eighths[beta_index];
  uint64_t den = 8ULL * K;
  uint32_t q_prime = (uint32_t)((num + den - 1U) / den);
  return MIN(q_prime, 12U * M - q_prime_ri);
}

/* 36.212 5.2.2.6 Q'_ACK for O = 1, beta = 127/8 (36.213 table 8.6.3-1, index 9). */
static uint32_t pusch_ack_q_prime(uint32_t M, uint32_t K)
{
  uint32_t q_prime = (M * 12U * 127U + 8U * K - 1U) / (8U * K);
  return MIN(q_prime, 4U * M);
}

/* 36.212 5.2.2.8: HARQ-ACK group k at row M-1-k/4 of column 2, 9, 8, 3 (k mod 4), overwriting data; after
 * scrambling (36.211 5.3.1) y repeats the previous bit and each x is 1. */
static void pusch_ack_place(uint8_t *bits, uint32_t M, uint32_t Qm, uint32_t q_prime,
                            bool scrambled)
{
  static const uint8_t column[4] = {2, 9, 8, 3};
  for (uint32_t k = 0; k < q_prime; k++) {
    uint8_t *group = bits + (column[k % 4U] * M + M - 1U - k / 4U) * Qm;
    if (scrambled) {
      group[1] = group[0];
      memset(group + 2, 1, Qm - 2U);
    } else {
      group[0] = 1;
    }
  }
}

/* 36.212 5.2.2.6.4 (32,O) block code, circularly repeated to q_cqi bits; o_0 is cqi_bits' bit O-1. */
static void pusch_cqi_encode(uint8_t *out, uint32_t q_cqi, uint32_t O, uint32_t cqi_bits)
{
  static const uint16_t basis[32] = {
    0x403, 0x607, 0x749, 0x50d, 0x48f, 0x5d3, 0x755, 0x599, 0x69b, 0x65d, 0x6e5,
    0x567, 0x7a9, 0x6ab, 0x4b1, 0x6f3, 0x277, 0x139, 0x0fb, 0x061, 0x445, 0x60b,
    0x591, 0x717, 0x3df, 0x4e3, 0x32d, 0x3af, 0x175, 0x1fd, 0x7ff, 0x001,
  };
  uint32_t w = 0;
  for (uint32_t n = 0; n < O; n++) w |= ((cqi_bits >> (O - 1U - n)) & 1U) << n;
  uint8_t code[32];
  for (uint32_t i = 0; i < 32U; i++) {
    uint32_t d = w & basis[i]; /* 11-bit parity by folding */
    d ^= d >> 8;
    d ^= d >> 4;
    code[i] = (uint8_t)((0x6996U >> (d & 0xfU)) & 1U);
  }
  for (uint32_t i = 0; i < q_cqi; i++) out[i] = code[i % 32U];
}

/* Build the interleaved (unscrambled) PUSCH bits: coded CQI then data rate-matched to G = 12*M*Qm - Q_CQI
 * (36.212 5.2.2.7); ACK punctures. Returns Q'_ACK (0 without ACK) or -errno. */
static int ulsch_build_interleaved_crc(uint8_t *dst, int tbs, uint32_t M, uint32_t Qm, uint32_t rv,
                                       const uint8_t *mac_pdu, const uint8_t *request,
                                       const struct esp_sdr_pusch_allocation *uci, srsran_crc_t *crc24a)
{
  const uint32_t e_bits = 12U * M * Qm;
  srsran_cbsegm_t cbs;
  if (srsran_cbsegm(&cbs, (uint32_t)tbs) != 0 || cbs.C != 1U) return -EINVAL;

  const uint32_t long_cb = cbs.K1;
  uint32_t q_cqi = 0;
  if (uci && uci->cqi_len) {
    q_cqi = Qm * pusch_cqi_q_prime(uci->cqi_len, uci->beta_cqi_index, M, long_cb, 0);
    if (q_cqi >= e_bits) {
      return -EINVAL; /* No room left for the transport block. */
    }
  }
  const uint32_t coded_len = 3U * long_cb + 12U;
  size_t mark = pusch_arena_mark();
  /* The turbo block can be larger than the rate-matched grant. */
  uint8_t *bufA = pusch_arena_alloc(e_bits > long_cb ? e_bits : long_cb);
  uint8_t *bufB = pusch_arena_alloc(coded_len);
  int ret = -ENOMEM;
  if (!bufA || !bufB) goto out;
  if (!mac_pdu) {
    ret = esp_sdr_msg3_mac_pdu(bufA, (uint32_t)tbs / 8U, request);
    if (ret != 0) goto out;
    ret = -ENOMEM;
    mac_pdu = bufA;
  }
  srsran_bit_unpack_vector(mac_pdu, bufB, tbs);
  memset(bufA, 0, long_cb);
  memcpy(bufA, bufB, tbs);
  if (crc24a) {
    srsran_crc_attach(crc24a, bufA, tbs);
  } else {
    srsran_crc_t crc_tb;
    srsran_crc_init(&crc_tb, 0x1864CFB, 24);
    srsran_crc_attach(&crc_tb, bufA, tbs);
  }

  size_t mark_interl = pusch_arena_mark();
  srsran_tc_interl_t interl;
  if (srsran_tc_interl_init(&interl, long_cb) || srsran_tc_interl_LTE_gen(&interl, long_cb)) {
    ret = -EINVAL;
    goto out;
  }
  tcod_encode_adapted(bufA, bufB, long_cb, interl.forward);
  pusch_arena_rewind(mark_interl);

  const uint32_t wlen = 3U * ((long_cb + 4U + 31U) / 32U) * 32U;
  uint8_t *wbuf = pusch_arena_alloc(wlen);
  if (!wbuf) goto out;
  if (q_cqi) pusch_cqi_encode(bufA, q_cqi, uci->cqi_len, uci->cqi_bits);
  if (srsran_rm_turbo_tx(wbuf, wlen, bufB, coded_len, bufA + q_cqi, e_bits - q_cqi, 0) < 0 ||
      (rv != 0 &&
       srsran_rm_turbo_tx(wbuf, wlen, bufB, coded_len, bufA + q_cqi, e_bits - q_cqi, rv) < 0)) {
    ret = -EINVAL;
    goto out;
  }

  /* 36.212 5.2.2.8 channel interleaver: groups fill 12 columns row by row and are read column by column;
   * HARQ-ACK then punctures the last rows (no RI). */
  for (uint32_t j = 0; j < M; j++) {
    for (uint32_t i = 0; i < 12U; i++) memcpy(dst + (i * M + j) * Qm, bufA + (j * 12U + i) * Qm, Qm);
  }
  ret = 0;
  if (uci && uci->ack_len) {
    ret = (int)pusch_ack_q_prime(M, long_cb);
    pusch_ack_place(dst, M, Qm, (uint32_t)ret, false);
  }

out:
  pusch_arena_rewind(mark);
  return ret;
}

static int ulsch_build_interleaved(uint8_t *dst, int tbs, uint32_t M, uint32_t Qm, uint32_t rv,
                                   const uint8_t *mac_pdu, const uint8_t *request,
                                   const struct esp_sdr_pusch_allocation *uci)
{
  return ulsch_build_interleaved_crc(dst, tbs, M, Qm, rv, mac_pdu, request, uci, NULL);
}

/* Precompute the pending CCCH message for the two cell grant families. */
static uint8_t rach_bits[4][2][12 * 48 * 2];
static uint8_t rach_request[ESP_SDR_MSG3_CCCH_BYTES];
static bool rach_bits_ready, rach_fixture;

static bool rach_cache_matches(const uint8_t *request)
{
  return rach_bits_ready && (request ? !rach_fixture &&
         memcmp(rach_request, request, sizeof(rach_request)) == 0 : rach_fixture);
}

static int rach_bit_cache_index(uint32_t l_crbs, uint32_t mcs)
{
  if (l_crbs == 3 && mcs == 0) return 0;
  if (l_crbs == 4 && mcs == 5) return 1;
  return -1;
}

int msg3_real_prepare_rach_request(const uint8_t *request)
{
  extern void esp_sdr_seq_pregen(void);
  esp_sdr_seq_pregen();
  int worker = sdr_phy_worker_start();
  if (worker != 0) return worker;
  if (rach_cache_matches(request)) return 0;

  rach_bits_ready = false;
  pusch_arena_reset();
  g_msg3_ready = false;
  for (uint32_t rv = 0; rv < sizeof(rach_bits) / sizeof(rach_bits[0]); rv++) {
    int ret = ulsch_build_interleaved(rach_bits[rv][0], srsran_ra_tbs_from_idx(0, 3),
                                     36, 2, rv, NULL, request, NULL);
    if (ret == 0) {
      ret = ulsch_build_interleaved(rach_bits[rv][1], srsran_ra_tbs_from_idx(5, 4),
                                    48, 2, rv, NULL, request, NULL);
    }
    if (ret != 0) return ret;
  }
  if (request) memcpy(rach_request, request, sizeof(rach_request));
  rach_fixture = request == NULL;
  rach_bits_ready = true;
  return 0;
}

int msg3_real_prepare_dmrs(uint32_t l_crbs, uint32_t slot, uint32_t pci)
{
  if (l_crbs < 1U || l_crbs > 8U || slot >= 20U || pci > 503U) return -EINVAL;
  g_msg3_ready = false;
  return msg3_prepare_dmrs(l_crbs, slot, pci, 0U);
}

static int pusch_tbs(const struct esp_sdr_pusch_allocation *grant)
{
  uint32_t l_crbs = grant->rb_count, rb_start = grant->rb_start, n_rb_ul = grant->bandwidth_prbs;
  if (l_crbs < 1U || l_crbs > 8U || n_rb_ul > N_IFFT / SRSRAN_NRE ||
      l_crbs > n_rb_ul || rb_start > n_rb_ul - l_crbs || grant->rv > 3U ||
      grant->slot >= 20U || grant->pci > 503U || grant->n_dmrs >= ARRAY_SIZE(pusch_n_dmrs2) ||
      !pusch_cqi_valid(grant) || grant->ack_len > (grant->cqi_len == 0U)) {
    return -EINVAL;
  }
  int tbs_idx = srsran_ra_tbs_idx_from_mcs(grant->mcs, false, true);
  if (grant->tbs_bytes) {
    enum { max_tb_bytes = (6144 - 24) / 8 }; /* One turbo block with a 24-bit CRC. */
    return tbs_idx >= 0 && grant->tbs_bytes <= max_tb_bytes ? 8 * grant->tbs_bytes : -EINVAL;
  }
  int tbs = tbs_idx >= 0 ? srsran_ra_tbs_from_idx((uint32_t)tbs_idx, l_crbs) : -1;
  return tbs > 0 ? tbs : -EINVAL;
}

static int pusch_encode_to(const struct esp_sdr_pusch_allocation *grant,
                           const uint8_t *mac_pdu, size_t mac_size, const uint8_t *request)
{
  msg3_stream_state_t *st = g_msg3_state;
  uint32_t l_crbs = grant->rb_count, rb_start = grant->rb_start, n_rb_ul = grant->bandwidth_prbs;
  uint32_t mcs = grant->mcs, n_s = grant->slot, n_id_cell = grant->pci, rv = grant->rv;
  pusch_arena_reset();
  int tbs = pusch_tbs(grant);
  if (tbs < 0) return tbs;
  if (mac_pdu && mac_size != (size_t)tbs / 8U) return -EMSGSIZE;
  /* No uplink 64QAM in category 1: Qm' = min(4, Qm), the TBS still from the MCS (36.213 8.6.1). */
  srsran_mod_t mod = mcs > 10U && mcs <= 28U ? SRSRAN_MOD_16QAM : SRSRAN_MOD_QPSK;
  uint32_t Qm = mod == SRSRAN_MOD_QPSK ? 2U : 4U;
  uint32_t M = l_crbs * SRSRAN_NRE;
  uint32_t n_re = M * 12U;
  uint32_t e_bits = n_re * Qm;
  uint8_t *scrambled = pusch_arena_alloc(e_bits);
  if (!scrambled) return -ENOMEM;

  const uint8_t *interleaved = scrambled;
  int index = rach_bit_cache_index(l_crbs, mcs);
  if (!mac_pdu && !grant->tbs_bytes && !grant->cqi_len && !grant->ack_len && index >= 0 &&
      rach_cache_matches(request)) {
    interleaved = rach_bits[rv][index];
  }
  int q_ack = 0;
  if (interleaved == scrambled) {
    q_ack = ulsch_build_interleaved_crc(scrambled, tbs, M, Qm, rv, mac_pdu, request, grant, crc24a_live);
    if (q_ack < 0) return q_ack;
  }
  uint32_t seed = ((uint32_t)grant->rnti << 14) + ((n_s / 2U) << 9) + n_id_cell;
  srsran_sequence_apply_bit(interleaved, scrambled, e_bits, seed);
  pusch_ack_place(scrambled, M, Qm, (uint32_t)q_ack, true);

  cplxf *symbols = pusch_arena_alloc(sizeof(cplxf) * n_re);
  if (!symbols) return -ENOMEM;
  if (Qm == 2U) {
    const float scale = (float)M_SQRT1_2;
    for (uint32_t i = 0; i < n_re; i++) {
      float re = scrambled[2 * i] ? -scale : scale;
      float im = scrambled[2 * i + 1] ? -scale : scale;
      symbols[i] = re + im * I;
    }
  } else {
    srsran_modem_table_t table;
    srsran_modem_table_init(&table);
    if (srsran_modem_table_lte(&table, mod)) return -EINVAL;
    srsran_mod_modulate(&table, scrambled, (cf_t *)symbols, e_bits);
  }
  if (ul_precode_supported((int)M)) { /* the fixed Stockham precoder (ul_precode.c), 12..96 */
    for (int sym = 0; sym < 12; sym++) {
      (void)ul_precode((const float *)(symbols + (uint32_t)sym * M), (float *)(st->precoded + (uint32_t)sym * M),
                       (int)M);
    }
  } else {
    dft_ctx_t precoder_ctx;
    if (dft_ctx_init(&precoder_ctx, (int)M)) return -EINVAL;
    float inv_dft_scale = 1.0f / sqrtf((float)M);
    for (int sym = 0; sym < 12; sym++) {
      cplxf *row = st->precoded + (uint32_t)sym * M;
      dft_run(&precoder_ctx, symbols + (uint32_t)sym * M, row, 0);
      for (uint32_t i = 0; i < M; i++) {
        float re = crealf(row[i]) * inv_dft_scale;
        float im = cimagf(row[i]) * inv_dft_scale;
        row[i] = re + im * I;
      }
    }
  }

  int ret = pusch_fill_dmrs(&dmrs_live, st->dmrs, &pusch_dmrs, l_crbs, n_s, n_id_cell, grant->n_dmrs);
  if (ret != 0) return ret;

  uint32_t re_offset = (N_IFFT - n_rb_ul * SRSRAN_NRE) / 2U + rb_start * SRSRAN_NRE;
  st->M = M;
  st->re_offset = re_offset;
  pusch_arena_reset();
  return 0;
}

static int pusch_encode(const struct esp_sdr_pusch_allocation *grant,
                        const uint8_t *mac_pdu, size_t mac_size, const uint8_t *request)
{
  g_msg3_ready = false;
  if (lte_phy_mem_init() != 0) return -ENOMEM;
  int ret = pusch_encode_to(grant, mac_pdu, mac_size, request);
  if (ret == 0) g_msg3_ready = true;
  return ret;
}

int esp_sdr_pusch_block_size(const struct esp_sdr_pusch_allocation *grant)
{
  if (!grant) return -EINVAL;
  int tbs = pusch_tbs(grant);
  return tbs < 0 ? tbs : tbs / 8;
}

int esp_sdr_pusch_encode_staged(const struct esp_sdr_pusch_allocation *grant,
                               const uint8_t *mac_pdu, size_t mac_size)
{
  if (!grant || !mac_pdu) return -EINVAL;
  return pusch_encode(grant, mac_pdu, mac_size, NULL);
}

int msg3_real_encode_request(const struct esp_sdr_pusch_allocation *grant, const uint8_t *request)
{
  if (!grant || !request) return -EINVAL;
  return pusch_encode(grant, NULL, 0, request);
}

/* 40 MS/s DAC words per 15.36 MS/s sample: 125/48. */
#define RESAMP_UP   125
#define MSG3_FRAME_SAMPLES 40000U
#define MSG3_STAGED_RESAMP_DOWN 48U /* 40 MHz / 15.36 MHz = 125/48. */

enum {
  native_symbol_words = 1108, /* 1024 + 80 + endpoint, rounded to 16 bytes. */
  samples_per_slot = 7680,
  /* The first two banks end in the CPs of symbols 5 and 10; both seams skip the 14-sample hole of the cached seam. */
  first_bank_end = DIV_ROUND_UP((5U * 1096U + 8U) * RESAMP_UP, MSG3_STAGED_RESAMP_DOWN),
  second_bank_start = first_bank_end + 14U,
  second_bank_end = DIV_ROUND_UP((samples_per_slot + 3U * 1096U + 8U) * RESAMP_UP,
                                 MSG3_STAGED_RESAMP_DOWN),
  third_bank_start = second_bank_end + 14U,
  last_bank_samples = MSG3_FRAME_SAMPLES - third_bank_start,
  capture_backup_offset = (last_bank_samples + 3U) & ~3U,
};
static const size_t lte_ul_dac_counts[3] = {
  first_bank_end, second_bank_end - second_bank_start, last_bank_samples,
};
static const unsigned lte_ul_dac_starts[3] = {0, second_bank_start, third_bank_start};
struct staged_uplink {
  uint32_t *bank[3];
  int16_t *scratch[2];
  struct lte_ul_symbol symbols[14];
  float cfo_step;
};

/* The pack is PIE (59 us vs 269 per symbol in C), the transform too (33.5k vs 60k cycles per 20 MHz symbol, at most
 * 3 LSB of int16 off the C one). NULL: the C one. */
#include "pie_kernels.h"
static msg3_transform_kernel_fn render_transform = pie_ul_symbol_sc16;

/* Both CPUs write disjoint DAC samples; bounds per symbol so job order does not matter. */
static __attribute__((section(".iram1.lte_render")))
void render_uplink_symbol(const struct staged_uplink *job, int symbol, unsigned worker)
{
  const msg3_transform_kernel_fn transform = render_transform ? render_transform : lte_ul_symbol_sc16;
  unsigned in_slot = (unsigned)symbol % 7U;
  unsigned slot = (unsigned)symbol / 7U;
  unsigned native_start = slot * samples_per_slot + in_slot * 1096U + (in_slot ? 8U : 0U);
  int16_t *scratch = job->scratch[worker];
  unsigned length = transform(&job->symbols[symbol], symbol, job->cfo_step, native_start, scratch);
  const int16_t *td = scratch + 2 * (1024 + 80 - length);
  unsigned first = native_start * RESAMP_UP;
  unsigned begin = (first + MSG3_STAGED_RESAMP_DOWN - 1) / MSG3_STAGED_RESAMP_DOWN;
  unsigned end = ((native_start + length) * RESAMP_UP + MSG3_STAGED_RESAMP_DOWN - 1) /
                 MSG3_STAGED_RESAMP_DOWN;
  for (size_t bank = 0; bank < 3; bank++) {
    const unsigned bank_start = lte_ul_dac_starts[bank];
    const unsigned start = MAX(bank_start, begin);
    const unsigned stop = MIN(bank_start + lte_ul_dac_counts[bank], end);
    if (start < stop) {
      pie_pack_uplink_words_flash(td, start * MSG3_STAGED_RESAMP_DOWN - first, job->bank[bank] + start - bank_start,
           stop - start);
    }
  }
}

static void render_second_slot(void *arg)
{
  const struct staged_uplink *job = arg;
  for (int i = 7; i < 14; i++) render_uplink_symbol(job, i, 1);
}

static struct staged_uplink stage_job;
static size_t stage_bank_capacity[3];
static bool msg3_stage_running;
static bool msg3_frame_staged;
static bool msg3_frame_shifted;

/* CPU0 renders slot 0 upwards; CPU1 slot 1, then the remaining slot-0 symbols from the top down. */
#define STAGE_CALLING_CPU_SYMBOLS 7
enum {
  stage_all_symbols = (1 << STAGE_CALLING_CPU_SYMBOLS) - 1,
  /* Symbols 0-2 hold every RX capture prefix (<= 6400 words): CPU0 renders them before the capture. */
  stage_steal_floor = 3,
  stage_low_symbols = (1 << stage_steal_floor) - 1,
  /* Symbols 3-4 (rest of bank 0): CPU1 waits until the capture is over; 5 and 6 are in bank 1. */
  stage_bank0_steal = (1 << 3) | (1 << 4),
  /* Set while CPU1 must not start a bank-0 symbol; one CAS so closing and claiming cannot interleave. */
  stage_bank0_closed = 1 << 16,
  /* First DAC word of symbol 3. */
  stage_symbol3_word = DIV_ROUND_UP((3U * 1096U + 8U) * RESAMP_UP, MSG3_STAGED_RESAMP_DOWN),
};
_Static_assert(first_bank_end == 14292 && second_bank_end - second_bank_start == 14278 &&
               last_bank_samples == 11402 && stage_symbol3_word == 8584,
               "staged PUSCH bank layout changed");
/* Symbol 4 ends where bank 0 ends; symbol 2 ends where symbol 3 starts. */
_Static_assert(DIV_ROUND_UP((5U * 1096U + 8U) * RESAMP_UP, MSG3_STAGED_RESAMP_DOWN) ==
               first_bank_end, "symbol 4 must end bank 0");

static sdr_atomic_t stage_claimed;  /* claimed symbols and stage_bank0_closed */
static sdr_atomic_t stage_rendered; /* finished symbols */
static sdr_atomic_t stage_abort;
static sdr_atomic_t stage_slot2_left; /* slot-1 symbols CPU1 has not finished */
static bool stage_worker_running;

static int stage_claim(bool high)
{
  for (;;) {
    sdr_atomic_val_t claimed = sdr_atomic_get(&stage_claimed);
    unsigned free_symbols = ~(unsigned)claimed & stage_all_symbols;
    if (high) {
      free_symbols &= ~(unsigned)stage_low_symbols;
      if (claimed & stage_bank0_closed) free_symbols &= ~(unsigned)stage_bank0_steal;
    }
    if (free_symbols == 0) return -1;
    int symbol = high ? 31 - __builtin_clz(free_symbols) : __builtin_ctz(free_symbols);
    if (sdr_atomic_cas(&stage_claimed, claimed, claimed | (1 << symbol))) return symbol;
  }
}

static void stage_render_claimed(int symbol, unsigned worker)
{
  render_uplink_symbol(&stage_job, symbol, worker);
  sdr_atomic_or(&stage_rendered, 1 << symbol);
}

/* CPU1 renders up to budget slot-0 symbols from the top; returns instead of waiting on a closed bank 0
 * (a waiting job would block the downlink decoder). */
static unsigned stage_steal(unsigned budget)
{
  unsigned stolen = 0;
  while (stolen < budget && !sdr_atomic_get(&stage_abort)) {
    int symbol = stage_claim(true);
    if (symbol < 0) break;
    stage_render_claimed(symbol, 1);
    stolen++;
  }
  return stolen;
}

static void stage_worker_job(void *arg)
{
  SDR_UNUSED(arg);
  for (int i = 7; i < 14 && !sdr_atomic_get(&stage_abort); i++) {
    render_uplink_symbol(&stage_job, i, 1);
    sdr_atomic_dec(&stage_slot2_left);
  }
  (void)stage_steal(STAGE_CALLING_CPU_SYMBOLS);
}

static void stage_steal_job(void *arg)
{
  SDR_UNUSED(arg);
  (void)stage_steal(STAGE_CALLING_CPU_SYMBOLS);
}

static void stage_collect_worker(void)
{
  if (stage_worker_running && sdr_phy_worker_try_join()) stage_worker_running = false;
}

static void stage_wake_worker(void)
{
  stage_collect_worker();
  sdr_atomic_val_t claimed = sdr_atomic_get(&stage_claimed);
  unsigned free_symbols = ~(unsigned)claimed & stage_all_symbols & ~(unsigned)stage_low_symbols;
  if (claimed & stage_bank0_closed) free_symbols &= ~(unsigned)stage_bank0_steal;
  if (!stage_worker_running && free_symbols != 0) {
    sdr_phy_worker_submit(stage_steal_job, NULL);
    stage_worker_running = true;
  }
}

static void stage_join_worker(bool abort)
{
  if (abort) {
    sdr_atomic_set(&stage_abort, 1);
    sdr_atomic_or(&stage_claimed, stage_all_symbols);
  }
  if (stage_worker_running) {
    sdr_phy_worker_join();
    stage_worker_running = false;
  }
}

static int bind_uplink_banks(struct staged_uplink *job, float cfo_hz, size_t capacities[3])
{
  job->cfo_step = cfo_hz * (2.0f * (float)M_PI / 15.36e6f);
  for (size_t i = 0; i < 3; i++) {
    size_t capacity;
    size_t rounded = (lte_ul_dac_counts[i] + 3U) & ~3U;
    job->bank[i] = esp_sdr_tx_loop_buf(i, &capacity);
    if (!job->bank[i] || capacity < rounded + (i < 2 ? native_symbol_words : 0U)) return -ENOSPC;
    if (i < 2) job->scratch[i] = (int16_t *)(job->bank[i] + rounded);
    if (capacities) capacities[i] = capacity;
  }
  return 0;
}

int msg3_real_stage_begin(float cfo_hz)
{
  if (msg3_stage_running) return -EBUSY;
  msg3_frame_staged = false;
  msg3_frame_shifted = false;
  if (!g_msg3_ready) return -EAGAIN;
  g_msg3_ready = false;
  int ret = bind_uplink_banks(&stage_job, cfo_hz, stage_bank_capacity);
  if (ret != 0) return ret;
  for (int i = 0; i < 14; i++) stage_job.symbols[i] = msg3_symbol_allocation(g_msg3_state, i);
  sdr_atomic_set(&stage_claimed, stage_bank0_closed);
  sdr_atomic_set(&stage_rendered, 0);
  ret = sdr_phy_worker_start();
  if (ret != 0) return ret;
  sdr_atomic_set(&stage_abort, 0);
  sdr_atomic_set(&stage_slot2_left, 7);
  sdr_phy_worker_submit(stage_worker_job, NULL);
  stage_worker_running = true;
  msg3_stage_running = true;
  return 0;
}

static bool msg3_stage_render_next(void)
{
  stage_collect_worker();
  int symbol = stage_claim(false);
  if (symbol < 0) return false;
  stage_render_claimed(symbol, 0);
  return true;
}

void msg3_real_stage_until(uint32_t limit_cycle)
{
  if (!msg3_stage_running) return;
  /* Leave time for the current symbol (~625 us) before the timed RX call. */
  while ((int32_t)(limit_cycle - sdr_cycles32()) > (int32_t)sdr_us_to_cycles(1000) &&
         msg3_stage_render_next()) {
  }
  stage_collect_worker();
}

void msg3_real_stage_capture_done(size_t words)
{
  if (!msg3_stage_running || words > stage_symbol3_word) return;
  sdr_atomic_and(&stage_claimed, ~(sdr_atomic_val_t)stage_bank0_closed);
  stage_wake_worker();
}

static int stage_copy_rx_prefix(size_t words, bool restore)
{
  if (!msg3_stage_running && !msg3_frame_staged) return -EAGAIN;
  if (msg3_stage_running && !restore) {
    if ((sdr_atomic_get(&stage_rendered) & stage_low_symbols) != stage_low_symbols) return -EAGAIN;
    sdr_atomic_or(&stage_claimed, stage_bank0_closed);
    while (sdr_atomic_get(&stage_claimed) & ~sdr_atomic_get(&stage_rendered) & stage_bank0_steal) {
    }
  }
  size_t third = MIN(words, stage_bank_capacity[2] - capture_backup_offset);
  size_t spill = words - third;
  size_t second_offset = ROUND_UP(lte_ul_dac_counts[1], 4U);
  if (spill && (!msg3_frame_staged || spill > stage_bank_capacity[1] - second_offset)) return -ENOSPC;

  uint32_t *rx = stage_job.bank[0];
  uint32_t *backup = stage_job.bank[2] + capture_backup_offset;
  memcpy(restore ? rx : backup, restore ? backup : rx, third * sizeof(*rx));
  if (spill) {
    rx += third;
    backup = stage_job.bank[1] + second_offset;
    memcpy(restore ? rx : backup, restore ? backup : rx, spill * sizeof(*rx));
  }
  return 0;
}

int msg3_real_stage_save_rx(size_t words)
{
  return stage_copy_rx_prefix(words, false);
}

void msg3_real_stage_restore_rx(size_t words)
{
  (void)stage_copy_rx_prefix(words, true);
}

/* CPU1's account of a deadline shift: rotated words, published per 640-word chunk. */
struct shift_meter {
  uint32_t words;
};

static struct shift_meter shift_meter_cpu1;
static bool stage_shift_running;
/* CPU1 keeps rotating banks 1 and 2 as the burst starts; the fire path joins after the burst. */
static bool stage_shift_overlap;
static sdr_atomic_t shift_words_done; /* words CPU1 has rotated */
static sdr_atomic_t shift_banks_done; /* banks CPU1 has finished, in play order */
static sdr_atomic_t shift_abort;
/* CPU1 cycle counts; the cores' counters are not synchronized, CPU0 uses differences only. */
static volatile uint32_t shift_cpu1_start, shift_cpu1_last, shift_cpu1_bank_end[3];

/* Wait for a rotation left on CPU1. */
static void stage_shift_join(void)
{
  if (stage_shift_running) {
    sdr_phy_worker_join();
    stage_shift_running = false;
  }
  stage_shift_overlap = false;
}

static bool stage_shift_busy(void)
{
  if (stage_shift_running) return true;
  return msg3_frame_shifted;
}

void msg3_real_stage_cancel(void)
{
  if (stage_shift_overlap) sdr_atomic_set(&shift_abort, 1);
  stage_shift_join();
  msg3_frame_staged = false;
  if (!msg3_stage_running) return;
  stage_join_worker(true);
  msg3_stage_running = false;
}

/* Symbol renders msg3_real_stage_finish() still needs (both CPUs share the unrendered slot-0 symbols). */
int msg3_real_stage_finish_steps(void)
{
  if (!msg3_stage_running) return 0;
  int unrendered = __builtin_popcount(~(unsigned)sdr_atomic_get(&stage_rendered) & stage_all_symbols);
  int slot2 = (int)sdr_atomic_get(&stage_slot2_left);
  return MAX(slot2, (unrendered + slot2 + 1) / 2);
}

int msg3_real_stage_finish(void)
{
  if (!msg3_stage_running) return -EAGAIN;
  sdr_atomic_and(&stage_claimed, ~(sdr_atomic_val_t)stage_bank0_closed);
  if (__builtin_popcount(~(unsigned)sdr_atomic_get(&stage_claimed) & stage_all_symbols) >= 2) stage_wake_worker();
  while (msg3_stage_render_next()) {
  }
  stage_join_worker(false);
  msg3_stage_running = false;
  stage_shift_join();
  msg3_frame_staged = true;
  return 0;
}

/* Pilot symbols: 3 wholly in bank 0, 10 wholly in bank 2; re-rendering them equals a full render. */
enum { stage_dmrs_symbol0 = 3, stage_dmrs_symbol1 = 10 };

static void render_dmrs_second_slot(void *arg)
{
  render_uplink_symbol(arg, stage_dmrs_symbol1, 1);
}

int msg3_real_stage_set_dmrs(unsigned n_dmrs)
{
  if (n_dmrs >= ARRAY_SIZE(pusch_n_dmrs2)) {
    msg3_frame_staged = false;
    return -EINVAL;
  }
  if (!msg3_frame_staged || msg3_stage_running) return -EAGAIN;
  if (stage_shift_busy()) {
    msg3_frame_staged = false;
    return -EBUSY;
  }
  if (n_dmrs == pusch_dmrs.n_dmrs) return 0;
  msg3_frame_staged = false;
  int ret = msg3_prepare_dmrs(pusch_dmrs.l_crbs, pusch_dmrs.slot, pusch_dmrs.pci, n_dmrs);
  if (ret != 0) return ret;
  bool second = false;
  ret = sdr_phy_worker_start();
  if (ret != 0) return ret;
  sdr_phy_worker_submit(render_dmrs_second_slot, &stage_job);
  second = true;
  render_uplink_symbol(&stage_job, stage_dmrs_symbol0, 0);
  if (second) sdr_phy_worker_join();
  if (!second) render_uplink_symbol(&stage_job, stage_dmrs_symbol1, 0);
  msg3_frame_staged = true;
  return 0;
}

/* 180 kHz per RB: 18/4000 cycles per 40 MHz sample, 375/4000 per eight 15.36 MHz samples (keeps the CP phase). */
enum { rb_phase_period = 4000, rb_phase_dac_step = 18, rb_phase_native_eight = 375 };

struct rb_rotation {
  int step;
  uint32_t vector_step;
};

extern void lte_ul_rotate_iq_words(uint32_t *words, unsigned groups, uint32_t *vectors,
                                   uint32_t step);

/* ee.cmul.s16 wraps: a unit-or-less step and a 32000 seed keep every product below 32767 for all shifts. */
static const float rb_seed_scale = 32000.0f;
static const float rb_step_scale = 32767.0f;

/* Round to nearest even like lrintf() for |value| < 2^22. */
static inline int rb_round(float value)
{
  return (int)((value + 12582912.0f) - 12582912.0f);
}

/* Reciprocals instead of soft divisions and lrintf(); same Q15 values (host-checked). */
static uint32_t rb_phasor(int phase, float scale)
{
  int wrapped = phase % rb_phase_period;
  if (wrapped < 0) wrapped += rb_phase_period;
  int quadrant = (wrapped + 500) / 1000;
  float x = (float)(wrapped - quadrant * 1000) * (2.0f * (float)M_PI / rb_phase_period);
  float x2 = x * x;
  /* |angle| <= pi/4: the omitted terms are below one Q15 unit. */
  float cosine = 1.0f - x2 * (0.5f - x2 * (1.0f / 24.0f - x2 * (1.0f / 720.0f)));
  float sine = x * (1.0f - x2 * (1.0f / 6.0f - x2 * (1.0f / 120.0f - x2 * (1.0f / 5040.0f))));
  if ((quadrant & 1) != 0) {
    float next_sine = cosine;
    cosine = -sine;
    sine = next_sine;
  }
  if ((quadrant & 2) != 0) scale = -scale;
  return (uint16_t)rb_round(cosine * scale) | ((uint32_t)(uint16_t)rb_round(sine * scale) << 16);
}

static void rotate_iq_word(uint32_t *word, int phase)
{
  uint32_t sample = *word;
  int re = (int)((sample & 0x3ffU) ^ 0x200U) - 512;
  int im = (int)(((sample >> 10) & 0x3ffU) ^ 0x200U) - 512;
  uint32_t phasor = rb_phasor(phase, rb_seed_scale);
  int cosine = (int16_t)phasor;
  int sine = (int16_t)(phasor >> 16);
  *word = esp_sdr_tx_word((re * cosine - im * sine + 16384) >> 15,
                         (re * sine + im * cosine + 16384) >> 15);
}

/* C model of the PIE rotator (the last group of an even count): ee.cmul.s16 keeps bits 15..30 (wrapping),
 * ee.vadds.s16 saturates. */
static inline int16_t rotate_cmul_part(uint32_t sum)
{
  return (int16_t)(uint16_t)(sum >> 15);
}

static void rotate_iq_words_c(uint32_t *words, unsigned groups, uint32_t *vectors, uint32_t step)
{
  const int sr = (int16_t)step, si = (int16_t)(step >> 16);
  for (unsigned lane = 0; lane < 4; lane++) {
    int pr = (int16_t)vectors[lane], pi = (int16_t)(vectors[lane] >> 16);
    for (unsigned g = 0; g < groups; g++) {
      uint32_t w = words[4 * g + lane];
      int re = (int16_t)((w & 0x3ffU) << 6), im = (int16_t)((w >> 4) & 0xffc0U);
      int out_re = rotate_cmul_part((uint32_t)re * (uint32_t)pr - (uint32_t)im * (uint32_t)pi) + 32;
      int out_im = rotate_cmul_part((uint32_t)re * (uint32_t)pi + (uint32_t)im * (uint32_t)pr) + 32;
      out_re = MIN(out_re, 32767);
      out_im = MIN(out_im, 32767);
      words[4 * g + lane] = ((uint32_t)(out_re >> 6) & 0x3ffU) |
                            (((uint32_t)(out_im >> 6) & 0x3ffU) << 10);
      int next_pr = rotate_cmul_part((uint32_t)pr * (uint32_t)sr - (uint32_t)pi * (uint32_t)si);
      pi = rotate_cmul_part((uint32_t)pr * (uint32_t)si + (uint32_t)pi * (uint32_t)sr);
      pr = next_pr;
    }
    vectors[lane] = (uint16_t)pr | ((uint32_t)(uint16_t)pi << 16);
  }
}

static void shift_meter_chunk(struct shift_meter *meter, unsigned words)
{
  shift_cpu1_last = sdr_cycles32();
  meter->words += words;
  sdr_atomic_set(&shift_words_done, (sdr_atomic_val_t)meter->words);
}

static __attribute__((noinline)) void rotate_iq_range(const struct rb_rotation *rotation, uint32_t *words,
                            unsigned count, int phase, struct shift_meter *meter)
{
  /* Reset the fixed-point oscillator regularly to bound accumulation error. */
  enum { max_groups = 160 };
  _Alignas(16) uint32_t vectors[16] = {
    0, 0, 0, 0,
    0x00200020, 0x00200020, 0x00200020, 0x00200020,
    0x3ff, 0x3ff, 0x3ff, 0x3ff,
    0xffc00, 0xffc00, 0xffc00, 0xffc00,
  };
  uint32_t *end = words + count;
  while (words < end && ((uintptr_t)words & 15U)) {
    rotate_iq_word(words++, phase);
    phase += rotation->step;
  }
  while (end - words >= 4) {
    unsigned groups = MIN((unsigned)(end - words) / 4U, max_groups);
    for (int i = 0; i < 4; ++i) vectors[i] = rb_phasor(phase + i * rotation->step, rb_seed_scale);
    unsigned pie_groups = (groups - 1U) | 1U;
    lte_ul_rotate_iq_words(words, pie_groups, vectors, rotation->vector_step);
    if (pie_groups != groups) rotate_iq_words_c(words + 4U * pie_groups, 1, vectors, rotation->vector_step);
    if (meter) shift_meter_chunk(meter, 4U * groups);
    words += 4 * groups;
    phase += (int)(4 * groups) * rotation->step;
  }
  while (words < end) {
    rotate_iq_word(words++, phase);
    phase += rotation->step;
  }
}

/* Rotate the part of one symbol in one bank; every shift path issues exactly these pieces. */
static unsigned rotate_stage_piece(const struct rb_rotation *rotation,
                                   unsigned index, unsigned bank, struct shift_meter *meter)
{
  unsigned slot = index / 7U, symbol = index % 7U;
  unsigned cp = symbol == 0 ? 80U : 72U;
  unsigned native_start = slot * samples_per_slot + symbol * 1096U + (symbol ? 8U : 0U);
  unsigned first = DIV_ROUND_UP(native_start * RESAMP_UP, MSG3_STAGED_RESAMP_DOWN);
  unsigned end = DIV_ROUND_UP((native_start + cp + 1024U) * RESAMP_UP, MSG3_STAGED_RESAMP_DOWN);
  int useful_phase = (int)((native_start + cp) / 8U) * rb_phase_native_eight;
  int delta_rb = rotation->step / rb_phase_dac_step;
  unsigned bank_start = lte_ul_dac_starts[bank];
  unsigned start = MAX(bank_start, first);
  unsigned stop = MIN(bank_start + lte_ul_dac_counts[bank], end);
  if (start >= stop) return 0;
  int phase = (int)start * rotation->step - useful_phase * delta_rb;
  rotate_iq_range(rotation, stage_job.bank[bank] + start - bank_start, stop - start, phase, meter);
  return stop - start;
}

static void rotate_stage_symbols(const struct rb_rotation *rotation, unsigned slot,
                                 unsigned first_symbol, unsigned end_symbol,
                                 struct shift_meter *meter)
{
  for (unsigned symbol = first_symbol; symbol < end_symbol; ++symbol) {
    for (unsigned bank = 0; bank < 3; ++bank) (void)rotate_stage_piece(rotation, slot * 7U + symbol, bank, meter);
  }
}

static void rotate_stage_slot(const struct rb_rotation *rotation, unsigned slot)
{
  rotate_stage_symbols(rotation, slot, 0, 7, NULL);
}

static void rotate_stage_second_slot(void *arg)
{
  rotate_stage_slot(arg, 1);
}

/* ~133 us per symbol and core, ~440 us retune: 5 symbols on CPU0 balance (5 * 133 + 440 vs 9 * 133 us). */
enum { shift_async_cpu0_symbols = 5 };
static struct rb_rotation stage_rotation;

static void rotate_stage_tail(void *arg)
{
  rotate_stage_slot(arg, 1);
  rotate_stage_symbols(arg, 0, shift_async_cpu0_symbols, 7, NULL);
}

int msg3_real_stage_shift_rb(int delta_rb)
{
  if (!msg3_frame_staged) return -EAGAIN;
  if (delta_rb < -49 || delta_rb > 49) return -EINVAL;
  if (delta_rb == 0) return 0;
  msg3_frame_shifted = true;
  struct rb_rotation rotation = {
    .step = delta_rb * rb_phase_dac_step,
    .vector_step = rb_phasor(4 * delta_rb * rb_phase_dac_step, rb_step_scale),
  };
  sdr_phy_worker_submit(rotate_stage_second_slot, &rotation);
  rotate_stage_slot(&rotation, 0);
  sdr_phy_worker_join();
  return 0;
}

/* 20 MHz cell: move the two slots in the DAC banks by their own RB counts (a centred PUCCH to both band edges).
 * For a PUCCH frame only; slot 1 runs on CPU1 when idle. */
int msg3_real_bank_shift_slots(int delta_rb0, int delta_rb1)
{
  static struct rb_rotation rotation[2];
  const int delta[2] = {delta_rb0, delta_rb1};
  if (msg3_stage_running || stage_shift_running) return -EBUSY;
  for (unsigned i = 0; i < 3; i++) {
    size_t capacity;
    stage_job.bank[i] = esp_sdr_tx_loop_buf(i, &capacity);
    if (!stage_job.bank[i]) return -ENOSPC;
  }
  for (unsigned slot = 0; slot < 2; slot++) {
    if (delta[slot] < -49 || delta[slot] > 49) return -EINVAL;
    rotation[slot] = (struct rb_rotation){
      .step = delta[slot] * rb_phase_dac_step,
      .vector_step = rb_phasor(4 * delta[slot] * rb_phase_dac_step, rb_step_scale),
    };
  }
  bool second = delta_rb1 != 0 && sdr_phy_worker_start() == 0 &&
                sdr_phy_worker_submit_if_idle(rotate_stage_second_slot, &rotation[1]);
  if (delta_rb0 != 0) rotate_stage_slot(&rotation[0], 0);
  if (second) sdr_phy_worker_join();
  else if (delta_rb1 != 0) rotate_stage_slot(&rotation[1], 1);
  return 0;
}

int msg3_real_stage_shift_rb_async(int delta_rb)
{
  if (!msg3_frame_staged) return -EAGAIN;
  if (delta_rb < -49 || delta_rb > 49) return -EINVAL;
  if (delta_rb == 0) return 0;
  msg3_frame_shifted = true;
  stage_rotation = (struct rb_rotation){
    .step = delta_rb * rb_phase_dac_step,
    .vector_step = rb_phasor(4 * delta_rb * rb_phase_dac_step, rb_step_scale),
  };
  sdr_phy_worker_submit(rotate_stage_tail, &stage_rotation);
  stage_shift_running = true;
  rotate_stage_symbols(&stage_rotation, 0, 0, shift_async_cpu0_symbols, NULL);
  return 0;
}

/* Deadline-ordered shift: the DAC plays bank 0 (~357 us), 1 (~357 us), 2 (~285 us). CPU0 rotates the first
 * symbols and retunes; CPU1 rotates the rest, each bank before the DAC reaches it (bit-identical to
 * msg3_real_stage_shift_rb()). The gate projects each bank at its own rate (live for the current bank, else the
 * last shift's) plus a sixteenth and 40 + 20 us. */
enum {
  shift_cpu0_symbols = 1,
  /* Nominal rates (1/16 cycles per word): bank 0 with CPU0 busy (9.9), banks 1-2 (6.9). */
  shift_bank0_nominal_x16 = 168,
  shift_solo_nominal_x16 = 120,
  /* Only trust CPU1's live rate in a bank after a symbol or so. */
  shift_rate_min_words = 2048,
  shift_margin_us = 60,
};
static uint16_t shift_learned_x16[3];

static unsigned stage_symbol_word(unsigned symbol)
{
  return symbol ? DIV_ROUND_UP((symbol * 1096U + 8U) * RESAMP_UP, MSG3_STAGED_RESAMP_DOWN) : 0U;
}

static void shift_cpu1_words(uint32_t words[3])
{
  words[0] = first_bank_end - stage_symbol_word(shift_cpu0_symbols);
  words[1] = second_bank_end - second_bank_start;
  words[2] = last_bank_samples;
}

/* The rotator's inner loop is in IRAM; this C runs once per 640 words and stays in flash (IRAM costs DRAM). */
static void rotate_stage_deadline_job(void *arg)
{
  const struct rb_rotation *rotation = arg;
  struct shift_meter *meter = &shift_meter_cpu1;
  uint32_t done = 0;
  shift_cpu1_start = sdr_cycles32();
  for (unsigned bank = 0; bank < 3; bank++) {
    for (unsigned index = bank == 0 ? shift_cpu0_symbols : 0; index < 14; index++) {
      if (sdr_atomic_get(&shift_abort)) return;
      unsigned words = rotate_stage_piece(rotation, index, bank, meter);
      if (words == 0) continue;
      done += words;
      meter->words = done;
      shift_cpu1_last = sdr_cycles32();
      sdr_atomic_set(&shift_words_done, (sdr_atomic_val_t)done);
    }
    shift_cpu1_bank_end[bank] = sdr_cycles32();
    sdr_atomic_set(&shift_banks_done, (sdr_atomic_val_t)(bank + 1));
  }
}

/* Earliest burst start (cycles from now) so CPU1 finishes every bank before the DAC plays it. */
static int32_t shift_lead_needed(void)
{
  uint32_t cpu1_words[3];
  shift_cpu1_words(cpu1_words);
  /* Read the bank count first: CPU1 publishes words before it closes a bank. */
  unsigned banks = (unsigned)sdr_atomic_get(&shift_banks_done);
  uint32_t done = (uint32_t)sdr_atomic_get(&shift_words_done);
  uint32_t last = shift_cpu1_last;
  if (banks >= 3) return INT32_MIN;
  uint32_t before = 0;
  for (unsigned bank = 0; bank < banks; bank++) before += cpu1_words[bank];
  uint32_t bank_start = banks ? shift_cpu1_bank_end[banks - 1] : shift_cpu1_start;
  uint32_t in_bank = MIN(done > before ? done - before : 0U, cpu1_words[banks]);
  uint32_t played = 0, rest = 0;
  int32_t lead = INT32_MIN;
  for (unsigned bank = 0; bank < 3; bank++) {
    if (bank >= banks) {
      uint32_t rate = shift_learned_x16[bank];
      if (rate == 0) rate = bank ? shift_solo_nominal_x16 : shift_bank0_nominal_x16;
      uint32_t left = cpu1_words[bank];
      if (bank == banks) {
        left -= in_bank;
        if (in_bank >= shift_rate_min_words) rate = MAX(rate, (last - bank_start) * 16U / in_bank);
      }
      rest += left * rate / 16U;
      int32_t finish = (int32_t)(rest + rest / 16U + sdr_us_to_cycles(shift_margin_us));
      lead = MAX(lead, finish - (int32_t)sdr_us_to_cycles(played / 40U));
    }
    played += lte_ul_dac_counts[bank];
  }
  return lead;
}

/* After a fired deadline shift: learn CPU1's rate per bank (fired shifts only: they include CPU0's retune). */
static void shift_learn(void)
{
  if (sdr_atomic_get(&shift_banks_done) != 3) return;
  uint32_t cpu1_words[3], previous = shift_cpu1_start;
  shift_cpu1_words(cpu1_words);
  for (unsigned bank = 0; bank < 3; bank++) {
    uint32_t cycles = shift_cpu1_bank_end[bank] - previous;
    shift_learned_x16[bank] = (uint16_t)MIN(cycles * 16U / MAX(cpu1_words[bank], 1U), UINT16_MAX);
    previous = shift_cpu1_bank_end[bank];
  }
}

static bool shift_deadlines_met(uint32_t target, uint32_t now)
{
  return (int32_t)(target - now) >= shift_lead_needed();
}

int msg3_real_stage_shift_rb_deadline(int delta_rb, uint32_t target_cycle)
{
  if (!msg3_frame_staged) return -EAGAIN;
  if (delta_rb < -49 || delta_rb > 49) return -EINVAL;
  if (delta_rb == 0) return 0;
  msg3_frame_shifted = true;
  stage_rotation = (struct rb_rotation){
    .step = delta_rb * rb_phase_dac_step,
    .vector_step = rb_phasor(4 * delta_rb * rb_phase_dac_step, rb_step_scale),
  };
  sdr_atomic_set(&shift_words_done, 0);
  sdr_atomic_set(&shift_banks_done, 0);
  sdr_atomic_set(&shift_abort, 0);
  shift_meter_cpu1 = (struct shift_meter){0};
  sdr_phy_worker_submit(rotate_stage_deadline_job, &stage_rotation);
  stage_shift_running = true;
  stage_shift_overlap = true;
  rotate_stage_symbols(&stage_rotation, 0, 0, shift_cpu0_symbols, NULL);
  uint32_t now = sdr_cycles32();
  if ((int32_t)(target_cycle - now) < shift_lead_needed()) {
    msg3_frame_staged = false;
    sdr_atomic_set(&shift_abort, 1);
    return -ETIME;
  }
  return 0;
}

/* Before the fire: bank 0 complete, and CPU1 on time for banks 1 and 2 after the retune. */
static int stage_shift_ready(uint32_t target)
{
  while (sdr_atomic_get(&shift_banks_done) < 1) {
    if ((int32_t)(target - sdr_cycles32()) < (int32_t)sdr_us_to_cycles(shift_margin_us)) return -ETIME;
  }
  return shift_deadlines_met(target, sdr_cycles32()) ? 0 : -ETIME;
}

void msg3_real_stage_shift_join(void)
{
  stage_shift_join();
}

int msg3_real_fire_staged_at(uint32_t target_cycle, uint32_t frequency_mhz)
{
  if (!msg3_frame_staged) {
    stage_shift_join();
    return -EAGAIN;
  }
  msg3_frame_staged = false;
  if ((int32_t)(target_cycle - sdr_cycles32()) <= 0) {
    stage_shift_join();
    return -ETIME;
  }
  int ret = esp_sdr_tx_loop_begin_on(ESP_SDR_RATE_40MSPS, frequency_mhz);
  bool overlap = stage_shift_overlap;
  if (!overlap) stage_shift_join();
  if (ret == 0) {
    /* CPU1 keeps rotating banks 1 and 2 while bank 0 plays. */
    if (overlap) ret = stage_shift_ready(target_cycle);
    if (ret == 0) {
      esp_sdr_tx_cpu_own();
      ret = esp_sdr_tx_fire_frame(lte_ul_dac_counts, target_cycle);
    }
    esp_sdr_tx_loop_end();
  }
  if (overlap) {
    if (ret != 0) sdr_atomic_set(&shift_abort, 1);
    stage_shift_join();
    if (ret == 0) shift_learn();
  }
  return ret;
}

static float stage_fixed_gain;

static int fixed_gain_transform(const struct lte_ul_symbol *allocation, int symbol, float cfo_step,
                                unsigned native_start, int16_t *samples)
{
  return lte_ul_symbol_sc16_gain(allocation, stage_fixed_gain, symbol, cfo_step, native_start,
                                 samples);
}

/* gain 0: each symbol at its own peak; else one gain for the frame. */
static int stage_pucch1a_frame(const struct lte_pucch1a_frame *frame, unsigned bandwidth_prbs,
                               float gain, float cfo_hz, size_t counts[3])
{
  struct staged_uplink job = {0};
  int ret = bind_uplink_banks(&job, cfo_hz, NULL);
  if (ret != 0) return ret;
  const msg3_transform_kernel_fn transform = render_transform;
  if (gain != 0.0f) {
    stage_fixed_gain = gain;
    render_transform = fixed_gain_transform;
  }
  for (unsigned i = 0; i < 14; i++) {
    job.symbols[i] = (struct lte_ul_symbol){
      .bins = frame->symbols[i],
      .count = 12,
      .first_subcarrier = (int)frame->prb[i / 7] * 12 - (int)bandwidth_prbs * 6,
    };
  }
  msg3_frame_staged = false;
  int symbols_here = 14;
  if (sdr_phy_worker_start() == 0 && sdr_phy_worker_submit_if_idle(render_second_slot, &job)) symbols_here = 7;
  for (int i = 0; i < symbols_here; i++) render_uplink_symbol(&job, i, 0);
  if (symbols_here == 7) sdr_phy_worker_join();
  render_transform = transform;
  memcpy(counts, lte_ul_dac_counts, sizeof(lte_ul_dac_counts));
  return 0;
}

int esp_sdr_pucch1a_stage(const struct esp_sdr_pucch1a_config *cfg, bool ack,
                          float cfo_hz, size_t counts[3])
{
  if (msg3_stage_running) return -EBUSY;
  if (!cfg || !counts || cfg->bandwidth_prbs > 85 || !isfinite(cfo_hz)) return -EINVAL;
  struct lte_pucch1a_frame frame;
  int ret = lte_pucch1a_build(cfg, ack, &frame);
  if (ret != 0) return ret;
  return stage_pucch1a_frame(&frame, cfg->bandwidth_prbs, 0.0f, cfo_hz, counts);
}

/* One gain puts the sum's largest sample at the single-resource peak (400 DAC steps). */
int esp_sdr_pucch1a_stage_sum(const struct esp_sdr_pucch1a_config *cfg, const uint16_t *resources,
                              unsigned count, bool ack, float cfo_hz, size_t counts[3])
{
  if (msg3_stage_running) return -EBUSY;
  if (!cfg || !counts || cfg->bandwidth_prbs > 85 || !isfinite(cfo_hz)) return -EINVAL;
  struct lte_pucch1a_frame frame;
  int ret = lte_pucch1a_build_sum(cfg, resources, count, ack, &frame);
  if (ret != 0) return ret;
  const bool single = (frame.kept & (frame.kept - 1U)) == 0;
  if (!single && !(frame.peak > 0.0f && frame.unit_peak > 0.0f)) return -EINVAL;
  return stage_pucch1a_frame(&frame, cfg->bandwidth_prbs, single ? 0.0f : 400.0f * 64.0f / frame.peak,
                             cfo_hz, counts);
}
