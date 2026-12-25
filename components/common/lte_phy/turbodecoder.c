// SPDX-FileCopyrightText: Copyright (C) 2013-2026 Software Radio Systems Limited
// SPDX-License-Identifier: AGPL-3.0-or-later

#include <stdint.h>
#include <stdlib.h>
#include <strings.h>

#include "srsran/phy/fec/turbo/turbodecoder.h"
#include "srsran/phy/utils/vector.h"
#include <string.h>
/* The decoder's allocations go to the pusch_arena; free is a no-op (bulk reset per decode). */
void *pusch_arena_alloc(unsigned int size);
#define malloc(n) pusch_arena_alloc((unsigned int)(n))
#define calloc(n, sz) memset(pusch_arena_alloc((unsigned int)((n) * (sz))), 0, (unsigned int)((n) * (sz)))
#define free(p) ((void)(p))
#include "srsran/phy/utils/debug.h"
#include "srsran/phy/fec/turbo/turbocoder.h"

#define debug_enabled 0

/* Generic implementation */
#include "srsran/phy/fec/turbo/turbodecoder_gen.h"
srsran_tdec_16bit_impl_t gen_impl = {tdec_gen_init,
                                     tdec_gen_free,
                                     tdec_gen_dec,
                                     tdec_gen_extract_input,
                                     tdec_gen_decision_byte};

#define AUTO_16_SSE 0
#define AUTO_16_SSEWIN 1
#define AUTO_16_AVXWIN 2

#define LLR_IS_8BIT
#include "srsran/phy/fec/turbo/turbodecoder_iter.h"
#undef LLR_IS_8BIT

#define LLR_IS_16BIT
#include "srsran/phy/fec/turbo/turbodecoder_iter.h"
#undef LLR_IS_16BIT

int srsran_tdec_init(srsran_tdec_t* h, uint32_t max_long_cb)
{
  /* Only the generic decoder is built. */
  return srsran_tdec_init_manual(h, max_long_cb, SRSRAN_TDEC_GENERIC);
}

uint32_t interleaver_idx(uint32_t nof_subblocks)
{
  switch (nof_subblocks) {
    case 32:
      return 3;
    case 16:
      return 2;
    case 8:
      return 1;
    case 1:
      return 0;
    default:
      return 0;
  }
}

int srsran_tdec_init_manual(srsran_tdec_t* h, uint32_t max_long_cb, srsran_tdec_impl_type_t dec_type)
{
  int ret = -1;
  bzero(h, sizeof(srsran_tdec_t));
  uint32_t len = max_long_cb + SRSRAN_TCOD_TOTALTAIL;

  h->dec_type = dec_type;

  switch (dec_type) {
    case SRSRAN_TDEC_AUTO:
      break;
    case SRSRAN_TDEC_GENERIC:
      h->dec16[0]         = &gen_impl;
      h->current_llr_type = SRSRAN_TDEC_16;
      break;
    default:
      ERROR("Error decoder %d not supported", dec_type);
      goto clean_and_exit;
  }

  h->max_long_cb = max_long_cb;

  h->app1 = srsran_vec_i16_malloc(len);
  if (!h->app1) {
    perror("srsran_vec_malloc");
    goto clean_and_exit;
  }
  h->app2 = srsran_vec_i16_malloc(len);
  if (!h->app2) {
    perror("srsran_vec_malloc");
    goto clean_and_exit;
  }
  h->ext1 = srsran_vec_i16_malloc(len);
  if (!h->ext1) {
    perror("srsran_vec_malloc");
    goto clean_and_exit;
  }
  h->ext2 = srsran_vec_i16_malloc(len);
  if (!h->ext2) {
    perror("srsran_vec_malloc");
    goto clean_and_exit;
  }
  h->syst0 = srsran_vec_i16_malloc(len);
  if (!h->syst0) {
    perror("srsran_vec_malloc");
    goto clean_and_exit;
  }
  h->parity0 = srsran_vec_i16_malloc(len);
  if (!h->parity0) {
    perror("srsran_vec_malloc");
    goto clean_and_exit;
  }
  h->parity1 = srsran_vec_i16_malloc(len);
  if (!h->parity1) {
    perror("srsran_vec_malloc");
    goto clean_and_exit;
  }
  h->input_conv = srsran_vec_i16_malloc(len * 3 + 32 * 3);
  if (!h->input_conv) {
    perror("srsran_vec_malloc");
    goto clean_and_exit;
  }

  if (dec_type == SRSRAN_TDEC_AUTO) {
    h->dec16[AUTO_16_SSE]    = &gen_impl;
    /* No windowed sub-decoder (another beta buffer); small CBs use the non-windowed path. */

    for (int td = 0; td < SRSRAN_TDEC_NOF_AUTO_MODES_16; td++) {
      if (h->dec16[td]) {
        if ((h->nof_blocks16[td] = h->dec16[td]->tdec_init(&h->dec16_hdlr[td], h->max_long_cb)) < 0) {
          goto clean_and_exit;
        }
      }
    }
    for (int td = 0; td < SRSRAN_TDEC_NOF_AUTO_MODES_8; td++) {
      if (h->dec8[td]) {
        if ((h->nof_blocks8[td] = h->dec8[td]->tdec_init(&h->dec8_hdlr[td], h->max_long_cb)) < 0) {
          goto clean_and_exit;
        }
      }
    }

    {
      /* Build only the interleaver for max_long_cb's CB index (all 188 would need ~9 MB); a win=32 interleaver on a
       * CB not divisible by 32 would write out of bounds. */
      int only = srsran_cbsegm_cbindex(h->max_long_cb);
      uint32_t nof_sb = srsran_tdec_autoimp_get_subblocks(h->max_long_cb);
      int s = interleaver_idx(nof_sb);
      if (srsran_tc_interl_init(&h->interleaver[s][only], srsran_cbsegm_cbsize(only)) < 0) {
        goto clean_and_exit;
      }
      srsran_tc_interl_LTE_gen_interl(&h->interleaver[s][only], srsran_cbsegm_cbsize(only),
                                      nof_sb ? nof_sb : 1);
    }
  } else {
    uint32_t nof_subblocks;
    if (dec_type < SRSRAN_TDEC_SSE8_WINDOW) {
      if ((h->nof_blocks16[0] = h->dec16[0]->tdec_init(&h->dec16_hdlr[0], h->max_long_cb)) < 0) {
        goto clean_and_exit;
      }
      nof_subblocks = h->nof_blocks16[0];
    } else {
      if ((h->nof_blocks8[0] = h->dec8[0]->tdec_init(&h->dec8_hdlr[0], h->max_long_cb)) < 0) {
        goto clean_and_exit;
      }
      nof_subblocks = h->nof_blocks8[0];
    }
    {
      int only = srsran_cbsegm_cbindex(h->max_long_cb); /* ESP_SDR: single cb index only */
      if (srsran_tc_interl_init(&h->interleaver[interleaver_idx(nof_subblocks)][only], srsran_cbsegm_cbsize(only)) < 0) {
        goto clean_and_exit;
      }
      srsran_tc_interl_LTE_gen_interl(
          &h->interleaver[interleaver_idx(nof_subblocks)][only], srsran_cbsegm_cbsize(only), nof_subblocks);
    }
  }

  h->current_cbidx = -1;
  ret              = 0;

clean_and_exit:
  if (ret == -1) {
    srsran_tdec_free(h);
  }
  return ret;
}

void srsran_tdec_free(srsran_tdec_t* h)
{
  if (h->app1) {
    free(h->app1);
  }
  if (h->app2) {
    free(h->app2);
  }
  if (h->ext1) {
    free(h->ext1);
  }
  if (h->ext2) {
    free(h->ext2);
  }
  if (h->syst0) {
    free(h->syst0);
  }
  if (h->parity0) {
    free(h->parity0);
  }
  if (h->parity1) {
    free(h->parity1);
  }
  if (h->input_conv) {
    free(h->input_conv);
  }

  for (int td = 0; td < SRSRAN_TDEC_NOF_AUTO_MODES_8; td++) {
    if (h->dec8[td] && h->dec8_hdlr[td]) {
      h->dec8[td]->tdec_free(h->dec8_hdlr[td]);
    }
  }
  for (int td = 0; td < SRSRAN_TDEC_NOF_AUTO_MODES_16; td++) {
    if (h->dec16[td] && h->dec16_hdlr[td]) {
      h->dec16[td]->tdec_free(h->dec16_hdlr[td]);
    }
  }
  for (int s = 0; s < 4; s++) {
    for (int i = 0; i < SRSRAN_NOF_TC_CB_SIZES; i++) {
      srsran_tc_interl_free(&h->interleaver[s][i]);
    }
  }

  bzero(h, sizeof(srsran_tdec_t));
}

static __attribute__((noinline, noclone)) /* keeps the measured code */ void tdec_decision_byte(srsran_tdec_t* h, uint8_t* output)
{
  if (h->current_llr_type == SRSRAN_TDEC_16) {
    h->dec16[h->current_dec]->tdec_decision_byte(!(h->n_iter % 2) ? h->app1 : h->ext1, output, h->current_long_cb);
  } else {
    h->dec8[h->current_dec]->tdec_decision_byte(
        !(h->n_iter % 2) ? (int8_t*)h->app1 : (int8_t*)h->ext1, output, h->current_long_cb);
  }
}

/* Returns number of subblocks in automatic mode for this long_cb */
uint32_t srsran_tdec_autoimp_get_subblocks(uint32_t long_cb)
{
  if (!(long_cb % 8) && long_cb > 400) {
    return 8;
  } else {
    return 0;
  }
}

static int tdec_sb_idx(uint32_t long_cb)
{
  uint32_t nof_sb = srsran_tdec_autoimp_get_subblocks(long_cb);
  switch (nof_sb) {
    case 16:
      return AUTO_16_AVXWIN;
    case 8:
      return AUTO_16_SSEWIN;
    case 0:
      return AUTO_16_SSE;
  }
  ERROR("Error in tdec_sb_idx() invalid nof_sb=%d", nof_sb);
  return 0;
}

static void convert_16_to_8(int16_t* in, int8_t* out, uint32_t len)
{
  for (int i = 0; i < len; i++) {
    out[i] = (int8_t)in[i];
  }
}

static __attribute__((noinline, noclone)) /* keeps the measured code */ void tdec_iteration_16(srsran_tdec_t* h, int16_t* input)
{
  if (h->dec_type == SRSRAN_TDEC_AUTO) {
    h->current_llr_type = SRSRAN_TDEC_16;
    h->current_dec      = tdec_sb_idx(h->current_long_cb);
  } else {
    h->current_dec = 0;
  }
  h->current_inter_idx = interleaver_idx(h->nof_blocks16[h->current_dec]);

  if (h->current_llr_type == SRSRAN_TDEC_8) {
    h->current_inter_idx = interleaver_idx(h->nof_blocks8[h->current_dec]);

    if (!h->n_iter) {
      convert_16_to_8(input, h->input_conv, 3 * h->current_long_cb + 12);
    }
    run_tdec_iteration_8bit(h, h->input_conv);
  } else {
    run_tdec_iteration_16bit(h, input);
  }
}

/* Resets the decoder and sets the codeblock length */
int srsran_tdec_new_cb(srsran_tdec_t* h, uint32_t long_cb)
{
  if (long_cb > h->max_long_cb) {
    ERROR("TDEC was initialized for max_long_cb=%d", h->max_long_cb);
    return -1;
  }

  h->n_iter          = 0;
  h->current_long_cb = long_cb;
  h->current_cbidx   = srsran_cbsegm_cbindex(long_cb);
  if (h->current_cbidx < 0) {
    ERROR("Invalid CB length %d", long_cb);
    return -1;
  }
  return 0;
}

void srsran_tdec_iteration(srsran_tdec_t* h, int16_t* input, uint8_t* output)
{
  if (h->current_cbidx >= 0) {
    tdec_iteration_16(h, input);
    tdec_decision_byte(h, output);
  }
}
