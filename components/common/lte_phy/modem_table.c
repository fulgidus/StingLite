// SPDX-FileCopyrightText: Copyright (C) 2013-2026 Software Radio Systems Limited
// SPDX-License-Identifier: AGPL-3.0-or-later

#include <complex.h>
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>

#include "lte_tables.h"
#include "srsran/phy/common/phy_common.h"
#include "srsran/phy/modem/mod.h"
#include "srsran/phy/modem/modem_table.h"
#include "srsran/phy/utils/bit.h"
#include "srsran/phy/utils/debug.h"
#include "srsran/phy/utils/vector.h"

/** Internal functions */
static int table_create(srsran_modem_table_t* q)
{
  q->symbol_table = srsran_vec_cf_malloc(q->nsymbols);
  return q->symbol_table == NULL;
}

void srsran_modem_table_init(srsran_modem_table_t* q)
{
  memset((void*)q, 0, sizeof(srsran_modem_table_t));
}

int srsran_modem_table_lte(srsran_modem_table_t* q, srsran_mod_t modulation)
{
  srsran_modem_table_init(q);
  switch (modulation) {
    case SRSRAN_MOD_BPSK:
      q->nbits_x_symbol = 1;
      q->nsymbols       = 2;
      if (table_create(q)) {
        return SRSRAN_ERROR;
      }
      set_BPSKtable(q->symbol_table);
      break;
    case SRSRAN_MOD_QPSK:
      q->nbits_x_symbol = 2;
      q->nsymbols       = 4;
      if (table_create(q)) {
        return SRSRAN_ERROR;
      }
      set_QPSKtable(q->symbol_table);
      break;
    case SRSRAN_MOD_16QAM:
      q->nbits_x_symbol = 4;
      q->nsymbols       = 16;
      if (table_create(q)) {
        return SRSRAN_ERROR;
      }
      set_16QAMtable(q->symbol_table);
      break;
    case SRSRAN_MOD_64QAM:
      q->nbits_x_symbol = 6;
      q->nsymbols       = 64;
      if (table_create(q)) {
        return SRSRAN_ERROR;
      }
      set_64QAMtable(q->symbol_table);
      break;
    case SRSRAN_MOD_256QAM:
      q->nbits_x_symbol = 8;
      q->nsymbols       = 256;
      if (table_create(q)) {
        return SRSRAN_ERROR;
      }
      set_256QAMtable(q->symbol_table);
      break;
    case SRSRAN_MOD_NITEMS:
    default:; // Do nothing
  }
  return SRSRAN_SUCCESS;
}

// ---- Modulation (srsRAN mod.c) ----
// SPDX-FileCopyrightText: Copyright (C) 2013-2026 Software Radio Systems Limited
// SPDX-License-Identifier: AGPL-3.0-or-later

int srsran_mod_modulate(const srsran_modem_table_t* q, uint8_t* bits, cf_t* symbols, uint32_t nbits)
{
  uint32_t i, j, idx;
  uint8_t* b_ptr = (uint8_t*)bits;
  j              = 0;
  for (i = 0; i < nbits; i += q->nbits_x_symbol) {
    idx = srsran_bit_pack(&b_ptr, q->nbits_x_symbol);
    if (idx < q->nsymbols) {
      symbols[j] = q->symbol_table[idx];
    } else {
      return SRSRAN_ERROR;
    }
    j++;
  }
  return j;
}
