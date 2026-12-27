/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The same by the PC's C code, under other names. */
#undef ESP_PLATFORM
#define s3_lte_as_sec_clear soft_as_sec_clear
#define s3_lte_as_sec_derive soft_as_sec_derive
#define s3_lte_eea2 soft_eea2
#define s3_lte_eia2 soft_eia2
#define s3_lte_hmac_sha256 soft_hmac_sha256
#define s3_lte_kasme soft_kasme
#define s3_lte_kdf soft_kdf
#define s3_lte_kenb soft_kenb
#define s3_lte_nas_dl_count_estimate soft_nas_dl_count_estimate
#define s3_lte_nas_key soft_nas_key
#define s3_lte_nas_protect soft_nas_protect
#define s3_lte_nas_sec_clear soft_nas_sec_clear
#define s3_lte_nas_sec_from_aka soft_nas_sec_from_aka
#define s3_lte_nas_unprotect soft_nas_unprotect
#define s3_lte_nas_verify soft_nas_verify
#define s3_lte_pdcp_count_estimate soft_pdcp_count_estimate
#define s3_lte_pdcp_srb_protect soft_pdcp_srb_protect
#define s3_lte_pdcp_srb_unprotect soft_pdcp_srb_unprotect
#define s3_lte_serving_network soft_serving_network
#define aes_128_encrypt_block soft_aes_128
#define ss_memzero soft_memzero
#define milenage_f1 soft_f1
#define milenage_f2345 soft_f2345
#define milenage_generate soft_generate
#define milenage_auts soft_auts
#define milenage_opc_gen soft_opc_gen
#define gsm_milenage soft_gsm
#define CASE soft_case
#include "cases.h"
