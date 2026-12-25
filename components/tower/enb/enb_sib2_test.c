/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Host test for enb_sib2.c: encode SIB2, then read it back with the S3 UE's real parser (esp_sdr_sib2_parse,
 * lte_phy/system_info.c compiled unchanged) and require every field it returns to equal what was encoded. Two
 * vectors: the tower's default (also checked against the UE's acceptance gates in phy10_rach.c and for the
 * smallest SI transport block that holds it), and one with every parsed field far from zero (group A present,
 * root 837, n1PUCCH-AN 2047, ...) so a misaligned field cannot hide behind zeros. Plus rejection cases.
 * The parser stops after ul-CyclicPrefixLength and skips some fields, so `-x` prints both messages as hex for an
 * independent decode with Wireshark's LTE RRC dissector (it decodes every field to the end):
 *
 * Build and run: host/run.sh sib2
 * Independent decode (tshark):
 *   host/build/sib2.o2 -x | sed -n 's/^hex [a-z]* //p' | while read h; do echo "$h" | xxd -r -p | od -Ax -tx1 -v; \
 *   done > /tmp/sib2.txt && text2pcap -q -l 147 /tmp/sib2.txt /tmp/sib2.pcap && tshark -r /tmp/sib2.pcap -V \
 *   -o 'uat:user_dlts:"User 0 (DLT=147)","lte_rrc.bcch_dl_sch","0","","0",""'
 */
#include "enb_sib2.h"

#include <stdio.h>
#include <string.h>

#include <esp_sdr/dl_decode.h>

#define SRSRAN_RA_NOF_TBS_IDX 34   /* as srsran/phy/phch/ra.h; tbs_tables.h needs only this */
#include "tbs_tables.h"

static int failures;

#define CHECK(cond) do { \
	if (!(cond)) { printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); failures++; } \
} while (0)

/* What esp_sdr_sib2_parse must return for info. */
static struct esp_sdr_sib2_rach expected(const struct enb_sib2_info *in)
{
	return (struct esp_sdr_sib2_rach){
		.root = (uint16_t)in->root_sequence_index, .n1pucch = (uint16_t)in->n1_pucch_an,
		.prach_index = (uint8_t)in->prach_config_index, .prach_rb = (uint8_t)in->prach_freq_offset,
		.zcz = (uint8_t)in->zero_correlation_zone,
		.group_a_preambles = (uint8_t)(in->group_a_preambles ? in->group_a_preambles : in->ra_preambles),
		.contention_timer = (uint8_t)in->contention_timer_sf, .max_msg3_tx = (uint8_t)in->max_harq_msg3_tx,
		.pucch_delta_shift = (uint8_t)in->delta_pucch_shift, .pucch_cqi_prbs = (uint8_t)in->n_rb_cqi,
		.pucch_cs = (uint8_t)in->n_cs_an,
		.high_speed = in->high_speed, .extended_ul_cp = in->extended_ul_cp,
		.pusch_ref_nondefault = in->group_hopping || in->group_assignment_pusch || in->sequence_hopping ||
					in->pusch_cyclic_shift,
	};
}

static void print_hex(const char *name, const uint8_t *msg, int bits)
{
	printf("hex %s ", name);
	for (int i = 0; i < (bits + 7) / 8; i++) printf("%02x", msg[i]);
	printf("\n");
}

/* Encode, parse with the UE's reader from a buffer of tb_bytes (what esp_sdr_si_from_capture returns: TBS / 8),
 * compare. Returns the bit length. */
static int round_trip(const char *name, const struct enb_sib2_info *in, int tb_bytes, bool hex)
{
	uint8_t msg[96];
	memset(msg, 0xa5, sizeof(msg));
	const int bits = enb_sib2_message(in, msg, tb_bytes);
	printf("%s: %d bits (%d bytes)\n", name, bits, (bits + 7) / 8);
	CHECK(bits > 0);
	if (bits <= 0) return bits;
	for (int i = (bits + 7) / 8; i < tb_bytes; i++) CHECK(msg[i] == 0);   /* zero padded */
	if (bits % 8) CHECK((msg[bits / 8] & (0xffU >> (bits % 8))) == 0);
	if (hex) print_hex(name, msg, bits);

	struct esp_sdr_sib2_rach got, want = expected(in);
	memset(&got, 0x5a, sizeof(got));
	const int ret = esp_sdr_sib2_parse(msg, (size_t)tb_bytes, &got);
	printf("  esp_sdr_sib2_parse rc %d: root %u prach_index %u high_speed %d zcz %u prach_rb %u group_a %u\n"
	       "  contention %u msg3_tx %u delta_shift %u cqi_prbs %u n_cs %u n1pucch %u ext_cp %d pusch_ref_nondefault %d\n",
	       ret, got.root, got.prach_index, got.high_speed, got.zcz, got.prach_rb, got.group_a_preambles,
	       got.contention_timer, got.max_msg3_tx, got.pucch_delta_shift, got.pucch_cqi_prbs, got.pucch_cs,
	       got.n1pucch, got.extended_ul_cp, got.pusch_ref_nondefault);
	CHECK(ret == 0);
	CHECK(got.root == want.root);
	CHECK(got.prach_index == want.prach_index);
	CHECK(got.high_speed == want.high_speed);
	CHECK(got.zcz == want.zcz);
	CHECK(got.prach_rb == want.prach_rb);
	CHECK(got.group_a_preambles == want.group_a_preambles);
	CHECK(got.contention_timer == want.contention_timer);
	CHECK(got.max_msg3_tx == want.max_msg3_tx);
	CHECK(got.pucch_delta_shift == want.pucch_delta_shift);
	CHECK(got.pucch_cqi_prbs == want.pucch_cqi_prbs);
	CHECK(got.pucch_cs == want.pucch_cs);
	CHECK(got.n1pucch == want.n1pucch);
	CHECK(got.extended_ul_cp == want.extended_ul_cp);
	CHECK(got.pusch_ref_nondefault == want.pusch_ref_nondefault);

	/* The parser must also accept the bare message (octet-padded, no transport block padding). */
	CHECK(esp_sdr_sib2_parse(msg, (size_t)(bits + 7) / 8, &got) == 0);
	return bits;
}

int main(int argc, char **argv)
{
	const bool hex = argc > 1 && strcmp(argv[1], "-x") == 0;

	/* 1. The tower's default. */
	const struct enb_sib2_info def = ENB_SIB2_INFO_DEFAULT;
	const int bits = round_trip("default", &def, ENB_SIB2_TBS / 8, hex);
	CHECK(bits == 207);   /* ul-CarrierFreq absent: 16 bits less than the 223 with it present */

	/* Smallest SI-RNTI DCI 1A transport block (I_TBS 0..26, N_PRB^1A 2 or 3) that holds it. */
	int best = 0, best_i = -1, best_n = 0;
	for (int n = 2; n <= 3; n++)
		for (int i = 0; i <= 26; i++) {
			const int tbs = tbs_table[i][n - 1];
			if (tbs >= bits && (!best || tbs < best || (tbs == best && n > best_n))) {
				best = tbs;
				best_i = i;
				best_n = n;
			}
		}
	printf("smallest TBS: %d (I_TBS %d, N_PRB^1A %d); TBS for I_TBS %d N_PRB^1A %d is %d\n", best, best_i, best_n,
	       ENB_SIB2_ITBS, ENB_SIB2_N1A, tbs_table[ENB_SIB2_ITBS][ENB_SIB2_N1A - 1]);
	CHECK(tbs_table[ENB_SIB2_ITBS][ENB_SIB2_N1A - 1] == ENB_SIB2_TBS);
	CHECK(best <= ENB_SIB2_TBS && ENB_SIB2_TBS >= bits);   /* TBS 224 is kept for a fixed DCI; it holds 207 bits with margin */
	CHECK(ENB_SIB2_TBS <= 552);                       /* the S3's SI decode limit (arena) */
	CHECK((ENB_SIB2_TBS + 24) / 8 <= 96);             /* phy10_si.c read_sib2: payload[96] */

	/* The S3 UE's gates (phy10_rach.c rach_apply_system_info; RAPID default 10 must stay in group A). */
	struct esp_sdr_sib2_rach r;
	uint8_t msg[ENB_SIB2_TBS / 8];
	CHECK(enb_sib2_message(&def, msg, sizeof(msg)) == bits);
	CHECK(esp_sdr_sib2_parse(msg, sizeof(msg), &r) == 0);
	CHECK(r.prach_index <= 15 && !r.high_speed && !r.extended_ul_cp && r.prach_rb <= 44 &&
	      !r.pusch_ref_nondefault && r.max_msg3_tx > 2 && r.group_a_preambles > 10);
	/* PRACH configuration 3: an opportunity in subframe 1 of every frame (no SFN needed). */
	for (unsigned sfn = 0; sfn < 4; sfn++)
		for (unsigned sf = 0; sf < 10; sf++)
			CHECK(esp_sdr_prach_format0_opportunity(r.prach_index, sfn, sf) == (sf == 1));

	/* 2. Every parsed field far from zero (not a cell to broadcast: the UE would refuse it). */
	struct enb_sib2_info odd = def;
	odd.ra_preambles = 64;
	odd.group_a_preambles = 60;
	odd.msg_size_group_a = 256;
	odd.msg_power_offset_group_b = 18;
	odd.power_ramping_db = 4;
	odd.preamble_target_dbm = -90;
	odd.preamble_trans_max = 200;
	odd.ra_response_window_sf = 7;
	odd.contention_timer_sf = 40;
	odd.max_harq_msg3_tx = 7;
	odd.modification_period_coeff = 8;
	odd.paging_cycle_rf = 256;
	odd.nb_t32 = 1;
	odd.root_sequence_index = 837;
	odd.prach_config_index = 63;
	odd.high_speed = true;
	odd.zero_correlation_zone = 14;
	odd.prach_freq_offset = 94;
	odd.reference_signal_power_dbm = 50;
	odd.p_b = 3;
	odd.n_sb = 4;
	odd.hopping_intra_and_inter = true;
	odd.pusch_hopping_offset = 98;
	odd.enable_64qam = true;
	odd.group_hopping = true;
	odd.group_assignment_pusch = 29;
	odd.sequence_hopping = true;
	odd.pusch_cyclic_shift = 7;
	odd.delta_pucch_shift = 3;
	odd.n_rb_cqi = 98;
	odd.n_cs_an = 7;
	odd.n1_pucch_an = 2047;
	odd.p0_nominal_pusch = 24;
	odd.alpha_x10 = 10;
	odd.p0_nominal_pucch = -96;
	odd.delta_f_pucch_1 = 2;
	odd.delta_f_pucch_1b = 5;
	odd.delta_f_pucch_2 = 2;
	odd.delta_f_pucch_2a = -2;
	odd.delta_f_pucch_2b = 0;
	odd.delta_preamble_msg3 = -1;
	odd.extended_ul_cp = true;
	odd.t300_ms = 600;
	odd.t301_ms = 1500;
	odd.t310_ms = 500;
	odd.n310 = 6;
	odd.t311_ms = 30000;
	odd.n311 = 10;
	odd.ul_earfcn = 65535;
	odd.ul_bandwidth_prb = 100;
	odd.additional_spectrum_emission = 32;
	odd.time_alignment_sf = 10240;
	odd.mbsfn_sf_mask = 0x2a;                          /* SF1, 3, 7: alternating bits */
	CHECK(round_trip("odd", &odd, 96, hex) == 223 + 10 + 3);

	/* 3. Rejections. */
	CHECK(enb_sib2_message(&def, msg, 25) == -1);       /* 207 bits do not fit 25 bytes */
	CHECK(enb_sib2_message(&def, msg, 26) == 207);
	struct enb_sib2_info nombsfn = def;
	nombsfn.mbsfn_sf_mask = 0;
	CHECK(enb_sib2_message(&nombsfn, msg, 24) == 191);  /* without the MBSFN list (16 bits) */
	struct enb_sib2_info bad = def;
	bad.preamble_target_dbm = -105;                     /* odd: not in the 2 dB steps */
	CHECK(enb_sib2_message(&bad, msg, sizeof(msg)) == -1);
	bad = def;
	bad.root_sequence_index = 838;
	CHECK(enb_sib2_message(&bad, msg, sizeof(msg)) == -1);
	bad = def;
	bad.group_a_preambles = 52;                         /* group A must be smaller than the total */
	CHECK(enb_sib2_message(&bad, msg, sizeof(msg)) == -1);
	bad = def;
	bad.ul_bandwidth_prb = 20;
	CHECK(enb_sib2_message(&bad, msg, sizeof(msg)) == -1);

	printf(failures ? "FAIL (%d)\n" : "PASS\n", failures);
	return failures != 0;
}
