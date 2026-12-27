/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* sib1_fields <hex file>: nr_sib1_parse()'s fields, one a line, for the comparison with tshark (sib1_fields.py). */
#include <stdio.h>
#include "nr_sib1.h"
int main(int n, char **v)
{
	static uint8_t b[512];
	size_t len = 0;
	unsigned x;
	FILE *f = n > 1 ? fopen(v[1], "r") : NULL;
	while (f && len < sizeof(b) && fscanf(f, "%2x", &x) == 1) b[len++] = (uint8_t)x;
	struct nr_sib1 s;
	const int rc = nr_sib1_parse(b, len, &s);
#define F(name) printf(#name " %d\n", (int)s.name)
	printf("rc %d\nmcc %03d\nmnc %0*d\ntac %06x\ndown %d+%d\nup %d+%d\n", rc, s.mcc, s.mnc_digits, s.mnc, s.tac, s.down.prb, s.down.prbs, s.up.prb, s.up.prbs);
	F(point_a), F(carrier), F(carrier_prbs), F(up_arfcn), F(up_prbs), F(prach_index), F(prach_start), F(prach_zone), F(prach_root), F(preambles), F(ra_window_slots), F(contention_sf);
	F(ra_coreset0), F(pucch_set), F(pucch_hopping), F(pucch_hopping_id), F(transform_precoding);
	printf("pdsch"); for (int i = 0; i < s.npdsch; i++) printf(" %d:%d+%d", s.pdsch[i].k == 0xff ? 0 : s.pdsch[i].k, s.pdsch[i].symbol, s.pdsch[i].symbols);
	printf("\npusch"); for (int i = 0; i < s.npusch; i++) printf(" %d:%d+%d", s.pusch[i].k == 0xff ? 1 : s.pusch[i].k, s.pusch[i].symbol, s.pusch[i].symbols);
	printf("\n");
	return rc != 0;
}
