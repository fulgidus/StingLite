/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* key_test <count>: the key chain for made-up inputs, one line of hex a case, for an independent recomputation (key_check.py;
 * srsRAN's security.cc reads the same lines). */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "nr_sec.h"

static void show(const void *p, size_t n) { for (size_t i = 0; i < n; i++) printf("%02x", ((const uint8_t *)p)[i]); putchar(' '); }

int main(int argc, char **argv)
{
	srand(5);
	for (int n = argc > 1 ? atoi(argv[1]) : 3; n; n--) {
		uint8_t r[16 + 16 + 16 + 8 + 6], abba[2] = {0, (uint8_t)(n & 1)}, g[32], a[16];
		for (unsigned i = 0; i < sizeof(r); i++) r[i] = (uint8_t)(rand() >> 7);
		char sn[NR_SN_NAME], imsi[16] = "001010000000000";
		for (unsigned i = 5; i < 15; i++) imsi[i] = (char)('0' + r[i] % 10);
		const uint32_t count = (uint32_t)rand();
		struct nr_chain k;
		nr_sn_name(n & 1 ? 1 : 999, n & 1 ? 1 : 70, sn);
		nr_chain(r, r + 16, r + 32, r + 48, r + 56, sn, imsi, abba, &k);
		nr_kgnb(k.kamf, count, g);
		printf("%s %s %u ", sn, imsi, count);
		show(r, 16), show(r + 16, 16), show(r + 32, 16), show(r + 48, 8), show(r + 56, 6), show(abba, 2);
		show(k.res_star, 16), show(k.kamf, 32), show(g, 32);
		for (uint8_t t = 1; t <= 6; t++) nr_alg_key(t < 3 ? k.kamf : g, t, 2, a), show(a, 16);
		putchar('\n');
	}
	return 0;
}
