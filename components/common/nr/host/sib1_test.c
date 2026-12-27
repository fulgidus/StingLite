/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Recorded slots (the lab scanner's `rec` text) through nr_dl.c with the real front end.
 * sib1_test <log> <pci> <coreset 0's lowest tone from the LO> <LO kHz> <first pilot symbol>: blocks read, and the block as hex once. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "nr_dl.h"

static uint32_t w[16384];
static int8_t soft[NR_SOFT];
static uint8_t mem[NR_DL_MEM] __attribute__((aligned(16)));
static int16_t tones[14][2 * NR_TONES], room[NR_ROOM] __attribute__((aligned(16)));

int main(int n, char **v)
{
	static char line[8192];
	FILE *f = fopen(v[1], "r");
	nr_front_init();
	int count = 0, slot = 0, sfn = 0, used = 0, dcis = 0, blocks = 0, captures = 0;
	uint8_t out[512], first[512];
	if (n < 6 || !f) return 2;
	for (bool more = true; more;) {
		int i, s2, t2;
		more = fgets(line, sizeof(line), f) != NULL;
		const bool head = more && sscanf(line, "rec %d sfn %d slot %d words", &i, &s2, &t2) == 3;
		if ((head || !more) && count == 16380) {
			struct nr_dl_slot s = {.tones = tones, .cfo_hz = 700.0f, .count = count, .pci = atoi(v[2]), .slot = slot, .tone0 = atoi(v[3]), .lo_khz = atoi(v[4]), .first_pilot = atoi(v[5])};
			struct nr_run g;
			static struct nr_dci last;
			captures++;
			nr_front_level(&s, w, count);
			static const int8_t near[7] = {0, -8, 8, -16, 16, -24, 24};	/* the recorder's timing is the cell's to some samples */
			int k = 0;
			for (; k < 7; k++) {
				s.start = 164 + near[k];
				g = (struct nr_run){.s = &s, .rnti = 0xffff, .kind = NR_SI, .soft = soft, .mem = mem, .arrived = 1};
				for (int l = 0; l < 14; l++) g.words[l] = w;
				while (nr_run_step(&g, room, false) == NR_DID);
				if (g.found) break;
			}
			const struct nr_dci d = g.d;
			dcis += k < 7;
			if (k < 7) {
				if (memcmp(&d, &last, sizeof(d))) memset(soft, 0, sizeof(soft)), last = d;	/* another block */
				g.arrived = 14;
				while (nr_run_step(&g, room, false) != NR_OVER);
				const int r = nr_run_block(&g, 12, out);
				if (r) memset(soft, 0, sizeof(soft));
				else printf("sfn %d start %d: not yet\n", sfn, s.start);
				if (!r) k = 7;
			}
			if (k < 7) {
				if (!blocks) memcpy(first, out, sizeof(out)), used = d.tbs, printf("sfn %d start %d: prb %d+%d symbols %d+%d mcs %d rv %d tbs %d\n", sfn, s.start, d.prb, d.prbs, d.symbol, d.symbols, d.mcs, d.rv, d.tbs);
				else if (memcmp(first, out, (size_t)used / 8)) printf("another block at sfn %d\n", sfn);
				blocks++;
			}
		}
		if (head) count = 0, sfn = s2, slot = t2;
		else if (more) {
			const size_t len = strspn(line, "0123456789abcdef");
			if (len % 5 == 0 && len >= 60)
				for (size_t k = 0; k < len && count < 16384; k += 5) {
					char h[6] = {0};
					memcpy(h, line + k, 5);
					w[count++] = (uint32_t)strtoul(h, NULL, 16);
				}
		}
	}
	printf("%d captures: %d DCI, %d blocks\n", captures, dcis, blocks);
	for (int k = 0; blocks && k < used / 8; k++) printf("%02x%s", first[k], k == used / 8 - 1 ? "\n" : " ");
	return blocks ? 0 : 1;
}
