/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Every RRC message we write, read again by nr_rrc_read(), and printed as "channel hex" for tshark (run.sh) and srsRAN. */
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "nr_rrc.h"

static int failures;
static void check(bool ok, const char *what)
{
	fprintf(stderr, "  %-90s %s\n", what, ok ? "ok" : "FAIL");
	failures += !ok;
}

/* The RRCSetup srsRAN 4G's gNB builds from its own defaults (2 MHz-wide control region, ten uplink control resources and more). */
static const char setup[] =
	"204004085ae0048020c3c000e80411507082882491032a0005fe00000000020dc22080012444940081208000081a60405142800392042062ac90838002081840a1839388122858c1"
	"a38791400cc00428020466002940104330018a0083198008501420cc005280a146600314050c330010a048719800a502440046482089008c904914011920a22c0232416460046483"
	"08d008c90691c011920e23c6401410480cc006281244640141281250c0a201048800520bffa529318c6ea028023800c00041000710801204038080842000710800e5807020110400"
	"0e21001cb00e0602108001c420039801c10044100038840073000200000020860204060804010002014008802d000008e04044e31f81a000";

static uint8_t m[400];
static struct nr_rrc r;
static bool go(const char *name, unsigned channel, int n, int kind)
{
	if (n > 0) for (int i = printf("%s ", name) * 0; i < n; i++) printf("%02x", m[i]);
	printf("\n");
	return n > 0 && nr_rrc_read(channel, m, (size_t)n, &r) == 0 && r.kind == kind;
}

int main(void)
{
	/* A plain Registration Request of a 001-01 test card; long: the same with an unknown element, over 127 bytes. */
	static const uint8_t nas[] = {0x7e, 0, 0x41, 0x79, 0, 13, 1, 0, 0xf1, 0x10, 0xf0, 0xff, 0, 0, 0, 0, 0, 0, 0x10, 0x2e, 2, 0xa0, 0x20};
	uint8_t big[200] = {0};
	memcpy(big, nas, sizeof(nas));
	big[sizeof(nas)] = 0x71, big[sizeof(nas) + 2] = 200 - sizeof(nas) - 3, memcpy(big + sizeof(nas) + 3, nas, sizeof(nas));
	big[2 * sizeof(nas) + 3] = 0x7a, big[2 * sizeof(nas) + 4] = 0, big[2 * sizeof(nas) + 5] = 200 - 2 * sizeof(nas) - 6;
	for (unsigned k = 0; k < 2; k++) {
		const uint8_t *msg = k ? big : nas;
		const size_t size = k ? sizeof(big) : sizeof(nas);
		bool ok = go("ul", NR_UL_DCCH, nr_rrc_setup_complete(2, k ? 11 : 0, msg, size, k ? 0x155 : -1, m, sizeof(m)), NR_RRC_SETUP_COMPLETE);
		check(ok && r.transaction == 2 && r.nas_count == 1 && r.nas[0].size == size && !memcmp(nr_rrc_nas(m, &r, 0), msg, size), "RRCSetupComplete, NAS message whole");
		ok = go("ul", NR_UL_DCCH, nr_rrc_information(true, 0, msg, size, m, sizeof(m)), NR_RRC_UL_INFORMATION);
		check(ok && r.nas_count == 1 && r.nas[0].size == size && !memcmp(nr_rrc_nas(m, &r, 0), msg, size), "ULInformationTransfer");
		ok = go("dl", NR_DL_DCCH, nr_rrc_information(false, 3, msg, size, m, sizeof(m)), NR_RRC_DL_INFORMATION);
		check(ok && r.transaction == 3 && r.nas_count == 1 && r.nas[0].size == size && !memcmp(nr_rrc_nas(m, &r, 0), msg, size), "DLInformationTransfer");
		ok = go("dl", NR_DL_DCCH, nr_rrc_reconfiguration(1, &(struct nr_bearers){true, k, {5}}, msg, size, m, sizeof(m)), NR_RRC_RECONFIGURATION);
		check(ok && r.transaction == 1 && r.srbs == 4 && r.srb[1].lcid == 2 && r.drbs == 1 && r.drb.id == 1 && r.drb.lcid == NR_DRB_LCID && r.drb.um == k && r.drb.rlc_tx == 12 &&
		      r.drb.rlc_rx == 12 && r.drb.pdcp_tx == 12 && r.drb.pdcp_rx == 12 && r.drb.session == 5 && r.drb.qfi == 1 && r.drb.lcg == 0 && r.drb.sdap_tx && !r.drb.sdap_rx &&
		      !r.drb.integrity && r.nas_count == 1 && !memcmp(nr_rrc_nas(m, &r, 0), msg, size), "RRCReconfiguration: SRB2, the data bearer, NAS message");
	}
	for (int k = 1; k < 4; k++) {	/* the second data bearer: with the first, alone, and without a NAS message */
		const struct nr_bearers add = {k & 1, false, {k & 1 ? 5 : 0, 7}};
		bool ok = go("dl", NR_DL_DCCH, nr_rrc_reconfiguration(2, &add, nas, k == 3 ? 0 : sizeof(nas), m, sizeof(m)), NR_RRC_RECONFIGURATION);
		const struct nr_bearer_cfg *d = k & 1 ? &r.drb2 : &r.drb;
		check(ok && r.srbs == (k & 1 ? 4 : 0) && r.drbs == 1U + (k & 1) && d->id == 2 && d->lcid == NR_DRB_LCID + 1 && d->session == 7 && !d->um && d->sdap_tx && d->rlc_tx == 12 && r.nas_count == (k != 3) &&
		      (!(k & 1) || (r.drb.id == 1 && r.drb.session == 5 && r.drb.lcid == NR_DRB_LCID)), k == 1 ? "RRCReconfiguration: SRB2 and two data bearers" : k == 2 ? "RRCReconfiguration: the second data bearer alone" : "RRCReconfiguration: all, no NAS message");
	}
	const uint64_t id = 0x5a12345678ULL;
	check(go("ulc", NR_UL_CCCH, nr_rrc_setup_request(false, id, NR_CAUSE_SIGNALLING, m), NR_RRC_SETUP_REQUEST) && r.identity == id && !r.by_tmsi, "RRCSetupRequest, random number");
	check(go("ulc", NR_UL_CCCH, nr_rrc_setup_request(true, id, NR_CAUSE_DATA, m), NR_RRC_SETUP_REQUEST) && r.identity == id && r.by_tmsi, "RRCSetupRequest, TMSI");
	check(go("dl", NR_DL_DCCH, nr_rrc_security_command(2, 2, m, sizeof(m)), NR_RRC_SECURITY_COMMAND) && r.nea == 2 && r.nia == 2 && r.transaction == 2, "SecurityModeCommand");
	check(go("dl", NR_DL_DCCH, nr_rrc_simple(NR_RRC_RELEASE, 0, m, sizeof(m)), NR_RRC_RELEASE) && !r.suspend, "RRCRelease");
	check(go("ul", NR_UL_DCCH, nr_rrc_simple(NR_RRC_SECURITY_COMPLETE, 2, m, sizeof(m)), NR_RRC_SECURITY_COMPLETE) && r.transaction == 2, "SecurityModeComplete");
	check(go("ul", NR_UL_DCCH, nr_rrc_simple(NR_RRC_SECURITY_FAILURE, 1, m, sizeof(m)), NR_RRC_SECURITY_FAILURE) && r.transaction == 1, "SecurityModeFailure");
	check(go("ul", NR_UL_DCCH, nr_rrc_simple(NR_RRC_RECONFIGURATION_COMPLETE, 3, m, sizeof(m)), NR_RRC_RECONFIGURATION_COMPLETE) && r.transaction == 3, "RRCReconfigurationComplete");
	check(go("ul", NR_UL_DCCH, nr_rrc_capability(1, 1, 1, m, sizeof(m)), NR_RRC_CAPABILITY), "UECapabilityInformation, NR");
	static struct nr_ded d, again;
	int n = 0;
	for (const char *c = setup; *c; c += 2) (void)sscanf(c, "%2hhx", &m[n++]);
	nr_ded_init(&d);
	bool ok = nr_rrc_read(NR_DL_CCCH, m, (size_t)n, &r) == 0 && nr_rrc_ded(m, &r, &d) == 0 && r.srbs == 2 && d.there;
	check(ok && d.coresets == 1 && d.coreset[0].id == 2 && d.coreset[0].groups == 0xff && d.coreset[0].symbols == 1 && d.coreset[0].dmrs_id == -1 && d.spaces == 1 &&
	      d.space[0].coreset == 2 && d.space[0].own && !d.space[0].formats11 && d.space[0].every == 1 && d.space[0].symbols == 0x2000 && d.space[0].candidates[2] == 2 && !d.space[0].candidates[4],
	      "a foreign RRCSetup: control region and search space (values: tshark)");
	check(ok && d.pdsch.a.pos == 1 && d.pdsch.b.pos == 2 && !d.pdsch.times && d.pusch.dft == -1 && d.pucchs == NR_PUCCHS &&
	      d.pucch[1].format == 1 && d.pucch[1].prb == 51 && d.pucch[1].shift == 4 && d.pucch[1].symbols == 14 && d.set0 == 8 && d.k1s == 1 && d.k1[0] == 4 && d.sr.every == 40 && d.sr.offset == 8 && d.sr.resource == 2,
	      "its data and control channels, scheduling request; what is absent has the default");
	again = d;
	check(nr_rrc_ded(m, &r, &d) == 0 && !memcmp(&again, &d, sizeof(d)), "the same message once more: no change");
	n = nr_rrc_setup(1, 1, 6, m, sizeof(m));
	nr_ded_init(&d);
	ok = go("dlc", NR_DL_CCCH, n, NR_RRC_SETUP) && nr_rrc_ded(m, &r, &d) == 0;
	const struct nr_space *w = d.space;
	const struct nr_pucch *p = d.pucch;
	check(ok && n == 70 && r.srbs == 2 && r.srb[0].lcid == 1 && !r.drbs && r.transaction == 1 && d.there && d.codebook_dynamic && d.coresets == 1 && d.coreset[0].groups == 0x1fe && d.coreset[0].symbols == 1 && !d.coreset[0].interleaver && d.spaces == 1 && w->own && !w->formats11 &&
	      w->coreset == d.coreset[0].id && w->every == 1 && w->symbols == 0x2000 && w->candidates[3] == 1 && !w->candidates[2], "the cell's own RRCSetup, 70 bytes: control region from block 6 on, one place of 8 CCEs");
	check(ok && d.pucchs == 2 && d.set0 == 1 && d.set[0] == p[0].id && p[0].format == 1 && !p[0].shift && p[1].shift == 6 && p[1].symbols == 4 && p[1].start == 10 && !p[1].prb && d.sr.resource == p[1].id &&
	      d.sr.every == 10 && d.sr.offset == 1 && d.sr.tries == 64 && d.pdsch.allocation == 1 && d.pusch.allocation == 1, "the places of its answer and its scheduling request");
	n = nr_rrc_paging(0x0041c0000003ULL, m, sizeof(m));
	for (int i = printf("pc ") * 0; i < n; i++) printf("%02x", m[i]);
	printf("\n");
	check(n == 8 && nr_rrc_paged(m, 8, 0x0041c0000003ULL) && !nr_rrc_paged(m, 8, 0x0041c0000001ULL) && !nr_rrc_paged(m, 7, 0x0041c0000003ULL), "Paging: calls one phone, no other");
	bool full = true;
	for (size_t c = 1; c < 60; c++) full &= nr_rrc_reconfiguration(1, &(struct nr_bearers){true, false, {5}}, nas, sizeof(nas), m, c) == -ENOSPC || c >= 50;
	check(full, "too little room: refused");
	/* Whatever a network sends as settings: no crash (ASan). Few bits set make many of the optional parts absent, so all depths are reached. */
	unsigned read = 0;
	for (unsigned seed = 0; seed < 20000; seed++) {
		static uint8_t junk[1500];
		const struct nr_rrc whole = {.group_size = sizeof(junk)};
		srand(seed);
		const int rare = 1 + (int)(seed % 12);
		for (unsigned i = 0; i < 8 * sizeof(junk); i++) junk[i / 8] = (uint8_t)(junk[i / 8] << 1 | (rand() % rare == 0));
		junk[0] = 0x04;
		nr_ded_init(&d);
		read += nr_rrc_ded(junk, &whole, &d) == 0 && d.there;
	}
	fprintf(stderr, "  %u of 20000 made-up settings read to the end\n", read);
	check(read > 300, "made-up settings: no crash");
	/* Any cut or broken message is an error or a reading, never a crash (this runs under ASan too). */
	uint8_t good[400];
	unsigned bad = 0;
	n = nr_rrc_reconfiguration(1, &(struct nr_bearers){true, false, {5}}, nas, sizeof(nas), good, sizeof(good));
	for (int c = 0; c < n; c++) memcpy(m, good, (size_t)n), bad += nr_rrc_read(NR_DL_DCCH, m, (size_t)c, &r) < 0;
	check(bad == (unsigned)n, "every cut RRCReconfiguration refused");
	for (int b = 0; b < 8 * n; b++) memcpy(m, good, (size_t)n), m[b / 8] ^= 0x80 >> b % 8, (void)nr_rrc_read(NR_DL_DCCH, m, (size_t)n, &r);
	return failures != 0;
}
