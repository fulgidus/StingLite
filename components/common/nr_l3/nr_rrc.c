/* SPDX-License-Identifier: AGPL-3.0-or-later */
#include "nr_rrc.h"
#include "nr_sib1.h"

#include <errno.h>
#include <string.h>

#include "lte_phy_internal.h"	/* rrc_read() */
#include "s3_lte_dl.h"		/* write_bits() */
#define NR_ASN_TABLE
#include "nr_asn.h"

/* Reader. A type of nr_asn[] is one word (its bits, or 0x100 + where its description starts), with 0x8000: optional, 0x4000: hit() gets
 * the tag in the next word, 0x3fff: nothing more is wanted. A description: kind << 12 | extensible << 11 | number; kinds: 0 sequence and
 * 1 choice (their fields' words follow), 2 list (count bits << 8 | least; the element's word), 3 extensible number of so many bits,
 * 4 string (least; length bits << 8 | unit), 5 string with a length octet. */
struct walk {
	struct rrc_bits in;
	struct nr_rrc *r;
	struct nr_bearer_cfg *drb, *bearer, other;
	uint8_t lcid;
	unsigned high;			/* a field of more than 32 bits: what lies above */
	struct dedicated *ded;
	struct sib1_walk *sib1;
	void (*hit)(struct walk *w, unsigned tag, unsigned value);	/* bearers and messages, or the dedicated settings */
};
enum { optional = 0x8000, tagged = 0x4000, type_bits = 0x3fff, described = 0x100, end = 0x3fff };

static void link_hit(struct walk *w, unsigned tag, unsigned v)
{
	static const uint16_t late[16] = {300, 350, 400, 450, 500, 800, 1000, 2000, 4000, 1, 2, 3, 4, 4000, 4000, 4000};	/* the timers' last values, ms */
	struct nr_rrc *r = w->r;
	struct nr_bearer_cfg *b = w->bearer, *d = w->drb;
	const uint16_t bit = (uint16_t)w->in.pos;
	switch (tag) {
	case NR_T_NAS: if (r->nas_count < 4) r->nas[r->nas_count].bit = bit, r->nas[r->nas_count++].size = (uint16_t)v; break;
	case NR_T_CELL_GROUP: r->group_bit = bit, r->group_size = (uint16_t)v; break;
	case NR_T_NEA: r->nea = (uint8_t)v; break;
	case NR_T_NIA: r->nia = (uint8_t)v; break;
	case NR_T_RAT: if (v < 8) r->rats |= (uint8_t)(1U << v); break;
	case NR_T_SUSPEND: r->suspend = true; break;
	case NR_T_FULL: r->full = true; break;
	/* radioBearerConfig */
	case NR_T_SRB: if (v < 2) r->srbs |= (uint8_t)(2U << v), r->srb[v] = (struct nr_bearer_cfg){.id = (uint8_t)(v + 1), .lcid = (uint8_t)(v + 1), .rlc_tx = 12, .rlc_rx = 12, .pdcp_tx = 12, .pdcp_rx = 12, .poll_ms = 45, .reassembly_ms = 35}; break;	/* 9.2.1 */
	case NR_T_DRB: w->drb = !r->drbs ? &r->drb : r->drbs == 1 ? &r->drb2 : &w->other, r->drbs++; break;
	case NR_T_DRB_ID: d->id = (uint8_t)(v + 1); break;
	case NR_T_SESSION: d->session = (uint8_t)v; break;
	case NR_T_SDAP_DL: d->sdap_rx = !v; break;
	case NR_T_SDAP_UL: d->sdap_tx = !v; break;
	case NR_T_QFI: if (!d->qfi) d->qfi = (uint8_t)v; break;
	case NR_T_PDCP_UL: d->pdcp_tx = v ? 18 : 12; break;
	case NR_T_PDCP_DL: d->pdcp_rx = v ? 18 : 12; break;
	case NR_T_UP_INTEGRITY: d->integrity = true; break;
	/* CellGroupConfig */
	case NR_T_BEARER: w->bearer = &w->other; break;
	case NR_T_LCID: w->lcid = (uint8_t)(v + 1); break;
	case NR_T_BEARER_SRB: w->bearer = v < 2 ? &r->srb[v] : &w->other; w->bearer->lcid = w->lcid; break;
	case NR_T_BEARER_DRB: w->bearer = v + 1 == r->drb.id ? &r->drb : v + 1 == r->drb2.id ? &r->drb2 : &w->other; w->bearer->lcid = w->lcid; break;
	case NR_T_RLC_MODE: b->um = v != 0; break;
	case NR_T_UL_SN_AM: b->rlc_tx = v ? 18 : 12; break;
	case NR_T_DL_SN_AM: b->rlc_rx = v ? 18 : 12; break;
	case NR_T_UL_SN_UM: b->rlc_tx = 12; break;	/* 6 bits are for 6 kbit/s calls: not here */
	case NR_T_DL_SN_UM: b->rlc_rx = 12; break;
	case NR_T_T_POLL: b->poll_ms = (uint16_t)(v < 50 ? 5 * v + 5 : late[(v - 50) & 15]); break;
	case NR_T_T_REASSEMBLY: b->reassembly_ms = (uint16_t)(v < 21 ? 5 * v : 10 * v - 100); break;
	case NR_T_T_PROHIBIT: b->prohibit_ms = (uint16_t)(v < 51 ? 5 * v : late[(v - 51) & 15]); break;
	case NR_T_LCG: b->lcg = (uint8_t)v; break;
	default: break;
	}
}

static void step(struct rrc_bits *in, size_t bits)
{
	if (bits > in->bits - in->pos) in->truncated = true;
	else in->pos += bits;
}

static size_t octets(struct rrc_bits *in)
{
	const unsigned n = rrc_read(in, 8);
	if (n >= 0xc0) in->truncated = true;	/* in fragments: 16 KB and more */
	return n < 0x80 ? n : (n & 0x3f) << 8 | rrc_read(in, 8);
}

static unsigned small(struct rrc_bits *in)
{
	if (rrc_read(in, 1)) in->truncated = true;	/* 64 and more */
	return rrc_read(in, 6);
}

static bool describe(struct walk *w, const uint16_t *d, unsigned tag);

/* One field at *d, which moves on; false: stop here. */
static bool field(struct walk *w, const uint16_t **d, bool present)
{
	const unsigned word = *(*d)++, type = word & type_bits, tag = word & tagged && type != end ? *(*d)++ : 0;
	if (!present) return true;
	if (type == end || w->in.truncated) return false;
	if (type >= described) return describe(w, nr_asn + type - described, tag);
	unsigned v = 0;
	for (unsigned n = type; n;) {
		const unsigned k = n > 32 ? (n - 1) % 32 + 1 : n;
		w->high = v;
		v = rrc_read(&w->in, k);
		n -= k;
	}
	if (tag) w->hit(w, tag, v);
	return true;
}

static bool describe(struct walk *w, const uint16_t *d, unsigned tag)
{
	struct rrc_bits *in = &w->in;
	const unsigned kind = *d >> 12, n = *d & 0x7ff;
	const bool more = kind < 2 && *d & 0x800 && rrc_read(in, 1);
	d++;
	switch (kind) {
	case 0: {
		uint64_t have = 0, bit = 1;
		const uint16_t *f = d;
		for (unsigned i = 0; i < n; i++, bit <<= 1) {
			const uint16_t word = *f++;
			if (word & tagged && (word & type_bits) != end) f++;
			if (!(word & optional) || rrc_read(in, 1)) have |= bit;
		}
		if (tag) w->hit(w, tag, 0);
		for (unsigned i = 0; i < n; i++) if (!field(w, &d, have >> i & 1)) return false;
		if (!more) return true;
		unsigned present = 0;	/* what later releases added: each behind its length */
		for (unsigned i = small(in) + 1; i; i--) present += rrc_read(in, 1);
		while (present-- && !in->truncated) step(in, 8 * octets(in));
		return true;
	}
	case 1: {
		const unsigned pick = more ? small(in) : rrc_read(in, n > 1 ? 32U - (unsigned)__builtin_clz(n - 1) : 0);
		if (tag) w->hit(w, tag, more ? 0xff : pick);
		if (more) return step(in, 8 * octets(in)), true;
		if (pick >= n) in->truncated = true;
		for (unsigned i = 0; i < n; i++) if (!field(w, &d, i == pick)) return false;
		return true;
	}
	case 2:
		for (unsigned i = rrc_read(in, d[0] >> 8) + (d[0] & 0xff), first = i; i; i--) {
			const uint16_t *element = d + 1;
			if (tag && i == first) w->hit(w, tag, i);
			if (!field(w, &element, true)) return false;
		}
		return true;
	case 3: {
		const bool new = rrc_read(in, 1);
		const unsigned v = new ? small(in) : rrc_read(in, n);
		if (tag) w->hit(w, tag, new ? 0xff : v);
		return true;
	}
	case 4: {
		const size_t size = d[0] + rrc_read(in, d[1] >> 8);
		if (tag) w->hit(w, tag, (unsigned)size);
		return step(in, size * (d[1] & 0xff)), true;
	}
	default: {
		const size_t size = octets(in);
		if (tag && 8 * size <= in->bits - in->pos) w->hit(w, tag, (unsigned)size);
		return step(in, 8 * size), true;
	}
	}
}

static void paging_hit(struct walk *w, unsigned tag, unsigned v)
{
	if (tag == NR_T_PAGED && ((uint64_t)w->high << 32 | v) == w->r->identity) w->r->by_tmsi = true;
}

bool nr_rrc_paged(const uint8_t *msg, size_t size, uint64_t tmsi)
{
	struct nr_rrc r = {.identity = tmsi};
	struct walk w = {.in = {.bytes = msg, .bits = 8 * size}, .r = &r, .hit = paging_hit};
	if (!size || size > 8000 || rrc_read(&w.in, 2)) return false;
	(void)describe(&w, nr_asn + NR_ASN_PAGING - described, 0);
	return r.by_tmsi && !w.in.truncated;
}

int nr_rrc_read(unsigned channel, const uint8_t *msg, size_t size, struct nr_rrc *r)
{
	struct walk w = {.in = {.bytes = msg, .bits = 8 * size}, .r = r, .hit = link_hit};
	struct rrc_bits *in = &w.in;
	w.drb = w.bearer = &w.other;
	memset(r, 0, sizeof(*r));
	r->nea = r->nia = 0xff;
	if (!size || size > 8000 || rrc_read(in, 1)) return -EBADMSG;	/* c1 */
	r->kind = (uint8_t)(channel + rrc_read(in, channel < NR_DL_CCCH ? 4 : 2));
	unsigned root = 0;
	switch (r->kind) {
	case NR_RRC_SETUP_REQUEST:
		r->by_tmsi = !rrc_read(in, 1);
		r->identity = (uint64_t)rrc_read(in, 7) << 32;
		r->identity |= rrc_read(in, 32);
		step(in, 5);
		return in->truncated ? -EBADMSG : 0;
	case NR_RRC_SETUP: root = NR_ASN_SETUP; break;
	case NR_RRC_SETUP_COMPLETE: root = NR_ASN_SETUP_COMPLETE; break;
	case NR_RRC_RECONFIGURATION: root = NR_ASN_RECONF; break;
	case NR_RRC_SECURITY_COMMAND: root = NR_ASN_SMC; break;
	case NR_RRC_CAPABILITY_ENQUIRY: root = NR_ASN_CAPABILITY_ENQUIRY; break;
	case NR_RRC_DL_INFORMATION: case NR_RRC_UL_INFORMATION: root = NR_ASN_DL_INFO; break;	/* the same fields */
	case NR_RRC_RELEASE: root = NR_ASN_RELEASE; break;
	default: break;
	}
	if (r->kind != NR_RRC_UL_INFORMATION && r->kind != NR_RRC_REJECT) r->transaction = (uint8_t)rrc_read(in, 2);
	if (!root) return r->kind == NR_RRC_RECONFIGURATION_COMPLETE || r->kind == NR_RRC_SECURITY_COMPLETE || r->kind == NR_RRC_SECURITY_FAILURE ||
			  r->kind == NR_RRC_CAPABILITY || r->kind == NR_RRC_REJECT ? in->truncated ? -EBADMSG : 0 : -ENOTSUP;
	if (rrc_read(in, 1)) return -ENOTSUP;	/* criticalExtensionsFuture */
	if (r->kind == NR_RRC_RELEASE) {
		struct rrc_bits ahead = *in;
		r->release = (uint8_t)(0x40U | rrc_read(&ahead, 6));
		if (r->release & 0x20 && rrc_read(&ahead, 2) == 1) r->release |= 0x80;
	}
	(void)describe(&w, nr_asn + root - described, 0);
	if (!in->truncated && r->group_size) {
		in->bits = r->group_bit + 8U * r->group_size;
		in->pos = r->group_bit;
		(void)describe(&w, nr_asn + NR_ASN_CELL_GROUP - described, 0);
	}
	return in->truncated ? -EBADMSG : 0;
}

uint8_t *nr_rrc_nas(uint8_t *msg, const struct nr_rrc *r, unsigned i)
{
	uint8_t *to = msg + r->nas[i].bit / 8;
	const unsigned shift = r->nas[i].bit % 8;
	if (shift) for (unsigned k = 0; k < r->nas[i].size; k++) to[k] = (uint8_t)(to[k] << shift | to[k + 1] >> (8 - shift));
	return to;
}

/* The walk through SIB1 */
struct sib1_walk {
	struct nr_sib1 *s;
	struct nr_bwp *bwp;
	int *carrier, *prbs, offset;
	struct nr_time *time, *next;
	unsigned nets, spaces, coreset;	/* a bit for each space: not on CORESET 0 */
	uint8_t space[4];
	bool ours, bad;
};

/* 38.214 5.1.2.1: first symbol and length in one number */
static void sliv(struct nr_time *t, unsigned v)
{
	const unsigned l = v / 14, first = v % 14;
	const bool turned = first + l + 1 > 14;
	t->symbol = (uint8_t)(turned ? 13 - first : first), t->symbols = (uint8_t)(turned ? 15 - l : l + 1);
}

/* The dedicated settings */
struct dedicated {
	struct nr_ded *d;
	bool in, zp;			/* inside spCellConfigDedicated, inside the list of ZP sets */
	struct nr_dmrs *m;		/* the entry the fields that follow belong to */
	struct nr_time *time;
	uint8_t *times;
	struct nr_coreset *c;
	struct nr_space *s;
	struct nr_pucch *p;
	uint8_t level, pucch_set, srs, requests;
	struct nr_dmrs other_m;		/* the common parts of further bandwidth parts have such fields too */
	struct nr_time other_time[NR_TIMES];
	uint8_t other_times;
};

/* The entry with this identity, new and empty; the last place serves for all there is no room for. */
#define ENTRY(at, list, count, key) do { \
	unsigned i_ = 0; \
	while (i_ < d->count && d->list[i_].id != (key)) i_++; \
	if (i_ == sizeof(d->list) / sizeof(d->list[0])) i_--; \
	else if (i_ == d->count) d->count++; \
	at = &d->list[i_]; \
	memset(at, 0, sizeof(*at)); \
	at->id = (uint8_t)(key); \
} while (0)
#define GONE(list, count, key) do { \
	for (unsigned i_ = 0; i_ < d->count; i_++) if (d->list[i_].id == (key)) d->list[i_--] = d->list[--d->count]; \
} while (0)

static const struct nr_dmrs plain_dmrs = {.pos = 2, .id = {-1, -1}};

static void pdsch_init(struct nr_ded *d)
{
	const uint8_t cbg = d->pdsch.cbg;	/* of the cell, not of the bandwidth part */
	const bool flush = d->pdsch.cbg_flush;
	memset(&d->pdsch, 0, sizeof(d->pdsch));
	d->pdsch.a = d->pdsch.b = plain_dmrs;
	d->pdsch.id = -1, d->pdsch.allocation = d->pdsch.words = 1, d->pdsch.bundle = 2;
	d->pdsch.cbg = cbg, d->pdsch.cbg_flush = flush;
}

static const uint8_t usual_beta[7] = {11, 11, 11, 13, 13, 13, 13};

static void pusch_init(struct nr_ded *d)
{
	const uint8_t cbg = d->pusch.cbg, srs = d->pusch.srs, ports = d->pusch.srs_ports;
	memset(&d->pusch, 0, sizeof(d->pusch));
	d->pusch.a = d->pusch.b = plain_dmrs;
	d->pusch.id = d->pusch.tx = d->pusch.dft = -1, d->pusch.allocation = d->pusch.rank = 1;
	memcpy(d->pusch.beta, usual_beta, 7);
	d->pusch.cbg = cbg, d->pusch.srs = srs, d->pusch.srs_ports = ports;
}

void nr_ded_init(struct nr_ded *d)
{
	memset(d, 0, sizeof(*d));
	d->sr.tries = 4;
	pdsch_init(d), pusch_init(d);
}

static void to_others(struct dedicated *x) { x->m = &x->other_m, x->time = x->other_time, x->times = &x->other_times; }

static void ded_hit(struct walk *w, unsigned tag, unsigned v)
{
	static const uint16_t every[17] = {1, 1, 1, 2, 4, 5, 8, 10, 16, 20, 40, 80, 160, 320, 640, 1280, 2560};	/* from "sym2" on; slots from "sl1" */
	struct dedicated *x = w->ded;
	struct nr_ded *d = x->d;
	if (tag == NR_T_CODEBOOK) d->codebook_dynamic = v;
	if (tag == NR_T_SR_MAX) d->sr.tries = (uint8_t)(4U << (v < 5 ? v : 4));
	if (tag == NR_T_DEDICATED) d->there = x->in = true;
	if (!x->in) return;		/* a handover's common part has some of the same types */
	switch (tag) {
	case NR_T_BWP_DOWN: d->bwps_down++, to_others(x); break;
	case NR_T_BWP_UP: d->bwps_up++, to_others(x); break;
	/* v 0: released */
	case NR_T_PDCCH: if (!v) d->coresets = d->spaces = 0; break;
	case NR_T_CORESET_GONE: GONE(coreset, coresets, v); break;
	case NR_T_CORESET: ENTRY(x->c, coreset, coresets, v); x->c->dmrs_id = -1; break;
	case NR_T_C_BLOCKS: for (unsigned k = 0; k < 45; k++) x->c->groups |= (uint64_t)((k < 13 ? w->high >> (12 - k) : v >> (44 - k)) & 1) << k; break;
	case NR_T_C_SYMBOLS: x->c->symbols = (uint8_t)(v + 1); break;
	case NR_T_C_INTERLEAVER: x->c->interleaver = v == 2 ? 6 : (uint8_t)(2 + v); break;
	case NR_T_C_TCI: x->c->tci = true; break;
	case NR_T_C_DMRS_ID: x->c->dmrs_id = (int32_t)v; break;
	case NR_T_SPACE_GONE: GONE(space, spaces, v); break;
	case NR_T_SPACE: ENTRY(x->s, space, spaces, v); break;
	case NR_T_S_CORESET: x->s->coreset = (uint8_t)v; break;
	case NR_T_S_EVERY: x->s->every = every[(v < 14 ? v : 14) + 2]; break;
	case NR_T_S_SYMBOLS: x->s->symbols = (uint16_t)v; break;
	case NR_T_S_CANDIDATES: x->level = 0; break;
	case NR_T_S_LEVEL: if (x->level < 5) x->s->candidates[x->level++] = v == 7 ? 8 : (uint8_t)v; break;
	case NR_T_S_TYPE: x->s->own = v; break;
	case NR_T_S_FORMATS: x->s->formats11 = v; break;
	/* DMRS and time lists: whose they are was said just before */
	case NR_T_D_DMRS_A: *(x->m = &d->pdsch.a) = plain_dmrs; break;
	case NR_T_D_DMRS_B: *(x->m = &d->pdsch.b) = plain_dmrs; break;
	case NR_T_U_DMRS_A: *(x->m = &d->pusch.a) = plain_dmrs; break;
	case NR_T_U_DMRS_B: *(x->m = &d->pusch.b) = plain_dmrs; break;
	case NR_T_M_TYPE: x->m->type2 = true; break;
	case NR_T_M_POS: x->m->pos = v == 2 ? 3 : (uint8_t)v; break;
	case NR_T_M_LENGTH: x->m->two = true; break;
	case NR_T_M_ID0: x->m->id[0] = (int32_t)v; break;
	case NR_T_M_ID1: x->m->id[1] = (int32_t)v; break;
	case NR_T_D_TIMES: x->time = d->pdsch.time, x->times = &d->pdsch.times, d->pdsch.times = 0; break;
	case NR_T_U_TIMES: x->time = d->pusch.time, x->times = &d->pusch.times, d->pusch.times = 0; break;
	case NR_T_TIME: *x->times += *x->times < NR_TIMES, x->time[*x->times - 1].k = x->times == &d->pusch.times; break;	/* K0 0, K2 1 at 15 kHz */
	case NR_T_T_K: x->time[*x->times - 1].k = (uint8_t)v; break;
	case NR_T_T_TYPE: x->time[*x->times - 1].type_b = v; break;
	case NR_T_T_SLIV: sliv(&x->time[*x->times - 1], v); break;
	case NR_T_PDSCH:
		if (!v) pdsch_init(d);
		d->pdsch.id = -1, d->pdsch.interleaver = d->pdsch.rate_groups = d->pdsch.mcs_table = 0, d->pdsch.words = 1;	/* no "keep the old one": absent means the default */
		break;
	case NR_T_D_ID: d->pdsch.id = (int16_t)v; break;
	case NR_T_D_INTERLEAVER: d->pdsch.interleaver = (uint8_t)(2 + 2 * v); break;
	case NR_T_D_ALLOCATION: d->pdsch.allocation = (uint8_t)v; break;
	case NR_T_D_RATE: d->pdsch.rate_groups++; break;
	case NR_T_D_MCS: d->pdsch.mcs_table = (uint8_t)(v + 1); break;
	case NR_T_D_WORDS: d->pdsch.words = (uint8_t)(v + 1); break;
	case NR_T_D_BUNDLING: d->pdsch.bundle_dynamic = v, d->pdsch.bundle = 2; break;
	case NR_T_D_BUNDLE: d->pdsch.bundle = v ? 0 : 4; break;
	case NR_T_D_ZP: x->zp = true; break;
	case NR_T_D_ZP_ID: if (x->zp) d->pdsch.zp_sets |= (uint16_t)(1U << v); x->zp = false; break;
	case NR_T_PDSCH_CELL: if (!v) d->pdsch.cbg = 0; break;
	case NR_T_D_CBG: d->pdsch.cbg = (uint8_t)(2 * v + 2); break;
	case NR_T_D_CBG_FLUSH: d->pdsch.cbg_flush = v; break;
	case NR_T_PUSCH: if (!v) pusch_init(d); d->pusch.id = d->pusch.tx = d->pusch.dft = -1, d->pusch.hopping = false, d->pusch.mcs_table = 0; break;
	case NR_T_U_ID: d->pusch.id = (int16_t)v; break;
	case NR_T_U_TX: d->pusch.tx = (int8_t)v; break;
	case NR_T_U_HOPPING: d->pusch.hopping = true; break;
	case NR_T_U_ALLOCATION: d->pusch.allocation = (uint8_t)v; break;
	case NR_T_U_DFT: d->pusch.dft = !v; break;
	case NR_T_U_RANK: d->pusch.rank = (uint8_t)(v + 1); break;
	case NR_T_U_MCS: d->pusch.mcs_table = (uint8_t)(v + 1); break;
	case NR_T_U_BETA: d->pusch.beta_dynamic = !v, memcpy(d->pusch.beta, usual_beta, 7); break;
	case NR_T_U_BETA0: case NR_T_U_BETA1: case NR_T_U_BETA2: case NR_T_U_BETA3: case NR_T_U_BETA4: case NR_T_U_BETA5: case NR_T_U_BETA6: d->pusch.beta[tag - NR_T_U_BETA0] = (uint8_t)v; break;
	case NR_T_PUSCH_CELL: if (!v) d->pusch.cbg = 0; break;
	case NR_T_U_CBG: d->pusch.cbg = (uint8_t)(2 * v + 2); break;
	case NR_T_PUCCH: if (!v) d->pucchs = d->set0 = d->k1s = 0, d->sr.every = 0; break;
	case NR_T_P_GONE: GONE(pucch, pucchs, v); break;
	case NR_T_P_SET: x->pucch_set = (uint8_t)v; if (!v) d->set0 = 0; break;
	case NR_T_P_SET_ONE: if (!x->pucch_set && d->set0 < 8) d->set[d->set0++] = (uint8_t)v; break;
	case NR_T_P_ID: ENTRY(x->p, pucch, pucchs, v); break;
	case NR_T_P_BLOCK: x->p->prb = x->p->prb2 = (uint16_t)v; break;
	case NR_T_P_HOP: x->p->hop = true; break;
	case NR_T_P_BLOCK2: x->p->prb2 = (uint16_t)v; break;
	case NR_T_P_FORMAT: x->p->format = (uint8_t)v; break;
	case NR_T_P_SHIFT: x->p->shift = (uint8_t)v; break;
	case NR_T_P_SYMBOLS0: x->p->symbols = (uint8_t)(v + 1); break;
	case NR_T_P_SYMBOLS1: x->p->symbols = (uint8_t)(v + 4); break;
	case NR_T_P_START: x->p->start = (uint8_t)v; break;
	case NR_T_P_OCC: x->p->occ = (uint8_t)v; break;
	case NR_T_SR_GONE: d->sr.every = 0; break;
	case NR_T_SR: x->requests++; break;	/* the first one counts */
	case NR_T_SR_EVERY: if (x->requests == 1) d->sr.every = every[v < 15 ? v : 14]; break;
	case NR_T_SR_OFFSET: if (x->requests == 1) d->sr.offset = (uint16_t)v; break;
	case NR_T_SR_RESOURCE: if (x->requests == 1) d->sr.resource = (uint8_t)v; break;
	case NR_T_K1: d->k1s = 0; break;
	case NR_T_K1_ONE: d->k1[d->k1s++ & 7] = (uint8_t)v; break;
	case NR_T_SRS: if (!v) d->pusch.srs = d->pusch.srs_ports = 0; break;
	case NR_T_SRS_SET: x->srs = 0; break;
	case NR_T_SRS_ONE: x->srs++; break;
	case NR_T_SRS_USAGE: if (v == 1 || v == 2) d->pusch.srs = x->srs; break;
	case NR_T_SRS_PORTS: if (1U << v > d->pusch.srs_ports) d->pusch.srs_ports = (uint8_t)(1U << v); break;
	case NR_T_CSI_REQUEST: d->csi_request = (uint8_t)v; break;
	default: break;
	}
}

int nr_rrc_ded(const uint8_t *msg, const struct nr_rrc *r, struct nr_ded *d)
{
	struct dedicated x = {.d = d};
	struct walk w = {.in = {.bytes = msg, .bits = r->group_bit + 8U * r->group_size, .pos = r->group_bit}, .ded = &x, .hit = ded_hit};
	to_others(&x);
	if (r->group_size) (void)describe(&w, nr_asn + NR_ASN_CELL_GROUP - described, 0);
	return w.in.truncated ? -EBADMSG : 0;
}

/* SIB1 */
static void sib1_hit(struct walk *w, unsigned tag, unsigned v)
{
	static const uint8_t window[8] = {1, 2, 4, 8, 10, 20, 40, 80};
	struct sib1_walk *x = w->sib1;
	struct nr_sib1 *s = x->s;
	const bool first = x->nets == 1 && s->networks == 1;	/* the first network is ours */
	switch (tag) {
	case NR_T_SIB_NET: x->nets++; break;
	case NR_T_SIB_PLMN: if (!s->networks++) s->mcc = -1; break;
	case NR_T_SIB_MCC: if (first) s->mcc = 10 * (s->mcc < 0 ? 0 : s->mcc) + (int)v; break;
	case NR_T_SIB_MNC: if (first) s->mnc_digits = (int)v; break;
	case NR_T_SIB_DIGIT: if (first) s->mnc = 10 * s->mnc + (int)v; break;
	case NR_T_SIB_TAC: if (x->nets == 1) s->tac = v; break;
	case NR_T_SIB_RESERVED: if (x->nets == 1) s->reserved = !v; break;
	case NR_T_SIB_DOWN: x->bwp = &s->down, x->carrier = &s->carrier, x->prbs = &s->carrier_prbs; break;
	case NR_T_SIB_UP: x->bwp = &s->up, x->carrier = &s->up_carrier, x->prbs = &s->up_prbs; break;
	case NR_T_SIB_POINT_A: s->point_a = (int)v; break;
	case NR_T_SIB_UP_ARFCN: s->up_arfcn = v; break;
	case NR_T_SIB_CARRIER: x->offset = (int)v; break;
	case NR_T_SIB_SCS: x->ours = !v; if (!v) *x->carrier = x->offset; break;	/* 15 kHz */
	case NR_T_SIB_WIDTH: if (x->ours) *x->prbs = (int)v + 1; break;
	case NR_T_SIB_PLACE: x->bwp->prb = (int)v % 275, x->bwp->prbs = (int)v / 275 + 1; if (x->bwp->prb + x->bwp->prbs > 275) x->bwp->prb = 274 - x->bwp->prb, x->bwp->prbs = 277 - x->bwp->prbs; break;
	case NR_T_SIB_BWP_SCS: x->bwp->scs = (int)v; break;
	case NR_T_SPACE: x->space[++x->spaces & 3] = (uint8_t)v, x->coreset &= ~(1U << (x->spaces & 3)); break;
	case NR_T_S_CORESET: if (v) x->coreset |= 1U << (x->spaces & 3); break;
	case NR_T_S_TYPE: x->bad |= v != 0; break;	/* a space of SIB1 is common */
	case NR_T_SIB_PDCCH: s->ra_coreset0 = v; break;
	case NR_T_SIB_RA_SPACE: s->ra_coreset0 = !v; for (unsigned i = 0; i < 4; i++) if (v && x->space[i] == v) s->ra_coreset0 = !(x->coreset >> i & 1); break;
	case NR_T_SIB_DTIMES: x->next = s->pdsch, s->npdsch = (int)v; break;
	case NR_T_SIB_UTIMES: x->next = s->pusch, s->npusch = (int)v; break;
	case NR_T_TIME: x->time = x->next++, x->time->k = 0xff; break;
	case NR_T_T_K: x->time->k = (uint8_t)v; break;
	case NR_T_T_TYPE: x->time->type_b = (uint8_t)v; break;
	case NR_T_T_SLIV: sliv(x->time, v); break;
	case NR_T_SIB_PRACH: s->prach_index = (int)v, s->preambles = 64; break;
	case NR_T_SIB_PRACH_START: s->prach_start = (int)v; break;
	case NR_T_SIB_ZONE: s->prach_zone = (int)v; break;
	case NR_T_SIB_WINDOW: s->ra_window_slots = window[v]; break;
	case NR_T_SIB_PREAMBLES: s->preambles = (int)v + 1; break;
	case NR_T_SIB_CB: if (4 * ((int)v + 1) < s->preambles) s->preambles = 4 * ((int)v + 1); break;
	case NR_T_SIB_CONTENTION: s->contention_sf = 8 * ((int)v + 1); break;
	case NR_T_SIB_ROOT: s->prach_root = (int)v; break;
	case NR_T_SIB_DFT: s->transform_precoding = true; break;
	case NR_T_SIB_PUCCH: s->pucch_set = (int)v; break;
	case NR_T_SIB_HOPPING: s->pucch_hopping = (int)v, s->pucch_hopping_id = -1; break;
	case NR_T_SIB_HOP_ID: s->pucch_hopping_id = (int)v; break;
	/* What this phone cannot do: a second control region, other bands' and duplex' carriers, several occasions at a time, short preambles, restricted sets */
	case NR_T_SIB_SSBS: x->bad |= v != 3; break;
	case NR_T_SIB_FDM: case NR_T_SIB_SHORT: x->bad |= v != 0; break;
	case NR_T_SIB_BAD: x->bad = true; break;
	default: break;
	}
}

int nr_sib1_parse(const uint8_t *data, size_t bytes, struct nr_sib1 *s)
{
	struct sib1_walk x = {.s = s};
	struct walk w = {.in = {.bytes = data, .bits = 8 * bytes}, .sib1 = &x, .hit = sib1_hit};
	memset(s, 0, sizeof(*s));
	if (rrc_read(&w.in, 2) != 1) return -1;	/* c1, SIB1 */
	(void)describe(&w, nr_asn + NR_ASN_SIB1 - described, 0);
	return x.bad || !s->down.prbs || w.in.truncated ? -1 : 0;
}

/* Writer */
struct out { uint8_t *to; size_t pos, bits; };

static struct out start(uint8_t *to, size_t capacity)
{
	memset(to, 0, capacity);
	return (struct out){to, 0, 8 * capacity};
}

static void put(struct out *o, unsigned value, unsigned bits)
{
	if (o->pos + bits <= o->bits) write_bits(o->to, &o->pos, value, bits);
	else o->bits = 0;
}

static void put_all(struct out *o, const uint8_t (*t)[2], size_t n)
{
	for (; n; n--, t++) put(o, (*t)[0], (*t)[1]);
}
#define PUT(o, t) put_all(o, t, sizeof(t) / sizeof(t[0]))

static void put_octets(struct out *o, const uint8_t *from, size_t size)
{
	if (size < 0x80) put(o, (unsigned)size, 8);
	else put(o, 0x8000U | (unsigned)size, 16);
	while (size--) put(o, *from++, 8);
}

static int done(const struct out *o) { return o->bits ? (int)(o->pos + 7) / 8 : -ENOSPC; }

int nr_rrc_setup_request(bool by_tmsi, uint64_t identity39, unsigned cause, uint8_t out[6])
{
	struct out o = start(out, 6);
	put(&o, !by_tmsi, 1 + 2 + 1);	/* c1, rrcSetupRequest; the choice of the identity */
	put(&o, (unsigned)(identity39 >> 32) & 0x7f, 7);
	put(&o, (unsigned)identity39, 32);
	put(&o, cause << 1, 5);
	return done(&o);
}

/* RLC-Config am, for a slow cell: 12 bit numbers, t-PollRetransmit 200 ms, no poll but the last piece's, 32 tries; t-Reassembly 0 (blocks come
 * in order), t-StatusProhibit 10 ms. {value, bits} */
#define RLC_AM {0, 1 + 2}, {2, 2}, {39, 6}, {23, 5}, {43, 6}, {7, 3}, {2, 2}, {0, 5}, {2, 6}
/* RLC-BearerConfig: a signalling bearer's, its logical channel's settings follow, with a scheduling request (identity 0). */
#define BEARER_SRB(id) {0, 1}, {0xb, 4}, {(id) - 1, 5}, {(id) - 1, 1 + 2}, RLC_AM

static void channel(struct out *o, unsigned priority)
{
	const uint8_t lc[][2] = {{1, 1 + 1}, {3, 1 + 6}, {(uint8_t)(priority - 1), 4}, {15, 4}, {0, 4}, {0, 3}, {0, 3}, {0, 2}};	/* no limit; group 0 for all */
	PUT(o, lc);
}

/* The cell's own numbers for a connected phone; group: its control region's first six blocks, shift: its scheduling request's place. */
static void put_own(struct out *o, unsigned group, unsigned shift)
{
	static const uint8_t before[][2] = {
		/* mac-CellGroupConfig: scheduling request (64 tries), buffer reports (every 10 ms, again after 80), one timing group that holds for ever */
		{0, 1}, {0xe, 5}, {2, 2}, {0, 3}, {0, 1 + 3}, {4, 3}, {0, 1 + 1}, {2, 4}, {3, 4}, {1, 2}, {0, 2 + 1 + 2}, {7, 3}, {0, 1},
		{0, 1}, {0, 8}, {1, 1},			/* physicalCellGroupConfig: dynamic codebook */
		/* spCellConfig: T310 1000 ms, N310 10, N311 1; spCellConfigDedicated */
		{0, 1}, {5, 5}, {1, 1}, {0, 1}, {5, 4}, {6, 3}, {0, 3}, {0, 1}, {0x49, 8}, {0, 8}, {0, 1}, {0, 1}, {0xc, 4},
		{1, 1}, {0, 1}, {0xa0, 8}, {0, 2},	/* pdcch-Config: one control region: */
		{0, 1 + 2}, {0, 1 + 1}, {1, 4},		/* number 1; its blocks follow */
	};
	static const uint8_t middle[][2] = {
		{0, 2}, {1, 1}, {0, 1},			/* one symbol, not interleaved */
		{0, 4}, {6, 3}, {7, 3}, {2, 6}, {1, 4}, {0, 4},	/* one search space: number 2, region 1, every slot, */
		{0x80, 8}, {0, 6}, {0, 9}, {1, 3}, {0, 3}, {1, 1}, {0, 1 + 1},	/* symbol 0, one place of 8 CCEs, own, DCI 0_0 and 1_0 */
		{1, 1}, {0, 1}, {0, 8}, {0, 5}, {1, 1}, {0, 7}, {1, 2}, {0, 1}, {0, 1}, {0, 1 + 1},	/* pdsch-Config: allocation type 1 */
		{0, 3}, {0, 1}, {0x24, 6}, {0, 1}, {0x18, 5},	/* active: the initial bandwidth part; uplinkConfig */
		{1, 1}, {0, 1}, {0xa8, 8}, {0x40, 7}, {0, 5}, {0, 5}, {0, 7}, {1, 7},	/* pucch-Config: set 0 is resource 0; two resources, */
		{0, 2}, {0, 7}, {0, 8}, {0, 1}, {1, 3}, {0, 4}, {0, 4}, {10, 4}, {0, 3},	/* both format 1, block 0, symbols 10 to 13: the answer, shift 0 */
		{0, 2}, {1, 7}, {0, 8}, {0, 1}, {1, 3},	/* the request; its shift follows */
	};
	static const uint8_t after[][2] = {
		{0, 4}, {10, 4}, {0, 3}, {0x40, 7},
		{0, 3}, {3, 2}, {0, 6}, {7, 4}, {1, 4}, {1, 7},	/* the request every 10 slots, in slot 1, on resource 1 */
		{1, 1}, {0, 1}, {0, 8}, {0, 8}, {0, 1}, {1, 2}, {0, 3}, {0, 2},	/* pusch-Config: allocation type 1; active: the initial one; timing group 0 */
	};
	PUT(o, before);
	for (unsigned k = 0; k < 45; k++) put(o, k >= group && k < group + 8, 1);
	PUT(o, middle);
	put(o, shift, 4);
	PUT(o, after);
}

int nr_rrc_setup(unsigned transaction, unsigned group, unsigned shift, uint8_t *out, size_t capacity)
{
	static const uint8_t bearer[][2] = {{0, 2}, {0, 5}, BEARER_SRB(1)};	/* CellGroupConfig: cell group 0, one bearer */
	static const uint8_t radio[][2] = {{0, 2}, {0, 1}, {0x10, 5}, {0, 1}, {0, 1 + 3}, {0, 2}};	/* RRCSetup-IEs; one SRB: 1 */
	uint8_t inner[72];
	struct out in = start(inner, sizeof(inner)), o = start(out, capacity);
	put(&in, 0, 1), put(&in, 0x5c, 7);
	PUT(&in, bearer);
	channel(&in, 1);
	put_own(&in, group, shift);
	put(&o, 1, 1 + 2);
	put(&o, transaction, 2);
	put(&o, 0, 1);
	PUT(&o, radio);
	put_octets(&o, inner, (size_t)done(&in));
	return done(&o);
}

int nr_rrc_setup_complete(unsigned transaction, unsigned network, const uint8_t *nas, size_t size, int tmsi_part2, uint8_t *out, size_t capacity)
{
	struct out o = start(out, capacity);
	put(&o, NR_RRC_SETUP_COMPLETE - NR_UL_DCCH, 5);
	put(&o, transaction, 2);
	put(&o, 0, 1 + 3);			/* no AMF, GUAMI type, slices */
	put(&o, tmsi_part2 < 0 ? 0 : 4, 3);
	put(&o, network, 4);			/* of SIB1's; 0: the first */
	put_octets(&o, nas, size);
	if (tmsi_part2 >= 0) put(&o, 0x200U | (unsigned)tmsi_part2, 10);
	return done(&o);
}

int nr_rrc_security_command(unsigned transaction, unsigned nea, uint8_t *out, size_t capacity)
{
	struct out o = start(out, capacity);
	put(&o, NR_RRC_SECURITY_COMMAND, 5);
	put(&o, transaction, 2);
	put(&o, 1, 1 + 2 + 1 + 1 + 1);		/* no extension; the integrity algorithm is there */
	put(&o, nea, 1 + 3);
	put(&o, 2, 1 + 3);			/* NIA2 */
	return done(&o);
}

int nr_rrc_paging(uint64_t tmsi, uint8_t *out, size_t capacity)
{
	struct out o = start(out, capacity);
	put(&o, 4, 2 + 3);			/* one record: */
	put(&o, 0, 5 + 2 + 2);			/* a 5G-S-TMSI */
	put(&o, (unsigned)(tmsi >> 32), 16), put(&o, (unsigned)(tmsi >> 16) & 0xffff, 16), put(&o, (unsigned)tmsi & 0xffff, 16);
	return done(&o);
}

int nr_rrc_simple(enum nr_rrc_kind kind, unsigned transaction, uint8_t *out, size_t capacity)
{
	struct out o = start(out, capacity);
	put(&o, kind & 15, 5);
	put(&o, transaction, 2);
	put(&o, 0, kind == NR_RRC_RELEASE ? 1 + 6 : 1 + 2);
	return done(&o);
}

int nr_rrc_information(bool uplink, unsigned transaction, const uint8_t *nas, size_t size, uint8_t *out, size_t capacity)
{
	struct out o = start(out, capacity);
	put(&o, uplink ? NR_RRC_UL_INFORMATION - NR_UL_DCCH : NR_RRC_DL_INFORMATION, 5);
	if (!uplink) put(&o, transaction, 2);
	put(&o, 4, 1 + 3);
	put_octets(&o, nas, size);
	return done(&o);
}

int nr_rrc_reconfiguration(unsigned transaction, const struct nr_bearers *add, const uint8_t *nas, size_t size, uint8_t *out, size_t capacity)
{
	static const uint8_t srb2[][2] = {BEARER_SRB(2)};
	static const uint8_t with[][2] = {RLC_AM}, without[][2] = {{1, 1 + 2}, {3, 2}, {3, 2}, {30, 5}};	/* 12 bits both ways, t-Reassembly 200 ms */
	static const uint8_t drb[][2] = {{0, 1}, {9, 4}, {1, 1}, {0, 1}, {2, 2}};	/* sdap-Config, pdcp-Config; flows to add; the session follows */
	static const uint8_t sdap[][2] = {{1, 1}, {0, 1}, {1, 1}, {0, 6}, {1, 6}};	/* header down absent, up present, the default bearer, flow 1 */
	static const uint8_t pdcp[][2] = {{0, 1}, {4, 3}, {0x38, 6}, {15, 4}, {0, 1}, {0, 1}, {0, 1 + 2}};	/* never discard, 12 bits, no ROHC */
	const unsigned drbs = (add->session[0] != 0) + (add->session[1] != 0);
	uint8_t inner[72];
	struct out in = start(inner, sizeof(inner)), o = start(out, capacity);
	put(&in, 0x40, 1 + 7), put(&in, 0, 2), put(&in, add->srb2 + drbs - 1, 5);	/* the bearers' lower half */
	if (add->srb2) PUT(&in, srb2), channel(&in, 3);
	put(&o, NR_RRC_RECONFIGURATION, 5);
	put(&o, transaction, 2);
	put(&o, 0, 1);
	put(&o, 0x11, 5), put(&o, 0, 1), put(&o, add->srb2 ? 0x14 : 4, 5);	/* radioBearerConfig and more; SRBs and DRBs to add */
	if (add->srb2) put(&o, 0, 1), put(&o, 0, 1 + 3), put(&o, 1, 2);
	put(&o, drbs - 1, 5);
	for (unsigned i = 0; i < 2; i++) {
		if (!add->session[i]) continue;
		put(&in, 0, 1), put(&in, 0xb, 4), put(&in, NR_DRB_LCID - 1 + i, 5), put(&in, 1, 1), put(&in, i, 5);
		if (add->um && !i) PUT(&in, without);
		else PUT(&in, with);
		channel(&in, i ? 4 : 13);
		PUT(&o, drb);
		put(&o, add->session[i], 8);
		PUT(&o, sdap);
		put(&o, i, 5);
		PUT(&o, pdcp);
	}
	put(&o, size ? 0xa0 : 0x80, 8);		/* masterCellGroup, dedicatedNAS-MessageList */
	put_octets(&o, inner, (size_t)done(&in));
	if (size) put(&o, 0, 5), put_octets(&o, nas, size);	/* one message */
	return done(&o);
}

int nr_rrc_capability(unsigned transaction, unsigned rats, unsigned band, uint8_t *out, size_t capacity)
{
	static const uint8_t cap[][2] = {
		{4, 3}, {0, 8}, {0, 4},			/* RLC parameters, nothing else; Release 15 */
		{0, 1}, {4, 6}, {0, 8}, {0, 2 + 4},	/* PDCP: short numbers, no ROHC */
		{0, 1}, {4, 3},				/* RLC: AM with short numbers */
		{0, 5}, {0, 1 + 2}, {0, 8}, {0, 2},	/* PHY nothing; one band */
		{0, 8}, {0, 7},
	};
	uint8_t inner[16];
	struct out in = start(inner, sizeof(inner)), o = start(out, capacity);
	PUT(&in, cap);
	put(&in, band - 1, 10);
	put(&o, NR_RRC_CAPABILITY - NR_UL_DCCH, 5);
	put(&o, transaction, 2);
	put(&o, 4, 1 + 3);
	put(&o, rats & 1, 4);			/* 0 to 8 containers */
	if (rats & 1) put(&o, 0, 1 + 2), put_octets(&o, inner, (size_t)done(&in));	/* nr */
	return done(&o);
}
