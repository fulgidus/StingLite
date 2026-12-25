// SPDX-License-Identifier: AGPL-3.0-or-later
/* C-RNTI downlink: DCI 1A / DCI 2 search and the single-codeword PDSCH (TM2/TM4) on the 10 MHz cell.
 * #included at the end of dl_rar.c to share its static helpers; not a translation unit. */
#ifndef DL_RAR_INTERNAL
#error "dl_crnti.c is compiled as part of dl_rar.c"
#endif

enum {
	crnti_1a_bits = CELL_DCI_1A_BITS + 16,
	/* 50 PRB, 2 ports, FDD: 1 + 17 + 2 + 3 + 1 + 2 x 8 + 3 = 43 (not an ambiguous size, 36.212 5.3.3.1.5). */
	crnti_2_payload = 1 + 17 + 2 + 3 + 1 + 2 * 8 + 3,
	crnti_2_bits = crnti_2_payload + 16,
	crnti_max_locations = 16 + 6,
	crnti_store_offset = 12 * 1024, /* CPU1 FFT grid (8 KB) + Viterbi traces */
	crnti_crs_store = 3 * 2 * NCRS, /* REs k = 3j + PCI % 3 of symbols 4, 7, 11 */
};
_Static_assert((int)crnti_1a_bits == (int)dci_bits, "1A shares the existing 43-bit PDCCH path");
_Static_assert(crnti_2_payload == 43, "DCI 2 size for 50 PRB and 2 ports");
_Static_assert(NFFT * sizeof(cplxf) + 2 * 3 * crnti_2_bits * sizeof(uint64_t) <= crnti_store_offset,
	       "workspace prefix");

/* Inverse of the second (0x4f) and first (0x6d) generator modulo x^59 + 1, in the
 * representation of pdcch_exact_codeword(). */
#define CRNTI_INV_4F_59 0x7c5df8bbf177e2eULL
#define CRNTI_INV_6D_59 0x5e62a7e83848d96ULL

static uint64_t crnti_circular(uint64_t word, uint64_t taps, unsigned n)
{
	const uint64_t mask = (1ULL << n) - 1;
	uint64_t result = 0;
	while (taps != 0) {
		unsigned shift = (unsigned)__builtin_ctzll(taps);
		result ^= shift ? (word << shift) | (word >> (n - shift)) : word;
		taps &= taps - 1;
	}
	return result & mask;
}

static void crnti_rate_map(uint8_t *map, int nbits)
{
	int rows = (nbits + 31) / 32, dummies = rows * 32 - nbits, used = 0;
	for (int stream = 0; stream < 3; stream++) {
		for (int col = 0; col < 32; col++) {
			for (int row = 0; row < rows; row++) {
				int bit = row * 32 + CONV_PERM[col] - dummies;
				if (bit >= 0) map[used++] = (uint8_t)(3 * bit + stream);
			}
		}
	}
}

/* DCI 2 (59 coded-word bits): the same hard checks and Viterbi as the 43-bit path. */
static bool dci2_candidate(const float *candidate, int aggregation, const uint8_t *map,
			   uint16_t rnti, uint8_t bits[crnti_2_bits], bool exact_only,
			   uint64_t *trace, const volatile bool *stop)
{
	enum { n = crnti_2_bits, coded = 3 * crnti_2_bits };
	float llr[coded] = {0};
	int index = 0;
	for (int i = 0; i < aggregation * 72; i++) {
		llr[map[index]] += candidate[i];
		if (++index == coded) index = 0;
	}
	uint64_t decoded;
	bool exact = true;
	if (aggregation == 1) {
		uint64_t first = 0;
		for (unsigned i = 0; i < n; i++) first |= (uint64_t)(candidate[i] < 0.0f) << (map[i] / 3U);
		decoded = crnti_circular(first, CRNTI_INV_6D_59, n);
		uint64_t second = crnti_circular(decoded, 0x4fU, n);
		for (unsigned i = n; i < 72 && exact; i++) {
			exact = ((second >> (map[i] / 3U)) & 1U) == (candidate[i] < 0.0f);
		}
	} else {
		uint64_t streams[3] = {0};
		for (unsigned i = 0; i < n; i++) {
			for (unsigned s = 0; s < 3; s++) streams[s] |= (uint64_t)(llr[3 * i + s] < 0.0f) << i;
		}
		decoded = crnti_circular(streams[1], CRNTI_INV_4F_59, n);
		exact = crnti_circular(decoded, 0x6dU, n) == streams[0] &&
			crnti_circular(decoded, 0x57U, n) == streams[2];
	}
	if (exact) {
		for (unsigned i = 0; i < n; i++) bits[i] = (decoded >> i) & 1U;
	} else {
		if (exact_only) return false;
		if (!tb_viterbi(llr, n, bits, trace, true, stop)) return false;
	}
	unsigned expected = dl_crc16(bits, crnti_2_payload);
	return (expected ^ dci_field(bits + crnti_2_payload, 16)) == rnti;
}

static int crnti_transport_block(struct esp_sdr_dl_assignment *a)
{
	if (a->nprb == 0) return 0;
	srsran_mod_t mod = srsran_ra_dl_mod_from_mcs(a->mcs, false);
	a->modulation = mod == SRSRAN_MOD_QPSK ? 2 : mod == SRSRAN_MOD_16QAM ? 4 : 6;
	/* MCS 29-31 reuse the TBS of the earlier transmission. */
	int index = srsran_ra_tbs_idx_from_mcs(a->mcs, false, false);
	if (a->mcs >= 29 || index < 0) return -ENOTSUP;
	int tbs = srsran_ra_tbs_from_idx((uint32_t)index, a->nprb);
	if (tbs <= 0) return 0;
	a->tbs = (uint16_t)tbs;
	return a->modulation == 6 ? -ENOTSUP : 1;
}

static void crnti_set_prbs(struct esp_sdr_dl_assignment *a, uint64_t mask)
{
	a->prb_mask = mask;
	a->nprb = (uint8_t)__builtin_popcountll(mask);
}

/* 1 a supported PDSCH assignment, 0 anything else past the CRC, -ENOTSUP valid but unsupported. */
static int crnti_parse_1a(const uint8_t *b, struct esp_sdr_dl_assignment *a)
{
	unsigned riv = dci_field(b + 2, 11);
	if (b[0] != 1 || (b[1] == 0 && riv == 0x7ff)) return 0;
	*a = (struct esp_sdr_dl_assignment){
		.format = ESP_SDR_DL_DCI_1A, .mcs = dci_field(b + 13, 5),
		.harq_pid = dci_field(b + 18, 3), .ndi = b[21], .rv = dci_field(b + 22, 2),
		.tpc = dci_field(b + 24, 2),
	};
	if (b[1]) return -ENOTSUP; /* distributed VRBs */
	uint32_t rb, length;
	if (riv_to_rb(riv, 50, &rb, &length) != 0 || length == 0 || rb + length > 50) return 0;
	crnti_set_prbs(a, ((1ULL << length) - 1ULL) << rb);
	return crnti_transport_block(a);
}

static uint64_t crnti_type0(unsigned bitmap)
{
	uint64_t mask = 0;
	for (unsigned rbg = 0; rbg < 17; rbg++) {
		if (bitmap & (1U << (16 - rbg))) mask |= 7ULL << (3 * rbg);
	}
	return mask & ((1ULL << 50) - 1);
}

/* 36.213 7.1.6.2 for 50 PRB: P = 3, 14-bit map, subsets of 18, 17 and 15 PRBs. */
static uint64_t crnti_type1(unsigned field)
{
	static const uint8_t subset_size[3] = {18, 17, 15};
	unsigned subset = field >> 15, shift = (field >> 14) & 1U, bitmap = field & 0x3fffU;
	if (subset >= 3) return 0;
	unsigned delta = shift ? subset_size[subset] - 14U : 0U;
	uint64_t mask = 0;
	for (unsigned i = 0; i < 14; i++) {
		if (!(bitmap & (1U << (13 - i)))) continue;
		unsigned prb = ((i + delta) / 3) * 9 + subset * 3 + (i + delta) % 3;
		if (prb >= 50) return 0;
		mask |= 1ULL << prb;
	}
	return mask;
}

static int crnti_parse_2(const uint8_t *b, struct esp_sdr_dl_assignment *a)
{
	unsigned mcs[2] = {dci_field(b + 24, 5), dci_field(b + 32, 5)};
	unsigned rv[2] = {dci_field(b + 30, 2), dci_field(b + 38, 2)};
	bool enabled[2] = {!(mcs[0] == 0 && rv[0] == 1), !(mcs[1] == 0 && rv[1] == 1)};
	unsigned field = dci_field(b + 1, 17), precoding = dci_field(b + 40, 3);
	uint64_t mask = b[0] ? crnti_type1(field) : crnti_type0(field);
	if ((!enabled[0] && !enabled[1]) || mask == 0 || precoding == 7) return 0;
	unsigned tb = enabled[0] ? 0 : 1;
	*a = (struct esp_sdr_dl_assignment){
		.format = ESP_SDR_DL_DCI_2, .tpc = dci_field(b + 18, 2),
		.harq_pid = dci_field(b + 20, 3), .tb = tb, .mcs = mcs[tb],
		.ndi = b[tb ? 37 : 29], .rv = rv[tb], .precoding = precoding,
	};
	crnti_set_prbs(a, mask);
	int status = crnti_transport_block(a);
	/* Two codewords (rank 2) and PMI-from-PUSCH precoding are not supported. */
	if (status == 1 && ((enabled[0] && enabled[1]) || precoding > 4)) status = -ENOTSUP;
	return status;
}

struct crnti_location {
	uint8_t cce, aggregation, formats; /* bit 0: 1A size, bit 1: DCI 2 size */
	float score;
};

struct crnti_result {
	struct esp_sdr_dl_assignment info;
	int status;
	bool valid;
};

struct crnti_search {
	const float *soft;
	uint8_t map1a[3 * crnti_1a_bits], map2[3 * crnti_2_bits];
	uint16_t rnti;
	struct { uint8_t location, format; } items[2 * crnti_max_locations];
	unsigned count, nloc;
	struct crnti_location locations[crnti_max_locations];
	uint64_t *trace[2];
	volatile bool found;
	struct crnti_result result[2];
};

static unsigned crnti_locations(const float *soft, const float *energy, int ncce, uint32_t y,
				struct crnti_location *out)
{
	static const uint8_t candidates[4] = {6, 6, 2, 2};
	unsigned count = 0;
	for (int level = 0; level < 4; level++) {
		const int aggregation = 1 << level, groups = ncce / aggregation;
		if (groups == 0) continue;
		uint64_t specific = 0, common = 0;
		for (unsigned m = 0; m < candidates[level]; m++) specific |= 1ULL << ((y + m) % (unsigned)groups);
		if (level >= 2) common = (1ULL << ((ncce < 16 ? ncce : 16) / aggregation)) - 1ULL;
		for (int group = 0; group < groups; group++) {
			uint8_t formats = (specific >> group) & 1U ? 3 : (common >> group) & 1U ? 1 : 0;
			const int cce = group * aggregation;
			for (int i = 0; i < aggregation && formats; i++) {
				if (energy[cce + i] < 0.14f * 72.0f) formats = 0; /* empty CCE */
			}
			if (!formats) continue;
			/* A candidate whose rate-matching repetition does not correlate is not this size. */
			const float *candidate = soft + cce * 72;
			float best = 0.5f;
			for (int f = 0; f < 2; f++) {
				int coded = 3 * (f ? crnti_2_bits : crnti_1a_bits);
				int repeats = aggregation * 72 - coded;
				if (!(formats & (1U << f)) || repeats < 48) continue;
				float dot = 0.0f, power = 0.0f;
				for (int i = 0; i < repeats; i++) {
					dot += candidate[i] * candidate[i + coded];
					power += candidate[i] * candidate[i] + candidate[i + coded] * candidate[i + coded];
				}
				float score = power > 0.0f ? 2.0f * dot / power : 0.0f;
				if (score < 0.25f) formats &= (uint8_t)~(1U << f);
				else if (score > best) best = score;
			}
			if (formats) {
				out[count++] = (struct crnti_location){(uint8_t)cce, (uint8_t)aggregation,
								       formats, best};
			}
		}
	}
	return count;
}

static bool crnti_try(struct crnti_search *s, unsigned item, bool exact_only, int core)
{
	const struct crnti_location *where = &s->locations[s->items[item].location];
	const float *candidate = s->soft + 72 * where->cce;
	uint8_t bits[crnti_2_bits];
	bool dci2 = s->items[item].format == ESP_SDR_DL_DCI_2;
	bool hit = dci2 ? dci2_candidate(candidate, where->aggregation, s->map2, s->rnti, bits,
					 exact_only, s->trace[core], &s->found) :
			  pdcch_candidate(candidate, where->aggregation, s->map1a, s->rnti, bits,
					  exact_only, &s->found);
	if (!hit) return false;
	struct crnti_result *r = &s->result[core];
	r->status = dci2 ? crnti_parse_2(bits, &r->info) : crnti_parse_1a(bits, &r->info);
	if (r->status == 0) return false; /* DCI 0 or no PDSCH: keep searching */
	r->info.cce = where->cce;
	r->info.aggregation = where->aggregation;
	r->valid = true;
	s->found = true;
	return true;
}

static int crnti_find(struct crnti_search *s, unsigned first, unsigned stride, int core)
{
	for (unsigned i = first; i < s->count && !s->found; i += stride) {
		if (crnti_try(s, i, false, core)) return 1;
	}
	return 0;
}

static void crnti_find_odd(void *arg)
{
	(void)crnti_find(arg, 1, 2, 1);
}

static void crnti_search_run(struct crnti_search *s)
{
	/* Candidate order: repetition-confirmed locations first, DCI 2 before 1A. */
	struct crnti_location *loc = s->locations;
	const unsigned nloc = s->nloc;
	for (unsigned i = 1; i < nloc; i++) {
		struct crnti_location key = loc[i];
		unsigned j = i;
		for (; j > 0 && loc[j - 1].score < key.score; j--) loc[j] = loc[j - 1];
		loc[j] = key;
	}
	s->count = 0;
	for (unsigned i = 0; i < nloc; i++) {
		for (int f = 1; f >= 0; f--) {
			if (loc[i].formats & (1U << f)) {
				s->items[s->count].location = (uint8_t)i;
				s->items[s->count++].format = f ? ESP_SDR_DL_DCI_2 : ESP_SDR_DL_DCI_1A;
			}
		}
	}
	for (unsigned i = 0; i < s->count; i++) {
		if (crnti_try(s, i, true, 0)) return;
	}
	if (s->count > 1 && sdr_phy_worker_start() == 0 &&
	    sdr_phy_worker_submit_if_idle(crnti_find_odd, s)) {
		(void)crnti_find(s, 0, 2, 0);
		sdr_phy_worker_join();
		return;
	}
	(void)crnti_find(s, 0, 1, 0);
}

struct crnti_pdsch {
	const uint32_t *words;
	int count, start, subframe, cfi;
	uint8_t prbs[50];
	int nprb, nsc;
	int16_t *store;     /* per data symbol (l - cfi): nsc int16 pairs */
	int16_t *crs;       /* symbols 4, 7, 11: 2 * NCRS int16 pairs */
	int first_symbol, end_symbol; /* captured data symbols [first, end) */
};

static int crnti_crs_slot(int symbol)
{
	return symbol == 4 ? 0 : symbol == 7 ? 1 : symbol == 11 ? 2 : -1;
}

/* The fixed-scale FFT output is int16 * 32 exactly; keep the int16. */
static void crnti_compact(const struct crnti_pdsch *p, const cplxf *grid, int symbol)
{
	int16_t *dst = p->store + 2 * p->nsc * (symbol - p->cfi);
	for (int j = 0; j < p->nprb; j++) {
		for (int sc = 0; sc < 12; sc++) {
			cplxf v = grid_at(grid, p->prbs[j] * 12 + sc);
			*dst++ = (int16_t)lrintf(crealf(v) * (1.0f / 32.0f));
			*dst++ = (int16_t)lrintf(cimagf(v) * (1.0f / 32.0f));
		}
	}
	int slot = crnti_crs_slot(symbol);
	if (slot >= 0) {
		int16_t *crs = p->crs + 2 * 2 * NCRS * slot;
		for (int j = 0; j < 2 * NCRS; j++) {
			cplxf v = grid_at(grid, 3 * j + PCI % 3);
			crs[2 * j] = (int16_t)lrintf(crealf(v) * (1.0f / 32.0f));
			crs[2 * j + 1] = (int16_t)lrintf(cimagf(v) * (1.0f / 32.0f));
		}
	}
}

struct crnti_fft_job {
	const struct crnti_pdsch *pdsch;
	cplxf *grid;
	int first, stride;
};

static void crnti_fft_symbols(void *arg)
{
	const struct crnti_fft_job *job = arg;
	const struct crnti_pdsch *p = job->pdsch;
	for (int l = job->first; l < p->end_symbol; l += job->stride) {
		demod_full_symbol(p->words, p->count, p->start, l, job->grid, true);
		crnti_compact(p, job->grid, l);
	}
}

/* Fast path (EXACT): int16 grids from demod_fast16. */
static inline int crnti_bin(int used_sc)
{
	return used_sc < 300 ? NFFT - 300 + used_sc : used_sc - 300 + 1;
}

static void crnti_compact16(const struct crnti_pdsch *p, const int16_t *grid, int symbol)
{
	int16_t *dst = p->store + 2 * p->nsc * (symbol - p->cfi);
	/* NUSED / 2 is a multiple of 12: no PRB straddles DC, its 12 bins are contiguous. */
	for (int j = 0; j < p->nprb; j++, dst += 24) {
		memcpy(dst, grid + 2 * crnti_bin(p->prbs[j] * 12), 24 * sizeof(int16_t));
	}
	int slot = crnti_crs_slot(symbol);
	if (slot >= 0) {
		int16_t *crs = p->crs + 2 * 2 * NCRS * slot;
		for (int j = 0; j < 2 * NCRS; j++) {
			const int16_t *bin = grid + 2 * crnti_bin(3 * j + PCI % 3);
			crs[2 * j] = bin[0];
			crs[2 * j + 1] = bin[1];
		}
	}
}

struct crnti_fft16_job {
	const struct crnti_pdsch *pdsch;
	int16_t *grid;
	int first, stride;
};

static void crnti_fft_symbols16(void *arg)
{
	const struct crnti_fft16_job *job = arg;
	const struct crnti_pdsch *p = job->pdsch;
	for (int l = job->first; l < p->end_symbol; l += job->stride) {
		demod_fast16(p->words, p->count, p->start, l, job->grid);
		crnti_compact16(p, job->grid, l);
	}
}

struct crnti_control16_job {
	const uint32_t *words;
	int count, start;
	int16_t *grid;
};

static void crnti_second_control16(void *arg)
{
	const struct crnti_control16_job *job = arg;
	demod_fast16(job->words, job->count, job->start, 1, job->grid);
}

static inline bool crnti_data_re(int subframe, int symbol, int k)
{
	if (pdsch_has_crs(symbol) && k % 3 == PCI % 3) return false;
	return !(pdsch_has_central_signals(subframe, symbol) && k >= 22 * 12 && k < 28 * 12);
}

static int crnti_coded_bits(const struct crnti_pdsch *p, int modulation)
{
	int elements = 0;
	for (int l = p->cfi; l < NSYM; l++) {
		for (int j = 0; j < p->nprb; j++) {
			for (int sc = 0; sc < 12; sc++) elements += crnti_data_re(p->subframe, l, p->prbs[j] * 12 + sc);
		}
	}
	return elements * modulation;
}

static cplxf crnti_grid_interp(const cplxf *g, int k)
{
	int offset = k - PCI % 3;
	if (offset <= 0) return g[0];
	int j = offset / 3;
	if (j >= 2 * NCRS - 1) return g[2 * NCRS - 1];
	float a = (float)(offset - 3 * j) * (1.0f / 3.0f);
	return g[j] + (g[j + 1] - g[j]) * a;
}

/* Per-port channel of every allocated subcarrier and the phase advance per symbol, from the CRS of symbols 0, 4,
 * 7, 11. Not inlined: its CRS table would add to the decoder's stack frame. */
static __attribute__((noinline)) int crnti_channel(const struct crnti_pdsch *p, const struct dl_control_crs *control,
			 cplxf *h0, cplxf *h1, float *omega)
{
	size_t mark = pusch_arena_mark();
	cplxf *grid = pusch_arena_alloc(sizeof(cplxf) * 2 * 2 * NCRS);
	uint8_t *hits = pusch_arena_alloc(2 * 2 * NCRS);
	cplxf *raw = pusch_arena_alloc(sizeof(cplxf) * 4 * 2 * NCRS);
	cplxf *ref = pusch_arena_alloc(sizeof(cplxf) * NCRS);
	float *scratch = pusch_arena_alloc(sizeof(float) * (2 * MAXPRB + 2 * NCRS + 8));
	if (!grid || !hits || !raw || !ref || !scratch) return -ENOMEM;
	static const int8_t symbols[4] = {0, 4, 7, 11};
	bool have[4] = {true, false, false, false};
	memcpy(raw, control->h0, sizeof(cplxf) * NCRS);
	memcpy(raw + NCRS, control->h1, sizeof(cplxf) * NCRS);
	for (int c = 1; c < 4; c++) {
		int l = symbols[c], lp = l % 7;
		if (l < p->first_symbol || l >= p->end_symbol) continue;
		have[c] = true;
		int kpos[NCRS];
		crs_ref(2 * p->subframe + l / 7, lp, lp ? 1 : 0, ref, kpos, scratch);
		const int16_t *crs = p->crs + 2 * 2 * NCRS * crnti_crs_slot(l);
		int shift0 = ((lp ? 3 : 0) + PCI % 6) % 6, shift1 = ((lp ? 0 : 3) + PCI % 6) % 6;
		for (int port = 0; port < 2; port++) {
			for (int i = 0; i < NCRS; i++) {
				int k = kpos[i] - shift0 + (port ? shift1 : shift0);
				int j = (k - PCI % 3) / 3;
				cplxf rx = CMPLXF(32.0f * crs[2 * j], 32.0f * crs[2 * j + 1]);
				raw[(2 * c + port) * NCRS + i] = rx * conjf(ref[i]);
			}
		}
	}
	/* Residual frequency offset: symbols 0->7 and 4->11 see the same subcarriers. */
	cplxf drift = 0;
	for (int c = 0; c < 2; c++) {
		if (!have[c] || !have[c + 2]) continue;
		for (int i = 0; i < 2 * NCRS; i++) drift += raw[2 * (c + 2) * NCRS + i] * conjf(raw[2 * c * NCRS + i]);
	}
	*omega = cabsf(drift) > 0.0f ? cargf(drift) / 7.0f : 0.0f;
	memset(grid, 0, sizeof(cplxf) * 2 * 2 * NCRS);
	memset(hits, 0, 2 * 2 * NCRS);
	for (int c = 0; c < 4; c++) {
		if (!have[c]) continue;
		int lp = symbols[c] % 7;
		cplxf derotate = cexpf(-I * *omega * (float)symbols[c]);
		for (int port = 0; port < 2; port++) {
			int shift = ((lp ? 3 : 0) + (port ? 3 : 0) + PCI % 6) % 6;
			for (int i = 0; i < NCRS; i++) {
				int j = (6 * i + shift - PCI % 3) / 3;
				grid[port * 2 * NCRS + j] += raw[(2 * c + port) * NCRS + i] * derotate;
				hits[port * 2 * NCRS + j]++;
			}
		}
	}
	for (int port = 0; port < 2; port++) {
		cplxf *g = grid + port * 2 * NCRS;
		const uint8_t *n = hits + port * 2 * NCRS;
		int previous = -1;
		for (int j = 0; j < 2 * NCRS; j++) {
			if (!n[j]) continue;
			g[j] /= (float)n[j];
			for (int m = previous + 1; m < j; m++) {
				g[m] = previous < 0 ? g[j] : g[previous] + (g[j] - g[previous]) *
					((float)(m - previous) / (float)(j - previous));
			}
			previous = j;
		}
		for (int m = previous + 1; m < 2 * NCRS && previous >= 0; m++) g[m] = g[previous];
		/* Light smoothing across 9 subcarriers; the cabled channel is nearly flat. */
		cplxf last = g[0];
		for (int j = 1; j < 2 * NCRS - 1; j++) {
			cplxf current = g[j];
			g[j] = 0.25f * last + 0.5f * current + 0.25f * g[j + 1];
			last = current;
		}
	}
	for (int j = 0, s = 0; j < p->nprb; j++) {
		for (int sc = 0; sc < 12; sc++, s++) {
			int k = p->prbs[j] * 12 + sc;
			h0[s] = crnti_grid_interp(grid, k);
			h1[s] = crnti_grid_interp(grid + 2 * NCRS, k);
		}
	}
	pusch_arena_rewind(mark);
	return 0;
}

struct crnti_demap {
	const struct crnti_pdsch *p;
	const cplxf *h0, *h1;     /* rank 1: h0 holds the precoded channel */
	bool diversity;
	int modulation;
	float omega, gain;        /* gain: 1 / mean channel power */
	float scale[2];           /* 16QAM amplitude, symbols without / with CRS */
	float power[2];
	int points[2];
	srsran_sequence_state_t sequence;
	float block[128];
	int position, jp, emitted, E, K_p, nrows, ndummy, Ncb;
	int16_t *wb;
	/* Fast path only: EXACT's dummy positions of the circular buffer (ascending, then a sentinel). */
	unsigned dnext;
	uint16_t dummy[3 * 32 + 2];
};

static void crnti_emit(struct crnti_demap *d, float llr)
{
	if (d->emitted >= d->E) return;
	if (d->position >= 128) {
		srsran_sequence_state_gen_f(&d->sequence, 1.0f, d->block, 128);
		d->position = 0;
	}
	llr *= d->block[d->position++];
	while (rm_isdummy(d->jp, d->K_p, d->nrows, d->ndummy)) {
		if (++d->jp == d->Ncb) d->jp = 0;
	}
	int16_t v = (int16_t)(llr > 127.0f ? 127.0f : llr < -127.0f ? -127.0f : llr);
	d->wb[d->jp] = d->wb[d->jp] == (int16_t)RXNULL ? v : (int16_t)(d->wb[d->jp] + v);
	if (++d->jp == d->Ncb) d->jp = 0;
	d->emitted++;
}

/* One equalized constellation point x with reliability weight w (|h|^2 / mean). */
static void crnti_point(struct crnti_demap *d, cplxf x, float w, int crs, bool measure)
{
	if (d->modulation == 2) {
		if (!measure) {
			crnti_emit(d, -20.0f * w * crealf(x));
			crnti_emit(d, -20.0f * w * cimagf(x));
		}
		return;
	}
	if (measure) {
		d->power[crs] += crealf(x) * crealf(x) + cimagf(x) * cimagf(x);
		d->points[crs]++;
		return;
	}
	x *= d->scale[crs];
	const float threshold = 0.63245553f; /* 2 / sqrt(10) */
	crnti_emit(d, -40.0f * w * crealf(x));
	crnti_emit(d, -40.0f * w * cimagf(x));
	crnti_emit(d, 40.0f * w * (fabsf(crealf(x)) - threshold));
	crnti_emit(d, 40.0f * w * (fabsf(cimagf(x)) - threshold));
}

static void crnti_demap_symbol(struct crnti_demap *d, int symbol, bool measure)
{
	const struct crnti_pdsch *p = d->p;
	const int16_t *y16 = p->store + 2 * p->nsc * (symbol - p->cfi);
	const cplxf rotate = cexpf(-I * d->omega * (float)symbol) * 32.0f;
	const int crs = pdsch_has_crs(symbol);
	int first = -1;
	cplxf first_y = 0;
	for (int j = 0, s = 0; j < p->nprb; j++) {
		for (int sc = 0; sc < 12; sc++, s++) {
			int k = p->prbs[j] * 12 + sc;
			if (!crnti_data_re(p->subframe, symbol, k)) continue;
			cplxf y = CMPLXF(y16[2 * s], y16[2 * s + 1]) * rotate;
			if (!d->diversity) {
				cplxf h = d->h0[s];
				float power = crealf(h) * crealf(h) + cimagf(h) * cimagf(h);
				float w = power * d->gain;
				cplxf x = power > 1e-12f ? y * conjf(h) / power : 0;
				crnti_point(d, x, w, crs, measure);
				continue;
			}
			if (first < 0) {
				first = s;
				first_y = y;
				continue;
			}
			/* SFBC (36.211 6.3.4.3): y_a = (h0 x0 - h1 x1*) / sqrt2, y_b = (h0 x1 + h1 x0*) / sqrt2 */
			cplxf a = 0.5f * (d->h0[first] + d->h0[s]), b = 0.5f * (d->h1[first] + d->h1[s]);
			float power = crealf(a) * crealf(a) + cimagf(a) * cimagf(a) +
				      crealf(b) * crealf(b) + cimagf(b) * cimagf(b);
			float w = 0.5f * power * d->gain;
			float norm = power > 1e-12f ? (float)M_SQRT2 / power : 0.0f;
			cplxf x0 = (conjf(a) * first_y + b * conjf(y)) * norm;
			cplxf x1 = (conjf(a) * y - b * conjf(first_y)) * norm;
			crnti_point(d, x0, w, crs, measure);
			crnti_point(d, x1, w, crs, measure);
			first = -1;
		}
	}
}

/* EXACT: the dummy positions of the circular buffer as rm_isdummy() finds them (36.212 5.1.4.1.1), without a
 * division per bit. */
static void crnti_dummy_list(struct crnti_demap *d)
{
	unsigned n = 0;
	const int nd = d->ndummy, nrows = d->nrows, K_p = d->K_p;
	if (nd > 0) {
		for (int c = 0; c < NCOLS_RM; c++) {
			if (RMPERM[c] < nd) d->dummy[n++] = (uint16_t)(c * nrows);
		}
		for (int c = 0; c < NCOLS_RM; c++) {
			if (RMPERM[c] < nd) d->dummy[n++] = (uint16_t)(K_p + 2 * c * nrows);
			if (RMPERM[c] + 1 < nd) d->dummy[n++] = (uint16_t)(K_p + 1 + 2 * c * nrows);
		}
		d->dummy[n++] = (uint16_t)(d->Ncb - 1);
	}
	d->dummy[n] = UINT16_MAX;
	d->dnext = 0;
	while (d->dummy[d->dnext] < d->jp) d->dnext++;
}

static void crnti_emit_fast(struct crnti_demap *d, float llr)
{
	if (d->emitted >= d->E) return;
	if (d->position >= 128) {
		srsran_sequence_state_gen_f(&d->sequence, 1.0f, d->block, 128);
		d->position = 0;
	}
	llr *= d->block[d->position++];
	while (d->jp == d->dummy[d->dnext]) {
		d->dnext++;
		if (++d->jp == d->Ncb) d->jp = 0, d->dnext = 0;
	}
	int16_t v = (int16_t)(llr > 127.0f ? 127.0f : llr < -127.0f ? -127.0f : llr);
	d->wb[d->jp] = d->wb[d->jp] == (int16_t)RXNULL ? v : (int16_t)(d->wb[d->jp] + v);
	if (++d->jp == d->Ncb) d->jp = 0, d->dnext = 0;
	d->emitted++;
}

static void crnti_point_fast(struct crnti_demap *d, cplxf x, float w, int crs, bool measure)
{
	if (d->modulation == 2) {
		if (!measure) {
			crnti_emit_fast(d, -20.0f * w * crealf(x));
			crnti_emit_fast(d, -20.0f * w * cimagf(x));
		}
		return;
	}
	if (measure) {
		d->power[crs] += crealf(x) * crealf(x) + cimagf(x) * cimagf(x);
		d->points[crs]++;
		return;
	}
	x *= d->scale[crs];
	const float threshold = 0.63245553f; /* 2 / sqrt(10) */
	crnti_emit_fast(d, -40.0f * w * crealf(x));
	crnti_emit_fast(d, -40.0f * w * cimagf(x));
	crnti_emit_fast(d, 40.0f * w * (fabsf(crealf(x)) - threshold));
	crnti_emit_fast(d, 40.0f * w * (fabsf(cimagf(x)) - threshold));
}

static void crnti_demap_symbol_fast(struct crnti_demap *d, int symbol, bool measure)
{
	const struct crnti_pdsch *p = d->p;
	const int16_t *y16 = p->store + 2 * p->nsc * (symbol - p->cfi);
	const cplxf rotate = cexpf(-I * d->omega * (float)symbol) * 32.0f;
	const int crs = pdsch_has_crs(symbol);
	int first = -1;
	cplxf first_y = 0;
	for (int j = 0, s = 0; j < p->nprb; j++) {
		for (int sc = 0; sc < 12; sc++, s++) {
			int k = p->prbs[j] * 12 + sc;
			if (!crnti_data_re(p->subframe, symbol, k)) continue;
			cplxf y = CMPLXF(y16[2 * s], y16[2 * s + 1]) * rotate;
			if (!d->diversity) {
				cplxf h = d->h0[s];
				float power = crealf(h) * crealf(h) + cimagf(h) * cimagf(h);
				float w = power * d->gain;
				cplxf x = power > 1e-12f ? y * conjf(h) / power : 0;
				crnti_point_fast(d, x, w, crs, measure);
				continue;
			}
			if (first < 0) {
				first = s;
				first_y = y;
				continue;
			}
			cplxf a = 0.5f * (d->h0[first] + d->h0[s]), b = 0.5f * (d->h1[first] + d->h1[s]);
			float power = crealf(a) * crealf(a) + cimagf(a) * cimagf(a) +
				      crealf(b) * crealf(b) + cimagf(b) * cimagf(b);
			float w = 0.5f * power * d->gain;
			float norm = power > 1e-12f ? (float)M_SQRT2 / power : 0.0f;
			cplxf x0 = (conjf(a) * first_y + b * conjf(y)) * norm;
			cplxf x1 = (conjf(a) * y - b * conjf(first_y)) * norm;
			crnti_point_fast(d, x0, w, crs, measure);
			crnti_point_fast(d, x1, w, crs, measure);
			first = -1;
		}
	}
}

/* EXACT: CRC-24A (36.212 5.1.1) a nibble at a time, without srsran's 2 KB table built per decode. */
static uint32_t crnti_crc24a(const uint8_t *data, int bits)
{
	static const uint32_t nibble[16] = {
		0x000000, 0x864cfb, 0x8ad50d, 0x0c99f6, 0x93e6e1, 0x15aa1a, 0x1933ec, 0x9f7f17,
		0xa18139, 0x27cdc2, 0x2b5434, 0xad18cf, 0x3267d8, 0xb42b23, 0xb8b2d5, 0x3efe2e,
	};
	uint32_t crc = 0;
	for (int i = 0; i < bits / 8; i++) {
		crc ^= (uint32_t)data[i] << 16;
		crc = ((crc << 4) & 0xffffffU) ^ nibble[(crc >> 20) & 15U];
		crc = ((crc << 4) & 0xffffffU) ^ nibble[(crc >> 20) & 15U];
	}
	return crc;
}

static int crnti_turbo(int16_t *llr, int K, uint8_t *out, bool exact)
{
	srsran_tdec_t *decoder = pusch_arena_alloc(sizeof(*decoder));
	if (!decoder || srsran_tdec_init(decoder, K)) return -ENOMEM;
	if (srsran_tdec_new_cb(decoder, K)) return -EINVAL;
	srsran_crc_t crc;
	if (!exact) srsran_crc_init(&crc, 0x1864CFB, 24);
	const int payload = K / 8 - 3;
	for (int i = 0; i < 8; i++) {
		srsran_tdec_iteration(decoder, llr, out);
		int zero = 0, ones = 0;
		for (int j = 0; j < payload; j++) {
			zero += out[j] == 0;
			ones += out[j] == 0xff;
		}
		/* An all-zero block passes the CRC; it is what erased input decodes to. */
		if (zero < payload && ones < payload &&
		    (exact ? crnti_crc24a(out, K) : srsran_crc_checksum_byte(&crc, out, K)) == 0) {
			return 1;
		}
	}
	return 0;
}

static size_t crnti_turbo_bytes(int K)
{
	/* sizeof(srsran_tdec_t) + 40 K + decoded block + alignment (measured on host). */
	return sizeof(srsran_tdec_t) + 40U * (size_t)K + (size_t)K / 8U + 2048U;
}

static bool (*crnti_skip)(const struct esp_sdr_dl_assignment *info);
static bool crnti_fast;   /* esp_sdr_dl_crnti_set_fast(); zeroed .bss: off at boot */

void esp_sdr_dl_crnti_set_fast(unsigned flags)
{
	crnti_fast = (flags & ESP_SDR_DL_CRNTI_EXACT) != 0;
}

unsigned esp_sdr_dl_crnti_get_fast(void)
{
	return crnti_fast ? ESP_SDR_DL_CRNTI_EXACT : 0U;
}

void esp_sdr_dl_crnti_set_skip(bool (*skip)(const struct esp_sdr_dl_assignment *info))
{
	crnti_skip = skip;
}

int esp_sdr_dl_crnti_decode(const uint32_t *words, int count, int start, unsigned subframe,
			    uint16_t rnti, uint8_t *out, size_t cap,
			    struct esp_sdr_dl_assignment *info, void *workspace,
			    size_t workspace_size)
{
	if (!info) return -EINVAL;
	*info = (struct esp_sdr_dl_assignment){0};
	if (!words || count <= 0 || subframe >= 10 || !out || PCI != CELL_TAB_PCI || rnti < 0x000b ||
	    rnti > 0xfff3 || start < -6000 || start > 9000) {
		return -EINVAL;
	}
	uint8_t *ws = workspace;
	if (!ws || ((uintptr_t)ws & 15U) || workspace_size < ESP_SDR_DL_CRNTI_WORKSPACE_MIN) {
		return -ENOMEM;
	}
	workspace_size &= ~(size_t)15U;
	int offset[NSYM];
	sym_offsets(offset);
	if (start + offset[0] < 0 || (start + offset[0] + NFFT) * RS_DOWN > (count - 1) * RS_UP) {
		return -ENODATA;
	}

	const bool grid16 = crnti_fast;

	/* A: control region */
	pusch_arena_reset();
	struct dl_control_crs *control = pusch_arena_alloc(sizeof(*control));
	size_t after_control = pusch_arena_mark();
	cplxf *td = pusch_arena_alloc(sizeof(cplxf) * NFFT);
	cplxf *ref = pusch_arena_alloc(sizeof(cplxf) * NCRS);
	float *scratch = pusch_arena_alloc(sizeof(float) * (2 * MAXPRB + 2 * NCRS + 8));
	if (!control || !td || !ref || !scratch) return -ENOMEM;
	cplxf *grid1 = (cplxf *)ws;
	int16_t *td16 = (int16_t *)td, *grid1_16 = (int16_t *)ws;
	bool second = false, have_symbol1 = false;
	struct ul_control_fft_job job1 = {.words = words, .count = count, .start = start, .grid = grid1};
	struct crnti_control16_job job16 = {.words = words, .count = count, .start = start,
					    .grid = grid1_16};
	second = sdr_phy_worker_start() == 0 &&
		 (grid16 ? sdr_phy_worker_submit_if_idle(crnti_second_control16, &job16) :
			   sdr_phy_worker_submit_if_idle(demod_second_control_symbol, &job1));
	have_symbol1 = second;
	int cfi = 0;
	float quality = 0.0f;
	if (grid16) {
		/* The widen's float bins are the int16 bins x 32 = grid_ref_at()'s values. */
		demod_fast16(words, count, start, 0, td16);
		control_channel_crs_ref((struct grid_ref){.s = td16}, (int)subframe, control->h0,
					control->h1, ref, scratch);
		(void)pcfich_from_grid((struct grid_ref){.s = td16}, control->h0, control->h1,
				       (int)subframe, &cfi, &quality);
	} else {
		demod_full_symbol(words, count, start, 0, td, true);
		control_channel_crs(td, (int)subframe, control->h0, control->h1, ref, scratch);
		(void)pcfich_from_symbol(td, control->h0, control->h1, (int)subframe, &cfi, &quality);
	}
	int ret = 0;
	if (cfi < 1 || cfi > 3 ||
	    (start + offset[cfi - 1] + NFFT) * RS_DOWN > (count - 1) * RS_UP) {
		ret = cfi < 1 || cfi > 3 ? -ENOMSG : -ENODATA;
	}
	info->cfi = (uint8_t)cfi;
	if (second) sdr_phy_worker_join();
	if (ret) return ret;
	/* All CCEs (the candidate order uses every repetition score). Front end in the arena, not the stack. */
	struct pdcch_front *front = pusch_arena_alloc(sizeof(*front));
	if (!front) return -ENOMEM;
	uint32_t y = rnti;
	for (unsigned sf = 0; sf <= subframe; sf++) y = (39827U * y) % 65537U;
	pdcch_front_init(front, control, (int)subframe, cfi, ~0ULL);
	struct ul_control_grid grid = {.first = td, .second = have_symbol1 ? grid1 : NULL};
	if (grid16) {
		grid = (struct ul_control_grid){.first16 = td16, .second16 = have_symbol1 ? grid1_16 : NULL};
	}
	ret = pdcch_front_run(front, words, count, start, &grid);
	if (ret) return ret;
	pdcch_front_materialise(front);
	const float *soft = front->soft;
	const int ncce = front->ncce;
	/* The search state (~0.7 KB) in the arena, not on the caller's stack. */
	struct crnti_search *search = pusch_arena_alloc(sizeof(*search));
	if (!search) return -ENOMEM;
	*search = (struct crnti_search){
		.soft = soft, .rnti = rnti,
		.trace = {(uint64_t *)(ws + NFFT * sizeof(cplxf)),
			  (uint64_t *)(ws + NFFT * sizeof(cplxf)) + 3 * crnti_2_bits},
	};
	pdcch_rate_map(search->map1a);
	crnti_rate_map(search->map2, crnti_2_bits);
	search->nloc = crnti_locations(soft, front->energy, ncce, y, search->locations);
	crnti_search_run(search);
	const struct crnti_result *hit = search->result[0].valid ? &search->result[0] :
					 search->result[1].valid ? &search->result[1] : NULL;
	if (!hit) return -ENOMSG;
	*info = hit->info;
	info->cfi = (uint8_t)cfi;
	if (hit->status < 0) return hit->status;
	if (crnti_skip && crnti_skip(info)) return -EALREADY;

	/* B: PDSCH symbols */
	struct crnti_pdsch p = {
		.words = words, .count = count, .start = start, .subframe = (int)subframe, .cfi = cfi,
		.first_symbol = cfi, .end_symbol = cfi,
	};
	for (int prb = 0; prb < 50; prb++) {
		if (info->prb_mask & (1ULL << prb)) p.prbs[p.nprb++] = (uint8_t)prb;
	}
	p.nsc = 12 * p.nprb;
	const int K = info->tbs + 24;
	const int E = crnti_coded_bits(&p, info->modulation);
	if ((size_t)info->tbs / 8U > cap) return -ENOSPC;
	int cb = srsran_cbsegm_cbindex((uint32_t)K);
	if (K > 6144 || cb < 0 || srsran_cbsegm_cbsize((uint32_t)cb) != K) return -ENOTSUP;
	const int outlen = 3 * (K + 4);
	const int nrows = (outlen / 3 - 1) / NCOLS_RM + 1, K_p = nrows * NCOLS_RM, Ncb = 3 * K_p;
	const size_t wb_bytes = ROUND_UP(sizeof(int16_t) * (size_t)(Ncb + 32), 16U);
	const size_t store_bytes = sizeof(int16_t) * 2 * ((size_t)p.nsc * (NSYM - cfi) + crnti_crs_store);
	if (wb_bytes + crnti_store_offset + store_bytes > workspace_size ||
	    wb_bytes + crnti_turbo_bytes(K) > workspace_size) {
		return -EFBIG;
	}
	int16_t *wb = (int16_t *)(ws + workspace_size - wb_bytes);
	p.store = (int16_t *)(ws + crnti_store_offset);
	p.crs = p.store + 2 * p.nsc * (NSYM - cfi);
	while (p.end_symbol < NSYM && (start + offset[p.end_symbol] + NFFT) * RS_DOWN <= (count - 1) * RS_UP) {
		p.end_symbol++; /* uncaptured symbols stay erased */
	}
	pusch_arena_rewind(after_control); /* td is reallocated at the same place */
	td = pusch_arena_alloc(sizeof(cplxf) * NFFT);
	if (!td) return -ENOMEM;
	int first = cfi;
	if (cfi == 1 && have_symbol1 && p.end_symbol > 1) {
		if (grid16) crnti_compact16(&p, grid1_16, 1);
		else crnti_compact(&p, grid1, 1);
		first = 2;
	}
	bool parallel = false;
	if (grid16) {
		struct crnti_fft16_job jobs[2] = {
			{.pdsch = &p, .grid = (int16_t *)td, .first = first, .stride = 2},
			{.pdsch = &p, .grid = grid1_16, .first = first + 1, .stride = 2},
		};
		parallel = sdr_phy_worker_submit_if_idle(crnti_fft_symbols16, &jobs[1]);
		crnti_fft_symbols16(&jobs[0]);
		if (parallel) sdr_phy_worker_join();
		if (!parallel) crnti_fft_symbols16(&jobs[1]);
	} else {
		struct crnti_fft_job jobs[2] = {
			{.pdsch = &p, .grid = td, .first = first, .stride = 2},
			{.pdsch = &p, .grid = grid1, .first = first + 1, .stride = 2},
		};
		parallel = sdr_phy_worker_submit_if_idle(crnti_fft_symbols, &jobs[1]);
		crnti_fft_symbols(&jobs[0]);
		if (parallel) sdr_phy_worker_join();
		if (!parallel) crnti_fft_symbols(&jobs[1]);
	}

	/* C: channel, soft demap, rate dematch */
	pusch_arena_rewind(after_control);
	cplxf *h0 = pusch_arena_alloc(sizeof(cplxf) * p.nsc);
	cplxf *h1 = pusch_arena_alloc(sizeof(cplxf) * p.nsc);
	if (!h0 || !h1) return -ENOMEM;
	/* In the arena (its 512-byte scrambling block would sit on the stack). */
	struct crnti_demap *d = pusch_arena_alloc(sizeof(*d));
	if (!d) return -ENOMEM;
	*d = (struct crnti_demap){
		.p = &p, .h0 = h0, .h1 = h1, .modulation = info->modulation,
		.diversity = info->format == ESP_SDR_DL_DCI_1A || info->precoding == 0,
		.position = 128, .jp = nrows * (24 * info->rv + 2), .E = E, .K_p = K_p,
		.nrows = nrows, .ndummy = K_p - outlen / 3 > 0 ? K_p - outlen / 3 : 0, .Ncb = Ncb,
		.wb = wb,
	};
	ret = crnti_channel(&p, control, h0, h1, &d->omega);
	if (ret) return ret;
	float mean = 0.0f;
	if (!d->diversity) {
		/* 36.211 6.3.4.2.3: one layer on two ports, W = [1, w] / sqrt2. */
		static const cplxf tpmi[4] = {1.0f, -1.0f, I, -I};
		const cplxf w = tpmi[info->precoding - 1];
		for (int s = 0; s < p.nsc; s++) {
			h0[s] = (h0[s] + w * h1[s]) * (float)M_SQRT1_2;
			mean += crealf(h0[s]) * crealf(h0[s]) + cimagf(h0[s]) * cimagf(h0[s]);
		}
	} else {
		for (int s = 0; s < p.nsc; s++) {
			mean += crealf(h0[s]) * crealf(h0[s]) + cimagf(h0[s]) * cimagf(h0[s]) +
				crealf(h1[s]) * crealf(h1[s]) + cimagf(h1[s]) * cimagf(h1[s]);
		}
		mean *= 0.5f;
	}
	mean /= (float)p.nsc;
	d->gain = mean > 1e-12f ? 1.0f / mean : 0.0f;
	if (d->modulation == 4) {
		/* The PDSCH-to-CRS power ratio is unknown: scale symbols with and without CRS to unit mean power. */
		for (int l = cfi; l < p.end_symbol; l++) {
			if (grid16) crnti_demap_symbol_fast(d, l, true);
			else crnti_demap_symbol(d, l, true);
		}
		for (int c = 0; c < 2; c++) {
			d->scale[c] = d->points[c] && d->power[c] > 0.0f ? sqrtf((float)d->points[c] / d->power[c]) : 1.0f;
		}
	}
	for (int i = 0; i < Ncb; i++) wb[i] = (int16_t)RXNULL;
	srsran_sequence_state_init(&d->sequence,
				   (uint32_t)rnti * 16384U + subframe * 512U + (uint32_t)PCI);
	if (grid16) {
		crnti_dummy_list(d);
		for (int l = cfi; l < p.end_symbol; l++) crnti_demap_symbol_fast(d, l, false);
	} else {
		for (int l = cfi; l < p.end_symbol; l++) crnti_demap_symbol(d, l, false);
	}
	/* Finalize the dematch exactly as pdsch_decode(): de-interleave into the turbo input. */
	const int ndummy = d->ndummy; /* input reuses the arena below d */
	pusch_arena_rewind(after_control);
	int16_t *input = pusch_arena_alloc(sizeof(int16_t) * (outlen + 16));
	if (!input) return -ENOMEM;
	for (int i = 0; i < outlen / 3; i++) {
		int d_i = (i + ndummy) / NCOLS_RM, d_j = (i + ndummy) % NCOLS_RM;
		for (int j = 0; j < 3; j++) {
			int kidx;
			if (j != 2) {
				kidx = K_p * j + (j + 1) * (RMPERM[d_j] * nrows + d_i);
			} else {
				int kk = (i + ndummy - 1) % K_p;
				if (kk < 0) kk += K_p;
				kidx = (kk / NCOLS_RM + nrows * RMPERM[kk % NCOLS_RM]) % K_p;
				kidx = 2 * kidx + K_p + 1;
			}
			input[i * 3 + j] = wb[kidx] != (int16_t)RXNULL ? wb[kidx] : 0;
		}
	}
	memcpy(wb, input, sizeof(*wb) * outlen);
	memset(wb + outlen, 0, sizeof(*wb) * 16);
	pusch_arena_rewind(after_control);

	/* D: turbo decode in the workspace ahead of the soft buffer */
	struct pusch_workspace saved = pusch_arena_exchange((struct pusch_workspace){
		.data = ws, .capacity = workspace_size - wb_bytes});
	uint8_t *block = pusch_arena_alloc((uint32_t)K / 8U);
	ret = block ? crnti_turbo(wb, K, block, grid16) : -ENOMEM;
	if (ret == 1) memcpy(out, block, info->tbs / 8U);
	(void)pusch_arena_exchange(saved);
	return ret < 0 ? ret : ret ? info->tbs / 8 : -EBADMSG;
}

/* TX banks 2 and 1 sit back to back below the capture bank (esp_sdr_bank_s3.ld). */
static uint8_t *crnti_bank_workspace(const uint32_t *words, int count, size_t *size)
{
	size_t n1 = 0, n2 = 0;
	uint8_t *b1 = (uint8_t *)esp_sdr_tx_loop_buf(1, &n1);
	uint8_t *b2 = (uint8_t *)esp_sdr_tx_loop_buf(2, &n2);
	n1 *= sizeof(uint32_t);
	n2 *= sizeof(uint32_t);
	const uint8_t *low = (const uint8_t *)words, *high = (const uint8_t *)(words + count);
	bool in1 = b1 && low < b1 + n1 && high > b1;
	bool in2 = b2 && low < b2 + n2 && high > b2;
	if (b1 && b2 && !in1 && !in2 && b2 + n2 == b1) {
		*size = n1 + n2;
		return b2;
	}
	if (b1 && !in1) {
		*size = n1;
		return b1;
	}
	*size = n2;
	return b2 && !in2 ? b2 : NULL;
}

int esp_sdr_dl_crnti_from_capture(const uint32_t *words, int count, int start, unsigned subframe,
				  uint16_t rnti, uint8_t *out, size_t cap,
				  struct esp_sdr_dl_assignment *info)
{
	void *workspace = NULL;
	size_t size = 0;
	workspace = crnti_bank_workspace(words, count, &size);
	return esp_sdr_dl_crnti_decode(words, count, start, subframe, rnti, out, cap, info,
				       workspace, size);
}
