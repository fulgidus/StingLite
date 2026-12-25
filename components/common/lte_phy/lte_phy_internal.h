/* SPDX-License-Identifier: AGPL-3.0-or-later */
#ifndef ESP_SDR_LTE_PHY_INTERNAL_H
#define ESP_SDR_LTE_PHY_INTERNAL_H

#include <complex.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef float complex cplxf;

typedef struct {
  int n;
  cplxf *root;
  cplxf *scratch;
  /* The declared nonzero range wraps around n. A zero length disables pruning. */
  int nz_start;
  int nz_len;
} dft_ctx_t;

int dft_ctx_init(dft_ctx_t *ctx, int n);
void dft_run(dft_ctx_t *ctx, const cplxf *in, cplxf *out, int inverse);
void fft1024_fwd(float *data);
void fft1024_fwd_sc16(int16_t *data);

/* The arena is reused between stages; a mark releases temporary work. */
int pusch_arena_init(void);	/* once, from lte_phy_mem_init(); -ENOMEM */
void pusch_arena_reset(void);
void *pusch_arena_alloc(uint32_t bytes);
size_t pusch_arena_mark(void);
void pusch_arena_rewind(size_t mark);

struct pusch_workspace {
  uint8_t *data;
  size_t capacity, used;
};
/* Temporarily use a caller-owned, 16-byte-aligned scratch region. */
struct pusch_workspace pusch_arena_exchange(struct pusch_workspace workspace);

typedef struct {
  cplxf precoded[12 * 96];
  cplxf dmrs[2][96];
  uint32_t M;
  uint32_t re_offset;
} msg3_stream_state_t;

struct lte_ul_symbol {
  const cplxf *bins;
  unsigned count;
  int first_subcarrier;
};

struct lte_ul_symbol msg3_symbol_allocation(const msg3_stream_state_t *state, int symbol);
int lte_ul_symbol_sc16(const struct lte_ul_symbol *allocation, int symbol, float cfo_step,
                       unsigned native_start, int16_t *samples);
/* gain 0: as lte_ul_symbol_sc16 (own 400-step peak); else gain * the unnormalised inverse DFT, in 1/64 DAC
 * steps (one gain across a frame, a PUCCH sum). */
int lte_ul_symbol_sc16_gain(const struct lte_ul_symbol *allocation, float gain, int symbol,
                            float cfo_step, unsigned native_start, int16_t *samples);

struct esp_sdr_pucch1a_config;
enum { LTE_PUCCH1A_MAX_SUM = 4 };
struct lte_pucch1a_frame {
  cplxf symbols[14][12];
  unsigned prb[2];
  /* Bit i set when resources[i] is in the frame; the largest time-domain magnitude of any symbol and of one
   * resource alone. */
  unsigned kept;
  float peak, unit_peak;
};

int lte_pucch1a_build(const struct esp_sdr_pucch1a_config *config, bool ack,
                      struct lte_pucch1a_frame *frame);
/* One ACK/NACK bit on several format 1a resources, summed bin by bin; resources on another PRB are left out. */
int lte_pucch1a_build_sum(const struct esp_sdr_pucch1a_config *config, const uint16_t *resources,
                          unsigned count, bool ack, struct lte_pucch1a_frame *frame);


/* PHY worker (phy_worker.c). The radio task owns one job at a time and joins before touching its buffers. The
 * worker must run on the other core than the radio task: sdr_phy_worker_start() uses core 0; with the radio
 * elsewhere call sdr_phy_worker_start_on() first. 0 or -errno; _start_on: -EBUSY when running on another core. */
int sdr_phy_worker_start(void);
int sdr_phy_worker_start_on(int core);
void sdr_phy_worker_submit(void (*fn)(void *), void *arg);
bool sdr_phy_worker_submit_if_idle(void (*fn)(void *), void *arg);
void sdr_phy_worker_join(void);
bool sdr_phy_worker_try_join(void);

/* Uplink DFT precoding (ul_precode.c). True when ul_precode handles M (12 * PRB, PRB = 2^a 3^b 5^c, M <= 96). */
bool ul_precode_supported(int m);

/* out = DFT_M(in) / sqrt(M); M interleaved float I/Q pairs, no aliasing. Returns 0, or -1 when M is unsupported. */
int ul_precode(const float *in, float *out, int m);

/* MSB-first bit reader of the RRC and MAC parsers (system_info.c, mac_pdu.c). */
struct rrc_bits {
	const uint8_t *bytes;
	size_t bits, pos;
	bool truncated;
};

static inline unsigned rrc_read(struct rrc_bits *in, unsigned count)
{
	if (count > in->bits - in->pos) {
		in->truncated = true;
		return 0;
	}
	unsigned value = 0;
	while (count--) {
		size_t bit = in->pos++;
		value = (value << 1) | ((in->bytes[bit / 8] >> (7 - bit % 8)) & 1U);
	}
	return value;
}

#endif
