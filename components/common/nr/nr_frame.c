/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* A sent slot into the DAC banks by both cores (nr_ul.h), from LTE's vector kernels: 1024 point FFT, rotation, 15.36 to 40 MS/s. */
#include <errno.h>
#include <math.h>
#include <string.h>

#include <esp_sdr/esp_sdr_tx.h>

#include "nr_ul.h"
#include "pie_kernels.h"

/* The banks' first words in the frame; 14 are skipped at each change (msg3_real_encode.c). Symbols 0 to 4, 5 to 9 and 10 to 13. */
const int32_t nr_bank_at[3] = {0, 14306, 28598};

static struct {
	nr_frame_fn source;
	void *user;
	float gain, step;
	uint32_t *bank[3];
	int16_t *room[2];
} frame;
static struct { void (*symbol)(void *, int, unsigned); void *user; long next, done, stale; bool (*late)(int); int need; bool open; } both = {.next = 14, .done = 14};

static void symbol(void *user, int l, unsigned worker)
{
	(void)user;
	enum { points = 1024 };
	static const size_t sizes[3] = NR_FRAME_WORDS;
	const struct lte_ul_symbol s = frame.source(frame.user, l, worker);
	const int start = l * 1096 + (l >= 7) * 8 + (l % 7 != 0) * 8, cp = l % 7 ? 72 : 80, n = points + cp, k = l / 5 < 2 ? l / 5 : 2;
	const int from = (start * 125 + 47) / 48, to = ((start + n) * 125 + 47) / 48, at = from > nr_bank_at[k] ? from : nr_bank_at[k];
	const int end = to < nr_bank_at[k] + (int)sizes[k] ? to : nr_bank_at[k] + (int)sizes[k];
	uint32_t *words = frame.bank[k] + at - nr_bank_at[k];
	if (!s.count) {
		memset(words, 0, 4 * (size_t)(end - at));
		return;
	}
	/* A forward transform: the tones at the mirrored bins. */
	int16_t *x = frame.room[worker], *body = x + 2 * 80, *td = body - 2 * cp;
	const float *t = (const float *)s.bins;
	float peak = 1e-6f;
	for (unsigned i = 0; i < 2 * s.count; i++) peak = fmaxf(peak, fabsf(t[i]));
	const float up = 11580.0f / peak;
	memset(body, 0, 4 * points);
	for (unsigned i = 0; i < s.count; i++) {
		int16_t *b = body + 2 * (-(s.first_subcarrier + (int)i) & (points - 1));
		b[0] = (int16_t)(t[2 * i] * up), b[1] = (int16_t)(t[2 * i + 1] * up);
	}
	fft1024_fwd_sc16(body);
	memcpy(td, body + 2 * (points - cp), 4 * (size_t)cp);
	/* Half a tone up from the prefix's end on, and the offset from the frame's start on. */
	int e;
	const float m = frexpf(frame.gain * points / up, &e);	/* m in 0.5 .. 1 */
	int16_t fine[32] __attribute__((aligned(16)));
	uint32_t coarse[69];
	const float half = 0.5f / points, step = half + frame.step;
	nr_phasors(fine, 16, 32767.0f, 0, step);
	nr_phasors((int16_t *)coarse, (n + 15) / 16, 32767.0f * m, frame.step * (float)start - half * (float)cp, 16.0f * step);
	const struct pie_rotate_job job = {td, (uint32_t)n / 16, (uint32_t)n % 16 / 4, coarse, fine, (uint32_t)(15 - e)};
	pie_rotate_core(&job);
	memcpy(td + 2 * n, td + 2 * (n - 1), 4);
	pie_pack_uplink_words_flash(td, (unsigned)(at * 48 - start * 125), words, (unsigned)(end - at));
}

void nr_frame_begin(void (*fn)(void *user, int l, unsigned worker), void *user)
{
	both.symbol = fn, both.user = user, both.done = both.stale = 0, both.late = NULL, both.need = 7;
	__atomic_store_n(&both.next, fn ? 0 : 14, __ATOMIC_SEQ_CST);
}
bool nr_frame_help(unsigned worker)
{
	const int l = (int)__atomic_fetch_add(&both.next, 1, __ATOMIC_SEQ_CST);
	if (l > 13) return false;
	both.symbol(both.user, l, worker);
	bool (*const late)(int) = __atomic_load_n(&both.late, __ATOMIC_SEQ_CST);
	if (late && late(l)) __atomic_fetch_add(&both.stale, 1, __ATOMIC_SEQ_CST);
	__atomic_fetch_add(&both.done, 1, __ATOMIC_SEQ_CST);
	return true;
}
static void helper(void *arg)
{
	(void)arg;
	while (nr_frame_help(1)) {
	}
}

void nr_frame_both(void (*fn)(void *user, int l, unsigned worker), void *user)
{
	nr_frame_join();
	nr_frame_begin(fn, user);
	both.open = sdr_phy_worker_start() == 0 && sdr_phy_worker_submit_if_idle(helper, NULL);
}

void nr_frame_leave(void) { both.open = true; }
void nr_frame_sent(bool (*late)(int l)) { __atomic_store_n(&both.late, late, __ATOMIC_SEQ_CST); }
int nr_frame_stale(void) { return (int)__atomic_load_n(&both.stale, __ATOMIC_SEQ_CST); }
int nr_frame_need(void) { return both.need; }
int nr_frame_done(void) { return (int)__atomic_load_n(&both.done, __ATOMIC_SEQ_CST); }
void nr_frame_join(void)
{
	while (nr_frame_help(0)) {
	}
	if (both.open) sdr_phy_worker_join();
	both.open = false;
	both.done = 14;	/* also if somebody else filled the banks */
}

int nr_frame_rooms(uint32_t *bank[3], int16_t *room[2], size_t counts[3])
{
	static const size_t words[3] = NR_FRAME_WORDS;
	size_t size;
	for (int b = 0; b < 3; b++) {
		bank[b] = esp_sdr_tx_loop_buf(b, &size);
		if (!bank[b] || size < ((words[b] + 3) & ~3U) + (b != 1) * 1112U) return -ENOSPC;
		if (b != 1) room[b / 2] = (int16_t *)(bank[b] + ((words[b] + 3) & ~3U));
	}
	memcpy(counts, words, sizeof(words));
	return 0;
}

int nr_frame_open(nr_frame_fn source, void *user, float gain, float hz, size_t counts[3])
{
	const int rc = nr_frame_rooms(frame.bank, frame.room, counts);
	if (rc) return rc;
	frame.source = source, frame.user = user, frame.gain = gain, frame.step = hz / 15.36e6f;
	nr_frame_both(symbol, NULL);
	both.need = 12;
	return 0;
}
int nr_frame_stage(nr_frame_fn source, void *user, float gain, float hz, size_t counts[3])
{
	const int rc = nr_frame_open(source, user, gain, hz, counts);
	if (rc == 0) nr_frame_join();
	return rc;
}

void nr_frame_touch(int part)
{
	uint32_t words[4] __attribute__((aligned(16)));
	const int16_t silence[2 * 8] = {0};
	pie_pack_uplink_words_flash(silence, (unsigned)part, words, 4);
}
