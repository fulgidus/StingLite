/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* What nr_pie.S and LTE's kernels compute, bit for bit, for the tests on the PC (nr_dl_priv.h). */
#define MODEL static __attribute__((unused))
MODEL int16_t add16(int v) { return (int16_t)(v > 32767 ? 32767 : v < -32768 ? -32768 : v); }
MODEL void nr_polar_f(const int16_t *l, int16_t *out, int n)
{
	for (int i = 0, h = 8 * n; i < h; i++) {
		const int a = add16(abs(l[i])), b = add16(abs(l[i + h])), m = a < b ? a : b;
		out[i] = (int16_t)((l[i] ^ l[i + h]) < 0 ? -m : m);
	}
}
MODEL void nr_polar_g(const int16_t *l, int16_t *out, int n, const int16_t *x)
{
	for (int i = 0, h = 8 * n; i < h; i++) out[i] = add16(l[i + h] + (x[i] ? add16(-l[i]) : l[i]));
}
MODEL void nr_polar_x(int16_t *x, int n)
{
	for (int i = 0; i < 8 * n; i++) x[i] ^= x[8 * n + i];
}
MODEL int sat8(int v) { return v > 127 ? 127 : v < -128 ? -128 : v; }
MODEL void nr_ldpc_row(int8_t *v, int8_t *o, int columns, int n, int stride)
{
	for (int i = 0; i < 16 * n; i++) {
		int low = 127, next = 127, sign = 0;
		for (int e = 0; e < columns; e++) {
			const int t = v[e * stride + i] = (int8_t)sat8(v[e * stride + i] - o[e * stride + i]);
			const int a = t < 0 ? sat8(-t) : t, m = a > low ? a : low;
			sign ^= t;
			next = m < next ? m : next;
			low = a < low ? a : low;
		}
		for (int e = 0; e < columns; e++) {
			const int t = v[e * stride + i], a = t < 0 ? sat8(-t) : t, r = (a == low ? next : low) * 96 >> 7;
			o[e * stride + i] = (int8_t)((sign ^ t) < 0 ? -r : r);
			v[e * stride + i] = (int8_t)sat8(t + o[e * stride + i]);
		}
	}
}
MODEL void nr_xor_pie(uint8_t *sum, const uint8_t *from, int vectors)
{
	for (int i = 0; i < 16 * vectors; i++) sum[i] ^= from[i];
}
MODEL void l20_unpack_pie(uint32_t *w, int quads)
{
	for (int i = 0; i < 4 * quads; i++) w[i] = ((uint32_t)((int32_t)(w[i] << 12) >> 22) & 0xffffU) | (uint32_t)((int32_t)(w[i] << 22) >> 22) << 16;
}
MODEL int16_t sat16(int64_t v) { return (int16_t)(v > 32767 ? 32767 : v < -32768 ? -32768 : v); }
MODEL const int16_t *l20_resamp_pie(const int16_t *x, int16_t *out, const int16_t *coef, const int32_t *step, int n, int shift)
{
	for (; n; n--, coef += 96, out += 8, x += 24 + *step++ / 2)
		for (int j = 0; j < 8; j++) {
			int64_t sum = 0;
			for (int i = 0; i < 12; i++) sum += x[2 * i + j % 2] * coef[8 * i + j];
			out[j] = sat16(sum >> shift);
		}
	return x;
}
MODEL void nr_dc_pie(int16_t *x, int vectors, uint32_t iq)
{
	for (int i = 0; i < 4 * vectors; i++) x[2 * i] = sat16(x[2 * i] - (int16_t)iq), x[2 * i + 1] = sat16(x[2 * i + 1] - (int16_t)(iq >> 16));
}
MODEL void nr_carrier_pie(const uint32_t *x, uint32_t *words, int n, const int16_t fine[8])
{
	for (int i = 0; i < 4 * n; i++) {
		const int a = (int16_t)x[i / 4], b = (int16_t)(x[i / 4] >> 16), c = fine[2 * (i % 4)], d = fine[2 * (i % 4) + 1];
		words[i] = ((uint32_t)((a * c - b * d) >> 21) & 0x3ffU) | ((uint32_t)((a * d + b * c) >> 21) & 0x3ffU) << 10;
	}
}
