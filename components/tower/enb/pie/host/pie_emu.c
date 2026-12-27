/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* See pie_emu.h. Only the instructions of our kernels that run in it; anything else aborts. */
#include "pie_emu.h"

#include <ctype.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

_Static_assert(sizeof(void *) == 4, "build with -m32: AR values are host addresses");

enum op {
	ENTRY, RETW, L32I, ADDI, MOVI, MOV, SLLI, EXTUI, OR, NEG, SSAI, BEQZ, LOOPNEZ,
	MOVI32Q, VLD128IP, VST128IP, LD128USARIP, VLDBC32IP, VLDBC32XP, ZEROQ, ZEROQACC, SRCQQUP, VZIP8, LDXQ32,
	VMULAS, VMULASLDIP, LDQAU16IP, SRCMB, VADDS16, VMIN16, VMAX16, VMUL16, VSR32, ANDQ, NOPS,
	S32I, S16I, BNEZ, ADD, SUB, ADDX2, SRAI, SEXT, MOVGEZ, MOVI32A, VLDBC16IP, VLDBC16XP, VLDBC8XP, VZIP16, VUNZIP16,
	VZIP32, VSUBS16, XORQ, ORQ, VST128XP,
	ZEROACCX, VMULASACCX, SRSACCX, MULL, CLAMPS, S8I,
	L16UI, SRLI, VCMPEQ16, CMUL16, CMULLD, CMULST, VMULLD, VSUBSST, VLDL64, VLDH64, VUNZIP32,
	J, ADDMI, BBCI, BNEI, R2BF, R2BFST, FCMULLD, FCMULST, WURWIDTH, BITREV, STXQ32, SSR, VMAXLD
};

static const struct { const char *m; enum op op; } mn[] = {
	{"entry", ENTRY}, {"retw", RETW}, {"retw.n", RETW}, {"l32i", L32I}, {"l32i.n", L32I}, {"addi", ADDI},
	{"addi.n", ADDI}, {"movi", MOVI}, {"movi.n", MOVI}, {"mov", MOV}, {"mov.n", MOV}, {"slli", SLLI},
	{"extui", EXTUI}, {"or", OR}, {"neg", NEG}, {"ssai", SSAI}, {"beqz", BEQZ}, {"loopnez", LOOPNEZ},
	{"ee.movi.32.q", MOVI32Q}, {"ee.vld.128.ip", VLD128IP}, {"ee.vst.128.ip", VST128IP}, {"ee.vst.128.xp", VST128XP},
	{"ee.ld.128.usar.ip", LD128USARIP}, {"ee.vldbc.32.ip", VLDBC32IP}, {"ee.vldbc.32.xp", VLDBC32XP},
	{"ee.zero.q", ZEROQ}, {"ee.zero.qacc", ZEROQACC}, {"ee.src.q.qup", SRCQQUP}, {"ee.vzip.8", VZIP8},
	{"ee.ldxq.32", LDXQ32}, {"ee.vmulas.s16.qacc", VMULAS}, {"ee.vmulas.s16.qacc.ld.ip", VMULASLDIP},
	{"ee.ldqa.u16.128.ip", LDQAU16IP}, {"ee.srcmb.s16.qacc", SRCMB}, {"ee.vadds.s16", VADDS16},
	{"ee.vmin.s16", VMIN16}, {"ee.vmax.s16", VMAX16}, {"ee.vmul.s16", VMUL16}, {"ee.vsr.32", VSR32},
	{"s32i", S32I}, {"s16i", S16I}, {"bnez", BNEZ}, {"add", ADD}, {"sub", SUB}, {"addx2", ADDX2}, {"srai", SRAI},
	{"sext", SEXT}, {"movgez", MOVGEZ}, {"ee.movi.32.a", MOVI32A}, {"ee.vldbc.16.ip", VLDBC16IP},
	{"ee.vldbc.16.xp", VLDBC16XP}, {"ee.vldbc.8.xp", VLDBC8XP}, {"ee.vzip.16", VZIP16}, {"ee.vunzip.16", VUNZIP16},
	{"ee.vzip.32", VZIP32}, {"ee.vsubs.s16", VSUBS16}, {"ee.xorq", XORQ}, {"ee.orq", ORQ},
	{"ee.zero.accx", ZEROACCX}, {"ee.vmulas.s16.accx", VMULASACCX}, {"ee.srs.accx", SRSACCX}, {"mull", MULL},
	{"clamps", CLAMPS}, {"s8i", S8I},
	{"ee.andq", ANDQ}, {"wsr.sar", NOPS}, 	{"l16ui", L16UI}, {"srli", SRLI},
	{"ee.vcmp.eq.s16", VCMPEQ16}, {"ee.cmul.s16", CMUL16}, {"ee.cmul.s16.ld.incp", CMULLD}, {"ee.cmul.s16.st.incp", CMULST},
	{"ee.vmul.s16.ld.incp", VMULLD}, {"ee.vsubs.s16.st.incp", VSUBSST}, {"ee.vld.l.64.ip", VLDL64}, {"ee.vld.h.64.ip", VLDH64}, {"ee.vunzip.32", VUNZIP32},
	{"j", J}, {"addmi", ADDMI}, {"bbci", BBCI}, {"bnei", BNEI}, {"ee.fft.r2bf.s16", R2BF}, {"ee.fft.r2bf.s16.st.incp", R2BFST},
	{"ee.fft.cmul.s16.ld.xp", FCMULLD}, {"ee.fft.cmul.s16.st.xp", FCMULST},
	{"wur.fft_bit_width", WURWIDTH}, {"ee.bitrev", BITREV}, {"ee.stxq.32", STXQ32}, {"ssr", SSR}, {"nop", NOPS}, {"ee.vmax.s16.ld.incp", VMAXLD},
};

struct insn {
	enum op op;
	int n;                  /* operands */
	long v[8];              /* register number (aN -> N, qN -> N) or immediate */
	char lab[64];           /* branch / loop target label */
	int target;
	int line;
};

static struct insn *prog;
static int nprog;
static struct { char name[64]; int at; } lab_tab[256];
static int nlab_tab;

static int find_label(const char *s)
{
	for (int i = 0; i < nlab_tab; i++)
		if (!strcmp(lab_tab[i].name, s)) return lab_tab[i].at;
	return -1;
}

static char *trim(char *s)
{
	while (isspace((unsigned char)*s)) s++;
	char *e = s + strlen(s);
	while (e > s && isspace((unsigned char)e[-1])) *--e = 0;
	return s;
}

int pie_emu_load(const char *path)
{
	if (prog) return 0;
	FILE *f = fopen(path, "r");
	if (!f) return -1;
	static char buf[1 << 17];
	size_t n = fread(buf, 1, sizeof(buf) - 1, f);
	fclose(f);
	buf[n] = 0;
	for (char *p = buf; (p = strstr(p, "/*"));) {       /* block comments, newlines kept */
		char *e = strstr(p + 2, "*/");
		if (!e) e = buf + n - 2;
		for (char *q = p; q < e + 2; q++)
			if (*q != '\n') *q = ' ';
		p = e + 2;
	}
	prog = calloc(4096, sizeof(*prog));
	int line = 0;
	for (char *s = strtok(buf, "\n"); s; s = strtok(NULL, "\n")) {
		line++;
		char *h = strchr(s, '#');
		if (h) *h = 0;
		s = trim(s);
		if (!*s) continue;
		size_t L = strlen(s);
		if (s[L - 1] == ':') {
			s[L - 1] = 0;
			snprintf(lab_tab[nlab_tab].name, sizeof(lab_tab[0].name), "%s", s);
			lab_tab[nlab_tab++].at = nprog;
			continue;
		}
		if (*s == '.') continue;                    /* directive */
		char *sp = s;
		while (*sp && !isspace((unsigned char)*sp)) sp++;
		char *ops = *sp ? sp + 1 : sp;
		*sp = 0;
		struct insn *in = &prog[nprog];
		in->line = line;
		int k;
		for (k = 0; k < (int)(sizeof(mn) / sizeof(mn[0])); k++)
			if (!strcmp(mn[k].m, s)) break;
		if (k == (int)(sizeof(mn) / sizeof(mn[0]))) {
			fprintf(stderr, "pie_emu: unknown instruction '%s' (line %d)\n", s, line);
			exit(2);
		}
		in->op = mn[k].op;
		for (char *t = strtok_r(ops, ",", &sp); t; t = strtok_r(NULL, ",", &sp)) {
			t = trim(t);
			if ((t[0] == 'a' || t[0] == 'q') && isdigit((unsigned char)t[1])) in->v[in->n++] = strtol(t + 1, NULL, 10);
			else if (isdigit((unsigned char)t[0]) || t[0] == '-') in->v[in->n++] = strtol(t, NULL, 0);
			else { snprintf(in->lab, sizeof(in->lab), "%s", t); in->v[in->n++] = 0; }
		}
		nprog++;
	}
	for (int i = 0; i < nprog; i++)
		if (prog[i].lab[0] && (prog[i].target = find_label(prog[i].lab)) < 0) {
			fprintf(stderr, "pie_emu: no label %s\n", prog[i].lab);
			exit(2);
		}
	return 0;
}

/* ---- machine state ---- */

typedef struct { uint8_t b[16]; } qreg;
static uint32_t ar[16];
static qreg q[8];
static int64_t qacc[8];        /* 40-bit lanes */
static int64_t accx;           /* 40 bits */
static unsigned sar, sar_byte, width;

static inline int16_t lane16(const qreg *r, int i) { int16_t v; memcpy(&v, r->b + 2 * i, 2); return v; }
static inline void set16(qreg *r, int i, int16_t v) { memcpy(r->b + 2 * i, &v, 2); }
static inline uint32_t lane32(const qreg *r, int i) { uint32_t v; memcpy(&v, r->b + 4 * i, 4); return v; }
static inline void set32(qreg *r, int i, uint32_t v) { memcpy(r->b + 4 * i, &v, 4); }
static inline void *mem(uint32_t a) { return (void *)(uintptr_t)a; }

/* A 128-bit load reads the aligned block: safe on the S3 when the block holds at least one byte of a live object
 * (blocks never straddle a region end). Under ASan, bytes outside live objects read as 0xEE and a block with no
 * live byte aborts; without ASan, a plain copy. */
#if defined(__has_feature)
#if __has_feature(address_sanitizer)
#define PIE_ASAN 1
#endif
#endif
#if defined(__SANITIZE_ADDRESS__)
#define PIE_ASAN 1
#endif
#ifdef PIE_ASAN
#include <sanitizer/asan_interface.h>
__attribute__((no_sanitize("address"))) static void load128(qreg *r, uint32_t a)
{
	const uint8_t *p = mem(a & ~15U);
	int live = 0;
	for (int i = 0; i < 16; i++) {
		const int ok = !__asan_address_is_poisoned(p + i);
		r->b[i] = ok ? p[i] : 0xEE;
		live |= ok;
	}
	if (!live) {
		fprintf(stderr, "pie_emu: 128-bit load of a block with no live byte at %08x\n", a & ~15U);
		abort();
	}
}
#else
static void load128(qreg *r, uint32_t a) { memcpy(r->b, mem(a & ~15U), 16); }
#endif

static inline int64_t sat40(int64_t v)
{
	const int64_t hi = ((int64_t)1 << 39) - 1, lo = -((int64_t)1 << 39);
	return v > hi ? hi : v < lo ? lo : v;
}
static inline int16_t sat16(int64_t v) { return (int16_t)(v > 32767 ? 32767 : v < -32768 ? -32768 : v); }

uint32_t pie_emu_more[4];

/* One complex product of EE.FFT.CMUL.S16.*: x conj(y) >> SAR (even sel). */
static void fcmul(int16_t t[2], const qreg *x, const qreg *y, long sel)
{
	if (sel & 1) { fprintf(stderr, "pie_emu: odd sel8 not modelled\n"); exit(2); }
	const int64_t a = lane16(x, (int)sel), b = lane16(x, (int)sel + 1), c = lane16(y, (int)sel), s = lane16(y, (int)sel + 1);
	t[0] = (int16_t)(uint16_t)((a * c + b * s) >> (sar & 63U)), t[1] = (int16_t)(uint16_t)((b * c - a * s) >> (sar & 63U));
}

/* EE.CMUL.S16 with sel 2 (real parts) or 3 (imaginary parts) of conj(x) y >> SAR; the other lanes stay. */
static void cmul(qreg *z, const qreg *x, const qreg *y, long sel)
{
	const qreg a = *x, b = *y;
	if (sel < 2) { fprintf(stderr, "pie_emu: cmul sel < 2 not modelled\n"); exit(2); }
	for (int i = 0; i < 8; i += 2) {
		const int64_t c = lane16(&a, i), s = lane16(&a, i + 1), re = lane16(&b, i), im = lane16(&b, i + 1);
		set16(z, i + (int)sel - 2, (int16_t)(uint16_t)((sel == 2 ? c * re + s * im : c * im - s * re) >> (sar & 63U)));
	}
}

void pie_emu_call(const char *name, uint32_t arg)
{
	static uint32_t stack[16] __attribute__((aligned(16)));
	int pc = find_label(name);
	if (pc < 0) { fprintf(stderr, "pie_emu: no function %s\n", name); exit(2); }
	memset(ar, 0, sizeof(ar));
	ar[1] = (uint32_t)(uintptr_t)stack, ar[2] = arg;
	memcpy(ar + 3, pie_emu_more, sizeof(pie_emu_more));
	int lbeg = -1, lend = -1;
	uint32_t lcount = 0;
	for (;;) {
		const struct insn *in = &prog[pc];
		const long *v = in->v;
		int next = pc + 1;
		switch (in->op) {
		case ENTRY: break;
		case RETW: return;
		case L32I: ar[v[0]] = *(uint32_t *)mem(ar[v[1]] + (uint32_t)v[2]); break;
		case ADDI: ar[v[0]] = ar[v[1]] + (uint32_t)v[2]; break;
		case MOVI: ar[v[0]] = (uint32_t)v[1]; break;
		case MOV: ar[v[0]] = ar[v[1]]; break;
		case SLLI: ar[v[0]] = ar[v[1]] << v[2]; break;
		case EXTUI: ar[v[0]] = (ar[v[1]] >> v[2]) & (uint32_t)((1ULL << v[3]) - 1); break;
		case OR: ar[v[0]] = ar[v[1]] | ar[v[2]]; break;
		case NEG: ar[v[0]] = 0U - ar[v[1]]; break;
		case SSAI: sar = (unsigned)v[0]; break;
		case BEQZ: if (ar[v[0]] == 0) next = in->target; break;
		case BNEZ: if (ar[v[0]] != 0) next = in->target; break;
		case S32I: *(uint32_t *)mem(ar[v[1]] + (uint32_t)v[2]) = ar[v[0]]; break;
		case S16I: *(uint16_t *)mem(ar[v[1]] + (uint32_t)v[2]) = (uint16_t)ar[v[0]]; break;
		case ADD: case SUB: case ADDX2:
			ar[v[0]] = in->op == ADD ? ar[v[1]] + ar[v[2]] : in->op == SUB ? ar[v[1]] - ar[v[2]] : 2U * ar[v[1]] + ar[v[2]];
			break;
		case ZEROACCX: accx = 0; break;
		case VMULASACCX:
			for (int i = 0; i < 8; i++) accx += (int64_t)lane16(&q[v[0]], i) * lane16(&q[v[1]], i);
			accx = sat40(accx);
			break;
		case SRSACCX: {
			if (v[2] != 0) { fprintf(stderr, "pie_emu: srs.accx sel2 != 0 not modelled\n"); exit(2); }
			accx >>= ar[v[1]] & 63U;
			ar[v[0]] = (uint32_t)(accx > INT32_MAX ? INT32_MAX : accx < INT32_MIN ? INT32_MIN : accx);
			break;
		}
		case MULL: ar[v[0]] = ar[v[1]] * ar[v[2]]; break;
		case CLAMPS: {
			const int32_t x = (int32_t)ar[v[1]], lim = 1 << v[2];
			ar[v[0]] = (uint32_t)(x >= lim ? lim - 1 : x < -lim ? -lim : x);
			break;
		}
		case S8I: *(uint8_t *)mem(ar[v[1]] + (uint32_t)v[2]) = (uint8_t)ar[v[0]]; break;
		case SRAI: ar[v[0]] = (uint32_t)((int32_t)ar[v[1]] >> v[2]); break;
		case SEXT: ar[v[0]] = (uint32_t)((int32_t)(ar[v[1]] << (31 - v[2])) >> (31 - v[2])); break;
		case MOVGEZ:
			if ((int32_t)ar[v[2]] >= 0) ar[v[0]] = ar[v[1]];
			break;
		case MOVI32A: ar[v[1]] = lane32(&q[v[0]], (int)v[2]); break;
		case VLDBC16IP: case VLDBC16XP: case VLDBC8XP: {
			const uint8_t *p = mem(in->op == VLDBC8XP ? ar[v[1]] : ar[v[1]] & ~1U);
			for (int i = 0; i < 16; i++) q[v[0]].b[i] = p[in->op == VLDBC8XP ? 0 : i & 1];
			ar[v[1]] += in->op == VLDBC16IP ? (uint32_t)v[2] : ar[v[2]];
			break;
		}
		case LOOPNEZ:
			if (ar[v[0]] == 0) next = in->target;
			else { lbeg = pc + 1; lend = in->target; lcount = ar[v[0]] - 1; }
			break;
		case MOVI32Q: set32(&q[v[0]], (int)v[2], ar[v[1]]); break;
		case VLD128IP:
			load128(&q[v[0]], ar[v[1]]);
			ar[v[1]] += (uint32_t)v[2];
			break;
		case VST128IP: case VST128XP:
			memcpy(mem(ar[v[1]] & ~15U), q[v[0]].b, 16);
			ar[v[1]] += in->op == VST128IP ? (uint32_t)v[2] : ar[v[2]];
			break;
		case LD128USARIP:
			load128(&q[v[0]], ar[v[1]]);
			sar_byte = ar[v[1]] & 15U;
			ar[v[1]] += (uint32_t)v[2];
			break;
		case VLDBC32IP:
		case VLDBC32XP: {
			const uint32_t w = *(uint32_t *)mem(ar[v[1]] & ~3U);
			for (int i = 0; i < 4; i++) set32(&q[v[0]], i, w);
			ar[v[1]] += in->op == VLDBC32XP ? ar[v[2]] : (uint32_t)v[2];
			break;
		}
		case ZEROQ: memset(&q[v[0]], 0, 16); break;
		case ZEROQACC: memset(qacc, 0, sizeof(qacc)); break;
		case SRCQQUP: {
			uint8_t cat[32];
			memcpy(cat, q[v[1]].b, 16);
			memcpy(cat + 16, q[v[2]].b, 16);
			const qreg s1 = q[v[2]];
			memcpy(q[v[0]].b, cat + sar_byte, 16);
			q[v[1]] = s1;
			break;
		}
		case VZIP16: case VUNZIP16: case VZIP32: case VUNZIP32: {
			const int w = in->op == VZIP32 || in->op == VUNZIP32 ? 4 : 2, n = 16 / w;   /* lane bytes, lanes */
			uint8_t s[32], d[32];
			memcpy(s, q[v[0]].b, 16);
			memcpy(s + 16, q[v[1]].b, 16);
			for (int i = 0; i < 2 * n; i++)   /* zip: lane i of the first to 2 i, of the second to 2 i + 1 */
				if (in->op == VUNZIP16 || in->op == VUNZIP32) memcpy(d + (i / 2 + i % 2 * n) * w, s + i * w, w);
				else memcpy(d + (2 * (i % n) + i / n) * w, s + i * w, w);
			memcpy(q[v[0]].b, d, 16);
			memcpy(q[v[1]].b, d + 16, 16);
			break;
		}
		case VZIP8: {
			const qreg a = q[v[0]], b = q[v[1]];
			for (int i = 0; i < 8; i++) {
				q[v[0]].b[2 * i] = a.b[i];
				q[v[0]].b[2 * i + 1] = b.b[i];
				q[v[1]].b[2 * i] = a.b[8 + i];
				q[v[1]].b[2 * i + 1] = b.b[8 + i];
			}
			break;
		}
		case LDXQ32: {
			const uint32_t a = ar[v[2]] + (uint32_t)(uint16_t)lane16(&q[v[1]], (int)v[4]) * 4U;
			set32(&q[v[0]], (int)v[3], *(uint32_t *)mem(a & ~3U));
			break;
		}
		case VMULAS:
		case VMULASLDIP: {
			const int x = (int)(in->op == VMULAS ? v[0] : v[3]), y = (int)(in->op == VMULAS ? v[1] : v[4]);
			for (int i = 0; i < 8; i++)
				qacc[i] = sat40(qacc[i] + (int64_t)lane16(&q[x], i) * lane16(&q[y], i));
			if (in->op == VMULASLDIP) {
				load128(&q[v[0]], ar[v[1]]);
				ar[v[1]] += (uint32_t)v[2];
			}
			break;
		}
		case LDQAU16IP: {
			const uint16_t *p = mem(ar[v[0]] & ~15U);
			for (int i = 0; i < 8; i++) qacc[i] = p[i];
			ar[v[0]] += (uint32_t)v[1];
			break;
		}
		case SRCMB: {
			if (v[2] != 0) { fprintf(stderr, "pie_emu: srcmb sel2 != 0 not modelled\n"); exit(2); }
			const unsigned sh = ar[v[1]] & 63U;
			for (int i = 0; i < 8; i++) {
				qacc[i] >>= sh;   /* arithmetic (two's complement int64 holding the 40-bit value) */
				set16(&q[v[0]], i, sat16(qacc[i]));
			}
			break;
		}
		case VADDS16: case VMIN16: case VMAX16: case ANDQ: case VMUL16: case VSUBS16: case XORQ: case ORQ: {
			const qreg a = q[v[1]], b = q[v[2]];
			for (int i = 0; i < 8; i++) {
				const int x = lane16(&a, i), y = lane16(&b, i);
				int16_t r;
				switch (in->op) {
				case VADDS16: r = sat16(x + y); break;
				case VSUBS16: r = sat16(x - y); break;
				case XORQ: r = (int16_t)(x ^ y); break;
				case ORQ: r = (int16_t)(x | y); break;
				case VMIN16: r = (int16_t)(x <= y ? x : y); break;
				case VMAX16: r = (int16_t)(x >= y ? x : y); break;
				case VMUL16: r = (int16_t)(uint16_t)(uint32_t)((int32_t)(x * y) >> (sar & 63U)); break;
				default: r = (int16_t)(x & y); break;
				}
				set16(&q[v[0]], i, r);
			}
			break;
		}
		case VSR32:
			for (int i = 0; i < 4; i++) set32(&q[v[0]], i, (uint32_t)((int32_t)lane32(&q[v[1]], i) >> (sar & 31U)));
			break;
		case WURWIDTH: width = ar[v[0]]; break;
		case BITREV:
			for (int i = 0; i < 8; i++) {
				const unsigned a = (ar[v[1]] + (unsigned)i) & ((1U << width) - 1U);
				unsigned r = 0;
				for (unsigned k = 0; k < width; k++) r |= (a >> k & 1U) << (width - 1U - k);
				set16(&q[v[0]], i, (int16_t)(r > a ? r : a));
			}
			ar[v[1]] += 8;
			break;
		case STXQ32:
			*(uint32_t *)mem((ar[v[2]] + (uint32_t)(uint16_t)lane16(&q[v[1]], (int)v[4]) * 4U) & ~3U) = lane32(&q[v[0]], (int)v[3]);
			break;
		case NOPS: break;
		case VMAXLD:	/* q loaded, address, z, x, y */
			for (int i = 0; i < 8; i++) set16(&q[v[2]], i, lane16(&q[v[3]], i) > lane16(&q[v[4]], i) ? lane16(&q[v[3]], i) : lane16(&q[v[4]], i));
			load128(&q[v[0]], ar[v[1]]);
			ar[v[1]] += 16;
			break;
		case SSR: sar = ar[v[0]] & 31U; break;
		case J: next = in->target; break;
		case ADDMI: ar[v[0]] = ar[v[1]] + (uint32_t)v[2]; break;
		case BBCI: if (!(ar[v[0]] >> v[1] & 1U)) next = in->target; break;
		case BNEI: if (ar[v[0]] != (uint32_t)v[1]) next = in->target; break;
		case R2BF: {	/* qa0, qa1, x, y, sel2 */
			const qreg in2[2] = {q[v[2]], q[v[3]]};
			for (int o = 0; o < 2; o++)
				for (int i = 0; i < 4; i++) {
					const int c = i / 2, a = v[4] ? 4 * c + i % 2 : i, x = lane16(&in2[o], a), y = lane16(&in2[o], a + (v[4] ? 2 : 4));
					set16(&q[v[o]], i, (int16_t)(x + y)), set16(&q[v[o]], i + 4, (int16_t)(x - y));
				}
			break;
		}
		case R2BFST: {	/* the difference, x, y, address, shift of the sum */
			const qreg x = q[v[1]], y = q[v[2]];
			for (int i = 0; i < 8; i++) {
				((int16_t *)mem(ar[v[3]] & ~15U))[i] = (int16_t)((lane16(&x, i) + lane16(&y, i)) >> v[4]);
				set16(&q[v[0]], i, (int16_t)(lane16(&x, i) - lane16(&y, i)));
			}
			ar[v[3]] += 16;
			break;
		}
		case FCMULLD: {	/* q loaded, address, step, z, x, y, sel */
			int16_t t[2];
			fcmul(t, &q[v[4]], &q[v[5]], v[6]);
			set16(&q[v[3]], (int)v[6], t[0]), set16(&q[v[3]], (int)v[6] + 1, t[1]);
			load128(&q[v[0]], ar[v[1]]);
			ar[v[1]] += ar[v[2]];
			break;
		}
		case FCMULST: {	/* x, y, qv, address, step, sel, upd4, sar4 */
			int16_t t[2], *to = mem(ar[v[3]] & ~15U);
			const qreg x = q[v[0]], z = q[v[2]];
			fcmul(t, &x, &q[v[1]], v[5]);
			for (int i = 0; i < 6; i++)
				to[i] = v[6] == 0 ? lane16(&z, i) : v[6] == 1 ? (i < 4 ? (int16_t)(lane16(&x, i) >> v[7]) : lane16(&z, i)) :
					i / 2 == 1 ? lane16(&z, i + 2) : (int16_t)(lane16(&x, i / 4 * 2 + i % 2) >> v[7]);
			to[6] = t[0], to[7] = t[1];
			ar[v[3]] += ar[v[4]];
			break;
		}
		case L16UI: ar[v[0]] = *(uint16_t *)mem(ar[v[1]] + (uint32_t)v[2]); break;
		case SRLI: ar[v[0]] = ar[v[1]] >> v[2]; break;
		case VCMPEQ16:
			for (int i = 0; i < 8; i++) set16(&q[v[0]], i, lane16(&q[v[1]], i) == lane16(&q[v[2]], i) ? -1 : 0);
			break;
		case VLDL64: case VLDH64:
			memcpy(q[v[0]].b + (in->op == VLDH64 ? 8 : 0), mem(ar[v[1]] & ~7U), 8);
			ar[v[1]] += (uint32_t)v[2];
			break;
		case CMUL16:
			cmul(&q[v[0]], &q[v[1]], &q[v[2]], v[3]);
			break;
		case CMULLD: case CMULST: case VMULLD: {	/* q loaded or stored, address, z, x, y (, sel) */
			const bool store = in->op == CMULST;
			if (store) memcpy(mem(ar[v[1]] & ~15U), q[v[0]].b, 16);
			if (in->op != VMULLD) cmul(&q[v[2]], &q[v[3]], &q[v[4]], v[5]);
			else
				for (int i = 0; i < 8; i++) set16(&q[v[2]], i, (int16_t)(uint16_t)(uint32_t)((lane16(&q[v[3]], i) * lane16(&q[v[4]], i)) >> (sar & 63U)));
			if (!store) load128(&q[v[0]], ar[v[1]]);
			ar[v[1]] += 16;
			break;
		}
		case VSUBSST:	/* q stored, address, a = x - y */
			memcpy(mem(ar[v[1]] & ~15U), q[v[0]].b, 16);
			for (int i = 0; i < 8; i++) set16(&q[v[2]], i, sat16(lane16(&q[v[3]], i) - lane16(&q[v[4]], i)));
			ar[v[1]] += 16;
			break;
		default:
			fprintf(stderr, "pie_emu: op %d not executable (line %d)\n", in->op, in->line);
			exit(2);
		}
		if (next == lend && lcount > 0 && next == pc + 1) {
			lcount--;
			next = lbeg;
		} else if (next == lend && lcount == 0 && next == pc + 1) {
			lend = -1;
		}
		pc = next;
	}
}
