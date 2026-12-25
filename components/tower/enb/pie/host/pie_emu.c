/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* See pie_emu.h. Only the instructions enb_pie.S and m4/enb_pusch_pie.S use; anything else aborts. */
#include "pie_emu.h"

#include <ctype.h>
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
	ZEROACCX, VMULASACCX, SRSACCX, MULL, CLAMPS, S8I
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
	{"ee.andq", ANDQ}, {"wsr.sar", NOPS}, {"ee.cmul.s16", NOPS},   /* enb_pie_cmulc: parsed, not emulated */
};

struct insn {
	enum op op;
	int n;                  /* operands */
	long v[6];              /* register number (aN -> N, qN -> N) or immediate */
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
static unsigned sar, sar_byte;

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

/* ---- pipeline model: resources AR 0..15, QR 16..23, QACC 24, SAR 25, SAR_BYTE 26 ---- */

enum { R_Q = 16, R_QACC = 24, R_SAR = 25, R_SARB = 26, R_ACCX = 27, NRES = 28 };
static int64_t avail[NRES];    /* def issue cycle + def stage + 1 */
static int64_t cyc;
struct ud { int r, st; };

static void timing(const struct ud *use, int nu, const struct ud *def, int nd, struct pie_emu_stats *st)
{
	int64_t t = cyc + 1;
	for (int i = 0; i < nu; i++)
		if (avail[use[i].r] - use[i].st > t) t = avail[use[i].r] - use[i].st;
	if (st) st->stalls += (uint64_t)(t - cyc - 1);
	cyc = t;
	for (int i = 0; i < nd; i++) avail[def[i].r] = t + def[i].st + 1;
}

#define U(r, s) {(r), (s)}
#define T(...) do { const struct ud u_[] = {__VA_ARGS__}; nu = (int)(sizeof(u_) / sizeof(u_[0])); memcpy(uu, u_, sizeof(u_)); } while (0)
#define D(...) do { const struct ud d_[] = {__VA_ARGS__}; nd = (int)(sizeof(d_) / sizeof(d_[0])); memcpy(dd, d_, sizeof(d_)); } while (0)

void pie_emu_call(const char *name, uint32_t arg, struct pie_emu_stats *st)
{
	int pc = find_label(name);
	if (pc < 0) { fprintf(stderr, "pie_emu: no function %s\n", name); exit(2); }
	memset(ar, 0, sizeof(ar));
	memset(avail, 0, sizeof(avail));
	ar[2] = arg;
	cyc = 0;
	int lbeg = -1, lend = -1;
	uint32_t lcount = 0;
	const int64_t c0 = cyc;
	for (;;) {
		const struct insn *in = &prog[pc];
		const long *v = in->v;
		struct ud uu[8], dd[8];
		int nu = 0, nd = 0, next = pc + 1;
		if (st) st->insns++;
		switch (in->op) {
		case ENTRY: break;
		case RETW:
			if (st) st->cycles += (uint64_t)(cyc - c0);
			return;
		case L32I: T(U(v[1], 1)); D(U(v[0], 2)); ar[v[0]] = *(uint32_t *)mem(ar[v[1]] + (uint32_t)v[2]); break;
		case ADDI: T(U(v[1], 1)); D(U(v[0], 1)); ar[v[0]] = ar[v[1]] + (uint32_t)v[2]; break;
		case MOVI: D(U(v[0], 1)); ar[v[0]] = (uint32_t)v[1]; break;
		case MOV: T(U(v[1], 1)); D(U(v[0], 1)); ar[v[0]] = ar[v[1]]; break;
		case SLLI: T(U(v[1], 1)); D(U(v[0], 1)); ar[v[0]] = ar[v[1]] << v[2]; break;
		case EXTUI: T(U(v[1], 1)); D(U(v[0], 1)); ar[v[0]] = (ar[v[1]] >> v[2]) & (uint32_t)((1ULL << v[3]) - 1); break;
		case OR: T(U(v[1], 1), U(v[2], 1)); D(U(v[0], 1)); ar[v[0]] = ar[v[1]] | ar[v[2]]; break;
		case NEG: T(U(v[1], 1)); D(U(v[0], 1)); ar[v[0]] = 0U - ar[v[1]]; break;
		case SSAI: D(U(R_SAR, 1)); sar = (unsigned)v[0]; break;
		case BEQZ:
			T(U(v[0], 1));
			if (ar[v[0]] == 0) { next = in->target; cyc += 2; }
			break;
		case BNEZ:
			T(U(v[0], 1));
			if (ar[v[0]] != 0) { next = in->target; cyc += 2; }
			break;
		case S32I: T(U(v[0], 1), U(v[1], 1)); *(uint32_t *)mem(ar[v[1]] + (uint32_t)v[2]) = ar[v[0]]; break;
		case S16I: T(U(v[0], 1), U(v[1], 1)); *(uint16_t *)mem(ar[v[1]] + (uint32_t)v[2]) = (uint16_t)ar[v[0]]; break;
		case ADD: case SUB: case ADDX2:
			T(U(v[1], 1), U(v[2], 1)); D(U(v[0], 1));
			ar[v[0]] = in->op == ADD ? ar[v[1]] + ar[v[2]] : in->op == SUB ? ar[v[1]] - ar[v[2]] : 2U * ar[v[1]] + ar[v[2]];
			break;
		case ZEROACCX: D(U(R_ACCX, 1)); accx = 0; break;
		case VMULASACCX:
			T(U(R_Q + v[0], 1), U(R_Q + v[1], 1), U(R_ACCX, 2)); D(U(R_ACCX, 2));
			for (int i = 0; i < 8; i++) accx += (int64_t)lane16(&q[v[0]], i) * lane16(&q[v[1]], i);
			accx = sat40(accx);
			break;
		case SRSACCX: {
			if (v[2] != 0) { fprintf(stderr, "pie_emu: srs.accx sel2 != 0 not modelled\n"); exit(2); }
			T(U(v[1], 1), U(R_ACCX, 1)); D(U(v[0], 2), U(R_ACCX, 1));
			accx >>= ar[v[1]] & 63U;
			ar[v[0]] = (uint32_t)(accx > INT32_MAX ? INT32_MAX : accx < INT32_MIN ? INT32_MIN : accx);
			break;
		}
		case MULL: T(U(v[1], 1), U(v[2], 1)); D(U(v[0], 2)); ar[v[0]] = ar[v[1]] * ar[v[2]]; break;
		case CLAMPS: {
			T(U(v[1], 1)); D(U(v[0], 1));
			const int32_t x = (int32_t)ar[v[1]], lim = 1 << v[2];
			ar[v[0]] = (uint32_t)(x >= lim ? lim - 1 : x < -lim ? -lim : x);
			break;
		}
		case S8I: T(U(v[0], 1), U(v[1], 1)); *(uint8_t *)mem(ar[v[1]] + (uint32_t)v[2]) = (uint8_t)ar[v[0]]; break;
		case SRAI: T(U(v[1], 1)); D(U(v[0], 1)); ar[v[0]] = (uint32_t)((int32_t)ar[v[1]] >> v[2]); break;
		case SEXT: T(U(v[1], 1)); D(U(v[0], 1)); ar[v[0]] = (uint32_t)((int32_t)(ar[v[1]] << (31 - v[2])) >> (31 - v[2])); break;
		case MOVGEZ:
			T(U(v[0], 1), U(v[1], 1), U(v[2], 1)); D(U(v[0], 1));
			if ((int32_t)ar[v[2]] >= 0) ar[v[0]] = ar[v[1]];
			break;
		case MOVI32A: T(U(R_Q + v[0], 1)); D(U(v[1], 1)); ar[v[1]] = lane32(&q[v[0]], (int)v[2]); break;
		case VLDBC16IP: case VLDBC16XP: case VLDBC8XP: {
			if (in->op == VLDBC16IP) T(U(v[1], 1));
			else T(U(v[1], 1), U(v[2], 1));
			D(U(R_Q + v[0], 2), U(v[1], 1));
			const uint8_t *p = mem(in->op == VLDBC8XP ? ar[v[1]] : ar[v[1]] & ~1U);
			for (int i = 0; i < 16; i++) q[v[0]].b[i] = p[in->op == VLDBC8XP ? 0 : i & 1];
			ar[v[1]] += in->op == VLDBC16IP ? (uint32_t)v[2] : ar[v[2]];
			break;
		}
		case LOOPNEZ:
			T(U(v[0], 1));
			if (ar[v[0]] == 0) { next = in->target; cyc += 2; }
			else { lbeg = pc + 1; lend = in->target; lcount = ar[v[0]] - 1; }
			break;
		case MOVI32Q: T(U(v[1], 1)); D(U(R_Q + v[0], 1)); set32(&q[v[0]], (int)v[2], ar[v[1]]); break;
		case VLD128IP:
			T(U(v[1], 1)); D(U(R_Q + v[0], 2), U(v[1], 1));
			load128(&q[v[0]], ar[v[1]]);
			ar[v[1]] += (uint32_t)v[2];
			break;
		case VST128IP: case VST128XP:
			if (in->op == VST128IP) T(U(R_Q + v[0], 1), U(v[1], 1));
			else T(U(R_Q + v[0], 1), U(v[1], 1), U(v[2], 1));
			D(U(v[1], 1));
			memcpy(mem(ar[v[1]] & ~15U), q[v[0]].b, 16);
			ar[v[1]] += in->op == VST128IP ? (uint32_t)v[2] : ar[v[2]];
			break;
		case LD128USARIP:
			T(U(v[1], 1)); D(U(R_Q + v[0], 2), U(v[1], 1), U(R_SARB, 1));
			load128(&q[v[0]], ar[v[1]]);
			sar_byte = ar[v[1]] & 15U;
			ar[v[1]] += (uint32_t)v[2];
			break;
		case VLDBC32IP:
		case VLDBC32XP: {
			if (in->op == VLDBC32XP) T(U(v[1], 1), U(v[2], 1));
			else T(U(v[1], 1));
			D(U(R_Q + v[0], 2), U(v[1], 1));
			const uint32_t w = *(uint32_t *)mem(ar[v[1]] & ~3U);
			for (int i = 0; i < 4; i++) set32(&q[v[0]], i, w);
			ar[v[1]] += in->op == VLDBC32XP ? ar[v[2]] : (uint32_t)v[2];
			break;
		}
		case ZEROQ: D(U(R_Q + v[0], 1)); memset(&q[v[0]], 0, 16); break;
		case ZEROQACC: D(U(R_QACC, 1)); memset(qacc, 0, sizeof(qacc)); break;
		case SRCQQUP: {
			T(U(R_Q + v[1], 1), U(R_Q + v[2], 1), U(R_SARB, 1)); D(U(R_Q + v[0], 1), U(R_Q + v[1], 1));
			uint8_t cat[32];
			memcpy(cat, q[v[1]].b, 16);
			memcpy(cat + 16, q[v[2]].b, 16);
			const qreg s1 = q[v[2]];
			memcpy(q[v[0]].b, cat + sar_byte, 16);
			q[v[1]] = s1;
			break;
		}
		case VZIP16: case VUNZIP16: case VZIP32: {
			T(U(R_Q + v[0], 1), U(R_Q + v[1], 1)); D(U(R_Q + v[0], 1), U(R_Q + v[1], 1));
			const int w = in->op == VZIP32 ? 4 : 2, n = 16 / w;   /* lane bytes, lanes */
			uint8_t s[32], d[32];
			memcpy(s, q[v[0]].b, 16);
			memcpy(s + 16, q[v[1]].b, 16);
			for (int i = 0; i < 2 * n; i++)   /* zip: lane i of the first to 2 i, of the second to 2 i + 1 */
				if (in->op == VUNZIP16) memcpy(d + (i / 2 + i % 2 * n) * w, s + i * w, w);
				else memcpy(d + (2 * (i % n) + i / n) * w, s + i * w, w);
			memcpy(q[v[0]].b, d, 16);
			memcpy(q[v[1]].b, d + 16, 16);
			break;
		}
		case VZIP8: {
			T(U(R_Q + v[0], 1), U(R_Q + v[1], 1)); D(U(R_Q + v[0], 1), U(R_Q + v[1], 1));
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
			T(U(R_Q + v[1], 1), U(v[2], 1)); D(U(R_Q + v[0], 2));
			const uint32_t a = ar[v[2]] + (uint32_t)(uint16_t)lane16(&q[v[1]], (int)v[4]) * 4U;
			set32(&q[v[0]], (int)v[3], *(uint32_t *)mem(a & ~3U));
			break;
		}
		case VMULAS:
		case VMULASLDIP: {
			const int x = (int)(in->op == VMULAS ? v[0] : v[3]), y = (int)(in->op == VMULAS ? v[1] : v[4]);
			if (in->op == VMULAS) {
				T(U(R_Q + x, 1), U(R_Q + y, 1), U(R_QACC, 2));
				D(U(R_QACC, 2));
			} else {
				T(U(v[1], 1), U(R_Q + x, 1), U(R_Q + y, 1), U(R_QACC, 2));
				D(U(R_Q + v[0], 2), U(v[1], 1), U(R_QACC, 2));
			}
			for (int i = 0; i < 8; i++)
				qacc[i] = sat40(qacc[i] + (int64_t)lane16(&q[x], i) * lane16(&q[y], i));
			if (in->op == VMULASLDIP) {
				load128(&q[v[0]], ar[v[1]]);
				ar[v[1]] += (uint32_t)v[2];
			}
			break;
		}
		case LDQAU16IP: {
			T(U(v[0], 1)); D(U(v[0], 1), U(R_QACC, 2));
			const uint16_t *p = mem(ar[v[0]] & ~15U);
			for (int i = 0; i < 8; i++) qacc[i] = p[i];
			ar[v[0]] += (uint32_t)v[1];
			break;
		}
		case SRCMB: {
			T(U(v[1], 1), U(R_QACC, 1)); D(U(R_Q + v[0], 1), U(R_QACC, 1));
			if (v[2] != 0) { fprintf(stderr, "pie_emu: srcmb sel2 != 0 not modelled\n"); exit(2); }
			const unsigned sh = ar[v[1]] & 63U;
			for (int i = 0; i < 8; i++) {
				qacc[i] >>= sh;   /* arithmetic (two's complement int64 holding the 40-bit value) */
				set16(&q[v[0]], i, sat16(qacc[i]));
			}
			break;
		}
		case VADDS16: case VMIN16: case VMAX16: case ANDQ: case VMUL16: case VSUBS16: case XORQ: case ORQ: {
			if (in->op == VMUL16) {
				T(U(R_Q + v[1], 1), U(R_Q + v[2], 1), U(R_SAR, 1));
				D(U(R_Q + v[0], 2));
			} else {
				T(U(R_Q + v[1], 1), U(R_Q + v[2], 1));
				D(U(R_Q + v[0], 1));
			}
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
			T(U(R_Q + v[1], 1), U(R_SAR, 1)); D(U(R_Q + v[0], 1));
			for (int i = 0; i < 4; i++) set32(&q[v[0]], i, (uint32_t)((int32_t)lane32(&q[v[1]], i) >> (sar & 31U)));
			break;
		default:
			fprintf(stderr, "pie_emu: op %d not executable (line %d)\n", in->op, in->line);
			exit(2);
		}
		timing(uu, nu, dd, nd, st);
		if (next == lend && lcount > 0 && next == pc + 1) {
			lcount--;
			next = lbeg;
		} else if (next == lend && lcount == 0 && next == pc + 1) {
			lend = -1;
		}
		pc = next;
	}
}
