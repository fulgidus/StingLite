/* SPDX-License-Identifier: AGPL-3.0-or-later */
/*
 * ESP32-S3 PIE cores of the tower's staging (contracts and C wrappers: enb_pie.h, enb_pie.c).
 *
 * void enb_pie_expand_core(const struct enb_pie_expand_job *job);
 *   job: +0 src (any alignment), +4 dst (16-byte aligned), +8 nblk, +12 lut (256 words).
 *   dst[k] = lut[src[k]], 16 a block: the 16 bytes (EE.LD.128.USAR + EE.SRC.Q.QUP: any alignment) zipped with
 *   zero into 16-bit indices, then one EE.LDXQ.32 (address lut + 4 * index) per word. 24 instructions a block.
 *
 * void enb_pie_mix_core(const struct enb_pie_mix_job *job);
 *   job: +0 x, +4 dst, +8 ngroups, +12 coef, +16 ctl, +20 rnd, +24 k, +28 sat, +32 skip (bytes between groups).
 *   Per group of 4 words: QACC = 2^11 + sum over taps t = 0..2 of broadcast x[t] times the entry's lane weights;
 *   >> 12 (floor, as the C path); + the stored part's int16 pair (read from dst); clamp to +-sat; packed to
 *   I 9:0, Q 19:10 as lte_phy's pie_pack; stored over the pairs. x then steps by ctl. 19 instructions a group.
 *
 * void enb_pie_zip_core(const struct enb_pie_expand_job *job);
 *   Words 0..7 of each of the nblk blocks of 8 at dst become 0 4 1 5 2 6 3 7 (three times: the identity).
 *
 * void enb_pie_cmulc(int16_t *z, const int16_t *x, const int16_t *y, unsigned nvec, unsigned sar);
 *   z = x conj(y) >> sar, nvec vectors of 4 complex, all 16-byte aligned. 5 a vector. EE.CMUL.S16 qz, qa, qb modes
 *   2, 3 give conj(qa) qb (measured on the chip), so y goes first. The products wrap, they do not saturate.
 *
 * All clobber q0..q7, QACC, SAR, SAR_BYTE. The caller enables the vector unit (FreeRTOS does, per task).
 * Counted, not measured: stall-free by the operand stages of TRM table 1.7-2 except one per expand block (the
 * last EE.LDXQ.32 before its store), so 25 and 19 cycles; multiplier-resource hazards not modelled.
 */

	.section .text.enb_pie, "ax"
	.align 4
	.global enb_pie_expand_core
	.type enb_pie_expand_core, @function
enb_pie_expand_core:
	entry	a1, 32
	l32i	a3, a2, 8		/* nblk */
	beqz	a3, .Lexp_ret
	l32i	a4, a2, 0		/* src */
	l32i	a5, a2, 4		/* dst */
	l32i	a6, a2, 12		/* lut */
	ee.ld.128.usar.ip	q0, a4, 16	/* aligned block 0; SAR_BYTE = src & 15 */
	loopnez	a3, .Lexp_end
	ee.vld.128.ip	q1, a4, 16	/* the next aligned block */
	ee.zero.q	q3
	ee.src.q.qup	q2, q0, q1	/* q2 = the 16 source bytes; q0 = q1 */
	ee.vzip.8	q2, q3		/* q2 = bytes 0..7, q3 = bytes 8..15, as 16-bit lanes */
	ee.ldxq.32	q4, q2, a6, 0, 0
	ee.ldxq.32	q4, q2, a6, 1, 1
	ee.ldxq.32	q4, q2, a6, 2, 2
	ee.ldxq.32	q4, q2, a6, 3, 3
	ee.ldxq.32	q5, q2, a6, 0, 4
	ee.ldxq.32	q5, q2, a6, 1, 5
	ee.vst.128.ip	q4, a5, 16
	ee.ldxq.32	q5, q2, a6, 2, 6
	ee.ldxq.32	q5, q2, a6, 3, 7
	ee.ldxq.32	q6, q3, a6, 0, 0
	ee.ldxq.32	q6, q3, a6, 1, 1
	ee.vst.128.ip	q5, a5, 16
	ee.ldxq.32	q6, q3, a6, 2, 2
	ee.ldxq.32	q6, q3, a6, 3, 3
	ee.ldxq.32	q7, q3, a6, 0, 4
	ee.ldxq.32	q7, q3, a6, 1, 5
	ee.vst.128.ip	q6, a5, 16
	ee.ldxq.32	q7, q3, a6, 2, 6
	ee.ldxq.32	q7, q3, a6, 3, 7
	ee.vst.128.ip	q7, a5, 16
.Lexp_end:
.Lexp_ret:
	retw.n
	.size enb_pie_expand_core, . - enb_pie_expand_core

	.align 4
	.global enb_pie_mix_core
	.type enb_pie_mix_core, @function
enb_pie_mix_core:
	entry	a1, 32
	l32i	a3, a2, 8		/* ngroups */
	beqz	a3, .Lmix_ret
	l32i	a4, a2, 0		/* x */
	l32i	a5, a2, 4		/* dst: pairs in, words out */
	l32i	a6, a2, 12		/* coef */
	l32i	a7, a2, 16		/* ctl */
	l32i	a13, a2, 20		/* rnd */
	l32i	a11, a2, 24		/* k */
	l32i	a12, a2, 28		/* sat */
	l32i	a14, a2, 32		/* skip */
	addi	a14, a14, 16
	extui	a8, a12, 0, 16
	slli	a9, a12, 16
	or	a8, a8, a9		/* sat in both halves */
	ee.movi.32.q	q5, a8, 0
	ee.movi.32.q	q5, a8, 1
	ee.movi.32.q	q5, a8, 2
	ee.movi.32.q	q5, a8, 3
	neg	a12, a12
	extui	a8, a12, 0, 16
	slli	a9, a12, 16
	or	a8, a8, a9		/* -sat in both halves */
	ee.movi.32.q	q6, a8, 0
	ee.movi.32.q	q6, a8, 1
	ee.movi.32.q	q6, a8, 2
	ee.movi.32.q	q6, a8, 3
	movi	a8, 1
	slli	a8, a8, 20
	addi	a8, a8, -1		/* 0xfffff */
	ee.movi.32.q	q7, a8, 0
	ee.movi.32.q	q7, a8, 1
	ee.movi.32.q	q7, a8, 2
	ee.movi.32.q	q7, a8, 3
	movi	a8, 12			/* SRCMB shift */
	ssai	6			/* VMUL and VSR.32 shift */
	ee.vld.128.ip	q2, a6, 16	/* tap 0 weights of the first group */
	ee.ldqa.u16.128.ip	a13, 0	/* QACC = 2^11 */
	loopnez	a3, .Lmix_end
	ee.vldbc.32.ip	q0, a4, 4	/* x[0] */
	ee.vldbc.32.ip	q1, a4, 4	/* x[1] */
	l32i	a9, a7, 0		/* 4 * advance - 8 */
	ee.vmulas.s16.qacc.ld.ip	q3, a6, 16, q0, q2	/* tap 0; load tap 1 */
	ee.vldbc.32.xp	q0, a4, a9	/* x[2]; x -> the next group's x[0] */
	ee.vmulas.s16.qacc.ld.ip	q4, a6, 16, q1, q3	/* tap 1; load tap 2 */
	addi	a7, a7, 4
	ee.vmulas.s16.qacc.ld.ip	q2, a6, 16, q0, q4	/* tap 2; the next group's tap 0 */
	ee.vld.128.ip	q4, a5, 0	/* the stored part's I,Q pairs */
	ee.vld.128.ip	q1, a11, 0	/* pack multipliers */
	ee.srcmb.s16.qacc	q0, a8, 0	/* PBCH, (sum + 2^11) >> 12 */
	ee.vadds.s16	q0, q0, q4
	ee.vmin.s16	q0, q0, q5
	ee.vmax.s16	q0, q0, q6
	ee.vmul.s16	q0, q0, q1	/* I << 6 (low half), Q */
	ee.ldqa.u16.128.ip	a13, 0	/* the next group's QACC = 2^11 */
	ee.vsr.32	q0, q0
	ee.andq	q0, q0, q7
	ee.vst.128.xp	q0, a5, a14
.Lmix_end:
.Lmix_ret:
	retw.n
	.size enb_pie_mix_core, . - enb_pie_mix_core

	.align 4
	.global enb_pie_zip_core
	.type enb_pie_zip_core, @function
enb_pie_zip_core:
	entry	a1, 32
	l32i	a3, a2, 4		/* dst */
	l32i	a4, a2, 8		/* nblk */
	mov	a5, a3
	loopnez	a4, .Lzip_end
	ee.vld.128.ip	q0, a3, 16
	ee.vld.128.ip	q1, a3, 16
	ee.vzip.32	q0, q1
	ee.vst.128.ip	q0, a5, 16
	ee.vst.128.ip	q1, a5, 16
.Lzip_end:
	retw.n
	.size enb_pie_zip_core, . - enb_pie_zip_core

	.align 4
	.global enb_pie_cmulc
	.type enb_pie_cmulc, @function
enb_pie_cmulc:
	entry	a1, 32
	wsr.sar	a6
	loopnez	a5, .Lcm_end
	ee.vld.128.ip	q0, a3, 16
	ee.vld.128.ip	q1, a4, 16
	ee.cmul.s16	q2, q1, q0, 2
	ee.cmul.s16	q2, q1, q0, 3
	ee.vst.128.ip	q2, a2, 16
.Lcm_end:
	retw.n
	.size enb_pie_cmulc, . - enb_pie_cmulc
