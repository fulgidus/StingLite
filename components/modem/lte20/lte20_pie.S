/* SPDX-License-Identifier: AGPL-3.0-or-later */
/*
 * Vector kernels of the 20 MHz receiver (PIE). C models in lte20_front.c.
 * void l20_unpack_pie(uint32_t *words, int quads);
 *   4 * quads raw words (16-byte aligned; I 19:10, Q 9:0) become int16 I/Q pairs in place.
 * const int16_t *l20_resamp_pie(const int16_t *x, int16_t *out, const int16_t *coef,
 *                               const int32_t *step, int groups, int down);
 *   40 -> 30.72 MS/s polyphase filter, 4 outputs a group (12 inputs x coefficient vectors in QACC, >> down,
 *   saturated). coef: l20_resamp_groups[g]; step: l20_resamp_step + g. Returns x after the last group.
 */
	.section .text.l20_unpack_pie, "ax"
	.align 4
	.global l20_unpack_pie
	.type l20_unpack_pie, @function
l20_unpack_pie:
	entry	a1, 32
	beqz	a3, .Lunpack_ret
	movi	a4, 1
	slli	a4, a4, 16
	addi	a4, a4, -1		/* 0x0000ffff */
	ee.movi.32.q	q3, a4, 0
	ee.movi.32.q	q3, a4, 1
	ee.movi.32.q	q3, a4, 2
	ee.movi.32.q	q3, a4, 3
	loopnez	a3, .Lunpack_end
	ee.vld.128.ip	q0, a2, 0
	ssai	22
	ee.vsl.32	q1, q0		/* Q at the top */
	ssai	6
	ee.vsr.32	q1, q1		/* Q, sign extended, in bits 31:16 */
	ssai	12
	ee.vsl.32	q2, q0		/* I at the top */
	ssai	22
	ee.vsr.32	q2, q2		/* I, sign extended */
	ee.andq	q2, q2, q3
	ee.orq	q1, q1, q2
	ee.vst.128.ip	q1, a2, 16
.Lunpack_end:
.Lunpack_ret:
	retw.n
	.size l20_unpack_pie, . - l20_unpack_pie

	.macro resamp_pair
	ee.vldbc.32.ip	q0, a2, 4
	ee.vmulas.s16.qacc.ld.ip	q2, a4, 16, q1, q3
	ee.vldbc.32.ip	q1, a2, 4
	ee.vmulas.s16.qacc.ld.ip	q3, a4, 16, q0, q2
	.endm

	.section .text.l20_resamp_pie, "ax"
	.align 4
	.global l20_resamp_pie
	.type l20_resamp_pie, @function
l20_resamp_pie:
	entry	a1, 32
	beqz	a6, .Lresamp_ret
	ee.vld.128.ip	q2, a4, 16	/* coefficients of input 0 */
	loopnez	a6, .Lresamp_end
	ee.zero.qacc
	ee.vldbc.32.ip	q0, a2, 4	/* input 0 */
	ee.vldbc.32.ip	q1, a2, 4	/* input 1 */
	ee.vmulas.s16.qacc.ld.ip	q3, a4, 16, q0, q2	/* input 0; coefficients of 1 */
	resamp_pair			/* loads inputs 2, 3; products 1, 2 */
	resamp_pair			/* 4, 5; 3, 4 */
	resamp_pair			/* 6, 7; 5, 6 */
	resamp_pair			/* 8, 9; 7, 8 */
	resamp_pair			/* 10, 11; 9, 10 */
	l32i	a8, a5, 0		/* 4 * advance - 48 */
	addi	a5, a5, 4
	ee.vmulas.s16.qacc.ld.ip	q2, a4, 16, q1, q3	/* input 11; the next group's first */
	add	a2, a2, a8
	ee.srcmb.s16.qacc	q4, a7, 0
	ee.vst.128.ip	q4, a3, 16
.Lresamp_end:
.Lresamp_ret:
	retw.n
	.size l20_resamp_pie, . - l20_resamp_pie

/*
 * void l20_vit_pie(int16_t *m, const int16_t *y, int steps, uint8_t *trace, const int16_t *sign,
 *                  int16_t *tmp);
 *   ACS of the 64-state tail-biting code over `steps` (even) steps. m: 64 metrics (aligned, in place);
 *   y: 3 values a step; trace: 64 bytes a step, 0xff where the survivor came from the odd old state (order 0..15,
 *   32..47, 16..31, 48..63); sign as vit_sign; tmp: 96 int16. Model: l20_vit_ref (lte20_pdcch.c).
 */
/* Butterflies 8 k .. 8 k + 7: old metrics a8, branch metrics a11, new low a9, high a12; decisions to MLO, MHI. */
	.macro vit_bfly MLO, MHI
	ee.vld.128.ip	q0, a11, 16
	ee.vld.128.ip	q1, a8, 16
	ee.vld.128.ip	q2, a8, 16
	ee.vunzip.16	q1, q2		/* q1: even old states, q2: odd */
	ee.vadds.s16	q3, q1, q0
	ee.vsubs.s16	q4, q2, q0
	ee.vcmp.gt.s16	\MLO, q4, q3
	ee.vmax.s16	q3, q3, q4
	ee.vst.128.ip	q3, a9, 16
	ee.vsubs.s16	q1, q1, q0
	ee.vadds.s16	q2, q2, q0
	ee.vcmp.gt.s16	\MHI, q2, q1
	ee.vmax.s16	q1, q1, q2
	ee.vst.128.ip	q1, a12, 16
	.endm

	.macro vit_pair
	vit_bfly q5, q6
	vit_bfly q7, q3
	ee.vunzip.8	q5, q7
	ee.vst.128.ip	q5, a5, 16
	ee.vunzip.8	q6, q3
	ee.vst.128.ip	q6, a5, 16
	.endm

	/* One step from the metrics at IN to those at OUT. */
	.macro vit_step IN, OUT
	ee.vldbc.16.ip	q5, a3, 2
	ee.vldbc.16.ip	q6, a3, 2
	ee.vldbc.16.ip	q7, a3, 2
	mov	a10, a6
	addi	a11, a7, 128
	.rept 4
	ee.vld.128.ip	q0, a10, 16
	ee.vld.128.ip	q1, a10, 16
	ee.vld.128.ip	q2, a10, 16
	ee.vmul.s16	q0, q0, q5
	ee.vmul.s16	q1, q1, q6
	ee.vmul.s16	q2, q2, q7
	ee.vadds.s16	q0, q0, q1
	ee.vadds.s16	q0, q0, q2
	ee.vst.128.ip	q0, a11, 16
	.endr
	addi	a11, a7, 128
	mov	a8, \IN
	mov	a9, \OUT
	addi	a12, \OUT, 64
	vit_pair
	vit_pair
	.endm

	.section .text.l20_vit_pie, "ax"
	.align 4
	.global l20_vit_pie
	.type l20_vit_pie, @function
l20_vit_pie:
	entry	a1, 32
	srli	a4, a4, 1
	beqz	a4, .Lvit_ret
	ssai	0
.Lvit_loop:
	vit_step a2, a7
	vit_step a7, a2
	addi	a4, a4, -1
	bnez	a4, .Lvit_far
.Lvit_ret:
	retw.n
.Lvit_far:
	j	.Lvit_loop
	.size l20_vit_pie, . - l20_vit_pie
