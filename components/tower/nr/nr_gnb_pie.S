/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* void nr_gnb_fold(const int16_t *x, int32_t *out, const int16_t *taps, int pairs): the preamble's decimation by 12.5 (nr_gnb_ul.c has it in C).
 * x: I, Q of a sample each 4 bytes, any alignment; every 25 samples two sums of 16 products: samples 0 to 15 and 12 to 27, against 4 vectors for
 * the real and 4 for the imaginary part each (taps: 16 vectors, 16-byte aligned). Clobbers q0 to q7, ACCX, SAR_BYTE. */
	.macro half
	ee.ld.128.usar.ip	q4, a7, 16
	ee.vld.128.ip	q5, a7, 16
	ee.src.q	q0, q4, q5
	ee.vld.128.ip	q4, a7, 16
	ee.src.q	q1, q5, q4
	ee.vld.128.ip	q5, a7, 16
	ee.src.q	q2, q4, q5
	ee.vld.128.ip	q4, a7, 16
	ee.src.q	q3, q5, q4
	ee.zero.accx
	ee.vld.128.ip	q6, a6, 16
	ee.vmulas.s16.accx.ld.ip	q7, a6, 16, q0, q6
	ee.vmulas.s16.accx.ld.ip	q6, a6, 16, q1, q7
	ee.vmulas.s16.accx.ld.ip	q7, a6, 16, q2, q6
	ee.vmulas.s16.accx.ld.ip	q6, a6, 16, q3, q7
	ee.srs.accx	a8, a9, 0
	s32i	a8, a3, 0
	ee.zero.accx
	ee.vmulas.s16.accx.ld.ip	q7, a6, 16, q0, q6
	ee.vmulas.s16.accx.ld.ip	q6, a6, 16, q1, q7
	ee.vmulas.s16.accx.ld.ip	q7, a6, 16, q2, q6
	ee.vmulas.s16.accx	q3, q7
	ee.srs.accx	a8, a9, 0
	s32i	a8, a3, 4
	addi	a3, a3, 8
	.endm

	.section .text.nr_gnb_fold, "ax"
	.align 4
	.global nr_gnb_fold
	.type nr_gnb_fold, @function
nr_gnb_fold:
	entry	a1, 32
	movi	a9, 0
	loopnez	a5, .Lfold_end
	mov	a6, a4
	mov	a7, a2
	half
	addi	a7, a2, 48
	half
	addi	a2, a2, 100
.Lfold_end:
	retw.n
	.size nr_gnb_fold, . - nr_gnb_fold
