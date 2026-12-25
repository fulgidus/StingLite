/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* enb_ctrl.c's 48:125 resampler on the ESP32-S3's vector unit: contract in enb_ctrl.h. Per output: 8 complex samples
 * split into Q and I, each times the 8 taps, scaled, clamped to 4 bits; 32 instructions, 34 cycles. */
	.section .text.enb_ctrl_pie, "ax"
	.align 4
	.global enb_ctrl_resamp_core
	.type enb_ctrl_resamp_core, @function
enb_ctrl_resamp_core:
	entry	a1, 32
	l32i	a3, a2, 0		/* x */
	l32i	a4, a2, 4		/* taps */
	l32i	a5, a2, 8		/* dst */
	l32i	a6, a2, 12		/* n */
	l32i	a7, a2, 16		/* p */
	l32i	a8, a2, 20		/* gain */
	movi	a9, 12
	movi	a10, 1
	slli	a10, a10, 19
	loopnez	a6, .Lres_end
	ee.ld.128.usar.ip	q0, a3, 16
	ee.vld.128.ip	q1, a3, 16
	ee.vld.128.ip	q2, a3, -32
	ee.vld.128.ip	q6, a4, 16
	ee.src.q.qup	q3, q0, q1
	ee.src.q.qup	q4, q0, q2
	ee.vunzip.16	q3, q4		/* Q, I: the grid was swapped for the inverse FFT */
	ee.zero.accx
	ee.vmulas.s16.accx	q3, q6
	ee.srs.accx	a11, a9, 0
	ee.zero.accx
	ee.vmulas.s16.accx	q4, q6
	ee.srs.accx	a12, a9, 0
	mull	a11, a11, a8
	mull	a12, a12, a8
	addi	a7, a7, 48
	add	a11, a11, a10
	add	a12, a12, a10
	srai	a11, a11, 16
	srai	a12, a12, 16
	clamps	a11, a11, 7
	clamps	a12, a12, 7
	extui	a11, a11, 4, 4
	extui	a12, a12, 4, 4
	slli	a11, a11, 4
	or	a12, a12, a11
	s8i	a12, a5, 0
	addi	a5, a5, 1
	addi	a13, a7, -125
	addi	a14, a3, 4
	movgez	a7, a13, a13
	movgez	a3, a14, a13
.Lres_end:
	retw.n
	.size enb_ctrl_resamp_core, . - enb_ctrl_resamp_core
