/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* ESP32-S3 PIE kernels of the PUSCH receiver: contracts in enb_pusch_pie.h. In flash (the loops fit the cache). */

	.section .text.enb_pusch_pie, "ax"

/* 3 instructions per vector. */
	.align 4
	.global enb_pusch_corr_core
	.type enb_pusch_corr_core, @function
enb_pusch_corr_core:
	entry	a1, 32
	l32i	a3, a2, 0		/* z */
	l32i	a4, a2, 4		/* q */
	l32i	a5, a2, 8		/* lanes */
	l32i	a6, a2, 12		/* shift */
	movi	a7, 34
	movi	a9, 2
.Lcorr_pass:
	mov	a8, a3
	ee.zero.qacc
	ee.ld.128.usar.ip	q0, a8, 16
	ee.vld.128.ip	q1, a8, 16
	loopnez	a7, .Lcorr_end
	ee.vld.128.ip	q3, a4, 16
	ee.src.q.qup	q2, q0, q1	/* the 8 samples; q0 = q1 */
	ee.vmulas.s16.qacc.ld.ip	q1, a8, 16, q2, q3
.Lcorr_end:
	ee.srcmb.s16.qacc	q4, a6, 0
	ee.vst.128.ip	q4, a5, 16
	addi	a9, a9, -1
	bnez	a9, .Lcorr_pass
	retw.n
	.size enb_pusch_corr_core, . - enb_pusch_corr_core
