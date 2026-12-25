/* SPDX-License-Identifier: AGPL-3.0-or-later */
/*
 * void pie_pack_core(const struct pie_pack_job *job);
 *   job: +0 src (4-byte aligned), +4 dst (16-byte aligned), +8 nquads, +12 coef (16-byte aligned), +16 ctl.
 * Each group of four DAC words is a 4-tap sum of broadcast samples (EE.VLDBC.32) times the entry's per-lane
 * coefficients, plus 2^19, in QACC; >> 20, then packed to I 9:0, Q 19:10 (esp_sdr_tx_word). The fourth tap
 * load steps by ctl so the next group starts at its own k. 17 instructions per 4 words.
 * Clobbers q0..q7, QACC, SAR. The caller enables the vector unit.
 */

	.section .text.pie_pack, "ax"
	.align 4
	.global pie_pack_core
	.type pie_pack_core, @function
pie_pack_core:
	entry	a1, 32
	l32i	a3, a2, 8		/* nquads */
	beqz	a3, .Lpack_ret
	l32i	a4, a2, 0		/* src */
	l32i	a5, a2, 4		/* dst */
	l32i	a6, a2, 12		/* coef */
	l32i	a7, a2, 16		/* ctl */
	movi	a8, 0x401
	slli	a8, a8, 12		/* K: 4096, 64 */
	ee.movi.32.q	q5, a8, 0
	ee.movi.32.q	q5, a8, 1
	ee.movi.32.q	q5, a8, 2
	ee.movi.32.q	q5, a8, 3
	movi	a8, 0x200
	slli	a8, a8, 20
	addi	a8, a8, 128		/* Kb: 128, 8192 (K * Kb = 2^19) */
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
	movi	a8, 20			/* SRCMB shift */
	ssai	6			/* VMUL and VSR.32 shift */
	ee.vld.128.ip	q2, a6, 16	/* tap 0 coefficients of the first group */
	loopnez	a3, .Lpack_end
	ee.vldbc.32.ip	q0, a4, 4	/* s[k] */
	ee.vldbc.32.ip	q1, a4, 4	/* s[k + 1] */
	l32i	a9, a7, 0		/* 4 * advance - 12 */
	ee.zero.qacc
	ee.vmulas.s16.qacc	q6, q5	/* + 2^19 */
	ee.vmulas.s16.qacc.ld.ip	q3, a6, 16, q0, q2	/* tap 0; load tap 1 */
	ee.vldbc.32.ip	q0, a4, 4	/* s[k + 2] */
	ee.vmulas.s16.qacc.ld.ip	q2, a6, 16, q1, q3	/* tap 1; load tap 2 */
	ee.vldbc.32.xp	q1, a4, a9	/* s[k + 3]; src -> next group's k */
	ee.vmulas.s16.qacc.ld.ip	q3, a6, 16, q0, q2	/* tap 2; load tap 3 */
	addi	a7, a7, 4
	ee.vmulas.s16.qacc.ld.ip	q2, a6, 16, q1, q3	/* tap 3; next tap 0 */
	ee.srcmb.s16.qacc	q4, a8, 0
	ee.vmul.s16	q4, q4, q5
	ee.vsr.32	q4, q4
	ee.andq	q4, q4, q7
	ee.vst.128.ip	q4, a5, 16
.Lpack_end:
.Lpack_ret:
	retw.n
	.size pie_pack_core, . - pie_pack_core
