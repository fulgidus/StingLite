/* SPDX-License-Identifier: AGPL-3.0-or-later */

/* lte_ul_rotate_iq_words(words, groups, vectors, step): rotate packed 10-bit DAC words (I 9:0, Q 19:10) in
 * place, four per group; words 16-byte aligned, groups odd. vectors: current phases (complex Q15), rounding
 * bias 0x0020, I mask 0x3ff, Q mask 0xffc00; the phases after the last group are written back. Per group:
 *   x  = ((w & 0x3ff) << 6) | ((w & 0xffc00) << 12)
 *   y  = cmul(x, P) >> 15 +sat 0x0020, P = cmul(P, step) >> 15
 *   w' = ((y >> 6) & 0x3ff) | ((y >> 12) & 0xffc00)
 * Software pipelined over two groups (q0/q1), 19 instructions per group. The last load reads 16 bytes past the
 * range (the TX banks have room). */
	.section .iram1.lte_rotate,"ax"
	.align 4
	.global lte_ul_rotate_iq_words
	.type lte_ul_rotate_iq_words, @function

/* One pipeline half: X previous group rotated, Y next raw group; then X the following raw group, Y the next
 * rotated. q2 is the only temporary. */
	.macro rotate_half X, Y
	ssai 6
	ee.vsr.32 q2, \X
	ssai 12
	ee.vsr.32 \X, \X
	ee.andq q2, q2, q5
	ee.andq \X, \X, q6
	ee.orq \X, \X, q2                         /* X packed */
	ee.andq q2, \Y, q6
	ee.andq \Y, \Y, q5
	ee.vsl.32 q2, q2                          /* Q << 12 */
	ssai 6
	ee.vsl.32 \Y, \Y                          /* I << 6 */
	ee.orq \Y, \Y, q2
	ssai 15
	ee.cmul.s16.st.incp \X, a6, \Y, \Y, q3, 0 /* store X, words 0-1 */
	ee.cmul.s16.ld.incp \X, a2, q3, q3, q7, 0 /* load the group after next */
	ee.cmul.s16 \Y, \Y, q3, 1                 /* words 2-3 */
	ee.cmul.s16 q3, q3, q7, 1
	ee.vadds.s16 \Y, \Y, q4
	.endm

lte_ul_rotate_iq_words:
	entry a1, 32
	mov a7, a4
	ee.vld.128.ip q3, a4, 16      /* Current phases. */
	ee.vld.128.ip q4, a4, 16      /* Rounding bias, one per I/Q component. */
	ee.vld.128.ip q5, a4, 16      /* I mask. */
	ee.vld.128.ip q6, a4, 16      /* Q mask. */
	ee.movi.32.q q7, a5, 0
	ee.movi.32.q q7, a5, 1
	ee.movi.32.q q7, a5, 2
	ee.movi.32.q q7, a5, 3
	mov a6, a2
	/* Group 0: unpack and rotate into q1, load group 1 into q0. */
	ee.vld.128.ip q1, a2, 16
	ee.andq q2, q1, q6
	ee.andq q1, q1, q5
	ssai 12
	ee.vsl.32 q2, q2
	ssai 6
	ee.vsl.32 q1, q1
	ee.orq q1, q1, q2
	ssai 15
	ee.cmul.s16 q1, q1, q3, 0
	ee.cmul.s16.ld.incp q0, a2, q3, q3, q7, 0
	ee.cmul.s16 q1, q1, q3, 1
	ee.cmul.s16 q3, q3, q7, 1
	ee.vadds.s16 q1, q1, q4
	srli a3, a3, 1
	loopnez a3, .Lrotate_done
	rotate_half q1, q0
	rotate_half q0, q1
.Lrotate_done:
	/* Pack and store the last group, then hand back the phases. */
	ssai 6
	ee.vsr.32 q2, q1
	ssai 12
	ee.vsr.32 q1, q1
	ee.andq q2, q2, q5
	ee.andq q1, q1, q6
	ee.orq q1, q1, q2
	ee.vst.128.ip q1, a6, 16
	ee.vst.128.ip q3, a7, 16
	retw.n
	.size lte_ul_rotate_iq_words, . - lte_ul_rotate_iq_words
