/* Keeps the internal RAM code that is linked after it at one alignment, whatever the size of the code before it.
 *
 * On the Cardputer ADV the radio PLL's calibration often missed its end ("pll_cal exceeds 2ms") in every build whose
 * ESP-IDF code after this point (regi2c_ctrl, rtc_clk, ...) sat 4 bytes off a 16-byte boundary, and hardly ever in
 * the builds where it sat on one: seen by moving that code alone. Which function is sensitive is not known.
 * iram_align.cmake checks the result after the link. Never called.
 */
	.section .iram1.cell_scan_align, "ax", @progbits
	.balign 16
	.global cell_scan_iram_align
	.type cell_scan_iram_align, @function
cell_scan_iram_align:
	.fill 8, 1, 0
	.size cell_scan_iram_align, . - cell_scan_iram_align
