/* SPDX-License-Identifier: GPL-2.0 */
/* Built-in mainline device tree for the Titan 2 Elite. */
	.section .rodata, "a"
	.balign	4096
	.globl	titan2e_dtb
titan2e_dtb:
	.incbin	TITAN2E_DTB_FILE
	.balign	8
