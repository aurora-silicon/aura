/* SPDX-License-Identifier: MIT AND GPL-2.0-only */
.section .rodata, "a"
.balign 16
.globl gl2_ftpm_blob_start
.globl gl2_ftpm_blob_end
gl2_ftpm_blob_start:
	.incbin "build/gl2_ftpm_blob.bin.gz"
gl2_ftpm_blob_end:
