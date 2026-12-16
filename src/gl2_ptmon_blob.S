/* SPDX-License-Identifier: MIT AND GPL-2.0-only */
.section .nonvital.ptmon, "a"
.balign 16
.globl gl2_ptmon_blob_start
.globl gl2_ptmon_blob_end
gl2_ptmon_blob_start:
	.incbin "build/gl2_ptmon_blob.bin"
gl2_ptmon_blob_end:
