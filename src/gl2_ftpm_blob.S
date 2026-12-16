/* SPDX-License-Identifier: MIT AND GPL-2.0-only */
/*
 * Placed in .rodata so aura-raw.ld can exclude gl2_ftpm_blob.o(.rodata) past
 * _file_vital_end, while gl2_ftpm_blob_sha256 stays in .rodata.gl2_ftpm_sha256
 * inside the vital range for fail-closed integrity verification before install.
 */
.section .rodata, "a"
.balign 16
.globl gl2_ftpm_blob_start
.globl gl2_ftpm_blob_end
gl2_ftpm_blob_start:
	.incbin "build/gl2_ftpm_blob.bin"
gl2_ftpm_blob_end:

.section .rodata.gl2_ftpm_sha256, "a"
.balign 8
.globl gl2_ftpm_blob_sha256
gl2_ftpm_blob_sha256:
	.incbin "build/gl2_ftpm_blob.sha256"
