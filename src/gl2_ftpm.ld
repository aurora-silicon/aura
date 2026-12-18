/* SPDX-License-Identifier: MIT AND GPL-2.0-only */
OUTPUT_FORMAT("elf64-littleaarch64")
OUTPUT_ARCH(aarch64)
ENTRY(gl2_ftpm_setup)

SECTIONS {
	. = 0x0;

	.entry : {
		KEEP(*(.entry))
	}

	. = ALIGN(0x1000);
	.text : {
		*(.text .text.*)
	}

	.rodata : ALIGN(16) {
		*(.rodata .rodata.*)
	}

	_gl2_ftpm_blob_end = .;

	.data : { *(.data .data.*) }
	.bss  : { *(.bss .bss.* COMMON) }
	.got  : { *(.got .got.plt) }
	.rela : { *(.rela.*) }

	ASSERT(SIZEOF(.data) == 0, "gl2_ftpm blob must not have .data")
	ASSERT(SIZEOF(.bss)  == 0, "gl2_ftpm blob must not have .bss")
	ASSERT(SIZEOF(.got)  == 0, "gl2_ftpm blob must not have .got")
	ASSERT(SIZEOF(.rela) == 0, "gl2_ftpm blob must not have relocations")
	ASSERT(_gl2_ftpm_blob_end <= 0x20000, "gl2_ftpm blob exceeds 128 KiB CODE slot")

	/DISCARD/ : {
		*(.comment)
		*(.note*)
		*(.eh_frame*)
	}
}
