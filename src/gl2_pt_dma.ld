/* SPDX-License-Identifier: MIT AND GPL-2.0-only */
OUTPUT_FORMAT("elf64-littleaarch64")
OUTPUT_ARCH(aarch64)
ENTRY(gl2_pt_dma_entry)

SECTIONS {
	. = 0x0;

	.entry : {
		KEEP(*(.entry))
	}

	.text : ALIGN(16) {
		*(.text .text.*)
	}

	.rodata : ALIGN(16) {
		*(.rodata .rodata.*)
	}

	_gl2_pt_dma_blob_end = .;

	.data : { *(.data .data.*) }
	.bss  : { *(.bss .bss.* COMMON) }
	.got  : { *(.got .got.plt) }
	.rela : { *(.rela.*) }

	ASSERT(SIZEOF(.data) == 0, "gl2_pt_dma blob must not have .data")
	ASSERT(SIZEOF(.bss)  == 0, "gl2_pt_dma blob must not have .bss")
	ASSERT(SIZEOF(.got)  == 0, "gl2_pt_dma blob must not have .got")
	ASSERT(SIZEOF(.rela) == 0, "gl2_pt_dma blob must not have relocations")
	ASSERT(_gl2_pt_dma_blob_end <= 0x8000, "gl2_pt_dma blob exceeds 32 KiB CODE slot")

	/DISCARD/ : {
		*(.comment)
		*(.note*)
		*(.eh_frame*)
	}
}
