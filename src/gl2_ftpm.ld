/* SPDX-License-Identifier: MIT AND GPL-2.0-only */
OUTPUT_FORMAT("elf64-littleaarch64")
OUTPUT_ARCH(aarch64)
ENTRY(gl2_ftpm_setup)

SECTIONS {
	. = 0x0;

	.entry : {
		KEEP(*(.entry.head))
		*(.text.vcave16)
		. = 0x500;
		KEEP(*(.entry.reset))
		*(.text.vcave17)
		. = 0x600;
		KEEP(*(.entry.preos))
		*(.text.vcave18)
		. = 0x800;
		KEEP(*(.entry.vec0))  *(.text.vcave0)
		. = 0x880;
		KEEP(*(.entry.vec1))  *(.text.vcave1)
		. = 0x900;
		KEEP(*(.entry.vec2))  *(.text.vcave2)
		. = 0x980;
		KEEP(*(.entry.vec3))  *(.text.vcave3)
		. = 0xa00;
		KEEP(*(.entry.vec4))  *(.text.vcave4)
		. = 0xa80;
		KEEP(*(.entry.vec5))  *(.text.vcave5)
		. = 0xb00;
		KEEP(*(.entry.vec6))  *(.text.vcave6)
		. = 0xb80;
		KEEP(*(.entry.vec7))  *(.text.vcave7)
		. = 0xc00;
		KEEP(*(.entry.vec8))  *(.text.vcave8)
		. = 0xc80;
		KEEP(*(.entry.vec9))  *(.text.vcave9)
		. = 0xd00;
		KEEP(*(.entry.vec10)) *(.text.vcave10)
		. = 0xd80;
		KEEP(*(.entry.vec11)) *(.text.vcave11)
		. = 0xe00;
		KEEP(*(.entry.vec12)) *(.text.vcave12)
		. = 0xe80;
		KEEP(*(.entry.vec13)) *(.text.vcave13)
		. = 0xf00;
		KEEP(*(.entry.vec14)) *(.text.vcave14)
		. = 0xf80;
		KEEP(*(.entry.vec15)) *(.text.vcave15)
	}

	. = ALIGN(0x1000);
	ASSERT(. == 0x1000, "gl2_ftpm_ak_init_entry must sit at 0x1000")
	.text : {
		KEEP(*(.entry.akinit))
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
