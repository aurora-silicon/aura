/* SPDX-License-Identifier: MIT */
ENTRY(_start)
SECTIONS {
  . = 0x41000000;
  .text : { KEEP(*(.text.boot)) *(.text .text.*) }
  .rodata : { *(.rodata .rodata.*) }
  .data : { *(.data .data.*) }
  .bss (NOLOAD) : { *(.bss .bss.*) *(COMMON) }
  ASSERT(. < 0x41f00000, "overlap with stack")
}
