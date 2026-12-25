ENTRY(_start)

_stack_size = 0x20000;
_stack_size_el3 = 0x8000;

/* We are actually relocatable */
. = 0;

PHDRS
{
  hdr PT_LOAD;
  text PT_LOAD;
  data PT_LOAD;
}

/*
 * The step every region below starts and ends on: 16 KiB, the MMU page on Apple SoCs and a
 * multiple of the 4 KiB page. memory.c maps [_base, _rodata_end) RX, the .bss.smp_shared pages
 * uncached and leaves a guard page at _stack_top, and chainload.c takes a load header footprint
 * (_end - _base) only in 16 KiB units. tools/stage1_room.py reads this symbol; a link without it
 * used 64 KiB steps.
 */
_layout_step = 0x4000;

SECTIONS {
    _base = .;

    _text_start = .;
    .init : ALIGN(_layout_step) {
        *(.init)
        /*
         * The exception vector tables, 2 KiB each on a 2 KiB boundary, next to each other and to
         * start.S's: anywhere else each one costs up to 2 KiB of padding, a different amount
         * whenever the code in front of it changes size.
         */
        *(.text.vectors)
        *(.init.*)
        /*
         * Run-once OS preparation. .text follows .init directly, so where an object goes no
         * longer changes the room left; it stays here to keep the order of the code.
         */
        *kboot.o(.text .text.*)
        /*
         * The Ed25519 verifier's curve and field code (run once per boot). Its SHA-512 and
         * secboot.c are in .text.
         */
        *librust.a:*ed25519_compact*(.text.*15ed25519_compact12edwards25519*)
        *librust.a:*ed25519_compact*(.text.*15ed25519_compact10field25519*)
        *librust.a:*ed25519_compact*(.text.*15ed25519_compact7ed25519*)
        _init_content_end = .; /* tools/stage1_room.py */
    } :text
    /*
     * .init, .text, .rodata and the relocations follow each other with no step between them:
     * memory.c maps [_base, _rodata_end) RX as one region and smp.c cleans it as one range, so a step only
     * left part of a slot unused and made code move between slots by hand to fit.
     */
    .text : {
        _text_content_start = .;
        *(.text .text.*)
        . = ALIGN(8);
        *(.got.plt)
        _text_content_end = .;
    } :text
    .rodata : {
        /* The compressed logos are .rodata (Makefile), but they go with the pixel data below. */
        *(EXCLUDE_FILE(*_48.o *_128.o *_256.o) .rodata)
        *(.rodata.*)
        . = ALIGN(8);
    } :text
    /*
     * The linker's build ID (--build-id): proxyclient/aura/loadobjs.py checks with it that the
     * ELF it was given is the image that runs. A packed relocation keeps its addend in the word it
     * relocates, which the image may change at run time, so two builds can have the same
     * relocation tables and different pointers.
     */
    .note.gnu.build-id : {
        _build_id_start = .;
        *(.note.gnu.build-id)
        _build_id_end = .;
    } :text
    .rela.dyn : {
        _rela_start = .;
        *(.rela)
        *(.rela.text)
        *(.rela.got)
        *(.rela.plt)
        *(.rela.bss)
        *(.rela.ifunc)
        *(.rela.text.*)
        *(.rela.data)
        *(.rela.data.*)
        *(.rela.rodata)
        *(.rela.rodata*)
        *(.rela.dyn)
        _rela_end = .;
        /* The load header's footprint (start.S) leaves an R_AARCH64_NONE here; keep it inside the
         * padding and out of the range apply_rela() walks, which only accepts relative entries. */
        *(.rela.init)
    } :text
    /*
     * The relative relocations of aligned pointers, packed (-z pack-relative-relocs): an address
     * entry relocates one word, a bitmap entry up to 63 words after it, and each word holds its
     * link-time value (base 0) in the file. Stored as one 24-byte .rela.dyn entry per pointer
     * they took about 74 KiB of the ESP Stage 2 and pushed it close to _file_limit; packed they
     * take about 10 KiB. apply_relr() (startup.c) applies them after apply_rela(), once per run;
     * .rela.dyn keeps the relocations a linker does not pack (unaligned words).
     */
    .relr.dyn : {
        _relr_start = .;
        *(.relr.dyn)
        _relr_end = .;
        _rodata_content_end = .;
        . = ALIGN(_layout_step);
    } :text
    _rodata_end = .;
    _data_start = .;
    .data : ALIGN(_layout_step) {
        *(EXCLUDE_FILE(*_48.o *_128.o *_256.o *font.o *font_retina.o) .data)
        *(.data.*)
        . = ALIGN(8);
        _got_start = .;
        *(.got)
        _got_end = .;
        /*
         * Pixel data last: the fonts and the compressed logos are only drawn, so they are all
         * that may lie where the DCP __OS_LOG buffer starts (see _file_limit). A logo that the DCP
         * overwrites fails its gzip check and is left blank.
         */
        _file_vital_end = .;
        *font.o(.data)
        *font_retina.o(.data)
        *_48.o(.data .rodata)
        *_128.o(.data .rodata)
        *_256.o(.data .rodata)
        . = ALIGN(_layout_step);
        _file_end = .;
    } :data
    .bss : ALIGN(_layout_step) {
        /*
         * The secondary CPUs' stacks (smp.c). Nothing reads a stack before it is written, so
         * they lie before _bss_start, and _start_c does not spend time clearing them.
         */
        *(.bss.secondary_stacks)
        . = ALIGN(_layout_step);
        _bss_start = .;
        /*
         * smp.c's SMP_SHARED state, on pages of its own: memory.c maps them uncached. It is
         * .bss, so it takes no room in the file; smp_shared_init() sets the values that do not
         * start as zero.
         */
        _smp_shared_start = .;
        *(.bss.smp_shared)
        . = ALIGN(_layout_step);
        _smp_shared_end = .;
        *(.bss)
        *(.bss.*)
        *(.dynbss)
        *(COMMON)
        _bss_end = .;
    } : data
    .stack_el3 : ALIGN(_layout_step) {
        PROVIDE(_stack_top_el3 = .);
        . += _stack_size_el3 - 8;
        QUAD(0x5176694b43415453);
        PROVIDE(_stack_bot_el3 = .);
    }
    .stack : ALIGN(_layout_step) {
        PROVIDE(_stack_top = .);
        . += _stack_size - 8;
        QUAD(0x544f424b43415453);
        PROVIDE(_stack_bot = .);
    } :data
    ASSERT(ALIGN(_layout_step) == ., "Stack size is not aligned!")
    _data_size = . - _data_start;
    _end = .;
    _payload_start = .;

    /*
     * As stage 2, this image is chainloaded to the base of stage 1, and start.S copies its file
     * part away from there. On T6030 and T8122 iBoot puts the panel DCP's __OS_LOG buffer, which
     * the running DCP keeps writing, 0x120000 after the base of the installed stage 1. A file
     * part that reaches that buffer is loaded onto it, and the DCP can overwrite it before
     * start.S has copied it, so everything before the pixel data must end below it. Past
     * _file_end the image is only zeros (.bss), as before.
     *
     * A stage 1 with chainload.c's live log check never copies a stage 2 onto that buffer: on
     * M1 to M3 it leaves an image whose copy would reach a live __OS_LOG where it staged it,
     * above its heap. The limit stays for stage 1 itself, which iBoot loads, and for every
     * stage 2 while stage 1s without that check are installed.
     */
    /*
     * FILE_LIMIT=... (Makefile) raises it for a board whose DCP log lies further out: on J804
     * (T8152) the panel DCP's __OS_LOG is 0x234000 past the installed stage 1's base (ADT
     * /arm-io/dcp segment-ranges), so its builds use 0x200000.
     */
    _file_limit = DEFINED(_file_limit_override) ? _file_limit_override : 0x120000;
    ASSERT(_file_vital_end - _base <= _file_limit,
           "Code and data reach the DCP log buffer after stage 1!")

    .symtab 0 : { *(.symtab) }
    .strtab 0 : { *(.strtab) }
    .shstrtab 0 : { *(.shstrtab) }

    /DISCARD/ : {
        *(.discard)
        *(.discard.*)
        *(.interp .dynamic)
        *(.dynsym .dynstr .hash .gnu.hash)
        *(.eh_frame)
        *(.gnu.version*)
        *(.note*)
        *(.comment*)
        *(.ARM.attributes)
    }

    .empty (NOLOAD) : {
        *(.plt) *(.plt.*) *(.iplt) *(.igot)
        *(.data.rel.ro)
    }
    ASSERT(SIZEOF(.empty) == 0, "Unexpected sections detected!")

    .got.plt (NOLOAD) : {
        *(.got.plt)
    }
    ASSERT(SIZEOF(.got.plt) == 0 || SIZEOF(.got.plt) == 0x18, "Unexpected GOT PLT detected!")

    .stab          0 : { *(.stab) }
    .stabstr       0 : { *(.stabstr) }
    .stab.excl     0 : { *(.stab.excl) }
    .stab.exclstr  0 : { *(.stab.exclstr) }
    .stab.index    0 : { *(.stab.index) }
    .stab.indexstr 0 : { *(.stab.indexstr) }
    .comment       0 : { *(.comment) }
    .debug          0 : { *(.debug) }
    .line           0 : { *(.line) }
    .debug_srcinfo  0 : { *(.debug_srcinfo) }
    .debug_sfnames  0 : { *(.debug_sfnames) }
    .debug_aranges  0 : { *(.debug_aranges) }
    .debug_pubnames 0 : { *(.debug_pubnames) }
    .debug_info     0 : { *(.debug_info .gnu.linkonce.wi.*) }
    .debug_abbrev   0 : { *(.debug_abbrev) }
    .debug_line     0 : { *(.debug_line) }
    .debug_frame    0 : { *(.debug_frame) }
    .debug_str      0 : { *(.debug_str) }
    .debug_loc      0 : { *(.debug_loc) }
    .debug_macinfo  0 : { *(.debug_macinfo) }
    .debug_weaknames 0 : { *(.debug_weaknames) }
    .debug_funcnames 0 : { *(.debug_funcnames) }
    .debug_typenames 0 : { *(.debug_typenames) }
    .debug_varnames  0 : { *(.debug_varnames) }
    .debug_pubtypes 0 : { *(.debug_pubtypes) }
    .debug_ranges   0 : { *(.debug_ranges) }
    .debug_types    0 : { *(.debug_types) }
    .debug_addr     0 : { *(.debug_addr) }
    .debug_line_str 0 : { *(.debug_line_str) }
    .debug_loclists 0 : { *(.debug_loclists) }
    .debug_macro    0 : { *(.debug_macro) }
    .debug_names    0 : { *(.debug_names) }
    .debug_rnglists 0 : { *(.debug_rnglists) }
    .debug_str_offsets 0 : { *(.debug_str_offsets) }
    .debug_sup      0 : { *(.debug_sup) }
}

PROT_READ = 0x01;
PROT_WRITE = 0x02;
PROT_EXECUTE = 0x04;

/* Bytes from _base to _end, for the load header (start.S) */
_image_footprint = ABSOLUTE(_end - _base);
