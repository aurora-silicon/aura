# SPDX-License-Identifier: MIT
"""Apply an image's packed relative relocations with the production apply_rela()/apply_relr().

The image is linked twice with aura-raw.ld and each available AArch64 linker: with the Makefile's
LDFLAGS (-z pack-relative-relocs: aligned pointers in .relr.dyn, holding their link-time value)
and, as the reference, without packing (one .rela.dyn entry per pointer). Its pointers cover the
three kinds of entry: a run long enough to need two bitmap entries after its address entry,
pointers more than 63 words apart (address entries only), a gap inside one bitmap, and one
unaligned pointer that stays in .rela.dyn. The packed image is copied to a buffer at a nonzero
base and relocated the way start.S does it (apply_rela, then apply_relr), natively on the host;
every word the reference relocates must then hold base + addend, and no other byte may change.
"""
import re
import struct
import subprocess

import pytest

import test_rela_layout
from test_rela_layout import IGNORED, LINKERS, NM, OBJCOPY, READELF, ldflags
from test_smp_timeouts import REPO, compile_and_run

IMAGE = r'''
    .section .init, "ax"
    .globl _start
_start:
    adrp x0, run
    adrp x0, target
    b 1f
    .quad _image_footprint
1:
    ret
    .section .text, "ax"
target:
    ret
    .section .rodata, "a"
    .ascii "rodata"
    .section .data, "aw"
    .balign 8
run:
    .rept 140
    .quad target + (. - run)
    .endr
    .quad 0x1234
sparse:
    .quad run
    .rept 100
    .quad 0x5555
    .endr
    .quad sparse
    .quad 0x6666
    .quad target + 0x40
    .rept 5
    .quad 0x7777
    .endr
    .quad target + 0x80
    .byte 0xaa
unaligned:
    .quad target + 0x100
    .byte 0xbb
'''


def assemble(tmp_path):
    # test_rela_layout's assembler choice, with this image.
    saved, test_rela_layout.IMAGE = test_rela_layout.IMAGE, IMAGE
    try:
        return test_rela_layout.assemble(tmp_path)
    finally:
        test_rela_layout.IMAGE = saved


def symbols(elf):
    sym = {}
    for line in subprocess.run([NM, str(elf)], check=True, capture_output=True, text=True).stdout.splitlines():
        fields = line.split()
        if len(fields) == 3:
            sym[fields[2]] = int(fields[0], 16)
    return sym


def link(tmp_path, linker, name, flags):
    obj = assemble(tmp_path)
    elf = tmp_path / f"{name}.elf"
    result = subprocess.run([linker, "-T", str(REPO / "aura-raw.ld"), *flags, "-o", str(elf), str(obj)],
                            cwd=REPO, capture_output=True, text=True)
    assert result.returncode == 0, result.stderr
    return elf, IGNORED not in result.stderr


def section(elf, name):
    out = subprocess.run([READELF, "-S", "-W", str(elf)], check=True, capture_output=True, text=True).stdout
    match = re.search(r"\] " + re.escape(name) + r"\s+\S+\s+([0-9a-f]+)\s+[0-9a-f]+\s+([0-9a-f]+)", out)
    return (int(match.group(1), 16), int(match.group(2), 16)) if match else (0, 0)


def raw(tmp_path, elf, name, only=None):
    out = tmp_path / f"{name}.bin"
    subprocess.run([OBJCOPY, "-O", "binary", *([f"--only-section={only}"] if only else []), str(elf), str(out)],
                   check=True)
    return out.read_bytes()


def reference(tmp_path, linker):
    """offset -> addend of every relative relocation, from the unpacked link."""
    packed = ldflags()
    at = packed.index("pack-relative-relocs")
    assert packed[at - 1] == "-z"
    flags = packed[:at - 1] + packed[at + 1:]
    elf, _ = link(tmp_path, linker, "unpacked", flags)
    sym = symbols(elf)
    assert sym["_relr_end"] == sym["_relr_start"]
    vma, _ = section(elf, ".rela.dyn")
    data = raw(tmp_path, elf, "unpacked-rela", ".rela.dyn")[sym["_rela_start"] - vma:sym["_rela_end"] - vma]
    entries = [struct.unpack_from("<QQq", data, off) for off in range(0, len(data), 24)]
    assert all(info & 0xFFFFFFFF == 1027 for _, info, _ in entries)
    return {off: addend for off, _, addend in entries}, sym


def production():
    source = (REPO / "src/startup.c").read_text()
    struct_def = source[source.index("struct rela_entry {"):source.index("};", source.index("struct rela_entry {")) + 2]
    start = source.index("#define R_AARCH64_RELATIVE")
    end = source.index("extern uint32_t _v_sp0_sync[]")
    return struct_def + "\n" + source[start:end]


@pytest.mark.skipif(not (NM and READELF and OBJCOPY), reason="needs nm, readelf and objcopy")
@pytest.mark.parametrize("kind", ["gnu", "lld"])
def test_apply_relr_matches_unpacked_relocations(tmp_path, kind):
    linker = LINKERS[kind]
    if not linker:
        pytest.skip(f"no {kind} AArch64 linker")
    expected, ref_sym = reference(tmp_path, linker)
    # 140 run words + sparse pointers + bitmap-gap pointers + the unaligned one.
    assert len(expected) == 140 + 2 + 2 + 1, len(expected)

    elf, packs = link(tmp_path, linker, "packed", ldflags())
    sym = symbols(elf)
    assert {k: sym[k] for k in ("run", "sparse", "unaligned")} == \
        {k: ref_sym[k] for k in ("run", "sparse", "unaligned")}
    relr_count = (sym["_relr_end"] - sym["_relr_start"]) // 8
    rela_count = (sym["_rela_end"] - sym["_rela_start"]) // 24
    # Packed: the unaligned pointer alone stays a RELA entry; 144 aligned words take a handful
    # of RELR entries (address + bitmaps), not 144.
    # GNU ld before 2.43 ignores the option on AArch64: then every pointer stays in .rela.dyn, and
    # the image must still come out right.
    if packs:
        assert rela_count == 1 and 3 <= relr_count <= 8, (rela_count, relr_count)
    else:
        assert rela_count == len(expected) and relr_count == 0, (rela_count, relr_count)
    image = raw(tmp_path, elf, "packed")
    assert len(image) >= sym["unaligned"] + 8

    base = 0x40000000
    words = ",".join(f"{{{off:#x}u, {addend:#x}u}}" for off, addend in sorted(expected.items()))
    harness = r'''
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
typedef uint64_t u64;
static void debug_putc(char c) { (void)c; abort(); }
''' + production() + r'''
static const unsigned char file[] = {''' + ",".join(str(b) for b in image) + r'''};
static const struct { uint64_t off, addend; } expected[] = {''' + words + r'''};
#define BASE ''' + f"{base:#x}" + r'''ULL
int main(void)
{
    /* Run the image at BASE: the buffer holds it at its offsets, and the relocations write
       BASE + addend; the buffer's own address is added back for the host. */
    unsigned char *mem = aligned_alloc(0x4000, (sizeof(file) + 0x3fff) & ~0x3fffUL);
    assert(mem);
    memcpy(mem, file, sizeof(file));
    uint64_t host = (uint64_t)mem;
    apply_rela(host, (struct rela_entry *)(mem + ''' + f"{sym['_rela_start']:#x}" + r'''),
               (struct rela_entry *)(mem + ''' + f"{sym['_rela_end']:#x}" + r'''));
    apply_relr(host, (const uint64_t *)(mem + ''' + f"{sym['_relr_start']:#x}" + r'''),
               (const uint64_t *)(mem + ''' + f"{sym['_relr_end']:#x}" + r'''));
    unsigned char *touched = calloc(1, sizeof(file));
    for (size_t i = 0; i < sizeof(expected) / sizeof(expected[0]); i++) {
        uint64_t value;
        memcpy(&value, mem + expected[i].off, 8);
        if (value != host + expected[i].addend) {
            fprintf(stderr, "word %#llx: %#llx, want %#llx\n", (unsigned long long)expected[i].off,
                    (unsigned long long)(value - host), (unsigned long long)expected[i].addend);
            return 1;
        }
        memset(touched + expected[i].off, 1, 8);
    }
    for (size_t i = 0; i < sizeof(file); i++)
        if (!touched[i] && mem[i] != file[i]) {
            fprintf(stderr, "byte %#zx changed\n", i);
            return 1;
        }
    (void)BASE;
    return 0;
}
'''
    compile_and_run(tmp_path, f"relr-{kind}", harness)
