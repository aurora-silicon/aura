# SPDX-License-Identifier: GPL-2.0-only
"""Chainload a Stage 2 built as a Mach-O (build/aura.macho, aura.ld) as well as a raw one.

The production chainload_image() runs in the memory model of test_chainload_run_base.py on a
Mach-O laid out as aura.ld lays one out: a 64 KiB header segment holding the Mach-O header,
then TEXT with the vectors, _start and its load header, RODA, DATA whose file part ends at
_file_end and whose memory runs on over .bss and the stacks to _end, and PYLD from _end, whose
file offset is _file_end. The bytes after _file_end in the file are the Stage 2's own payloads
and config lines.

How a Stage 1 can get this wrong, each checked below:
- it enters the image at the raw entry, 0x800, which in a Mach-O is inside the header page:
  the next stage never runs (the console stops after "Vectoring to next stage...");
- it copies the file as is, so the appended config sits at _file_end, inside .bss, where the
  Stage 2 clears it, rather than at _end, where payload_start() looks;
- it leaves file bytes or old memory where .bss and the stacks go;
- it reads the load header at 0x808 rather than after the Mach-O's _start, so it misses the
  live-DCP flags and the footprint, or writes run_base over bytes of the header page;
- it puts its handoff variables anywhere but right after the appended bytes;
- it breaks the raw path, which must stay as it was;
- it trusts the load commands: a command size of zero (an endless walk), one past the commands,
  a segment past the file or with more file than memory bytes, offsets that are not the
  segment's place in memory, no entry or two, an entry outside the image or that is not an ARM64
  thread state, no PYLD or two, PYLD inside the image or holding more than its size, an image
  larger than any aura, or a file too short for its header. Each is refused, before any
  allocation, with a message, and leaves the boot as it was.
"""
import os
import subprocess

import pytest

from host_compiler import host_cc
from test_chainload_run_base import placement_harness
from test_smp_timeouts import compile_and_run


MAIN = r'''
/* aura.ld's layout, in offsets from _base (the Mach-O header) */
#define M_VA        0xfffffe0007004000UL
#define M_TEXT      0x10000UL
#define M_TEXT_SIZE 0x80000UL
#define M_RODA      (M_TEXT + M_TEXT_SIZE)
#define M_RODA_SIZE 0x40000UL
#define M_DATA      (M_RODA + M_RODA_SIZE)
#define M_FILE_END  (M_DATA + 0x30000UL)
#define M_END       (M_DATA + 0x90000UL) /* .bss and the stacks follow the file part */
#define M_ENTRY     (M_TEXT + CHAINLOAD_ENTRY_OFFSET)
#define M_HDR       (M_ENTRY + CHAINLOAD_HDR_OFFSET - CHAINLOAD_ENTRY_OFFSET)
static const char appended[] = "chosen.aurora,stage2-test=1\nboot=esp:/kernel;dtb;-\n";
#define M_SIZE      (M_FILE_END + sizeof(appended) - 1)
#define M_SEG(i)    (32 + 0x120 + (i) * 0x48)

struct seg_cmd {
    u32 cmd, cmdsize;
    char segname[16];
    u64 vmaddr, vmsize, fileoff, filesize;
    u32 maxprot, initprot, nsects, flags;
};

static void put_seg(u8 *m, int i, const char *name, u64 off, u64 vmsize, u64 filesize)
{
    struct seg_cmd s = {0x19, 0x48, {0}, M_VA + off, vmsize, off, filesize, 1, 1, 0, 0};
    memcpy(s.segname, name, strlen(name));
    memcpy(m + M_SEG(i), &s, sizeof(s));
}

static void put_u32(u8 *m, u64 off, u32 v) { memcpy(m + off, &v, sizeof(v)); }
static void put_u64(u8 *m, u64 off, u64 v) { memcpy(m + off, &v, sizeof(v)); }

static u8 *make_macho(u32 flags)
{
    u8 *m = calloc(1, M_SIZE);
    assert(m);
    u32 hdr[8] = {0xfeedfacf, 0x0100000c, 2, 0xc, 6, 0x120 + 5 * 0x48, 4, 0};
    memcpy(m, hdr, sizeof(hdr));
    u32 thread[4] = {0x5, 0x120, 6, 0x44};
    memcpy(m + 32, thread, sizeof(thread));
    u64 pc = M_VA + M_ENTRY;
    memcpy(m + 32 + 0x110, &pc, sizeof(pc));
    put_seg(m, 0, "_HDR", 0, M_TEXT, M_TEXT);
    put_seg(m, 1, "TEXT", M_TEXT, M_TEXT_SIZE, M_TEXT_SIZE);
    put_seg(m, 2, "RODA", M_RODA, M_RODA_SIZE, M_RODA_SIZE);
    put_seg(m, 3, "DATA", M_DATA, M_END - M_DATA, M_FILE_END - M_DATA);
    put_seg(m, 4, "PYLD", M_END, 64 << 20, 64 << 20);
    put_u64(m, M_SEG(4) + offsetof(struct seg_cmd, fileoff), M_FILE_END);
    for (u64 i = M_TEXT; i < M_FILE_END; i++)
        m[i] = (u8)(i * 13 + (i >> 12)) | 1;
    struct chainload_header lh = {CHAINLOAD_HDR_MAGIC, CHAINLOAD_HDR_VERSION, flags, M_END, 0};
    memcpy(m + M_HDR, &lh, sizeof(lh));
    memcpy(m + M_FILE_END, appended, sizeof(appended) - 1);
    return m;
}

#define F_ALL (CHAINLOAD_HDR_F_RUN_BASE | CHAINLOAD_HDR_F_LIVE_DCP | CHAINLOAD_HDR_F_LIVE_RTKIT)

/* What the image sees once the stub (and start.S, for a run base) has run */
static void check_macho_layout(const u8 *m, size_t size, u64 file_end, u64 end, u64 entry,
                               u64 hdr_off)
{
    u64 staged = next_stage.args[1], dest = next_stage.args[2];
    u64 isz = ALIGN_UP(end + (size - file_end) + 4 + strlen(vars[0]) + strlen(vars[1]) + 2, SZ_16K);
    assert(next_stage.args[4] == dest + entry);
    assert(next_stage.args[3] >= isz);
    u8 *v = (u8 *)staged;
    /* The file part where the file has it; run_base, if set, only in the load header */
    assert(!memcmp(v, m, hdr_off + CHAINLOAD_HDR_RUN_BASE_OFF));
    assert(!memcmp(v + hdr_off + CHAINLOAD_HDR_SIZE, m + hdr_off + CHAINLOAD_HDR_SIZE,
                   file_end - hdr_off - CHAINLOAD_HDR_SIZE));
    /* .bss and the stacks are zero, the appended bytes start at _end, the variables follow */
    for (u64 i = file_end; i < end; i++)
        assert(!v[i]);
    assert(!memcmp(v + end, m + file_end, size - file_end));
    u8 *p = v + end + (size - file_end);
    for (size_t i = 0; i < NVARS; i++) {
        size_t len = strlen(vars[i]);
        assert(!memcmp(p, vars[i], len) && p[len] == '\n');
        p += len + 1;
    }
    for (; p < v + isz; p++)
        assert(!*p);
}

static void macho_is_laid_out_as_iboot_would(void)
{
    u8 *m = make_macho(F_ALL);

    /* Room at stage 1's base: it runs there, entered at its _start */
    setup(T8112, HEAP_USED);
    cur_boot_args.top_of_kernel_data = home + 0x2000000;
    live_heap = heap_next = cur_boot_args.top_of_kernel_data + 0x1000000;
    FOOTPRINT = M_END;
    assert(chainload_image(m, M_SIZE, vars, NVARS) == 0);
    check_macho_layout(m, M_SIZE, M_FILE_END, M_END, M_ENTRY, M_HDR);
    /* It runs from its staged copy: start.S moves its first _end bytes to stage 1's base */
    u64 rb;
    memcpy(&rb, (u8 *)next_stage.args[1] + M_HDR + CHAINLOAD_HDR_RUN_BASE_OFF, sizeof(rb));
    assert(rb == home && next_stage.args[2] == next_stage.args[1]);
    /* Without a usable load header it is copied to stage 1's base instead */
    u8 *nohdr = make_macho(F_ALL);
    memset(nohdr + M_HDR, 0, CHAINLOAD_HDR_SIZE);
    setup(T8112, HEAP_USED);
    cur_boot_args.top_of_kernel_data = home + 0x2000000;
    live_heap = heap_next = cur_boot_args.top_of_kernel_data + 0x1000000;
    assert(chainload_image(nohdr, M_SIZE, vars, NVARS) == 0);
    assert(next_stage.args[2] == home && next_stage.args[4] == home + M_ENTRY);
    check_macho_layout(nohdr, M_SIZE, M_FILE_END, M_END, M_ENTRY, M_HDR);
    free(nohdr);
    /* The load header after the Mach-O's _start counts: footprint and live-DCP flags */
    setup(T8112, HEAP_USED);
    handed_on = true;
    described = false;
    assert(chainload_image(m, M_SIZE, vars, NVARS) == -1);
    assert(strstr(message, "cannot describe the running DCP"));
    free(m);

    /* A receiver without the live-DCP flags is still refused one */
    m = make_macho(CHAINLOAD_HDR_F_RUN_BASE);
    setup(T8112, HEAP_USED);
    handed_on = true;
    assert(chainload_image(m, M_SIZE, vars, NVARS) == -1);
    assert(strstr(message, "cannot inherit the running DCP"));
    free(m);

    /* T8140: too big for below the firmware RO range, so it runs its first _end bytes there */
    m = make_macho(F_ALL);
    setup(T8140, HEAP_USED);
    /* Its appended part is large enough that the copy no longer fits below the range */
    size_t big = RO_OFF - HOME_OFF;
    assert(home + M_END + big - M_FILE_END > ro_start);
    u8 *b = calloc(1, big);
    assert(b);
    memcpy(b, m, M_SIZE);
    for (size_t i = M_SIZE; i < big; i++)
        b[i] = 'a' + i % 26;
    assert(chainload_image(b, big, vars, NVARS) == 0);
    u64 dest = next_stage.args[2];
    check_macho_layout(b, big, M_FILE_END, M_END, M_ENTRY, M_HDR);
    memcpy(&rb, (u8 *)dest + M_HDR + CHAINLOAD_HDR_RUN_BASE_OFF, sizeof(rb));
    assert(rb == home && dest >= ro_end && strstr(message, "runs its first"));
    /* start.S: the run base copy, then its payload is relocated_from + (_end - _base) */
    memcpy((void *)home, (void *)dest, M_END);
    assert(!memcmp((void *)home, b, M_HDR + CHAINLOAD_HDR_RUN_BASE_OFF));
    assert(!memcmp((u8 *)dest + M_END, b + M_FILE_END, big - M_FILE_END));
    free(b);
    free(m);
    FOOTPRINT = 0x410000UL;
}

static void raw_is_unchanged(void)
{
    size_t size = 0x400000 - 0x8000;
    u8 *image = make_image(size, CHAINLOAD_HDR_MAGIC, CHAINLOAD_HDR_VERSION,
                           CHAINLOAD_HDR_F_RUN_BASE, FOOTPRINT);
    setup(T8140, HEAP_USED);
    assert(chainload_image(image, size, vars, NVARS) == 0);
    assert(next_stage.args[2] == home && next_stage.args[4] == home + CHAINLOAD_ENTRY_OFFSET);
    check_staging(image, size, home + image_size_for(size));
    assert(!strstr(message, "Mach-O"));
    free(image);
}

/* The file in a buffer of its own size, so a read past it is caught (ASan) */
static void bad_bytes(const u8 *bytes, size_t size)
{
    u8 *m = malloc(size);
    assert(m);
    memcpy(m, bytes, size);
    setup(T8112, HEAP_USED);
    refused(T8112, m, size, "malformed Mach-O image");
    assert(!allocs);
    free(m);
}

static void bad_macho(void (*spoil)(u8 *m), size_t size)
{
    u8 *m = make_macho(F_ALL);
    u8 *f = calloc(1, size);
    assert(f);
    memcpy(f, m, min(size, M_SIZE));
    spoil(f);
    bad_bytes(f, size);
    free(f);
    free(m);
}

/* A file that ends inside its load commands, with a command of the given type and size */
static void bad_tail(u32 cmd, u32 cmdsize, size_t size)
{
    u8 f[64] = {0};
    u32 hdr[8] = {0xfeedfacf, 0x0100000c, 2, 0xc, 1, size - 32, 4, 0};
    memcpy(f, hdr, sizeof(hdr));
    u32 c[4] = {cmd, cmdsize, 6, 0x44};
    memcpy(f + 32, c, min(sizeof(c), size - 32));
    bad_bytes(f, size);
}

#define SEG_F(i, f) (M_SEG(i) + offsetof(struct seg_cmd, f))

static void s_none(u8 *m) { (void)m; }
static void s_cpu(u8 *m) { put_u32(m, 4, 0x01000007); }
static void s_sizeofcmds(u8 *m) { put_u32(m, 20, M_SIZE); }
static void s_ncmds(u8 *m) { put_u32(m, 16, 7); }
static void s_cmdsize0(u8 *m) { put_u32(m, M_SEG(1) + 4, 0); }
static void s_cmdsize_long(u8 *m) { put_u32(m, M_SEG(4) + 4, 0x50); }
static void s_seg_short(u8 *m) { put_u32(m, 32 + 4, 0x100); }
static void s_no_thread(u8 *m) { put_u32(m, 32, 0x1b); }
static void s_flavor(u8 *m) { put_u32(m, 32 + 8, 1); }
static void s_pc0(u8 *m) { put_u64(m, 32 + 0x110, 0); }
static void s_pc_out(u8 *m) { put_u64(m, 32 + 0x110, M_VA + M_END); }
static void s_pc_odd(u8 *m) { put_u64(m, 32 + 0x110, M_VA + M_ENTRY + 2); }
static void s_two_threads(u8 *m)
{
    memcpy(m + M_SEG(5), m + 32, 0x120);
    put_u32(m, 16, 7);
    put_u32(m, 20, 0x120 + 5 * 0x48 + 0x120);
}
static void s_fileoff(u8 *m) { put_u64(m, SEG_F(2, fileoff), M_RODA + SZ_16K); }
static void s_file_past(u8 *m) { put_u64(m, SEG_F(3, filesize), M_SIZE); }
static void s_file_wrap(u8 *m) { put_u64(m, SEG_F(3, fileoff), ~0UL); }
static void s_file_gt_vm(u8 *m) { put_u64(m, SEG_F(1, filesize), M_TEXT_SIZE + 4); }
static void s_vm_wrap(u8 *m) { put_u64(m, SEG_F(3, vmsize), ~0UL); }
static void s_base(u8 *m) { put_u64(m, SEG_F(0, vmaddr), M_VA + 0x1000); }
static void s_no_pyld(u8 *m) { memcpy(m + SEG_F(4, segname), "PYLX", 4); }
static void s_two_pyld(u8 *m) { memcpy(m + SEG_F(2, segname), "PYLD", 4); }
/* PYLD below _end, past the file part: its bytes would land in .bss */
static void s_pyld_inside(u8 *m) { put_u64(m, SEG_F(4, vmaddr), M_VA + M_FILE_END + 0x10000); }
/* PYLD's bytes start in the file after where it starts in memory */
static void s_pyld_after(u8 *m) { put_u64(m, SEG_F(4, fileoff), M_END + 0x10); }
/* No header segment: the file's offsets are not the image's offsets from its first segment */
static void s_no_hdr_seg(u8 *m)
{
    put_u64(m, SEG_F(0, vmsize), 0);
    put_u64(m, SEG_F(0, filesize), 0);
}
/* All of it 4 KiB off the 16 KiB steps the image's base needs */
static void s_unaligned(u8 *m)
{
    for (int i = 0; i < 5; i++) {
        u64 va;
        memcpy(&va, m + SEG_F(i, vmaddr), sizeof(va));
        put_u64(m, SEG_F(i, vmaddr), va + 0x1000);
    }
    put_u64(m, 32 + 0x110, M_VA + 0x1000 + M_ENTRY);
}
/* A first thread without an entry, then a good one */
static void s_thread_pc0(u8 *m)
{
    s_two_threads(m);
    put_u64(m, 32 + 0x110, 0);
}
static void s_pyld_small(u8 *m) { put_u64(m, SEG_F(4, vmsize), 4); }
static void s_pyld_off(u8 *m) { put_u64(m, SEG_F(4, fileoff), M_SIZE + 1); }
static void s_pyld_early(u8 *m) { put_u64(m, SEG_F(4, fileoff), M_DATA); }
static void s_huge(u8 *m)
{
    put_u64(m, SEG_F(3, vmsize), 65UL << 20);
    put_u64(m, SEG_F(4, vmaddr), M_VA + M_DATA + (65UL << 20));
}
static void s_hdr_past(u8 *m)
{
    /* An entry whose load header would lie past the file part */
    put_u64(m, SEG_F(3, filesize), 0);
    put_u64(m, SEG_F(4, fileoff), M_DATA);
    put_u64(m, 32 + 0x110, M_VA + M_DATA - 0x10);
}

static void malformed_macho_is_refused(void)
{
    bad_macho(s_none, 31);
    bad_macho(s_none, 4);
    bad_macho(s_cpu, M_SIZE);
    bad_macho(s_sizeofcmds, M_SIZE);
    bad_macho(s_ncmds, M_SIZE);
    bad_macho(s_cmdsize0, M_SIZE);
    bad_macho(s_cmdsize_long, M_SIZE);
    bad_macho(s_seg_short, M_SIZE);
    bad_macho(s_no_thread, M_SIZE);
    bad_macho(s_flavor, M_SIZE);
    bad_macho(s_pc0, M_SIZE);
    bad_macho(s_pc_out, M_SIZE);
    bad_macho(s_pc_odd, M_SIZE);
    bad_macho(s_two_threads, M_SIZE);
    bad_macho(s_fileoff, M_SIZE);
    bad_macho(s_file_past, M_SIZE);
    bad_macho(s_file_wrap, M_SIZE);
    bad_macho(s_file_gt_vm, M_SIZE);
    bad_macho(s_vm_wrap, M_SIZE);
    bad_macho(s_base, M_SIZE);
    bad_macho(s_no_pyld, M_SIZE);
    bad_macho(s_two_pyld, M_SIZE);
    bad_macho(s_pyld_inside, M_SIZE);
    bad_macho(s_pyld_small, M_SIZE);
    bad_macho(s_pyld_off, M_SIZE);
    bad_macho(s_pyld_early, M_SIZE);
    bad_macho(s_huge, M_SIZE);
    bad_macho(s_hdr_past, M_SIZE);
    bad_macho(s_pyld_after, M_END + 0x100);
    bad_macho(s_no_hdr_seg, M_SIZE);
    bad_macho(s_unaligned, M_SIZE);
    bad_macho(s_thread_pc0, M_SIZE);
    /* Files that end inside a load command */
    bad_tail(0x1b, 4, 36);
    bad_tail(0x1b, 0, 40);
    bad_tail(0x5, 16, 48);
    bad_tail(0x19, 16, 48);
    bad_tail(0x19, 0x48, 48);
    /* A file cut inside its appended bytes is still a whole image with fewer of them */
    u8 *m = make_macho(F_ALL);
    setup(T8112, HEAP_USED);
    assert(chainload_image(m, M_FILE_END, vars, NVARS) == 0);
    free(m);
}

/* Optional: a built Mach-O Stage 2 (build/aura.macho with its payloads appended) */
static void built_macho_is_placed(void)
{
    const char *path = getenv("AURA_STAGE2_MACHO");
    if (!path)
        return;
    FILE *f = fopen(path, "rb");
    assert(f && !fseek(f, 0, SEEK_END));
    long length = ftell(f);
    assert(length > 0 && (u64)length < RAM_SIZE / 4);
    rewind(f);
    size_t size = (size_t)length;
    u8 *m = malloc(size);
    assert(m && fread(m, 1, size, f) == size && !fclose(f));
    u64 split = 0, entry = 0;
    u64 flat = chainload_macho(m, size, &split, &entry);
    assert(flat);
    u64 end = flat - (size - split), hdr_off = entry + CHAINLOAD_HDR_OFFSET - CHAINLOAD_ENTRY_OFFSET;
    struct chainload_header lh;
    memcpy(&lh, m + hdr_off, sizeof(lh));
    /* The built image's own load header, right after its _start, covers it up to _end */
    assert(lh.magic == CHAINLOAD_HDR_MAGIC && lh.footprint == end);
    setup(T8112, HEAP_USED);
    cur_boot_args.top_of_kernel_data = home + 0x4000000;
    live_heap = heap_next = cur_boot_args.top_of_kernel_data + 0x1000000;
    FOOTPRINT = end;
    assert(chainload_image(m, size, vars, NVARS) == 0);
    check_macho_layout(m, size, split, end, entry, hdr_off);
    printf("built Mach-O: %zu bytes, entry +%#lx, _file_end %#lx, _end %#lx, %zu appended\n",
           size, entry, split, end, size - split);
    free(m);
    FOOTPRINT = 0x410000UL;
}

int main(void)
{
    macho_is_laid_out_as_iboot_would();
    raw_is_unchanged();
    malformed_macho_is_refused();
    built_macho_is_placed();
    puts("chainload Mach-O PASS");
    return 0;
}
'''


def test_chainload_takes_a_macho_stage2(tmp_path):
    compile_and_run(tmp_path, "chainload-macho", placement_harness() + MAIN)


def test_chainload_reads_no_byte_outside_a_macho(tmp_path):
    """The same run with AddressSanitizer: a load command read past the file fails it."""
    binary = tmp_path / "chainload-macho-asan"
    flags = ["-fsanitize=address,undefined", "-fno-sanitize-recover=all", "-g"]
    try:
        subprocess.run([*host_cc(), *flags, "-x", "c", "-", "-o", str(binary)],
                       input="int main(void){return 0;}", text=True, check=True,
                       capture_output=True)
    except (subprocess.CalledProcessError, FileNotFoundError):
        pytest.skip("the host compiler has no AddressSanitizer")
    subprocess.run([*host_cc(), "-std=gnu11", "-Wall", "-Wextra", "-Werror",
                    "-Wno-unused-parameter", "-Wno-unused-function", *flags,
                    "-x", "c", "-", "-o", str(binary)],
                   input=placement_harness() + MAIN, text=True, check=True)
    env = dict(os.environ, ASAN_OPTIONS="detect_leaks=0")
    subprocess.run([str(binary)], check=True, env=env)
