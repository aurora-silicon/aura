# SPDX-License-Identifier: MIT
"""Hand every video encoder's preloaded firmware over, each matched to its ADT node by address.

kboot.c's dt_set_ave() runs unchanged (copied out of src/kboot.c with the reserved-memory helpers
it calls) on device trees built here, against a small ADT model, with src/devicetree.c and
libfdt. Covered:

  1. a lone encoder (the M1 Pro's, the M2's) is handed over as before: ADT ave0 or ave, its
     firmware reserved, its CRCs in /chosen, its status left as the DT has it;
  2. both M1 Max encoders are handed over, each from its own ADT node;
  3. an M1 Max encoder whose ADT node is absent, not preloaded or has a bad segment list is
     disabled, and encoder 0 is not; the disabled encoder's DARTs are disabled with it, except
     one that another enabled node still names;
  4. an encoder whose preloaded copy differs from encoder 0's is still handed over with its own
     per-node CRCs, while /chosen keeps encoder 0's CRCs untouched;
  5. the M1 Ultra: two dies with the same die-local addresses, each node matched to the ADT
     encoder at its translated address;
  6. the M2 encoder's DART window base is read from the DART named after its ADT encoder;
  7. ADT names other than "ave" and "ave<N>" are never taken for an encoder;
  8. dt_set_ave_dapf() programs the CPU DART filter (dart-ave<N>) of every encoder after the
     first that the next stage gets, leaves encoder 0's to dapf.c, disables an encoder whose
     filter fails, with its DARTs (and reports a failure to disable it, which stops the handoff), and leaves
     T8140's inherited filters alone;
  9. the M3 (T8122) encoder of a J615, with the segment list of its live ADT, is handed over at
     its DART's window (vm-base plus the segment's offset, where iBoot left it) with no SoC list
     naming it; with an IPSW ADT (no preload), an offset past the window or a remap address
     other than the window address it is disabled;
  10. both M3 Max (T6031) encoders of a J514c (IPSW ADT, modelled segment lists) are handed over,
     each at its own DART's window, and dart-ave1 is programmed only when the DT enables ave1;
  11. a node is an encoder by its compatible naming the AVE block ("apple,ave" or
     "apple,t<SoC>-ave"), never the decoder or a longer name; every SoC reads its window base
     from its DART, and an encoder whose DART has no vm-base is disabled (M1 Pro and M2 alike);
  12. with vm-base 0 (the M1 family) the segments must have the live M1 shape: TEXT remapped at
     its physical address, 16K-aligned offsets inside the 32-bit DART; a node whose fallback
     compatible is another encoder's first is handed over once; an encoder 0 whose dart-ave0
     filter dapf.c failed to program is left off, one dapf.c skipped is programmed here (and left
     off if that fails), and dart-ave keeps its inherited filter;
  13. both M4 Max (T6041, J616c) encoders with the live J616c ADT layout and differing per-instance
     CRCs are handed over with per-node CRCs, /chosen keeps ave0's CRCs, and dart-ave1's DAPF
     handles already-programmed, skipped, and failed dapf.c states;
  14. J700 (T8140) end-to-end ADT fixtures for both unit types: an ave1-only unit (0x289100000,
     VENC1) with a boot controller reserves the encoder and both DARTs, with the firmware
     handoff intact and all six power states off. Missing controller, DART or preload leaves
     them disabled. An ave-only unit enables encoder 0 and its chain. Other SoCs are unchanged.

The harness also runs one DTB against an ADT modelled from it (`dtb <in> <out> <mode>`), which
compares two versions of the handoff on a kernel's device trees.
"""

from pathlib import Path
import subprocess

from host_compiler import host_cc


def region(source, start_marker, end_marker):
    start = source.index(start_marker)
    return source[start:source.index(end_marker, start)]


# dt_reserve_asc_segments_at() reads the DART's input range only for a DRAM-only reservation; the
# encoder handoff reserves with dram_only false, so the read never runs here. A kboot.c that has
# the helper gets a stand-in that reports no range (the helper itself reads DART registers).
DART_VA_BITS_STUB = r"""
static int dt_device_dart_va_bits(int fdt_node, int adt_node, u32 *bits)
{
    (void)fdt_node;
    (void)adt_node;
    (void)bits;
    return -1;
}
"""


def handoff_source(source):
    """The handoff and the reserved-memory helpers it calls, from a kboot.c."""
    stub = DART_VA_BITS_STUB if "static int dt_device_dart_va_bits(int fdt_node" in source else ""
    return stub + "\n".join([
        region(source, "static int dt_device_set_reserved_mem(int node",
               "static int dt_device_set_reserved_mem_from_dart("),
        region(source, "static int dt_get_or_add_reserved_mem(const char *node_name",
               "static int dt_device_add_mem_region("),
        region(source, "static int dt_reserve_asc_segments_at(int fdt_node",
               "static int dt_reserve_asc_segments(const char"),
        region(source, "/*\n * The AVE video encoders run firmware that iBoot preloads",
               "static const char *const ane_compatibles[]"),
    ])


HARNESS = r'''
#include <assert.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "adt.h"
#include "devicetree.h"
#include "libfdt/libfdt.h"

#define ARRAY_SIZE(x) (sizeof(x) / sizeof((x)[0]))

#define ALIGN_UP(x, a) (((x) + ((a) - 1)) & ~((u64)(a) - 1))
#ifndef UINT64_MAX
#define UINT64_MAX (~0ULL)
#endif
enum { T6030 = 0x6030, T8132 = 0x8132, T8140 = 0x8140 };
static u32 chip_id;
static void *dt;
static int dt_bufsize __attribute__((unused)) = 1 << 20;

static char programmed[256];
static const char *failing_dart;
static int dapf_init(const char *path, int index)
{
    assert(index == 3);
    strcat(programmed, path);
    strcat(programmed, " ");
    return failing_dart && !strcmp(path, failing_dart) ? -1 : 0;
}
/* dapf.c's predicate: T8140 keeps every inherited filter but its MTP's and PMP's. */
static bool dapf_keeps_inherited(const char *path)
{
    return chip_id == T8140 && strcmp(path, "/arm-io/dart-mtp") && strcmp(path, "/arm-io/dart-pmp");
}
/*
 * dapf.c's dapf_entries hold encoder 0's filter, dart-ave0: dapf_init_fdt() programs it, or fails
 * (failing_entry), or skips it (skipped_entry: a tree without the "ave" alias, as on T6041).
 */
static const char *failing_entry, *skipped_entry, *programmed_entry;
static bool dapf_failed(const char *path)
{
    return failing_entry && !strcmp(path, failing_entry);
}
static bool dapf_programmed(const char *path)
{
    bool listed = !strcmp(path, "/arm-io/dart-ave0") ||
                  (programmed_entry && !strcmp(path, programmed_entry));
    return listed && !dapf_failed(path) && !(skipped_entry && !strcmp(path, skipped_entry));
}
/* dapf.c's predicate: dart-ave (one encoder, M2 through M5) keeps the filter iBoot left. */
static bool dapf_ave_filter_inherited(const char *path)
{
    return !strcmp(path, "/arm-io/dart-ave");
}
void *adt;
static struct { u64 phys_base; } cur_boot_args = {0x800000000000ULL};

static char logbuf[16384];
static size_t loglen;
static int log_vprintf(const char *fmt, va_list ap)
{
    int n = vsnprintf(logbuf + loglen, sizeof(logbuf) - loglen, fmt, ap);
    if (n > 0)
        loglen += (size_t)n < sizeof(logbuf) - loglen ? (size_t)n : sizeof(logbuf) - loglen - 1;
    return n;
}
static int log_printf(const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    int n = log_vprintf(fmt, ap);
    va_end(ap);
    return n;
}
/* src/devicetree.c logs through utils.h's printf, which is debug_printf. */
int debug_printf(const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    int n = log_vprintf(fmt, ap);
    va_end(ap);
    return n;
}
#define printf log_printf
#define bail(...) do { printf(__VA_ARGS__); return -1; } while (0)

/* ---------- the ADT model: /arm-io with encoders and DARTs, and /chosen ---------- */
#define ADT_ARM_IO 1
#define ADT_CHOSEN 2
#define ADT_NODE0 100
struct anode {
    char name[24];
    u64 addr;
    int preloaded;
    int nseg;
    struct adt_segment_ranges seg[4];
    char names[32];
    u64 vm_base; /* DARTs */
    int has_vm_base;
    u32 crc[4];
};
static struct anode anodes[24];
static int nanodes;
static u64 dram_base = 0x10000000000ULL;

static struct anode *anode_at(int off)
{
    return off >= ADT_NODE0 && off < ADT_NODE0 + nanodes ? &anodes[off - ADT_NODE0] : NULL;
}

int adt_path_offset(const void *a, const char *path)
{
    (void)a;
    if (!strcmp(path, "/arm-io"))
        return ADT_ARM_IO;
    if (!strcmp(path, "/chosen"))
        return ADT_CHOSEN;
    if (strncmp(path, "/arm-io/", 8))
        return -1;
    for (int i = 0; i < nanodes; i++)
        if (!strcmp(anodes[i].name, path + 8))
            return ADT_NODE0 + i;
    return -1;
}

int adt_path_offset_trace(const void *a, const char *path, int *trace)
{
    int off = adt_path_offset(a, path);
    if (off < ADT_NODE0)
        return -1;
    trace[0] = ADT_ARM_IO;
    trace[1] = off;
    trace[2] = 0;
    return off;
}

int adt_get_reg(const void *a, int *path, const char *prop, int idx, u64 *addr, u64 *size)
{
    (void)a;
    struct anode *n = anode_at(path[1]);
    if (path[0] != ADT_ARM_IO || path[2] || !n || strcmp(prop, "reg") || idx || !n->addr)
        return -1;
    *addr = n->addr;
    if (size)
        *size = 0x4000;
    return 0;
}

int adt_get_child_count(const void *a, int off)
{
    (void)a;
    return off == ADT_ARM_IO ? nanodes : 0;
}
int adt_first_child_offset(const void *a, int off)
{
    (void)a; (void)off;
    return ADT_NODE0;
}
int adt_next_sibling_offset(const void *a, int off)
{
    (void)a;
    return off + 1;
}
const char *adt_get_name(const void *a, int off)
{
    (void)a;
    struct anode *n = anode_at(off);
    return n ? n->name : NULL;
}

static u32 one = 1;
const void *adt_getprop(const void *a, int off, const char *name, u32 *len)
{
    (void)a;
    struct anode *n = anode_at(off);
    if (off == ADT_CHOSEN && !strcmp(name, "dram-base")) {
        *len = sizeof(dram_base);
        return &dram_base;
    }
    if (!n)
        return NULL;
    if (!strcmp(name, "pre-loaded") && n->preloaded) {
        *len = sizeof(one);
        return &one;
    }
    if (!strcmp(name, "segment-ranges") && n->nseg) {
        *len = n->nseg * sizeof(n->seg[0]);
        return n->seg;
    }
    if (!strcmp(name, "segment-names") && n->nseg) {
        *len = strlen(n->names) + 1;
        return n->names;
    }
    if (!strcmp(name, "vm-base") && n->has_vm_base) {
        *len = sizeof(n->vm_base);
        return &n->vm_base;
    }
    return NULL;
}

int adt_getprop_copy(const void *a, int off, const char *name, void *out, size_t len)
{
    u32 plen;
    const void *p = adt_getprop(a, off, name, &plen);
    if (!p || plen != len)
        return -1;
    memcpy(out, p, len);
    return plen;
}

/* The firmware copies are not in host memory: each segment's CRC is the model's. */
u32 tinf_crc32(const void *data, u32 size)
{
    (void)size;
    for (int i = 0; i < nanodes; i++)
        for (int j = 0; j < anodes[i].nseg; j++)
            if (anodes[i].seg[j].phys == (u64)data)
                return anodes[i].crc[j];
    return 0;
}

static struct anode *add_dart(const char *name, u64 vm_base);

/* An encoder and its DART (dart-<name>, vm-base 0 as on the M1 Pro; add_dart() changes it). */
static struct anode *add_encoder(const char *name, u64 addr)
{
    char dart[32];
    snprintf(dart, sizeof(dart), "dart-%s", name);
    add_dart(dart, 0);
    assert(nanodes < (int)ARRAY_SIZE(anodes));
    struct anode *n = &anodes[nanodes];
    memset(n, 0, sizeof(*n));
    snprintf(n->name, sizeof(n->name), "%s", name);
    n->addr = addr;
    n->preloaded = 1;
    n->nseg = 2;
    /* Each encoder its own copy, below the OS. */
    u64 phys = dram_base + 0x100000000ULL + nanodes * 0x1000000ULL;
    /* vm-base 0 (M1 family, live M1 Pro ADT): TEXT's remap is its physical address. */
    n->seg[0] = (struct adt_segment_ranges){phys, 0, phys, 0xd0000, 0};
    n->seg[1] = (struct adt_segment_ranges){phys + 0x100000, 0xd0000, 0x1f0000d0000ULL + nanodes * 0x1000000ULL, 0x128000, 0};
    strcpy(n->names, "__TEXT;__DATA");
    n->crc[0] = 0x460c7a7c;
    n->crc[1] = 0x12345678;
    nanodes++;
    return n;
}

static struct anode *add_dart(const char *name, u64 vm_base)
{
    /*
     * From the M2 on (vm-base not 0), iBoot remaps each of the encoder's segments to the window:
     * vm-base plus the segment's offset, as in every live ADT (M2, M3, M4, M4 Pro, A18 Pro).
     */
    for (int i = 0; vm_base && !strncmp(name, "dart-", 5) && i < nanodes; i++)
        if (!strcmp(anodes[i].name, name + 5))
            for (int s = 0; s < anodes[i].nseg; s++)
                anodes[i].seg[s].remap = vm_base + anodes[i].seg[s].iova;
    for (int i = 0; i < nanodes; i++) {
        if (!strcmp(anodes[i].name, name)) {
            anodes[i].vm_base = vm_base;
            return &anodes[i];
        }
    }
    assert(nanodes < (int)ARRAY_SIZE(anodes));
    struct anode *n = &anodes[nanodes++];
    memset(n, 0, sizeof(*n));
    snprintf(n->name, sizeof(n->name), "%s", name);
    n->addr = 0x1000;
    n->vm_base = vm_base;
    n->has_vm_base = 1;
    return n;
}

/* The DART's ADT node has no vm-base. */
static void no_vm_base(const char *name)
{
    for (int i = 0; i < nanodes; i++)
        if (!strcmp(anodes[i].name, name))
            anodes[i].has_vm_base = 0;
}
''' + "@REGION@" + r'''

/* ---------- device trees ---------- */
static unsigned char blob[1 << 20];

static void reg2(fdt32_t *v, u64 a, u64 s)
{
    v[0] = cpu_to_fdt32(a >> 32); v[1] = cpu_to_fdt32(a);
    v[2] = cpu_to_fdt32(s >> 32); v[3] = cpu_to_fdt32(s);
}

/*
 * A tree with /chosen, /reserved-memory and one bus per die, as the kernel's M1 DTs. libfdt adds
 * a subnode before its siblings, so nodes are added last first to get the kernel DT's order.
 */
static void tree(int dies)
{
    dt = blob;
    assert(!fdt_create_empty_tree(dt, sizeof(blob)));
    assert(!fdt_setprop_u32(dt, 0, "#address-cells", 2));
    assert(!fdt_setprop_u32(dt, 0, "#size-cells", 2));
    assert(fdt_add_subnode(dt, 0, "chosen") >= 0);
    int rm = fdt_add_subnode(dt, 0, "reserved-memory");
    assert(rm >= 0);
    for (int d = dies - 1; d >= 0; d--) {
        char name[32];
        snprintf(name, sizeof(name), d ? "soc@2200000000" : "soc@200000000");
        int soc = fdt_add_subnode(dt, 0, name);
        assert(soc >= 0);
        assert(!fdt_setprop_u32(dt, soc, "#address-cells", 2));
        assert(!fdt_setprop_u32(dt, soc, "#size-cells", 2));
        fdt32_t r[6] = {cpu_to_fdt32(2), 0, cpu_to_fdt32(d ? 0x22 : 2), 0, cpu_to_fdt32(4), 0};
        assert(!fdt_setprop(dt, soc, "ranges", r, sizeof(r)));
    }
    nanodes = 0;
    loglen = 0;
    logbuf[0] = 0;
    programmed[0] = 0;
    failing_dart = NULL;
    failing_entry = NULL;
    skipped_entry = NULL;
    programmed_entry = NULL;
    chip_id = 0;
}

static int bus(int die)
{
    int n = fdt_path_offset(dt, die ? "/soc@2200000000" : "/soc@200000000");
    assert(n >= 0);
    return n;
}

static void encoder(int die, const char *compat, u64 addr, const char *status)
{
    char name[48];
    snprintf(name, sizeof(name), "video-codec@%llx", (unsigned long long)addr);
    int n = fdt_add_subnode(dt, bus(die), name);
    assert(n >= 0);
    assert(!fdt_setprop_string(dt, n, "compatible", compat));
    fdt32_t r[4];
    reg2(r, addr, 0x45c000);
    assert(!fdt_setprop(dt, n, "reg", r, sizeof(r)));
    if (status)
        assert(!fdt_setprop_string(dt, n, "status", status));
}

/* An encoder node with the SoC's compatible and the block's ("apple,t8122-ave", "apple,ave"). */
static void encoder2(int die, const char *soc, const char *block, u64 addr, const char *status)
{
    encoder(die, soc, addr, status);
    char path[64];
    snprintf(path, sizeof(path), "%s/video-codec@%llx", die ? "/soc@2200000000" : "/soc@200000000",
             (unsigned long long)addr);
    int n = fdt_path_offset(dt, path);
    assert(n >= 0 && !fdt_appendprop_string(dt, n, "compatible", block));
}

static int enc(int die, u64 addr)
{
    char path[64];
    snprintf(path, sizeof(path), "%s/video-codec@%llx", die ? "/soc@2200000000" : "/soc@200000000",
             (unsigned long long)addr);
    int n = fdt_path_offset(dt, path);
    assert(n >= 0);
    return n;
}

static const char *status(int die, u64 addr)
{
    const char *s = fdt_getprop(dt, enc(die, addr), "status", NULL);
    return s ? s : "(none)";
}

/* The physical address of the first firmware region the node was given, or 0. */
static u64 firmware(int die, u64 addr, int idx)
{
    int len;
    const fdt32_t *mr = fdt_getprop(dt, enc(die, addr), "memory-region", &len);
    if (!mr || len < (idx + 1) * 4)
        return 0;
    int rn = fdt_node_offset_by_phandle(dt, fdt32_to_cpu(mr[idx]));
    assert(rn >= 0);
    const fdt64_t *r = fdt_getprop(dt, rn, "reg", NULL);
    return fdt64_to_cpu(r[0]);
}

/* The device address the node's firmware region @idx is mapped at (its iommu-addresses). */
static u64 iova_at(int die, u64 addr, int idx)
{
    int len;
    const fdt32_t *mr = fdt_getprop(dt, enc(die, addr), "memory-region", &len);
    assert(mr && len >= (idx + 1) * 4);
    int rn = fdt_node_offset_by_phandle(dt, fdt32_to_cpu(mr[idx]));
    const fdt32_t *ia = fdt_getprop(dt, rn, "iommu-addresses", &len);
    assert(ia && len >= 20);
    return ((u64)fdt32_to_cpu(ia[1]) << 32) | fdt32_to_cpu(ia[2]);
}

static u64 iova(int die, u64 addr)
{
    return iova_at(die, addr, 0);
}

static const char *chosen(const char *prop)
{
    const char *s = fdt_getprop(dt, fdt_path_offset(dt, "/chosen"), prop, NULL);
    return s ? s : "";
}

static const char *node_prop(int die, u64 addr, const char *prop)
{
    const char *s = fdt_getprop(dt, enc(die, addr), prop, NULL);
    return s ? s : "";
}

#define CHECK(c) do { if (!(c)) { fprintf(stderr, "FAIL %s:%d: %s\nlog:\n%s\n", __FILE__, __LINE__, #c, logbuf); exit(1); } } while (0)

#define M1_ENC0 0x40d100000ULL
#define M1_ENC1 0x507100000ULL

/*
 * Give the encoder at @addr its two DARTs, iommu@<addr - 0xd0000> and iommu@<addr - 0xc0000> as
 * on the M1 family, with phandles, and name them in its iommus. Returns the first DART's phandle.
 */
static u32 encoder_darts(int die, u64 addr)
{
    u32 ph[2];
    for (int i = 1; i >= 0; i--) {
        char name[48];
        snprintf(name, sizeof(name), "iommu@%llx", (unsigned long long)(addr - 0xd0000 + i * 0x10000));
        int n = fdt_add_subnode(dt, bus(die), name);
        assert(n >= 0);
        assert(!fdt_setprop_string(dt, n, "compatible", "apple,t6000-dart"));
        assert(!fdt_setprop_u32(dt, n, "#iommu-cells", 1));
        assert(!fdt_setprop_string(dt, n, "status", "okay"));
        assert(!fdt_generate_phandle(dt, &ph[i]) && !fdt_setprop_u32(dt, n, "phandle", ph[i]));
    }
    fdt32_t v[4] = {cpu_to_fdt32(ph[0]), 0, cpu_to_fdt32(ph[1]), 0};
    assert(!fdt_setprop(dt, enc(die, addr), "iommus", v, sizeof(v)));
    return ph[0];
}

static const char *dart_status(int die, u64 addr, int i)
{
    char path[64];
    snprintf(path, sizeof(path), "%s/iommu@%llx", die ? "/soc@2200000000" : "/soc@200000000",
             (unsigned long long)(addr - 0xd0000 + i * 0x10000));
    int n = fdt_path_offset(dt, path);
    assert(n >= 0);
    const char *st = fdt_getprop(dt, n, "status", NULL);
    return st ? st : "(none)";
}

static void m1max(void)
{
    tree(1);
    encoder(0, "apple,t6000-ave", M1_ENC1, "okay");
    encoder(0, "apple,t6000-ave", M1_ENC0, "okay");
}

static int scenarios(void)
{
    struct anode *a;

    /* 1: the M1 Pro, one encoder, ADT ave0 */
    tree(1);
    encoder(0, "apple,t6000-ave", M1_ENC0, "okay");
    a = add_encoder("ave0", M1_ENC0);
    add_dart("dart-ave0", 0);
    CHECK(!dt_set_ave());
    CHECK(!strcmp(status(0, M1_ENC0), "okay"));
    CHECK(firmware(0, M1_ENC0, 0) == a->seg[0].phys && firmware(0, M1_ENC0, 1) == a->seg[1].phys);
    CHECK(iova(0, M1_ENC0) == 0); /* the 6070 firmware runs from DART address zero */
    CHECK(!strcmp(chosen("aurora,ave-text-crc32"), "460c7a7c"));
    CHECK(!strcmp(chosen("aurora,ave-data-crc32"), "12345678"));
    CHECK(!strcmp(node_prop(0, M1_ENC0, "aurora,ave-text-crc32"), "460c7a7c"));
    CHECK(!strcmp(node_prop(0, M1_ENC0, "aurora,ave-data-crc32"), "12345678"));
    CHECK(!strstr(logbuf, "AVE"));
    puts("PASS: M1 Pro encoder handed over from ADT ave0");

    /* A lone encoder the DT leaves off is still given its firmware, and left off. */
    tree(1);
    encoder(0, "apple,t6000-ave", M1_ENC0, "disabled");
    add_encoder("ave0", M1_ENC0);
    CHECK(!dt_set_ave());
    CHECK(!strcmp(status(0, M1_ENC0), "disabled") && firmware(0, M1_ENC0, 0));
    puts("PASS: lone encoder left as the DT has it");

    /* 2: the M1 Max, both encoders */
    m1max();
    a = add_encoder("ave0", M1_ENC0);
    struct anode *b = add_encoder("ave1", M1_ENC1);
    CHECK(!dt_set_ave());
    CHECK(!strcmp(status(0, M1_ENC0), "okay") && !strcmp(status(0, M1_ENC1), "okay"));
    CHECK(firmware(0, M1_ENC0, 0) == a->seg[0].phys && firmware(0, M1_ENC1, 0) == b->seg[0].phys);
    CHECK(firmware(0, M1_ENC1, 1) == b->seg[1].phys);
    CHECK(strstr(logbuf, "video-codec@507100000 handed over from ADT /arm-io/ave1"));
    puts("PASS: M1 Max encoders 0 and 1 handed over, each from its own ADT node");

    /* The ADT lists its encoders in any order; addresses decide. */
    m1max();
    b = add_encoder("ave1", M1_ENC1);
    a = add_encoder("ave0", M1_ENC0);
    CHECK(!dt_set_ave());
    CHECK(firmware(0, M1_ENC0, 0) == a->seg[0].phys && firmware(0, M1_ENC1, 0) == b->seg[0].phys);
    puts("PASS: ADT order does not matter");

    /* 3: encoder 1 absent from the ADT, not preloaded, or with a bad segment list */
    for (int c = 0; c < 4; c++) {
        m1max();
        a = add_encoder("ave0", M1_ENC0);
        if (c == 1) {
            add_encoder("ave1", M1_ENC1)->preloaded = 0;
        } else if (c == 2) {
            b = add_encoder("ave1", M1_ENC1);
            b->seg[1].phys = b->seg[0].phys; /* overlapping */
        } else if (c == 3) {
            add_encoder("ave1", M1_ENC1 + 0x100000); /* another block's address */
        }
        CHECK(!dt_set_ave());
        CHECK(!strcmp(status(0, M1_ENC0), "okay") && firmware(0, M1_ENC0, 0) == a->seg[0].phys);
        CHECK(!strcmp(status(0, M1_ENC1), "disabled") && !firmware(0, M1_ENC1, 0));
        CHECK(strstr(logbuf, "video-codec@507100000 disabled"));
        CHECK(!strcmp(chosen("aurora,ave-text-crc32"), "460c7a7c"));
    }
    puts("PASS: encoder 1 absent, not preloaded, bad segments or elsewhere: disabled; encoder 0 kept");

    /* A disabled encoder's DARTs go off with it; the handed-over encoder's stay on. */
    m1max();
    encoder_darts(0, M1_ENC0);
    encoder_darts(0, M1_ENC1);
    add_encoder("ave0", M1_ENC0);
    add_encoder("ave1", M1_ENC1)->preloaded = 0;
    CHECK(!dt_set_ave());
    CHECK(!strcmp(status(0, M1_ENC1), "disabled"));
    CHECK(!strcmp(dart_status(0, M1_ENC1, 0), "disabled") &&
          !strcmp(dart_status(0, M1_ENC1, 1), "disabled"));
    CHECK(!strcmp(status(0, M1_ENC0), "okay"));
    CHECK(!strcmp(dart_status(0, M1_ENC0, 0), "okay") && !strcmp(dart_status(0, M1_ENC0, 1), "okay"));
    CHECK(strstr(logbuf, "AVE DART iommu@507030000 disabled with its encoder"));
    puts("PASS: a disabled encoder's DARTs are disabled with it, the other encoder's kept");

    /* A DART that an enabled node still names stays on. */
    m1max();
    encoder_darts(0, M1_ENC0);
    u32 shared = encoder_darts(0, M1_ENC1);
    {
        int n = fdt_add_subnode(dt, bus(0), "dma@507020000");
        assert(n >= 0);
        fdt32_t v[2] = {cpu_to_fdt32(shared), cpu_to_fdt32(1)};
        assert(!fdt_setprop(dt, n, "iommus", v, sizeof(v)));
    }
    add_encoder("ave0", M1_ENC0);
    CHECK(!dt_set_ave());
    CHECK(!strcmp(status(0, M1_ENC1), "disabled"));
    CHECK(!strcmp(dart_status(0, M1_ENC1, 0), "okay") &&
          !strcmp(dart_status(0, M1_ENC1, 1), "disabled"));
    puts("PASS: a DART another enabled node names stays on");

    /* A malformed consumer cannot establish that either provider is unused. */
    m1max();
    encoder_darts(0, M1_ENC0);
    shared = encoder_darts(0, M1_ENC1);
    int consumer = fdt_add_subnode(dt, bus(0), "dma-unknown");
    fdt32_t truncated = cpu_to_fdt32(shared);
    CHECK(consumer >= 0 && !fdt_setprop(dt, consumer, "iommus", &truncated, sizeof(truncated)));
    add_encoder("ave0", M1_ENC0);
    CHECK(!dt_set_ave());
    CHECK(!strcmp(dart_status(0, M1_ENC1, 0), "okay"));
    CHECK(!strcmp(dart_status(0, M1_ENC1, 1), "okay"));

    /* Truncated, corrupted, or prematurely terminated consumer scans keep the DART enabled. */
    for (int mode = 0; mode < 3; mode++) {
        m1max();
        encoder_darts(0, M1_ENC0);
        shared = encoder_darts(0, M1_ENC1);
        CHECK(!fdt_setprop_string(dt, enc(0, M1_ENC1), "status", "disabled"));
        CHECK(!dt_iommu_in_use(shared));
        int cut = fdt_path_offset(dt, "/chosen");
        CHECK(cut > 0);
        if (mode == 0) {
            fdt_set_size_dt_struct(dt, (uint32_t)cut);
        } else {
            fdt32_t *tagp = (fdt32_t *)(blob + fdt_off_dt_struct(dt) + cut);
            *tagp = cpu_to_fdt32(mode == 1 ? 0xdeadbeefU : FDT_END);
        }
        CHECK(dt_iommu_in_use(shared));
        CHECK(!dt_ave_disable_darts(&shared, 1));
        CHECK(!strcmp(dart_status(0, M1_ENC1, 0), "okay"));
    }
    puts("PASS: incomplete consumer scan keeps AVE DART enabled");

    /*
     * Early root closure (FDT_END_NODE where a top-level child begins, leaving
     * trailing nodes unexamined without FDT_END) and missing terminal FDT_END
     * after root closure must both fail closed and keep the DART enabled.
     */
    for (int mode = 0; mode < 2; mode++) {
        m1max();
        encoder_darts(0, M1_ENC0);
        shared = encoder_darts(0, M1_ENC1);
        CHECK(!fdt_setprop_string(dt, enc(0, M1_ENC1), "status", "disabled"));
        CHECK(!dt_iommu_in_use(shared));
        if (mode == 0) {
            int cut = fdt_path_offset(dt, "/chosen");
            CHECK(cut > 0);
            fdt32_t *tagp = (fdt32_t *)(blob + fdt_off_dt_struct(dt) + cut);
            *tagp = cpu_to_fdt32(FDT_END_NODE);
            CHECK(dt_iommu_in_use(shared));
            CHECK(!dt_ave_disable_darts(&shared, 1));
            *tagp = cpu_to_fdt32(FDT_BEGIN_NODE);
            CHECK(!strcmp(dart_status(0, M1_ENC1, 0), "okay"));
        } else {
            uint32_t struct_sz = fdt_size_dt_struct(dt);
            CHECK(struct_sz >= FDT_TAGSIZE);
            fdt_set_size_dt_struct(dt, struct_sz - FDT_TAGSIZE);
            CHECK(dt_iommu_in_use(shared));
            CHECK(!dt_ave_disable_darts(&shared, 1));
            fdt_set_size_dt_struct(dt, struct_sz);
            CHECK(!strcmp(dart_status(0, M1_ENC1, 0), "okay"));
        }
    }
    puts("PASS: early root closure without FDT_END keeps AVE DART enabled");

    /*
     * Unreadable `iommus` property-name offset on an enabled consumer must fail
     * closed instead of returning -FDT_ERR_NOTFOUND and disabling the DART.
     */
    m1max();
    encoder_darts(0, M1_ENC0);
    shared = encoder_darts(0, M1_ENC1);
    CHECK(!fdt_setprop_string(dt, enc(0, M1_ENC1), "status", "disabled"));
    int corrupt_consumer = fdt_add_subnode(dt, bus(0), "dma-corrupt-name");
    fdt32_t ref[2] = {cpu_to_fdt32(shared), 0};
    CHECK(corrupt_consumer >= 0 && !fdt_setprop(dt, corrupt_consumer, "iommus", ref, sizeof(ref)));
    CHECK(dt_iommu_in_use(shared));
    int iommus_prop = -1;
    for (int p = fdt_first_property_offset(dt, corrupt_consumer); p >= 0;
         p = fdt_next_property_offset(dt, p)) {
        const char *pname = NULL;
        CHECK(fdt_getprop_by_offset(dt, p, &pname, NULL) != NULL);
        if (!strcmp(pname, "iommus")) {
            iommus_prop = p;
            break;
        }
    }
    CHECK(iommus_prop >= 0);
    struct fdt_property *prop_hdr =
        (struct fdt_property *)(blob + fdt_off_dt_struct(dt) + iommus_prop);
    prop_hdr->nameoff = cpu_to_fdt32(fdt_size_dt_strings(dt) + 16U);
    CHECK(dt_iommu_in_use(shared));
    CHECK(!dt_ave_disable_darts(&shared, 1));
    CHECK(!strcmp(dart_status(0, M1_ENC1, 0), "okay"));
    puts("PASS: unreadable consumer iommus property name keeps AVE DART enabled");

    /* Encoder 0 absent: encoder 1 is handed over alone. */
    m1max();
    b = add_encoder("ave1", M1_ENC1);
    CHECK(!dt_set_ave());
    CHECK(!strcmp(status(0, M1_ENC0), "disabled") && firmware(0, M1_ENC1, 0) == b->seg[0].phys);
    puts("PASS: encoder 0 absent: disabled, encoder 1 handed over");

    /* 4: encoder 1's copy differs: both are handed over with per-node CRCs, /chosen stays enc 0. */
    m1max();
    a = add_encoder("ave0", M1_ENC0);
    b = add_encoder("ave1", M1_ENC1);
    b->crc[0] = 0xcafebabe;
    b->crc[1] = 0xdeadbeef;
    CHECK(!dt_set_ave());
    CHECK(!strcmp(status(0, M1_ENC0), "okay") && !strcmp(status(0, M1_ENC1), "okay"));
    CHECK(firmware(0, M1_ENC0, 0) == a->seg[0].phys && firmware(0, M1_ENC1, 0) == b->seg[0].phys);
    CHECK(firmware(0, M1_ENC0, 1) == a->seg[1].phys && firmware(0, M1_ENC1, 1) == b->seg[1].phys);
    CHECK(!strcmp(node_prop(0, M1_ENC0, "aurora,ave-text-crc32"), "460c7a7c"));
    CHECK(!strcmp(node_prop(0, M1_ENC0, "aurora,ave-data-crc32"), "12345678"));
    CHECK(!strcmp(node_prop(0, M1_ENC1, "aurora,ave-text-crc32"), "cafebabe"));
    CHECK(!strcmp(node_prop(0, M1_ENC1, "aurora,ave-data-crc32"), "deadbeef"));
    CHECK(!strcmp(chosen("aurora,ave-text-crc32"), "460c7a7c"));
    CHECK(!strcmp(chosen("aurora,ave-data-crc32"), "12345678"));
    puts("PASS: differing encoder 1 copy gets per-node CRCs while /chosen keeps encoder 0");

    /* 5: the M1 Ultra: die 1 repeats die 0's die-local addresses. */
    tree(2);
    encoder(1, "apple,t6000-ave", M1_ENC1, "disabled");
    encoder(1, "apple,t6000-ave", M1_ENC0, "okay");
    encoder(0, "apple,t6000-ave", M1_ENC1, "okay");
    encoder(0, "apple,t6000-ave", M1_ENC0, "okay");
    struct anode *u[4] = {
        add_encoder("ave0", M1_ENC0), add_encoder("ave1", M1_ENC1),
        add_encoder("ave2", M1_ENC0 + 0x2000000000ULL), add_encoder("ave3", M1_ENC1 + 0x2000000000ULL),
    };
    CHECK(!dt_set_ave());
    CHECK(firmware(0, M1_ENC0, 0) == u[0]->seg[0].phys && firmware(0, M1_ENC1, 0) == u[1]->seg[0].phys);
    CHECK(firmware(1, M1_ENC0, 0) == u[2]->seg[0].phys && firmware(1, M1_ENC1, 0) == u[3]->seg[0].phys);
    CHECK(!strcmp(status(1, M1_ENC0), "okay") && !strcmp(status(1, M1_ENC1), "disabled"));
    puts("PASS: M1 Ultra: four encoders, each from the ADT node at its translated address");

    /* Die 1's ADT encoders missing: only die 1's nodes are disabled. */
    tree(2);
    encoder(1, "apple,t6000-ave", M1_ENC0, "okay");
    encoder(0, "apple,t6000-ave", M1_ENC0, "okay");
    add_encoder("ave0", M1_ENC0);
    CHECK(!dt_set_ave());
    CHECK(!strcmp(status(0, M1_ENC0), "okay") && !strcmp(status(1, M1_ENC0), "disabled"));
    puts("PASS: M1 Ultra die 1 without ADT encoders: die 1 disabled, die 0 kept");

    /* 6: the M2: ADT ave, its DART window at dart-ave's vm-base. */
    tree(1);
    encoder(0, "apple,t8112-ave", 0x267100000ULL, "okay");
    a = add_encoder("ave", 0x267100000ULL);
    add_dart("dart-ave", 0x800000000ULL);
    add_dart("dart-ave0", 0x1230000000ULL); /* not the encoder's */
    CHECK(!dt_set_ave());
    CHECK(!strcmp(status(0, 0x267100000ULL), "okay") && firmware(0, 0x267100000ULL, 0) == a->seg[0].phys);
    CHECK(iova(0, 0x267100000ULL) == 0x800000000ULL);
    puts("PASS: M2 encoder at its DART's vm-base");

    tree(1);
    encoder(0, "apple,t8112-ave", 0x267100000ULL, "okay");
    add_encoder("ave", 0x267100000ULL);
    no_vm_base("dart-ave");
    CHECK(!dt_set_ave());
    CHECK(!strcmp(status(0, 0x267100000ULL), "disabled") && strstr(logbuf, "vm-base missing"));
    puts("PASS: M2 encoder without its DART's vm-base: disabled");

    /* The M1 Pro's window base is read the same way: vm-base 0 is a base, no vm-base is not. */
    tree(1);
    encoder(0, "apple,t6000-ave", M1_ENC0, "okay");
    add_encoder("ave0", M1_ENC0);
    no_vm_base("dart-ave0");
    CHECK(!dt_set_ave());
    CHECK(!strcmp(status(0, M1_ENC0), "disabled") && strstr(logbuf, "vm-base missing"));
    CHECK(!firmware(0, M1_ENC0, 0) && !chosen("aurora,ave-text-crc32")[0]);
    puts("PASS: M1 Pro encoder without its DART's vm-base: disabled");

    /*
     * 9: the M3 (T8122) of a J615 under macOS 27.2, from its live ADT: a lone encoder named ave at
     * 0x315100000, compatible "apple,t8122-ave", "apple,ave", left disabled by the DT. iBoot's
     * segment list: TEXT 0x134000 bytes at DART offset 0, DATA 0x128000 bytes after it, both
     * remapped to dart-ave's vm-base (0x10000000000) plus their offset.
     */
#define J615_AVE 0x315100000ULL
#define M3_VM_BASE 0x10000000000ULL
    for (int on = 0; on < 2; on++) {
        tree(1);
        encoder2(0, "apple,t8122-ave", "apple,ave", J615_AVE, on ? "okay" : "disabled");
        a = add_encoder("ave", J615_AVE);
        a->seg[0] = (struct adt_segment_ranges){0x10000a8c000ULL, 0, 0x10000000000ULL, 0x134000, 1};
        a->seg[1] = (struct adt_segment_ranges){0x10001a2c000ULL, 0x134000, 0x10000134000ULL,
                                                0x128000, 0};
        add_dart("dart-ave", M3_VM_BASE);
        CHECK(!dt_set_ave());
        CHECK(!strcmp(status(0, J615_AVE), on ? "okay" : "disabled"));
        CHECK(firmware(0, J615_AVE, 0) == 0x10000a8c000ULL);
        CHECK(firmware(0, J615_AVE, 1) == 0x10001a2c000ULL);
        /* Where iBoot left the coprocessor: the remap addresses, the window base plus offset. */
        CHECK(iova_at(0, J615_AVE, 0) == a->seg[0].remap);
        CHECK(iova_at(0, J615_AVE, 1) == a->seg[1].remap);
        CHECK(!strcmp(chosen("aurora,ave-text-crc32"), "460c7a7c"));
        CHECK(!strcmp(chosen("aurora,ave-data-crc32"), "12345678"));
        CHECK(!strstr(logbuf, "AVE"));
    }
    puts("PASS: J615 (T8122) encoder handed over at dart-ave's window, status kept");

    /* The same J615 with an IPSW ADT: no iBoot preload, no segment list. Disabled, no CRCs. */
    tree(1);
    encoder2(0, "apple,t8122-ave", "apple,ave", J615_AVE, "okay");
    a = add_encoder("ave", J615_AVE);
    a->preloaded = 0;
    a->nseg = 0;
    add_dart("dart-ave", M3_VM_BASE);
    CHECK(!dt_set_ave());
    CHECK(!strcmp(status(0, J615_AVE), "disabled") && strstr(logbuf, "firmware not preloaded"));
    CHECK(!firmware(0, J615_AVE, 0) && !chosen("aurora,ave-text-crc32")[0]);
    puts("PASS: J615 encoder without an iBoot preload: disabled");

    /* iBoot's DATA remap address is not dart-ave's vm-base plus its offset: fail closed. */
    tree(1);
    encoder2(0, "apple,t8122-ave", "apple,ave", J615_AVE, "okay");
    a = add_encoder("ave", J615_AVE);
    add_dart("dart-ave", M3_VM_BASE);
    a->seg[0] = (struct adt_segment_ranges){0x10000a8c000ULL, 0, 0x10000000000ULL, 0x134000, 1};
    a->seg[1] = (struct adt_segment_ranges){0x10001a2c000ULL, 0x134000, 0x10000138000ULL,
                                            0x128000, 0};
    CHECK(!dt_set_ave());
    CHECK(!strcmp(status(0, J615_AVE), "disabled") &&
          strstr(logbuf, "ADT remap disagrees with the DART window"));
    CHECK(!firmware(0, J615_AVE, 0) && !chosen("aurora,ave-text-crc32")[0]);
    puts("PASS: J615 encoder whose ADT remap disagrees with its DART window: disabled");

    /* An offset that already carries the window base is not the layout this handoff knows. */
    tree(1);
    encoder2(0, "apple,t8122-ave", "apple,ave", J615_AVE, "okay");
    a = add_encoder("ave", J615_AVE);
    a->seg[1].iova = M3_VM_BASE + 0xd0000;
    add_dart("dart-ave", M3_VM_BASE);
    CHECK(!dt_set_ave());
    CHECK(!strcmp(status(0, J615_AVE), "disabled") && strstr(logbuf, "outside its DART window"));
    CHECK(!firmware(0, J615_AVE, 0));
    puts("PASS: segment offset beyond the DART window: disabled");

    /*
     * 10: the M3 Max (T6031) of a J514c, from the IPSW ADT: ave0 at 0x285100000 and ave1 at
     * 0x3c5100000, each with its own DART at vm-base 0x10000000000. IPSW ADTs carry no segment
     * lists, so each encoder gets the model's, remapped at its window as on the J615.
     */
#define T6031_AVE0 0x285100000ULL
#define T6031_AVE1 0x3c5100000ULL
    tree(1);
    encoder2(0, "apple,t6031-ave", "apple,ave", T6031_AVE1, "okay");
    encoder2(0, "apple,t6031-ave", "apple,ave", T6031_AVE0, "okay");
    a = add_encoder("ave0", T6031_AVE0);
    b = add_encoder("ave1", T6031_AVE1);
    for (int i = 0; i < 2; i++) {
        a->seg[i].remap = M3_VM_BASE + a->seg[i].iova;
        b->seg[i].remap = M3_VM_BASE + b->seg[i].iova;
    }
    add_dart("dart-ave0", M3_VM_BASE);
    add_dart("dart-ave1", M3_VM_BASE);
    CHECK(!dt_set_ave());
    CHECK(!strcmp(status(0, T6031_AVE0), "okay") && !strcmp(status(0, T6031_AVE1), "okay"));
    CHECK(firmware(0, T6031_AVE0, 0) == a->seg[0].phys && firmware(0, T6031_AVE1, 0) == b->seg[0].phys);
    CHECK(firmware(0, T6031_AVE1, 1) == b->seg[1].phys);
    CHECK(iova_at(0, T6031_AVE0, 0) == M3_VM_BASE && iova_at(0, T6031_AVE1, 0) == M3_VM_BASE);
    CHECK(iova_at(0, T6031_AVE1, 1) == b->seg[1].remap);
    CHECK(strstr(logbuf, "video-codec@285100000 handed over from ADT /arm-io/ave0"));
    CHECK(strstr(logbuf, "video-codec@3c5100000 handed over from ADT /arm-io/ave1"));
#ifndef NO_AVE_DAPF
    CHECK(!fdt_pack(dt) && !dt_set_ave_dapf() && !strcmp(programmed, "/arm-io/dart-ave1 "));
#endif
    puts("PASS: J514c (T6031) encoders 0 and 1 handed over, each at its own DART's window");

    /* As the kernel DT ships them, both off: handed over, left off, dart-ave1 left alone. */
    tree(1);
    encoder2(0, "apple,t6031-ave", "apple,ave", T6031_AVE1, "disabled");
    encoder2(0, "apple,t6031-ave", "apple,ave", T6031_AVE0, "disabled");
    add_encoder("ave0", T6031_AVE0);
    add_encoder("ave1", T6031_AVE1);
    add_dart("dart-ave0", M3_VM_BASE);
    add_dart("dart-ave1", M3_VM_BASE);
    CHECK(!dt_set_ave());
    CHECK(!strcmp(status(0, T6031_AVE0), "disabled") && !strcmp(status(0, T6031_AVE1), "disabled"));
    CHECK(firmware(0, T6031_AVE0, 0) && firmware(0, T6031_AVE1, 0));
#ifndef NO_AVE_DAPF
    CHECK(!fdt_pack(dt) && !dt_set_ave_dapf() && !programmed[0]);
#endif
    puts("PASS: J514c encoders the DT leaves off: handed over, left off");

    /* 11: only the encoder block is an encoder: not the decoder, nor a name that ends otherwise. */
    tree(1);
    encoder2(0, "apple,t8122-avd", "apple,avd", J615_AVE, "okay");
    encoder(0, "apple,t8122-ave-dart", J615_AVE + 0x100000, "okay");
    encoder(0, "apple,ave2", J615_AVE + 0x200000, "okay");
    add_encoder("ave", J615_AVE);
    add_dart("dart-ave", M3_VM_BASE);
    CHECK(!dt_set_ave());
    CHECK(!strcmp(status(0, J615_AVE), "okay") && !firmware(0, J615_AVE, 0));
    CHECK(!strcmp(status(0, J615_AVE + 0x100000), "okay") && !strcmp(status(0, J615_AVE + 0x200000), "okay"));
    CHECK(!chosen("aurora,ave-text-crc32")[0] && !strstr(logbuf, "AVE"));
    puts("PASS: nodes that are not the encoder block are left alone");

    /* A node with only the block's compatible is an encoder. */
    tree(1);
    encoder(0, "apple,ave", J615_AVE, "okay");
    a = add_encoder("ave", J615_AVE);
    add_dart("dart-ave", M3_VM_BASE);
    CHECK(!dt_set_ave());
    CHECK(firmware(0, J615_AVE, 0) == a->seg[0].phys && iova(0, J615_AVE) == M3_VM_BASE);
    puts("PASS: \"apple,ave\" alone is an encoder");

    /* 7: names that are not an encoder's */
    tree(1);
    encoder(0, "apple,t6000-ave", M1_ENC0, "okay");
    add_dart("dart-ave0", 0)->addr = M1_ENC0;
    add_encoder("avef", M1_ENC0);
    add_encoder("ave0x", M1_ENC0);
    add_encoder("ave-0", M1_ENC0);
    CHECK(!dt_set_ave());
    CHECK(!strcmp(status(0, M1_ENC0), "disabled") && strstr(logbuf, "ADT node absent"));
    puts("PASS: only ave and ave<N> are encoders");

    /* 12: vm-base 0 (M1 family) is checked against the shape of every live M1 ADT. */
    tree(1);
    encoder(0, "apple,t6000-ave", M1_ENC0, "okay");
    a = add_encoder("ave0", M1_ENC0);
    add_dart("dart-ave0", 0);
    a->seg[0].remap = 0x10000000ULL;
    CHECK(!dt_set_ave());
    CHECK(!strcmp(status(0, M1_ENC0), "disabled") &&
          strstr(logbuf, "ADT remap disagrees with the DART window"));
    puts("PASS: vm-base 0: TEXT remap other than its physical address: disabled");

    tree(1);
    encoder(0, "apple,t6000-ave", M1_ENC0, "okay");
    a = add_encoder("ave0", M1_ENC0);
    add_dart("dart-ave0", 0);
    a->seg[1].iova = 0xd2000;
    CHECK(!dt_set_ave() && !strcmp(status(0, M1_ENC0), "disabled"));
    puts("PASS: vm-base 0: offset not 16K aligned: disabled");

    tree(1);
    encoder(0, "apple,t6000-ave", M1_ENC0, "okay");
    a = add_encoder("ave0", M1_ENC0);
    add_dart("dart-ave0", 0);
    a->seg[1].iova = 0xfff00000ULL;
    CHECK(!dt_set_ave() && !strcmp(status(0, M1_ENC0), "disabled"));
    puts("PASS: vm-base 0: segment past the 32-bit DART: disabled");

    /* A node whose fallback is another encoder's first compatible is handed over once. */
    tree(1);
    encoder(0, "apple,t6000-ave", M1_ENC1, "okay");
    encoder2(0, "apple,t6001-ave", "apple,t6000-ave", M1_ENC0, "okay");
    add_encoder("ave0", M1_ENC0); add_dart("dart-ave0", 0);
    add_encoder("ave1", M1_ENC1); add_dart("dart-ave1", 0);
    CHECK(!dt_set_ave());
    {
        int len0 = 0;
        CHECK(fdt_getprop(dt, enc(0, M1_ENC0), "memory-region", &len0) && len0 == 8);
    }
    puts("PASS: a fallback compatible does not hand an encoder over twice");

#ifndef NO_AVE_DAPF
    /* 8: the CPU DART filters of the encoders after the first */
    tree(1);
    encoder(0, "apple,t6000-ave", M1_ENC0, "okay");
    add_encoder("ave0", M1_ENC0);
    add_dart("dart-ave0", 0);
    CHECK(!dt_set_ave() && !fdt_pack(dt));
    u32 size = fdt_totalsize(dt);
    CHECK(!dt_set_ave_dapf() && !programmed[0] && fdt_totalsize(dt) == size);
    puts("PASS: one encoder: no filter beyond dapf.c's dart-ave0");

    m1max();
    add_encoder("ave0", M1_ENC0); add_dart("dart-ave0", 0);
    add_encoder("ave1", M1_ENC1); add_dart("dart-ave1", 0);
    CHECK(!dt_set_ave() && !fdt_pack(dt));
    CHECK(!dt_set_ave_dapf() && !strcmp(programmed, "/arm-io/dart-ave1 "));
    CHECK(!strcmp(status(0, M1_ENC1), "okay"));
    puts("PASS: M1 Max: dart-ave1 programmed for encoder 1");

    m1max();
    add_encoder("ave0", M1_ENC0); add_dart("dart-ave0", 0);
    add_encoder("ave1", M1_ENC1)->preloaded = 0; add_dart("dart-ave1", 0);
    CHECK(!dt_set_ave() && !fdt_pack(dt));
    CHECK(!dt_set_ave_dapf() && !programmed[0]);
    puts("PASS: encoder 1 not handed over: dart-ave1 left alone");

    m1max();
    add_encoder("ave0", M1_ENC0); add_dart("dart-ave0", 0);
    add_encoder("ave1", M1_ENC1); add_dart("dart-ave1", 0);
    CHECK(!dt_set_ave() && !fdt_pack(dt));
    failing_dart = "/arm-io/dart-ave1";
    CHECK(dt_set_ave_dapf() == 1);
    CHECK(!strcmp(status(0, M1_ENC1), "disabled") && !strcmp(status(0, M1_ENC0), "okay"));
    CHECK(fdt_totalsize(dt) < (u32)dt_bufsize); /* packed again */
    puts("PASS: dart-ave1 failure leaves encoder 1 off");

    /* The filter failure also turns off encoder 1's DARTs, and only those. */
    m1max();
    encoder_darts(0, M1_ENC0);
    encoder_darts(0, M1_ENC1);
    add_encoder("ave0", M1_ENC0); add_dart("dart-ave0", 0);
    add_encoder("ave1", M1_ENC1); add_dart("dart-ave1", 0);
    CHECK(!dt_set_ave() && !fdt_pack(dt));
    failing_dart = "/arm-io/dart-ave1";
    CHECK(dt_set_ave_dapf() == 1);
    CHECK(!strcmp(status(0, M1_ENC1), "disabled"));
    CHECK(!strcmp(dart_status(0, M1_ENC1, 0), "disabled") &&
          !strcmp(dart_status(0, M1_ENC1, 1), "disabled"));
    CHECK(!strcmp(dart_status(0, M1_ENC0, 0), "okay") && !strcmp(dart_status(0, M1_ENC0, 1), "okay"));
    CHECK(fdt_totalsize(dt) < (u32)dt_bufsize);
    puts("PASS: dart-ave1 failure disables encoder 1's DARTs with it");

    /* The filter fails and there is no room to disable the encoder: the handoff must stop. */
    m1max();
    add_encoder("ave0", M1_ENC0); add_dart("dart-ave0", 0);
    add_encoder("ave1", M1_ENC1); add_dart("dart-ave1", 0);
    CHECK(!dt_set_ave() && !fdt_pack(dt));
    failing_dart = "/arm-io/dart-ave1";
    int saved_bufsize = dt_bufsize;
    dt_bufsize = fdt_totalsize(dt); /* "okay" cannot grow to "disabled" */
    CHECK(dt_set_ave_dapf() < 0);
    dt_bufsize = saved_bufsize;
    CHECK(!strcmp(status(0, M1_ENC1), "okay"));
    puts("PASS: dart-ave1 failure that cannot disable encoder 1 refuses the handoff");

    tree(2);
    encoder(1, "apple,t6000-ave", M1_ENC1, "okay");
    encoder(1, "apple,t6000-ave", M1_ENC0, "okay");
    encoder(0, "apple,t6000-ave", M1_ENC1, "okay");
    encoder(0, "apple,t6000-ave", M1_ENC0, "okay");
    add_encoder("ave0", M1_ENC0); add_encoder("ave1", M1_ENC1);
    add_encoder("ave2", M1_ENC0 + 0x2000000000ULL); add_encoder("ave3", M1_ENC1 + 0x2000000000ULL);
    add_dart("dart-ave0", 0); add_dart("dart-ave1", 0); add_dart("dart-ave2", 0);
    add_dart("dart-ave3", 0);
    CHECK(!dt_set_ave() && !fdt_pack(dt));
    CHECK(!dt_set_ave_dapf());
    CHECK(!strcmp(programmed, "/arm-io/dart-ave1 /arm-io/dart-ave2 /arm-io/dart-ave3 "));
    puts("PASS: M1 Ultra: dart-ave1, dart-ave2 and dart-ave3 programmed");

    /* dapf.c failed to program encoder 0's filter (dart-ave0): encoder 0 is left off. */
    tree(1);
    encoder(0, "apple,t6000-ave", M1_ENC0, "okay");
    add_encoder("ave0", M1_ENC0); add_dart("dart-ave0", 0);
    CHECK(!dt_set_ave() && !fdt_pack(dt));
    failing_entry = "/arm-io/dart-ave0";
    CHECK(dt_set_ave_dapf() == 1 && !programmed[0]);
    CHECK(!strcmp(status(0, M1_ENC0), "disabled"));
    puts("PASS: dart-ave0 failure in dapf.c leaves encoder 0 off");

    /* dapf.c skipped dart-ave0 (no "ave" alias, as on T6041): it is programmed here instead. */
    tree(1);
    encoder(0, "apple,t6000-ave", M1_ENC0, "okay");
    add_encoder("ave0", M1_ENC0); add_dart("dart-ave0", 0);
    CHECK(!dt_set_ave() && !fdt_pack(dt));
    skipped_entry = "/arm-io/dart-ave0";
    CHECK(!dt_set_ave_dapf() && !strcmp(programmed, "/arm-io/dart-ave0 "));
    CHECK(!strcmp(status(0, M1_ENC0), "okay"));
    puts("PASS: dart-ave0 that dapf.c skipped is programmed for encoder 0");

    tree(1);
    encoder(0, "apple,t6000-ave", M1_ENC0, "okay");
    add_encoder("ave0", M1_ENC0); add_dart("dart-ave0", 0);
    CHECK(!dt_set_ave() && !fdt_pack(dt));
    skipped_entry = failing_dart = "/arm-io/dart-ave0";
    CHECK(dt_set_ave_dapf() == 1 && !strcmp(status(0, M1_ENC0), "disabled"));
    puts("PASS: dart-ave0 that dapf.c skipped and that fails here leaves encoder 0 off");

    /* The M2 and later single encoder (dart-ave) keeps iBoot's filter: nothing programmed. */
    tree(1);
    encoder(0, "apple,t8112-ave", 0x267100000ULL, "okay");
    add_encoder("ave", 0x267100000ULL); add_dart("dart-ave", 0x800000000ULL);
    CHECK(!dt_set_ave() && !fdt_pack(dt));
    CHECK(!dt_set_ave_dapf() && !programmed[0] && !strcmp(status(0, 0x267100000ULL), "okay"));
    puts("PASS: dart-ave keeps its inherited filter");

    tree(1);
    encoder(0, "apple,t8140-ave", 0x289100000ULL, "okay");
    add_encoder("ave1", 0x289100000ULL); add_dart("dart-ave1", 0);
    chip_id = T8140;
    CHECK(!dt_set_ave_dapf() && !programmed[0]);
    puts("PASS: T8140 inherited filters preserved");
#endif

    /*
     * 13: M4 Max (T6041, J616c) live ADT layout: ave0 at 0x283100000 and ave1 at 0x285100000,
     * each preloaded with TEXT 0x14c000 and DATA 0x130000 at dart-ave{0,1} vm-base 0x10000000000,
     * with differing per-instance DATA CRCs (observed across boots on J616c).
     */
#define T6041_AVE0 0x283100000ULL
#define T6041_AVE1 0x285100000ULL
#define M4_VM_BASE 0x10000000000ULL
    tree(1);
    encoder2(0, "apple,t6041-ave", "apple,ave", T6041_AVE1, "okay");
    encoder2(0, "apple,t6041-ave", "apple,ave", T6041_AVE0, "okay");
    a = add_encoder("ave0", T6041_AVE0);
    a->seg[0] = (struct adt_segment_ranges){0x10000a98000ULL, 0, M4_VM_BASE, 0x14c000, 1};
    a->seg[1] = (struct adt_segment_ranges){0x10001d64000ULL, 0x14c000, M4_VM_BASE + 0x14c000,
                                            0x130000, 0};
    a->crc[0] = 0x9a080cad;
    a->crc[1] = 0x7db0b5d4;
    b = add_encoder("ave1", T6041_AVE1);
    b->seg[0] = (struct adt_segment_ranges){0x10000be4000ULL, 0, M4_VM_BASE, 0x14c000, 1};
    b->seg[1] = (struct adt_segment_ranges){0x10001e94000ULL, 0x14c000, M4_VM_BASE + 0x14c000,
                                            0x130000, 0};
    b->crc[0] = 0x9a080cad;
    b->crc[1] = 0x75616d2c;
    add_dart("dart-ave0", M4_VM_BASE);
    add_dart("dart-ave1", M4_VM_BASE);
    CHECK(!dt_set_ave());
    CHECK(!strcmp(status(0, T6041_AVE0), "okay") && !strcmp(status(0, T6041_AVE1), "okay"));
    CHECK(firmware(0, T6041_AVE0, 0) == 0x10000a98000ULL);
    CHECK(firmware(0, T6041_AVE0, 1) == 0x10001d64000ULL);
    CHECK(firmware(0, T6041_AVE1, 0) == 0x10000be4000ULL);
    CHECK(firmware(0, T6041_AVE1, 1) == 0x10001e94000ULL);
    CHECK(iova_at(0, T6041_AVE0, 0) == M4_VM_BASE &&
          iova_at(0, T6041_AVE0, 1) == M4_VM_BASE + 0x14c000);
    CHECK(iova_at(0, T6041_AVE1, 0) == M4_VM_BASE &&
          iova_at(0, T6041_AVE1, 1) == M4_VM_BASE + 0x14c000);
    CHECK(!strcmp(node_prop(0, T6041_AVE0, "aurora,ave-text-crc32"), "9a080cad"));
    CHECK(!strcmp(node_prop(0, T6041_AVE0, "aurora,ave-data-crc32"), "7db0b5d4"));
    CHECK(!strcmp(node_prop(0, T6041_AVE1, "aurora,ave-text-crc32"), "9a080cad"));
    CHECK(!strcmp(node_prop(0, T6041_AVE1, "aurora,ave-data-crc32"), "75616d2c"));
    CHECK(!strcmp(chosen("aurora,ave-text-crc32"), "9a080cad"));
    CHECK(!strcmp(chosen("aurora,ave-data-crc32"), "7db0b5d4"));
    CHECK(strstr(logbuf, "video-codec@283100000 handed over from ADT /arm-io/ave0"));
    CHECK(strstr(logbuf, "video-codec@285100000 handed over from ADT /arm-io/ave1"));
    puts("PASS: J616c (T6041) ave0 and ave1 handed over with per-node CRCs");

#ifndef NO_AVE_DAPF
    /* Both dart-ave0 and dart-ave1 already programmed by dapf.c (ave + ave1 aliases present). */
    CHECK(!fdt_pack(dt));
    programmed_entry = "/arm-io/dart-ave1";
    CHECK(!dt_set_ave_dapf() && !programmed[0]);
    CHECK(!strcmp(status(0, T6041_AVE0), "okay") && !strcmp(status(0, T6041_AVE1), "okay"));
    /* dart-ave1 skipped by dapf.c (no ave1 alias): programmed here instead. */
    programmed_entry = NULL;
    CHECK(!dt_set_ave_dapf() && !strcmp(programmed, "/arm-io/dart-ave1 "));
    CHECK(!strcmp(status(0, T6041_AVE1), "okay"));
    /* dart-ave1 failed in dapf.c: ave1 is left off without retrying, ave0 stays on. */
    programmed[0] = 0;
    failing_entry = "/arm-io/dart-ave1";
    CHECK(dt_set_ave_dapf() == 1 && !programmed[0]);
    CHECK(!strcmp(status(0, T6041_AVE0), "okay") && !strcmp(status(0, T6041_AVE1), "disabled"));
    puts("PASS: J616c (T6041) dart-ave1 DAPF handles programmed, skipped and failed dapf.c states");
#endif

    /* 14: J700 (T8140) ADT fixtures: encoder 1 (ave1) held off, encoder 0 (ave) enabled. */
#define T8140_AVE0 0x285100000ULL
#define T8140_AVE1 0x289100000ULL
    {
        static const char *const v0_pds[] = {"venc0_sys", "venc0_dma", "venc0_pipe4",
                                             "venc0_pipe5", "venc0_me0", "venc0_me1"};
        static const char *const v1_pds[] = {"venc1_sys", "venc1_dma", "venc1_pipe4",
                                             "venc1_pipe5", "venc1_me0", "venc1_me1"};
        /* Old DT, other half, complete handoff, bad controller, missing DART, no preload. */
        for (int unit = 0; unit < 6; unit++) {
            tree(1);
            chip_id = T8140;
            u32 ph_v0[6], ph_v1[6];
            for (int i = 5; i >= 0; i--) {
                int n = fdt_add_subnode(dt, bus(0), v0_pds[i]);
                assert(n >= 0);
                assert(!fdt_setprop_u32(dt, n, "#power-domain-cells", 0));
                assert(!fdt_setprop_string(dt, n, "status", "disabled"));
                assert(!fdt_generate_phandle(dt, &ph_v0[i]) &&
                       !fdt_setprop_u32(dt, n, "phandle", ph_v0[i]));
                if (i == 1)
                    assert(!fdt_setprop_u32(dt, n, "power-domains", ph_v0[0]));
                else if (i >= 2 && i <= 4)
                    assert(!fdt_setprop_u32(dt, n, "power-domains", ph_v0[1]));
                else if (i == 5)
                    assert(!fdt_setprop_u32(dt, n, "power-domains", ph_v0[4]));
            }
            for (int i = 5; i >= 0; i--) {
                int n = fdt_add_subnode(dt, bus(0), v1_pds[i]);
                assert(n >= 0);
                assert(!fdt_setprop_u32(dt, n, "#power-domain-cells", 0));
                assert(!fdt_setprop_string(dt, n, "status", "disabled"));
                assert(!fdt_generate_phandle(dt, &ph_v1[i]) &&
                       !fdt_setprop_u32(dt, n, "phandle", ph_v1[i]));
                if (i == 1)
                    assert(!fdt_setprop_u32(dt, n, "power-domains", ph_v1[0]));
                else if (i >= 2 && i <= 4)
                    assert(!fdt_setprop_u32(dt, n, "power-domains", ph_v1[1]));
                else if (i == 5)
                    assert(!fdt_setprop_u32(dt, n, "power-domains", ph_v1[4]));
            }
            encoder(0, "apple,t8140-ave", T8140_AVE1, "disabled");
            encoder(0, "apple,t8140-ave", T8140_AVE0, "disabled");
            fdt32_t v0_list[5] = {cpu_to_fdt32(ph_v0[1]), cpu_to_fdt32(ph_v0[2]),
                                  cpu_to_fdt32(ph_v0[3]), cpu_to_fdt32(ph_v0[4]),
                                  cpu_to_fdt32(ph_v0[5])};
            fdt32_t v1_list[5] = {cpu_to_fdt32(ph_v1[1]), cpu_to_fdt32(ph_v1[2]),
                                  cpu_to_fdt32(ph_v1[3]), cpu_to_fdt32(ph_v1[4]),
                                  cpu_to_fdt32(ph_v1[5])};
            assert(!fdt_setprop(dt, enc(0, T8140_AVE0), "power-domains", v0_list, sizeof(v0_list)));
            assert(!fdt_setprop(dt, enc(0, T8140_AVE1), "power-domains", v1_list, sizeof(v1_list)));
            u32 d0_ph[2], d1_ph[2];
            for (int i = 1; i >= 0; i--) {
                char name[48];
                snprintf(name, sizeof(name), "iommu@%llx",
                         (unsigned long long)(T8140_AVE0 - 0x80000 + i * 0x20000));
                int n = fdt_add_subnode(dt, bus(0), name);
                assert(n >= 0);
                assert(!fdt_setprop_string(dt, n, "compatible", "apple,t8140-dart"));
                assert(!fdt_setprop_u32(dt, n, "#iommu-cells", 1));
                assert(!fdt_setprop_u32(dt, n, "power-domains", ph_v0[0]));
                assert(!fdt_setprop_string(dt, n, "status", "disabled"));
                assert(!fdt_generate_phandle(dt, &d0_ph[i]) &&
                       !fdt_setprop_u32(dt, n, "phandle", d0_ph[i]));
            }
            for (int i = 1; i >= 0; i--) {
                char name[48];
                snprintf(name, sizeof(name), "iommu@%llx",
                         (unsigned long long)(T8140_AVE1 - 0x80000 + i * 0x20000));
                int n = fdt_add_subnode(dt, bus(0), name);
                assert(n >= 0);
                assert(!fdt_setprop_string(dt, n, "compatible", "apple,t8140-dart"));
                assert(!fdt_setprop_u32(dt, n, "#iommu-cells", 1));
                assert(!fdt_setprop_u32(dt, n, "power-domains", ph_v1[0]));
                assert(!fdt_setprop_string(dt, n, "status", "disabled"));
                assert(!fdt_generate_phandle(dt, &d1_ph[i]) &&
                       !fdt_setprop_u32(dt, n, "phandle", d1_ph[i]));
            }
            fdt32_t iom0[4] = {cpu_to_fdt32(d0_ph[0]), 0, cpu_to_fdt32(d0_ph[1]), 0};
            fdt32_t iom1[4] = {cpu_to_fdt32(d1_ph[0]), 0, cpu_to_fdt32(d1_ph[1]), 0};
            assert(!fdt_setprop(dt, enc(0, T8140_AVE0), "iommus", iom0, sizeof(iom0)));
            assert(!fdt_setprop(dt, enc(0, T8140_AVE1), "iommus", iom1, sizeof(iom1)));

            if (unit >= 2) {
                int ctrl = fdt_add_subnode(dt, bus(0), "sleep-controller");
                u32 ph;

                assert(ctrl >= 0 && !fdt_generate_phandle(dt, &ph));
                assert(!fdt_setprop_u32(dt, ctrl, "phandle", ph));
                assert(!fdt_setprop_string(dt, ctrl, "compatible", "apple,t8140-sleep"));
                assert(!fdt_setprop_u32(dt, enc(0, T8140_AVE1), "apple,ave-boot-controller",
                                        unit == 3 ? ph_v0[0] : ph));
                if (unit == 4)
                    assert(!fdt_setprop(dt, enc(0, T8140_AVE1), "iommus", iom1, 8));
            }
            if (unit != 1) {
                add_encoder("ave1", T8140_AVE1)->preloaded = unit != 5;
                add_dart("dart-ave1", 0x10000000000ULL);
            } else {
                add_encoder("ave", T8140_AVE0);
                add_dart("dart-ave", 0x10000000000ULL);
            }
            CHECK(!dt_set_ave());
            const char *d0_0 = fdt_getprop(dt, fdt_path_offset(dt, "/soc@200000000/iommu@285080000"),
                                           "status", NULL);
            const char *d0_1 = fdt_getprop(dt, fdt_path_offset(dt, "/soc@200000000/iommu@2850a0000"),
                                           "status", NULL);
            const char *d1_0 = fdt_getprop(dt, fdt_path_offset(dt, "/soc@200000000/iommu@289080000"),
                                           "status", NULL);
            const char *d1_1 = fdt_getprop(dt, fdt_path_offset(dt, "/soc@200000000/iommu@2890a0000"),
                                           "status", NULL);
            if (unit != 1) {
                const char *expected = unit == 2 ? "reserved" : "disabled";
                CHECK(!strcmp(status(0, T8140_AVE0), "disabled"));
                CHECK(!strcmp(status(0, T8140_AVE1), expected));
                CHECK(!strcmp(d0_0, "disabled") && !strcmp(d0_1, "disabled"));
                CHECK(!strcmp(d1_0, expected) && !strcmp(d1_1, expected));
                if (unit == 2) {
                    CHECK(firmware(0, T8140_AVE1, 0));
                    CHECK(!strcmp(chosen("aurora,ave-text-crc32"), "460c7a7c"));
                } else {
                    CHECK(!firmware(0, T8140_AVE1, 0) && !chosen("aurora,ave-text-crc32")[0]);
                }
                for (int i = 0; i < 6; i++) {
                    char path[64];
                    snprintf(path, sizeof(path), "/soc@200000000/%s", v1_pds[i]);
                    const char *s = fdt_getprop(dt, fdt_path_offset(dt, path), "status", NULL);
                    CHECK(s && !strcmp(s, "disabled"));
                }
                puts(unit == 2 ? "PASS: J700 reserved AVE1 with firmware, power off" :
                                 "PASS: J700 unsafe or missing AVE1 stays disabled");
            } else {
                CHECK(!strcmp(status(0, T8140_AVE0), "okay"));
                CHECK(!strcmp(status(0, T8140_AVE1), "disabled"));
                CHECK(!strcmp(d0_0, "okay") && !strcmp(d0_1, "okay"));
                CHECK(!strcmp(d1_0, "disabled") && !strcmp(d1_1, "disabled"));
                CHECK(firmware(0, T8140_AVE0, 0) && !strcmp(chosen("aurora,ave-text-crc32"), "460c7a7c"));
                for (int i = 0; i < 6; i++) {
                    char path[64];
                    snprintf(path, sizeof(path), "/soc@200000000/%s", v0_pds[i]);
                    const char *s = fdt_getprop(dt, fdt_path_offset(dt, path), "status", NULL);
                    CHECK(s && !strcmp(s, "okay"));
                    snprintf(path, sizeof(path), "/soc@200000000/%s", v1_pds[i]);
                    s = fdt_getprop(dt, fdt_path_offset(dt, path), "status", NULL);
                    CHECK(s && !strcmp(s, "disabled"));
                }
                puts("PASS: J700 ave unit enables encoder 0, its DARTs and VENC0 power states");
            }
        }

        /* Another SoC with an encoder at 0x289100000 is not held off. */
        tree(1);
        encoder(0, "apple,t8132-ave", T8140_AVE1, "okay");
        add_encoder("ave1", T8140_AVE1);
        add_dart("dart-ave1", 0x10000000000ULL);
        CHECK(!dt_set_ave());
        CHECK(!strcmp(status(0, T8140_AVE1), "okay") && firmware(0, T8140_AVE1, 0));
        puts("PASS: non-T8140 encoder at 0x289100000 is not held off");
    }
    return 0;
}

/* ---------- one kernel DTB against an ADT modelled from it ---------- */
/*
 * The first compatible of an encoder node, or NULL: the harness's own reading of the kernel DTs
 * (a node naming "apple,ave" or "apple,t<SoC>-ave"), so it runs any version of the handoff.
 */
static const char *dtb_encoder(int node)
{
    int len;
    const char *list = fdt_getprop(dt, node, "compatible", &len);
    for (int pos = 0; list && pos < len; pos += strlen(list + pos) + 1) {
        const char *c = list + pos;
        size_t n = strlen(c);
        if (!strcmp(c, "apple,ave") ||
            (!strncmp(c, "apple,t", 7) && n > 11 && !strcmp(c + n - 4, "-ave")))
            return list;
    }
    return NULL;
}

static bool compat_is(const char *compat, const char *soc)
{
    return !strncmp(compat, soc, strlen(soc));
}

/*
 * <mode>: "all" every encoder preloaded; "first" only the first; "none" no encoder in the ADT;
 * "cold" all present, none preloaded. Encoders are named ave on SoCs whose ADT has one (or, on the
 * A18 Pro, one of two) and ave<N> elsewhere. The A18 Pro ADT has encoder 0 only, or with "first"
 * encoder 1 only.
 */
static int run_dtb(const char *in, const char *out, const char *mode)
{
    FILE *f = fopen(in, "rb");
    assert(f);
    static unsigned char raw[1 << 20];
    size_t n = fread(raw, 1, sizeof(raw), f);
    fclose(f);
    assert(n > 0 && !fdt_open_into(raw, blob, sizeof(blob)));
    dt = blob;
    nanodes = 0;
    if (fdt_path_offset(dt, "/reserved-memory") < 0) {
        int rm = fdt_add_subnode(dt, 0, "reserved-memory");
        assert(rm >= 0);
    }
    int k = 0, total = 0;
    for (int node = fdt_next_node(dt, -1, NULL); node >= 0; node = fdt_next_node(dt, node, NULL))
        total += dtb_encoder(node) != NULL;
    for (int node = fdt_next_node(dt, -1, NULL); node >= 0; node = fdt_next_node(dt, node, NULL)) {
        const char *compat = dtb_encoder(node);
        if (!compat || !strcmp(mode, "none"))
            continue;
        u64 addr = dt_get_address(dt, node);
        char name[16];
        /* The ADT names a lone encoder ave, except on the M1 Pro and M2 Pro (ave0). */
        bool lone = total == 1 && !compat_is(compat, "apple,t6000-ave") &&
                    !compat_is(compat, "apple,t6020-ave") && !compat_is(compat, "apple,t6041-ave");
        if (!strcmp(compat, "apple,t8140-ave")) {
            if (!strcmp(mode, "first") ? addr != 0x289100000ULL : addr != 0x285100000ULL)
                continue;
            snprintf(name, sizeof(name), addr == 0x285100000ULL ? "ave" : "ave1");
        } else {
            snprintf(name, sizeof(name), lone ? "ave" : "ave%d", k);
        }
        if (k++ && !strcmp(mode, "first"))
            continue;
        struct anode *a = add_encoder(name, addr);
        a->preloaded = strcmp(mode, "cold") != 0;
        /*
         * The ADTs' DART windows: vm-base 0 on the M1 family, 0x800000000 on the M2 and
         * 0x10000000000 on every later encoder. iBoot remaps the segments to vm-base plus their
         * offset, except on the M1 family, where TEXT's remap address is its physical address.
         */
        u64 vm_base = compat_is(compat, "apple,t8112-ave") ? 0x800000000ULL : 0x10000000000ULL;
        bool m1 = compat_is(compat, "apple,t6000-ave") || compat_is(compat, "apple,t8103-ave");
        if (m1)
            vm_base = 0;
        for (int i = 0; i < a->nseg; i++)
            a->seg[i].remap = m1 ? a->seg[i].phys : vm_base + a->seg[i].iova;
        char dart[24];
        snprintf(dart, sizeof(dart), "dart-%s", name);
        add_dart(dart, vm_base);
    }
    int ret = dt_set_ave();
    assert(!fdt_pack(dt));
    f = fopen(out, "wb");
    assert(f);
    fwrite(dt, 1, fdt_totalsize(dt), f);
    fclose(f);
    fputs(logbuf, stdout);
    return ret;
}

int main(int argc, char **argv)
{
    if (argc == 5 && !strcmp(argv[1], "dtb"))
        return run_dtb(argv[2], argv[3], argv[4]) ? 1 : 0;
    return scenarios();
}
'''


# aura's types.h typedefs uintptr_t, ptrdiff_t and ssize_t from u64/s64, which matches the target and a Linux
# host but not macOS (uint64_t is unsigned long long there). Host builds take types.h with those three renamed.
HOST_TYPES = r'''
#include <stddef.h>
#include <stdint.h>
#include <sys/types.h>
#define uintptr_t aura_host_uintptr_t
#define ptrdiff_t aura_host_ptrdiff_t
#define ssize_t aura_host_ssize_t
#include "types.h"
#undef uintptr_t
#undef ptrdiff_t
#undef ssize_t
'''

def build(tmp_path, kboot_source, name="ave-handoff"):
    repo = Path(__file__).resolve().parents[2]
    harness = tmp_path / f"{name}.c"
    code = HARNESS.replace("@REGION@", handoff_source(kboot_source))
    if "static int dt_set_ave_dapf(" not in kboot_source:
        code = "#define NO_AVE_DAPF\n" + code
    harness.write_text(code)
    binary = tmp_path / name
    shim = tmp_path / "host-types.h"
    shim.write_text(HOST_TYPES)
    lib = repo / "src/libfdt"
    files = ["fdt.c", "fdt_ro.c", "fdt_rw.c", "fdt_wip.c", "fdt_sw.c", "fdt_empty_tree.c",
             "fdt_strerror.c", "fdt_addresses.c", "fdt_check.c"]
    subprocess.run([
        *host_cc(), "-std=gnu11", "-Wall", "-Werror", "-Wno-sign-compare",
        "-Wno-unused-function", "-Wno-format-truncation", "-Wno-format", "-include", str(shim),
        "-I", str(repo / "src"),
        "-I", str(repo), str(harness), str(repo / "src/devicetree.c"),
        *[str(lib / f) for f in files], "-o", str(binary),
    ], check=True)
    return binary


def test_ave_handoff(tmp_path):
    repo = Path(__file__).resolve().parents[2]
    binary = build(tmp_path, (repo / "src/kboot.c").read_text())
    run = subprocess.run([str(binary)], capture_output=True, text=True)
    assert run.returncode == 0, run.stdout + run.stderr
    assert run.stdout.count("PASS:") == 51, run.stdout
