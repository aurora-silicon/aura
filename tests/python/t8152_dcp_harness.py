# SPDX-License-Identifier: GPL-2.0-only
"""The T8152's three display controllers, for host tests of their handoff in src/kboot.c.

The ADT, what the locked DARTs map and what the loader stages did are made up here. The handoff,
the reservations and the device tree edits are the production code.
"""

from pathlib import Path

from fdt_harness import PRELUDE, definition, run

REPO = Path(__file__).resolve().parents[2]
KBOOT = (REPO / "src/kboot.c").read_text()
DISPLAY_T8142 = (REPO / "src/kboot_display_t8142.c").read_text()
FIRMWARE = (REPO / "src/firmware.c").read_text()
ADT_H = (REPO / "src/adt.h").read_text()


def struct(source, start, end="\n};"):
    first = source.index(start)
    return source[first:source.index(end, first) + len(end)] + "\n"


MACHINE = PRELUDE + r'''
#include <stdlib.h>
#define PACKED __attribute__((packed))
#define SZ_16K 0x4000ULL
#define ALIGN_UP(x, a) (((x) + (a) - 1) & ~((u64)(a) - 1))
#define ALIGN_DOWN(x, a) ((x) & ~((u64)(a) - 1))
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#define T8152_DCP_SID 23
#define T8152_DCP_DVA_SHIFT 36
#define T8152_DCP_DVA_WINDOW 0x10
''' + struct(ADT_H, "struct adt_segment_ranges {", "} PACKED;") + \
    struct(KBOOT, "struct j713_display_maps {") + r'''
enum fw_version { V_UNKNOWN, V27_2 };
struct fw_version_info { enum fw_version version; const char *string; u32 num[4]; u32 num_length; };
static const struct fw_version_info fw_versions[] = {
    [V_UNKNOWN] = {V_UNKNOWN, "unknown", {0}, 0},
    [V27_2] = {V27_2, "27.2", {27, 2, 0}, 3},
};
static struct { enum fw_version version; const char *iboot; } os_firmware = {V27_2, "iBoot"};
static enum fw_version firmware_os_components(void) { return os_firmware.version; }

/* The main DCP and the two external ones. */
enum { DCP, DCPEXT0, DCPEXT1, NDCP };
#define DRAM 0x10000000000ULL
#define DRAM_SIZE 0x800000000ULL
#define W (0x10ULL << 36)
#define VRAM (DRAM + 0x700000000ULL)
#define VRAM_SIZE 0x1000000ULL
/* A range every stage before Linux allocates in, kept from Linux whole. */
#define HEAP (DRAM + 0x10000000ULL)
#define HEAP_SIZE 0x400000ULL

static const struct adt_segment_ranges segs[NDCP][3] = {
#define SEGS(n) { \
    {.phys = DRAM + 0x1000000, .remap = W | 0x4000, .size = 0x8000, .unk = 0x11}, /* shared text */ \
    {.phys = DRAM + 0x2000000 + 0x100000 * (n), .remap = W | (0x10000 + 0x10000 * (n)), \
     .size = 0x8000, .unk = 2}, \
    {.phys = DRAM + 0x3000000 + 0x100000 * (n), .remap = DRAM + 0x3000000 + 0x100000 * (n), \
     .size = 0x4000, .unk = 0xa}, /* OS log */ }
    SEGS(0), SEGS(1), SEGS(2),
};

/* What each stream of the locked DARTs maps: the firmware's (SID 23), scanout (0), PIODMA (16). */
enum { FIRMWARE, SCANOUT, PIODMA, NSTREAM };
struct map { u64 iova, phys, size; };
static struct {
    struct map map[8];
    int count;
    int state; /* dart_t8110_stream_state(): 0 idle, 1 mapped, -1 cannot be walked */
} streams_of[NDCP][NSTREAM];
static u32 psd[NDCP];        /* a power gate's state, 0 when powered */
static bool no_gate[NDCP];   /* the ADT names no power gate */
static bool cpu_off[NDCP];
static bool panel;           /* the main DCP drives an internal panel, no external display */
static int state_here[NDCP]; /* -1 this stage did not start it, 1 running, 0 quiesced */
static u64 vram, vram_size;
static struct { struct { u64 base, stride, width, height; } video; } cur_boot_args;
static u64 dt_t8152_retained_lo, dt_t8152_retained_hi;

static void stream_maps(int n, int stream, u64 iova, u64 phys, u64 size)
{
    streams_of[n][stream].map[streams_of[n][stream].count++] = (struct map){iova, phys, size};
    streams_of[n][stream].state = 1;
}
static void maps_segment(int n, int stream, int s)
{
    stream_maps(n, stream, segs[n][s].remap & (W - 1), segs[n][s].phys, segs[n][s].size);
}
/* What a stage that started the controller leaves mapped: its RTKit buffers. */
static void maps_heap(int n) { stream_maps(n, FIRMWARE, 0x10000000, HEAP + SZ_16K * n, SZ_16K); }
static void maps_picture(int n, u64 iova, u64 base, u64 size)
{
    stream_maps(n, FIRMWARE, iova, base, size);
    stream_maps(n, SCANOUT, iova, base, size);
}

/* A J873g as iBoot leaves it without a display: the firmware loaded, nobody started it. */
static void machine(void)
{
    memset(streams_of, 0, sizeof(streams_of));
    memset(psd, 0, sizeof(psd));
    memset(no_gate, 0, sizeof(no_gate));
    memset(cpu_off, 0, sizeof(cpu_off));
    for (int n = 0; n < NDCP; n++) {
        maps_segment(n, FIRMWARE, 0);
        maps_segment(n, FIRMWARE, 1);
        state_here[n] = -1;
    }
    maps_segment(DCP, SCANOUT, 1);
    panel = false;
    vram = VRAM;
    vram_size = VRAM_SIZE;
    cur_boot_args.video.base = VRAM;
    cur_boot_args.video.stride = 640 * 4;
    cur_boot_args.video.width = 640;
    cur_boot_args.video.height = 1136;
    dt_t8152_retained_lo = HEAP;
    dt_t8152_retained_hi = HEAP + HEAP_SIZE;
    os_firmware.version = V27_2;
}

/* The ADT. */
static void *adt = (void *)1;
enum { COPROC = 100, NUB = 110, ENGINE = 120, DART_DCP = 130, DART_DISP = 140, ADT_VRAM = 150,
       ADT_CHOSEN };
static int adt_path_offset(const void *a, const char *path)
{
    static const char *const dcps[NDCP] = {"dcp", "dcpext0", "dcpext1"};
    static const char *const engines[NDCP] = {"disp0", "dispext0", "dispext1"};
    char p[64];
    (void)a;
    for (int n = 0; n < NDCP; n++) {
        snprintf(p, sizeof(p), "/arm-io/%s", dcps[n]);
        if (!strcmp(path, p)) return COPROC + n;
        snprintf(p, sizeof(p), "/arm-io/%s/iop-%s-nub", dcps[n], dcps[n]);
        if (!strcmp(path, p)) return NUB + n;
        snprintf(p, sizeof(p), "/arm-io/%s", engines[n]);
        if (!strcmp(path, p)) return ENGINE + n;
        snprintf(p, sizeof(p), "/arm-io/dart-%s", dcps[n]);
        if (!strcmp(path, p)) return DART_DCP + n;
        snprintf(p, sizeof(p), "/arm-io/dart-%s", engines[n]);
        if (!strcmp(path, p)) return DART_DISP + n;
    }
    return !strcmp(path, "/vram") ? ADT_VRAM : !strcmp(path, "/chosen") ? ADT_CHOSEN : -1;
}
static int adt_path_offset_trace(const void *a, const char *path, int *trace)
{
    trace[0] = adt_path_offset(a, path);
    return trace[0];
}
static const void *adt_getprop(const void *a, int node, const char *name, u32 *len)
{
    static const u32 gates[NDCP] = {38, 44, 45}, yes = 1;
    static const char uuid[] = "12345678-1234-1234-1234-1234567890ab";
    static const u64 dram = DRAM, dram_size = DRAM_SIZE;
    const void *p = NULL;
    u32 l = 0;
    (void)a;
#define IS(kind, prop) (node >= (kind) && node < (kind) + NDCP && !strcmp(name, prop))
#define GIVE(x) (p = &(x), l = sizeof(x))
    if (IS(COPROC, "power-gates") && !no_gate[node - COPROC]) GIVE(gates[node - COPROC]);
    if (IS(COPROC, "segment-ranges")) GIVE(segs[node - COPROC]);
    if (IS(NUB, "segment-ranges")) GIVE(segs[node - NUB]);
    if (IS(NUB, "uuid")) GIVE(uuid);
    if (IS(ENGINE, "external") && !(panel && node == ENGINE)) GIVE(yes);
    if (node == ADT_CHOSEN && !strcmp(name, "dram-base")) GIVE(dram);
    if (node == ADT_CHOSEN && !strcmp(name, "dram-size")) GIVE(dram_size);
#undef IS
#undef GIVE
    if (p && len) *len = l;
    return p;
}
#define ADT_GETPROP(a, n, p, v) ({ \
    u32 l_ = 0; const void *r_ = adt_getprop((a), (n), (p), &l_); \
    if (r_ && l_ == sizeof(*(v))) memcpy((v), r_, l_); \
    r_ ? (int)l_ : -1; \
})
static int adt_get_reg(const void *a, int *trace, const char *prop, int idx, u64 *addr, u64 *size)
{
    int node = trace[0];
    (void)a; (void)prop; (void)idx;
    if (node == ADT_VRAM) {
        *addr = vram;
        *size = vram_size;
    } else {
        /* A DART's window tells the mocks below which one it is. */
        *addr = (u64)node << 20;
        if (size)
            *size = 0x20000;
    }
    return node < 0 ? -1 : 0;
}

/* The controllers' registers. */
static u32 t8152_psd_state(u32 gate)
{
    return psd[gate == 38 ? DCP : gate == 44 ? DCPEXT0 : DCPEXT1];
}
typedef struct { int n; } asc_dev_t;
static asc_dev_t *asc_init(const char *path)
{
    static asc_dev_t asc[NDCP];
    int n = adt_path_offset(adt, path) - COPROC;
    assert(n >= 0 && n < NDCP);
    /* A read of a gated coprocessor hangs the machine. */
    assert(!psd[n]);
    asc[n].n = n;
    return &asc[n];
}
static bool asc_cpu_running(asc_dev_t *asc) { return !cpu_off[asc->n]; }
static void asc_free(asc_dev_t *asc) { (void)asc; }
static int stream_index(u64 base, u32 sid, int *n)
{
    int node = base >> 20;
    *n = node >= DART_DISP ? node - DART_DISP : node - DART_DCP;
    assert(*n >= 0 && *n < NDCP);
    assert(node >= DART_DISP ? sid == 0 || sid == 16 : sid == T8152_DCP_SID);
    return node < DART_DISP ? FIRMWARE : sid ? PIODMA : SCANOUT;
}
static int dart_t8110_stream_state(u64 base, u64 size, u32 sid)
{
    int n, s = stream_index(base, sid, &n);
    (void)size;
    return streams_of[n][s].state;
}
static int dart_walk_locked_t8110(u64 base, u64 size, u8 sid, u64 dram, u64 dram_size,
                                  int (*visit)(u64, u64, void *), void *opaque)
{
    int n, s = stream_index(base, sid, &n);
    (void)size; (void)dram; (void)dram_size;
    if (streams_of[n][s].state <= 0)
        return -1;
    for (int i = 0; i < streams_of[n][s].count; i++) {
        const struct map *m = &streams_of[n][s].map[i];
        for (u64 off = 0; off < m->size; off += SZ_16K) {
            int ret = visit(m->iova + off, m->phys + off, opaque);
            if (ret) return ret;
        }
    }
    return 0;
}
static int dt_device_dart_va_bits(int fdt_node, int adt_node, u32 *bits)
{
    (void)fdt_node; (void)adt_node; (void)bits;
    return -1;
}

/* What this stage did. */
static int display_dcp_handoff_state(void) { return state_here[DCP]; }
static int display_dcpext0_handoff_state(void) { return state_here[DCPEXT0]; }
'''

# The device tree and what a test asks it.
TREE = r'''
static const char *const dcp_path[NDCP] = {"/soc/dcp@286e00000", "/soc/dcp@32ae00000",
                                           "/soc/dcp@502e00000"};
static const char *const dart_path[NDCP][2] = {
    {"/soc/iommu@286340000", "/soc/iommu@286300000"},
    {"/soc/iommu@32a340000", "/soc/iommu@32a300000"},
    {"/soc/iommu@502340000", "/soc/iommu@502300000"},
};
static const char *const mbox_path[NDCP] = {"/soc/mailbox@316020500", "/soc/mailbox@316020600",
                                            "/soc/mailbox@316020700"};
#define DISPLAY "/display-subsystem"

static int device(const char *path, u32 phandle, const char *status)
{
    int node = node_at("/soc", path + strlen("/soc/"));
    assert(!fdt_setprop_u32(dt, node, "phandle", phandle));
    assert(!status || !fdt_setprop_string(dt, node, "status", status));
    return node;
}

/* Make controller @n's node one for apple_dcpib. The loader finds it by the coprocessor's reg. */
static void iboot_node(int n)
{
    int node = fdt_path_offset(dt, dcp_path[n]);
    assert(!fdt_setprop_string(dt, node, "compatible", "apple,t8152-dcp-iboot"));
    reg(node, (u64)(COPROC + n) << 20, 0x20000);
}

/*
 * A native tree: every node of the three controllers disabled, the main DCP's mailbox without a
 * status, HDMI on controller @hdmi and Type-C routes on the others. With @hdmi -1 the J804's: the
 * main DCP drives a panel, and the external ones have a node for apple_dcpib each and no alias.
 */
static void native_tree(int hdmi)
{
    static const char *const pio_alias[NDCP] = {"disp0-piodma", "dispext0-piodma",
                                                "dispext1-piodma"};
    static const char *const aliases[NDCP] = {"dcp", "dcpext0", "dcpext1"};

    dt = tree;
    fresh();
    node_at("/", "chosen");
    int node = node_at("/", "reserved-memory");
    assert(!fdt_setprop_u32(dt, node, "#address-cells", 2));
    assert(!fdt_setprop_u32(dt, node, "#size-cells", 2));
    node_at("/", "aliases");
    node = node_at("/", "soc");
    assert(!fdt_setprop_u32(dt, node, "#address-cells", 2));
    assert(!fdt_setprop_u32(dt, node, "#size-cells", 2));
    for (int n = DCPEXT0; hdmi < 0 && n < NDCP; n++) {
        node_at("/soc", dcp_path[n] + strlen("/soc/"));
        iboot_node(n);
    }
    for (int n = 0; n < (hdmi < 0 ? 1 : NDCP); n++) {
        char path[96];
        u32 ph = 200 + 10 * n;
        device(mbox_path[n], ph, n ? "disabled" : NULL);
        device(dart_path[n][0], ph + 1, "disabled");
        device(dart_path[n][1], ph + 2, "disabled");
        node = device(dcp_path[n], ph + 3, "disabled");
        assert(!fdt_setprop_string(dt, node, "compatible",
                                   n ? "apple,t8152-dcpext" : "apple,t8152-dcp"));
        assert(!fdt_setprop_u32(dt, node, "mboxes", ph));
        fdt32_t iommus[2] = {cpu_to_fdt32(ph + 1), cpu_to_fdt32(23)};
        assert(!fdt_setprop(dt, node, "iommus", iommus, sizeof(iommus)));
        node = node_at(dcp_path[n], "piodma");
        iommus[0] = cpu_to_fdt32(ph + 2);
        iommus[1] = cpu_to_fdt32(16);
        assert(!fdt_setprop(dt, node, "iommus", iommus, sizeof(iommus)));
        assert(!fdt_setprop_string(dt, node, "status", "disabled"));
        if (hdmi >= 0 && n != hdmi) {
            node_at(dcp_path[n], "typec-routes");
            snprintf(path, sizeof(path), "%s/typec-routes", dcp_path[n]);
            assert(!fdt_setprop_string(dt, node_at(path, "route@0"), "status", "disabled"));
            assert(!fdt_setprop_string(dt, node_at(path, "route@1"), "status", "reserved"));
        }
        node = fdt_path_offset(dt, "/aliases");
        assert(!fdt_setprop_string(dt, node, aliases[n], dcp_path[n]));
        snprintf(path, sizeof(path), "%s/piodma", dcp_path[n]);
        assert(!fdt_setprop_string(dt, node, pio_alias[n], path));
    }
    assert(!fdt_setprop_string(dt, fdt_path_offset(dt, "/aliases"), "disp0", DISPLAY));
    node = node_at("/", &DISPLAY[1]);
    fdt32_t scanout[2] = {cpu_to_fdt32(202), 0};
    assert(!fdt_setprop(dt, node, "iommus", scanout, sizeof(scanout)));
    assert(!fdt_setprop_string(dt, node, "status", "disabled"));
}

static const void *prop(const char *path, const char *name, int *len)
{
    return fdt_getprop(dt, fdt_path_offset(dt, path), name, len);
}
static bool okay(const char *path)
{
    const char *status = prop(path, "status", NULL);
    assert(fdt_path_offset(dt, path) >= 0);
    return !status || !strcmp(status, "okay");
}
/* The value of a u32 property, -1 without one. */
static long value(const char *path, const char *name)
{
    int len;
    const fdt32_t *p = prop(path, name, &len);
    assert(!p || len == 4);
    return p ? (long)fdt32_ld(p) : -1;
}
'''

HELPERS = [definition(KBOOT, signature) for signature in (
    "static int dt_get_iommu_node(",
    "static int dt_device_set_reserved_mem(",
    "static int dt_get_or_add_reserved_mem(",
    "static int dt_device_add_mem_region(",
    "static int dt_reserve_asc_segments_at(",
    "static int dt_reserve_asc_segments(",
    "static int dt_reserve_asc_firmware(",
    "static int dt_display_transaction(",
    "static int j713_display_page(",
    "static int t8152_dcp_page(",
    "static int t8152_dcp_dart(",
    "static int t8152_dcp_bad_segment(",
    "static int dt_t8152_dram(u64 *dram, u64 *size)\n{",
)] + [
    definition(FIRMWARE, "int firmware_set_fdt("),
    definition(DISPLAY_T8142, "const char *kboot_t8142_disp0_piodma_alias("),
    definition(DISPLAY_T8142, "int kboot_t8142_dcpext_piodma("),
]


def run_handoff(tmp_path, name, functions, main):
    """Run @main, C statements, on the machine above with the @functions of src/kboot.c."""
    code = MACHINE + "\n".join(HELPERS + functions) + TREE + r'''
int main(void)
{
''' + main + r'''
    puts("T8152_DCP_OK");
    return 0;
}
'''
    run(tmp_path, name, code, "T8152_DCP_OK")
