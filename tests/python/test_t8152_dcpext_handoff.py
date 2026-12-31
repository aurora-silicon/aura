# SPDX-License-Identifier: GPL-2.0-only
"""T8152 external USB-C DCP (dcpext0/dcpext1) native handoff and ATC AUX tunable."""

from pathlib import Path
import re

from fdt_harness import PRELUDE, definition, run

REPO = Path(__file__).resolve().parents[2]
KBOOT = (REPO / "src/kboot.c").read_text()
KBOOT_ATC = (REPO / "src/kboot_atc.c").read_text()
DISPLAY_T8142 = (REPO / "src/kboot_display_t8142.c").read_text()
ADT_H = (REPO / "src/adt.h").read_text()


def test_atc_aux_shm_tunable_exported():
    block_start = KBOOT_ATC.index("static const struct adt_tunable_info atc_tunables_t8152_cio[]")
    block = KBOOT_ATC[block_start:KBOOT_ATC.index("\n};", block_start) + 3]
    assert '{"tunable_ASDC_AUX_SHM_DFLT", "apple,tunable-common-b", 0x2300, 0x100, true}' in block


def test_called_in_t8152_minimal_boot_after_dcp_before_legacy_dcpext():
    prepare = definition(KBOOT, "static int dt_prepare_t8152(void)")
    minimal = prepare[prepare.index('"aurora,minimal-boot"'):prepare.index("dt_set_dcp_state_t8152()")]
    dcp = minimal.index("if (dt_set_t8152_dcp_handoff())")
    dcpext = minimal.index("dt_set_t8152_dcpext_handoff();")
    legacy = minimal.index("dt_set_dcpext_t8152();")
    assert dcp < dcpext < legacy


def test_t8152_dcpext_handoff_runtime(tmp_path):
    seg_start = ADT_H.index("struct adt_segment_ranges {")
    seg_layout = ADT_H[seg_start:ADT_H.index("} PACKED;", seg_start) + len("} PACKED;")]

    funcs = "\n".join([
        definition(DISPLAY_T8142, "int kboot_t8142_dcpext_piodma(void *dt, const char *alias)"),
        definition(KBOOT, "static int dt_device_set_reserved_mem("),
        definition(KBOOT, "static int dt_get_or_add_reserved_mem("),
        definition(KBOOT, "static int dt_device_add_mem_region("),
        definition(KBOOT, "static int j713_display_page("),
        definition(KBOOT, "static int t8152_dcp_page("),
        definition(KBOOT, "static int t8152_dcp_bad_segment("),
        definition(KBOOT, "static int dt_set_t8152_dcpext_handoff_one("),
        definition(KBOOT, "static void dt_set_t8152_dcpext_handoff("),
    ])

    code = PRELUDE + r'''
#include <stdlib.h>
#define PACKED __attribute__((packed))
#define SZ_16K 0x4000ULL
#define ALIGN_UP(x, a) (((x) + (a) - 1) & ~((u64)(a) - 1))
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#define T8152_DCP_SID 23
#define T8152_DCP_DVA_SHIFT 36
#define T8152_DCP_DVA_WINDOW 0x10

''' + seg_layout + r'''

struct j713_display_maps {
    const struct adt_segment_ranges *segments;
    u32 count;
    u64 bytes[32];
    u64 fb_base, fb_size;
    u64 retained_base, retained_size;
    bool retained_used;
};

enum fw_version { V_UNKNOWN = 0, V27_0 = 1 };
struct fw_version_info {
    enum fw_version version;
    const char *string;
    u32 num[4];
    u32 num_length;
};
static const struct fw_version_info fw_versions[] = {
    [V_UNKNOWN] = {V_UNKNOWN, "unknown", {0}, 0},
    [V27_0] = {V27_0, "27.0", {27, 0, 0}, 3},
};

typedef struct { int running; } asc_dev_t;
static void *adt = (void *)1;

/* Mock state */
static int mock_dcpext0_state;
static u32 mock_psd_state[64];
static bool mock_asc_running[2];
static enum fw_version mock_fw_ver;
static int mock_disp_stream_state[2][2]; /* [n][0=sid0, 1=sid16] */
static bool mock_disp_maps_seg1[2][2];
static bool mock_disp_partial_seg1[2];
static bool mock_dcp_bad_page[2];
static bool mock_dcp_maps_vram[2];
static bool mock_dcp_maps_retained[2];
static bool mock_disp_maps_vram[2];
static u64 dt_t8152_retained_lo;
static u64 dt_t8152_retained_hi;
static u64 mock_vram_base;
static u64 mock_vram_size;
static int mock_clocks_called;
static bool mock_fail_clocks;

static const struct adt_segment_ranges mock_segs[2][3] = {
    [0] = {
        /* Shared __TEXT at 0x10001000000 */
        {.phys = 0x10001000000ULL, .remap = (0x10ULL << 36) | 0x4000, .size = 0x8000, .unk = 0},
        /* Data segment flags=2 */
        {.phys = 0x10002000000ULL, .remap = (0x10ULL << 36) | 0x10000, .size = 0x8000, .unk = 2},
        /* OS log flags=0xa */
        {.phys = 0x10002080000ULL, .remap = 0x10002080000ULL, .size = 0x4000, .unk = 0xa},
    },
    [1] = {
        /* Shared __TEXT at same phys as dcpext0 */
        {.phys = 0x10001000000ULL, .remap = (0x10ULL << 36) | 0x4000, .size = 0x8000, .unk = 0},
        {.phys = 0x10003000000ULL, .remap = (0x10ULL << 36) | 0x20000, .size = 0x8000, .unk = 2},
        {.phys = 0x10003080000ULL, .remap = 0x10003080000ULL, .size = 0x4000, .unk = 0xa},
    },
};
static const char mock_uuid[] = "12345678-1234-1234-1234-1234567890ab";
static u32 mock_gates[2] = {44, 45};

static int display_dcpext0_handoff_state(void) { return mock_dcpext0_state; }
static u32 t8152_psd_state(u32 gate) { return gate < 64 ? mock_psd_state[gate] : 6; }

static asc_dev_t mock_asc_devs[2];
static asc_dev_t *asc_init(const char *path)
{
    if (!strcmp(path, "/arm-io/dcpext0")) {
        mock_asc_devs[0].running = mock_asc_running[0];
        return &mock_asc_devs[0];
    }
    if (!strcmp(path, "/arm-io/dcpext1")) {
        mock_asc_devs[1].running = mock_asc_running[1];
        return &mock_asc_devs[1];
    }
    return NULL;
}
static bool asc_cpu_running(asc_dev_t *asc) { return asc && asc->running; }
static void asc_free(asc_dev_t *asc) { (void)asc; }

static int dt_t8152_dram(u64 *dram, u64 *size)
{
    *dram = 0x10000000000ULL;
    *size = 0x100000000ULL;
    return 0;
}

static int adt_path_offset(void *a, const char *path)
{
    (void)a;
    if (!strcmp(path, "/arm-io/dcpext0")) return 10;
    if (!strcmp(path, "/arm-io/dcpext1")) return 11;
    if (!strcmp(path, "/arm-io/dcpext0/iop-dcpext0-nub")) return 20;
    if (!strcmp(path, "/arm-io/dcpext1/iop-dcpext1-nub")) return 21;
    return -1;
}

static const void *adt_getprop(void *a, int node, const char *name, u32 *len)
{
    (void)a;
    if ((node == 10 || node == 11) && !strcmp(name, "power-gates")) {
        if (len) *len = sizeof(u32);
        return &mock_gates[node - 10];
    }
    if ((node == 20 || node == 21) && !strcmp(name, "segment-ranges")) {
        if (len) *len = sizeof(mock_segs[0]);
        return mock_segs[node - 20];
    }
    if ((node == 20 || node == 21) && !strcmp(name, "uuid")) {
        if (len) *len = sizeof(mock_uuid);
        return mock_uuid;
    }
    return NULL;
}
#define ADT_GETPROP(a, n, p, v) ({ \
    u32 _l = 0; const void *_r = adt_getprop((a), (n), (p), &_l); \
    if (_r && _l == sizeof(*(v))) memcpy((v), _r, _l); \
    _r ? (int)_l : -1; \
})

static int adt_path_offset_trace(void *a, const char *path, int *trace)
{
    (void)a;
    if (!strcmp(path, "/vram") && mock_vram_size) {
        trace[0] = 99;
        return 99;
    }
    return -1;
}

static int adt_get_reg(void *a, int *trace, const char *prop, int idx, u64 *addr, u64 *size)
{
    (void)a; (void)prop; (void)idx;
    if (trace[0] == 99 && mock_vram_size) {
        *addr = mock_vram_base;
        *size = mock_vram_size;
        return 0;
    }
    return -1;
}

static int t8152_dcp_dart(const char *path, u64 *base, u64 *size)
{
    if (!strcmp(path, "/arm-io/dart-dcpext0")) { *base = 0x32a340000ULL; *size = 0x20000; return 0; }
    if (!strcmp(path, "/arm-io/dart-dispext0")) { *base = 0x32a300000ULL; *size = 0xc000; return 0; }
    if (!strcmp(path, "/arm-io/dart-dcpext1")) { *base = 0x502340000ULL; *size = 0x20000; return 0; }
    if (!strcmp(path, "/arm-io/dart-dispext1")) { *base = 0x502300000ULL; *size = 0xc000; return 0; }
    return -1;
}

static int dart_t8110_stream_state(u64 base, u64 size, u32 sid)
{
    (void)size;
    int n = (base == 0x32a300000ULL) ? 0 : (base == 0x502300000ULL) ? 1 : -1;
    int s = (sid == 0) ? 0 : (sid == 16) ? 1 : -1;
    assert(n >= 0 && s >= 0);
    return mock_disp_stream_state[n][s];
}

static int dart_walk_locked_t8110(u64 base, u64 size, u8 sid, u64 dram_base, u64 dram_size,
                                  int (*visit)(u64, u64, void *), void *opaque)
{
    (void)size; (void)dram_base; (void)dram_size;
    if (base == 0x32a340000ULL || base == 0x502340000ULL) {
        int n = (base == 0x502340000ULL);
        assert(sid == 23);
        if (mock_dcp_bad_page[n])
            return visit(0x50000, 0x10009990000ULL, opaque);
        if (mock_dcp_maps_vram[n] && mock_vram_size) {
            int r = visit(0x20000000, mock_vram_base, opaque);
            if (r) return r;
        }
        if (mock_dcp_maps_retained[n] && dt_t8152_retained_hi > dt_t8152_retained_lo) {
            int r = visit(0x10000000, dt_t8152_retained_lo, opaque);
            if (r) return r;
        }
        for (int i = 0; i < 2; i++) {
            const struct adt_segment_ranges *seg = &mock_segs[n][i];
            u64 iova = seg->remap & ((1ULL << 36) - 1);
            for (u64 off = 0; off < seg->size; off += SZ_16K) {
                int r = visit(iova + off, seg->phys + off, opaque);
                if (r) return r;
            }
        }
        return 0;
    }
    int n = (base == 0x502300000ULL);
    int s = (sid == 16);
    if (s == 0 && mock_disp_maps_vram[n] && mock_vram_size) {
        int r = visit(0x20000000, mock_vram_base, opaque);
        if (r) return r;
    }
    if (!mock_disp_maps_seg1[n][s])
        return 0;
    const struct adt_segment_ranges *seg = &mock_segs[n][1];
    u64 iova = seg->remap & ((1ULL << 36) - 1);
    u64 limit = (s == 0 && mock_disp_partial_seg1[n]) ? SZ_16K : seg->size;
    for (u64 off = 0; off < limit; off += SZ_16K) {
        int r = visit(iova + off, seg->phys + off, opaque);
        if (r) return r;
    }
    return 0;
}

static enum fw_version firmware_os_components(void) { return mock_fw_ver; }
static int firmware_set_fdt(void *fdt, int node, const char *prop, const struct fw_version_info *v)
{
    fdt32_t cells[4];
    for (u32 i = 0; i < v->num_length; i++)
        cells[i] = cpu_to_fdt32(v->num[i]);
    return fdt_setprop(fdt, node, prop, cells, v->num_length * sizeof(fdt32_t));
}

static const char *t8152_dcpext_result;
static int dt_device_set_reserved_mem(int node, const char *name, uint32_t phandle, u64 iova, u64 size);
static int dt_get_or_add_reserved_mem(const char *node_name, const char *compat, bool nomap, u64 paddr, size_t size);

static int dt_reserve_asc_firmware(const char *adt_path, const char *alt, const char *fdt_path,
                                   bool remap, u64 base)
{
    (void)alt; (void)remap; (void)base;
    int n = strstr(adt_path, "dcpext1") ? 1 : 0;
    int dev = fdt_path_offset(dt, fdt_path);
    assert(dev >= 0);
    u32 dev_ph = fdt_get_phandle(dt, dev);
    if (!dev_ph) {
        assert(!fdt_generate_phandle(dt, &dev_ph));
        assert(!fdt_setprop_u32(dt, dev, "phandle", dev_ph));
    }
    for (int i = 0; i < 3; i++) {
        const struct adt_segment_ranges *seg = &mock_segs[n][i];
        char name[64];
        snprintf(name, sizeof(name), "asc-firmware@%lx", seg->phys);
        int mem = dt_get_or_add_reserved_mem(name, "apple,asc-mem", true, seg->phys, seg->size);
        if (mem < 0) return -1;
        u32 mem_ph = fdt_get_phandle(dt, mem);
        if (seg->unk == 0xa && seg->remap == seg->phys)
            assert(!fdt_setprop_empty(dt, mem, "apple,dcp-os-log"));
        else
            assert(!dt_device_set_reserved_mem(mem, name, dev_ph, seg->remap, seg->size));
        dev = fdt_node_offset_by_phandle(dt, dev_ph);
        assert(!fdt_appendprop_u32(dt, dev, "memory-region", mem_ph));
    }
    return 0;
}

static int dt_set_dcp_fw27_clocks(const char *alias, const char *adt_engine)
{
    (void)alias; (void)adt_engine;
    mock_clocks_called++;
    return mock_fail_clocks ? -1 : 0;
}

static int dt_display_transaction(int (*apply)(unsigned int), unsigned int index)
{
    unsigned char backup[sizeof(tree)];
    memcpy(backup, tree, sizeof(tree));
    int ret = apply(index);
    if (ret)
        memcpy(tree, backup, sizeof(tree));
    return ret;
}

''' + funcs + r'''

static void build_tree(void)
{
    fresh();
    int chosen = node_at("/", "chosen");
    (void)chosen;
    int rsv = node_at("/", "reserved-memory");
    assert(!fdt_setprop_u32(tree, rsv, "#address-cells", 2));
    assert(!fdt_setprop_u32(tree, rsv, "#size-cells", 2));
    int aliases = node_at("/", "aliases");
    assert(!fdt_setprop_string(tree, aliases, "disp0", "/display-subsystem"));
    assert(!fdt_setprop_string(tree, aliases, "dcpext0", "/soc/dcp@32ae00000"));
    assert(!fdt_setprop_string(tree, aliases, "dcpext1", "/soc/dcp@502e00000"));

    int disp0 = node_at("/", "display-subsystem");
    assert(!fdt_setprop_u32(tree, disp0, "phandle", 100));
    fdt32_t disp0_iommu[2] = {cpu_to_fdt32(101), 0};
    assert(!fdt_setprop(tree, disp0, "iommus", disp0_iommu, sizeof(disp0_iommu)));

    int soc = node_at("/", "soc");
    (void)soc;
    const char *dnames[2] = {"dcp@32ae00000", "dcp@502e00000"};
    const char *mnames[2] = {"mailbox@316020600", "mailbox@316020700"};
    const char *fdnames[2] = {"iommu@32a340000", "iommu@502340000"};
    const char *pdnames[2] = {"iommu@32a300000", "iommu@502300000"};
    for (int n = 0; n < 2; n++) {
        u32 mb_ph = 200 + n * 10;
        u32 fd_ph = 201 + n * 10;
        u32 pd_ph = 202 + n * 10;
        int mb = node_at("/soc", mnames[n]);
        assert(!fdt_setprop_u32(tree, mb, "phandle", mb_ph));
        assert(!fdt_setprop_string(tree, mb, "status", "disabled"));
        int fd = node_at("/soc", fdnames[n]);
        assert(!fdt_setprop_u32(tree, fd, "phandle", fd_ph));
        assert(!fdt_setprop_string(tree, fd, "status", "disabled"));
        int pd = node_at("/soc", pdnames[n]);
        assert(!fdt_setprop_u32(tree, pd, "phandle", pd_ph));
        assert(!fdt_setprop_string(tree, pd, "status", "disabled"));

        int d = node_at("/soc", dnames[n]);
        assert(!fdt_setprop_string(tree, d, "compatible", "apple,t8152-dcpext"));
        assert(!fdt_setprop_string(tree, d, "status", "disabled"));
        assert(!fdt_setprop_u32(tree, d, "mboxes", mb_ph));
        fdt32_t iommu[2] = {cpu_to_fdt32(fd_ph), cpu_to_fdt32(23)};
        assert(!fdt_setprop(tree, d, "iommus", iommu, sizeof(iommu)));

        char ppath[64];
        snprintf(ppath, sizeof(ppath), "/soc/%s", dnames[n]);
        int pio = node_at(ppath, "piodma");
        fdt32_t piommu[2] = {cpu_to_fdt32(pd_ph), cpu_to_fdt32(16)};
        assert(!fdt_setprop(tree, pio, "iommus", piommu, sizeof(piommu)));
        assert(!fdt_setprop_string(tree, pio, "status", "disabled"));

        int routes = node_at(ppath, "typec-routes");
        (void)routes;
        char rpath[80];
        snprintf(rpath, sizeof(rpath), "%s/typec-routes", ppath);
        int r0 = node_at(rpath, "route@0");
        assert(!fdt_setprop_string(tree, r0, "status", "disabled"));
        int r1 = node_at(rpath, "route@1");
        assert(!fdt_setprop_string(tree, r1, "status", "reserved"));
    }
}

static const char *status_of(const char *path)
{
    int n = fdt_path_offset(tree, path);
    assert(n >= 0);
    return fdt_getprop(tree, n, "status", NULL);
}

static const char *chosen_str(const char *prop)
{
    int c = fdt_path_offset(tree, "/chosen");
    assert(c >= 0);
    return fdt_getprop(tree, c, prop, NULL);
}

int main(void)
{
    /* Case 1: Both dcpext0 (idle dispext streams) and dcpext1 (mapped SID0) succeed, sharing __TEXT. */
    build_tree();
    mock_dcpext0_state = 0;
    mock_psd_state[44] = 0;
    mock_psd_state[45] = 0;
    mock_asc_running[0] = true;
    mock_asc_running[1] = true;
    mock_fw_ver = V27_0;
    mock_disp_stream_state[0][0] = 0; /* idle SID 0 */
    mock_disp_stream_state[0][1] = 0; /* idle SID 16 */
    mock_disp_stream_state[1][0] = 1; /* mapped SID 0 */
    mock_disp_stream_state[1][1] = 0;
    mock_disp_maps_seg1[1][0] = true;
    mock_clocks_called = 0;

    dt_set_t8152_dcpext_handoff();
    assert(!strcmp(chosen_str("aurora,dcpext0-handoff"), "okay"));
    assert(!strcmp(chosen_str("aurora,dcpext1-handoff"), "okay"));
    assert(!strcmp(status_of("/soc/dcp@32ae00000"), "okay"));
    assert(!strcmp(status_of("/soc/dcp@502e00000"), "okay"));
    assert(!strcmp(status_of("/soc/mailbox@316020600"), "okay"));
    assert(!strcmp(status_of("/soc/iommu@32a340000"), "okay"));
    assert(!strcmp(status_of("/soc/iommu@32a300000"), "okay"));
    assert(!strcmp(status_of("/soc/dcp@32ae00000/piodma"), "okay"));
    assert(!strcmp(status_of("/soc/dcp@32ae00000/typec-routes/route@0"), "okay"));
    assert(!strcmp(status_of("/soc/dcp@32ae00000/typec-routes/route@1"), "reserved"));
    assert(mock_clocks_called == 2);
    /* disp0 iommus now has 3 entries: original 101 + dispext0_dart (202) + dispext1_dart (212). */
    int len = 0;
    const fdt32_t *iommus = fdt_getprop(tree, fdt_path_offset(tree, "/display-subsystem"), "iommus", &len);
    assert(iommus && len == 6 * (int)sizeof(fdt32_t));
    assert(fdt32_ld(&iommus[2]) == 202 && fdt32_ld(&iommus[3]) == 0);
    assert(fdt32_ld(&iommus[4]) == 212 && fdt32_ld(&iommus[5]) == 0);
    /* Shared __TEXT has two iommu-addresses tuples (10 u32 cells: phandle + u64 + u64 each). */
    int shared = fdt_path_offset(tree, "/reserved-memory/asc-firmware@10001000000");
    assert(shared >= 0);
    assert(fdt_getprop(tree, shared, "iommu-addresses", &len) && len == 2 * 20);

    /* Case 2: dcpext0 started by aura -> refused, dcpext1 unaffected! */
    build_tree();
    mock_dcpext0_state = 1;
    mock_disp_maps_seg1[1][0] = false;
    mock_disp_stream_state[1][0] = 0;
    dt_set_t8152_dcpext_handoff();
    assert(!strcmp(chosen_str("aurora,dcpext0-handoff"), "started by aura"));
    assert(!strcmp(status_of("/soc/dcp@32ae00000"), "disabled"));
    assert(!strcmp(status_of("/soc/dcp@32ae00000/typec-routes/route@0"), "disabled"));
    assert(!strcmp(chosen_str("aurora,dcpext1-handoff"), "okay"));
    assert(!strcmp(status_of("/soc/dcp@502e00000"), "okay"));

    /* Case 3: PSD off for dcpext0, unwalkable dispext stream for dcpext1 -> both refused cleanly. */
    build_tree();
    mock_dcpext0_state = 0;
    mock_psd_state[44] = 6;
    mock_disp_stream_state[1][0] = -1;
    dt_set_t8152_dcpext_handoff();
    assert(!strcmp(chosen_str("aurora,dcpext0-handoff"), "not powered"));
    assert(!strcmp(chosen_str("aurora,dcpext1-handoff"), "display DART maps outside segments"));
    assert(!strcmp(status_of("/soc/dcp@32ae00000"), "disabled"));
    assert(!strcmp(status_of("/soc/dcp@502e00000"), "disabled"));

    /* Case 4: Partial segment mapping on SID0 and late clock failure rollback cleanly. */
    build_tree();
    mock_psd_state[44] = 0;
    mock_disp_stream_state[0][0] = 1;
    mock_disp_maps_seg1[0][0] = true;
    mock_disp_partial_seg1[0] = true;
    mock_disp_stream_state[1][0] = 0;
    mock_fail_clocks = true;
    dt_set_t8152_dcpext_handoff();
    assert(!strcmp(chosen_str("aurora,dcpext0-handoff"), "display DART maps outside segments"));
    assert(!strcmp(chosen_str("aurora,dcpext1-handoff"), "device tree update failed"));
    assert(!strcmp(status_of("/soc/dcp@32ae00000"), "disabled"));
    assert(!strcmp(status_of("/soc/dcp@502e00000"), "disabled"));
    /* Rollback discarded disp0 iommu append and reserved-memory additions. */
    iommus = fdt_getprop(tree, fdt_path_offset(tree, "/display-subsystem"), "iommus", &len);
    assert(iommus && len == 2 * (int)sizeof(fdt32_t));
    assert(fdt_path_offset(tree, "/reserved-memory/asc-firmware@10001000000") < 0);

    /* Case 5: Disabled disp0 replaced & enabled, /vram accepted, Stage 1 retained heap -> apple,rtkit-running. */
    build_tree();
    assert(!fdt_setprop_string(tree, fdt_path_offset(tree, "/display-subsystem"), "status", "disabled"));
    mock_fail_clocks = false;
    mock_dcpext0_state = 0;
    mock_psd_state[44] = 0;
    mock_psd_state[45] = 0;
    mock_asc_running[0] = true;
    mock_asc_running[1] = true;
    mock_disp_stream_state[0][0] = 1;
    mock_disp_stream_state[0][1] = 0;
    mock_disp_stream_state[1][0] = 0;
    mock_disp_stream_state[1][1] = 0;
    mock_disp_maps_seg1[0][0] = false;
    mock_disp_partial_seg1[0] = false;
    mock_vram_base = 0x10050000000ULL;
    mock_vram_size = 0x1000000ULL;
    dt_t8152_retained_lo = 0x10010000000ULL;
    dt_t8152_retained_hi = 0x10010400000ULL;
    mock_dcp_maps_vram[0] = true;
    mock_disp_maps_vram[0] = true;
    mock_dcp_maps_retained[0] = true;
    mock_dcp_maps_retained[1] = false;
    dt_set_t8152_dcpext_handoff();
    assert(!strcmp(chosen_str("aurora,dcpext0-handoff"), "okay"));
    assert(!strcmp(chosen_str("aurora,dcpext1-handoff"), "okay"));
    assert(!strcmp(status_of("/display-subsystem"), "okay"));
    /* Disabled disp0 dropped stale phandle 101 and now holds only dispext0_dart (202) + dispext1_dart (212). */
    iommus = fdt_getprop(tree, fdt_path_offset(tree, "/display-subsystem"), "iommus", &len);
    assert(iommus && len == 4 * (int)sizeof(fdt32_t));
    assert(fdt32_ld(&iommus[0]) == 202 && fdt32_ld(&iommus[1]) == 0);
    assert(fdt32_ld(&iommus[2]) == 212 && fdt32_ld(&iommus[3]) == 0);
    /* dcpext0 has apple,rtkit-running; untouched dcpext1 does not. */
    assert(fdt_getprop(tree, fdt_path_offset(tree, "/soc/dcp@32ae00000"), "apple,rtkit-running", NULL));
    assert(!fdt_getprop(tree, fdt_path_offset(tree, "/soc/dcp@502e00000"), "apple,rtkit-running", NULL));
    /* /vram framebuffer region published once on disp0. */
    assert(fdt_path_offset(tree, "/reserved-memory/framebuffer@10050000000") >= 0);
    assert(fdt_stringlist_search(tree, fdt_path_offset(tree, "/display-subsystem"),
                                 "memory-region-names", "framebuffer") >= 0);

    puts("T8152_DCPEXT_OK");
    return 0;
}
'''
    run(tmp_path, "t8152_dcpext_handoff", code, "T8152_DCPEXT_OK")


def test_t8152_dcp_handoff_skips_idle_disp0_streams():
    fn = definition(KBOOT, "static int dt_set_t8152_dcp_handoff_one(")
    assert "dart_t8110_stream_state(dart_disp0, dart_disp0_size, streams[n])" in fn
