/* SPDX-License-Identifier: MIT AND GPL-2.0-only */
/*
 * Host test of the G15 GPU setup in kboot_gpu.c (T6030 and T8122), with a synthetic ADT, a
 * simulated bus and real libfdt. run-kboot-gpu-g15.sh copies kboot_gpu.c next to this file and
 * the stand-in utils.h/memory.h from tests/g15_host, so the setup runs unchanged on the host.
 *
 * Usage: kboot-gpu-g15 <scenario>   prints the resulting DT, bus and PMGR traces and the log.
 *        kboot-gpu-g15 list         prints the scenario names.
 * T6030 scenarios also build against an older kboot_gpu.c, so the run script can check that the
 * T6030 results did not change. T8122 scenarios need G15_NEW (this tree) and assert on results;
 * the ones without the stand-in switch also build with G15_T8122_BASE, against an older tree with
 * the T8122 setup, so the run script can check that they did not change either.
 */
#include <assert.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "kboot_gpu.c"
#ifdef G15_FW26
#include "kboot_gpu26.c"
#endif

/* ---------- aura globals and stubs ---------- */

void *adt = (void *)1;
u32 board_id, chip_id;
volatile enum exc_guard_t exc_guard;
volatile int exc_count;
uint64_t ram_base;
u64 boot_flags, mem_size_actual;
size_t mcc_carveout_count;
struct mcc_carveout mcc_carveouts[4];

static char log_buf[1 << 18];
static size_t log_len;

int debug_printf(const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(log_buf + log_len, sizeof(log_buf) - log_len, fmt, ap);
    va_end(ap);
    if (n > 0)
        log_len = min(log_len + n, sizeof(log_buf) - 1);
    return n;
}

static char trace_buf[1 << 16];
static size_t trace_len;
static int pmgr_enables, pmgr_disables, mmio_reads, unguarded_faults;

static void trace(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
static void trace(const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(trace_buf + trace_len, sizeof(trace_buf) - trace_len, fmt, ap);
    va_end(ap);
    if (n > 0)
        trace_len = min(trace_len + n, sizeof(trace_buf) - 1);
}

static u64 ram_min = 0x10000000000, ram_size = 0x1e0000000;
u64 kboot_ram_base(void)
{
    return ram_min;
}
u64 kboot_ram_size(void)
{
    return ram_size;
}
u64 kboot_fb_base(void)
{
    return 0;
}
/* The T6050 setup links against these; no fixture here is a T6050. */
int kboot_fdt_path_exact(const void *fdt, const char *path)
{
    return fdt_path_offset(fdt, path);
}
void aura_sha256(const void *data, size_t size, u8 digest[32])
{
    (void)data;
    (void)size;
    memset(digest, 0, 32);
}
u64 top_of_memory_alloc(size_t size)
{
    (void)size;
    abort();
}
bool heapblock_malloc_fits(size_t size)
{
    (void)size;
    abort();
}
int32_t rust_gpu_initdata_size(uint32_t a, uint32_t b, size_t *c, size_t *d, size_t *e)
{
    (void)a, (void)b, (void)c, (void)d, (void)e;
    return -1;
}
int32_t rust_fill_gpu_initdata(struct initdata_inputs *a, void *b, void *c, void *d)
{
    (void)a, (void)b, (void)c, (void)d;
    return -1;
}

/* PMGR: the GPU power closure. pmgr_off is the state seen by pmgr_adt_power_is_off(). */
static int pmgr_enable_ret, pmgr_off = 1, pmgr_off_after_release = 1;
enum { GFX_GATE = 1, AFR_GATE };
static const u64 gfx_psreg = 0x350000008, afr_psreg = 0x350000010;
static const u32 ps_active = (PMGR_PS_ACTIVE << 4) | PMGR_PS_ACTIVE;
static const u32 ps_auto = BIT(28);
static bool mock_pmgr_gates;
static bool mock_config_lost;
static int mock_pmgr_set_mode_fail;
static u32 gfx_ps, afr_ps;

bool kboot_config_lost(void)
{
    return mock_config_lost;
}

int pmgr_adt_power_enable(const char *path)
{
    trace("pmgr enable %s\n", path);
    pmgr_enables++;
    if (!pmgr_enable_ret) {
        pmgr_off = 0;
        if (mock_pmgr_gates)
            gfx_ps = afr_ps = ps_active;
    }
    return pmgr_enable_ret;
}
int pmgr_adt_power_enable_traced_saved(const char *path, struct pmgr_saved_modes *saved)
{
    (void)saved;
    return pmgr_adt_power_enable(path);
}
void pmgr_restore_modes(struct pmgr_saved_modes *saved)
{
    (void)saved;
}
int pmgr_adt_power_disable(const char *path)
{
    trace("pmgr disable %s\n", path);
    pmgr_disables++;
    return 0;
}
int pmgr_adt_power_disable_recursive(const char *path)
{
    trace("pmgr disable-recursive %s\n", path);
    pmgr_disables++;
    pmgr_off = pmgr_off_after_release;
    if (mock_pmgr_gates)
        gfx_ps = afr_ps = 0;
    return 0;
}
int pmgr_adt_power_is_off(const char *path)
{
    int off = mock_pmgr_gates ? !(gfx_ps || afr_ps) : pmgr_off;
    trace("pmgr is-off %s = %d\n", path, off);
    return off;
}

void host_write32(u64 addr, u32 val)
{
    if (mock_pmgr_gates && addr == afr_psreg) {
        afr_ps = val;
        return;
    }
    trace("write32 0x%lx = 0x%x UNEXPECTED\n", addr, val);
    unguarded_faults++;
}
int pmgr_adt_gate(const char *path, const char *prop, u32 index, struct pmgr_gate *gate)
{
    if (mock_pmgr_gates && !strcmp(path, "/arm-io/sgx") && !strcmp(prop, "clock-gates")) {
        if (index)
            return -1;
        return pmgr_device_gate(0, GFX_GATE, gate);
    }
    trace("pmgr gate %s UNEXPECTED\n", path);
    unguarded_faults++;
    return -1;
}
int pmgr_device_gate(u8 die, u16 id, struct pmgr_gate *gate)
{
    if (mock_pmgr_gates && die == 0) {
        if (id == GFX_GATE) {
            *gate = (struct pmgr_gate){
                .id = id,
                .found = true,
                .name = "GFX",
                .psreg = gfx_psreg,
                .parent = {AFR_GATE},
            };
            return 0;
        }
        if (id == AFR_GATE) {
            *gate = (struct pmgr_gate){.id = id, .found = true, .name = "AFR", .psreg = afr_psreg};
            return 0;
        }
    }
    unguarded_faults++;
    return -1;
}
int pmgr_set_mode(uintptr_t addr, u8 target_mode)
{
    if (mock_pmgr_gates && target_mode == 0 && (addr == gfx_psreg || addr == afr_psreg)) {
        trace("pmgr set-mode 0x%lx = %u\n", addr, target_mode);
        if (mock_pmgr_set_mode_fail)
            return -1;
        if (addr == gfx_psreg)
            gfx_ps = 0;
        else
            afr_ps = 0;
        return 0;
    }
    unguarded_faults++;
    return -1;
}

/* ---------- synthetic ADT ---------- */

struct hprop {
    const char *name;
    u32 len;
    u8 *heap;
};

struct hnode {
    const char *path;
    int nprops;
    struct hprop props[64];
};

static struct hnode hnodes[16];
static int n_hnodes;

static struct hnode *hnode(const char *path)
{
    for (int i = 0; i < n_hnodes; i++)
        if (!strcmp(hnodes[i].path, path))
            return &hnodes[i];
    assert(n_hnodes < (int)ARRAY_SIZE(hnodes));
    hnodes[n_hnodes].path = path;
    return &hnodes[n_hnodes++];
}

static void hset(const char *path, const char *name, const void *data, u32 len)
{
    struct hnode *n = hnode(path);
    struct hprop *p = NULL;
    for (int i = 0; i < n->nprops; i++)
        if (!strcmp(n->props[i].name, name))
            p = &n->props[i];
    if (!p) {
        assert(n->nprops < (int)ARRAY_SIZE(n->props));
        p = &n->props[n->nprops++];
    }
    p->name = name;
    p->len = len;
    p->heap = malloc(len ? len : 1);
    assert(p->heap);
    if (len)
        memcpy(p->heap, data, len);
}

static void hdel(const char *path, const char *name)
{
    struct hnode *n = hnode(path);
    for (int i = 0; i < n->nprops; i++)
        if (!strcmp(n->props[i].name, name)) {
            n->props[i] = n->props[--n->nprops];
            return;
        }
}

static void hset_u32(const char *path, const char *name, u32 v)
{
    hset(path, name, &v, sizeof(v));
}

static void hset_u64(const char *path, const char *name, u64 v)
{
    hset(path, name, &v, sizeof(v));
}

int adt_path_offset(const void *tree, const char *path)
{
    (void)tree;
    for (int i = 0; i < n_hnodes; i++)
        if (!strcmp(hnodes[i].path, path))
            return i + 1;
    return -1;
}

int adt_path_offset_trace(const void *tree, const char *path, int *offsets)
{
    int off = adt_path_offset(tree, path);
    if (off > 0 && offsets) {
        offsets[0] = off;
        offsets[1] = 0;
    }
    return off;
}

const void *adt_getprop(const void *tree, int node, const char *name, u32 *lenp)
{
    (void)tree;
    if (node < 1 || node > n_hnodes)
        return NULL;
    struct hnode *n = &hnodes[node - 1];
    for (int i = 0; i < n->nprops; i++)
        if (!strcmp(n->props[i].name, name)) {
            if (lenp)
                *lenp = n->props[i].len;
            return n->props[i].heap;
        }
    return NULL;
}

/* As adt.c: whether any string of the node's NUL-separated "compatible" list is @compat. */
bool adt_is_compatible(const void *tree, int node, const char *compat)
{
    u32 len;
    const char *list = adt_getprop(tree, node, "compatible", &len);
    for (u32 off = 0; list && off < len; off += strnlen(list + off, len - off) + 1)
        if (!strncmp(list + off, compat, len - off))
            return true;
    return false;
}

int adt_getprop_copy(const void *tree, int node, const char *name, void *out, size_t len)
{
    u32 plen;
    const void *p = adt_getprop(tree, node, name, &plen);
    if (!p || plen != len)
        return -1;
    memcpy(out, p, len);
    return len;
}

int adt_get_reg(const void *tree, int *path, const char *prop, int idx, u64 *addr, u64 *size)
{
    u32 len;
    const u64 *reg = adt_getprop(tree, path[0], prop, &len);
    if (!reg || len < (idx + 1) * 16u)
        return -1;
    if (addr)
        memcpy(addr, &reg[idx * 2], sizeof(*addr));
    if (size)
        memcpy(size, &reg[idx * 2 + 1], sizeof(*size));
    return 0;
}

/* ---------- simulated bus ---------- */

#define DRAM_BASE 0x10000000000UL
#define DRAM_SIZE 0x200000000UL
#define SGX_BASE  0x290000000UL
#define SGX_SIZE  0x1000000UL
#define ASC_BASE  0x292400000UL
#define ASC_SIZE  0x40000UL
#define FW_TEXT   0x101f8000000UL
#define FW_DATA   (FW_TEXT + 0x5c000)
#define FW_VA     0xfffffc0000000000UL
#define LEAK_FUSE 0x3642c81a8UL

static u32 fw_hdr[0x38 / 4];
static char fw_version_str[64] = "RTKit-test";
static u64 fw_text = FW_TEXT; /* where the bus serves the firmware text (header, version) */
static u64 fw_hdr_off = 0x4200; /* the image-info header's place in it */

struct mmio {
    u64 addr;
    u32 val;
    int fault;
};
static struct mmio mmio[16];
static int n_mmio;

static void mmio_set(u64 addr, u32 val, int fault)
{
    for (int i = 0; i < n_mmio; i++)
        if (mmio[i].addr == addr) {
            mmio[i].val = val;
            mmio[i].fault = fault;
            return;
        }
    mmio[n_mmio++] = (struct mmio){addr, val, fault};
}

static u32 bus_fault(u64 addr)
{
    trace("fault 0x%lx%s\n", addr, (exc_guard & GUARD_TYPE_MASK) == GUARD_MARK ? "" : " UNGUARDED");
    if ((exc_guard & GUARD_TYPE_MASK) == GUARD_MARK)
        exc_count++;
    else
        unguarded_faults++;
    return 0xffffffff;
}

u32 host_read32(u64 addr)
{
    if (mock_pmgr_gates && addr == gfx_psreg)
        return gfx_ps;
    if (mock_pmgr_gates && addr == afr_psreg)
        return afr_ps;
    if (addr >= fw_text + fw_hdr_off && addr < fw_text + fw_hdr_off + sizeof(fw_hdr)) {
        trace("read32 fw+0x%lx\n", addr - fw_text);
        return fw_hdr[(addr - fw_text - fw_hdr_off) / 4];
    }
    /* Firmware text outside the header: zeroes, where a scenario serves a 27.2 image */
    if (fw_hdr_off != 0x4200 && addr >= fw_text && addr < fw_text + 0x60000)
        return 0;
    for (int i = 0; i < n_mmio; i++)
        if (mmio[i].addr == addr) {
            trace("read32 0x%lx%s\n", addr, mmio[i].fault ? " (faults)" : "");
            mmio_reads++;
            if (mmio[i].fault)
                return bus_fault(addr);
            return mmio[i].val;
        }
    trace("read32 0x%lx UNMAPPED\n", addr);
    return bus_fault(addr);
}

u8 host_read8(u64 addr)
{
    u64 off = fw_hdr[3];
    if (addr >= fw_text + off && addr < fw_text + off + sizeof(fw_version_str))
        return fw_version_str[addr - fw_text - off];
    trace("read8 0x%lx UNMAPPED\n", addr);
    return bus_fault(addr);
}

void host_sysop(const char *op)
{
    (void)op;
}

/* ---------- fixtures ---------- */

/* The 14.8.3 "g15s build a0" image identity from src/firmware.c */
static const u8 g15s_a0_uuid[16] = {0x0c, 0xbb, 0x17, 0xaf, 0x78, 0x3d, 0x36, 0x7b,
                                    0x9c, 0xed, 0xd5, 0x91, 0x09, 0x44, 0x73, 0x1e};

struct fixture {
    u32 chip;
    const char *compatible;
    const char *optin; /* chosen property set to "1", NULL for none */
    u32 clusters;      /* pstate tables, OPP microvolt cells */
    int mbox_disabled; /* the gpu's mailbox node starts disabled */
    int dt_size;
};

#define U64PAIR(a, b) {(a), (b)}

static void setup_adt(const struct fixture *fx)
{
    n_hnodes = 0;
    memset(hnodes, 0, sizeof(hnodes));

    hset_u32("/arm-io", "chip-revision", 0x11);
    u64 sgx_reg[2] = U64PAIR(SGX_BASE, SGX_SIZE);
    hset("/arm-io/sgx", "reg", sgx_reg, sizeof(sgx_reg));

    /* 5 pstates (off + 4) per table; table 1 repeats table 0 with a zero to back-fill */
    struct perf_state ps[2][5] = {
        {{0, 125}, {338000000, 600}, {618000000, 700}, {796000000, 800}, {1380000000, 1000}},
        {{0, 125}, {338000000, 610}, {618000000, 0}, {796000000, 810}, {1380000000, 1010}},
    };
    hset_u32("/arm-io/sgx", "perf-state-count", 5);
    hset_u32("/arm-io/sgx", "gpu-num-perf-states", 4);
    hset_u32("/arm-io/sgx", "perf-state-table-count", fx->clusters);
    hset("/arm-io/sgx", "perf-states", ps, sizeof(ps[0]) * fx->clusters);
    hset("/arm-io/sgx", "perf-states-sram", ps, sizeof(ps[0]) * fx->clusters);

    static const char *const regions[] = {"gfx-handoff", "gfx-shared-region", "gpu-region",
                                          "gfx-shared-l2-region"};
    static char names[4][2][40];
    for (int i = 0; i < 4; i++) {
        snprintf(names[i][0], sizeof(names[i][0]), "%s-base", regions[i]);
        snprintf(names[i][1], sizeof(names[i][1]), "%s-size", regions[i]);
        hset_u64("/arm-io/sgx", names[i][0], 0x101f0000000UL + i * 0x1000000UL);
        hset_u64("/arm-io/sgx", names[i][1], 0x4000UL << i);
    }

    u64 asc_reg[2] = U64PAIR(ASC_BASE, ASC_SIZE);
    hset("/arm-io/gfx-asc", "reg", asc_reg, sizeof(asc_reg));
    hset("/arm-io/gfx-asc", "segment-names", "__TEXT;__DATA", sizeof("__TEXT;__DATA"));
    struct adt_segment_ranges seg[2] = {
        {FW_TEXT, FW_VA, FW_TEXT, 0x5c000, 1},
        {FW_DATA, FW_VA + 0x5c000, FW_DATA, 0x114000, 0},
    };
    hset("/arm-io/gfx-asc", "segment-ranges", seg, sizeof(seg));
    hset("/arm-io/gfx-asc/iop-gfx-nub", "segment-ranges", seg, sizeof(seg));
    hset_u32("/arm-io/gfx-asc/iop-gfx-nub", "pre-loaded", 1);

    hset_u64("/chosen", "dram-base", DRAM_BASE);
    hset_u64("/chosen", "dram-size", DRAM_SIZE);
}

static void setup_bus(const struct fixture *fx)
{
    n_mmio = 0;
    memset(fw_hdr, 0, sizeof(fw_hdr));
    fw_hdr[0] = 0x14000011;
    fw_hdr[1] = 0x64697575;
    fw_hdr[2] = 5;
    fw_hdr[3] = 0x4800;
    memcpy(&fw_hdr[5], g15s_a0_uuid, sizeof(g15s_a0_uuid));
    fw_hdr[11] = 0x58e88;
    fw_hdr[12] = 0x1e8;
    fw_hdr[13] = 0x5c000;

    if (fx->chip == T6030) {
        mmio_set(SGX_BASE + 0xd04000, 0x07031100, 0);
        mmio_set(SGX_BASE + 0xe01500, 0x000ffbff, 0); /* 9 + 10 cores */
        mmio_set(SGX_BASE + 0xe01504, 0, 0);
        mmio_set(SGX_BASE + 0xe01508, 0, 0);
        mmio_set(LEAK_FUSE, 0x12345678, 0);
    } else {
        mmio_set(SGX_BASE + 0xd04000, 0x07022000, 0);
        mmio_set(SGX_BASE + 0xd04010, 0x0001010a, 0); /* 1 die, 1 cluster, 10 cores */
        mmio_set(SGX_BASE + 0xd04014, 0x00040404, 0); /* further topology counts */
        mmio_set(SGX_BASE + 0xe01500, 0x000000ff, 0); /* 8 active cores */
        mmio_set(SGX_BASE + 0xe01504, 0, 0);
        mmio_set(SGX_BASE + 0xe01508, 0, 0);
    }

    ram_base = DRAM_BASE;
    mem_size_actual = DRAM_SIZE;
    mcc_carveout_count = 1;
    mcc_carveouts[0].base = 0x101fc000000UL;
    mcc_carveouts[0].size = 0x100000;
}

#define CHK(x) assert((x) >= 0)

static void add_resv(void *dt, int resv, const char *name, u32 phandle)
{
    int n = fdt_add_subnode(dt, resv, name);
    CHK(n);
    fdt64_t reg[2] = {0, 0};
    CHK(fdt_setprop(dt, n, "reg", reg, sizeof(reg)));
    CHK(fdt_setprop_string(dt, n, "status", "disabled"));
    CHK(fdt_setprop_u32(dt, n, "phandle", phandle));
}

static void setup_dt(void *dt, const struct fixture *fx)
{
    CHK(fdt_create_empty_tree(dt, fx->dt_size));
    CHK(fdt_setprop_u32(dt, 0, "#address-cells", 2));
    CHK(fdt_setprop_u32(dt, 0, "#size-cells", 2));

    int aliases = fdt_add_subnode(dt, 0, "aliases");
    CHK(aliases);
    CHK(fdt_setprop_string(dt, aliases, "gpu", "/soc/gpu@292400000"));

    int chosen = fdt_add_subnode(dt, 0, "chosen");
    CHK(chosen);
    CHK(fdt_setprop_string(dt, chosen, "bootargs", "quiet"));
    if (fx->optin)
        CHK(fdt_setprop_string(dt, chosen, fx->optin, "1"));

    int resv = fdt_add_subnode(dt, 0, "reserved-memory");
    CHK(resv);
    CHK(fdt_setprop_u32(dt, resv, "#address-cells", 2));
    CHK(fdt_setprop_u32(dt, resv, "#size-cells", 2));
    CHK(fdt_setprop_empty(dt, resv, "ranges"));
    /* fdt_add_subnode() inserts at the head: add in reverse */
    add_resv(dt, resv, "globals", 16);
    add_resv(dt, resv, "hw-cal-b", 15);
    add_resv(dt, resv, "hw-cal-a", 14);
    add_resv(dt, resv, "uat-pagetables-l2", 13);
    add_resv(dt, resv, "uat-ttbs", 12);
    add_resv(dt, resv, "uat-pagetables", 11);
    add_resv(dt, resv, "uat-handoff", 10);

    int opp = fdt_add_subnode(dt, 0, "opp-table-gpu");
    CHK(opp);
    CHK(fdt_setprop_u32(dt, opp, "phandle", 30));
    for (int i = 1; i >= 0; i--) {
        char name[8];
        snprintf(name, sizeof(name), "opp%02d", i);
        int o = fdt_add_subnode(dt, opp, name);
        CHK(o);
        fdt32_t uv[2] = {cpu_to_fdt32(400000), cpu_to_fdt32(400000)};
        CHK(fdt_setprop_u64(dt, o, "opp-hz", 0));
        CHK(fdt_setprop(dt, o, "opp-microvolt", uv, sizeof(fdt32_t) * fx->clusters));
        CHK(fdt_setprop_u32(dt, o, "opp-microwatt", 0));
    }

    int soc = fdt_add_subnode(dt, 0, "soc");
    CHK(soc);
    CHK(fdt_setprop_u32(dt, soc, "#address-cells", 2));
    CHK(fdt_setprop_u32(dt, soc, "#size-cells", 2));
    CHK(fdt_setprop_empty(dt, soc, "ranges"));

    int mbox = fdt_add_subnode(dt, soc, "mbox@292408000");
    CHK(mbox);
    CHK(fdt_setprop_string(dt, mbox, "compatible", "apple,asc-mailbox-v4"));
    CHK(fdt_setprop_u32(dt, mbox, "phandle", 20));
    if (fx->mbox_disabled)
        CHK(fdt_setprop_string(dt, mbox, "status", "disabled"));

    int gpu = fdt_add_subnode(dt, soc, "gpu@292400000");
    CHK(gpu);
    CHK(fdt_setprop_string(dt, gpu, "compatible", fx->compatible));
    fdt64_t reg[4] = {cpu_to_fdt64(ASC_BASE), cpu_to_fdt64(ASC_SIZE), cpu_to_fdt64(SGX_BASE),
                      cpu_to_fdt64(SGX_SIZE)};
    CHK(fdt_setprop(dt, gpu, "reg", reg, sizeof(reg)));
    CHK(fdt_setprop(dt, gpu, "reg-names", "asc\0sgx", sizeof("asc\0sgx")));
    CHK(fdt_setprop_u32(dt, gpu, "mboxes", 20));
    fdt32_t mr[6] = {cpu_to_fdt32(12), cpu_to_fdt32(11), cpu_to_fdt32(10),
                     cpu_to_fdt32(14), cpu_to_fdt32(15), cpu_to_fdt32(16)};
    CHK(fdt_setprop(dt, gpu, "memory-region", mr, sizeof(mr)));
    static const char mrn[] = "ttbs\0pagetables\0handoff\0hw-cal-a\0hw-cal-b\0globals";
    CHK(fdt_setprop(dt, gpu, "memory-region-names", mrn, sizeof(mrn)));
    fdt32_t zero3[3] = {0, 0, 0};
    CHK(fdt_setprop(dt, gpu, "apple,firmware-abi", zero3, sizeof(zero3)));
    CHK(fdt_setprop(dt, gpu, "apple,firmware-version", zero3, sizeof(zero3)));
    CHK(fdt_setprop(dt, gpu, "apple,firmware-compat", zero3, sizeof(zero3)));
    CHK(fdt_setprop_u32(dt, gpu, "operating-points-v2", 30));
    fdt32_t one[2] = {cpu_to_fdt32(0x3f800000), cpu_to_fdt32(0x3f800000)};
    CHK(fdt_setprop(dt, gpu, "apple,core-leak-coef", one, sizeof(fdt32_t) * fx->clusters));
    CHK(fdt_setprop(dt, gpu, "apple,sram-leak-coef", zero3, sizeof(fdt32_t) * fx->clusters));
    CHK(fdt_setprop_string(dt, gpu, "status", "disabled"));
}

/* ---------- output ---------- */

static void dump_node_to(FILE *out, const void *dt, int node, int depth)
{
    int prop;
    fprintf(out, "%*s%s {\n", depth * 2, "", depth ? fdt_get_name(dt, node, NULL) : "/");
    fdt_for_each_property_offset(prop, dt, node)
    {
        const char *name;
        int len;
        const u8 *v = fdt_getprop_by_offset(dt, prop, &name, &len);
        fprintf(out, "%*s%s =", depth * 2 + 2, "", name);
        for (int i = 0; i < len; i++)
            fprintf(out, " %02x", v[i]);
        fprintf(out, ";\n");
    }
    int child;
    fdt_for_each_subnode(child, dt, node) dump_node_to(out, dt, child, depth + 1);
    fprintf(out, "%*s}\n", depth * 2, "");
}

/* The dump of the subtree at `path`, in a malloc()ed string */
static char *dump_path(const void *dt, const char *path)
{
    char *buf = NULL;
    size_t size = 0;
    FILE *out = open_memstream(&buf, &size);
    assert(out);
    int node = fdt_path_offset(dt, path);
    assert(node >= 0);
    dump_node_to(out, dt, node, 0);
    fclose(out);
    return buf;
}

static void report(const void *dt)
{
    fprintf(stdout, "== dt\n");
    dump_node_to(stdout, dt, 0, 0);
    fprintf(stdout, "== trace\n%s", trace_buf);
    fprintf(stdout, "== log\n%s", log_buf);
}

/* ---------- helpers for assertions ---------- */

static const char *status_of(const void *dt, const char *path)
{
    int n = fdt_path_offset(dt, path);
    assert(n >= 0);
    const char *s = fdt_getprop(dt, n, "status", NULL);
    return s ? s : "(none)";
}

static int prop_len(const void *dt, const char *path, const char *name)
{
    int n = fdt_path_offset(dt, path), len = -1;
    assert(n >= 0);
    return fdt_getprop(dt, n, name, &len) ? len : -1;
}

static int log_has(const char *s)
{
    return strstr(log_buf, s) != NULL;
}

static void expect_gpu_off(const void *dt)
{
    assert(!strcmp(status_of(dt, "/soc/gpu@292400000"), "disabled"));
    static const char *const uat[] = {"uat-handoff", "uat-pagetables", "uat-ttbs",
                                      "uat-pagetables-l2"};
    for (int i = 0; i < 4; i++) {
        char p[64];
        snprintf(p, sizeof(p), "/reserved-memory/%s", uat[i]);
        assert(!strcmp(status_of(dt, p), "disabled"));
    }
    assert(prop_len(dt, "/soc/gpu@292400000", "apple,m3-handoff-version") < 0);
    assert(unguarded_faults == 0);
}

/* ---------- scenarios ---------- */

static const struct fixture t6030_fx = {T6030, "apple,agx-t6030", "aurora,t6030-gpu", 2, 0, 65536};
#if defined(G15_NEW) || defined(G15_T8122_BASE)
static const struct fixture t8122_fx = {T8122, "apple,agx-t8122", "aurora,t8122-gpu", 1, 1, 65536};
#endif

static struct fixture fx;
static u8 dtbuf[1 << 17];

static void prepare(const struct fixture *f)
{
    fx = *f;
    chip_id = fx.chip;
    log_len = trace_len = 0;
    log_buf[0] = trace_buf[0] = 0;
    pmgr_enables = pmgr_disables = mmio_reads = unguarded_faults = 0;
    pmgr_enable_ret = 0;
    pmgr_off = pmgr_off_after_release = 1;
    mock_pmgr_gates = false;
    mock_config_lost = false;
    gfx_ps = afr_ps = 0;
    exc_guard = GUARD_OFF;
    exc_count = 0;
    os_firmware = fw_versions[V14_7];
    fw_text = FW_TEXT;
    fw_hdr_off = 0x4200;
    ram_min = 0x10000000000;
    ram_size = 0x1e0000000;
    setup_adt(&fx);
    setup_bus(&fx);
    setup_dt(dtbuf, &fx);
}

static int run(void)
{
    return dt_set_gpu(dtbuf);
}

#ifdef G15_NEW
static const char g18g_profile[] = "aurora,g18g-gpu-firmware-profile";

/* A missing SGX must bypass dispatch, including the G17C compatible check
 * and the T8152 firmware admission path. The later block pass owns status
 * withdrawal. Neither dispatch nor a skipped handoff may lose reservations. */
static void gpu_absent_sgx(void)
{
    static const struct {
        u32 chip;
        const char *compatible;
    } chips[] = {
        {T8103, "apple,agx-t8103"}, {T8112, "apple,agx-t8112"}, {T6000, "apple,agx-t6000"},
        {T6001, "apple,agx-t6001"}, {T6002, "apple,agx-t6002"}, {T6020, "apple,agx-t6020"},
        {T6021, "apple,agx-t6021"}, {T6022, "apple,agx-t6022"}, {T6030, "apple,agx-t6030"},
        {T6031, "apple,agx-t6031"}, {T8122, "apple,agx-t8122"}, {T8132, "apple,agx-t8132"},
        {T6040, "apple,agx-t6040"}, {T6041, "apple,agx-t6041"}, {T8140, "apple,agx-t8140"},
        {T8142, "apple,agx-t8142"}, {T6050, "apple,agx-g17s"},  {T6050, "apple,agx-g17c"},
        {T6050, "apple,agx-g17d"},  {T8152, "apple,agx-t8152"},
    };
    for (size_t i = 0; i < ARRAY_SIZE(chips); i++) {
        struct fixture f = {chips[i].chip, chips[i].compatible, NULL, 1, 1, 65536};
        prepare(&f);
        os_firmware = fw_versions[V27_2];
        hnode("/arm-io/sgx")->path = "/arm-io/sgx-spare";
        hnode("/arm-io/gfx-asc")->path = "/arm-io/unused";
        hnode("/arm-io/gfx-asc/iop-gfx-nub")->path = "/arm-io/unused/nub";
        assert(adt_path_offset(adt, "/arm-io/sgx") < 0);
        if (chip_id == T8152)
            CHK(fdt_setprop_string(dtbuf, fdt_path_offset(dtbuf, "/chosen"), g18g_profile, "old"));
        bool dual = chip_id == T6050 || chip_id == T8140 || chip_id == T8142 || chip_id == T8152;
        CHK(fdt_setprop_u32(dtbuf, fdt_path_offset(dtbuf, "/soc/mbox@292408000"), "#mbox-cells",
                            0));
        if (dual) {
            int second = fdt_add_subnode(dtbuf, fdt_path_offset(dtbuf, "/soc"), "mbox@2");
            CHK(second);
            CHK(fdt_setprop_u32(dtbuf, second, "phandle", 21));
            CHK(fdt_setprop_u32(dtbuf, second, "#mbox-cells", 0));
            CHK(fdt_setprop_string(dtbuf, second, "status", "disabled"));
            CHK(fdt_appendprop_u32(dtbuf, fdt_path_offset(dtbuf, "gpu"), "mboxes", 21));
        }
        CHK(fdt_add_mem_rsv(dtbuf, FW_TEXT, 0x4000));
        const char *path = "/reserved-memory/uat-ttbs";
        int region = fdt_path_offset(dtbuf, path);
        fdt64_t reg[] = {cpu_to_fdt64(FW_DATA), cpu_to_fdt64(0x4000)};
        CHK(fdt_setprop(dtbuf, region, "reg", reg, sizeof(reg)));
        CHK(fdt_setprop_string(dtbuf, region, "status", "okay"));

        assert(!run());
        assert(!pmgr_enables && !pmgr_disables && !mmio_reads && !unguarded_faults && !trace_len);
        assert(!strcmp(status_of(dtbuf, "/soc/mbox@292408000"), "disabled"));
        if (dual)
            assert(!strcmp(status_of(dtbuf, "/soc/mbox@2"), "disabled"));
        assert(!strcmp(status_of(dtbuf, "/soc/gpu@292400000"), "disabled"));
        assert(prop_len(dtbuf, "/chosen", g18g_profile) < 0);
        uint64_t base, size;
        assert(!fdt_get_mem_rsv(dtbuf, 0, &base, &size) && base == FW_TEXT && size == 0x4000);
        assert(!strcmp(status_of(dtbuf, path), "okay"));
        assert(prop_len(dtbuf, path, "reg") == sizeof(reg));
        region = fdt_path_offset(dtbuf, path);
        assert(!memcmp(fdt_getprop(dtbuf, region, "reg", NULL), reg, sizeof(reg)));
    }
}

/* A remaining firmware segment list cannot be dropped with the SGX node.
 * One copy on the ASC or a nub suffices, even when the other copy is absent. */
static void gpu_absent_sgx_firmware(void)
{
    static const char *const paths[] = {
        "/arm-io/gfx-asc",  "/arm-io/gfx-asc/iop-gfx-nub",   "/arm-io/gfx-asc/iop-gfx-nub0",
        "/arm-io/gfx1-asc", "/arm-io/gfx1-asc/iop-gfx1-nub",
    };
    struct adt_segment_ranges seg = {FW_TEXT, FW_VA, FW_TEXT, 0x4000, 0};
    for (size_t i = 0; i < ARRAY_SIZE(paths); i++) {
        prepare(&t8122_fx);
        chip_id = i == 0 ? T8122 : i == 3 ? T6050 : T8152;
        hnode("/arm-io/sgx")->path = "/arm-io/sgx-spare";
        hdel(paths[0], "segment-ranges");
        hdel(paths[1], "segment-ranges");
        hdel(paths[1], "pre-loaded");
        hset(paths[i], "segment-ranges", &seg, sizeof(seg));
        CHK(fdt_add_mem_rsv(dtbuf, FW_DATA, 0x4000));
        if (chip_id == T8152)
            CHK(fdt_setprop_string(dtbuf, fdt_path_offset(dtbuf, "/chosen"), g18g_profile, "old"));
        assert(run() < 0);
        assert(prop_len(dtbuf, "/chosen", g18g_profile) < 0);
        uint64_t base, size;
        assert(!fdt_get_mem_rsv(dtbuf, 0, &base, &size) && base == FW_DATA && size == 0x4000);
        hdel(paths[i], "segment-ranges");
        hset_u32(paths[i], "pre-loaded", 1);
        assert(run() < 0);
        hset(paths[i], "pre-loaded", "", 1);
        assert(run() < 0);
        hset_u32(paths[i], "pre-loaded", 0);
        assert(!run());
        hnode("/arm-io")->path = "/other-bus";
        assert(run() < 0);
        assert(!pmgr_enables && !pmgr_disables && !mmio_reads && !unguarded_faults && !trace_len);
        assert(!strcmp(status_of(dtbuf, "/soc/mbox@292408000"), "disabled"));
        expect_gpu_off(dtbuf);
    }
}
#endif

/* T6030: results must match the pre-refactor setup. */
static void t6030_dry(void)
{
    struct fixture f = t6030_fx;
    f.optin = NULL;
    prepare(&f);
    run();
}
static void t6030_armed(void)
{
    prepare(&t6030_fx);
    run();
}
static void t6030_fw_reserved(void)
{
    prepare(&t6030_fx);
    assert(fdt_add_mem_rsv(dtbuf, FW_TEXT, 0x4000) == 0);
    run();
    assert(log_has("overlaps /memreserve/"));
    int gpu = fdt_path_offset(dtbuf, "gpu");
    assert(gpu >= 0 && fdt_stringlist_search(dtbuf, gpu, "memory-region-names", "fw-text") < 0);
}
static void t6030_unknown_fw(void)
{
    prepare(&t6030_fx);
    fw_hdr[5] ^= 1;
    run();
#ifdef G15_NEW
    assert(!strcmp(status_of(dtbuf, "/soc/gpu@292400000"), "disabled"));
    assert(prop_len(dtbuf, "/reserved-memory/uat-ttbs", "no-map") == 0);
    assert(prop_len(dtbuf, "/reserved-memory/asc-firmware@101f8000000", "no-map") == 0);
    assert(!pmgr_enables && !pmgr_disables);
#endif
}
static void t6030_wrong_id(void)
{
    prepare(&t6030_fx);
    mmio_set(SGX_BASE + 0xd04000, 0x07021100, 0);
    run();
}
static void t6030_core_mask(void)
{
    prepare(&t6030_fx);
    mmio_set(SGX_BASE + 0xe01504, 0x10, 0);
    run();
}
static void t6030_fuse_fault(void)
{
    prepare(&t6030_fx);
    mmio_set(LEAK_FUSE, 0, 1);
    run();
}
static void t6030_id_fault(void)
{
    prepare(&t6030_fx);
    mmio_set(SGX_BASE + 0xd04000, 0, 1);
    run();
}
static void t6030_region_in_ram(void)
{
    prepare(&t6030_fx);
    hset_u64("/arm-io/sgx", "gpu-region-base", ram_min + 0x100000);
    run();
}
static void t6030_nub_mismatch(void)
{
    prepare(&t6030_fx);
    hset_u32("/arm-io/gfx-asc/iop-gfx-nub", "pre-loaded", 0);
    run();
}
static void t6030_dt_sgx_mismatch(void)
{
    prepare(&t6030_fx);
    u64 sgx_reg[2] = U64PAIR(SGX_BASE + 0x10000, SGX_SIZE);
    hset("/arm-io/sgx", "reg", sgx_reg, sizeof(sgx_reg));
    run();
}
static void t6030_bad_pstate(void)
{
    prepare(&t6030_fx);
    hset_u32("/arm-io/sgx", "gpu-num-perf-states", 5);
    run();
}
static void t6030_no_table_count(void)
{
    prepare(&t6030_fx);
    hdel("/arm-io/sgx", "perf-state-table-count");
    run();
}
static void t6030_power_fail(void)
{
    prepare(&t6030_fx);
    pmgr_enable_ret = -1;
    run();
}
static void t6030_small_dt(void)
{
    prepare(&t6030_fx);
    /* Leave a little room, so the OPP rebuild runs out of space part way */
    fdt_pack(dtbuf);
    CHK(fdt_open_into(dtbuf, dtbuf, fdt_totalsize(dtbuf) + 0x200));
    run();
}
static void t6030_tiny_dt(void)
{
    prepare(&t6030_fx);
    /* Too little room to rebuild the OPP table */
    fdt_pack(dtbuf);
    CHK(fdt_open_into(dtbuf, dtbuf, fdt_totalsize(dtbuf) + 0x40));
    run();
}
static void t6030_no_alias(void)
{
    prepare(&t6030_fx);
    fdt_delprop(dtbuf, fdt_path_offset(dtbuf, "/aliases"), "gpu");
    run();
}
static void t6030_wrong_compat(void)
{
    struct fixture f = t6030_fx;
    f.compatible = "apple,agx-t6031";
    prepare(&f);
    run();
}

/*
 * T6030 with the T8122 stand-in switch set too: the same log, bus and PMGR traces and GPU, OPP and
 * reserved-memory nodes as without it (and, through the run script, as an older tree).
 */
static void t6030_standin_switch(void)
{
    prepare(&t6030_fx);
    run();
    static char log0[sizeof(log_buf)], trace0[sizeof(trace_buf)];
    memcpy(log0, log_buf, sizeof(log_buf));
    memcpy(trace0, trace_buf, sizeof(trace_buf));
    static const char *const paths[] = {"/soc", "/opp-table-gpu", "/reserved-memory"};
    char *nodes0[3];
    for (int i = 0; i < 3; i++)
        nodes0[i] = dump_path(dtbuf, paths[i]);

    prepare(&t6030_fx);
    CHK(fdt_setprop_string(dtbuf, fdt_path_offset(dtbuf, "/chosen"),
                           "aurora,t8122-gpu-power-standin", "1"));
    run();
    assert(!strcmp(log0, log_buf) && !strcmp(trace0, trace_buf));
    for (int i = 0; i < 3; i++) {
        char *nodes = dump_path(dtbuf, paths[i]);
        assert(!strcmp(nodes0[i], nodes));
        free(nodes);
        free(nodes0[i]);
    }
    assert(!strcmp(status_of(dtbuf, "/soc/gpu@292400000"), "okay"));
}

#if defined(G15_NEW) || defined(G15_T8122_BASE)
/*
 * T8122 without the stand-in switch. The setup must refuse before any GPU access: the G15G image,
 * leakage fuse and power model are not known. These also build against an older tree with the
 * T8122 setup (G15_T8122_BASE), and their results must not have changed.
 */
/*
 * The only bus access of a default T8122 boot: the guarded leakage fuse read, made on every T8122.
 * No fuse words are mapped in these fixtures, so it faults, is caught, and nothing is exported.
 */
static void expect_only_fuse_read(void)
{
    assert(!pmgr_enables && !mmio_reads && !unguarded_faults);
    assert(strstr(trace_buf, "read32 0x2e42c8128 UNMAPPED\n"));
    for (const char *l = trace_buf; *l;) {
        const char *end = strchr(l, '\n');
        assert(end && memmem(l, end - l, "0x2e42c812", 10));
        l = end + 1;
    }
    assert(log_has("FDT: GPU: T8122 leakage fuse: the read faulted; nothing exported\n"));
}

static void t8122_default(void)
{
    struct fixture f = t8122_fx;
    f.optin = NULL;
    prepare(&f);
    static u8 before[sizeof(dtbuf)];
    memcpy(before, dtbuf, sizeof(dtbuf));
    run();
    assert(!memcmp(before, dtbuf, sizeof(dtbuf)));
    expect_only_fuse_read();
}

static void t8122_armed_refuses(void)
{
    prepare(&t8122_fx);
    run();
    expect_gpu_off(dtbuf);
    assert(!strcmp(status_of(dtbuf, "/soc/mbox@292408000"), "disabled"));
    assert(!pmgr_enables && !mmio_reads);
    assert(log_has("FW: GFX: image uuid"));
    assert(log_has("T8122 GPU setup failed"));
}

/*
 * A 10-core J613 (M3 Air, 16 GB): its ADT pstates, power-management values, UAT regions, firmware
 * segments and G15G firmware image, and its powered identity, with `core_mask` 0x3ff (10 cores) or
 * 0x37e (8 cores). Armed with chosen.aurora,t8122-gpu=1, plus the stand-in switch if `standin`.
 */
static const u8 g15g_c0_uuid[16] = {0xdf, 0x69, 0x7f, 0x05, 0xf6, 0xb5, 0x33, 0xef,
                                    0xa1, 0x37, 0x61, 0xc4, 0xa7, 0x3d, 0x66, 0x6a};

static const struct {
    const char *name;
    u32 val;
} j613_power[] = {
    {"gpu-perf-base-pstate", 0x00000001},
    {"gpu-avg-power-filter-tc-ms", 0x00000028},
    {"gpu-avg-power-ki-only", 0x428c0000},
    {"gpu-avg-power-kp", 0x3ff9999a},
    {"gpu-avg-power-min-duty-cycle", 0x0000001e},
    {"gpu-avg-power-target-filter-tc", 0x00000001},
    {"gpu-fast-die0-integral-gain", 0x43e10000},
    {"gpu-fast-die0-proportional-gain", 0x42080000},
    {"gpu-perf-boost-ce-step", 0x00000032},
    {"gpu-perf-boost-min-util", 0x0000005a},
    {"gpu-perf-filter-drop-threshold", 0x00000000},
    {"gpu-perf-filter-time-constant", 0x00000005},
    {"gpu-perf-filter-time-constant2", 0x000000c8},
    {"gpu-perf-integral-gain", 0x3f4c28f6},
    {"gpu-perf-integral-gain2", 0x3f4c28f6},
    {"gpu-perf-integral-min-clamp", 0x00000000},
    {"gpu-perf-proportional-gain", 0x40accccd},
    {"gpu-perf-proportional-gain2", 0x40accccd},
    {"gpu-perf-tgt-utilization", 0x00000055},
    {"gpu-power-sample-period", 0x00000008},
    {"gpu-ppm-filter-time-constant-ms", 0x00000064},
    {"gpu-ppm-ki", 0x42c23333},
    {"gpu-ppm-kp", 0x4039999a},
    {"gpu-pwr-filter-time-constant", 0x00000139},
    {"gpu-pwr-integral-gain", 0x3ca59586},
    {"gpu-pwr-integral-min-clamp", 0x00000000},
    {"gpu-pwr-min-duty-cycle", 0x0000001e},
    {"gpu-pwr-proportional-gain", 0x40a90fdb},
    {"gpu-pwr-sample-period-aic-clks", 0x00030d40},
    {"gpu-se-engagement-criteria", 0x00000258},
    {"gpu-se-filter-time-constant", 0x00000009},
    {"gpu-se-filter-time-constant-1", 0x00000003},
    {"gpu-se-inactive-threshold", 0x000009c4},
    {"gpu-se-ki", 0xc2480000},
    {"gpu-se-ki-1", 0xc2c80000},
    {"gpu-se-kp", 0xc0a00000},
    {"gpu-se-kp-1", 0xc1200000},
    {"gpu-se-reset-criteria", 0x00000032},
    {"gpu-se-tgt", 0x00000578},
    {"gpu-fast-die0-sensor-mask", 0x00000002},
};

#define J613_FW_TEXT 0x1000084c000UL
#define J613_FW_DATA 0x10001888000UL

static void prepare_j613_setup(u32 core_mask, int standin)
{
    prepare(&t8122_fx);
    static const char compat[] = "apple,j613\0apple,t8122";
    CHK(fdt_setprop(dtbuf, 0, "compatible", compat, sizeof(compat)));
    mmio_set(T8122_LEAK_FUSE_WORD0, 0xa0000000, 0);
    mmio_set(T8122_LEAK_FUSE_WORD1, 0x000aaaaa, 0);

    hset_u32("/arm-io", "chip-revision", 0x20);
    static const struct perf_state ps[14] = {
        {0, 125},          {338000000, 630},  {618000000, 690},  {796000000, 720},
        {836000000, 760},  {928000000, 760},  {952000000, 810},  {1056000000, 810},
        {1053000000, 870}, {1170000000, 870}, {1152000000, 910}, {1278000000, 910},
        {1204000000, 935}, {1338000000, 935},
    };
    static const struct perf_state sram[14] = {
        {0, 790},          {338000000, 790},  {618000000, 790},  {796000000, 790},
        {836000000, 790},  {928000000, 790},  {952000000, 810},  {1056000000, 810},
        {1053000000, 870}, {1170000000, 870}, {1152000000, 910}, {1278000000, 910},
        {1204000000, 935}, {1338000000, 935},
    };
    hset_u32("/arm-io/sgx", "perf-state-count", 14);
    hset_u32("/arm-io/sgx", "gpu-num-perf-states", 13);
    hset_u32("/arm-io/sgx", "perf-state-table-count", 1);
    hset("/arm-io/sgx", "perf-states", ps, sizeof(ps));
    hset("/arm-io/sgx", "perf-states-sram", sram, sizeof(sram));
    hset_u64("/arm-io/sgx", "gfx-handoff-base", 0x103fff70000UL);
    hset_u64("/arm-io/sgx", "gfx-handoff-size", 0x4000);
    hset_u64("/arm-io/sgx", "gfx-shared-region-base", 0x103fff78000UL);
    hset_u64("/arm-io/sgx", "gfx-shared-region-size", 0x40000);
    hset_u64("/arm-io/sgx", "gpu-region-base", 0x103fffb8000UL);
    hset_u64("/arm-io/sgx", "gpu-region-size", 0x4000);
    hset_u64("/arm-io/sgx", "gfx-shared-l2-region-base", 0x103fff74000UL);
    hset_u64("/arm-io/sgx", "gfx-shared-l2-region-size", 0x4000);
    for (size_t i = 0; i < ARRAY_SIZE(j613_power); i++)
        hset_u32("/arm-io/sgx", j613_power[i].name, j613_power[i].val);

    struct adt_segment_ranges seg[2] = {
        {J613_FW_TEXT, FW_VA, J613_FW_TEXT, 0x64000, 1},
        {J613_FW_DATA, FW_VA + 0x64000, J613_FW_DATA, 0xb0000, 0},
    };
    hset("/arm-io/gfx-asc", "segment-ranges", seg, sizeof(seg));
    hset("/arm-io/gfx-asc/iop-gfx-nub", "segment-ranges", seg, sizeof(seg));
    hset_u64("/chosen", "dram-base", DRAM_BASE);
    hset_u64("/chosen", "dram-size", 0x400000000UL);
    ram_base = DRAM_BASE;
    mem_size_actual = 0x400000000UL;
    ram_min = 0x10001f74000UL;
    ram_size = 0x3dc4ac000UL;

    fw_text = J613_FW_TEXT;
    memcpy(&fw_hdr[5], g15g_c0_uuid, sizeof(g15g_c0_uuid));
    fw_hdr[11] = 0x5d54a;
    fw_hdr[12] = 0x1e8;
    fw_hdr[13] = 0x64000;

    mmio_set(SGX_BASE + 0xd04010, 0x0011010a, 0);
    mmio_set(SGX_BASE + 0xe01500, core_mask, 0);

    /* The T8122 DT's four memory regions, and no leakage placeholders */
    int gpu = fdt_path_offset(dtbuf, "/soc/gpu@292400000");
    fdt32_t mr[4] = {cpu_to_fdt32(12), cpu_to_fdt32(11), cpu_to_fdt32(10), cpu_to_fdt32(13)};
    CHK(fdt_setprop(dtbuf, gpu, "memory-region", mr, sizeof(mr)));
    static const char mrn[] = "ttbs\0pagetables\0handoff\0pagetables-l2";
    CHK(fdt_setprop(dtbuf, gpu, "memory-region-names", mrn, sizeof(mrn)));
    CHK(fdt_delprop(dtbuf, gpu, "apple,core-leak-coef"));
    CHK(fdt_delprop(dtbuf, gpu, "apple,sram-leak-coef"));
    if (standin)
        CHK(fdt_setprop_string(dtbuf, fdt_path_offset(dtbuf, "/chosen"),
                               "aurora,t8122-gpu-power-standin", "1"));
}

static void t8122_j613_switch_off(void)
{
    /* The J613's own G15G image, without the stand-in switch: refused as before */
    prepare_j613_setup(0x3ff, 0);
    run();
    expect_gpu_off(dtbuf);
    assert(!strcmp(status_of(dtbuf, "/soc/mbox@292408000"), "disabled"));
    assert(!pmgr_enables && mmio_reads == 2 && !exc_count && !unguarded_faults);
    assert(log_has("the G15G leakage fuse and power model are not known yet"));
    assert(log_has("FW: GFX: image uuid df697f05-f6b5-33ef-a137-61c4a73d666a"));
    assert(log_has("FW: GFX: unknown GPU firmware image, not identified"));
    assert(log_has("loaded GPU firmware is not a known ABI"));
    assert(log_has("T8122 GPU setup failed"));
    assert(prop_len(dtbuf, "/soc/gpu@292400000", "apple,se-target") < 0);
}
#endif

#ifdef G15_NEW

/*
 * The T8122 pipeline with the data that is still missing supplied by the test: the G15S image
 * stands in for the G15G one, and the leakage and power model are fixed test values.
 */
static int test_read_leak(const struct g15_soc *soc, float *leak)
{
    (void)soc;
    *leak = 2.0f;
    return 0;
}

static void test_calc_power(u32 count, const struct perf_state *core, float leak, u32 cores,
                            u32 *max_pwr)
{
    (void)leak;
    (void)cores;
    max_pwr[0] = 0;
    for (u32 i = 1; i < count; i++)
        max_pwr[i] = core[i].volt * (core[i].freq / 1000000);
}

static struct g15_soc test_soc;

static int run_t8122_test_soc(void)
{
    test_soc = g15_soc_t8122;
    test_soc.chip = T6030; /* the G15S images stand in for the G15G ones */
    /* The stand-in firmware exercises the pipeline without the G15G identity witness. */
    test_soc.publish_powered_identity = false;
    test_soc.read_leak = test_read_leak;
    test_soc.calc_power = test_calc_power;
    return dt_set_gpu_g15(dtbuf, &test_soc);
}

static void t8122_pipeline(void)
{
    prepare(&t8122_fx);
    run_t8122_test_soc();
    const char *gpu = "/soc/gpu@292400000";
    assert(!strcmp(status_of(dtbuf, gpu), "okay"));
    assert(!strcmp(status_of(dtbuf, "/soc/mbox@292408000"), "okay"));
    assert(!strcmp(status_of(dtbuf, "/reserved-memory/uat-pagetables-l2"), "okay"));
    assert(prop_len(dtbuf, gpu, "apple,core-leak-coef") == 4);
    assert(prop_len(dtbuf, gpu, "apple,sram-leak-coef") == 4);
    assert(prop_len(dtbuf, gpu, "apple,m3-handoff-version") == 4);
    assert(prop_len(dtbuf, "/opp-table-gpu/opp04", "opp-microvolt") == 4);
    assert(prop_len(dtbuf, "/opp-table-gpu/opp00", "opp-microvolt") == 4);
    int gpu_node = fdt_path_offset(dtbuf, gpu);
    const fdt32_t *compat = fdt_getprop(dtbuf, gpu_node, "apple,firmware-compat", NULL);
    assert(fdt32_to_cpu(compat[0]) == 14 && fdt32_to_cpu(compat[1]) == 8 &&
           fdt32_to_cpu(compat[2]) == 3);
    assert(pmgr_enables == 1 && pmgr_disables == 0 && unguarded_faults == 0);
    assert(log_has("1 cluster(s) x 10 core slots"));
    assert(log_has("T8122 GPU enabled"));
}

static void t8122_closure_on(void)
{
    prepare(&t8122_fx);
    pmgr_off = 0;
    run_t8122_test_soc();
    expect_gpu_off(dtbuf);
    assert(!pmgr_enables && !mmio_reads);
    assert(log_has("power closure is not off"));
}

static void t8122_wrong_id(void)
{
    prepare(&t8122_fx);
    mmio_set(SGX_BASE + 0xd04000, 0x07032000, 0);
    run_t8122_test_soc();
    expect_gpu_off(dtbuf);
    assert(!strcmp(status_of(dtbuf, "/soc/mbox@292408000"), "disabled"));
    assert(pmgr_enables == 1 && pmgr_disables == 1 && pmgr_off == 1);
    assert(strstr(trace_buf, "pmgr disable-recursive /arm-io/sgx"));
}

static void t8122_two_dies(void)
{
    prepare(&t8122_fx);
    mmio_set(SGX_BASE + 0xd04010, 0x0002010a, 0);
    run_t8122_test_soc();
    expect_gpu_off(dtbuf);
    assert(pmgr_disables == 1 && pmgr_off == 1);
    assert(log_has("dies"));
}

static void t8122_mask_beyond_slots(void)
{
    prepare(&t8122_fx);
    mmio_set(SGX_BASE + 0xe01500, 0x000004ff, 0);
    run_t8122_test_soc();
    expect_gpu_off(dtbuf);
    assert(pmgr_disables == 1);
}

static void t8122_tables_exceed_clusters(void)
{
    struct fixture f = t8122_fx;
    f.clusters = 2;
    prepare(&f);
    run_t8122_test_soc();
    expect_gpu_off(dtbuf);
    assert(pmgr_disables == 1);
    assert(log_has("perf-state tables"));
}

static void t8122_release_fails(void)
{
    prepare(&t8122_fx);
    mmio_set(SGX_BASE + 0xd04000, 0, 1);
    pmgr_off_after_release = 0;
    run_t8122_test_soc();
    expect_gpu_off(dtbuf);
    assert(log_has("failed to power the GPU back off"));
}

static void t8122_small_dt(void)
{
    /* Too little room to rebuild the OPP table: everything is undone and the power released */
    prepare(&t8122_fx);
    fdt_pack(dtbuf);
    CHK(fdt_open_into(dtbuf, dtbuf, fdt_totalsize(dtbuf) + 0x40));
    run_t8122_test_soc();
    expect_gpu_off(dtbuf);
    assert(!strcmp(status_of(dtbuf, "/soc/mbox@292408000"), "disabled"));
    assert(pmgr_disables == 1 && pmgr_off == 1);
}

/*
 * The reservation-only diagnostic with the powered identity probe: the probe reads ID_VERSION,
 * ID_COUNTS_1 and the core masks under the guard and publishes them, and releases the power.
 */
static u32 identity_u32(const char *name)
{
    int n = fdt_path_offset(dtbuf, "/chosen/aurora,t8122-gpu-powered-identity"), len = 0;
    assert(n >= 0);
    const fdt32_t *v = fdt_getprop(dtbuf, n, name, &len);
    assert(v && len == 4);
    return fdt32_to_cpu(*v);
}

static void prepare_powered_identity(void)
{
    struct fixture f = t8122_fx;
    f.optin = NULL;
    prepare(&f);
    CHK(fdt_setprop_string(dtbuf, fdt_path_offset(dtbuf, "/chosen"), "aurora,t8122-gpu-handoff-diag",
                           "1"));
    CHK(fdt_setprop_string(dtbuf, fdt_path_offset(dtbuf, "/chosen"), "aurora,t8122-gpu-power-diag",
                           "1"));
}

static void t8122_powered_identity(void)
{
    prepare_powered_identity();
    run();
    assert(log_has("T8122 UAT and firmware reservations supplied from ADT"));
    assert(identity_u32("schema-version") == 1);
    assert(identity_u32("probe-result") == T8122_ID_PASS);
    assert(identity_u32("id-version") == 0x07022000);
    assert(identity_u32("id-counts-1") == 0x0001010a);
    assert(identity_u32("id-counts-2") == 0x00040404);
    assert(identity_u32("core-mask-0") == 0xff);
    assert(identity_u32("core-mask-1") == 0 && identity_u32("core-mask-2") == 0);
    assert(log_has("ID_VERSION 0x07022000 ID_COUNTS_1 0x0001010a ID_COUNTS_2 0x00040404 "
                   "core masks 0xff 0x0 0x0"));
    assert(strstr(trace_buf, "pmgr enable /arm-io/sgx\nread32 0x290d04000\nread32 0x290d04010\n"
                             "read32 0x290d04014\n"));
    assert(pmgr_enables == 1 && pmgr_disables == 1 && pmgr_off == 1);
    assert(!strcmp(status_of(dtbuf, "/soc/gpu@292400000"), "disabled"));
    assert(!strcmp(status_of(dtbuf, "/soc/mbox@292408000"), "disabled"));
    assert(unguarded_faults == 0);
}

static void t8122_diag_release_failure(void)
{
    prepare_powered_identity();
    pmgr_off_after_release = 0;
    assert(run() == GPU26_ERR_FATAL);
    assert(pmgr_enables == 1 && pmgr_disables == 1 && !pmgr_off);
    assert(identity_u32("probe-result") == T8122_ID_POWER_OFF_FAILED);
}

static void t8122_powered_identity_counts(void)
{
    /* Any ID_COUNTS_1 is published as read; it does not change the result */
    prepare_powered_identity();
    mmio_set(SGX_BASE + 0xd04010, 0x00020203, 0);
    run();
    assert(identity_u32("probe-result") == T8122_ID_PASS);
    assert(identity_u32("id-counts-1") == 0x00020203);
    assert(identity_u32("id-counts-2") == 0x00040404);
    assert(pmgr_disables == 1 && pmgr_off == 1 && unguarded_faults == 0);
}

static void t8122_powered_identity_counts2(void)
{
    /* Any ID_COUNTS_2 is published as read; it does not change the result */
    prepare_powered_identity();
    mmio_set(SGX_BASE + 0xd04014, 0x00050607, 0);
    run();
    assert(identity_u32("probe-result") == T8122_ID_PASS);
    assert(identity_u32("id-counts-2") == 0x00050607);
    assert(pmgr_disables == 1 && pmgr_off == 1 && unguarded_faults == 0);
}

static void t8122_powered_identity_counts_fault(void)
{
    /* A fault on ID_COUNTS_1 is a read fault, caught by the guard; the power is released */
    prepare_powered_identity();
    mmio_set(SGX_BASE + 0xd04010, 0, 1);
    run();
    assert(identity_u32("probe-result") == T8122_ID_READ_FAULT);
    assert(pmgr_enables == 1 && pmgr_disables == 1 && pmgr_off == 1);
    assert(unguarded_faults == 0);
}

static void t8122_powered_identity_counts2_fault(void)
{
    /* A fault on ID_COUNTS_2 is a read fault, caught by the guard; the power is released */
    prepare_powered_identity();
    mmio_set(SGX_BASE + 0xd04014, 0, 1);
    run();
    assert(identity_u32("probe-result") == T8122_ID_READ_FAULT);
    assert(pmgr_enables == 1 && pmgr_disables == 1 && pmgr_off == 1);
    assert(unguarded_faults == 0);
}

/*
 * A T8122 G15G match: the reservation diagnostic and powered identity probe
 * opted in, the root carrying apple,t8122, the SGX registers reading a valid
 * G15G C0 identity, and the owner-supplied image metadata strings in /chosen.
 */
#define J613_UUID "0cbb17af783d367b9cedd5910944731e"
static void prepare_j613(void)
{
    static const char compat[] = "apple,j613\0apple,t8122";
    prepare_powered_identity();
    CHK(fdt_setprop(dtbuf, 0, "compatible", compat, sizeof(compat)));
    mmio_set(SGX_BASE + 0xd04010, 0x0011010a, 0);
    mmio_set(SGX_BASE + 0xe01500, 0x37e, 0);
    int chosen = fdt_path_offset(dtbuf, "/chosen");
    CHK(fdt_setprop_string(dtbuf, chosen, "aurora,t8122-gpu-abi-ack", "14.8.3"));
    CHK(fdt_setprop_string(dtbuf, chosen, "aurora,t8122-gpu-expected-uuid", J613_UUID));
    CHK(fdt_setprop_string(dtbuf, chosen, "aurora,t8122-gpu-expected-rtkit", "RTKit-test"));
}

static void t8122_j613_image_admitted(void)
{
    /* Image admission publishes apple,firmware-compat for any valid 8- or 10-core T8122 */
    prepare_j613();
    run();
    assert(identity_u32("probe-result") == T8122_ID_PASS);
    assert(identity_u32("id-counts-1") == 0x0011010a);
    assert(identity_u32("id-counts-2") == 0x00040404);
    assert(identity_u32("core-mask-0") == 0x37e);
    assert(log_has("T8122 exact image metadata admitted"));
    int gpu = fdt_path_offset(dtbuf, "/soc/gpu@292400000"), len = 0;
    const fdt32_t *compat = fdt_getprop(dtbuf, gpu, "apple,firmware-compat", &len);
    assert(compat && len == 12 && fdt32_to_cpu(compat[0]) == 14 && fdt32_to_cpu(compat[1]) == 8 &&
           fdt32_to_cpu(compat[2]) == 3);
    assert(!strcmp(status_of(dtbuf, "/soc/gpu@292400000"), "disabled"));
    assert(!strcmp(status_of(dtbuf, "/soc/mbox@292408000"), "disabled"));
    assert(unguarded_faults == 0);

    /* 10-core T8122 sibling (e.g. J615) is also admitted; invalid core count is refused */
    static const char j615_compat[] = "apple,j615\0apple,t8122";
    prepare_j613();
    CHK(fdt_setprop(dtbuf, 0, "compatible", j615_compat, sizeof(j615_compat)));
    mmio_set(SGX_BASE + 0xe01500, 0x3ff, 0);
    run();
    assert(log_has("T8122 exact image metadata admitted"));
    compat = fdt_getprop(dtbuf, fdt_path_offset(dtbuf, "/soc/gpu@292400000"),
                         "apple,firmware-compat", &len);
    assert(compat && len == 12 && fdt32_to_cpu(compat[0]) == 14);

    prepare_j613();
    mmio_set(SGX_BASE + 0xe01500, 0x1ff, 0); /* 9 cores: unsupported */
    run();
    assert(!log_has("T8122 exact image metadata admitted"));
    compat = fdt_getprop(dtbuf, fdt_path_offset(dtbuf, "/soc/gpu@292400000"),
                         "apple,firmware-compat", &len);
    assert(!compat || (len == 12 && fdt32_to_cpu(compat[0]) == 0));
}

static void t8122_asc_preflight_enables(void)
{
    /* With only aurora,t8122-gpu-asc-preflight=1, the preflight enables both nodes */
    prepare_j613();
    CHK(fdt_setprop_string(dtbuf, fdt_path_offset(dtbuf, "/chosen"),
                           "aurora,t8122-gpu-asc-preflight", "1"));
    run();
    assert(log_has("T8122 exact image metadata admitted"));
    assert(log_has("one-boot ASC register preflight enabled"));
    assert(!strcmp(status_of(dtbuf, "/soc/gpu@292400000"), "okay"));
    assert(!strcmp(status_of(dtbuf, "/soc/mbox@292408000"), "okay"));
    assert(unguarded_faults == 0);
}

static void t8122_asc_preflight_full_optin_noop(void)
{
    /* With the full GPU opt-in present, the preflight no-ops and leaves the two
     * nodes to the full setup. Driven directly on an admitted-but-disabled DT:
     * the full opt-in otherwise dispatches away from this diagnostic entirely.
     */
    prepare_j613();
    run(); /* admits image metadata, sets apple,firmware-compat; nodes stay disabled */
    assert(log_has("T8122 exact image metadata admitted"));
    assert(!strcmp(status_of(dtbuf, "/soc/gpu@292400000"), "disabled"));
    int chosen = fdt_path_offset(dtbuf, "/chosen");
    CHK(fdt_setprop_string(dtbuf, chosen, "aurora,t8122-gpu", "1"));
    CHK(fdt_setprop_string(dtbuf, chosen, "aurora,t8122-gpu-asc-preflight", "1"));
    log_len = 0;
    log_buf[0] = 0;
    t8122_enable_asc_preflight(dtbuf);
    assert(log_has("ASC preflight skipped"));
    assert(!log_has("one-boot ASC register preflight enabled"));
    assert(!strcmp(status_of(dtbuf, "/soc/gpu@292400000"), "disabled"));
    assert(!strcmp(status_of(dtbuf, "/soc/mbox@292408000"), "disabled"));
}

static void t8122_with_diag_optin(void)
{
    /* The full setup takes precedence over the reservation-only diagnostic */
    prepare(&t8122_fx);
    fdt_setprop_string(dtbuf, fdt_path_offset(dtbuf, "/chosen"), "aurora,t8122-gpu-handoff-diag",
                       "1");
    run();
    expect_gpu_off(dtbuf);
    assert(log_has("handoff-diag ignored"));
}

/*
 * The stand-in experiment on the J613 inputs: chosen.aurora,t8122-gpu=1 and
 * chosen.aurora,t8122-gpu-power-standin=1.
 */
static const fdt32_t *gpu_prop(const char *name, int *len)
{
    int gpu = fdt_path_offset(dtbuf, "/soc/gpu@292400000");
    assert(gpu >= 0);
    return fdt_getprop(dtbuf, gpu, name, len);
}

static u32 gpu_u32(const char *name)
{
    int len = 0;
    const fdt32_t *v = gpu_prop(name, &len);
    assert(v && len == 4);
    return fdt32_to_cpu(*v);
}

static void expect_standin_handoff(const u32 *max_pwr)
{
    const char *gpu = "/soc/gpu@292400000";
    assert(!strcmp(status_of(dtbuf, gpu), "okay"));
    assert(!strcmp(status_of(dtbuf, "/soc/mbox@292408000"), "okay"));
    static const char *const uat[] = {"uat-handoff", "uat-pagetables", "uat-ttbs",
                                      "uat-pagetables-l2"};
    for (int i = 0; i < 4; i++) {
        char p[64];
        snprintf(p, sizeof(p), "/reserved-memory/%s", uat[i]);
        assert(!strcmp(status_of(dtbuf, p), "okay"));
    }
    assert(log_has("T8122 experiment armed"));
    assert(log_has("FW: GFX: identified image g15g build c0, firmware 14.8.3"));
    assert(log_has("FDT: GPU: T8122 power model: stand-in (not measured; does not limit clocks)"));
    assert(!log_has("perf-states-sram present but unused"));
    /* The J613 exports its fuse, but the stand-in uses the default leakage. */
    assert(log_has("FDT: GPU: T8122 leakage: the stand-in (the fuse values are exported only)\n"));
    assert(prop_len(dtbuf, "/chosen", "aurora,t8122-gpu-leak-fuse") == 8);
    assert(log_has("FDT: GPU: Leakage: 6412.000"));
    assert(log_has("FDT: GPU: T8122 GPU enabled (firmware 14.8.3)"));
    assert(log_has("ADT: GPU: 39 power-management values, fast-die sensor mask 0x2, SRAM floor "
                   "790 mV, idle-off standby timer absent (kernel default)"));
    assert(log_has("FDT: GPU: 41 power-management properties added from the ADT"));

    /* firmware version, ABI and compat: 14.8.3 */
    static const char *const fw[] = {"apple,firmware-version", "apple,firmware-abi",
                                     "apple,firmware-compat"};
    for (int i = 0; i < 3; i++) {
        int len = 0;
        const fdt32_t *v = gpu_prop(fw[i], &len);
        assert(v && len == 12 && fdt32_to_cpu(v[0]) == 14 && fdt32_to_cpu(v[1]) == 8 &&
               fdt32_to_cpu(v[2]) == 3);
    }
    assert(prop_len(dtbuf, gpu, "apple,m3-handoff-version") == 4);
    assert(fdt_stringlist_search(dtbuf, fdt_path_offset(dtbuf, gpu), "memory-region-names",
                                 "fw-text") == 4);
    assert(fdt_stringlist_search(dtbuf, fdt_path_offset(dtbuf, gpu), "memory-region-names",
                                 "fw-data") == 5);

    /* The leakage: one cell per cluster, the stand-in for the core and 0 for SRAM */
    float leak = 6412.0f;
    u32 leak_bits;
    memcpy(&leak_bits, &leak, sizeof(leak_bits));
    assert(gpu_u32("apple,core-leak-coef") == leak_bits);
    assert(gpu_u32("apple,sram-leak-coef") == 0);

    /* Every ADT power-management value under its apple,* name, as it is */
    for (const char *suf = g15_power_props; *suf; suf += strlen(suf) + 1) {
        char adt_name[48], dt_name[48];
        g15_power_prop_name("gpu-", suf, adt_name, sizeof(adt_name));
        g15_power_prop_name("apple,", suf, dt_name, sizeof(dt_name));
        u32 want = 0;
        for (size_t j = 0; j < ARRAY_SIZE(j613_power); j++)
            if (!strcmp(j613_power[j].name, adt_name))
                want = j613_power[j].val;
        assert(gpu_u32(dt_name) == want);
    }
    assert(gpu_u32("apple,se-target") == 1400);
    assert(gpu_u32("apple,perf-base-pstate") == 1);
    assert(gpu_u32("apple,min-sram-microvolt") == 790000);
    int len = 0;
    const fdt32_t *mask = gpu_prop("apple,fast-die0-sensor-mask", &len);
    assert(mask && len == 8 && fdt32_to_cpu(mask[0]) == 0 && fdt32_to_cpu(mask[1]) == 2);
    assert(prop_len(dtbuf, gpu, "apple,idleoff-standby-timer") < 0);

    /* One OPP per ADT pstate, in ADT order, one voltage cell, the stand-in power */
    static const u32 hz[14] = {0,          338000000,  618000000,  796000000,  836000000,
                               928000000,  952000000,  1056000000, 1053000000, 1170000000,
                               1152000000, 1278000000, 1204000000, 1338000000};
    static const u32 mv[14] = {125, 630, 690, 720, 760, 760, 810,
                               810, 870, 870, 910, 910, 935, 935};
    int opps = fdt_path_offset(dtbuf, "/opp-table-gpu"), n = 0, opp;
    fdt_for_each_subnode(opp, dtbuf, opps)
    {
        char name[8];
        snprintf(name, sizeof(name), "opp%02d", n);
        assert(!strcmp(fdt_get_name(dtbuf, opp, NULL), name));
        const fdt64_t *f = fdt_getprop(dtbuf, opp, "opp-hz", &len);
        assert(f && len == 8 && fdt64_ld(f) == hz[n]);
        const fdt32_t *uv = fdt_getprop(dtbuf, opp, "opp-microvolt", &len);
        assert(uv && len == 4 && fdt32_to_cpu(*uv) == mv[n] * 1000);
        const fdt32_t *uw = fdt_getprop(dtbuf, opp, "opp-microwatt", &len);
        assert(uw && len == 4 && fdt32_to_cpu(*uw) == max_pwr[n]);
        n++;
    }
    assert(n == 14);

    /* Powered for the identity reads and left on for the kernel, as on T6030 */
    assert(pmgr_enables == 1 && pmgr_disables == 0 && unguarded_faults == 0);
}

/*
 * The stand-in max power table (uW) on the host's expf()/powf(); aura's own may differ in the last
 * digits
 */
static void t8122_j613_standin_10(void)
{
    prepare_j613_setup(0x3ff, 1);
    run();
    static const u32 max_pwr[14] = {0,        7370636,  10950020, 12234028, 14239188,
                                    15044005, 17748106, 18794802, 22305218, 23683214,
                                    25489264, 27127520, 28513048, 30362362};
    expect_standin_handoff(max_pwr);
    assert(log_has("1 cluster(s) x 10 core slots"));
    assert(log_has("Core counts: 10 \n"));
    assert(log_has("T8122 stand-in: G15S model, dynamic power for 10 of 20 G15S cores"));
}

static void t8122_j613_standin_8(void)
{
    prepare_j613_setup(0x37e, 1);
    run();
    static const u32 max_pwr[14] = {0,        6979241,  10075828, 10997526, 12776519,
                                    13420372, 15831849, 16669205, 19824824, 20927220,
                                    22493598, 23804204, 25189806, 26669256};
    expect_standin_handoff(max_pwr);
    assert(log_has("Core counts: 8 \n"));
    assert(log_has("T8122 stand-in: G15S model, dynamic power for 8 of 20 G15S cores"));
}

static void t8122_j613_standin_only(void)
{
    /* The stand-in switch alone arms nothing: logged, and the boot is the default one */
    prepare_j613_setup(0x3ff, 1);
    fdt_delprop(dtbuf, fdt_path_offset(dtbuf, "/chosen"), "aurora,t8122-gpu");
    char *before = dump_path(dtbuf, "/");
    run();
    CHK(fdt_delprop(dtbuf, fdt_path_offset(dtbuf, "/chosen"), T8122_LEAK_FUSE_PROP));
    char *after = dump_path(dtbuf, "/");
    assert(!strcmp(before, after));
    free(before);
    free(after);
    assert(!pmgr_enables && mmio_reads == 2 && !exc_count && !unguarded_faults);
    assert(log_has("aurora,t8122-gpu-power-standin ignored: it needs chosen.aurora,t8122-gpu=1"));
}

static void t8122_j613_standin_missing_value(void)
{
    /* A missing ADT power-management value stops the setup before the GPU is powered */
    prepare_j613_setup(0x3ff, 1);
    hdel("/arm-io/sgx", "gpu-se-tgt");
    run();
    expect_gpu_off(dtbuf);
    assert(!strcmp(status_of(dtbuf, "/soc/mbox@292408000"), "disabled"));
    assert(!pmgr_enables && mmio_reads == 2 && !exc_count && !unguarded_faults);
    assert(log_has("ADT: GPU: missing or invalid gpu-se-tgt"));
    assert(log_has("T8122 GPU setup failed"));
    assert(prop_len(dtbuf, "/soc/gpu@292400000", "apple,se-ki") < 0);
}

static void t8122_j613_standin_bad_mask_size(void)
{
    /* A fast-die sensor mask that is not 4 bytes is refused the same way */
    prepare_j613_setup(0x3ff, 1);
    u64 mask = 2;
    hset("/arm-io/sgx", "gpu-fast-die0-sensor-mask", &mask, sizeof(mask));
    run();
    expect_gpu_off(dtbuf);
    assert(!pmgr_enables && mmio_reads == 2 && !exc_count && !unguarded_faults);
    assert(log_has("missing or invalid gpu-fast-die0-sensor-mask"));
}

static void t8122_j613_standin_bad_sram(void)
{
    /* SRAM pstates that do not match the pstate table are refused before the GPU is powered */
    prepare_j613_setup(0x3ff, 1);
    struct perf_state sram[13] = {{0, 790}};
    hset("/arm-io/sgx", "perf-states-sram", sram, sizeof(sram));
    run();
    expect_gpu_off(dtbuf);
    assert(!pmgr_enables && mmio_reads == 2 && !exc_count && !unguarded_faults);
    assert(log_has("invalid or missing perf-states-sram"));
}

static void t8122_j613_standin_idleoff_malformed(void)
{
    /* An ADT idle-off standby timer that is not one cell is refused before the GPU is powered */
    prepare_j613_setup(0x3ff, 1);
    u64 timer = 700;
    hset("/arm-io/sgx", "gpu-idleoff-standby-timer", &timer, sizeof(timer));
    run();
    expect_gpu_off(dtbuf);
    assert(!pmgr_enables && mmio_reads == 2 && !exc_count && !unguarded_faults);
    assert(log_has("ADT: GPU: malformed gpu-idleoff-standby-timer (len 8)"));
    assert(prop_len(dtbuf, "/soc/gpu@292400000", "apple,idleoff-standby-timer") < 0);
}

static void set_j613_sram(u32 pstate, u32 mv)
{
    int node = adt_path_offset(adt, "/arm-io/sgx");
    u32 len = 0;
    struct perf_state *sram = (struct perf_state *)adt_getprop(adt, node, "perf-states-sram", &len);
    assert(sram && len == 14 * sizeof(*sram));
    sram[pstate].volt = mv;
}

static void t8122_j613_standin_sram_above(void)
{
    /*
     * SRAM above max(core, floor) at any pstate cannot be passed on (the kernel would give it
     * less): refused before the GPU is powered. Here the top pstate asks for core + 25 mV.
     */
    prepare_j613_setup(0x3ff, 1);
    set_j613_sram(13, 960);
    run();
    expect_gpu_off(dtbuf);
    assert(!strcmp(status_of(dtbuf, "/soc/mbox@292408000"), "disabled"));
    assert(!pmgr_enables && mmio_reads == 2 && !exc_count && !unguarded_faults);
    assert(log_has("ADT: GPU: perf state 0/13 SRAM 960 mV is above max(core 935 mV, floor 790 mV); "
                   "not supported"));
    assert(log_has("T8122 GPU setup failed"));
    assert(prop_len(dtbuf, "/soc/gpu@292400000", "apple,min-sram-microvolt") < 0);
}

static void t8122_j613_standin_sram_above_floor(void)
{
    /* The same below the core voltage: pstate 1 (630 mV core) asks for 800 mV, above the floor */
    prepare_j613_setup(0x3ff, 1);
    set_j613_sram(1, 800);
    run();
    expect_gpu_off(dtbuf);
    assert(!pmgr_enables && mmio_reads == 2 && !exc_count && !unguarded_faults);
    assert(log_has("ADT: GPU: perf state 0/1 SRAM 800 mV is above max(core 630 mV, floor 790 mV); "
                   "not supported"));
}

static void t8122_j613_standin_sram_below(void)
{
    /* SRAM below max(core, floor) is fine: the kernel then gives it more, not less */
    prepare_j613_setup(0x3ff, 1);
    set_j613_sram(13, 930);
    run();
    assert(!strcmp(status_of(dtbuf, "/soc/gpu@292400000"), "okay"));
    assert(gpu_u32("apple,min-sram-microvolt") == 790000);
    assert(log_has("T8122 GPU enabled"));
}

static void t8122_j613_standin_idleoff(void)
{
    /* An ADT idle-off standby timer is added too */
    prepare_j613_setup(0x3ff, 1);
    hset_u32("/arm-io/sgx", "gpu-idleoff-standby-timer", 700);
    run();
    assert(!strcmp(status_of(dtbuf, "/soc/gpu@292400000"), "okay"));
    assert(gpu_u32("apple,idleoff-standby-timer") == 700);
    assert(log_has("FDT: GPU: 42 power-management properties added from the ADT"));
}

static void t8122_j613_standin_g15s_image(void)
{
    /* The experiment accepts only the listed G15G image: a G15S image is not identified */
    prepare_j613_setup(0x3ff, 1);
    memcpy(&fw_hdr[5], g15s_a0_uuid, sizeof(g15s_a0_uuid));
    fw_hdr[11] = 0x58e88;
    fw_hdr[13] = 0x5c000;
    run();
    expect_gpu_off(dtbuf);
    assert(!pmgr_enables && mmio_reads == 2 && !exc_count && !unguarded_faults);
    assert(log_has("FW: GFX: unknown GPU firmware image, not identified"));
    assert(log_has("loaded GPU firmware is not a known ABI"));
}

static void t8122_j613_standin_no_room(void)
{
    /*
     * Room for the OPP table but not for the power-management properties: everything is undone
     * and the GPU power released
     */
    prepare_j613_setup(0x3ff, 1);
    fdt_pack(dtbuf);
    CHK(fdt_open_into(dtbuf, dtbuf, fdt_totalsize(dtbuf) + 0x700));
    run();
    expect_gpu_off(dtbuf);
    assert(!strcmp(status_of(dtbuf, "/soc/mbox@292408000"), "disabled"));
    assert(log_has("failed to add the power-management properties"));
    assert(pmgr_enables == 1 && pmgr_disables == 1 && pmgr_off == 1);
    assert(unguarded_faults == 0);
}

static void t8122_j613_standin_wrong_id(void)
{
    /* A failure after the power-on (here the GPU ID) releases the power, as without the switch */
    prepare_j613_setup(0x3ff, 1);
    mmio_set(SGX_BASE + 0xd04000, 0x07032000, 0);
    run();
    expect_gpu_off(dtbuf);
    assert(pmgr_enables == 1 && pmgr_disables == 1 && pmgr_off == 1);
    assert(log_has("full-start T8122 powered identity rejected"));
}

/*
 * The T8122 leakage fuse (t8122_leak_fuse_decode(), t8122_leak_fuse_export()). Every fuse word
 * here is synthetic: no unit's values.
 */
static u32 float_bits(float f)
{
    u32 v;
    memcpy(&v, &f, sizeof(v));
    return v;
}

static void t8122_fuse_decode(void)
{
    static const struct {
        u32 word0, word1, a, b, v0, v1;
    } cases[] = {
        /* nothing set */
        {0x00000000, 0x00000000, 0x0000, 0x000, 2, 1},
        /* only the unused bits set: word 0 bits 28:0, word 1 bits 31:21 */
        {0x1fffffff, 0xffe00000, 0x0000, 0x000, 2, 1},
        /* each field's lowest and highest bit on its own */
        {0x20000000, 0x00000000, 0x0001, 0x000, 4, 1},     /* word 0 bit 29: A bit 0 */
        {0x80000000, 0x00000000, 0x0004, 0x000, 10, 1},    /* word 0 bit 31: A bit 2 */
        {0x00000000, 0x00000001, 0x0008, 0x000, 18, 1},    /* word 1 bit 0: A bit 3 */
        {0x00000000, 0x00000400, 0x2000, 0x000, 16386, 1}, /* word 1 bit 10: A bit 13 */
        {0x00000000, 0x00000800, 0x0000, 0x001, 2, 2},     /* word 1 bit 11: B bit 0 */
        {0x00000000, 0x00100000, 0x0000, 0x200, 2, 513},   /* word 1 bit 20: B bit 9 */
        /* every field bit set, and every bit set */
        {0xe0000000, 0x001fffff, 0x3fff, 0x3ff, 32768, 1024},
        {0xffffffff, 0xffffffff, 0x3fff, 0x3ff, 32768, 1024},
        /* a mixed pattern */
        {0xa0000000, 0x000aaaaa, 0x1555, 0x155, 10924, 342},
    };
    for (size_t i = 0; i < ARRAY_SIZE(cases); i++) {
        struct t8122_leak_fuse f;
        t8122_leak_fuse_decode(cases[i].word0, cases[i].word1, &f);
        if (f.field_a != cases[i].a || f.field_b != cases[i].b ||
            float_bits(f.value[0]) != float_bits((float)cases[i].v0) ||
            float_bits(f.value[1]) != float_bits((float)cases[i].v1)) {
            fprintf(stderr, "case %zu: 0x%08x 0x%08x -> A 0x%x B 0x%x %f %f\n", i, cases[i].word0,
                    cases[i].word1, f.field_a, f.field_b, f.value[0], f.value[1]);
            assert(0);
        }
    }
}

/* A T8122 default boot (no GPU switch), with a J613 root if `j613` and these fuse words */
static void prepare_fuse(int j613, u32 word0, u32 word1, int fault)
{
    struct fixture f = t8122_fx;
    f.optin = NULL;
    prepare(&f);
    if (j613)
        CHK(fdt_setprop_string(dtbuf, 0, "compatible", "apple,j613"));
    mmio_set(T8122_LEAK_FUSE_WORD0, word0, fault);
    mmio_set(T8122_LEAK_FUSE_WORD1, word1, 0);
}

static void expect_fuse_prop(u32 v0, u32 v1)
{
    int len = 0;
    const fdt32_t *p =
        fdt_getprop(dtbuf, fdt_path_offset(dtbuf, "/chosen"), "aurora,t8122-gpu-leak-fuse", &len);
    assert(p && len == 8);
    assert(fdt32_to_cpu(p[0]) == float_bits((float)v0) &&
           fdt32_to_cpu(p[1]) == float_bits((float)v1));
}

static void t8122_j613_fuse_export(void)
{
    /* A default J613 boot: the two reads, the log and the property, and nothing else */
    prepare_fuse(1, 0xa0000000, 0x000aaaaa, 0);
    char *before = dump_path(dtbuf, "/");
    run();
    expect_fuse_prop(10924, 342);
    assert(log_has(
        "FDT: GPU: T8122 leakage fuse: field A 0x1555, field B 0x155; values 10924 and 342\n"));
    assert(log_has("FDT: GPU: T8122 leakage fuse values in /chosen/aurora,t8122-gpu-leak-fuse; "
                   "the GPU setup does not use them\n"));
    assert(!strcmp(trace_buf, "read32 0x2e42c8128\nread32 0x2e42c812c\n"));
    assert(mmio_reads == 2 && !pmgr_enables && !exc_count && !unguarded_faults);
    CHK(fdt_delprop(dtbuf, fdt_path_offset(dtbuf, "/chosen"), "aurora,t8122-gpu-leak-fuse"));
    char *after = dump_path(dtbuf, "/");
    assert(!strcmp(before, after));
    free(before);
    free(after);
}

static void t8122_fuse_other_board(void)
{
    /*
     * The fuse is the T8122 die's, not a board's: a 14" MacBook Pro (J504) or an iMac (J433)
     * root reads and exports it exactly as a J613 does.
     */
    static const char *const roots[] = {"apple,j504", "apple,j433"};
    for (size_t i = 0; i < ARRAY_SIZE(roots); i++) {
        prepare_fuse(0, 0xa0000000, 0x000aaaaa, 0);
        CHK(fdt_setprop_string(dtbuf, 0, "compatible", roots[i]));
        run();
        expect_fuse_prop(10924, 342);
        assert(log_has("FDT: GPU: T8122 leakage fuse: field A 0x1555, field B 0x155; values 10924 "
                       "and 342\n"));
        assert(!strcmp(trace_buf, "read32 0x2e42c8128\nread32 0x2e42c812c\n"));
        assert(mmio_reads == 2 && !pmgr_enables && !exc_count && !unguarded_faults);
    }
}

static void t8122_j613_fuse_fault(void)
{
    /* A faulting read is caught, logged, and the boot goes on without the property */
    prepare_fuse(1, 0, 0, 1);
    run();
    assert(prop_len(dtbuf, "/chosen", "aurora,t8122-gpu-leak-fuse") < 0);
    assert(log_has("FDT: GPU: T8122 leakage fuse: the read faulted; nothing exported\n"));
    assert(exc_count == 1 && !unguarded_faults && !pmgr_enables);
}

/* The stand-in experiment on a J613 root with fuse words; `use` sets the fuse switch */
static void prepare_j613_standin_fuse(int use, int fault)
{
    prepare_j613_setup(0x3ff, 1);
    mmio_set(T8122_LEAK_FUSE_WORD0, 0xa0000000, fault);
    if (use)
        CHK(fdt_setprop_string(dtbuf, fdt_path_offset(dtbuf, "/chosen"),
                               "aurora,t8122-gpu-fuse-leakage", "1"));
}

static void t8122_j613_standin_fuse_off(void)
{
    /*
     * Without the switch the GPU handoff is byte for byte the stand-in experiment's: the same gpu
     * node, OPP table and reserved memory as a run with no fuse at all.
     */
    prepare_j613_setup(0x3ff, 1);
    run();
    char *gpu0 = dump_path(dtbuf, "/soc/gpu@292400000");
    char *opp0 = dump_path(dtbuf, "/opp-table-gpu");
    char *resv0 = dump_path(dtbuf, "/reserved-memory");

    prepare_j613_standin_fuse(0, 0);
    run();
    char *gpu1 = dump_path(dtbuf, "/soc/gpu@292400000");
    char *opp1 = dump_path(dtbuf, "/opp-table-gpu");
    char *resv1 = dump_path(dtbuf, "/reserved-memory");
    assert(!strcmp(gpu0, gpu1) && !strcmp(opp0, opp1) && !strcmp(resv0, resv1));
    assert(gpu_u32("apple,core-leak-coef") == float_bits(6412.0f));
    assert(log_has("FDT: GPU: T8122 leakage: the stand-in (the fuse values are exported only)\n"));
    assert(log_has("FDT: GPU: T8122 GPU enabled (firmware 14.8.3)"));
    expect_fuse_prop(10924, 342);
    free(gpu0), free(opp0), free(resv0), free(gpu1), free(opp1), free(resv1);
}

static void expect_standin_fuse_on(void)
{
    assert(!strcmp(status_of(dtbuf, "/soc/gpu@292400000"), "okay"));
    assert(identity_u32("probe-result") == T8122_ID_PASS);
    assert(pmgr_enables == 1 && !pmgr_disables && !unguarded_faults);
    assert(gpu_u32("apple,core-leak-coef") == float_bits(10924.0f));
    assert(gpu_u32("apple,sram-leak-coef") == 0);
    assert(log_has("FDT: GPU: T8122 leakage: 10924, from this Mac's fuse "
                   "(chosen.aurora,t8122-gpu-fuse-leakage=1)\n"));
    assert(log_has("the GPU setup uses the first (chosen.aurora,t8122-gpu-fuse-leakage=1)"));
    assert(log_has("FDT: GPU: Leakage: 10924.000"));
    assert(log_has("FDT: GPU: T8122 GPU enabled (firmware 14.8.3)"));
    expect_fuse_prop(10924, 342);
    /* The power table follows the leakage: every OPP above the off state has more power */
    int opps = fdt_path_offset(dtbuf, "/opp-table-gpu"), opp, n = 0, len;
    fdt_for_each_subnode(opp, dtbuf, opps)
    {
        const fdt32_t *uw = fdt_getprop(dtbuf, opp, "opp-microwatt", &len);
        assert(uw && len == 4);
        if (n++)
            assert(fdt32_to_cpu(*uw) > 0);
    }
    assert(n == 14);
}

static void t8122_j613_standin_fuse_on(void)
{
    /* chosen.aurora,t8122-gpu-fuse-leakage=1: the first value takes the stand-in's place */
    prepare_j613_standin_fuse(1, 0);
    run();
    expect_standin_fuse_on();
}

static void t8122_j613_standin_fuse_on_fault(void)
{
    /* The switch with no fuse values: the setup refuses, it does not fall back to the stand-in */
    prepare_j613_standin_fuse(1, 1);
    run();
    expect_gpu_off(dtbuf);
    assert(log_has("FDT: GPU: chosen.aurora,t8122-gpu-fuse-leakage=1, but this boot has no T8122 "
                   "leakage fuse values\n"));
    assert(log_has("T8122 GPU setup failed"));
    assert(prop_len(dtbuf, "/chosen", "aurora,t8122-gpu-leak-fuse") < 0);
    assert(pmgr_enables == 1 && pmgr_disables == 1 && pmgr_off == 1);
}

static void t8122_standin_fuse_not_air(void)
{
    /* With the GPU switch set, the measured identity admits a root with no board name. */
    prepare_j613_standin_fuse(1, 0);
    CHK(fdt_setprop_string(dtbuf, 0, "compatible", "apple,t8122"));
    run();
    expect_standin_fuse_on();
}

/* Each Air hands over its own fuse, clock and power values. */
static void prepare_air_current14(bool j615, u32 mask, unsigned unit)
{
    prepare_j613_setup(mask, 1);
    static const char air13[] = "apple,j613\0apple,t8122";
    static const char air15[] = "apple,j615\0apple,t8122";
    CHK(fdt_setprop(dtbuf, 0, "compatible", j615 ? air15 : air13,
                    j615 ? sizeof(air15) : sizeof(air13)));
    mmio_set(T8122_LEAK_FUSE_WORD0, unit ? 0 : 0x80000000, 0);
    mmio_set(T8122_LEAK_FUSE_WORD1, unit ? 0x70 : 0x46, 0);
    CHK(fdt_setprop_string(dtbuf, fdt_path_offset(dtbuf, "/chosen"), "aurora,t8122-gpu-fuse-leakage",
                           "1"));
    hset_u32("/arm-io/sgx", "gpu-se-tgt", unit ? 1421 : 1411);
    if (unit) {
        int sgx = adt_path_offset(adt, "/arm-io/sgx");
        u32 len;
        struct perf_state *ps = (struct perf_state *)adt_getprop(adt, sgx, "perf-states", &len);
        assert(ps && len == 14 * sizeof(*ps));
        for (unsigned i = 1; i < 14; i++)
            ps[i].freq += 1000000;
    }
}

static void check_air_current14(u32 mask, unsigned unit)
{
    assert(!strcmp(status_of(dtbuf, "/soc/gpu@292400000"), "okay"));
    assert(identity_u32("probe-result") == T8122_ID_PASS);
    assert(identity_u32("core-mask-0") == mask);
    assert(gpu_u32("apple,core-leak-coef") == float_bits(unit ? 1794.0f : 1130.0f));
    assert(gpu_u32("apple,se-target") == (unit ? 1421u : 1411u));
    assert(pmgr_enables == 1 && !pmgr_disables && !unguarded_faults);
    int opps = fdt_path_offset(dtbuf, "/opp-table-gpu"), opp, len, points = 0;
    u64 top = 0;
    fdt_for_each_subnode(opp, dtbuf, opps)
    {
        const fdt64_t *hz = fdt_getprop(dtbuf, opp, "opp-hz", &len);
        assert(hz && len == 8);
        top = max(top, fdt64_ld(hz));
        points++;
    }
    assert(points == 14 && top == (unit ? 1339000000u : 1338000000u));
    assert(prop_len(dtbuf, "/soc/gpu@292400000", "apple,j613-25g83-gpu-handoff") < 0);
}

static void t8122_j615_full14(void)
{
    prepare_air_current14(true, 0x3ff, 0);
    run();
    check_air_current14(0x3ff, 0);
}

static void t8122_air_per_mac_power(void)
{
    prepare_air_current14(false, 0x3ff, 0);
    run();
    check_air_current14(0x3ff, 0);
    char *first_opps = dump_path(dtbuf, "/opp-table-gpu");
    prepare_air_current14(true, 0x37e, 1);
    run();
    check_air_current14(0x37e, 1);
    char *second_opps = dump_path(dtbuf, "/opp-table-gpu");
    assert(strcmp(first_opps, second_opps));
    free(first_opps);
    free(second_opps);
}

static void t8122_j615_full14_unknown_image(void)
{
    prepare_air_current14(true, 0x3ff, 0);
    fw_hdr[5] ^= 1;
    run();
    expect_gpu_off(dtbuf);
    assert(!pmgr_enables);
}

static void t8122_j615_full14_missing_power(void)
{
    prepare_air_current14(true, 0x3ff, 0);
    hdel("/arm-io/sgx", "gpu-se-tgt");
    run();
    expect_gpu_off(dtbuf);
    assert(!pmgr_enables);
}

static void t8122_j615_full14_fuse_fault(void)
{
    prepare_air_current14(true, 0x3ff, 0);
    mmio_set(T8122_LEAK_FUSE_WORD0, 0, 1);
    run();
    expect_gpu_off(dtbuf);
    assert(pmgr_enables == 1 && pmgr_disables == 1 && pmgr_off == 1);
    assert(identity_u32("probe-result") == T8122_ID_NOT_RUN);
}
#endif

#ifdef G15_FW26
static void prepare_25(int intent, int fault)
{
    prepare_j613_standin_fuse(1, fault);
    os_firmware = fw_versions[V26_6_2];
    hset("/arm-io/sgx", "compatible", "gpu,t8122", sizeof("gpu,t8122"));
    struct adt_segment_ranges seg[2] = {
        {J613_FW_TEXT, FW_VA, J613_FW_TEXT, 0x60000, 1},
        {J613_FW_DATA, FW_VA + 0x60000, J613_FW_DATA, 0x12c000, 0},
    };
    hset("/arm-io/gfx-asc", "segment-ranges", seg, sizeof(seg));
    hset("/arm-io/gfx-asc/iop-gfx-nub", "segment-ranges", seg, sizeof(seg));
    int dcp = fdt_add_subnode(dtbuf, fdt_path_offset(dtbuf, "/soc"), "dcp");
    CHK(dcp);
    CHK(fdt_setprop_u32(dtbuf, dcp, "apple,j613-25g83-profile", 1));
    fdt32_t compat[] = {cpu_to_fdt32(26), cpu_to_fdt32(6), cpu_to_fdt32(2)};
    CHK(fdt_setprop(dtbuf, dcp, "apple,firmware-compat", compat, sizeof(compat)));
    CHK(fdt_setprop_string(dtbuf, fdt_path_offset(dtbuf, "/aliases"), "dcp", "/soc/dcp"));
    if (!intent)
        CHK(fdt_delprop(dtbuf, fdt_path_offset(dtbuf, "/chosen"), "aurora,t8122-gpu"));
}
static void t8122_25_calibrated(void)
{
    prepare_25(1, 0);
    run();
    assert(!strcmp(status_of(dtbuf, "/soc/gpu@292400000"), "okay"));
    assert(gpu_u32("apple,j613-25g83-gpu-handoff") == 1);
    assert(gpu_u32("apple,gpu-power-model") == 1);
    int len;
    const fdt32_t *compat = gpu_prop("apple,firmware-compat", &len);
    assert(compat && len == 12 && fdt32_ld(compat) == 26 && fdt32_ld(compat + 1) == 6 &&
           fdt32_ld(compat + 2) == 2);
    assert(gpu_u32("apple,m3-handoff-version") == 1);
    assert(fdt_stringlist_search(dtbuf, fdt_path_offset(dtbuf, "/soc/gpu@292400000"),
                                 "memory-region-names", "fw-data") >= 0);
    int opp = fdt_path_offset(dtbuf, "/opp-table-gpu/opp01");
    const fdt32_t *sram = fdt_getprop(dtbuf, opp, "opp-microvolt-sram", &len);
    assert(sram && len == 4 && fdt32_ld(sram) == 790000);
    const fdt32_t *power = fdt_getprop(dtbuf, opp, "opp-microwatt", &len);
    assert(power && len == 4 && fdt32_ld(power) > 0);
    assert(!strcmp(status_of(dtbuf, "/soc/mbox@292408000"), "okay"));
    assert(pmgr_enables == 1 && pmgr_disables == 1 && pmgr_off == 1);
}
static void t8122_25_no_intent(void)
{
    prepare_25(0, 0);
    run();
    assert(!strcmp(status_of(dtbuf, "/soc/gpu@292400000"), "disabled"));
    assert(!pmgr_enables);
}
static void t8122_25_no_fuse(void)
{
    prepare_25(1, 1);
    run();
    assert(!strcmp(status_of(dtbuf, "/soc/gpu@292400000"), "disabled"));
    assert(!pmgr_enables &&
           prop_len(dtbuf, "/soc/gpu@292400000", "apple,j613-25g83-gpu-handoff") < 0);
}
static void t8122_25_wrong_os(void)
{
    prepare_25(1, 0);
    os_firmware = fw_versions[V14_7];
    run();
    assert(!strcmp(status_of(dtbuf, "/soc/gpu@292400000"), "disabled"));
    assert(!pmgr_enables &&
           prop_len(dtbuf, "/soc/gpu@292400000", "apple,j613-25g83-gpu-handoff") < 0);
}
static void t8122_25_j615_refused(void)
{
    prepare_25(1, 0);
    static const char air15[] = "apple,j615\0apple,t8122";
    CHK(fdt_setprop(dtbuf, 0, "compatible", air15, sizeof(air15)));
    run();
    assert(!strcmp(status_of(dtbuf, "/soc/gpu@292400000"), "disabled"));
    assert(!pmgr_enables &&
           prop_len(dtbuf, "/soc/gpu@292400000", "apple,j613-25g83-gpu-handoff") < 0);
}
static void t8122_25_wrong_input_compat(void)
{
    prepare_25(1, 0);
    fdt32_t compat[] = {cpu_to_fdt32(14), cpu_to_fdt32(8), cpu_to_fdt32(3)};
    CHK(fdt_setprop(dtbuf, fdt_path_offset(dtbuf, "dcp"), "apple,firmware-compat", compat,
                    sizeof(compat)));
    run();
    assert(!strcmp(status_of(dtbuf, "/soc/gpu@292400000"), "disabled"));
    assert(!pmgr_enables &&
           prop_len(dtbuf, "/soc/gpu@292400000", "apple,j613-25g83-gpu-handoff") < 0);
}
static void t8122_25_missing_calibration(void)
{
    prepare_25(1, 0);
    hdel("/arm-io/sgx", "perf-states-sram");
    run();
    assert(!strcmp(status_of(dtbuf, "/soc/gpu@292400000"), "disabled"));
    assert(!pmgr_enables &&
           prop_len(dtbuf, "/soc/gpu@292400000", "apple,j613-25g83-gpu-handoff") < 0);
}
static void t8122_25_short_calibration(void)
{
    prepare_25(1, 0);
    u32 short_sram = 790;
    hset("/arm-io/sgx", "perf-states-sram", &short_sram, sizeof(short_sram));
    run();
    assert(!strcmp(status_of(dtbuf, "/soc/gpu@292400000"), "disabled"));
    assert(!pmgr_enables);
}
static void t8122_25_overflow_voltage(void)
{
    prepare_25(1, 0);
    struct perf_state sram[14] = {{0}};
    for (int i = 1; i < 14; i++)
        sram[i].volt = ~0u;
    hset("/arm-io/sgx", "perf-states-sram", sram, sizeof(sram));
    run();
    assert(!strcmp(status_of(dtbuf, "/soc/gpu@292400000"), "disabled"));
    assert(!pmgr_enables);
}
static void t8122_25_identity_failure(void)
{
    prepare_25(1, 0);
    mmio_set(SGX_BASE + G15_SGX_ID_VERSION, 0, 1);
    run();
    assert(!strcmp(status_of(dtbuf, "/soc/gpu@292400000"), "disabled"));
    assert(pmgr_enables == 1 && pmgr_disables == 1 && pmgr_off == 1);
}

/*
 * OS firmware 27.2 (26B123): iBoot loads the G15G firmware as three segments, the third a 32 KiB
 * __DATA_SHARED_RO right after __DATA that /arm-io/sgx also names (gfx-data-shared-ro-*). The
 * shape below is that of a J615's ADT on 26B123. No dcp 25G83 profile: the release routes here.
 */
#define T27_TEXT      0x10000944000UL
#define T27_DATA      0x10001878000UL
#define T27_TEXT_SIZE 0x64000
#define T27_DATA_SIZE 0xb4000
#define T27_RO_SIZE   0x8000
static void prepare_27(u32 data_flags, u64 ro_gap, u64 ro_prop_size, u64 rw_size, int segments)
{
    prepare_j613_standin_fuse(0, 0);
    static const char air15[] = "apple,j615\0apple,t8122";
    CHK(fdt_setprop(dtbuf, 0, "compatible", air15, sizeof(air15)));
    os_firmware = fw_versions[V27_2];
    hset("/arm-io/sgx", "compatible", "gpu,t8122", sizeof("gpu,t8122"));
    u64 ro = T27_DATA + T27_DATA_SIZE + ro_gap;
    struct adt_segment_ranges seg[3] = {
        {T27_TEXT, FW_VA, T27_TEXT, T27_TEXT_SIZE, 1},
        {T27_DATA, FW_VA + T27_TEXT_SIZE, T27_DATA, T27_DATA_SIZE, data_flags},
        {ro, FW_VA + T27_TEXT_SIZE + T27_DATA_SIZE, ro, T27_RO_SIZE, 0},
    };
    if (segments == 2)
        seg[1].unk = 0;
    hset("/arm-io/gfx-asc", "segment-ranges", seg, segments * sizeof(seg[0]));
    hset("/arm-io/gfx-asc/iop-gfx-nub", "segment-ranges", seg, segments * sizeof(seg[0]));
    static const char names3[] = "__TEXT;__DATA;__DATA_SHARED_RO";
    if (segments == 3)
        hset("/arm-io/gfx-asc", "segment-names", names3, sizeof(names3));
    hset_u64("/arm-io/sgx", "gfx-data-shared-ro-base", ro);
    hset_u64("/arm-io/sgx", "gfx-data-shared-ro-size", ro_prop_size);
    hset_u64("/arm-io/sgx", "gfx-data-shared-rw-base", 0);
    hset_u64("/arm-io/sgx", "gfx-data-shared-rw-size", rw_size);
}
static u64 t27_region_size(const char *name)
{
    int gpu = fdt_path_offset(dtbuf, "/soc/gpu@292400000"), len;
    int idx = fdt_stringlist_search(dtbuf, gpu, "memory-region-names", name);
    const fdt32_t *mr = fdt_getprop(dtbuf, gpu, "memory-region", &len);
    assert(idx >= 0 && mr && (idx + 1) * 4 <= len);
    int node = fdt_node_offset_by_phandle(dtbuf, fdt32_ld(mr + idx));
    const fdt64_t *reg = fdt_getprop(dtbuf, node, "reg", &len);
    assert(reg && len == 16);
    return fdt64_ld(reg + 1);
}
static void t27_refused(void)
{
    run();
    assert(!strcmp(status_of(dtbuf, "/soc/gpu@292400000"), "disabled"));
    assert(prop_len(dtbuf, "/soc/gpu@292400000", "apple,m3-handoff-version") < 0);
    assert(log_has("handoff not published; reserving the GPU firmware memory only"));
    assert(!pmgr_enables);
}
/* J516s on 26B123. The ADT has one voltage table for both clusters and no
 * FastDie target. Model the 14.x header location as empty for the 27.2 image.
 */
static const char t6030_27_b000[] = "A0EA5119-604D-3372-B38F-528F9E967970";
static const char t6030_27_a000[] = "3FC79C19-5D8B-3EE9-80FF-0F49FC416C00";
static const char t6030_27_unknown[] = "00000000-0000-0000-0000-000000000000";
static const struct {
    const char *name, *node, *adt_prefix;
    u64 base, size;
} t6030_27_ranges[] = {
    {"ttbs", "uat-ttbs@10", "gpu-region", 0x1047ffb8000, 0x4000},
    {"pagetables", "uat-pagetables@20", "gfx-shared-region", 0x1047ff78000, 0x40000},
    {"handoff", "uat-handoff@30", "gfx-handoff", 0x1047ff70000, 0x4000},
    {"shared-l2", "uat-pagetables-l2@40", "gfx-shared-l2-region", 0x1047ff74000, 0x4000},
    {"fw-text", "asc-firmware@100009f0000", NULL, 0x100009f0000, 0x60000},
    {"fw-data", "asc-firmware@10001918000", NULL, 0x10001918000, 0x134000},
};

static void prepare_t6030_27(const char *uuid)
{
    struct fixture f = t6030_fx;
    f.mbox_disabled = 1;
    prepare(&f);
    mock_pmgr_gates = true;
    mock_pmgr_set_mode_fail = 0;
    /* Route by the loaded image even if the OS version differs. */
    os_firmware = fw_versions[V14_8_3];
    fw_text = t6030_27_ranges[4].base;
    memset(fw_hdr, 0, sizeof(fw_hdr));
    mem_size_actual = 0x480000000;
    hset_u64("/chosen", "dram-size", mem_size_actual);
    hset("/arm-io/sgx", "compatible", "gpu,t6030", sizeof("gpu,t6030"));
    const u64 sgx_reg[] = {SGX_BASE, 0x32a4000, 0x290d00000, 0x16c000};
    const u64 asc_reg[] = {ASC_BASE, 0x6c000, 0x292050000, 0x6c000};
    hset("/arm-io/sgx", "reg", sgx_reg, sizeof(sgx_reg));
    hset("/arm-io/gfx-asc", "reg", asc_reg, sizeof(asc_reg));
    const struct perf_state core[] = {
        {0, 125},          {338000000, 650},  {618000000, 690},  {796000000, 710},
        {832000000, 750},  {924000000, 750},  {952000000, 825},  {1056000000, 825},
        {1064000000, 875}, {1182000000, 875}, {1182000000, 940}, {1312000000, 940},
        {1242000000, 975}, {1380000000, 975},
    };
    struct perf_state sram[ARRAY_SIZE(core)];
    for (size_t i = 0; i < ARRAY_SIZE(core); i++)
        sram[i] = (struct perf_state){core[i].freq, max(core[i].volt, 810)};
    hset_u32("/arm-io/sgx", "perf-state-count", ARRAY_SIZE(core));
    hset_u32("/arm-io/sgx", "gpu-num-perf-states", ARRAY_SIZE(core) - 1);
    hset_u32("/arm-io/sgx", "perf-state-table-count", 1);
    hset("/arm-io/sgx", "perf-states", core, sizeof(core));
    hset("/arm-io/sgx", "perf-states-sram", sram, sizeof(sram));

    /* hset keeps the property names by reference. */
    static char props[4][2][40];
    for (size_t i = 0; i < ARRAY_SIZE(props); i++) {
        snprintf(props[i][0], sizeof(props[i][0]), "%s-base", t6030_27_ranges[i].adt_prefix);
        snprintf(props[i][1], sizeof(props[i][1]), "%s-size", t6030_27_ranges[i].adt_prefix);
        hset_u64("/arm-io/sgx", props[i][0], t6030_27_ranges[i].base);
        hset_u64("/arm-io/sgx", props[i][1], t6030_27_ranges[i].size);
        int resv = fdt_path_offset(dtbuf, "/reserved-memory");
        char node[40];
        snprintf(node, sizeof(node), "%s", t6030_27_ranges[i].node);
        *strchr(node, '@') = 0;
        CHK(fdt_set_name(dtbuf, fdt_subnode_offset(dtbuf, resv, node), t6030_27_ranges[i].node));
    }

    const struct adt_segment_ranges seg[] = {
        {0x100009f0000, FW_VA, 0x100009f0000, 0x60000, 1},
        {0x10001918000, FW_VA + 0x60000, 0x10001918000, 0x12c000, 0x10},
        {0x10001a44000, FW_VA + 0x18c000, 0x10001a44000, 0x8000, 0},
    };
    static const char names[] = "__TEXT;__DATA;__DATA_SHARED_RO";
    const char *nub = "/arm-io/gfx-asc/iop-gfx-nub";
    hset("/arm-io/gfx-asc", "segment-names", names, sizeof(names));
    hset("/arm-io/gfx-asc", "segment-ranges", seg, sizeof(seg));
    hset(nub, "segment-ranges", seg, sizeof(seg));
    hset(nub, "uuid", uuid, strlen(uuid) + 1);
    hset_u32(nub, "coredump-copy-buffer", 0x8000);
    hset_u64("/arm-io/sgx", "gfx-data-shared-ro-base", seg[2].phys);
    hset_u64("/arm-io/sgx", "gfx-data-shared-ro-size", seg[2].size);
    hset_u64("/arm-io/sgx", "gfx-data-shared-rw-size", 0);

    CHK(fdt_setprop_string(dtbuf, fdt_path_offset(dtbuf, "/soc/mbox@292408000"), "compatible",
                           "apple,t6030-agx-asc-mailbox"));
    int ps = fdt_add_subnode(dtbuf, fdt_path_offset(dtbuf, "/soc"), "power-controller@gfx");
    CHK(ps);
    CHK(fdt_setprop_u32(dtbuf, ps, "phandle", 41));
    CHK(fdt_setprop_u32(dtbuf, fdt_path_offset(dtbuf, "gpu"), "power-domains", 41));
}

static void check_t6030_27_handoff(void)
{
    assert(!strcmp(status_of(dtbuf, "/soc/gpu@292400000"), "okay"));
    assert(!strcmp(status_of(dtbuf, "/soc/mbox@292408000"), "okay"));
    assert(prop_len(dtbuf, "/soc/power-controller@gfx", "apple,no-auto-pm") == 0);
    assert(prop_len(dtbuf, "/soc/gpu@292400000", "apple,pmp") < 0);
    assert(prop_len(dtbuf, "/soc/gpu@292400000", "apple,fast-die0-target") < 0);
    assert(gpu_u32("apple,g16-handoff-version") == 2);
    assert(gpu_u32("apple,coredump-copy-buffer") == 0x8000);

    int gpu = fdt_path_offset(dtbuf, "gpu"), len;
    static const char names[] = "ttbs\0pagetables\0handoff\0shared-l2\0fw-text\0fw-data";
    const char *actual = fdt_getprop(dtbuf, gpu, "memory-region-names", &len);
    assert(actual && len == sizeof(names) && !memcmp(actual, names, sizeof(names)));
    const fdt32_t *regions = gpu_prop("memory-region", &len);
    assert(regions && len == sizeof(*regions) * ARRAY_SIZE(t6030_27_ranges));
    for (size_t i = 0; i < ARRAY_SIZE(t6030_27_ranges); i++) {
        int node = fdt_node_offset_by_phandle(dtbuf, fdt32_ld(regions + i));
        CHK(node);
        assert(fdt_getprop(dtbuf, node, "no-map", &len) && len == 0);
        const fdt64_t *reg = fdt_getprop(dtbuf, node, "reg", &len);
        assert(reg && len == 16 && fdt64_ld(reg) == t6030_27_ranges[i].base &&
               fdt64_ld(reg + 1) == t6030_27_ranges[i].size);
    }
    const fdt64_t *vas = fdt_getprop(dtbuf, gpu, "apple,firmware-segment-vas", &len);
    assert(vas && len == 24 && fdt64_ld(vas) == FW_VA && fdt64_ld(vas + 1) == FW_VA + 0x60000 &&
           fdt64_ld(vas + 2) == FW_VA + 0x18c000);
    const fdt32_t *flags = gpu_prop("apple,firmware-segment-flags", &len);
    assert(flags && len == 12 && fdt32_ld(flags) == 1 && fdt32_ld(flags + 1) == 0x10 &&
           fdt32_ld(flags + 2) == 0);
    const char *const versions[] = {"apple,firmware-compat", "apple,firmware-version"};
    for (size_t i = 0; i < ARRAY_SIZE(versions); i++) {
        const fdt32_t *v = fdt_getprop(dtbuf, gpu, versions[i], &len);
        assert(v && len == 12 && fdt32_ld(v) == 27 && fdt32_ld(v + 1) == 2 && !fdt32_ld(v + 2));
    }
    CHK(fdt_path_offset(dtbuf, "/opp-table-gpu/opp13"));
    int opp = fdt_path_offset(dtbuf, "/opp-table-gpu/opp01");
    const fdt32_t *sram = fdt_getprop(dtbuf, opp, "opp-microvolt-sram", &len);
    assert(sram && len == 8 && fdt32_ld(sram) == 810000 && fdt32_ld(sram + 1) == 810000);
    assert(pmgr_enables == 1 && pmgr_disables == 0 && gfx_ps == 0 && !unguarded_faults);
}

/*
 * T6031 (J516c) on 26B123: the G15C image as three segments, the numbered firmware nub, four
 * voltage tables and no power-management values at all (the 27.2 runtime reads the ADT itself).
 * The physical layout is synthetic; the segment sizes and the image identities are those of the
 * two builds of armfw_g15c.im4p in Apple's restore image.
 */
#ifdef G15_NEW
#define T31_SGX 0x408000000UL
#define T31_ASC 0x40a400000UL
static const char t6031_27_b000[] = "72FEEEBD-EBEE-3556-99FE-9CF5922235F2";
static const char t6031_27_a000[] = "87E2E970-B383-304E-BE0A-9D6888A8379B";
#define T31_TEXT 0x100009f0000UL
#define T31_NUB  "/arm-io/gfx-asc/iop-gfx-nub0"
static struct adt_segment_ranges t31_seg[3];

static void t31_set_header(const char *uuid)
{
    memset(fw_hdr, 0, sizeof(fw_hdr));
    fw_hdr_off = 0x200;
    fw_hdr[0] = 0x1400021a;
    fw_hdr[1] = 0x64697575;
    fw_hdr[2] = 5;
    u8 *bytes = (u8 *)&fw_hdr[5];
    for (int i = 0, n = 0; uuid[i]; i++) {
        int digit = gfx_fw_hex_digit(uuid[i]);
        if (digit < 0)
            continue;
        bytes[n / 2] = bytes[n / 2] << 4 | digit;
        n++;
    }
    fw_hdr[11] = 0x5c30a;
    fw_hdr[12] = 0x231;
    fw_hdr[13] = 0x60000;
}

static void t31_set_segments(int count)
{
    hset("/arm-io/gfx-asc", "segment-ranges", t31_seg, count * sizeof(t31_seg[0]));
    hset(T31_NUB, "segment-ranges", t31_seg, count * sizeof(t31_seg[0]));
}

static void prepare_t6031_27(const char *uuid)
{
    static const struct fixture f = {T6031, "apple,agx-t6031", "aurora,t6031-gpu", 4, 1, 65536};
    /* As T6030's image: the same segment sizes and the same UAT regions */
    prepare_t6030_27(t6030_27_unknown);
    fx = f;
    chip_id = T6031;
    mem_size_actual = 0x480000000;
    os_firmware = fw_versions[V27_2];
    log_len = trace_len = 0;

    static const char board[] = "apple,j516c\0apple,t6031\0apple,arm-platform";
    CHK(fdt_setprop(dtbuf, 0, "compatible", board, sizeof(board)));
    int chosen = fdt_path_offset(dtbuf, "/chosen");
    CHK(fdt_delprop(dtbuf, chosen, "aurora,t6030-gpu"));
    CHK(fdt_setprop_string(dtbuf, chosen, "aurora,t6031-gpu", "1"));
    int gpu = fdt_path_offset(dtbuf, "gpu");
    CHK(fdt_setprop_string(dtbuf, gpu, "compatible", "apple,agx-t6031"));
    fdt64_t reg[4] = {cpu_to_fdt64(T31_ASC), cpu_to_fdt64(0x6c000), cpu_to_fdt64(T31_SGX),
                      cpu_to_fdt64(0x3fdc000)};
    CHK(fdt_setprop(dtbuf, gpu, "reg", reg, sizeof(reg)));
    fdt32_t mr[4] = {cpu_to_fdt32(12), cpu_to_fdt32(11), cpu_to_fdt32(10), cpu_to_fdt32(13)};
    static const char mrn[] = "ttbs\0pagetables\0handoff\0pagetables-l2";
    CHK(fdt_setprop(dtbuf, gpu, "memory-region", mr, sizeof(mr)));
    CHK(fdt_setprop(dtbuf, gpu, "memory-region-names", mrn, sizeof(mrn)));
    CHK(fdt_setprop_string(dtbuf, fdt_path_offset(dtbuf, "/soc/mbox@292408000"), "compatible",
                           "apple,t6031-agx-asc-mailbox"));

    /* The ADT numbers the nub: iop-gfx-nub does not exist */
    hnode("/arm-io/gfx-asc/iop-gfx-nub")->path = "/arm-io/gfx-asc/renamed";
    hset("/arm-io/sgx", "compatible", "gpu,t6031", sizeof("gpu,t6031"));
    const u64 sgx_reg[] = {T31_SGX, 0x3fdc000, T31_SGX + 0xd00000, 0x16c000};
    const u64 asc_reg[] = {T31_ASC, 0x6c000, 0x40a050000, 0x60000};
    hset("/arm-io/sgx", "reg", sgx_reg, sizeof(sgx_reg));
    hset("/arm-io/gfx-asc", "reg", asc_reg, sizeof(asc_reg));
    t31_seg[0] = (struct adt_segment_ranges){T31_TEXT, FW_VA, T31_TEXT, 0x60000, 1};
    t31_seg[1] = (struct adt_segment_ranges){0x10001918000, FW_VA + 0x60000, 0x10001918000,
                                             0x12c000, 0x10};
    t31_seg[2] = (struct adt_segment_ranges){0x10001a44000, FW_VA + 0x18c000, 0x10001a44000,
                                             0x8000, 0};
    t31_set_segments(3);
    hset(T31_NUB, "uuid", uuid, strlen(uuid) + 1);
    hset_u32(T31_NUB, "pre-loaded", 1);
    hset_u32(T31_NUB, "coredump-copy-buffer", 0x8000);
    t31_set_header(uuid);

    mmio_set(T31_SGX + 0xd04000, 0x07041100, 0);
    mmio_set(T31_SGX + 0xd04010, 0x0021040a, 0);
    mmio_set(T31_SGX + 0xd04014, 0x00040404, 0);
    mmio_set(T31_SGX + 0xe01500, 0xffffffff, 0);
    mmio_set(T31_SGX + 0xe01504, 0xff, 0);
    mmio_set(T31_SGX + 0xe01508, 0, 0);
    afr_ps = ps_active | ps_auto; /* AFR is always on */
}

static const char *t31_image_str(const char *name)
{
    int node = fdt_path_offset(dtbuf, "/chosen/aurora,t6031-gpu-image");
    assert(node >= 0);
    const char *s = fdt_getprop(dtbuf, node, name, NULL);
    return s ? s : "";
}

static u32 t31_identity_result(void)
{
    int node = fdt_path_offset(dtbuf, "/chosen/aurora,t6031-gpu-powered-identity"), len;
    assert(node >= 0);
    const fdt32_t *v = fdt_getprop(dtbuf, node, "probe-result", &len);
    assert(v && len == 4);
    return fdt32_ld(v);
}

/* The GPU's power closure is as it was found, whatever happened */
static void t31_closure_as_found(void)
{
    assert(gfx_ps == 0 && afr_ps == (ps_active | ps_auto) && !unguarded_faults);
}

static char *t31_opps, *t31_resv; /* the OPP table and the reservations as the DT had them */
static void t31_run(void)
{
    t31_opps = dump_path(dtbuf, "/opp-table-gpu");
    t31_resv = dump_path(dtbuf, "/reserved-memory");
    assert(run() == 0);
    /* Nothing of the 14.x setup: no operating points, no stand-ins, no power values */
    assert(!strcmp(t31_opps, dump_path(dtbuf, "/opp-table-gpu")));
    assert(!log_has("stand-in"));
    assert(prop_len(dtbuf, "/soc/gpu@292400000", "aurora,t6031-gpu-standin") < 0);
    t31_closure_as_found();
}

static void check_t6031_27_handoff(void)
{
    const char *gpu_path = "/soc/gpu@292400000";
    assert(!strcmp(status_of(dtbuf, gpu_path), "okay"));
    assert(!strcmp(status_of(dtbuf, "/soc/mbox@292408000"), "okay"));
    assert(prop_len(dtbuf, "/soc/power-controller@gfx", "apple,no-auto-pm") == 0);
    assert(prop_len(dtbuf, gpu_path, "apple,m3-handoff-version") < 0);
    assert(gpu_u32("apple,g16-handoff-version") == 2);
    assert(gpu_u32("apple,coredump-copy-buffer") == 0x8000);
    assert(!strcmp(t31_image_str("firmware-family"), "27.2"));
    assert(!strcmp(t31_image_str("family-check"), "passed"));
    assert(t31_identity_result() == T8122_ID_PASS);

    /* The DT's pagetables-l2 entry stays first, as an alias of shared-l2 */
    int gpu = fdt_path_offset(dtbuf, "gpu"), len;
    static const char names[] =
        "pagetables-l2\0ttbs\0pagetables\0handoff\0shared-l2\0fw-text\0fw-data";
    const char *actual = fdt_getprop(dtbuf, gpu, "memory-region-names", &len);
    assert(actual && len == sizeof(names) && !memcmp(actual, names, sizeof(names)));
    const fdt32_t *regions = gpu_prop("memory-region", &len);
    assert(regions && len == 7 * 4 && regions[0] == regions[4]);
    for (size_t i = 0; i < ARRAY_SIZE(t6030_27_ranges); i++) {
        int node = fdt_node_offset_by_phandle(dtbuf, fdt32_ld(regions + 1 + i));
        CHK(node);
        assert(fdt_getprop(dtbuf, node, "no-map", &len) && len == 0);
        const fdt64_t *reg = fdt_getprop(dtbuf, node, "reg", &len);
        assert(reg && len == 16 && fdt64_ld(reg) == t6030_27_ranges[i].base &&
               fdt64_ld(reg + 1) == t6030_27_ranges[i].size);
    }
    const fdt64_t *vas = fdt_getprop(dtbuf, gpu, "apple,firmware-segment-vas", &len);
    assert(vas && len == 24 && fdt64_ld(vas) == FW_VA && fdt64_ld(vas + 1) == FW_VA + 0x60000 &&
           fdt64_ld(vas + 2) == FW_VA + 0x18c000);
    const char *const versions[] = {"apple,firmware-compat", "apple,firmware-version"};
    for (size_t i = 0; i < ARRAY_SIZE(versions); i++) {
        const fdt32_t *v = fdt_getprop(dtbuf, gpu, versions[i], &len);
        assert(v && len == 12 && fdt32_ld(v) == 27 && fdt32_ld(v + 1) == 2 && !fdt32_ld(v + 2));
    }
    assert(log_has("T6031 firmware 27.2 handoff published, GPU enabled"));
}

/*
 * As without the handoff: nothing enabled, nothing marked. A refused 27.2 handoff keeps, as on
 * T6030 and T8122, the preloaded firmware out of System RAM (here its __TEXT, unless even that
 * failed); an image routed to the 14.x setup reserves nothing.
 */
static void check_t6031_27_refused(void)
{
    const char *gpu_path = "/soc/gpu@292400000";
    assert(!strcmp(status_of(dtbuf, gpu_path), "disabled"));
    assert(!strcmp(status_of(dtbuf, "/soc/mbox@292408000"), "disabled"));
    assert(prop_len(dtbuf, "/soc/power-controller@gfx", "apple,no-auto-pm") < 0);
    assert(prop_len(dtbuf, gpu_path, "apple,g16-handoff-version") < 0);
    assert(prop_len(dtbuf, gpu_path, "apple,firmware-segment-vas") < 0);
    if (log_has("T6031 27.2 handoff not published")) {
        assert(log_has("GPU left disabled; reserving the GPU firmware memory only"));
        char text[64];
        snprintf(text, sizeof(text), "/reserved-memory/asc-firmware@%llx",
                 (unsigned long long)T31_TEXT);
        assert(fdt_path_offset(dtbuf, text) >= 0 ||
               log_has("T6031 could not reserve all of the GPU firmware memory"));
    } else {
        assert(!strcmp(t31_resv, dump_path(dtbuf, "/reserved-memory")));
    }
    int len;
    const fdt32_t *compat = gpu_prop("apple,firmware-compat", &len);
    assert(!compat || (len == 12 && !fdt32_ld(compat)));
}

static void assert_node_available(int node)
{
    int len;
    const char *status = fdt_getprop(dtbuf, node, "status", &len);
    assert(!status || (len == 5 && !strcmp(status, "okay")) || (len == 3 && !strcmp(status, "ok")));
}

/* Every UAT region and preloaded firmware segment in prepare_t6031_27() is reserved with no-map. */
static void check_t6031_27_reserved_all(void)
{
    assert(log_has("T6031 27.2 handoff not published"));
    assert(log_has("GPU left disabled; reserving the GPU firmware memory only"));
    assert(!log_has("T6031 could not reserve all of the GPU firmware memory"));
    for (size_t i = 0; i < 4; i++) {
        char path[80];
        int len;
        snprintf(path, sizeof(path), "/reserved-memory/%s", t6030_27_ranges[i].node);
        int node = fdt_path_offset(dtbuf, path);
        CHK(node);
        assert_node_available(node);
        assert(fdt_getprop(dtbuf, node, "no-map", &len) && len == 0);
        const fdt64_t *reg = fdt_getprop(dtbuf, node, "reg", &len);
        assert(reg && len == 16 && fdt64_ld(reg) == t6030_27_ranges[i].base &&
               fdt64_ld(reg + 1) == t6030_27_ranges[i].size);
    }
    for (size_t i = 0; i < ARRAY_SIZE(t31_seg); i++) {
        char path[80];
        int len;
        snprintf(path, sizeof(path), "/reserved-memory/asc-firmware@%llx",
                 (unsigned long long)t31_seg[i].phys);
        int node = fdt_path_offset(dtbuf, path);
        CHK(node);
        assert_node_available(node);
        assert(fdt_getprop(dtbuf, node, "no-map", &len) && len == 0);
        const fdt64_t *reg = fdt_getprop(dtbuf, node, "reg", &len);
        assert(reg && len == 16 && fdt64_ld(reg) == t31_seg[i].phys &&
               fdt64_ld(reg + 1) == ALIGN_UP((u64)t31_seg[i].size, SZ_16K));
    }
}

static void t6031_27_handoff(void)
{
    prepare_t6031_27(t6031_27_b000);
    t31_run();
    check_t6031_27_handoff();
    assert(log_has("identified image g15c 27.2 b000"));
    assert(pmgr_enables == 1);
}

static void t6031_27_handoff_a000(void)
{
    prepare_t6031_27(t6031_27_a000);
    t31_run();
    check_t6031_27_handoff();
    assert(log_has("identified image g15c 27.2 a000"));
}

/* An image this chip does not list, its own header and the ADT agreeing on it */
static void t6031_27_unknown_image(void)
{
    prepare_t6031_27(t6030_27_b000);
    t31_run();
    check_t6031_27_refused();
    assert(!strcmp(t31_image_str("firmware-family"), "unknown"));
    assert(!strcmp(t31_image_str("family-check"), "not a known 27.2 image of this chip"));
}

/* The loaded image is not the one the ADT names */
static void t6031_27_header_uuid(void)
{
    prepare_t6031_27(t6031_27_b000);
    t31_set_header(t6031_27_a000);
    t31_run();
    check_t6031_27_refused();
    assert(!strcmp(t31_image_str("family-check"), "the header's UUID is not the ADT's"));
}

static void t6031_27_header_text_size(void)
{
    prepare_t6031_27(t6031_27_b000);
    fw_hdr[13] = 0x5c000;
    fw_hdr[11] = 0x5b000;
    t31_run();
    check_t6031_27_refused();
    assert(!strcmp(t31_image_str("family-check"), "the header's text size is not the ADT's"));
}

static void t6031_27_header_branch(void)
{
    prepare_t6031_27(t6031_27_b000);
    fw_hdr[0] = 0xd503201f; /* not a branch */
    t31_run();
    check_t6031_27_refused();
    assert(log_has("no 27.2 header at 0x100009f0200: other words (d503201f 64697575 00000005)"));
    assert(!strcmp(t31_image_str("family-check"), "no readable image-info header"));
}

/* A __TEXT inside a TrustZone carveout is never read */
static void t6031_27_header_carveout(void)
{
    prepare_t6031_27(t6031_27_b000);
    mcc_carveouts[0].base = T31_TEXT;
    mcc_carveouts[0].size = 0x4000;
    t31_run();
    check_t6031_27_refused();
    assert(!strcmp(t31_image_str("family-check"), "no readable image-info header"));
    assert(log_has("no 27.2 header at 0x100009f0200: not plain DRAM"));
    assert(!strstr(trace_buf, "read32 fw+"));
}

/* The image is identified whatever the segment count, but two are not the 27.2 runtime's layout */
static void t6031_27_two_segments(void)
{
    prepare_t6031_27(t6031_27_b000);
    t31_seg[1].unk = 0;
    t31_set_segments(2);
    static const char names[] = "__TEXT;__DATA";
    hset("/arm-io/gfx-asc", "segment-names", names, sizeof(names));
    t31_run();
    check_t6031_27_refused();
    assert(!strcmp(t31_image_str("firmware-family"), "27.2"));
    assert(log_has("handoff not published, GPU left disabled"));
}

/* Nor four, whatever they are */
static void t6031_27_four_segments(void)
{
    prepare_t6031_27(t6031_27_b000);
    struct adt_segment_ranges seg[4] = {t31_seg[0], t31_seg[1], t31_seg[2], t31_seg[2]};
    hset("/arm-io/gfx-asc", "segment-ranges", seg, sizeof(seg));
    hset(T31_NUB, "segment-ranges", seg, sizeof(seg));
    t31_run();
    check_t6031_27_refused();
    assert(!strcmp(t31_image_str("firmware-family"), "27.2"));
    assert(log_has("handoff not published, GPU left disabled"));
}

/* A segment list that is not whole segments is not read */
static void t6031_27_odd_segments(void)
{
    prepare_t6031_27(t6031_27_b000);
    hset("/arm-io/gfx-asc", "segment-ranges", t31_seg, sizeof(t31_seg) - 4);
    t31_run();
    check_t6031_27_refused();
    assert(!strcmp(t31_image_str("family-check"), "no readable image-info header"));
}

static void t6031_27_nub_segments(void)
{
    prepare_t6031_27(t6031_27_b000);
    t31_seg[1].phys += 0x4000;
    hset(T31_NUB, "segment-ranges", t31_seg, sizeof(t31_seg));
    t31_run();
    check_t6031_27_refused();
    assert(log_has("segment-ranges missing or unlike iop-gfx-nub"));
}

static void t6031_27_identity_mismatch(void)
{
    prepare_t6031_27(t6031_27_b000);
    mmio_set(T31_SGX + 0xd04000, 0x07031100, 0);
    t31_run();
    check_t6031_27_refused();
    check_t6031_27_reserved_all();
    assert(t31_identity_result() == T8122_ID_MISMATCH);
    assert(log_has("handoff not published, GPU left disabled"));
}

static void t6031_27_identity_fault(void)
{
    prepare_t6031_27(t6031_27_b000);
    mmio_set(T31_SGX + 0xe01504, 0, 1);
    t31_run();
    check_t6031_27_refused();
    check_t6031_27_reserved_all();
    assert(t31_identity_result() == T8122_ID_READ_FAULT);
}

static void t6031_27_coredump_absent(void)
{
    prepare_t6031_27(t6031_27_b000);
    hdel(T31_NUB, "coredump-copy-buffer");
    t31_run();
    check_t6031_27_refused();
    check_t6031_27_reserved_all();
    assert(log_has("coredump-copy-buffer absent, GPU left disabled"));
}

static void t6031_27_other_mailbox(void)
{
    prepare_t6031_27(t6031_27_b000);
    CHK(fdt_setprop_string(dtbuf, fdt_path_offset(dtbuf, "/soc/mbox@292408000"), "compatible",
                           "apple,asc-mailbox-v4"));
    t31_run();
    check_t6031_27_refused();
    check_t6031_27_reserved_all();
    assert(log_has("not an AGX ASC mailbox"));
}

static void t6031_27_dt_window(void)
{
    prepare_t6031_27(t6031_27_b000);
    fdt64_t reg[4] = {cpu_to_fdt64(T31_ASC), cpu_to_fdt64(0x6c000), cpu_to_fdt64(T31_SGX + 0x4000),
                      cpu_to_fdt64(0x3fd8000)};
    CHK(fdt_setprop(dtbuf, fdt_path_offset(dtbuf, "gpu"), "reg", reg, sizeof(reg)));
    t31_run();
    check_t6031_27_refused();
    check_t6031_27_reserved_all();
    assert(log_has("do not match ADT"));
}

/* Without the opt-in nothing is read, powered or published, as on 14.x */
static void t6031_27_not_armed(void)
{
    prepare_t6031_27(t6031_27_b000);
    CHK(fdt_setprop_string(dtbuf, fdt_path_offset(dtbuf, "/chosen"), "aurora,t6031-gpu", "0"));
    t31_run();
    check_t6031_27_refused();
    assert(!pmgr_enables && !trace_len);
    assert(fdt_path_offset(dtbuf, "/chosen/aurora,t6031-gpu-image") < 0);
    check_t6031_27_reserved_all();
}

/*
 * The default of the M3 Max boards without a switch of their own (J514C, J514M, J516M): the GPU
 * for a known 27.2 image beside a display that was handed over. In every other case the Mac starts
 * as it did without the default: dt_set_gpu() returns 0, the GPU and its mailbox are disabled, no
 * GPU register is read, the display nodes are what the display handoff left, and the GPU
 * firmware's memory is kept from Linux.
 */
static const char m3max_dcp[] = "/soc/dcp@386c00000";
static char *m3max_display;

static void prepare_m3max_default(u32 chip, const char *board)
{
    char compat[64];
    const char *soc = chip == T6034 ? "apple,t6034" : "apple,t6031";
    prepare_t6031_27(t6031_27_b000);
    int len = snprintf(compat, sizeof(compat), "%s%c%s", board, 0, soc) + 1;
    CHK(fdt_setprop(dtbuf, 0, "compatible", compat, len));
    CHK(fdt_delprop(dtbuf, fdt_path_offset(dtbuf, "/chosen"), "aurora,t6031-gpu"));
    if (chip == T6034) {
        chip_id = T6034;
        fx.chip = T6034;
        CHK(fdt_setprop_string(dtbuf, fdt_path_offset(dtbuf, "gpu"), "compatible",
                               "apple,agx-t6034"));
        hset("/arm-io/sgx", "compatible", "gpu,t6034", sizeof("gpu,t6034"));
        mmio_set(T31_SGX + 0xe01500, 0x5ed7f5fd, 0); /* 30 of 40 cores */
        mmio_set(T31_SGX + 0xe01504, 0x7b, 0);
    }
    /* As kboot_display_handoff.c leaves it: marked, still disabled for the kernel's gate */
    int dcp = fdt_add_subnode(dtbuf, fdt_path_offset(dtbuf, "/soc"), "dcp@386c00000");
    CHK(dcp);
    CHK(fdt_setprop_string(dtbuf, dcp, "status", "disabled"));
    CHK(fdt_setprop_u32(dtbuf, dcp, "apple,t6031-handoff", 1));
    CHK(fdt_setprop_string(dtbuf, fdt_path_offset(dtbuf, "/aliases"), "dcp", m3max_dcp));
}

static void m3max_run(void)
{
    m3max_display = dump_path(dtbuf, m3max_dcp);
    t31_run();
    assert(!strcmp(m3max_display, dump_path(dtbuf, m3max_dcp)));
}

static void m3max_starts_as_before(bool powered)
{
    m3max_run();
    assert(!strcmp(status_of(dtbuf, "/soc/gpu@292400000"), "disabled"));
    assert(!strcmp(status_of(dtbuf, "/soc/mbox@292408000"), "disabled"));
    assert(prop_len(dtbuf, "/soc/gpu@292400000", "apple,g16-handoff-version") < 0);
    assert(prop_len(dtbuf, "/soc/gpu@292400000", "apple,firmware-segment-vas") < 0);
    assert(log_has("GPU left disabled; reserving the GPU firmware memory only"));
    assert(!log_has("could not reserve all"));
    for (size_t i = 0; i < ARRAY_SIZE(t31_seg); i++) {
        char path[80];
        int len;
        snprintf(path, sizeof(path), "/reserved-memory/asc-firmware@%llx",
                 (unsigned long long)t31_seg[i].phys);
        int node = fdt_path_offset(dtbuf, path);
        CHK(node);
        assert(fdt_getprop(dtbuf, node, "no-map", &len) && len == 0);
    }
    assert(powered == !!pmgr_enables);
}

static const struct {
    u32 chip;
    const char *board, *gpu_switch, *dcp_switch;
} m3max_boards[] = {
    {T6031, "apple,j514c", "aurora,t6031-gpu", "aurora,t6031-dcp"},
    {T6034, "apple,j514m", "aurora,t6034-gpu", "aurora,t6034-dcp"},
    {T6034, "apple,j516m", "aurora,t6034-gpu", "aurora,t6034-dcp"},
};

#define FOR_M3MAX(i)                                                                               \
    for (size_t i = 0; i < ARRAY_SIZE(m3max_boards) &&                                             \
                       (prepare_m3max_default(m3max_boards[i].chip, m3max_boards[i].board), 1);    \
         i++)

static void m3max_chosen(const char *name, const char *value)
{
    CHK(fdt_setprop_string(dtbuf, fdt_path_offset(dtbuf, "/chosen"), name, value));
}

static void m3max_27_default(void)
{
    FOR_M3MAX(i) {
        m3max_run();
        assert(!strcmp(status_of(dtbuf, "/soc/gpu@292400000"), "okay"));
        assert(!strcmp(status_of(dtbuf, "/soc/mbox@292408000"), "okay"));
        assert(gpu_u32("apple,g16-handoff-version") == 2);
        assert(prop_len(dtbuf, "/soc/gpu@292400000", "apple,m3-handoff-version") < 0);
        assert(log_has(m3max_boards[i].chip == T6034
                           ? "T6034 firmware 27.2 handoff published, GPU enabled"
                           : "T6031 firmware 27.2 handoff published, GPU enabled"));
    }
}

/* The native display was not handed over, by any of the ways its marker can be missing */
static void m3max_27_no_display(void)
{
    FOR_M3MAX(i) {
        CHK(fdt_delprop(dtbuf, fdt_path_offset(dtbuf, m3max_dcp), "apple,t6031-handoff"));
        m3max_starts_as_before(false);
    }
    FOR_M3MAX(i) {
        CHK(fdt_setprop_u32(dtbuf, fdt_path_offset(dtbuf, m3max_dcp), "apple,t6031-handoff", 2));
        m3max_starts_as_before(false);
    }
    FOR_M3MAX(i) {
        CHK(fdt_delprop(dtbuf, fdt_path_offset(dtbuf, "/aliases"), "dcp"));
        m3max_starts_as_before(false);
    }
}

static void m3max_27_owner_off(void)
{
    FOR_M3MAX(i) {
        m3max_chosen(m3max_boards[i].gpu_switch, "0");
        m3max_starts_as_before(false);
    }
    FOR_M3MAX(i) {
        m3max_chosen("aurora,m3-defaults", "0");
        m3max_starts_as_before(false);
    }
    FOR_M3MAX(i) {
        mock_config_lost = true;
        m3max_starts_as_before(false);
        mock_config_lost = false;
    }
}

/* The image iBoot loaded is not one this chip is known to run */
static void m3max_27_other_image(void)
{
    FOR_M3MAX(i) {
        hset(T31_NUB, "uuid", t6030_27_b000, strlen(t6030_27_b000) + 1);
        t31_set_header(t6030_27_b000);
        m3max_starts_as_before(false);
    }
    FOR_M3MAX(i) {
        t31_set_header(t6031_27_a000); /* the ADT names b000 */
        m3max_starts_as_before(false);
    }
    FOR_M3MAX(i) {
        fw_hdr[0] = 0xd503201f; /* no image header */
        m3max_starts_as_before(false);
    }
    FOR_M3MAX(i) {
        /* and the owner's own switch does not get the GPU of an unknown image powered either */
        m3max_chosen(m3max_boards[i].gpu_switch, "1");
        t31_set_header(t6031_27_a000);
        m3max_starts_as_before(false);
    }
}

/* The hardware is not the GPU this chip has, or does not answer */
static void m3max_27_other_gpu(void)
{
    FOR_M3MAX(i) {
        mmio_set(T31_SGX + 0xd04000, 0x07031100, 0); /* another GPU variant */
        m3max_starts_as_before(true);
    }
    FOR_M3MAX(i) {
        mmio_set(T31_SGX + 0xd04000, 0, 1); /* the read faults */
        m3max_starts_as_before(true);
    }
}

/* The ADT does not describe the GPU's memory as the handoff needs it */
static void m3max_27_adt_mismatch(void)
{
    FOR_M3MAX(i) {
        t31_seg[2].size = 0x4000; /* not what it was, still three segments */
        t31_seg[2].iova += 0x4000;
        t31_set_segments(3);
        m3max_starts_as_before(true);
    }
    FOR_M3MAX(i) {
        CHK(fdt_setprop_string(dtbuf, fdt_path_offset(dtbuf, "/soc/mbox@292408000"), "compatible",
                               "apple,asc-mailbox-v4"));
        m3max_starts_as_before(true);
    }
}

/*
 * However the GPU of an M3 Max or M3 Ultra stays off on 27.2, its firmware's memory is kept from
 * Linux and nothing is powered: no switch, the owner's =0, and an owner's =1 for an image that is
 * not known (the T6032 has no 27.2 setup at all).
 */
static void m3max_27_off_reserves(void)
{
    static const struct {
        u32 chip;
        const char *board, *soc, *gpu, *sgx, *optin;
    } macs[] = {
        {T6031, "apple,j514c", "apple,t6031", "apple,agx-t6031", "gpu,t6031", "aurora,t6031-gpu"},
        {T6034, "apple,j514m", "apple,t6034", "apple,agx-t6034", "gpu,t6034", "aurora,t6034-gpu"},
        {T6034, "apple,j516m", "apple,t6034", "apple,agx-t6034", "gpu,t6034", "aurora,t6034-gpu"},
        {T6032, "apple,j575d", "apple,t6032", "apple,agx-t6032", "gpu,t6032", "aurora,t6032-gpu"},
    };
    static const char *const switches[] = {NULL, "0", "1"};
    /* Every switch with 27.2, then with a version that is not in the table */
    for (size_t m = 0; m < ARRAY_SIZE(macs); m++)
        for (size_t k = 0; k < 2 * ARRAY_SIZE(switches); k++) {
            const char *value = switches[k % ARRAY_SIZE(switches)];
            prepare_t6031_27(t6031_27_b000);
            if (k >= ARRAY_SIZE(switches))
                os_firmware = fw_versions[V_UNKNOWN];
            char compat[64];
            int len = snprintf(compat, sizeof(compat), "%s%c%s", macs[m].board, 0, macs[m].soc) + 1;
            int chosen = fdt_path_offset(dtbuf, "/chosen");
            CHK(fdt_delprop(dtbuf, chosen, "aurora,t6031-gpu"));
            if (value)
                CHK(fdt_setprop_string(dtbuf, chosen, macs[m].optin, value));
            CHK(fdt_setprop(dtbuf, 0, "compatible", compat, len));
            CHK(fdt_setprop_string(dtbuf, fdt_path_offset(dtbuf, "gpu"), "compatible",
                                   macs[m].gpu));
            hset("/arm-io/sgx", "compatible", macs[m].sgx, strlen(macs[m].sgx) + 1);
            t31_set_header(t6031_27_a000); /* the ADT names b000 */
            chip_id = fx.chip = macs[m].chip;
            t31_run();
            assert(!pmgr_enables);
            assert(!strcmp(status_of(dtbuf, "/soc/gpu@292400000"), "disabled"));
            assert(!strcmp(status_of(dtbuf, "/soc/mbox@292408000"), "disabled"));
            assert(prop_len(dtbuf, "/soc/gpu@292400000", "apple,firmware-segment-vas") < 0);
            assert(!log_has("could not reserve all of the GPU firmware memory"));
            for (size_t i = 0; i < ARRAY_SIZE(t31_seg) + 4; i++) {
                char path[80];
                if (i < 4)
                    snprintf(path, sizeof(path), "/reserved-memory/%s", t6030_27_ranges[i].node);
                else
                    snprintf(path, sizeof(path), "/reserved-memory/asc-firmware@%llx",
                             (unsigned long long)t31_seg[i - 4].phys);
                int node = fdt_path_offset(dtbuf, path);
                CHK(node);
                assert_node_available(node);
                assert(fdt_getprop(dtbuf, node, "no-map", &len) && len == 0);
            }
        }
}

/* A handoff that does not fit in the device tree leaves it as it was, and boots */
static void t6031_27_small_dt(void)
{
    prepare_t6031_27(t6031_27_b000);
    CHK(fdt_pack(dtbuf));
    CHK(fdt_open_into(dtbuf, dtbuf, fdt_totalsize(dtbuf) + 0x400));
    t31_run();
    check_t6031_27_refused();
    assert(log_has("handoff not published, GPU left disabled"));
}

/*
 * A fully-described 27.2 fixture that is deliberately refused must disable an initially enabled
 * GPU node and reserve every expected UAT and firmware range with no incomplete-reservation log.
 */
static void t6031_27_refused_reserves_all(void)
{
    prepare_t6031_27(t6031_27_b000);
    CHK(fdt_setprop_string(dtbuf, fdt_path_offset(dtbuf, "gpu"), "status", "okay"));
    CHK(fdt_setprop_string(dtbuf, fdt_path_offset(dtbuf, "/soc/mbox@292408000"), "compatible",
                           "apple,asc-mailbox-v4"));
    t31_run();
    check_t6031_27_refused();
    check_t6031_27_reserved_all();
}

/*
 * When fallback reservation fails (here because /reserved-memory is absent), the refusal logs the
 * incomplete reservation, still disables the GPU node cleanly, and does not stop the boot.
 */
static void t6031_27_refused_reserve_failure(void)
{
    const char *gpu_path = "/soc/gpu@292400000";
    prepare_t6031_27(t6031_27_b000);
    CHK(fdt_setprop_string(dtbuf, fdt_path_offset(dtbuf, "gpu"), "status", "okay"));
    CHK(fdt_setprop_string(dtbuf, fdt_path_offset(dtbuf, "/soc/mbox@292408000"), "compatible",
                           "apple,asc-mailbox-v4"));
    CHK(fdt_del_node(dtbuf, fdt_path_offset(dtbuf, "/reserved-memory")));
    t31_opps = dump_path(dtbuf, "/opp-table-gpu");
    assert(run() == 0);
    assert(!strcmp(t31_opps, dump_path(dtbuf, "/opp-table-gpu")));
    assert(!log_has("stand-in"));
    assert(prop_len(dtbuf, gpu_path, "aurora,t6031-gpu-standin") < 0);
    t31_closure_as_found();
    assert(!strcmp(status_of(dtbuf, gpu_path), "disabled"));
    assert(!strcmp(status_of(dtbuf, "/soc/mbox@292408000"), "disabled"));
    assert(prop_len(dtbuf, "/soc/power-controller@gfx", "apple,no-auto-pm") < 0);
    assert(prop_len(dtbuf, gpu_path, "apple,g16-handoff-version") < 0);
    assert(prop_len(dtbuf, gpu_path, "apple,firmware-segment-vas") < 0);
    assert(log_has("T6031 27.2 handoff not published"));
    assert(log_has("GPU left disabled; reserving the GPU firmware memory only"));
    assert(log_has("not reserved (no /reserved-memory)"));
    assert(log_has("T6031 could not reserve all of the GPU firmware memory"));
}

/*
 * A 14.8.3 image on T6031: the 14.x arm as before (its image facts, the bounded identity read, then
 * the 14.x setup, which stops here at this fixture's missing power values) and no 27.2 handoff.
 */
static void t6031_14_image(void)
{
    prepare_t6031_27(t6031_27_b000);
    os_firmware = fw_versions[V14_7];
    fw_hdr_off = 0x4200;
    fw_hdr[0] = 0x14000011;
    fw_hdr[3] = 0x4800;
    snprintf(fw_version_str, sizeof(fw_version_str), "RTKit-2419.140.12.release");
    t31_seg[1].unk = 0;
    t31_set_segments(2);
    static const char names[] = "__TEXT;__DATA";
    hset("/arm-io/gfx-asc", "segment-names", names, sizeof(names));
    t31_run();
    check_t6031_27_refused();
    assert(!strcmp(t31_image_str("firmware-family"), "14.8.3"));
    assert(t31_identity_result() == T8122_ID_PASS);
    assert(!log_has("27.2"));
    assert(log_has("T6031 GPU setup failed, leaving the gpu node disabled"));
}
#endif

static void t6030_27_handoff(void)
{
    prepare_t6030_27(t6030_27_b000);
    run();
    check_t6030_27_handoff();
    assert(afr_ps == 0);
    assert(log_has("identified image g15s 27.2 b000"));
}

static void t6030_27_handoff_a000(void)
{
    prepare_t6030_27(t6030_27_a000);
    run();
    check_t6030_27_handoff();
    assert(log_has("identified image g15s 27.2 a000"));
}

static void t6030_27_afr_already_on(void)
{
    prepare_t6030_27(t6030_27_b000);
    /* The parent is active with automatic power management before the probe. */
    afr_ps = ps_active | ps_auto;
    run();
    check_t6030_27_handoff();
    assert(afr_ps == (ps_active | ps_auto));
}

static void check_t6030_27_reserve_only(void)
{
    assert(!strcmp(status_of(dtbuf, "/soc/gpu@292400000"), "disabled"));
    assert(!strcmp(status_of(dtbuf, "/soc/mbox@292408000"), "disabled"));
    assert(prop_len(dtbuf, "/soc/power-controller@gfx", "apple,no-auto-pm") < 0);
    assert(!gpu_prop("apple,g16-handoff-version", NULL));
    for (size_t i = 0; i < ARRAY_SIZE(t6030_27_ranges); i++) {
        char path[80];
        snprintf(path, sizeof(path), "/reserved-memory/%s", t6030_27_ranges[i].node);
        assert(prop_len(dtbuf, path, "no-map") == 0);
    }
    assert(prop_len(dtbuf, "/reserved-memory/asc-firmware@10001a44000", "no-map") == 0);
    assert(!unguarded_faults);
}

static void t6030_27_missing_alias(void)
{
    prepare_t6030_27(t6030_27_b000);
    CHK(fdt_setprop_string(dtbuf, fdt_path_offset(dtbuf, "gpu"), "status", "okay"));
    CHK(fdt_delprop(dtbuf, fdt_path_offset(dtbuf, "/aliases"), "gpu"));
    assert(run() == 0);
    check_t6030_27_reserve_only();
    assert(!pmgr_enables && !pmgr_disables);
}

static void t6030_27_incompatible_alias(void)
{
    prepare_t6030_27(t6030_27_b000);
    CHK(fdt_setprop_string(dtbuf, fdt_path_offset(dtbuf, "/aliases"), "gpu", "/chosen"));
    assert(run() == 0);
    assert(prop_len(dtbuf, "/chosen", "status") < 0);
    check_t6030_27_reserve_only();
    assert(!pmgr_enables && !pmgr_disables);
}

static void t6030_27_unknown_image(void)
{
    prepare_t6030_27(t6030_27_unknown);
    os_firmware = fw_versions[V27_2];
    assert(run() == 0);
    check_t6030_27_reserve_only();
    assert(!pmgr_enables && !pmgr_disables);
}

static void t6030_27_identity_failure(void)
{
    prepare_t6030_27(t6030_27_b000);
    mmio_set(LEAK_FUSE, 0, 1);
    assert(run() == 0);
    check_t6030_27_reserve_only();
    assert(pmgr_enables == 1 && pmgr_disables == 0 && gfx_ps == 0 && afr_ps == 0);
}

static void t6030_27_unlisted_board_default(void)
{
    prepare_t6030_27(t6030_27_b000);
    static const char compat[] = "apple,j999s\0apple,t6030";
    CHK(fdt_setprop(dtbuf, 0, "compatible", compat, sizeof(compat)));
    CHK(fdt_delprop(dtbuf, fdt_path_offset(dtbuf, "/chosen"), "aurora,t6030-gpu"));
    assert(run() == 0);
    check_t6030_27_handoff();
}

static void t6030_27_owner_disabled(void)
{
    prepare_t6030_27(t6030_27_b000);
    CHK(fdt_setprop_string(dtbuf, fdt_path_offset(dtbuf, "/chosen"), "aurora,t6030-gpu", "0"));
    assert(run() == 0);
    check_t6030_27_reserve_only();
    assert(!pmgr_enables && !pmgr_disables);
}

static void t6030_27_config_lost(void)
{
    /* Listed board after dt_drop_m3_graphics(): switch absent and config lost keeps GPU off. */
    prepare_t6030_27(t6030_27_b000);
    CHK(fdt_delprop(dtbuf, fdt_path_offset(dtbuf, "/chosen"), "aurora,t6030-gpu"));
    mock_config_lost = true;
    assert(run() == 0);
    check_t6030_27_reserve_only();
    assert(!pmgr_enables && !pmgr_disables);
    assert(log_has("config line lost; GPU stays disabled"));

    /* Unlisted board with an earlier =1 still present: config lost still keeps GPU off. */
    prepare_t6030_27(t6030_27_b000);
    static const char compat[] = "apple,j999s\0apple,t6030";
    CHK(fdt_setprop(dtbuf, 0, "compatible", compat, sizeof(compat)));
    mock_config_lost = true;
    assert(run() == 0);
    check_t6030_27_reserve_only();
    assert(!pmgr_enables && !pmgr_disables);
    assert(log_has("config line lost; GPU stays disabled"));
}

static void t6030_27_full_fdt(void)
{
    prepare_t6030_27(t6030_27_b000);
    CHK(fdt_setprop_string(dtbuf, fdt_path_offset(dtbuf, "gpu"), "status", "okay"));
    CHK(fdt_pack(dtbuf));
    assert(run() < 0);
    assert(log_has("cannot mark the gpu node disabled"));
    assert(log_has("T6030 handoff fallback failed"));
    assert(!pmgr_enables && !pmgr_disables);
}

static void t6030_27_closure_restore_fail(void)
{
    prepare_t6030_27(t6030_27_b000);
    mock_pmgr_set_mode_fail = 1;
    assert(run() < 0);
    check_t6030_27_reserve_only();
    assert(log_has("failed to release SGX power vote"));
    assert(log_has("T6030 handoff fallback failed"));
}

static void t6030_27_reserve_partial_overlap(void)
{
    prepare_t6030_27(t6030_27_unknown);
    os_firmware = fw_versions[V27_2];
    int resv = fdt_path_offset(dtbuf, "/reserved-memory");
    int blocker = fdt_add_subnode(dtbuf, resv, "other-carveout@100009e8000");
    CHK(blocker);
    fdt64_t reg[2] = {cpu_to_fdt64(0x100009e8000), cpu_to_fdt64(0x10000)};
    CHK(fdt_setprop(dtbuf, blocker, "reg", reg, sizeof(reg)));
    CHK(fdt_setprop_empty(dtbuf, blocker, "no-map"));
    assert(run() < 0);
    assert(!strcmp(status_of(dtbuf, "/soc/gpu@292400000"), "disabled"));
    assert(log_has("partially overlaps another reservation; not reserved"));
    assert(log_has("T6030 handoff fallback failed"));
}

static void t6030_27_reserve_failure(void)
{
    prepare_t6030_27(t6030_27_unknown);
    os_firmware = fw_versions[V27_2];
    CHK(fdt_del_node(dtbuf, fdt_path_offset(dtbuf, "/reserved-memory")));
    assert(run() < 0);
    assert(!strcmp(status_of(dtbuf, "/soc/gpu@292400000"), "disabled"));
    assert(log_has("not reserved (no /reserved-memory)"));
    assert(log_has("T6030 handoff fallback failed"));
}

static void t8122_27_handoff(void)
{
    prepare_27(0x10, 0, T27_RO_SIZE, 0, 3);
    run();
    assert(!strcmp(status_of(dtbuf, "/soc/gpu@292400000"), "disabled"));
    assert(gpu_u32("apple,m3-handoff-version") == 2);
    int len;
    const fdt32_t *compat = gpu_prop("apple,firmware-compat", &len);
    assert(compat && len == 12 && fdt32_ld(compat) == 27 && fdt32_ld(compat + 1) == 2 &&
           fdt32_ld(compat + 2) == 0);
    const fdt32_t *flags = gpu_prop("apple,firmware-segment-flags", &len);
    assert(flags && len == 12 && fdt32_ld(flags) == 1 && fdt32_ld(flags + 1) == 0x10 &&
           fdt32_ld(flags + 2) == 0);
    const fdt64_t *vas = (const fdt64_t *)gpu_prop("apple,firmware-segment-vas", &len);
    assert(vas && len == 24 && fdt64_ld(vas) == FW_VA &&
           fdt64_ld(vas + 1) == FW_VA + T27_TEXT_SIZE &&
           fdt64_ld(vas + 2) == FW_VA + T27_TEXT_SIZE + T27_DATA_SIZE);
    assert(t27_region_size("fw-text") == T27_TEXT_SIZE);
    assert(t27_region_size("fw-data") == T27_DATA_SIZE + T27_RO_SIZE);
    assert(prop_len(dtbuf, "/soc/gpu@292400000", "apple,j613-25g83-gpu-handoff") < 0);
    assert(log_has("handoff version 2 published, GPU left disabled"));
    /* Without the GPU's power domain in the DT the start is not described: nothing powers the
     * GPU or opens its mailbox. */
    assert(!pmgr_enables && strcmp(status_of(dtbuf, "/soc/mbox@292408000"), "okay"));
}
static void t8122_27_two_segments(void)
{
    /* A two-segment ADT on 27.2 keeps the version-1 description; the GPU stays disabled. */
    prepare_27(0, 0, T27_RO_SIZE, 0, 2);
    run();
    assert(!strcmp(status_of(dtbuf, "/soc/gpu@292400000"), "disabled"));
    assert(gpu_u32("apple,m3-handoff-version") == 1);
    int len;
    assert(gpu_prop("apple,firmware-segment-flags", &len) && len == 8);
    assert(t27_region_size("fw-data") == T27_DATA_SIZE);
    assert(!pmgr_enables);
}
static void t8122_27_ro_gap(void)
{
    prepare_27(0x10, 0x4000, T27_RO_SIZE, 0, 3);
    t27_refused();
    assert(log_has("__DATA_SHARED_RO"));
}
static void t8122_27_ro_mismatch(void)
{
    prepare_27(0x10, 0, 0x4000, 0, 3);
    t27_refused();
    assert(log_has("gfx-data-shared-ro does not match"));
}
static void t8122_27_shared_rw(void)
{
    prepare_27(0x10, 0, T27_RO_SIZE, 0x4000, 3);
    t27_refused();
    assert(log_has("gfx-data-shared-rw region"));
}
static void t8122_27_data_flags(void)
{
    prepare_27(0, 0, T27_RO_SIZE, 0, 3);
    t27_refused();
    assert(log_has("segment 1 is not a plain preloaded segment"));
}
static void t8122_27_names(void)
{
    prepare_27(0x10, 0, T27_RO_SIZE, 0, 3);
    hset("/arm-io/gfx-asc", "segment-names", "__TEXT;__DATA", sizeof("__TEXT;__DATA"));
    t27_refused();
    assert(log_has("segment-names is not __TEXT;__DATA;__DATA_SHARED_RO"));
}
static void t8122_27_identity(void)
{
    /* chosen.aurora,t8122-gpu-power-diag=1: the bounded identity read, then power off again. */
    prepare_27(0x10, 0, T27_RO_SIZE, 0, 3);
    CHK(fdt_setprop_string(dtbuf, fdt_path_offset(dtbuf, "/chosen"), "aurora,t8122-gpu-power-diag",
                           "1"));
    run();
    assert(gpu_u32("apple,m3-handoff-version") == 2);
    assert(!strcmp(status_of(dtbuf, "/soc/gpu@292400000"), "disabled"));
    assert(strcmp(status_of(dtbuf, "/soc/mbox@292408000"), "okay"));
    int n = fdt_path_offset(dtbuf, "/chosen/aurora,t8122-gpu-powered-identity"), len;
    assert(n >= 0);
    const fdt32_t *v = fdt_getprop(dtbuf, n, "probe-result", &len);
    assert(v && len == 4 && fdt32_ld(v) == T8122_ID_PASS);
    v = fdt_getprop(dtbuf, n, "id-version", &len);
    assert(v && len == 4 && fdt32_ld(v) == 0x07022000);
    assert(pmgr_enables == 1 && pmgr_disables == 1 && pmgr_off == 1 && unguarded_faults == 0);
    assert(log_has("GPU and ASC remain disabled"));
}
static void t8122_27_diag_release_failure(void)
{
    prepare_27(0x10, 0, T27_RO_SIZE, 0, 3);
    CHK(fdt_setprop_string(dtbuf, fdt_path_offset(dtbuf, "/chosen"), "aurora,t8122-gpu-power-diag",
                           "1"));
    pmgr_off_after_release = 0;
    assert(run() == GPU26_ERR_FATAL);
    assert(pmgr_enables == 1 && pmgr_disables == 1 && !pmgr_off);
    assert(log_has("failed to release SGX power vote"));
    assert(!gpu_prop("apple,m3-handoff-version", NULL));
}

static void t8122_27_reserve_failure(void)
{
    prepare_27(0x10, 0, T27_RO_SIZE, 0, 3);
    CHK(fdt_del_node(dtbuf, fdt_path_offset(dtbuf, "/reserved-memory")));
    assert(run() < 0);
    assert(log_has("not reserved (no /reserved-memory)"));
    assert(!strcmp(status_of(dtbuf, "/soc/gpu@292400000"), "disabled"));
    assert(!pmgr_enables && !pmgr_disables);
}

static void t8122_27_no_identity(void)
{
    /* Without the switch: no identity node and the GPU is never powered. */
    prepare_27(0x10, 0, T27_RO_SIZE, 0, 3);
    run();
    assert(fdt_path_offset(dtbuf, "/chosen/aurora,t8122-gpu-powered-identity") < 0);
    assert(!pmgr_enables && !pmgr_disables);
}
/*
 * 27.2 with the GPU start described: an AGX ASC mailbox, the T8122 PMP node and the GPU's power
 * domain in the DT. The calibration then runs and the GPU is handed to Linux.
 */
#define T27_PMP_PHANDLE 40
#define T27_PS_PHANDLE  41
static void prepare_27_start(void)
{
    prepare_27(0x10, 0, T27_RO_SIZE, 0, 3);
    int soc = fdt_path_offset(dtbuf, "/soc");
    int pmp = fdt_add_subnode(dtbuf, soc, "pmp@2d0500000");
    CHK(pmp);
    static const char pmp_compat[] = "apple,t8122-pmp-v2\0apple,t6000-pmp-v2";
    CHK(fdt_setprop(dtbuf, pmp, "compatible", pmp_compat, sizeof(pmp_compat)));
    CHK(fdt_setprop_u32(dtbuf, pmp, "phandle", T27_PMP_PHANDLE));
    CHK(fdt_setprop_string(dtbuf, pmp, "status", "disabled"));
    int ps = fdt_add_subnode(dtbuf, fdt_path_offset(dtbuf, "/soc"), "power-controller@gfx");
    CHK(ps);
    CHK(fdt_setprop_string(dtbuf, ps, "compatible", "apple,t8122-pmgr-pwrstate"));
    CHK(fdt_setprop_u32(dtbuf, ps, "phandle", T27_PS_PHANDLE));
    CHK(fdt_setprop_u32(dtbuf, fdt_path_offset(dtbuf, "/soc/gpu@292400000"), "power-domains",
                        T27_PS_PHANDLE));
    hset_u32("/arm-io/sgx", "gpu-fast-die0-target", 88);
    hset_u32("/arm-io/gfx-asc/iop-gfx-nub", "coredump-copy-buffer", 0x8000);
}
static int t27_no_auto_pm(void)
{
    return prop_len(dtbuf, "/soc/power-controller@gfx", "apple,no-auto-pm");
}
static void t27_start_refused(void)
{
    run();
    assert(!strcmp(status_of(dtbuf, "/soc/gpu@292400000"), "disabled"));
    assert(strcmp(status_of(dtbuf, "/soc/mbox@292408000"), "okay"));
    assert(gpu_u32("apple,m3-handoff-version") == 2);
    assert(prop_len(dtbuf, "/soc/gpu@292400000", "apple,pmp") < 0);
    assert(prop_len(dtbuf, "/soc/gpu@292400000", "apple,fast-die0-target") < 0);
    assert(prop_len(dtbuf, "/soc/gpu@292400000", "apple,coredump-copy-buffer") < 0);
    assert(prop_len(dtbuf, "/soc/gpu@292400000", "apple,gpu-power-model") < 0);
    assert(t27_no_auto_pm() < 0);
    assert(fdt_path_offset(dtbuf, "/chosen/aurora,t8122-gpu-powered-identity") < 0);
    assert(log_has("handoff version 2 published, GPU left disabled"));
}
static void t8122_27_start(void)
{
    prepare_27_start();
    run();
    assert(!strcmp(status_of(dtbuf, "/soc/gpu@292400000"), "okay"));
    assert(!strcmp(status_of(dtbuf, "/soc/mbox@292408000"), "okay"));
    assert(gpu_u32("apple,m3-handoff-version") == 2);
    /* The 27.2 start takes no PMP link. */
    assert(prop_len(dtbuf, "/soc/gpu@292400000", "apple,pmp") < 0);
    assert(t27_no_auto_pm() == 0);
    /* The PMP itself is left as the DT has it. */
    assert(!strcmp(status_of(dtbuf, "/soc/pmp@2d0500000"), "disabled"));
    assert(gpu_u32("apple,fast-die0-target") == 88);
    assert(gpu_u32("apple,coredump-copy-buffer") == 0x8000);
    assert(gpu_u32("apple,gpu-power-model") == 1);
    int len;
    const fdt32_t *sram = fdt_getprop(dtbuf, fdt_path_offset(dtbuf, "/opp-table-gpu/opp01"),
                                      "opp-microvolt-sram", &len);
    assert(sram && len == 4 && fdt32_ld(sram) == 790000);
    assert(identity_u32("probe-result") == T8122_ID_PASS);
    assert(prop_len(dtbuf, "/soc/gpu@292400000", "apple,j613-25g83-gpu-handoff") < 0);
    /* One bounded power-on for the identity, released before Linux starts. */
    assert(pmgr_enables == 1 && pmgr_disables == 1 && pmgr_off == 1 && !unguarded_faults);
    assert(
        log_has("27.2 machine values: fast-die0 target 88 C, coredump copy buffer 0x8000 bytes"));
    assert(log_has("handoff version 2 published, GPU enabled (27.2 firmware"));
}
static void t8122_27_start_t8122_mailbox(void)
{
    prepare_27_start();
    CHK(fdt_setprop_string(dtbuf, fdt_path_offset(dtbuf, "/soc/mbox@292408000"), "compatible",
                           "apple,t8122-agx-asc-mailbox"));
    run();
    assert(!strcmp(status_of(dtbuf, "/soc/gpu@292400000"), "okay"));
    assert(!strcmp(status_of(dtbuf, "/soc/mbox@292408000"), "okay"));
}
static void t8122_27_start_values_absent(void)
{
    /* Both machine values are required: without them the GPU stays off and is never powered. */
    prepare_27_start();
    hdel("/arm-io/sgx", "gpu-fast-die0-target");
    hdel("/arm-io/gfx-asc/iop-gfx-nub", "coredump-copy-buffer");
    t27_start_refused();
    assert(log_has("gpu-fast-die0-target absent, GPU left disabled"));
    assert(!pmgr_enables && !pmgr_disables);
}
static void t8122_27_start_fast_die_absent(void)
{
    prepare_27_start();
    hdel("/arm-io/sgx", "gpu-fast-die0-target");
    t27_start_refused();
    assert(log_has("gpu-fast-die0-target absent, GPU left disabled"));
    assert(!pmgr_enables && !pmgr_disables);
}
static void t8122_27_start_coredump_absent(void)
{
    prepare_27_start();
    hdel("/arm-io/gfx-asc/iop-gfx-nub", "coredump-copy-buffer");
    t27_start_refused();
    assert(log_has("coredump-copy-buffer absent, GPU left disabled"));
    assert(!pmgr_enables && !pmgr_disables);
}
static void t8122_27_start_value_malformed(void)
{
    prepare_27_start();
    u64 wide = 0x8000;
    hset("/arm-io/gfx-asc/iop-gfx-nub", "coredump-copy-buffer", &wide, sizeof(wide));
    t27_start_refused();
    assert(log_has("malformed coredump-copy-buffer"));
    /* Refused from the ADT alone: nothing was powered. */
    assert(!pmgr_enables && !pmgr_disables);
}
static void t8122_27_start_value_zero(void)
{
    prepare_27_start();
    hset_u32("/arm-io/sgx", "gpu-fast-die0-target", 0);
    t27_start_refused();
    assert(log_has("malformed gpu-fast-die0-target"));
    assert(!pmgr_enables && !pmgr_disables);
}
static void t8122_27_start_no_pmp(void)
{
    /* The 27.2 start needs no PMP: without the PMP node the GPU is still handed over. */
    prepare_27_start();
    CHK(fdt_del_node(dtbuf, fdt_path_offset(dtbuf, "/soc/pmp@2d0500000")));
    run();
    assert(!strcmp(status_of(dtbuf, "/soc/gpu@292400000"), "okay"));
    assert(prop_len(dtbuf, "/soc/gpu@292400000", "apple,pmp") < 0);
}
static void t8122_27_start_no_power_domain(void)
{
    prepare_27_start();
    CHK(fdt_delprop(dtbuf, fdt_path_offset(dtbuf, "/soc/gpu@292400000"), "power-domains"));
    t27_start_refused();
    assert(log_has("no single power domain"));
    assert(!pmgr_enables);
}
static void t8122_27_start_other_mailbox(void)
{
    prepare_27_start();
    CHK(fdt_setprop_string(dtbuf, fdt_path_offset(dtbuf, "/soc/mbox@292408000"), "compatible",
                           "apple,asc-mailbox-v3"));
    t27_start_refused();
    assert(log_has("not an AGX ASC mailbox"));
    assert(!pmgr_enables);
}
static void t8122_27_start_owner_off(void)
{
    /* chosen.aurora,t8122-gpu unset (an owner's 0): the calibration refuses before power-on. */
    prepare_27_start();
    CHK(fdt_delprop(dtbuf, fdt_path_offset(dtbuf, "/chosen"), "aurora,t8122-gpu"));
    t27_start_refused();
    assert(log_has("calibration from this Mac's ADT failed"));
    assert(!pmgr_enables);
}
static void t8122_27_start_identity_mismatch(void)
{
    prepare_27_start();
    mmio_set(SGX_BASE + G15_SGX_ID_VERSION, 0, 1);
    t27_start_refused();
    assert(pmgr_enables == 1 && pmgr_disables == 1 && pmgr_off == 1);
}
static void t8122_27_restore_failure(void)
{
    prepare_27_start();
    CHK(fdt_setprop_string(dtbuf, fdt_path_offset(dtbuf, "/chosen"), "aurora,t8122-gpu-power-diag",
                           "1"));
    pmgr_off_after_release = 0;
    assert(run() == GPU26_ERR_FATAL);
    assert(pmgr_enables == 1 && pmgr_disables == 1);
    assert(!log_has("skipping probe"));
    assert(fdt_path_offset(dtbuf, "/chosen/aurora,t8122-gpu-powered-identity") < 0);
    assert(!gpu_prop("apple,m3-handoff-version", NULL));
}

#ifdef G15_NEW
/* G14X starts with the GPU and the PMP's GFX_ entry both on ps_gfx. */
static int g14x_tree(const struct gpu26_target *target, u32 entry_parent, int entries)
{
    CHK(fdt_create_empty_tree(dtbuf, sizeof(dtbuf)));
    int soc = fdt_add_subnode(dtbuf, 0, "soc"), node;
    CHK(soc);
    CHK(node = fdt_add_subnode(dtbuf, soc, "ps-gfx"));
    CHK(fdt_setprop_u32(dtbuf, node, "phandle", 1));
    for (int i = entries; i > 0; i--) {
        char name[16];
        snprintf(name, sizeof(name), "report@%x", 9 + i);
        CHK(node = fdt_add_subnode(dtbuf, soc, name));
        CHK(fdt_setprop_string(dtbuf, node, "label", "pmp-gfx"));
        CHK(fdt_setprop_u32(dtbuf, node, "power-domains", entry_parent));
    }
    CHK(node = fdt_add_subnode(dtbuf, soc, "gpu"));
    CHK(fdt_setprop_string(dtbuf, node, "compatible", target->gpu_compat));
    CHK(fdt_setprop_u32(dtbuf, node, "power-domains", 1));
    return gpu26_pmp_domain(dtbuf, target);
}
static void check_g14x_pmp_domain(const struct gpu26_target *target)
{
    /* The GPU moves to the entry, whose own domain stays ps_gfx; a second run changes nothing. */
    for (int run = 0; run < 2; run++) {
        CHK(run ? gpu26_pmp_domain(dtbuf, target) : g14x_tree(target, 1, 1));
        int entry = fdt_path_offset(dtbuf, "/soc/report@a");
        CHK(entry);
        assert(gpu26_phandle_node(dtbuf, target, "power-domains") == entry);
        assert(fdt32_ld(fdt_getprop(dtbuf, entry, "power-domains", NULL)) == 1);
    }
    /* No entry, two of them, or one on another domain: refused, and the GPU stays on ps_gfx. */
    const struct {
        u32 parent;
        int entries;
    } bad[] = {{1, 0}, {1, 2}, {7, 1}};
    for (size_t i = 0; i < ARRAY_SIZE(bad); i++) {
        assert(g14x_tree(target, bad[i].parent, bad[i].entries) < 0);
        assert(gpu26_phandle_node(dtbuf, target, "power-domains") ==
               fdt_path_offset(dtbuf, "/soc/ps-gfx"));
    }
    /* The other families keep the domain their DT gives them. */
    assert(!g13g_target.pmp_label && !g14g_target.pmp_label && !t8122_target.pmp_label);
}

static void g14s_27_pmp_domain(void)
{
    assert(!strcmp(g14s_target.gpu_compat, "apple,agx-t6020"));
    check_g14x_pmp_domain(&g14s_target);
}

static const char *const g14c_uuids[] = {
    "05D9A046-205D-31EF-AF72-BF9DE702984C",
    "8BE3E80A-BEF2-3F87-9A3C-8632CC1B2D17",
};

static void prepare_g14c(const char *uuid)
{
    static const struct fixture f = {T6021, "apple,agx-t6021", NULL, 1, 1, 65536};
    prepare(&f);
    os_firmware = fw_versions[V27_2];
    memset(fw_hdr, 0, sizeof(fw_hdr));
    const char *nub = "/arm-io/gfx-asc/iop-gfx-nub0";
    hnode("/arm-io/gfx-asc/iop-gfx-nub")->path = nub;
    hset(nub, "uuid", uuid, strlen(uuid) + 1);
    hset("/arm-io/sgx", "compatible", "gpu,t6021", sizeof("gpu,t6021"));
}

#if !defined(CHAINLOADING) || defined(ESP_STAGE2)
static const char *const g13x_uuids[] = {
    "3BAD6BBD-6D18-3427-9776-1A0C02008A05",
    "880C4EF1-9C13-347F-A841-59CFD839C7A3",
};

static void prepare_g13x(u32 chip, const char *compat, const char *uuid)
{
    struct fixture f = {chip, compat, NULL, 1, 1, 65536};
    prepare(&f);
    os_firmware = fw_versions[V27_2];
    memset(fw_hdr, 0, sizeof(fw_hdr));
    const char *nub = "/arm-io/gfx-asc/iop-gfx-nub0";
    hnode("/arm-io/gfx-asc/iop-gfx-nub")->path = nub;
    hset(nub, "uuid", uuid, strlen(uuid) + 1);
    hset("/arm-io/sgx", "compatible", "gpu,t6000", sizeof("gpu,t6000"));
    struct adt_segment_ranges segs[3] = {
        {fw_text, 0xffffff8000000000UL, fw_text, 0x54000, 1},
        {fw_text + 0x100000, 0xffffff8000054000UL, fw_text + 0x100000, 0x9c000, 0},
        {fw_text + 0x200000, 0xffffff80000f0000UL, fw_text + 0x200000, 0x8000, 0},
    };
    hset("/arm-io/gfx-asc", "segment-ranges", segs, sizeof(segs));
    hset(nub, "segment-ranges", segs, sizeof(segs));
    static const char names[] = "__TEXT;__DATA;__DATA_SHARED_RO";
    hset("/arm-io/gfx-asc", "segment-names", names, sizeof(names));
    hset(nub, "segment-names", names, sizeof(names));
}

static void g13s_27_identity(void)
{
    for (size_t i = 0; i < ARRAY_SIZE(g13x_uuids); i++) {
        prepare_g13x(T6000, "apple,agx-t6000", g13x_uuids[i]);
        const struct fw_version_info *ver = firmware_gfx_version(T6000);
        assert(ver && ver->version == V27_2);
    }
    assert(!g13s_target.pmp_label && g13s_target.zero_data_flag_3seg && g13s_target.sram_optional);
}

static void g13c_27_identity(void)
{
    for (size_t i = 0; i < ARRAY_SIZE(g13x_uuids); i++) {
        prepare_g13x(T6001, "apple,agx-t6001", g13x_uuids[i]);
        const struct fw_version_info *ver = firmware_gfx_version(T6001);
        assert(ver && ver->version == V27_2);
    }
    assert(!g13c_target.pmp_label && g13c_target.zero_data_flag_3seg && g13c_target.sram_optional);
}

static void g13d_27_identity(void)
{
    for (size_t i = 0; i < ARRAY_SIZE(g13x_uuids); i++) {
        prepare_g13x(T6002, "apple,agx-t6002", g13x_uuids[i]);
        const struct fw_version_info *ver = firmware_gfx_version(T6002);
        assert(ver && ver->version == V27_2);
    }
    assert(!g13d_target.pmp_label && g13d_target.zero_data_flag_3seg && g13d_target.sram_optional);
}

static void g13d_27_handoff(void)
{
    prepare_27_start();
    const char *nub = "/arm-io/gfx-asc/iop-gfx-nub0";
    hnode("/arm-io/gfx-asc/iop-gfx-nub")->path = nub;
    hset("/arm-io/sgx", "compatible", "gpu,t6000", sizeof("gpu,t6000"));
    hdel("/arm-io/sgx", "perf-states-sram");
    u64 ro = T27_DATA + T27_DATA_SIZE;
    struct adt_segment_ranges segs[3] = {
        {T27_TEXT, FW_VA, T27_TEXT, T27_TEXT_SIZE, 1},
        {T27_DATA, FW_VA + T27_TEXT_SIZE, T27_DATA, T27_DATA_SIZE, 0},
        {ro, FW_VA + T27_TEXT_SIZE + T27_DATA_SIZE, ro, T27_RO_SIZE, 0},
    };
    hset("/arm-io/gfx-asc", "segment-ranges", segs, sizeof(segs));
    hset(nub, "segment-ranges", segs, sizeof(segs));
    int gpu = fdt_path_offset(dtbuf, "gpu");
    CHK(fdt_setprop_string(dtbuf, gpu, "compatible", "apple,agx-t6002"));

    /* Missing coredump-copy-buffer must refuse without modifying the DT. */
    static u8 before[sizeof(dtbuf)];
    hdel(nub, "coredump-copy-buffer");
    memcpy(before, dtbuf, sizeof(dtbuf));
    assert(dt_set_gpu_g14g_handoff(dtbuf, &fw_versions[V27_2]) < 0);
    assert(!memcmp(before, dtbuf, sizeof(dtbuf)));

    const u32 copy_bytes = 3 * SZ_16K;
    hset_u32(nub, "coredump-copy-buffer", copy_bytes);
    CHK(dt_set_gpu_g14g_handoff(dtbuf, &fw_versions[V27_2]));
    assert(!strcmp(status_of(dtbuf, "gpu"), "okay"));
    assert(!strcmp(status_of(dtbuf, "/soc/mbox@292408000"), "okay"));
    assert(gpu_u32("apple,coredump-copy-buffer") == copy_bytes);
    int len;
    const fdt32_t *v = gpu_prop("apple,firmware-compat", &len);
    assert(v && len == 12 && fdt32_ld(v) == 27 && fdt32_ld(v + 1) == 2 && !fdt32_ld(v + 2));
    assert(fdt_path_offset(dtbuf, "/chosen/aurora-gpu-resources/sgx") < 0);
    assert(!pmgr_enables && !mmio_reads && !unguarded_faults);
}

static const char *const g14d_uuids[] = {
    "5AA73472-544A-385C-B001-B3646635DBD6",
    "120B9BD3-E792-31A2-A308-CB83A79A523C",
};

static void g14d_27_identity(void)
{
    for (size_t i = 0; i < ARRAY_SIZE(g14d_uuids); i++) {
        static const struct fixture f = {T6022, "apple,agx-t6022", NULL, 1, 1, 65536};
        prepare(&f);
        os_firmware = fw_versions[V27_2];
        memset(fw_hdr, 0, sizeof(fw_hdr));
        const char *nub = "/arm-io/gfx-asc/iop-gfx-nub0";
        hnode("/arm-io/gfx-asc/iop-gfx-nub")->path = nub;
        hset(nub, "uuid", g14d_uuids[i], strlen(g14d_uuids[i]) + 1);
        hset("/arm-io/sgx", "compatible", "gpu,t6022", sizeof("gpu,t6022"));
        assert(firmware_gfx_version(T6022) == &fw_versions[V27_2]);
    }
}

static void g14d_27_pmp_domain(void)
{
    check_g14x_pmp_domain(&g14d_target);
}

static void g14d_27_handoff(void)
{
    prepare_27_start();
    const char *nub = "/arm-io/gfx-asc/iop-gfx-nub0";
    hnode("/arm-io/gfx-asc/iop-gfx-nub")->path = nub;
    hset("/arm-io/sgx", "compatible", "gpu,t6022", sizeof("gpu,t6022"));
    int entry = fdt_add_subnode(dtbuf, fdt_path_offset(dtbuf, "/soc"), "report@a");
    CHK(entry);
    CHK(fdt_setprop_string(dtbuf, entry, "label", "pmp-gfx"));
    CHK(fdt_setprop_u32(dtbuf, entry, "power-domains", T27_PS_PHANDLE));
    int gpu = fdt_path_offset(dtbuf, "gpu");
    CHK(fdt_setprop_string(dtbuf, gpu, "compatible", "apple,agx-t6021"));

    /* Mismatched DT compatible and missing coredump-copy-buffer must leave the DT intact. */
    static u8 before[sizeof(dtbuf)];
    memcpy(before, dtbuf, sizeof(dtbuf));
    assert(dt_set_gpu_g14g_handoff(dtbuf, &fw_versions[V27_2]) < 0);
    assert(!memcmp(before, dtbuf, sizeof(dtbuf)));
    CHK(fdt_setprop_string(dtbuf, gpu, "compatible", "apple,agx-t6022"));
    hdel(nub, "coredump-copy-buffer");
    memcpy(before, dtbuf, sizeof(dtbuf));
    assert(dt_set_gpu_g14g_handoff(dtbuf, &fw_versions[V27_2]) < 0);
    assert(!memcmp(before, dtbuf, sizeof(dtbuf)));

    const u32 copy_bytes = 3 * SZ_16K;
    hset_u32(nub, "coredump-copy-buffer", copy_bytes);
    CHK(dt_set_gpu_g14g_handoff(dtbuf, &fw_versions[V27_2]));
    assert(!strcmp(status_of(dtbuf, "gpu"), "okay"));
    assert(!strcmp(status_of(dtbuf, "/soc/mbox@292408000"), "okay"));
    assert(gpu_u32("apple,coredump-copy-buffer") == copy_bytes);
    int len;
    const fdt32_t *v = gpu_prop("apple,firmware-compat", &len);
    assert(v && len == 12 && fdt32_ld(v) == 27 && fdt32_ld(v + 1) == 2 && !fdt32_ld(v + 2));
    assert(gpu26_phandle_node(dtbuf, &g14d_target, "power-domains") ==
           fdt_path_offset(dtbuf, "/soc/report@a"));
    assert(prop_len(dtbuf, "/soc/power-controller@gfx", "apple,no-auto-pm") == 0);
    assert(prop_len(dtbuf, "/soc/power-controller@gfx", "apple,sleep-retained") == 0);
    assert(prop_len(dtbuf, "/soc/report@a", "apple,no-auto-pm") < 0);
    assert(prop_len(dtbuf, "/soc/report@a", "apple,sleep-retained") < 0);
    assert(!pmgr_enables && !mmio_reads && !unguarded_faults);
}

static void g14s_27_handoff(void)
{
    prepare_27_start();
    const char *nub = "/arm-io/gfx-asc/iop-gfx-nub0";
    hnode("/arm-io/gfx-asc/iop-gfx-nub")->path = nub;
    hset("/arm-io/sgx", "compatible", "gpu,t6020", sizeof("gpu,t6020"));
    int entry = fdt_add_subnode(dtbuf, fdt_path_offset(dtbuf, "/soc"), "report@a");
    CHK(entry);
    CHK(fdt_setprop_string(dtbuf, entry, "label", "pmp-gfx"));
    CHK(fdt_setprop_u32(dtbuf, entry, "phandle", 0x99));
    CHK(fdt_setprop_u32(dtbuf, entry, "power-domains", T27_PS_PHANDLE));
    int gpu = fdt_path_offset(dtbuf, "gpu");
    CHK(fdt_setprop_string(dtbuf, gpu, "compatible", "apple,agx-t6020"));
    hset_u32(nub, "coredump-copy-buffer", 3 * SZ_16K);

    /* Case 1: DT starts with GPU on ps_gfx; relink to pmp-gfx while marking ps_gfx. */
    CHK(dt_set_gpu_g14g_handoff(dtbuf, &fw_versions[V27_2]));
    assert(gpu26_phandle_node(dtbuf, &g14s_target, "power-domains") ==
           fdt_path_offset(dtbuf, "/soc/report@a"));
    assert(prop_len(dtbuf, "/soc/power-controller@gfx", "apple,no-auto-pm") == 0);
    assert(prop_len(dtbuf, "/soc/power-controller@gfx", "apple,sleep-retained") == 0);
    assert(prop_len(dtbuf, "/soc/report@a", "apple,no-auto-pm") < 0);
    assert(prop_len(dtbuf, "/soc/report@a", "apple,sleep-retained") < 0);

    /* Case 2: DT already points GPU to pmp-gfx; still marks underlying ps_gfx. */
    prepare_27_start();
    hnode("/arm-io/gfx-asc/iop-gfx-nub")->path = nub;
    hset("/arm-io/sgx", "compatible", "gpu,t6020", sizeof("gpu,t6020"));
    hset_u32(nub, "coredump-copy-buffer", 3 * SZ_16K);
    entry = fdt_add_subnode(dtbuf, fdt_path_offset(dtbuf, "/soc"), "report@a");
    CHK(entry);
    CHK(fdt_setprop_string(dtbuf, entry, "label", "pmp-gfx"));
    CHK(fdt_setprop_u32(dtbuf, entry, "phandle", 0x99));
    CHK(fdt_setprop_u32(dtbuf, entry, "power-domains", T27_PS_PHANDLE));
    gpu = fdt_path_offset(dtbuf, "gpu");
    CHK(fdt_setprop_string(dtbuf, gpu, "compatible", "apple,agx-t6020"));
    CHK(fdt_setprop_u32(dtbuf, gpu, "power-domains", 0x99));
    CHK(dt_set_gpu_g14g_handoff(dtbuf, &fw_versions[V27_2]));
    assert(prop_len(dtbuf, "/soc/power-controller@gfx", "apple,no-auto-pm") == 0);
    assert(prop_len(dtbuf, "/soc/power-controller@gfx", "apple,sleep-retained") == 0);
    assert(prop_len(dtbuf, "/soc/report@a", "apple,no-auto-pm") < 0);
    assert(prop_len(dtbuf, "/soc/report@a", "apple,sleep-retained") < 0);

    /* Case 3: pmp-gfx with a dangling parent phandle is refused cleanly. */
    prepare_27_start();
    hnode("/arm-io/gfx-asc/iop-gfx-nub")->path = nub;
    hset("/arm-io/sgx", "compatible", "gpu,t6020", sizeof("gpu,t6020"));
    hset_u32(nub, "coredump-copy-buffer", 3 * SZ_16K);
    entry = fdt_add_subnode(dtbuf, fdt_path_offset(dtbuf, "/soc"), "report@a");
    CHK(entry);
    CHK(fdt_setprop_string(dtbuf, entry, "label", "pmp-gfx"));
    CHK(fdt_setprop_u32(dtbuf, entry, "phandle", 0x99));
    CHK(fdt_setprop_u32(dtbuf, entry, "power-domains", 0xdead));
    gpu = fdt_path_offset(dtbuf, "gpu");
    CHK(fdt_setprop_string(dtbuf, gpu, "compatible", "apple,agx-t6020"));
    CHK(fdt_setprop_u32(dtbuf, gpu, "power-domains", 0x99));
    static u8 before[sizeof(dtbuf)];
    memcpy(before, dtbuf, sizeof(dtbuf));
    assert(dt_set_gpu_g14g_handoff(dtbuf, &fw_versions[V27_2]) < 0);
    assert(!memcmp(before, dtbuf, sizeof(dtbuf)));
}
#endif

static void g14c_27_identity(void)
{
    for (size_t i = 0; i < ARRAY_SIZE(g14c_uuids); i++) {
        prepare_g14c(g14c_uuids[i]);
#if defined(CHAINLOADING) && !defined(ESP_STAGE2)
        assert(!firmware_gfx_version(chip_id));
        assert(run() == 0);
        assert(!strcmp(status_of(dtbuf, "gpu"), "disabled"));
        assert(!pmgr_enables && !mmio_reads && !unguarded_faults);
#else
        assert(firmware_gfx_version(chip_id) == &fw_versions[V27_2]);
#endif
    }
}

#if !defined(CHAINLOADING) || defined(ESP_STAGE2)
static void g14c_27_pmp_domain(void)
{
    check_g14x_pmp_domain(&g14c_target);
}

static void g14c_27_handoff(void)
{
    /* Reuse the synthetic three-segment layout after image identification. */
    prepare_27_start();
    const char *nub = "/arm-io/gfx-asc/iop-gfx-nub0";
    hnode("/arm-io/gfx-asc/iop-gfx-nub")->path = nub;
    hset("/arm-io/sgx", "compatible", "gpu,t6021", sizeof("gpu,t6021"));
    int entry = fdt_add_subnode(dtbuf, fdt_path_offset(dtbuf, "/soc"), "report@a");
    CHK(entry);
    CHK(fdt_setprop_string(dtbuf, entry, "label", "pmp-gfx"));
    CHK(fdt_setprop_u32(dtbuf, entry, "power-domains", T27_PS_PHANDLE));
    int gpu = fdt_path_offset(dtbuf, "gpu");
    CHK(fdt_setprop_string(dtbuf, gpu, "compatible", "apple,agx-t6020"));

    /* A mismatched GPU and a late failure after relinking must both leave the DT intact. */
    static u8 before[sizeof(dtbuf)];
    memcpy(before, dtbuf, sizeof(dtbuf));
    assert(dt_set_gpu_g14g_handoff(dtbuf, &fw_versions[V27_2]) < 0);
    assert(!memcmp(before, dtbuf, sizeof(dtbuf)));
    CHK(fdt_setprop_string(dtbuf, gpu, "compatible", "apple,agx-t6021"));
    hdel(nub, "coredump-copy-buffer");
    memcpy(before, dtbuf, sizeof(dtbuf));
    assert(dt_set_gpu_g14g_handoff(dtbuf, &fw_versions[V27_2]) < 0);
    assert(!memcmp(before, dtbuf, sizeof(dtbuf)));

    const u32 copy_bytes = 3 * SZ_16K;
    hset_u32(nub, "coredump-copy-buffer", copy_bytes);
    CHK(dt_set_gpu_g14g_handoff(dtbuf, &fw_versions[V27_2]));
    assert(!strcmp(status_of(dtbuf, "gpu"), "okay"));
    assert(!strcmp(status_of(dtbuf, "/soc/mbox@292408000"), "okay"));
    assert(gpu_u32("apple,coredump-copy-buffer") == copy_bytes);
    int len;
    const fdt32_t *v = gpu_prop("apple,firmware-compat", &len);
    assert(v && len == 12 && fdt32_ld(v) == 27 && fdt32_ld(v + 1) == 2 && !fdt32_ld(v + 2));
    u32 bytes;
    const void *sram =
        adt_getprop(adt, adt_path_offset(adt, "/arm-io/sgx"), "perf-states-sram", &bytes);
    assert(sram && bytes);
    int sgx = fdt_path_offset(dtbuf, "/chosen/aurora-gpu-resources/sgx");
    const void *published = fdt_getprop(dtbuf, sgx, "adt-perf-states-sram", &len);
    assert(published && len == (int)bytes && !memcmp(sram, published, bytes));
    assert(t27_region_size("fw-data") == T27_DATA_SIZE + T27_RO_SIZE);
    assert(gpu26_phandle_node(dtbuf, &g14c_target, "power-domains") ==
           fdt_path_offset(dtbuf, "/soc/report@a"));
    assert(prop_len(dtbuf, "/soc/power-controller@gfx", "apple,no-auto-pm") == 0);
    assert(prop_len(dtbuf, "/soc/power-controller@gfx", "apple,sleep-retained") == 0);
    assert(prop_len(dtbuf, "/soc/report@a", "apple,no-auto-pm") < 0);
    assert(prop_len(dtbuf, "/soc/report@a", "apple,sleep-retained") < 0);
    assert(!pmgr_enables && !mmio_reads && !unguarded_faults);
}

static void g14c_27_opp_overflow(void)
{
    prepare_g14c(g14c_uuids[0]);
    struct perf_state ps[4][2];
    for (size_t j = 0; j < ARRAY_SIZE(ps); j++) {
        ps[j][0] = (struct perf_state){0, 125};
        ps[j][1] = (struct perf_state){338000000, 650};
    }
    hset_u32("/arm-io/sgx", "perf-state-count", 2);
    hset_u32("/arm-io/sgx", "perf-state-table-count", 4);
    hset("/arm-io/sgx", "perf-states", ps, sizeof(ps));
    hset("/arm-io/sgx", "perf-states-sram", ps, sizeof(ps));
    const u64 aux[] = {1, 2, 650000, 24, 700000, 338000000};
    hset("/arm-io/sgx", "cs-perf-states", aux, sizeof(aux));
    hset("/arm-io/sgx", "afr-perf-states", aux, sizeof(aux));
    mmio_set(SGX_BASE + 0xe01500, 0xffffffff, 0);
    mmio_set(SGX_BASE + 0xe01504, 0xff, 0);
    for (u64 addr = 0x29e2cc1f8; addr <= 0x29e2cc214; addr += 4)
        mmio_set(addr, 0, 0);
    fdt32_t zeros[4] = {0};
    int opps = fdt_path_offset(dtbuf, "/opp-table-gpu"), opp;
    CHK(opps);
    int extra = fdt_add_subnode(dtbuf, opps, "opp02");
    CHK(extra);
    fdt_for_each_subnode(opp, dtbuf, opps)
    {
        CHK(fdt_setprop(dtbuf, opp, "opp-microvolt", zeros, sizeof(zeros)));
        CHK(fdt_setprop_u64(dtbuf, opp, "opp-hz", 0));
        CHK(fdt_setprop_u32(dtbuf, opp, "opp-microwatt", 0));
    }
    int gpu = fdt_path_offset(dtbuf, "gpu");
    CHK(fdt_setprop_string(dtbuf, gpu, "status", "okay"));
    CHK(fdt_setprop(dtbuf, gpu, "apple,core-leak-coef", zeros, sizeof(zeros)));
    CHK(fdt_setprop(dtbuf, gpu, "apple,sram-leak-coef", zeros, sizeof(zeros)));
    assert(run() == 0);
    assert(log_has("Expected 2 operating points, but found more"));
    assert(!strcmp(status_of(dtbuf, "gpu"), "disabled"));
}

static void g14c_27_aux_opp(void)
{
    static const char *const missing[] = {
        "apple,cs-opp", "apple,cs-leak-coef", "apple,afr-opp", "apple,afr-leak-coef",
    };
    for (size_t i = 0; i < ARRAY_SIZE(missing); i++) {
        prepare_g14c(g14c_uuids[0]);

        /* Expand the fixture's two OPPs to four clusters and supply one die of CS and AFR. */
        struct perf_state ps[4][2];
        for (size_t j = 0; j < ARRAY_SIZE(ps); j++) {
            ps[j][0] = (struct perf_state){0, 125};
            ps[j][1] = (struct perf_state){338000000, 650};
        }
        hset_u32("/arm-io/sgx", "perf-state-count", 2);
        hset_u32("/arm-io/sgx", "perf-state-table-count", 4);
        hset("/arm-io/sgx", "perf-states", ps, sizeof(ps));
        hset("/arm-io/sgx", "perf-states-sram", ps, sizeof(ps));
        const u64 aux[] = {1, 2, 650000, 24, 700000, 338000000};
        hset("/arm-io/sgx", "cs-perf-states", aux, sizeof(aux));
        hset("/arm-io/sgx", "afr-perf-states", aux, sizeof(aux));
        mmio_set(SGX_BASE + 0xe01500, 0xffffffff, 0);
        mmio_set(SGX_BASE + 0xe01504, 0xff, 0);
        for (u64 addr = 0x29e2cc1f8; addr <= 0x29e2cc214; addr += 4)
            mmio_set(addr, 0, 0);

        fdt32_t zeros[4] = {0};
        int opps = fdt_path_offset(dtbuf, "/opp-table-gpu"), opp;
        fdt_for_each_subnode(opp, dtbuf, opps)
            CHK(fdt_setprop(dtbuf, opp, "opp-microvolt", zeros, sizeof(zeros)));
        int table = fdt_add_subnode(dtbuf, 0, "opp-table-aux");
        CHK(table);
        CHK(fdt_setprop_u32(dtbuf, table, "phandle", 31));
        for (int j = 1; j >= 0; j--) {
            CHK(opp = fdt_add_subnode(dtbuf, table, j ? "opp01" : "opp00"));
            CHK(fdt_setprop_u64(dtbuf, opp, "opp-hz", 0));
            CHK(fdt_setprop_u32(dtbuf, opp, "opp-microvolt", 0));
        }
        int gpu = fdt_path_offset(dtbuf, "gpu");
        CHK(fdt_setprop_string(dtbuf, gpu, "status", "okay"));
        CHK(fdt_setprop(dtbuf, gpu, "apple,core-leak-coef", zeros, sizeof(zeros)));
        CHK(fdt_setprop(dtbuf, gpu, "apple,sram-leak-coef", zeros, sizeof(zeros)));
        CHK(fdt_setprop_u32(dtbuf, gpu, "apple,cs-opp", 31));
        CHK(fdt_setprop_u32(dtbuf, gpu, "apple,afr-opp", 31));
        CHK(fdt_setprop_u32(dtbuf, gpu, "apple,cs-leak-coef", 0));
        CHK(fdt_setprop_u32(dtbuf, gpu, "apple,afr-leak-coef", 0));
        CHK(fdt_delprop(dtbuf, gpu, missing[i]));

        assert(run() == 0);
        assert(log_has(missing[i]));
        assert(log_has("failed to publish auxiliary operating points or leakage"));
        assert(!strcmp(status_of(dtbuf, "gpu"), "disabled"));
        assert(!strcmp(status_of(dtbuf, "/reserved-memory/uat-handoff"), "okay"));
        assert(!strcmp(status_of(dtbuf, "/reserved-memory/uat-pagetables"), "okay"));
        assert(!strcmp(status_of(dtbuf, "/reserved-memory/uat-ttbs"), "okay"));
        assert(!unguarded_faults);
    }
}
#endif
#endif
static void t8122_27_start_refused_diag(void)
{
    /* A refused start keeps chosen.aurora,t8122-gpu-power-diag=1 as before. */
    prepare_27_start();
    CHK(fdt_delprop(dtbuf, fdt_path_offset(dtbuf, "/soc/gpu@292400000"), "power-domains"));
    CHK(fdt_setprop_string(dtbuf, fdt_path_offset(dtbuf, "/chosen"), "aurora,t8122-gpu-power-diag",
                           "1"));
    run();
    assert(!strcmp(status_of(dtbuf, "/soc/gpu@292400000"), "disabled"));
    assert(strcmp(status_of(dtbuf, "/soc/mbox@292408000"), "okay"));
    assert(identity_u32("probe-result") == T8122_ID_PASS);
    assert(pmgr_enables == 1 && pmgr_disables == 1 && pmgr_off == 1);
    assert(log_has("GPU and ASC remain disabled"));
}
static void t8122_25_handoff_v1(void)
{
    /* 26.6.2 (two segments) is unchanged: version 1, two VAs and flags <1 0>. */
    prepare_25(0, 0);
    run();
    assert(gpu_u32("apple,m3-handoff-version") == 1);
    int len;
    const fdt32_t *flags = gpu_prop("apple,firmware-segment-flags", &len);
    assert(flags && len == 8 && fdt32_ld(flags) == 1 && fdt32_ld(flags + 1) == 0);
    assert(log_has("handoff published, GPU left disabled"));
}
#endif

#ifdef G15_NEW
/* ---------- T8142 (M5, G17): the reserved regions of the firmware's data ---------- */

/* The J813's sgx regions on macOS 27.0 (26A428), from its ADT. */
#define T8142_GFX_DATA   0x10002444000UL
#define T8142_GFX1_DATA  0x1000250c000UL
#define T8142_DT_FW_DATA 0x10002444000UL /* the kernel DT's own default */

/*
 * The perf-state shape: the J813 has perf-state-count 13 and gpu-num-perf-states 12, the J704
 * (MacBook Pro 14-inch, M5) 14 and 13 with its own states (338..1620 MHz). The DT's OPP count is
 * set apart, so a scenario can give a DT that does not match its ADT.
 */
static u32 t8142_count = 13, t8142_num_states = 12, t8142_opps = 13;
static bool t8142_j704_states;
/*
 * apple,sram-microvolt in the GPU node: -1 leaves it out (every G17 SoC but T8142), otherwise
 * that many 0 cells. With t8142_sram_overflow the ADT's top SRAM state cannot be given in uV.
 */
static int t8142_sram_cells = -1;
static bool t8142_sram_overflow;
/*
 * opp-microvolt-sram in each OPP: -1 leaves it out, otherwise that many 0 cells; the OPP at
 * t8142_opp_sram_skip (if >= 0) goes without it.
 */
static int t8142_opp_sram_cells = -1, t8142_opp_sram_skip = -1;

/* J704 ADT perf-states (MHz, mV): 0 first, as on the J813 */
static const u32 t8142_j704_mhz[14] = {0,    338,  486,  636,  796,  888,  988,
                                       1084, 1182, 1278, 1374, 1470, 1578, 1620};
static const u32 t8142_j704_mv[14] = {0,   610, 625, 655, 700, 725,  745,
                                      775, 805, 840, 885, 940, 1010, 1030};
/* J704 ADT perf-states-sram (mV): a 770 mV floor, then the core voltage */
static const u32 t8142_j704_sram_mv[14] = {770, 770, 770, 770, 770, 770,  770,
                                           775, 805, 840, 885, 940, 1010, 1030};

static void t8142_shape(u32 count, u32 num_states, u32 opps, bool j704_states)
{
    t8142_count = count;
    t8142_num_states = num_states;
    t8142_opps = opps;
    t8142_j704_states = j704_states;
}

static void t8142_setup(bool shared_ro, u64 ro0_base, bool fw_data_node)
{
    chip_id = 0x8142;
    log_len = trace_len = 0;
    log_buf[0] = trace_buf[0] = 0;
    exc_guard = GUARD_OFF;
    exc_count = 0;
    n_hnodes = 0;
    memset(hnodes, 0, sizeof(hnodes));

    const char *sgx = "/arm-io/sgx";
    struct perf_state states[G17_MAX_PERF_STATES + 1];
    assert(t8142_count <= ARRAY_SIZE(states));
    for (u32 i = 0; i < t8142_count; i++)
        states[i] =
            t8142_j704_states
                ? (struct perf_state){t8142_j704_mhz[i] * 1000000u, t8142_j704_mv[i]}
                : (struct perf_state){i ? 300000000u + 100000000u * i : 0, i ? 600 + 20 * i : 0};
    hset_u32(sgx, "perf-state-count", t8142_count);
    hset_u32(sgx, "gpu-num-perf-states", t8142_num_states);
    hset_u32(sgx, "perf-state-table-count", 1);
    hset(sgx, "perf-states", states, t8142_count * sizeof(states[0]));
    struct perf_state sram[G17_MAX_PERF_STATES + 1];
    for (u32 i = 0; i < t8142_count; i++) {
        sram[i] = states[i];
        if (t8142_j704_states)
            sram[i].volt = t8142_j704_sram_mv[i];
    }
    if (t8142_sram_overflow)
        sram[t8142_count - 1].volt = UINT32_MAX / 1000 + 1;
    hset(sgx, "perf-states-sram", sram, t8142_count * sizeof(sram[0]));
    static const struct {
        const char *name;
        u64 base, size;
    } regions[] = {
        {"gfx-handoff", 0x103fff30000UL, 0x4000},
        {"gfx-shared-l2-region", 0x103fff34000UL, 0x4000},
        {"gfx-shared-region", 0x103fff38000UL, 0x80000},
        {"gpu-region", 0x103fffb8000UL, 0x4000},
        {"gfx-data", T8142_GFX_DATA, 0xc0000},
        {"gfx1-data", T8142_GFX1_DATA, 0xb4000},
    };
    for (size_t i = 0; i < ARRAY_SIZE(regions); i++) {
        char prop[64];
        snprintf(prop, sizeof(prop), "%s-base", regions[i].name);
        hset_u64(sgx, strdup(prop), regions[i].base);
        snprintf(prop, sizeof(prop), "%s-size", regions[i].name);
        hset_u64(sgx, strdup(prop), regions[i].size);
    }
    if (shared_ro) {
        hset_u64(sgx, "gfx-data-shared-ro-base", ro0_base);
        hset_u64(sgx, "gfx-data-shared-ro-size", 0x8000);
        hset_u64(sgx, "gfx1-data-shared-ro-base", 0x100025c0000UL);
        hset_u64(sgx, "gfx1-data-shared-ro-size", 0x8000);
    }

    void *dt = dtbuf;
    CHK(fdt_create_empty_tree(dt, sizeof(dtbuf)));
    CHK(fdt_setprop_u32(dt, 0, "#address-cells", 2));
    CHK(fdt_setprop_u32(dt, 0, "#size-cells", 2));
    int aliases = fdt_add_subnode(dt, 0, "aliases");
    CHK(aliases);
    CHK(fdt_setprop_string(dt, aliases, "gpu", "/soc/gpu@582600000"));
    CHK(fdt_add_subnode(dt, 0, "chosen"));
    int opps = fdt_add_subnode(dt, 0, "opp-table");
    CHK(opps);
    CHK(fdt_setprop_u32(dt, opps, "phandle", 0x40));
    for (int i = (int)t8142_opps - 1; i >= 0; i--) {
        char name[16];
        snprintf(name, sizeof(name), "opp%02d", i);
        int opp = fdt_add_subnode(dt, opps, name);
        CHK(opp);
        CHK(fdt_setprop_u64(dt, opp, "opp-hz", 0));
        CHK(fdt_setprop_u32(dt, opp, "opp-microvolt", 0));
        if (t8142_opp_sram_cells >= 0 && i != t8142_opp_sram_skip) {
            static const fdt32_t zero[2];
            assert(t8142_opp_sram_cells <= (int)ARRAY_SIZE(zero));
            CHK(fdt_setprop(dt, opp, "opp-microvolt-sram", zero,
                            t8142_opp_sram_cells * sizeof(zero[0])));
        }
    }
    int resv = fdt_add_subnode(dt, 0, "reserved-memory");
    CHK(resv);
    static const char *const nodes[] = {"uat-handoff", "uat-l2-pagetables", "uat-pagetables",
                                        "uat-ttbs",    "gfx-data",          "gfx1-data"};
    for (size_t i = 0; i < ARRAY_SIZE(nodes); i++)
        add_resv(dt, resv, nodes[i], 0x50 + i);
    if (fw_data_node) {
        int n = fdt_add_subnode(dt, resv, "fw-data");
        CHK(n);
        fdt64_t reg[2];
        fdt64_st(&reg[0], T8142_DT_FW_DATA);
        fdt64_st(&reg[1], 0x184000);
        CHK(fdt_setprop(dt, n, "reg", reg, sizeof(reg)));
    }
    int soc = fdt_add_subnode(dt, 0, "soc");
    CHK(soc);
    int gpu = fdt_add_subnode(dt, soc, "gpu@582600000");
    CHK(gpu);
    CHK(fdt_setprop_string(dt, gpu, "compatible", "apple,agx-t8142"));
    CHK(fdt_setprop_u32(dt, gpu, "operating-points-v2", 0x40));
    if (t8142_sram_cells >= 0) {
        static const fdt32_t zero[G17_MAX_PERF_STATES + 1];
        assert(t8142_sram_cells <= (int)ARRAY_SIZE(zero));
        CHK(fdt_setprop(dt, gpu, "apple,sram-microvolt", zero, t8142_sram_cells * sizeof(zero[0])));
    }
}

static void t8142_reg(const char *path, u64 *base, u64 *size)
{
    int n = fdt_path_offset(dtbuf, path), len;
    assert(n >= 0);
    const fdt64_t *reg = fdt_getprop(dtbuf, n, "reg", &len);
    assert(reg && len == 16);
    *base = fdt64_ld(&reg[0]);
    *size = fdt64_ld(&reg[1]);
}

static void t8142_expect_gpu_on(void)
{
    assert(strcmp(status_of(dtbuf, "/soc/gpu@582600000"), "disabled"));
    u64 base, size;
    t8142_reg("/reserved-memory/gfx-data", &base, &size);
    assert(base == T8142_GFX_DATA && size == 0xc0000);
    t8142_reg("/reserved-memory/gfx1-data", &base, &size);
    assert(base == T8142_GFX1_DATA && size == 0xb4000);
}

/* macOS 27.0: both roles' __DATA and __DATA_SHARED_RO, contiguous, become fw-data. */
static void t8142_fw_data(void)
{
    t8142_setup(true, T8142_GFX_DATA + 0xc0000, true);
    CHK(dt_set_gpu_g17(dtbuf, &g17_soc_t8142));
    t8142_expect_gpu_on();
    u64 base, size;
    t8142_reg("/reserved-memory/fw-data", &base, &size);
    assert(base == T8142_GFX_DATA && size == 0x184000);
    assert(!strcmp(status_of(dtbuf, "/reserved-memory/fw-data"), "okay"));
}

/* Firmware without __DATA_SHARED_RO leaves fw-data as the DT has it. */
static void t8142_fw_data_no_shared_ro(void)
{
    t8142_setup(false, 0, true);
    CHK(dt_set_gpu_g17(dtbuf, &g17_soc_t8142));
    t8142_expect_gpu_on();
    assert(prop_len(dtbuf, "/reserved-memory/fw-data", "status") < 0);
}

/* A __DATA_SHARED_RO placed apart from its __DATA is not covered by one region. */
static void t8142_fw_data_apart(void)
{
    t8142_setup(true, T8142_GFX_DATA + 0xc4000, true);
    CHK(dt_set_gpu_g17(dtbuf, &g17_soc_t8142));
    t8142_expect_gpu_on();
    assert(prop_len(dtbuf, "/reserved-memory/fw-data", "status") < 0);
    assert(log_has("firmware data segments are not contiguous"));
}

/* A DT without the node is filled as before. */
static void t8142_no_fw_data_node(void)
{
    t8142_setup(true, T8142_GFX_DATA + 0xc0000, false);
    CHK(dt_set_gpu_g17(dtbuf, &g17_soc_t8142));
    t8142_expect_gpu_on();
    assert(fdt_path_offset(dtbuf, "/reserved-memory/fw-data") < 0);
}

/* J704: 14 perf states and a 14-entry OPP table, filled from the ADT, top state 1620 MHz. */
static void t8142_j704(void)
{
    t8142_shape(14, 13, 14, true);
    t8142_setup(true, T8142_GFX_DATA + 0xc0000, true);
    CHK(dt_set_gpu_g17(dtbuf, &g17_soc_t8142));
    t8142_expect_gpu_on();
    u64 base, size;
    t8142_reg("/reserved-memory/fw-data", &base, &size);
    assert(base == T8142_GFX_DATA && size == 0x184000);
    int opps = fdt_path_offset(dtbuf, "/opp-table"), opp, i = 0;
    assert(opps >= 0);
    fdt_for_each_subnode(opp, dtbuf, opps)
    {
        int len;
        const fdt64_t *hz = fdt_getprop(dtbuf, opp, "opp-hz", &len);
        assert(hz && len == 8 && fdt64_ld(hz) == t8142_j704_mhz[i] * 1000000ull);
        const fdt32_t *uv = fdt_getprop(dtbuf, opp, "opp-microvolt", &len);
        assert(uv && len == 4 && fdt32_ld(uv) == t8142_j704_mv[i] * 1000u);
        i++;
    }
    assert(i == 14);
    assert(!log_has("disabling GPU"));
}

/* J704 ADT with a 13-entry (J813) OPP table: the GPU is disabled, and the log says why. */
static void t8142_j704_dt13(void)
{
    t8142_shape(14, 13, 13, true);
    t8142_setup(true, T8142_GFX_DATA + 0xc0000, true);
    CHK(dt_set_gpu_g17(dtbuf, &g17_soc_t8142));
    assert(!strcmp(status_of(dtbuf, "/soc/gpu@582600000"), "disabled"));
    assert(log_has("ADT has 14 perf states, the DT 13 OPPs"));
}

/* J813 ADT with a 14-entry table: disabled, as a J704 table on a J813 must not be filled. */
static void t8142_j813_dt14(void)
{
    t8142_shape(13, 12, 14, false);
    t8142_setup(true, T8142_GFX_DATA + 0xc0000, true);
    CHK(dt_set_gpu_g17(dtbuf, &g17_soc_t8142));
    assert(!strcmp(status_of(dtbuf, "/soc/gpu@582600000"), "disabled"));
}

/* gpu-num-perf-states must be perf-state-count - 1: 14 states with 12 is refused. */
static void t8142_mixed_shape(void)
{
    t8142_shape(14, 12, 14, true);
    t8142_setup(true, T8142_GFX_DATA + 0xc0000, true);
    CHK(dt_set_gpu_g17(dtbuf, &g17_soc_t8142));
    assert(!strcmp(status_of(dtbuf, "/soc/gpu@582600000"), "disabled"));
}

/* More states than G17_MAX_PERF_STATES, even with a matching DT, are refused. */
static void t8142_too_many_states(void)
{
    t8142_shape(G17_MAX_PERF_STATES + 1, G17_MAX_PERF_STATES, G17_MAX_PERF_STATES + 1, false);
    t8142_setup(true, T8142_GFX_DATA + 0xc0000, true);
    CHK(dt_set_gpu_g17(dtbuf, &g17_soc_t8142));
    assert(!strcmp(status_of(dtbuf, "/soc/gpu@582600000"), "disabled"));
}

/* A single perf state is refused. */
static void t8142_one_state(void)
{
    t8142_shape(1, 0, 1, false);
    t8142_setup(true, T8142_GFX_DATA + 0xc0000, true);
    CHK(dt_set_gpu_g17(dtbuf, &g17_soc_t8142));
    assert(!strcmp(status_of(dtbuf, "/soc/gpu@582600000"), "disabled"));
}

/* J704 with apple,sram-microvolt: every 0 cell becomes the ADT's perf-states-sram, in uV. */
static void t8142_j704_sram(void)
{
    t8142_shape(14, 13, 14, true);
    t8142_sram_cells = 14;
    t8142_setup(true, T8142_GFX_DATA + 0xc0000, true);
    CHK(dt_set_gpu_g17(dtbuf, &g17_soc_t8142));
    t8142_expect_gpu_on();
    int gpu = fdt_path_offset(dtbuf, "/soc/gpu@582600000"), len;
    const fdt32_t *uv = fdt_getprop(dtbuf, gpu, "apple,sram-microvolt", &len);
    assert(uv && len == 14 * 4);
    for (int i = 0; i < 14; i++)
        assert(fdt32_ld(&uv[i]) == t8142_j704_sram_mv[i] * 1000u);
    assert(!log_has("disabling GPU"));
}

/*
 * A node without apple,sram-microvolt neither gains it nor has its SRAM table checked: an
 * ADT SRAM state that does not fit in uV leaves the GPU on.
 */
static void t8142_sram_absent(void)
{
    t8142_shape(14, 13, 14, true);
    t8142_sram_overflow = true;
    t8142_setup(true, T8142_GFX_DATA + 0xc0000, true);
    CHK(dt_set_gpu_g17(dtbuf, &g17_soc_t8142));
    t8142_expect_gpu_on();
    assert(prop_len(dtbuf, "/soc/gpu@582600000", "apple,sram-microvolt") < 0);
    assert(!log_has("disabling GPU"));
}

/* One cell short of the ADT's perf states: the GPU is disabled and the cells stay 0. */
static void t8142_sram_wrong_len(void)
{
    t8142_shape(14, 13, 14, true);
    t8142_sram_cells = 13;
    t8142_setup(true, T8142_GFX_DATA + 0xc0000, true);
    CHK(dt_set_gpu_g17(dtbuf, &g17_soc_t8142));
    assert(!strcmp(status_of(dtbuf, "/soc/gpu@582600000"), "disabled"));
    int gpu = fdt_path_offset(dtbuf, "/soc/gpu@582600000"), len;
    const fdt32_t *uv = fdt_getprop(dtbuf, gpu, "apple,sram-microvolt", &len);
    assert(uv && len == 13 * 4);
    for (int i = 0; i < 13; i++)
        assert(fdt32_ld(&uv[i]) == 0);
}

/* An ADT SRAM state that does not fit in uV, with the property: disabled, nothing written. */
static void t8142_sram_overflow_refused(void)
{
    t8142_shape(14, 13, 14, true);
    t8142_sram_cells = 14;
    t8142_sram_overflow = true;
    t8142_setup(true, T8142_GFX_DATA + 0xc0000, true);
    CHK(dt_set_gpu_g17(dtbuf, &g17_soc_t8142));
    assert(!strcmp(status_of(dtbuf, "/soc/gpu@582600000"), "disabled"));
    int gpu = fdt_path_offset(dtbuf, "/soc/gpu@582600000"), len;
    const fdt32_t *uv = fdt_getprop(dtbuf, gpu, "apple,sram-microvolt", &len);
    assert(uv && len == 14 * 4);
    for (int i = 0; i < 14; i++)
        assert(fdt32_ld(&uv[i]) == 0);
    int opps = fdt_path_offset(dtbuf, "/opp-table"), opp;
    fdt_for_each_subnode(opp, dtbuf, opps)
    {
        const fdt32_t *core = fdt_getprop(dtbuf, opp, "opp-microvolt", &len);
        assert(core && fdt32_ld(core) == 0);
    }
}

/* Every OPP's opp-microvolt-sram cell, in uV; want == NULL expects them all still 0. */
static void t8142_expect_opp_sram(const u32 *want_mv, int n)
{
    int opps = fdt_path_offset(dtbuf, "/opp-table"), opp, i = 0, len;
    assert(opps >= 0);
    fdt_for_each_subnode(opp, dtbuf, opps)
    {
        const fdt32_t *uv = fdt_getprop(dtbuf, opp, "opp-microvolt-sram", &len);
        assert(uv && len == 4);
        assert(fdt32_ld(uv) == (want_mv ? want_mv[i] * 1000u : 0));
        i++;
    }
    assert(i == n);
}

/*
 * J704 with opp-microvolt-sram in every OPP: each becomes its perf-states-sram voltage, next to
 * the core voltage from perf-states, and the GPU node gains no apple,sram-microvolt.
 */
static void t8142_opp_sram(void)
{
    t8142_shape(14, 13, 14, true);
    t8142_opp_sram_cells = 1;
    t8142_setup(true, T8142_GFX_DATA + 0xc0000, true);
    CHK(dt_set_gpu_g17(dtbuf, &g17_soc_t8142));
    t8142_expect_gpu_on();
    t8142_expect_opp_sram(t8142_j704_sram_mv, 14);
    int opps = fdt_path_offset(dtbuf, "/opp-table"), opp, i = 0, len;
    fdt_for_each_subnode(opp, dtbuf, opps)
    {
        const fdt32_t *uv = fdt_getprop(dtbuf, opp, "opp-microvolt", &len);
        assert(uv && len == 4 && fdt32_ld(uv) == t8142_j704_mv[i] * 1000u);
        i++;
    }
    assert(prop_len(dtbuf, "/soc/gpu@582600000", "apple,sram-microvolt") < 0);
    assert(!log_has("disabling GPU"));
}

/* The J813 shape (13 states): the same fill. */
static void t8142_opp_sram_j813(void)
{
    t8142_opp_sram_cells = 1;
    t8142_setup(true, T8142_GFX_DATA + 0xc0000, true);
    CHK(dt_set_gpu_g17(dtbuf, &g17_soc_t8142));
    t8142_expect_gpu_on();
    u32 want[13];
    for (u32 i = 0; i < 13; i++)
        want[i] = i ? 600 + 20 * i : 0;
    t8142_expect_opp_sram(want, 13);
}

/* One OPP without the property: the GPU is disabled and no cell is written. */
static void t8142_opp_sram_partial(void)
{
    t8142_shape(14, 13, 14, true);
    t8142_opp_sram_cells = 1;
    t8142_opp_sram_skip = 5;
    t8142_setup(true, T8142_GFX_DATA + 0xc0000, true);
    CHK(dt_set_gpu_g17(dtbuf, &g17_soc_t8142));
    assert(!strcmp(status_of(dtbuf, "/soc/gpu@582600000"), "disabled"));
    assert(log_has("13 of 14 OPPs have opp-microvolt-sram"));
    int opps = fdt_path_offset(dtbuf, "/opp-table"), opp, len;
    fdt_for_each_subnode(opp, dtbuf, opps)
    {
        const fdt32_t *uv = fdt_getprop(dtbuf, opp, "opp-microvolt-sram", &len);
        assert(!uv || fdt32_ld(uv) == 0);
    }
}

/* Two cells per OPP (a two-table layout) on a one-table ADT: disabled, nothing written. */
static void t8142_opp_sram_wrong_len(void)
{
    t8142_shape(14, 13, 14, true);
    t8142_opp_sram_cells = 2;
    t8142_setup(true, T8142_GFX_DATA + 0xc0000, true);
    CHK(dt_set_gpu_g17(dtbuf, &g17_soc_t8142));
    assert(!strcmp(status_of(dtbuf, "/soc/gpu@582600000"), "disabled"));
    int opps = fdt_path_offset(dtbuf, "/opp-table"), opp, len;
    fdt_for_each_subnode(opp, dtbuf, opps)
    {
        const fdt32_t *uv = fdt_getprop(dtbuf, opp, "opp-microvolt-sram", &len);
        assert(uv && len == 8 && fdt32_ld(&uv[0]) == 0 && fdt32_ld(&uv[1]) == 0);
    }
}

/* An ADT SRAM state that does not fit in uV, with the OPP property: disabled, nothing written. */
static void t8142_opp_sram_overflow(void)
{
    t8142_shape(14, 13, 14, true);
    t8142_opp_sram_cells = 1;
    t8142_sram_overflow = true;
    t8142_setup(true, T8142_GFX_DATA + 0xc0000, true);
    CHK(dt_set_gpu_g17(dtbuf, &g17_soc_t8142));
    assert(!strcmp(status_of(dtbuf, "/soc/gpu@582600000"), "disabled"));
    t8142_expect_opp_sram(NULL, 14);
}

/* Both layouts at once (node table and OPP cells): both get the same voltages. */
static void t8142_opp_sram_and_node(void)
{
    t8142_shape(14, 13, 14, true);
    t8142_sram_cells = 14;
    t8142_opp_sram_cells = 1;
    t8142_setup(true, T8142_GFX_DATA + 0xc0000, true);
    CHK(dt_set_gpu_g17(dtbuf, &g17_soc_t8142));
    t8142_expect_gpu_on();
    t8142_expect_opp_sram(t8142_j704_sram_mv, 14);
    int gpu = fdt_path_offset(dtbuf, "/soc/gpu@582600000"), len;
    const fdt32_t *uv = fdt_getprop(dtbuf, gpu, "apple,sram-microvolt", &len);
    assert(uv && len == 14 * 4);
    for (int i = 0; i < 14; i++)
        assert(fdt32_ld(&uv[i]) == t8142_j704_sram_mv[i] * 1000u);
}

#if !G17_FILL_SRAM
/*
 * A direct Stage 1 OS boot (CHAINLOADING without ESP_STAGE2) does not fill SRAM voltages, so it
 * must not judge the per-OPP SRAM cells either: whatever their layout, the GPU setup goes on as
 * before the fill existed and every cell keeps the DT's value. Ways this could fail: the width
 * check, the all-or-none check or the ADT overflow check disables the GPU; a cell is written.
 */
static void t8142_stage1_opp_sram_untouched(int cells)
{
    int opps = fdt_path_offset(dtbuf, "/opp-table"), opp, len;
    assert(opps >= 0);
    fdt_for_each_subnode(opp, dtbuf, opps)
    {
        const fdt32_t *uv = fdt_getprop(dtbuf, opp, "opp-microvolt-sram", &len);
        if (!uv)
            continue;
        assert(len == cells * 4);
        for (int i = 0; i < cells; i++)
            assert(fdt32_ld(&uv[i]) == 0);
    }
    assert(!log_has("disabling GPU"));
    assert(!log_has("OPPs have opp-microvolt-sram"));
}

/* Every OPP has one cell: the GPU is set up, the cells stay 0. */
static void t8142_stage1_opp_sram(void)
{
    t8142_shape(14, 13, 14, true);
    t8142_opp_sram_cells = 1;
    t8142_setup(true, T8142_GFX_DATA + 0xc0000, true);
    CHK(dt_set_gpu_g17(dtbuf, &g17_soc_t8142));
    t8142_expect_gpu_on();
    t8142_stage1_opp_sram_untouched(1);
}

/* One OPP without the property: Stage 1 ignores the layout, as before. */
static void t8142_stage1_opp_sram_partial(void)
{
    t8142_shape(14, 13, 14, true);
    t8142_opp_sram_cells = 1;
    t8142_opp_sram_skip = 5;
    t8142_setup(true, T8142_GFX_DATA + 0xc0000, true);
    CHK(dt_set_gpu_g17(dtbuf, &g17_soc_t8142));
    t8142_expect_gpu_on();
    t8142_stage1_opp_sram_untouched(1);
}

/* Two cells per OPP: not checked in Stage 1. */
static void t8142_stage1_opp_sram_wrong_len(void)
{
    t8142_shape(14, 13, 14, true);
    t8142_opp_sram_cells = 2;
    t8142_setup(true, T8142_GFX_DATA + 0xc0000, true);
    CHK(dt_set_gpu_g17(dtbuf, &g17_soc_t8142));
    t8142_expect_gpu_on();
    t8142_stage1_opp_sram_untouched(2);
}

/* An ADT SRAM state that does not fit in uV: Stage 1 never converts it. */
static void t8142_stage1_opp_sram_overflow(void)
{
    t8142_shape(14, 13, 14, true);
    t8142_opp_sram_cells = 1;
    t8142_sram_overflow = true;
    t8142_setup(true, T8142_GFX_DATA + 0xc0000, true);
    CHK(dt_set_gpu_g17(dtbuf, &g17_soc_t8142));
    t8142_expect_gpu_on();
    t8142_stage1_opp_sram_untouched(1);
}
#endif

/* ---------- T8140 (A18 Pro, G17P): both roles' __DATA as gpu-fw-data ---------- */

/* The J700's sgx data regions, from its ADT: gfx-data, then gfx1-data right after it. */
#define T8140_GFX_DATA             0x10001d7c000UL
#define T8140_GFX_DATA_SIZE        0x134000UL
#define T8140_GFX1_DATA            (T8140_GFX_DATA + T8140_GFX_DATA_SIZE)
#define T8140_GFX1_DATA_SIZE       0x12c000UL
/* The J700's 27.2 sgx data layout: each role's __DATA followed by its __DATA_SHARED_RO. */
#define T8140_272_GFX_DATA         0x10001d2c000UL
#define T8140_272_GFX_DATA_SIZE    0xc0000UL
#define T8140_272_GFX_RO           (T8140_272_GFX_DATA + T8140_272_GFX_DATA_SIZE)
#define T8140_272_GFX_RO_SIZE      0x8000UL
#define T8140_272_GFX1_DATA        (T8140_272_GFX_RO + T8140_272_GFX_RO_SIZE)
#define T8140_272_GFX1_DATA_SIZE   0xb8000UL
#define T8140_272_GFX1_RO          (T8140_272_GFX1_DATA + T8140_272_GFX1_DATA_SIZE)
#define T8140_272_GFX1_RO_SIZE     0x8000UL
#define T8140_272_SPAN_SIZE        (T8140_272_GFX1_RO + T8140_272_GFX1_RO_SIZE - T8140_272_GFX_DATA)
#define T8140_GPU                  "/soc/gpu@482600000"

enum t8140_case {
    T8140_CONTIGUOUS,
    T8140_APART,       /* gfx1-data one page after the end of gfx-data */
    T8140_NO_GFX1,     /* the ADT has no gfx1-data */
    T8140_ON_RESERVED, /* another enabled reserved-memory node covers part of the span */
    T8140_UNALIGNED,   /* gfx-data-size not a multiple of 16 KiB */
    T8140_SHARED_RO,   /* 27.2: gfx-data, gfx-data-shared-ro, gfx1-data, gfx1-data-shared-ro */
    T8140_SHARED_RO_APART,      /* gap between gfx-data-shared-ro and gfx1-data */
    T8140_SHARED_RO_NO_GFX1_RO, /* gfx1-data-shared-ro missing/zero */
    T8140_SHARED_RO_UNALIGNED,  /* gfx-data-shared-ro-size not a multiple of 16 KiB */
    T8140_SHARED_RO_ON_RESERVED, /* neighbour overlaps gfx1-data-shared-ro */
};

static void t8140_setup(enum t8140_case c, bool fw_data_node)
{
    chip_id = 0x8140;
    log_len = trace_len = 0;
    log_buf[0] = trace_buf[0] = 0;
    exc_guard = GUARD_OFF;
    exc_count = 0;
    n_hnodes = 0;
    memset(hnodes, 0, sizeof(hnodes));

    const char *sgx = "/arm-io/sgx";
    struct perf_state states[16];
    for (int i = 0; i < 16; i++)
        states[i] = (struct perf_state){i ? 300000000u + 80000000u * i : 0, i ? 600 + 20 * i : 0};
    hset_u32(sgx, "perf-state-count", 16);
    hset_u32(sgx, "gpu-num-perf-states", 15);
    hset_u32(sgx, "perf-state-table-count", 1);
    hset(sgx, "perf-states", states, sizeof(states));
    hset(sgx, "perf-states-sram", states, sizeof(states));
    static const struct {
        const char *name;
        u64 base, size;
    } regions[] = {
        {"gfx-handoff", 0x10221b10000UL, 0x4000},
        {"gfx-shared-l2-region", 0x10221b14000UL, 0x4000},
        {"gfx-shared-region", 0x10221b18000UL, 0x80000},
        {"gpu-region", 0x10221b98000UL, 0x4000},
    };
    for (size_t i = 0; i < ARRAY_SIZE(regions); i++) {
        char prop[64];
        snprintf(prop, sizeof(prop), "%s-base", regions[i].name);
        hset_u64(sgx, strdup(prop), regions[i].base);
        snprintf(prop, sizeof(prop), "%s-size", regions[i].name);
        hset_u64(sgx, strdup(prop), regions[i].size);
    }
    bool shared_ro = c >= T8140_SHARED_RO;
    if (shared_ro) {
        hset_u64(sgx, "gfx-data-base", T8140_272_GFX_DATA);
        hset_u64(sgx, "gfx-data-size", T8140_272_GFX_DATA_SIZE);
        hset_u64(sgx, "gfx-data-shared-ro-base", T8140_272_GFX_RO);
        hset_u64(sgx, "gfx-data-shared-ro-size",
                 c == T8140_SHARED_RO_UNALIGNED ? T8140_272_GFX_RO_SIZE + 0x1000
                                                : T8140_272_GFX_RO_SIZE);
        u64 gfx1_base = T8140_272_GFX1_DATA + (c == T8140_SHARED_RO_APART ? 0x4000 : 0);
        hset_u64(sgx, "gfx1-data-base", gfx1_base);
        hset_u64(sgx, "gfx1-data-size", T8140_272_GFX1_DATA_SIZE);
        if (c == T8140_SHARED_RO_NO_GFX1_RO) {
            hset_u64(sgx, "gfx1-data-shared-ro-base", 0);
            hset_u64(sgx, "gfx1-data-shared-ro-size", 0);
        } else {
            hset_u64(sgx, "gfx1-data-shared-ro-base", gfx1_base + T8140_272_GFX1_DATA_SIZE);
            hset_u64(sgx, "gfx1-data-shared-ro-size", T8140_272_GFX1_RO_SIZE);
        }
    } else {
        hset_u64(sgx, "gfx-data-base", T8140_GFX_DATA);
        hset_u64(sgx, "gfx-data-size",
                 c == T8140_UNALIGNED ? T8140_GFX_DATA_SIZE + 0x1000 : T8140_GFX_DATA_SIZE);
        if (c != T8140_NO_GFX1) {
            hset_u64(sgx, "gfx1-data-base", T8140_GFX1_DATA + (c == T8140_APART ? 0x4000 : 0));
            hset_u64(sgx, "gfx1-data-size", T8140_GFX1_DATA_SIZE);
        }
        /* 26A428 has no __DATA_SHARED_RO on T8140: the ADT carries the properties as zero */
        hset_u64(sgx, "gfx-data-shared-ro-base", 0);
        hset_u64(sgx, "gfx-data-shared-ro-size", 0);
        hset_u64(sgx, "gfx1-data-shared-ro-base", 0);
        hset_u64(sgx, "gfx1-data-shared-ro-size", 0);
    }

    void *dt = dtbuf;
    CHK(fdt_create_empty_tree(dt, sizeof(dtbuf)));
    CHK(fdt_setprop_u32(dt, 0, "#address-cells", 2));
    CHK(fdt_setprop_u32(dt, 0, "#size-cells", 2));
    int aliases = fdt_add_subnode(dt, 0, "aliases");
    CHK(aliases);
    CHK(fdt_setprop_string(dt, aliases, "gpu", T8140_GPU));
    CHK(fdt_add_subnode(dt, 0, "chosen"));
    int opps = fdt_add_subnode(dt, 0, "opp-table");
    CHK(opps);
    CHK(fdt_setprop_u32(dt, opps, "phandle", 0x40));
    for (int i = 15; i >= 0; i--) {
        char name[16];
        snprintf(name, sizeof(name), "opp%02d", i);
        int opp = fdt_add_subnode(dt, opps, name);
        CHK(opp);
        CHK(fdt_setprop_u64(dt, opp, "opp-hz", 0));
        CHK(fdt_setprop_u32(dt, opp, "opp-microvolt", 0));
    }
    int resv = fdt_add_subnode(dt, 0, "reserved-memory");
    CHK(resv);
    CHK(fdt_setprop_u32(dt, resv, "#address-cells", 2));
    CHK(fdt_setprop_u32(dt, resv, "#size-cells", 2));
    static const char *const nodes[] = {"uat-handoff", "uat-l2-pagetables", "uat-pagetables",
                                        "uat-ttbs"};
    for (size_t i = 0; i < ARRAY_SIZE(nodes); i++)
        add_resv(dt, resv, nodes[i], 0x50 + i);
    /* The video codec's firmware ends where gfx-data starts, the next region starts after gfx1 */
    u64 span_start = shared_ro ? T8140_272_GFX_DATA : T8140_GFX_DATA;
    u64 span_end = shared_ro ? (T8140_272_GFX_DATA + T8140_272_SPAN_SIZE)
                             : (T8140_GFX1_DATA + T8140_GFX1_DATA_SIZE);
    const u64 neighbours[][2] = {
        {0x10001c4c000UL, span_start - 0x10001c4c000UL},
        {span_end, 0x4000},
    };
    for (size_t i = 0; i < ARRAY_SIZE(neighbours); i++) {
        char name[48];
        snprintf(name, sizeof(name), "asc-firmware@%lx", (unsigned long)neighbours[i][0]);
        int n = fdt_add_subnode(dt, resv, name);
        CHK(n);
        fdt64_t reg[2];
        bool overlap = (c == T8140_ON_RESERVED || c == T8140_SHARED_RO_ON_RESERVED) && i;
        fdt64_st(&reg[0], neighbours[i][0] - (overlap ? 0x4000 : 0));
        fdt64_st(&reg[1], neighbours[i][1]);
        CHK(fdt_setprop(dt, n, "reg", reg, sizeof(reg)));
        CHK(fdt_setprop(dt, n, "no-map", NULL, 0));
    }
    if (fw_data_node) {
        add_resv(dt, resv, "gpu-fw-data", 0x60);
        CHK(fdt_setprop(dt, fdt_path_offset(dt, "/reserved-memory/gpu-fw-data"), "no-map", NULL,
                        0));
    }
    int soc = fdt_add_subnode(dt, 0, "soc");
    CHK(soc);
    int gpu = fdt_add_subnode(dt, soc, "gpu@482600000");
    CHK(gpu);
    CHK(fdt_setprop_string(dt, gpu, "compatible", "apple,agx-t8140"));
    CHK(fdt_setprop_u32(dt, gpu, "operating-points-v2", 0x40));
}

static void t8140_expect_gpu_on(void)
{
    assert(strcmp(status_of(dtbuf, T8140_GPU), "disabled"));
    u64 base, size;
    t8142_reg("/reserved-memory/uat-ttbs", &base, &size);
    assert(base == 0x10221b98000UL && size == 0x4000);
}

/* Both roles' __DATA, back to back, become one no-map gpu-fw-data region. */
static void t8140_fw_data(void)
{
    t8140_setup(T8140_CONTIGUOUS, true);
    CHK(dt_set_gpu_g17(dtbuf, &g17_soc_t8140));
    t8140_expect_gpu_on();
    u64 base, size;
    t8142_reg("/reserved-memory/gpu-fw-data", &base, &size);
    assert(base == T8140_GFX_DATA && size == T8140_GFX_DATA_SIZE + T8140_GFX1_DATA_SIZE);
    assert(!strcmp(status_of(dtbuf, "/reserved-memory/gpu-fw-data"), "okay"));
    assert(prop_len(dtbuf, "/reserved-memory/gpu-fw-data", "no-map") == 0);
}

/* What one region cannot describe, or what is not the firmware's alone, stays disabled. */
static void t8140_expect_no_fw_data(const char *why)
{
    CHK(dt_set_gpu_g17(dtbuf, &g17_soc_t8140));
    t8140_expect_gpu_on();
    u64 base, size;
    t8142_reg("/reserved-memory/gpu-fw-data", &base, &size);
    assert(!base && !size);
    assert(!strcmp(status_of(dtbuf, "/reserved-memory/gpu-fw-data"), "disabled"));
    assert(log_has(why));
}

static void t8140_fw_data_apart(void)
{
    t8140_setup(T8140_APART, true);
    t8140_expect_no_fw_data("firmware data segments are not contiguous");
}

static void t8140_fw_data_no_gfx1(void)
{
    t8140_setup(T8140_NO_GFX1, true);
    t8140_expect_no_fw_data("no valid gfx1-data");
}

static void t8140_fw_data_on_reserved(void)
{
    t8140_setup(T8140_ON_RESERVED, true);
    t8140_expect_no_fw_data("overlaps /reserved-memory/asc-firmware@");
}

static void t8140_fw_data_unaligned(void)
{
    t8140_setup(T8140_UNALIGNED, true);
    t8140_expect_no_fw_data("no valid gfx-data");
}

/* A DT without the node is filled as before. */
static void t8140_no_fw_data_node(void)
{
    t8140_setup(T8140_CONTIGUOUS, false);
    CHK(dt_set_gpu_g17(dtbuf, &g17_soc_t8140));
    t8140_expect_gpu_on();
    assert(fdt_path_offset(dtbuf, "/reserved-memory/gpu-fw-data") < 0);
    assert(!log_has("gpu-fw-data"));
}

/* 27.2: both roles' __DATA and contiguous __DATA_SHARED_RO tails span one gpu-fw-data region. */
static void t8140_fw_data_shared_ro(void)
{
    t8140_setup(T8140_SHARED_RO, true);
    CHK(dt_set_gpu_g17(dtbuf, &g17_soc_t8140));
    t8140_expect_gpu_on();
    u64 base, size;
    t8142_reg("/reserved-memory/gpu-fw-data", &base, &size);
    assert(base == T8140_272_GFX_DATA && size == T8140_272_SPAN_SIZE);
    assert(size == 0x188000UL);
    assert(!strcmp(status_of(dtbuf, "/reserved-memory/gpu-fw-data"), "okay"));
    assert(prop_len(dtbuf, "/reserved-memory/gpu-fw-data", "no-map") == 0);
}

static void t8140_fw_data_shared_ro_apart(void)
{
    t8140_setup(T8140_SHARED_RO_APART, true);
    t8140_expect_no_fw_data("firmware data segments are not contiguous");
}

static void t8140_fw_data_shared_ro_no_gfx1_ro(void)
{
    t8140_setup(T8140_SHARED_RO_NO_GFX1_RO, true);
    t8140_expect_no_fw_data("firmware data segments are not contiguous");
}

static void t8140_fw_data_shared_ro_unaligned(void)
{
    t8140_setup(T8140_SHARED_RO_UNALIGNED, true);
    t8140_expect_no_fw_data("firmware data segments are not contiguous");
}

static void t8140_fw_data_shared_ro_on_reserved(void)
{
    t8140_setup(T8140_SHARED_RO_ON_RESERVED, true);
    t8140_expect_no_fw_data("overlaps /reserved-memory/asc-firmware@");
}
#endif

static const struct {
    const char *name;
    void (*fn)(void);
} scenarios[] = {
#ifdef G15_NEW
    {"gpu-absent-sgx", gpu_absent_sgx},
    {"gpu-absent-sgx-firmware", gpu_absent_sgx_firmware},
#endif
#ifdef G15_FW26
#ifdef G15_NEW
    {"t6030-27-handoff", t6030_27_handoff},
    {"t6030-27-handoff-a000", t6030_27_handoff_a000},
    {"t6030-27-afr-already-on", t6030_27_afr_already_on},
    {"t6030-27-missing-alias", t6030_27_missing_alias},
    {"t6030-27-incompatible-alias", t6030_27_incompatible_alias},
    {"t6030-27-unknown-image", t6030_27_unknown_image},
    {"t6030-27-identity-failure", t6030_27_identity_failure},
    {"t6030-27-unlisted-board-default", t6030_27_unlisted_board_default},
    {"t6030-27-owner-disabled", t6030_27_owner_disabled},
    {"t6030-27-config-lost", t6030_27_config_lost},
    {"t6030-27-full-fdt", t6030_27_full_fdt},
    {"t6030-27-closure-restore-fail", t6030_27_closure_restore_fail},
    {"t6030-27-reserve-partial-overlap", t6030_27_reserve_partial_overlap},
    {"t8122-27-diag-release-failure", t8122_27_diag_release_failure},
    {"t8122-27-reserve-failure", t8122_27_reserve_failure},
    {"t6030-27-reserve-failure", t6030_27_reserve_failure},
    {"t6031-27-handoff", t6031_27_handoff},
    {"t6031-27-handoff-a000", t6031_27_handoff_a000},
    {"t6031-27-unknown-image", t6031_27_unknown_image},
    {"t6031-27-header-uuid", t6031_27_header_uuid},
    {"t6031-27-header-text-size", t6031_27_header_text_size},
    {"t6031-27-header-branch", t6031_27_header_branch},
    {"t6031-27-header-carveout", t6031_27_header_carveout},
    {"t6031-27-two-segments", t6031_27_two_segments},
    {"t6031-27-four-segments", t6031_27_four_segments},
    {"t6031-27-odd-segments", t6031_27_odd_segments},
    {"t6031-27-nub-segments", t6031_27_nub_segments},
    {"t6031-27-identity-mismatch", t6031_27_identity_mismatch},
    {"t6031-27-identity-fault", t6031_27_identity_fault},
    {"t6031-27-coredump-absent", t6031_27_coredump_absent},
    {"t6031-27-other-mailbox", t6031_27_other_mailbox},
    {"t6031-27-dt-window", t6031_27_dt_window},
    {"t6031-27-not-armed", t6031_27_not_armed},
    {"m3max-27-off-reserves", m3max_27_off_reserves},
    {"m3max-27-default", m3max_27_default},
    {"m3max-27-no-display", m3max_27_no_display},
    {"m3max-27-owner-off", m3max_27_owner_off},
    {"m3max-27-other-image", m3max_27_other_image},
    {"m3max-27-other-gpu", m3max_27_other_gpu},
    {"m3max-27-adt-mismatch", m3max_27_adt_mismatch},
    {"t6031-27-small-dt", t6031_27_small_dt},
    {"t6031-27-refused-reserves-all", t6031_27_refused_reserves_all},
    {"t6031-27-refused-reserve-failure", t6031_27_refused_reserve_failure},
    {"t6031-14-image", t6031_14_image},
    {"g14s-27-pmp-domain", g14s_27_pmp_domain},
    {"g14c-27-identity", g14c_27_identity},
#if !defined(CHAINLOADING) || defined(ESP_STAGE2)
    {"g14s-27-handoff", g14s_27_handoff},
    {"g14c-27-pmp-domain", g14c_27_pmp_domain},
    {"g14c-27-handoff", g14c_27_handoff},
    {"g14c-27-aux-opp", g14c_27_aux_opp},
    {"g14c-27-opp-overflow", g14c_27_opp_overflow},
#endif
#endif
    {"t8122-25-calibrated", t8122_25_calibrated},
    {"t8122-25-wrong-input-compat", t8122_25_wrong_input_compat},
    {"t8122-25-short-calibration", t8122_25_short_calibration},
    {"t8122-25-overflow-voltage", t8122_25_overflow_voltage},
    {"t8122-25-identity-failure", t8122_25_identity_failure},
    {"t8122-25-no-intent", t8122_25_no_intent},
    {"t8122-25-no-fuse", t8122_25_no_fuse},
    {"t8122-25-wrong-os", t8122_25_wrong_os},
    {"t8122-25-j615-refused", t8122_25_j615_refused},
    {"t8122-25-missing-calibration", t8122_25_missing_calibration},
    {"t8122-25-handoff-v1", t8122_25_handoff_v1},
    {"t8122-27-handoff", t8122_27_handoff},
    {"t8122-27-two-segments", t8122_27_two_segments},
    {"t8122-27-ro-gap", t8122_27_ro_gap},
    {"t8122-27-ro-mismatch", t8122_27_ro_mismatch},
    {"t8122-27-shared-rw", t8122_27_shared_rw},
    {"t8122-27-data-flags", t8122_27_data_flags},
    {"t8122-27-names", t8122_27_names},
    {"t8122-27-identity", t8122_27_identity},
    {"t8122-27-no-identity", t8122_27_no_identity},
    {"t8122-27-start", t8122_27_start},
    {"t8122-27-start-t8122-mailbox", t8122_27_start_t8122_mailbox},
    {"t8122-27-start-values-absent", t8122_27_start_values_absent},
    {"t8122-27-start-fast-die-absent", t8122_27_start_fast_die_absent},
    {"t8122-27-start-coredump-absent", t8122_27_start_coredump_absent},
    {"t8122-27-start-value-malformed", t8122_27_start_value_malformed},
    {"t8122-27-start-value-zero", t8122_27_start_value_zero},
    {"t8122-27-start-no-pmp", t8122_27_start_no_pmp},
    {"t8122-27-start-no-power-domain", t8122_27_start_no_power_domain},
    {"t8122-27-start-other-mailbox", t8122_27_start_other_mailbox},
    {"t8122-27-start-owner-off", t8122_27_start_owner_off},
    {"t8122-27-start-identity-mismatch", t8122_27_start_identity_mismatch},
    {"t8122-27-restore-failure", t8122_27_restore_failure},
    {"t8122-27-start-refused-diag", t8122_27_start_refused_diag},
#if !defined(CHAINLOADING) || defined(ESP_STAGE2)
    {"g13s-27-identity", g13s_27_identity},
    {"g13c-27-identity", g13c_27_identity},
    {"g13d-27-identity", g13d_27_identity},
    {"g13d-27-handoff", g13d_27_handoff},
    {"g14d-27-identity", g14d_27_identity},
    {"g14d-27-pmp-domain", g14d_27_pmp_domain},
    {"g14d-27-handoff", g14d_27_handoff},
#endif
#endif
    {"t6030-dry", t6030_dry},
    {"t6030-armed", t6030_armed},
#ifdef G15_NEW
    {"t6030-fw-reserved", t6030_fw_reserved},
#endif
    {"t6030-unknown-fw", t6030_unknown_fw},
    {"t6030-wrong-id", t6030_wrong_id},
    {"t6030-core-mask", t6030_core_mask},
    {"t6030-fuse-fault", t6030_fuse_fault},
    {"t6030-id-fault", t6030_id_fault},
    {"t6030-region-in-ram", t6030_region_in_ram},
    {"t6030-nub-mismatch", t6030_nub_mismatch},
    {"t6030-dt-sgx-mismatch", t6030_dt_sgx_mismatch},
    {"t6030-bad-pstate", t6030_bad_pstate},
    {"t6030-no-table-count", t6030_no_table_count},
    {"t6030-power-fail", t6030_power_fail},
    {"t6030-small-dt", t6030_small_dt},
    {"t6030-tiny-dt", t6030_tiny_dt},
    {"t6030-no-alias", t6030_no_alias},
    {"t6030-wrong-compat", t6030_wrong_compat},
    {"t6030-standin-switch", t6030_standin_switch},
#if defined(G15_NEW) || defined(G15_T8122_BASE)
    {"t8122-default", t8122_default},
    {"t8122-armed-refuses", t8122_armed_refuses},
    {"t8122-j613-switch-off", t8122_j613_switch_off},
#endif
#ifdef G15_NEW
    {"t8122-pipeline", t8122_pipeline},
    {"t8122-closure-on", t8122_closure_on},
    {"t8122-wrong-id", t8122_wrong_id},
    {"t8122-two-dies", t8122_two_dies},
    {"t8122-mask-beyond-slots", t8122_mask_beyond_slots},
    {"t8122-tables-exceed-clusters", t8122_tables_exceed_clusters},
    {"t8122-release-fails", t8122_release_fails},
    {"t8122-small-dt", t8122_small_dt},
    {"t8122-with-diag-optin", t8122_with_diag_optin},
    {"t8122-powered-identity", t8122_powered_identity},
    {"t8122-diag-release-failure", t8122_diag_release_failure},
    {"t8122-powered-identity-counts", t8122_powered_identity_counts},
    {"t8122-powered-identity-counts2", t8122_powered_identity_counts2},
    {"t8122-powered-identity-counts-fault", t8122_powered_identity_counts_fault},
    {"t8122-powered-identity-counts2-fault", t8122_powered_identity_counts2_fault},
    {"t8122-j613-image-admitted", t8122_j613_image_admitted},
    {"t8122-asc-preflight-enables", t8122_asc_preflight_enables},
    {"t8122-asc-preflight-full-optin-noop", t8122_asc_preflight_full_optin_noop},
    {"t8122-j613-standin-10", t8122_j613_standin_10},
    {"t8122-j613-standin-8", t8122_j613_standin_8},
    {"t8122-j613-standin-only", t8122_j613_standin_only},
    {"t8122-j613-standin-missing-value", t8122_j613_standin_missing_value},
    {"t8122-j613-standin-bad-mask-size", t8122_j613_standin_bad_mask_size},
    {"t8122-j613-standin-bad-sram", t8122_j613_standin_bad_sram},
    {"t8122-j613-standin-idleoff", t8122_j613_standin_idleoff},
    {"t8122-j613-standin-idleoff-malformed", t8122_j613_standin_idleoff_malformed},
    {"t8122-j613-standin-sram-above", t8122_j613_standin_sram_above},
    {"t8122-j613-standin-sram-above-floor", t8122_j613_standin_sram_above_floor},
    {"t8122-j613-standin-sram-below", t8122_j613_standin_sram_below},
    {"t8122-j613-standin-g15s-image", t8122_j613_standin_g15s_image},
    {"t8122-j613-standin-no-room", t8122_j613_standin_no_room},
    {"t8122-j613-standin-wrong-id", t8122_j613_standin_wrong_id},
    {"t8122-fuse-decode", t8122_fuse_decode},
    {"t8122-j613-fuse-export", t8122_j613_fuse_export},
    {"t8122-fuse-other-board", t8122_fuse_other_board},
    {"t8122-j613-fuse-fault", t8122_j613_fuse_fault},
    {"t8122-j613-standin-fuse-off", t8122_j613_standin_fuse_off},
    {"t8122-j613-standin-fuse-on", t8122_j613_standin_fuse_on},
    {"t8122-j613-standin-fuse-on-fault", t8122_j613_standin_fuse_on_fault},
    {"t8122-standin-fuse-not-air", t8122_standin_fuse_not_air},
    {"t8122-j615-full14", t8122_j615_full14},
    {"t8122-air-per-mac-power", t8122_air_per_mac_power},
    {"t8122-j615-full14-unknown-image", t8122_j615_full14_unknown_image},
    {"t8122-j615-full14-missing-power", t8122_j615_full14_missing_power},
    {"t8122-j615-full14-fuse-fault", t8122_j615_full14_fuse_fault},
    {"t8142-fw-data", t8142_fw_data},
    {"t8142-fw-data-no-shared-ro", t8142_fw_data_no_shared_ro},
    {"t8142-fw-data-apart", t8142_fw_data_apart},
    {"t8142-no-fw-data-node", t8142_no_fw_data_node},
    {"t8142-j704", t8142_j704},
    {"t8142-j704-dt13", t8142_j704_dt13},
    {"t8142-j813-dt14", t8142_j813_dt14},
    {"t8142-mixed-shape", t8142_mixed_shape},
    {"t8142-too-many-states", t8142_too_many_states},
    {"t8142-one-state", t8142_one_state},
    {"t8142-j704-sram", t8142_j704_sram},
    {"t8142-sram-absent", t8142_sram_absent},
    {"t8142-sram-wrong-len", t8142_sram_wrong_len},
    {"t8142-sram-overflow", t8142_sram_overflow_refused},
    {"t8142-opp-sram", t8142_opp_sram},
    {"t8142-opp-sram-j813", t8142_opp_sram_j813},
    {"t8142-opp-sram-partial", t8142_opp_sram_partial},
    {"t8142-opp-sram-wrong-len", t8142_opp_sram_wrong_len},
    {"t8142-opp-sram-overflow", t8142_opp_sram_overflow},
    {"t8142-opp-sram-and-node", t8142_opp_sram_and_node},
#if !G17_FILL_SRAM
    {"t8142-stage1-opp-sram", t8142_stage1_opp_sram},
    {"t8142-stage1-opp-sram-partial", t8142_stage1_opp_sram_partial},
    {"t8142-stage1-opp-sram-wrong-len", t8142_stage1_opp_sram_wrong_len},
    {"t8142-stage1-opp-sram-overflow", t8142_stage1_opp_sram_overflow},
#endif
    {"t8140-fw-data", t8140_fw_data},
    {"t8140-fw-data-apart", t8140_fw_data_apart},
    {"t8140-fw-data-no-gfx1", t8140_fw_data_no_gfx1},
    {"t8140-fw-data-on-reserved", t8140_fw_data_on_reserved},
    {"t8140-fw-data-unaligned", t8140_fw_data_unaligned},
    {"t8140-no-fw-data-node", t8140_no_fw_data_node},
    {"t8140-fw-data-shared-ro", t8140_fw_data_shared_ro},
    {"t8140-fw-data-shared-ro-apart", t8140_fw_data_shared_ro_apart},
    {"t8140-fw-data-shared-ro-no-gfx1-ro", t8140_fw_data_shared_ro_no_gfx1_ro},
    {"t8140-fw-data-shared-ro-unaligned", t8140_fw_data_shared_ro_unaligned},
    {"t8140-fw-data-shared-ro-on-reserved", t8140_fw_data_shared_ro_on_reserved},
#endif
};

#undef printf
int main(int argc, char **argv)
{
    if (argc != 2)
        return 2;
    for (size_t i = 0; i < ARRAY_SIZE(scenarios); i++) {
        if (!strcmp(argv[1], "list")) {
            puts(scenarios[i].name);
            continue;
        }
        if (strcmp(argv[1], scenarios[i].name))
            continue;
        scenarios[i].fn();
        report(dtbuf);
        return 0;
    }
    return strcmp(argv[1], "list") ? 2 : 0;
}

/* The only T8152 fixture here omits the entire GPU. */
int dt_set_gpu_t8152(void *dt)
{
    (void)dt;
    assert(!"unexpected T8152 firmware admission in the absent-SGX fixture");
    return -1;
}

/* These fixtures exercise G15/M3 only. Fail if dispatch unexpectedly reaches M4. */
int dt_set_gpu_m4(void *dt)
{
    (void)dt;
    assert(!"unexpected M4 dispatch in the G15/M3 host fixture");
    return -1;
}
