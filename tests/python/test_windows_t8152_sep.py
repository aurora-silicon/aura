# SPDX-License-Identifier: GPL-2.0-only
"""Host tests for universal ADT-driven Windows Touch ID EL2 support
(src/hv/windows/hv_sep_j804.c + src/adt_gpio.c).

Compiles production src/hv/windows/hv_sep_j804.c and src/adt_gpio.c unchanged
(with -DHV_SEP_J804_HOST_TEST) under Clang + ASan/UBSan and verifies:
  - J804 (T8152): Gen3 DART SID 0 2-table-level mapping + dart-tlbi-aperture,
    ASCWrap-v8 post-office mailbox (128-bit/64-bit/32-bit), SEPFW carveout deny,
    GPIO/PMGR alias isolation, APFS xART HVC + 64-bit wrap guards.
  - J514s (T6030): T8110 DART SID 0 + dart_shutdown on map/post-check failure,
    Stage-2 hv_unmap of dart-sep and asc_mbox, APFS/GPT overflow guards, native
    XARTWIN1 window + coherent snapshot writes.
  - Universal ADT-driven discovery across M1..M6:
      * J516c (T6031): /arm-io/nub-gpio0 power pin, /arm-io/gpio0 ready pin,
        virtual PMGR parent walk, R3 Mode 1, dynamic j516c os_id_domain + j516 tag.
      * J813 (T8142): V3 Mode 2, dart,t8110 reg[0] ignoring live GAPF reg[1..2].
      * T8112 (M2): 32-bit arena DVA (0x4000) + active-low power GPIO bit-0 inversion.
      * T6020 (M2 Pro): R3 Mode 2 flag + 0x100_0000_4000 DVA.
      * T8103 (M1 J293 Mode 2 & J313 Mode 1) and T6000 (M1 Pro Mode 2):
        dart,t8020 / dart,t6000 SID 0 + cold-boot SEPFW mapping at 0x1000000 +
        J804_MESA_FLAG_COLD_BOOT | J804_MESA_FLAG_SEPOS13 + bad SEPFW rejection.
      * Fail-closed checks: J700 SMC pcLD non-GPIO rail, sensorless desktop,
        missing/unknown sensor-id, OOB ready GPIO pin, non-GPIO interrupt-parent,
        missing PMGR PS registers.
"""

import os
from pathlib import Path
import shutil
import subprocess

REPO = Path(__file__).resolve().parents[2]


def _asan_host_env():
    env = os.environ.copy()
    opts = env.get("ASAN_OPTIONS", "")
    if "detect_leaks=" not in opts:
        env["ASAN_OPTIONS"] = f"{opts}:detect_leaks=0" if opts else "detect_leaks=0"
    return env


SEP_STUBS = {
    "types.h": """
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
typedef uint64_t u64;
typedef uint32_t u32;
typedef uint16_t u16;
typedef uint8_t u8;
#define PACKED __attribute__((packed))
#define BIT(n) (1ULL << (n))
#define GENMASK(h, l) (((~0ULL) - (1ULL << (l)) + 1ULL) & (~0ULL >> (63 - (h))))
""",
    "soc.h": """
#pragma once
#define T8103 0x8103
#define T8112 0x8112
#define T8122 0x8122
#define T8132 0x8132
#define T8142 0x8142
#define T8152 0x8152
#define T6000 0x6000
#define T6001 0x6001
#define T6020 0x6020
#define T6021 0x6021
#define T6030 0x6030
#define T6031 0x6031
#define T6040 0x6040
#define T6041 0x6041
#define T6050 0x6050
""",
    "string.h": "#pragma once\n#include <string.h>\n",
    "malloc.h": """
#pragma once
#include <stdlib.h>
static inline void *memalign(size_t align, size_t size)
{
    void *p = NULL;
    if (posix_memalign(&p, align < sizeof(void *) ? sizeof(void *) : align, size) != 0)
        return NULL;
    return p;
}
""",
    "cpu_regs.h": "#pragma once\n",
    "memory.h": """
#pragma once
#include "types.h"
#define MAIR_IDX_NORMAL_NC 1
#define PERM_RW 0
static inline void dc_cvac_range(void *p, size_t sz) { (void)p; (void)sz; }
static inline void dc_civac_range(void *p, size_t sz) { (void)p; (void)sz; }
static inline void mmu_flush_own_tlb(void) {}
static inline void mmu_add_mapping(u64 from, u64 to, u64 sz, int mair, int perm)
{ (void)from; (void)to; (void)sz; (void)mair; (void)perm; }
""",
    "mtp_dart_t8152.h": """
#pragma once
#include "types.h"
#define MTP_DART_PAGE 0x4000ULL
#define MTP_DART_ENTRIES 2048U
static inline u64 mtp_dart_leaf_pte(u64 pa) { return (pa & ~0x3FFFULL) | 3ULL; }
static inline u64 mtp_dart_table_pte(u64 pa) { return (pa & ~0x3FFFULL) | 3ULL; }
""",
    "exception.h": """
#pragma once
enum exc_guard_t { GUARD_OFF, GUARD_SKIP, GUARD_MARK, GUARD_RETURN, GUARD_SILENT = 0x100 };
extern volatile enum exc_guard_t exc_guard;
extern volatile int exc_count;
""",
    "adt.h": """
#pragma once
#include "types.h"
extern void *adt;
int adt_get_child_count(const void *adt, int offset);
int adt_first_child_offset(const void *adt, int offset);
int adt_next_sibling_offset(const void *adt, int offset);
int adt_path_offset(const void *adt, const char *path);
int adt_path_offset_trace(const void *adt, const char *path, int *offsets);
const char *adt_get_name(const void *adt, int nodeoffset);
const void *adt_getprop(const void *adt, int node, const char *name, u32 *lenp);
int adt_getprop_copy(const void *adt, int node, const char *name, void *out, size_t size);
int adt_get_reg(const void *adt, int *path, const char *prop, int idx, u64 *addr, u64 *size);
bool adt_is_compatible(const void *adt, int nodeoffset, const char *compat);
#define ADT_GETPROP(a, n, k, out) adt_getprop_copy(a, n, k, out, sizeof(*(out)))
#define ADT_GETPROP_ARRAY(a, n, k, out) adt_getprop_copy(a, n, k, out, sizeof(out))
#define ADT_FOREACH_CHILD(adt, node)                                                               \\
    for (int _child_count = adt_get_child_count(adt, node); _child_count > 0; _child_count = 0)    \\
        for (node = adt_first_child_offset(adt, node); _child_count-- > 0 && node >= 0;            \\
             node = adt_next_sibling_offset(adt, node))
""",
    "hv_t8152.h": """
#pragma once
#include "types.h"
bool hv_t8152_policy_armed(void);
int hv_t8152_gpu_deny(u64 start, u64 end, const char *name);
int hv_t8152_allow(u64 ipa, u64 pa, u64 size, bool ro, const char *name);
int hv_t8152_borealis_mmio_allow(u64 base, u64 size, const char *name);
""",
    "hv.h": """
#pragma once
#include "types.h"
struct exc_info { int dummy; };
typedef bool(hv_hook_t)(struct exc_info *ctx, u64 addr, u64 *val, bool write, int width);
int hv_unmap(u64 from, u64 size);
int hv_map_hw(u64 from, u64 to, u64 size);
int hv_map_hw_ro(u64 from, u64 to, u64 size);
int hv_map_hook(u64 from, hv_hook_t *hook, u64 size);
""",
    "hv_ahci_nvme.h": """
#pragma once
#include "types.h"
bool hv_ahci_nvme_read_only(void);
bool hv_ahci_nvme_xart_read(u64 lba, void *buf);
bool hv_ahci_nvme_xart_write(u64 lba, const void *buf);
""",
    "nvme.h": """
#pragma once
#include "types.h"
void nvme_set_xart_fence(u32 nsid, u64 first, u64 last, bool writable);
void nvme_xart_set_writable(bool writable);
void nvme_clear_fence(void);
bool nvme_identify_ns(u32 nsid, void *buf);
bool nvme_read_blocks(u32 nsid, u64 lba, void *buf, u32 count);
bool nvme_xart_read_block(u64 lba, void *buf);
""",
    "dart.h": """
#pragma once
#include "types.h"
typedef struct dart_dev dart_dev_t;
enum dart_type_t { DART_T8020, DART_T8110, DART_T6000, DART_GEN3 };
dart_dev_t *dart_init(uintptr_t base, u8 device, bool keep_pts, enum dart_type_t type);
int dart_map(dart_dev_t *dart, uintptr_t iova, void *bfr, size_t len);
void dart_shutdown(dart_dev_t *dart);
""",
    "pmgr.h": """
#pragma once
#include "types.h"
struct pmgr_gate {
    u32 entry;
    u16 id;
    u8 die;
    bool found;
    bool virt;
    const char *name;
    u64 psreg;
    u16 parent[2];
};
int pmgr_adt_power_enable(const char *path);
int pmgr_adt_gate(const char *path, const char *prop, u32 index, struct pmgr_gate *gate);
int pmgr_device_gate(u8 die, u16 id, struct pmgr_gate *gate);
uintptr_t pmgr_psreg_by_name(int die, const char *name);
""",
    "utils.h": """
#pragma once
#include <stdio.h>
#include "types.h"
#define FIELD_GET(mask, val) (((val) & (mask)) >> __builtin_ctzll(mask))
#define FIELD_PREP(mask, val) ((((u64)(val)) << __builtin_ctzll(mask)) & (mask))
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#define SZ_4K  0x1000UL
#define SZ_16K 0x4000UL
#define ALIGN_UP(x, a) (((x) + ((a) - 1)) & ~((a) - 1))
#define ALIGN_DOWN(x, a) ((x) & ~((a) - 1))
#define UNUSED(x) ((void)(x))
extern u32 chip_id, board_id;
static inline void sysop(const char *op) { (void)op; }
void udelay(u32 us);
u32 read32(u64 addr);
u64 read64(u64 addr);
void write32(u64 addr, u32 val);
void write64(u64 addr, u64 val);
""",
    "mock_adt.h": r"""
#pragma once
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "adt.h"
#include "adt_gpio.h"
#include "pmgr.h"

#define MOCK_MAX_NODES 32
#define MOCK_MAX_PROPS 20
#define MOCK_MAX_REGS  4

struct mock_prop {
    char name[32];
    u8 data[64];
    u32 len;
};

struct mock_node {
    char name[32];
    char path[96];
    int parent;
    struct mock_prop props[MOCK_MAX_PROPS];
    unsigned nprops;
    struct { u64 base, size; } regs[MOCK_MAX_REGS];
    unsigned nregs;
};

static struct mock_node m_nodes[MOCK_MAX_NODES];
static unsigned m_nnodes;

static inline void mock_adt_reset(void)
{
    memset(m_nodes, 0, sizeof(m_nodes));
    m_nnodes = 0;
}

static inline int mock_add_node(int parent, const char *name)
{
    assert(m_nnodes < MOCK_MAX_NODES);
    int id = (int)m_nnodes++;
    struct mock_node *n = &m_nodes[id];
    n->parent = parent;
    snprintf(n->name, sizeof(n->name), "%s", name);
    if (parent < 0) {
        snprintf(n->path, sizeof(n->path), "/");
    } else if (m_nodes[parent].path[0] == '/' && m_nodes[parent].path[1] == '\0') {
        snprintf(n->path, sizeof(n->path), "/%s", name);
    } else {
        snprintf(n->path, sizeof(n->path), "%s/%s", m_nodes[parent].path, name);
    }
    return id;
}

static inline void mock_set_prop(int node, const char *name, const void *data, u32 len)
{
    assert(node >= 0 && (unsigned)node < m_nnodes && len <= 64);
    struct mock_node *n = &m_nodes[node];
    for (unsigned i = 0; i < n->nprops; i++) {
        if (!strcmp(n->props[i].name, name)) {
            if (len) memcpy(n->props[i].data, data, len);
            n->props[i].len = len;
            return;
        }
    }
    assert(n->nprops < MOCK_MAX_PROPS);
    struct mock_prop *p = &n->props[n->nprops++];
    snprintf(p->name, sizeof(p->name), "%s", name);
    if (len) memcpy(p->data, data, len);
    p->len = len;
}

static inline void mock_set_str(int node, const char *name, const char *s)
{
    mock_set_prop(node, name, s, (u32)strlen(s) + 1);
}

static inline void mock_set_u32(int node, const char *name, u32 v)
{
    mock_set_prop(node, name, &v, sizeof(v));
}

static inline void mock_set_u64(int node, const char *name, u64 v)
{
    mock_set_prop(node, name, &v, sizeof(v));
}

static inline void mock_set_u64_pair(int node, const char *name, u64 a, u64 b)
{
    u64 v[2] = { a, b };
    mock_set_prop(node, name, v, sizeof(v));
}

static inline void mock_set_func(int node, const char *name, u32 phandle, u32 fourcc, u32 pin,
                                 u32 ctrl)
{
    struct adt_function_gpio fn = { phandle, fourcc, pin, ctrl };
    mock_set_prop(node, name, &fn, sizeof(fn));
}

static inline void mock_add_reg(int node, u64 base, u64 size)
{
    assert(node >= 0 && (unsigned)node < m_nnodes);
    struct mock_node *n = &m_nodes[node];
    assert(n->nregs < MOCK_MAX_REGS);
    n->regs[n->nregs].base = base;
    n->regs[n->nregs].size = size;
    n->nregs++;
}

int adt_get_child_count(const void *a, int offset)
{
    (void)a;
    if (offset < 0 || (unsigned)offset >= m_nnodes) return 0;
    int cnt = 0;
    for (unsigned i = 0; i < m_nnodes; i++)
        if (m_nodes[i].parent == offset) cnt++;
    return cnt;
}

int adt_first_child_offset(const void *a, int offset)
{
    (void)a;
    if (offset < 0 || (unsigned)offset >= m_nnodes) return -1;
    for (unsigned i = 0; i < m_nnodes; i++)
        if (m_nodes[i].parent == offset) return (int)i;
    return -1;
}

int adt_next_sibling_offset(const void *a, int offset)
{
    (void)a;
    if (offset < 0 || (unsigned)offset >= m_nnodes) return -1;
    int parent = m_nodes[offset].parent;
    for (unsigned i = (unsigned)offset + 1; i < m_nnodes; i++)
        if (m_nodes[i].parent == parent) return (int)i;
    return -1;
}

int adt_path_offset(const void *a, const char *path)
{
    (void)a;
    for (unsigned i = 0; i < m_nnodes; i++)
        if (!strcmp(m_nodes[i].path, path)) return (int)i;
    return -1;
}

int adt_path_offset_trace(const void *a, const char *path, int *offsets)
{
    int id = adt_path_offset(a, path);
    if (id >= 0 && offsets) offsets[0] = id;
    return id;
}

const char *adt_get_name(const void *a, int node)
{
    (void)a;
    if (node < 0 || (unsigned)node >= m_nnodes) return NULL;
    return m_nodes[node].name;
}

const void *adt_getprop(const void *a, int node, const char *name, u32 *lenp)
{
    (void)a;
    if (node < 0 || (unsigned)node >= m_nnodes) return NULL;
    struct mock_node *n = &m_nodes[node];
    for (unsigned i = 0; i < n->nprops; i++) {
        if (!strcmp(n->props[i].name, name)) {
            if (lenp) *lenp = n->props[i].len;
            return n->props[i].data;
        }
    }
    return NULL;
}

int adt_getprop_copy(const void *a, int node, const char *name, void *out, size_t size)
{
    u32 len = 0;
    const void *p = adt_getprop(a, node, name, &len);
    if (!p || len != size) return -1;
    memcpy(out, p, size);
    return (int)len;
}

int adt_get_reg(const void *a, int *path, const char *prop, int idx, u64 *addr, u64 *size)
{
    (void)a;
    if (!path || strcmp(prop, "reg") != 0) return -1;
    int id = path[0];
    if (id < 0 || (unsigned)id >= m_nnodes) return -1;
    struct mock_node *n = &m_nodes[id];
    if (idx < 0 || (unsigned)idx >= n->nregs) return -1;
    if (addr) *addr = n->regs[idx].base;
    if (size) *size = n->regs[idx].size;
    return 0;
}

bool adt_is_compatible(const void *a, int node, const char *compat)
{
    u32 len = 0;
    const char *p = adt_getprop(a, node, "compatible", &len);
    if (!p || !len) return false;
    u32 pos = 0;
    size_t clen = strlen(compat);
    while (pos < len) {
        u32 end = pos;
        while (end < len && p[end] != '\0') end++;
        if (end - pos == clen && !memcmp(p + pos, compat, clen))
            return true;
        pos = end + 1;
    }
    return false;
}

/* Mock PMGR table + power_enable recorder */
#define MOCK_MAX_GATES 16
static struct pmgr_gate m_gates[MOCK_MAX_GATES];
static unsigned m_ngates;
static char m_pmgr_enabled[8][64];
static unsigned m_pmgr_enabled_n;

static inline void mock_pmgr_reset(void)
{
    memset(m_gates, 0, sizeof(m_gates));
    m_ngates = 0;
    memset(m_pmgr_enabled, 0, sizeof(m_pmgr_enabled));
    m_pmgr_enabled_n = 0;
}

static inline void mock_add_gate(u8 die, u16 id, const char *name, bool virt, u64 psreg,
                                 u16 parent0)
{
    assert(m_ngates < MOCK_MAX_GATES);
    struct pmgr_gate *g = &m_gates[m_ngates++];
    g->entry = ((u32)die << 28) | id;
    g->id = id;
    g->die = die;
    g->found = true;
    g->virt = virt;
    g->name = name;
    g->psreg = psreg;
    g->parent[0] = parent0;
    g->parent[1] = 0;
}

int pmgr_adt_power_enable(const char *path)
{
    if (m_pmgr_enabled_n < 8 && path)
        snprintf(m_pmgr_enabled[m_pmgr_enabled_n++], 64, "%s", path);
    return 0;
}

int pmgr_device_gate(u8 die, u16 id, struct pmgr_gate *gate)
{
    memset(gate, 0, sizeof(*gate));
    if (!id) return -1;
    for (unsigned i = 0; i < m_ngates; i++) {
        if (m_gates[i].die == die && m_gates[i].id == id) {
            *gate = m_gates[i];
            return 0;
        }
    }
    return 0;
}

int pmgr_adt_gate(const char *path, const char *prop, u32 index, struct pmgr_gate *gate)
{
    int node = adt_path_offset(adt, path);
    if (node < 0) return -1;
    u32 len = 0;
    const u32 *entries = adt_getprop(adt, node, prop, &len);
    if (!entries || index >= len / 4) return -1;
    u32 entry = 0;
    memcpy(&entry, &entries[index], sizeof(entry));
    return pmgr_device_gate((u8)(entry >> 28), (u16)(entry & 0xffffU), gate);
}

uintptr_t pmgr_psreg_by_name(int die, const char *name)
{
    for (unsigned i = 0; i < m_ngates; i++) {
        if ((int)m_gates[i].die == die && m_gates[i].name && !strcmp(m_gates[i].name, name) &&
            !m_gates[i].virt)
            return (uintptr_t)m_gates[i].psreg;
    }
    return 0;
}
""",
}


def _compile_and_run(tmp_path, harness_src, exe_name, expect_str):
    cc = shutil.which("clang") or "/usr/bin/clang"
    stubs = tmp_path / "stubs"
    stubs.mkdir(exist_ok=True)
    for name, text in SEP_STUBS.items():
        (stubs / name).write_text(text)
    for name in ("hv_sep_j804.c", "hv_sep_j804.h", "hv_s2r_sep.c", "hv_s2r_sep.h"):
        shutil.copyfile(REPO / "src/hv/windows" / name, stubs / name)
    for name in ("adt_gpio.c", "adt_gpio.h"):
        shutil.copyfile(REPO / "src" / name, stubs / name)
    harness = tmp_path / f"{exe_name}.c"
    harness.write_text(harness_src)
    exe = tmp_path / exe_name
    subprocess.run(
        [cc, "-std=gnu11", "-O1", "-g", "-Wall", "-Wextra", "-Werror", "-Wno-format",
         # clang 22 and later: values a mock only keeps for the debugger
         "-Wno-unknown-warning-option", "-Wno-unused-but-set-global",
         "-DHV_SEP_J804_HOST_TEST",
         "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
         "-iquote", str(stubs),
         str(stubs / "hv_sep_j804.c"), str(stubs / "hv_s2r_sep.c"), str(stubs / "adt_gpio.c"),
         str(harness),
         "-o", str(exe)],
        check=True,
    )
    out = subprocess.run([str(exe)], check=True, capture_output=True, text=True, env=_asan_host_env())
    assert expect_str in out.stdout


SEP_HARNESS = r"""
#include <assert.h>
#include <stdlib.h>
#include <string.h>
#include "adt.h"
#include "dart.h"
#include "exception.h"
#include "hv.h"
#include "hv_ahci_nvme.h"
#include "hv_sep_j804.h"
#include "hv_t8152.h"
#include "mock_adt.h"
#include "nvme.h"
#include "soc.h"
#include "utils.h"

u32 chip_id = T8152, board_id = 0x22;
volatile enum exc_guard_t exc_guard = GUARD_OFF;
volatile int exc_count = 0;
void *adt = (void *)1;
void udelay(u32 us) { (void)us; }

/* Fake DRAM holding lpol & ibot manifests + SEPFW range */
static u8 fake_dram[0x20000] __attribute__((aligned(0x4000)));
static const u8 fake_preboot_uuid[16] = {
    0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88,
    0x99, 0xaa, 0xbb, 0xcc, 0xdd, 0xee, 0xff, 0x01,
};

/* Fake register file for dart-sep, GPIO, PMGR, mailbox */
struct regcell { u64 pa; u32 val; };
static struct regcell regs[64];
static unsigned regs_n;

static u32 *find_reg(u64 pa, bool create)
{
    for (unsigned i = 0; i < regs_n; i++)
        if (regs[i].pa == pa)
            return &regs[i].val;
    if (!create)
        return NULL;
    assert(regs_n < 64);
    regs[regs_n].pa = pa;
    regs[regs_n].val = 0;
    return &regs[regs_n++].val;
}

u32 read32(u64 addr)
{
    u32 *r = find_reg(addr, false);
    return r ? *r : 0;
}
void write32(u64 addr, u32 val)
{
    /* Model W1S on dart-sep ENABLE_STREAMS (0x288C80C00) */
    if (addr == 0x288C80C00UL) {
        *find_reg(addr, true) |= val;
        return;
    }
    *find_reg(addr, true) = val;
}
u64 read64(u64 addr) { return (u64)read32(addr) | ((u64)read32(addr + 4) << 32); }
void write64(u64 addr, u64 val) { write32(addr, (u32)val); write32(addr + 4, (u32)(val >> 32)); }

static u64 last_tlbi_ap, last_tlbi_lo, last_tlbi_hi;
static unsigned tlbi_calls;
void host_sep_tlbi(u64 ap, u64 lo, u64 hi)
{ last_tlbi_ap = ap; last_tlbi_lo = lo; last_tlbi_hi = hi; tlbi_calls++; }

static u64 mbox_rx_lo = 0x1122334455667788ULL, mbox_rx_hi = 0xaabbccddeeff0011ULL;
static u64 mbox_tx_lo, mbox_tx_hi;
static unsigned mbox_ldp_calls, mbox_stp_calls;
void host_sep_mbox_ldp(u64 pa, u64 *lo, u64 *hi)
{
    assert(pa == 0x28A710080UL);
    *lo = mbox_rx_lo;
    *hi = mbox_rx_hi;
    mbox_ldp_calls++;
}
void host_sep_mbox_stp(u64 pa, u64 lo, u64 hi)
{
    assert(pa == 0x28A710090UL);
    mbox_tx_lo = lo;
    mbox_tx_hi = hi;
    mbox_stp_calls++;
}

void aura_sha256(const void *data, size_t size, u8 digest[32])
{
    memset(digest, 0, 32);
    const u8 *p = data;
    for (size_t i = 0; i < size; i++)
        digest[i & 31] ^= (u8)(p[i] + (u8)(i * 17U + 3U));
}

static void expected_uuid(const char *domain, const u8 preboot[16], u8 out[16])
{
    u8 msg[80], digest[32];
    size_t dlen = strlen(domain);
    memcpy(msg, domain, dlen);
    memcpy(msg + dlen, preboot, 16);
    aura_sha256(msg, dlen + 16, digest);
    memcpy(out, digest, 16);
    out[6] = (u8)((out[6] & 0x0fU) | 0x50U);
    out[8] = (u8)((out[8] & 0x3fU) | 0x80U);
}

static void build_j804_adt(void)
{
    mock_adt_reset();
    mock_pmgr_reset();
    u64 base = (u64)(uintptr_t)fake_dram;

    int root = mock_add_node(-1, "");
    mock_set_str(root, "target-type", "J804");

    int chosen = mock_add_node(root, "chosen");
    mock_set_prop(chosen, "apfs-preboot-uuid", fake_preboot_uuid, 16);
    mock_set_u64(chosen, "dram-base", base);
    mock_set_u64(chosen, "dram-size", sizeof(fake_dram));
    int mmap = mock_add_node(chosen, "memory-map");
    mock_set_u64_pair(mmap, "SEPFW", base + 0x10000, 0x8000);
    int man = mock_add_node(chosen, "boot-object-manifests");
    mock_set_u64_pair(man, "lpol", base + 0x1000, 0x120);
    mock_set_u64_pair(man, "ibot", base + 0x2000, 0x240);

    int arm_io = mock_add_node(root, "arm-io");
    int spi2 = mock_add_node(arm_io, "spi2");
    mock_set_str(spi2, "compatible", "spi-1,spimc");
    mock_add_reg(spi2, 0x331108000UL, 0x4000UL);
    /* No clock-gates on T8152 (uses service-gates -> fallback to SPI_P/SPI2). */

    int mesa = mock_add_node(spi2, "mesa");
    mock_set_str(mesa, "compatible", "biosensor,mesa");
    mock_set_u32(mesa, "sensor-id", 0x3356U); /* V3 */
    mock_set_func(mesa, "function-mesa_pwr", 201, ADT_GPIO_FOURCC, 37, 0x101);
    mock_set_u32(mesa, "interrupt-parent", 200);
    u32 irqs[2] = { 164, 3 };
    mock_set_prop(mesa, "interrupts", irqs, sizeof(irqs));

    int nub_gpio = mock_add_node(arm_io, "nub-gpio");
    mock_set_u32(nub_gpio, "AAPL,phandle", 201);
    mock_set_str(nub_gpio, "compatible", "gpio,t8101");
    mock_set_u32(nub_gpio, "#gpio-pins", 64);
    mock_add_reg(nub_gpio, 0x3081F0000UL, 0x4000UL);

    int gpio0 = mock_add_node(arm_io, "gpio0");
    mock_set_u32(gpio0, "AAPL,phandle", 200);
    mock_set_str(gpio0, "compatible", "gpio,t8101");
    mock_set_u32(gpio0, "#gpio-pins", 256);
    mock_add_reg(gpio0, 0x31A000000UL, 0x4000UL);

    int sep = mock_add_node(arm_io, "sep");
    mock_set_str(sep, "compatible", "iop-sep,ascwrap-v8");
    mock_add_reg(sep, 0x28A600000UL, 0x74000UL);
    mock_add_reg(sep, 0x28A050000UL, 0x60000UL);
    mock_add_reg(sep, 0x28A700000UL, 0x14000UL);
    mock_set_u32(sep, "sepfw-booted", 1);

    int dart_sep = mock_add_node(arm_io, "dart-sep");
    mock_set_str(dart_sep, "compatible", "dart,gen3");
    mock_add_reg(dart_sep, 0x288C80000UL, 0x20000UL);
    mock_set_u64(dart_sep, "tlbi-aperture-offset", 0x880ULL);

    int tlbi = mock_add_node(arm_io, "dart-tlbi-aperture");
    mock_add_reg(tlbi, 0x200000000UL, 0x4000UL);
}

static u64 denied_start, denied_end;
static struct { u64 ipa, pa, size; bool ro; } allowed[8];
static unsigned allowed_n;
static struct { u64 base, size; hv_hook_t *fn; } hooks[8];
static unsigned hooks_n;
static u64 handoff_pa, arena_pa;

bool hv_t8152_policy_armed(void) { return true; }
int hv_t8152_gpu_deny(u64 start, u64 end, const char *name)
{ (void)name; denied_start = start; denied_end = end; return 0; }
int hv_t8152_allow(u64 ipa, u64 pa, u64 size, bool ro, const char *name)
{
    (void)name;
    assert(allowed_n < 8);
    allowed[allowed_n].ipa = ipa;
    allowed[allowed_n].pa = pa;
    allowed[allowed_n].size = size;
    allowed[allowed_n].ro = ro;
    allowed_n++;
    if (ipa == HV_MESA_HANDOFF_BASE) handoff_pa = pa;
    if (ipa == HV_MESA_ARENA_IPA) arena_pa = pa;
    return 0;
}
int hv_t8152_borealis_mmio_allow(u64 base, u64 size, const char *name)
{ (void)base; (void)size; (void)name; return 0; }
int hv_unmap(u64 from, u64 size) { (void)from; (void)size; return 0; }
int hv_map_hw(u64 from, u64 to, u64 size) { (void)from; (void)to; (void)size; return 0; }
int hv_map_hw_ro(u64 from, u64 to, u64 size) { (void)from; (void)to; (void)size; return 0; }
void nvme_clear_fence(void) {}
bool nvme_identify_ns(u32 nsid, void *buf) { (void)nsid; (void)buf; return false; }
bool nvme_read_blocks(u32 nsid, u64 lba, void *buf, u32 count)
{ (void)nsid; (void)lba; (void)buf; (void)count; return false; }
bool nvme_xart_read_block(u64 lba, void *buf) { (void)lba; (void)buf; return false; }
dart_dev_t *dart_init(uintptr_t base, u8 device, bool keep_pts, enum dart_type_t type)
{ (void)base; (void)device; (void)keep_pts; (void)type; return NULL; }
int dart_map(dart_dev_t *dart, uintptr_t iova, void *bfr, size_t len)
{ (void)dart; (void)iova; (void)bfr; (void)len; return -1; }
void dart_shutdown(dart_dev_t *dart) { (void)dart; }
int hv_map_hook(u64 from, hv_hook_t *hook, u64 size)
{
    assert(hooks_n < 8);
    hooks[hooks_n].base = from;
    hooks[hooks_n].size = size;
    hooks[hooks_n].fn = hook;
    hooks_n++;
    return 0;
}

static bool fake_ro = true;
static unsigned ahci_writes;
bool hv_ahci_nvme_read_only(void) { return fake_ro; }
bool hv_ahci_nvme_xart_read(u64 lba, void *buf) { (void)lba; memset(buf, 0x5A, 4096); return true; }
bool hv_ahci_nvme_xart_write(u64 lba, const void *buf)
{ (void)lba; (void)buf; ahci_writes++; return true; }
void nvme_set_xart_fence(u32 nsid, u64 first, u64 last, bool writable)
{ (void)nsid; (void)first; (void)last; (void)writable; }
void nvme_xart_set_writable(bool writable) { (void)writable; }

/* Minimal synthetic GPT+APFS image to exercise AHCI-path xART discovery + HVC wrap checks. */
#define J804_SYNTH_BLOCKS 2048U
static u8 j804_disk[J804_SYNTH_BLOCKS][4096];
static void j804_wr16(u8 *p, u32 off, u16 v) { p[off] = v; p[off + 1] = v >> 8; }
static void j804_wr32(u8 *p, u32 off, u32 v)
{ for (u32 i = 0; i < 4; i++) p[off + i] = (u8)(v >> (8 * i)); }
static void j804_wr64(u8 *p, u32 off, u64 v)
{ for (u32 i = 0; i < 8; i++) p[off + i] = (u8)(v >> (8 * i)); }
static void j804_sign_apfs(u8 *blk)
{
    u64 s1 = 0, s2 = 0;
    for (u32 off = 8; off < 4096; off += 4) {
        u32 w = (u32)blk[off] | ((u32)blk[off + 1] << 8) | ((u32)blk[off + 2] << 16) |
                ((u32)blk[off + 3] << 24);
        s1 = (s1 + w) % 0xFFFFFFFFULL;
        s2 = (s2 + s1) % 0xFFFFFFFFULL;
    }
    u64 c1 = (0xFFFFFFFFULL - (s1 + s2) % 0xFFFFFFFFULL) % 0xFFFFFFFFULL;
    u64 c2 = (0xFFFFFFFFULL - (s1 + c1) % 0xFFFFFFFFULL) % 0xFFFFFFFFULL;
    j804_wr64(blk, 0, (c2 << 32) | c1);
}
static bool j804_disk_read(void *opaque, u64 lba, u32 count, void *buf)
{
    (void)opaque;
    if (lba >= J804_SYNTH_BLOCKS || count > J804_SYNTH_BLOCKS - lba) return false;
    memcpy(buf, j804_disk[lba], (size_t)count * 4096);
    return true;
}
static void j804_build_valid_xart_disk(void)
{
    memset(j804_disk, 0, sizeof(j804_disk));
    u8 *hdr = j804_disk[1];
    memcpy(hdr, "EFI PART", 8);
    j804_wr64(hdr, 0x48, 2); j804_wr32(hdr, 0x50, 4); j804_wr32(hdr, 0x54, 128);
    static const u8 isc_guid[16] = {
        0x61, 0x69, 0x64, 0x69, 0x00, 0x67, 0xaa, 0x11,
        0xaa, 0x11, 0x00, 0x30, 0x65, 0x43, 0xec, 0xac,
    };
    u8 *ent = j804_disk[2];
    memcpy(ent, isc_guid, 16);
    j804_wr64(ent, 0x20, 64); j804_wr64(ent, 0x28, 64 + 1800 - 1);
    u8 *p = j804_disk[64];
    u8 *nxsb = p;
    j804_wr64(nxsb, 8, 1); j804_wr64(nxsb, 16, 5); j804_wr32(nxsb, 24, 0x80000001U);
    memcpy(nxsb + 32, "NXSB", 4); j804_wr32(nxsb, 36, 4096); j804_wr64(nxsb, 40, 1800);
    j804_wr64(nxsb, 56, 0); j804_wr64(nxsb, 64, 2);
    j804_wr32(nxsb, 104, 2); j804_wr64(nxsb, 112, 1);
    j804_wr32(nxsb, 136, 0); j804_wr32(nxsb, 140, 2);
    j804_wr64(nxsb, 160, 3); j804_wr64(nxsb, 184, 0x400);
    j804_sign_apfs(nxsb);
    memcpy(p + 2 * 4096, nxsb, 4096);
    u8 *cpm = p + 4096;
    j804_wr64(cpm, 8, 1); j804_wr64(cpm, 16, 5); j804_wr32(cpm, 24, 0x4000000cU);
    j804_wr32(cpm, 32, 1); j804_wr32(cpm, 36, 0);
    j804_sign_apfs(cpm);
    u8 *comap = p + 3 * 4096;
    j804_wr64(comap, 8, 3); j804_wr64(comap, 16, 5); j804_wr64(comap, 48, 4);
    j804_sign_apfs(comap);
    u8 *ctree = p + 4 * 4096;
    j804_wr64(ctree, 8, 4); j804_wr64(ctree, 16, 5);
    j804_wr16(ctree, 32, 7); j804_wr32(ctree, 36, 1); j804_wr16(ctree, 42, 16);
    j804_wr16(ctree, 56, 0); j804_wr16(ctree, 58, 16);
    j804_wr64(ctree, 72, 0x400); j804_wr64(ctree, 80, 5);
    j804_wr32(ctree, 4044, 4096); j804_wr64(ctree, 4048, 5);
    j804_sign_apfs(ctree);
    u8 *vol = p + 5 * 4096;
    j804_wr64(vol, 8, 0x400); j804_wr64(vol, 16, 5); memcpy(vol + 32, "APSB", 4);
    j804_wr64(vol, 128, 6); j804_wr64(vol, 136, 0x500); j804_wr64(vol, 144, 8);
    j804_wr64(vol, 264, 1); j804_wr16(vol, 964, 0x100);
    j804_sign_apfs(vol);
    u8 *vomap = p + 6 * 4096;
    j804_wr64(vomap, 8, 6); j804_wr64(vomap, 16, 5); j804_wr64(vomap, 48, 7);
    j804_sign_apfs(vomap);
    u8 *vtree = p + 7 * 4096;
    j804_wr64(vtree, 8, 7); j804_wr64(vtree, 16, 5);
    j804_wr16(vtree, 32, 7); j804_wr32(vtree, 36, 1); j804_wr16(vtree, 42, 16);
    j804_wr16(vtree, 56, 0); j804_wr16(vtree, 58, 16);
    j804_wr64(vtree, 72, 0x500); j804_wr64(vtree, 80, 5);
    j804_wr32(vtree, 4044, 4096); j804_wr64(vtree, 4048, 9);
    j804_sign_apfs(vtree);
    u8 *extref = p + 8 * 4096;
    j804_wr64(extref, 8, 8); j804_wr64(extref, 16, 5);
    j804_wr32(extref, 24, 0x40000002U); j804_wr32(extref, 28, 0x0fU);
    j804_wr16(extref, 32, 3); j804_wr32(extref, 36, 1); j804_wr16(extref, 42, 16);
    j804_wr16(extref, 56, 0); j804_wr16(extref, 58, 8); j804_wr16(extref, 60, 20); j804_wr16(extref, 62, 20);
    j804_wr64(extref, 72, (2ULL << 60) | 100ULL);
    j804_wr64(extref, 4036, (1ULL << 60) | 1536ULL);
    j804_wr64(extref, 4044, 0x20ULL); j804_wr32(extref, 4052, 1U);
    j804_sign_apfs(extref);
    u8 *fsroot = p + 9 * 4096;
    j804_wr64(fsroot, 8, 0x500); j804_wr64(fsroot, 16, 5);
    j804_wr16(fsroot, 32, 3); j804_wr32(fsroot, 36, 3); j804_wr16(fsroot, 42, 32);
    j804_wr16(fsroot, 56, 0); j804_wr16(fsroot, 58, 16); j804_wr16(fsroot, 60, 16); j804_wr16(fsroot, 62, 8);
    j804_wr64(fsroot, 88, (9ULL << 60) | 2ULL); j804_wr32(fsroot, 96, 4U); memcpy(fsroot + 100, ".gl", 4);
    j804_wr64(fsroot, 4056 - 16, 0x10ULL);
    j804_wr16(fsroot, 64, 16); j804_wr16(fsroot, 66, 8); j804_wr16(fsroot, 68, 128); j804_wr16(fsroot, 70, 92);
    j804_wr64(fsroot, 104, (3ULL << 60) | 0x10ULL);
    j804_wr64(fsroot, 4056 - 128 + 8, 0x20ULL);
    j804_wr16(fsroot, 72, 24); j804_wr16(fsroot, 74, 16); j804_wr16(fsroot, 76, 160); j804_wr16(fsroot, 78, 24);
    j804_wr64(fsroot, 112, (8ULL << 60) | 0x20ULL);
    j804_wr64(fsroot, 4056 - 160, 0x600000ULL); j804_wr64(fsroot, 4056 - 160 + 8, 100ULL);
    j804_sign_apfs(fsroot);
}

int main(void)
{
    build_j804_adt();

    /* Seed fake dart-sep registers: SID 1 and SID 2 active, SID 0 unused. */
    /* No clock-gates on T8152 (uses service-gates): test pmgr_psreg_by_name("SPI_P"/"SPI2") */
    mock_add_gate(0, 10, "SPI_P", false, 0x300700D40UL, 0);
    mock_add_gate(0, 11, "SPI2", false, 0x3007010C0UL, 10);
    *find_reg(0x288C80200UL, true) = 0x0;
    *find_reg(0x288C80C00UL, true) = 0x6; /* SID 1 & SID 2 enabled */
    *find_reg(0x288C81004UL, true) = 0x00000001U; /* SID 1 TCR */
    *find_reg(0x288C81404UL, true) = 0x12345601U; /* SID 1 TTBR */
    *find_reg(0x288C81008UL, true) = 0x00000001U; /* SID 2 TCR */
    *find_reg(0x288C81408UL, true) = 0x23456701U; /* SID 2 TTBR */
    *find_reg(0x288C84604UL, true) = 0x3U;        /* Gen3 route */

    /* Seed fake GPIO/PMGR and mailbox status */
    *find_reg(0x3081F0094UL, true) = 0xA1;
    *find_reg(0x31A000290UL, true) = 0xB2;
    *find_reg(0x300700D40UL, true) = 0xC3;
    *find_reg(0x3007010C0UL, true) = 0xD4;
    *find_reg(0x28A7100A0UL, true) = 0x00000401U; /* status: 1 RX, 4 TX free */

    /* Seed fake lpol / ibot */
    memset(fake_dram + 0x1000, 0x33, 0x120);
    memset(fake_dram + 0x2000, 0x44, 0x240);

    assert(hv_sep_j804_board_supported());
    assert(hv_sep_j804_prepare() == 0);
    assert(hv_sep_j804_ready());

    /* Verify SEPFW carveout denied */
    assert(denied_start == (u64)(uintptr_t)(fake_dram + 0x10000));
    assert(denied_end == (u64)(uintptr_t)(fake_dram + 0x18000));

    /* Verify dart-sep SID 1 and SID 2 completely untouched, SID 0 enabled + TLBI fired */
    assert(read32(0x288C81004UL) == 0x00000001U);
    assert(read32(0x288C81404UL) == 0x12345601U);
    assert(read32(0x288C81008UL) == 0x00000001U);
    assert(read32(0x288C81408UL) == 0x23456701U);
    assert(read32(0x288C81000UL) == 0x1U);
    assert((read32(0x288C81400UL) & 1U) == 1U);
    assert(read32(0x288C80C00UL) == 0x7U); /* bit 0 added without clearing bits 1,2 */
    assert(tlbi_calls == 1 && last_tlbi_ap == 0x200000880UL &&
           (last_tlbi_lo & BIT(60)) && last_tlbi_hi == 0);

    /* Verify RO handoff mapping & contents */
    assert(handoff_pa != 0 && arena_pa != 0);
    const struct j804_mesa_handoff *h = (const struct j804_mesa_handoff *)(uintptr_t)handoff_pa;
    assert(h->magic == J804_MESA_HANDOFF_MAGIC && h->version == 1);
    assert(h->arena_dva == HV_MESA_DVA_BASE);
    assert(h->board_tag == 0x3430386aU); /* "j804" */
    assert((h->flags & J804_MESA_FLAG_LPOL_VALID) && h->lpol_size == 0x120);
    assert((h->flags & J804_MESA_FLAG_IBOT_VALID) && h->ibot_size == 0x240);
    assert((h->flags & J804_MESA_FLAG_OS_UUID_VALID));
    assert((h->flags & J804_MESA_FLAG_DART_MAPPED));
    assert((h->flags & J804_MESA_FLAG_SPI_MODE2) != 0);
    assert((h->flags & (J804_MESA_FLAG_SENSOR_R3 | J804_MESA_FLAG_COLD_BOOT |
                        J804_MESA_FLAG_SEPOS13)) == 0);
    u8 want_uuid[16];
    expected_uuid("aurora-windows-j804-sep-os-id-v1", fake_preboot_uuid, want_uuid);
    assert(memcmp(h->win_os_uuid, want_uuid, 16) == 0);
    assert(memcmp(h->win_os_uuid, fake_preboot_uuid, 16) != 0);
    assert((h->win_os_uuid[6] & 0xF0) == 0x50 && (h->win_os_uuid[8] & 0xC0) == 0x80);
    assert(h->sid1_tcr_before == h->sid1_tcr_after && h->sid1_ttbr_before == h->sid1_ttbr_after);
    assert(h->sid2_tcr_before == h->sid2_tcr_after && h->sid2_ttbr_before == h->sid2_ttbr_after);

    /* Verify SPI2, mailbox, and GPIO hooks */
    assert(hooks_n == 3);
    hv_hook_t *spi2_hook = hooks[0].fn;
    hv_hook_t *mbox_hook = hooks[1].fn;
    hv_hook_t *gpio_hook = hooks[2].fn;
    assert(hooks[0].base == 0x331108000UL && hooks[1].base == HV_MESA_MBOX_ALIAS_BASE &&
           hooks[2].base == HV_MESA_GPIO_ALIAS_BASE);

    u64 val[2] = {0, 0};
    val[0] = 0x12345678U;
    assert(spi2_hook(NULL, 0x331108004UL, val, true, 2) && read32(0x331108004UL) == 0x12345678U);
    val[0] = 0;
    assert(spi2_hook(NULL, 0x331108004UL, val, false, 2) && val[0] == 0x12345678U);
    val[0] = 0xCAFEBABEU;
    assert(spi2_hook(NULL, 0x331108200UL, val, false, 2) && val[0] == 0);
    assert(mbox_hook(NULL, HV_MESA_MBOX_ALIAS_BASE + 0x20, val, false, 2) && val[0] == 0x401U);
    val[0] = val[1] = 0;
    assert(mbox_hook(NULL, HV_MESA_MBOX_ALIAS_BASE + 0x00, val, false, 4));
    assert(val[0] == mbox_rx_lo && val[1] == mbox_rx_hi && mbox_ldp_calls == 1);
    val[0] = 0x1234ULL; val[1] = 0x5678ULL;
    assert(mbox_hook(NULL, HV_MESA_MBOX_ALIAS_BASE + 0x10, val, true, 4));
    assert(mbox_tx_lo == 0x1234ULL && mbox_tx_hi == 0x5678ULL && mbox_stp_calls == 1);
    /* Split 64-bit read + write */
    val[0] = 0;
    assert(mbox_hook(NULL, HV_MESA_MBOX_ALIAS_BASE + 0x00, val, false, 3) && val[0] == mbox_rx_lo);
    assert(mbox_hook(NULL, HV_MESA_MBOX_ALIAS_BASE + 0x08, val, false, 3) && val[0] == mbox_rx_hi);
    assert(mbox_ldp_calls == 2);
    val[0] = 0xAAAAULL;
    assert(mbox_hook(NULL, HV_MESA_MBOX_ALIAS_BASE + 0x10, val, true, 3));
    assert(mbox_stp_calls == 1); /* latched, not yet sent */
    val[0] = 0xBBBBULL;
    assert(mbox_hook(NULL, HV_MESA_MBOX_ALIAS_BASE + 0x18, val, true, 3));
    assert(mbox_stp_calls == 2 && mbox_tx_lo == 0xAAAAULL && mbox_tx_hi == 0xBBBBULL);

    /* Verify GPIO/PMGR hook: pin37 RW, pin164 RO, ps_spi_p RW, ps_spi2 RW, rest RAZ/WI */
    assert(gpio_hook(NULL, HV_MESA_GPIO_ALIAS_BASE + 0x00, val, false, 2) && val[0] == 0xA1);
    val[0] = 0xA2;
    assert(gpio_hook(NULL, HV_MESA_GPIO_ALIAS_BASE + 0x00, val, true, 2) && read32(0x3081F0094UL) == 0xA2);
    assert(gpio_hook(NULL, HV_MESA_GPIO_ALIAS_BASE + 0x04, val, false, 2) && val[0] == 0xB2);
    val[0] = 0x99;
    assert(gpio_hook(NULL, HV_MESA_GPIO_ALIAS_BASE + 0x04, val, true, 2) && read32(0x31A000290UL) == 0xB2);
    assert(gpio_hook(NULL, HV_MESA_GPIO_ALIAS_BASE + 0x08, val, false, 2) && val[0] == 0xC3);
    assert(gpio_hook(NULL, HV_MESA_GPIO_ALIAS_BASE + 0x0C, val, false, 2) && val[0] == 0xD4);
    val[0] = 0xDEADBEEF;
    assert(gpio_hook(NULL, HV_MESA_GPIO_ALIAS_BASE + 0x10, val, false, 2) && val[0] == 0);

    /* Verify J8XART HVC refuses writes when not discovered/armed and ignores wrong magic */
    u64 r[4] = { HV_WINDOWS_J804_SEP_XART_CALL, HV_SEP_XART_OP_INFO, 0, 0 };
    assert(hv_sep_j804_xart_hvc(r) && r[0] == HV_WINDOWS_J804_SEP_XART_ACK && r[1] == 0 && r[2] == 0 && r[3] == 0);
    r[0] = HV_WINDOWS_J804_SEP_XART_CALL; r[1] = HV_SEP_XART_OP_WRITE_BLOCK; r[2] = 0; r[3] = 0;
    assert(hv_sep_j804_xart_hvc(r) && r[1] != 0);
    r[0] = HV_WINDOWS_J804_SEP_XART_CALL; r[1] = HV_SEP_XART_OP_ARM_WRITES; r[2] = 0; r[3] = 0;
    assert(hv_sep_j804_xart_hvc(r) && r[1] != 0);

    /* Discover AHCI xART extent, arm writes, and verify 64-bit arg1 wrap guard on READ & WRITE */
    static u8 scratch_4k[4096];
    j804_build_valid_xart_disk();
    hv_sep_j804_discover_xart_nvme(j804_disk_read, NULL, J804_SYNTH_BLOCKS, scratch_4k);
    /* Read-only AHCI must still refuse arming */
    r[0] = HV_WINDOWS_J804_SEP_XART_CALL; r[1] = HV_SEP_XART_OP_ARM_WRITES;
    r[2] = HV_SEP_XART_ARM_MAGIC; r[3] = 0;
    assert(hv_sep_j804_xart_hvc(r) && r[1] != 0);
    fake_ro = false;
    r[0] = HV_WINDOWS_J804_SEP_XART_CALL; r[1] = HV_SEP_XART_OP_ARM_WRITES;
    r[2] = HV_SEP_XART_ARM_MAGIC; r[3] = 0;
    assert(hv_sep_j804_xart_hvc(r) && r[1] == 0);
    r[0] = HV_WINDOWS_J804_SEP_XART_CALL; r[1] = HV_SEP_XART_OP_READ_BLOCK;
    r[2] = 0; r[3] = 0xFFFFFFFFFFFFF000ULL;
    assert(hv_sep_j804_xart_hvc(r) && r[1] != 0);
    r[0] = HV_WINDOWS_J804_SEP_XART_CALL; r[1] = HV_SEP_XART_OP_WRITE_BLOCK;
    r[2] = 0; r[3] = 0xFFFFFFFFFFFFF000ULL;
    assert(hv_sep_j804_xart_hvc(r) && r[1] != 0 && ahci_writes == 0);
    r[0] = HV_WINDOWS_J804_SEP_XART_CALL; r[1] = HV_SEP_XART_OP_WRITE_BLOCK;
    r[2] = 0; r[3] = HV_MESA_ARENA_SIZE - 4096;
    assert(hv_sep_j804_xart_hvc(r) && r[1] == 0 && ahci_writes == 1);

    puts("SEP J804 HOST TEST OK");
    return 0;
}
"""


def test_hv_sep_j804_host(tmp_path):
    _compile_and_run(tmp_path, SEP_HARNESS, "sep-host", "SEP J804 HOST TEST OK")


T6030_HARNESS = r"""
#include <assert.h>
#include <stdlib.h>
#include <string.h>
#include "adt.h"
#include "dart.h"
#include "exception.h"
#include "hv.h"
#include "hv_ahci_nvme.h"
#include "hv_sep_j804.h"
#include "hv_t8152.h"
#include "mock_adt.h"
#include "nvme.h"
#include "soc.h"
#include "utils.h"

u32 chip_id = T6030, board_id = 0x04;
volatile enum exc_guard_t exc_guard = GUARD_OFF;
volatile int exc_count = 0;
void *adt = (void *)1;
void udelay(u32 us) { (void)us; }

static u8 fake_dram[0x20000] __attribute__((aligned(0x4000)));
static const u8 fake_preboot_uuid[16] = {
    0xaa, 0xbb, 0xcc, 0xdd, 0x11, 0x22, 0x33, 0x44,
    0x55, 0x66, 0x77, 0x88, 0x99, 0x00, 0xfe, 0xdc,
};

struct regcell { u64 pa; u32 val; };
static struct regcell regs[64];
static unsigned regs_n;

static u32 *find_reg(u64 pa, bool create)
{
    for (unsigned i = 0; i < regs_n; i++)
        if (regs[i].pa == pa)
            return &regs[i].val;
    if (!create)
        return NULL;
    assert(regs_n < 64);
    regs[regs_n].pa = pa;
    regs[regs_n].val = 0;
    return &regs[regs_n++].val;
}

u32 read32(u64 addr) { u32 *r = find_reg(addr, false); return r ? *r : 0; }
void write32(u64 addr, u32 val) { *find_reg(addr, true) = val; }
u64 read64(u64 addr) { return (u64)read32(addr) | ((u64)read32(addr + 4) << 32); }
void write64(u64 addr, u64 val) { write32(addr, (u32)val); write32(addr + 4, (u32)(val >> 32)); }

void host_sep_tlbi(u64 ap, u64 lo, u64 hi) { (void)ap; (void)lo; (void)hi; }
void host_sep_mbox_ldp(u64 pa, u64 *lo, u64 *hi) { (void)pa; *lo = 0; *hi = 0; }
void host_sep_mbox_stp(u64 pa, u64 lo, u64 hi) { (void)pa; (void)lo; (void)hi; }

void aura_sha256(const void *data, size_t size, u8 digest[32])
{
    memset(digest, 0, 32);
    const u8 *p = data;
    for (size_t i = 0; i < size; i++)
        digest[i & 31] ^= (u8)(p[i] + (u8)(i * 17U + 3U));
}

static void build_t6030_adt(void)
{
    mock_adt_reset();
    mock_pmgr_reset();
    u64 base = (u64)(uintptr_t)fake_dram;

    int root = mock_add_node(-1, "");
    mock_set_str(root, "target-type", "J514s");

    int chosen = mock_add_node(root, "chosen");
    mock_set_prop(chosen, "apfs-preboot-uuid", fake_preboot_uuid, 16);
    mock_set_u64(chosen, "dram-base", base);
    mock_set_u64(chosen, "dram-size", sizeof(fake_dram));
    int mmap = mock_add_node(chosen, "memory-map");
    mock_set_u64_pair(mmap, "SEPFW", base + 0x10000, 0x8000);
    int man = mock_add_node(chosen, "boot-object-manifests");
    mock_set_u64_pair(man, "lpol", base + 0x1000, 0x120);
    mock_set_u64_pair(man, "ibot", base + 0x2000, 0x240);

    int arm_io = mock_add_node(root, "arm-io");
    int spi2 = mock_add_node(arm_io, "spi2");
    mock_set_str(spi2, "compatible", "spi-1,spimc");
    mock_add_reg(spi2, 0x289108000UL, 0x4000UL);
    mock_set_u32(spi2, "clock-gates", 283);

    int mesa = mock_add_node(spi2, "mesa");
    mock_set_str(mesa, "compatible", "biosensor,mesa");
    mock_set_u32(mesa, "sensor-id", 0x3352U); /* R3 */
    mock_set_func(mesa, "function-mesa_pwr", 242, ADT_GPIO_FOURCC, 33, 0x101);
    mock_set_u32(mesa, "interrupt-parent", 240);
    u32 irqs[2] = { 200, 3 };
    mock_set_prop(mesa, "interrupts", irqs, sizeof(irqs));

    int nub_gpio = mock_add_node(arm_io, "nub-gpio");
    mock_set_u32(nub_gpio, "AAPL,phandle", 242);
    mock_set_str(nub_gpio, "compatible", "gpio,t8101");
    mock_set_u32(nub_gpio, "#gpio-pins", 64);
    mock_add_reg(nub_gpio, 0x3641F0000UL, 0x4000UL);

    int gpio0 = mock_add_node(arm_io, "gpio0");
    mock_set_u32(gpio0, "AAPL,phandle", 240);
    mock_set_str(gpio0, "compatible", "gpio,t8101");
    mock_set_u32(gpio0, "#gpio-pins", 256);
    mock_add_reg(gpio0, 0x347100000UL, 0x4000UL);

    int sep = mock_add_node(arm_io, "sep");
    mock_set_str(sep, "compatible", "iop-sep,ascwrap-v6");
    mock_add_reg(sep, 0x29E400000UL, 0x6C000UL);
    mock_set_u32(sep, "sepfw-booted", 1);

    int dart_sep = mock_add_node(arm_io, "dart-sep");
    mock_set_str(dart_sep, "compatible", "dart,t8110");
    mock_add_reg(dart_sep, 0x29CAC0000UL, 0x4000UL);

    mock_add_gate(0, 275, "SPI_P", false, 0x350700238UL, 0);
    mock_add_gate(0, 283, "SPI2", false, 0x350700270UL, 275);
}

bool hv_t8152_policy_armed(void) { return false; }
int hv_t8152_gpu_deny(u64 start, u64 end, const char *name) { (void)start; (void)end; (void)name; return 0; }
int hv_t8152_allow(u64 ipa, u64 pa, u64 size, bool ro, const char *name)
{ (void)ipa; (void)pa; (void)size; (void)ro; (void)name; return 0; }
int hv_t8152_borealis_mmio_allow(u64 base, u64 size, const char *name)
{ (void)base; (void)size; (void)name; return 0; }

static struct { u64 from, size; } unmaps[16];
static unsigned unmaps_n;
static u64 handoff_pa, arena_pa;
static struct { u64 base, size; hv_hook_t *fn; } hooks[8];
static unsigned hooks_n;

int hv_unmap(u64 from, u64 size)
{
    assert(unmaps_n < 16);
    unmaps[unmaps_n].from = from;
    unmaps[unmaps_n].size = size;
    unmaps_n++;
    return 0;
}
int hv_map_hw(u64 from, u64 to, u64 size)
{
    (void)size;
    if (from == HV_MESA_ARENA_IPA) arena_pa = to;
    return 0;
}
int hv_map_hw_ro(u64 from, u64 to, u64 size)
{
    (void)size;
    if (from == HV_MESA_HANDOFF_BASE) handoff_pa = to;
    return 0;
}
int hv_map_hook(u64 from, hv_hook_t *hook, u64 size)
{
    assert(hooks_n < 8);
    hooks[hooks_n].base = from;
    hooks[hooks_n].size = size;
    hooks[hooks_n].fn = hook;
    hooks_n++;
    return 0;
}

/* Mock T8110 DART with controllable failure modes for dart_map / post-check */
struct dart_dev { uintptr_t base; };
static struct dart_dev fake_dart;
static int dart_mode; /* 0 = fail dart_map, 1 = bad tcr after, 2 = success */
static unsigned dart_shutdown_calls;

dart_dev_t *dart_init(uintptr_t base, u8 device, bool keep_pts, enum dart_type_t type)
{
    assert(base == 0x29CAC0000UL && device == 0 && !keep_pts && type == DART_T8110);
    fake_dart.base = base;
    return &fake_dart;
}
int dart_map(dart_dev_t *dart, uintptr_t iova, void *bfr, size_t len)
{
    assert(dart == &fake_dart && iova == HV_MESA_DVA_BASE_32 &&
           bfr != NULL && len == HV_MESA_ARENA_SIZE);
    if (dart_mode == 0)
        return -1;
    *find_reg(dart->base + 0xC00UL, true) |= 1U;
    *find_reg(dart->base + 0x1000UL, true) = (dart_mode == 1) ? 0U : 1U;
    *find_reg(dart->base + 0x1400UL, true) = 0x55550001U;
    return 0;
}
void dart_shutdown(dart_dev_t *dart)
{
    assert(dart == &fake_dart);
    dart_shutdown_calls++;
    *find_reg(dart->base + 0x1000UL, true) = 0U;
    *find_reg(dart->base + 0x1400UL, true) = 0U;
}

/* Synthetic 4 KiB-block NVMe image with valid GPT + APFS container + .gl extent */
#define SYNTH_DISK_BLOCKS 2048U
#define SYNTH_ISC_FIRST   64U
#define SYNTH_ISC_BLOCKS  1800U
#define SYNTH_GL_PADDR    100U
static u8 synth_disk[SYNTH_DISK_BLOCKS][4096];
static bool ahci_write_called;
static u64 fenced_first, fenced_last;

static void wr16(u8 *p, u32 off, u16 v) { p[off] = v; p[off + 1] = v >> 8; }
static void wr32(u8 *p, u32 off, u32 v)
{
    for (u32 i = 0; i < 4; i++) p[off + i] = (u8)(v >> (8 * i));
}
static void wr64(u8 *p, u32 off, u64 v)
{
    for (u32 i = 0; i < 8; i++) p[off + i] = (u8)(v >> (8 * i));
}
static void sign_apfs_block(u8 *blk)
{
    u64 s1 = 0, s2 = 0;
    for (u32 off = 8; off < 4096; off += 4) {
        u32 w = (u32)blk[off] | ((u32)blk[off + 1] << 8) | ((u32)blk[off + 2] << 16) |
                ((u32)blk[off + 3] << 24);
        s1 = (s1 + w) % 0xFFFFFFFFULL;
        s2 = (s2 + s1) % 0xFFFFFFFFULL;
    }
    u64 c1 = (0xFFFFFFFFULL - (s1 + s2) % 0xFFFFFFFFULL) % 0xFFFFFFFFULL;
    u64 c2 = (0xFFFFFFFFULL - (s1 + c1) % 0xFFFFFFFFULL) % 0xFFFFFFFFULL;
    wr64(blk, 0, (c2 << 32) | c1);
}

static void build_synth_disk(u64 gpt_ent_lba, u64 ext_paddr)
{
    memset(synth_disk, 0, sizeof(synth_disk));
    u8 *hdr = synth_disk[1];
    memcpy(hdr, "EFI PART", 8);
    for (u32 i = 0; i < 16; i++) hdr[0x38 + i] = (u8)(0x20 + i);
    wr64(hdr, 0x48, gpt_ent_lba);
    wr32(hdr, 0x50, 4);
    wr32(hdr, 0x54, 128);

    if (gpt_ent_lba == 2) {
        static const u8 isc_guid[16] = {
            0x61, 0x69, 0x64, 0x69, 0x00, 0x67, 0xaa, 0x11,
            0xaa, 0x11, 0x00, 0x30, 0x65, 0x43, 0xec, 0xac,
        };
        u8 *ent = synth_disk[2];
        memcpy(ent, isc_guid, 16);
        for (u32 i = 0; i < 16; i++) ent[0x10 + i] = (u8)(0x40 + i);
        wr64(ent, 0x20, SYNTH_ISC_FIRST);
        wr64(ent, 0x28, SYNTH_ISC_FIRST + SYNTH_ISC_BLOCKS - 1);
    }

    u8 *p = synth_disk[SYNTH_ISC_FIRST];
    u8 *nxsb = p + 0 * 4096;
    wr64(nxsb, 8, 1); wr64(nxsb, 16, 5); wr32(nxsb, 24, 0x80000001U);
    memcpy(nxsb + 32, "NXSB", 4);
    wr32(nxsb, 36, 4096);
    wr64(nxsb, 40, SYNTH_ISC_BLOCKS);
    wr64(nxsb, 56, 0); wr64(nxsb, 64, 2);
    wr32(nxsb, 104, 2); wr64(nxsb, 112, 1);
    wr32(nxsb, 136, 0); wr32(nxsb, 140, 2);
    wr64(nxsb, 160, 3);
    wr64(nxsb, 184, 0x400);
    sign_apfs_block(nxsb);
    memcpy(p + 2 * 4096, nxsb, 4096);

    u8 *cpm = p + 1 * 4096;
    wr64(cpm, 8, 1); wr64(cpm, 16, 5); wr32(cpm, 24, 0x4000000cU);
    wr32(cpm, 32, 1); wr32(cpm, 36, 0);
    sign_apfs_block(cpm);

    u8 *comap = p + 3 * 4096;
    wr64(comap, 8, 3); wr64(comap, 16, 5); wr64(comap, 48, 4);
    sign_apfs_block(comap);

    u8 *ctree = p + 4 * 4096;
    wr64(ctree, 8, 4); wr64(ctree, 16, 5);
    wr16(ctree, 32, 4 | 2 | 1);
    wr16(ctree, 34, 0); wr32(ctree, 36, 1);
    wr16(ctree, 40, 0); wr16(ctree, 42, 16);
    wr16(ctree, 56, 0); wr16(ctree, 58, 16);
    wr64(ctree, 72, 0x400); wr64(ctree, 80, 5);
    wr32(ctree, 4040, 0); wr32(ctree, 4044, 4096); wr64(ctree, 4048, 5);
    sign_apfs_block(ctree);

    u8 *vol = p + 5 * 4096;
    wr64(vol, 8, 0x400); wr64(vol, 16, 5);
    memcpy(vol + 32, "APSB", 4);
    wr64(vol, 128, 6); wr64(vol, 136, 0x500); wr64(vol, 144, 8);
    wr64(vol, 264, 1);
    wr16(vol, 964, 0x100);
    sign_apfs_block(vol);

    u8 *vomap = p + 6 * 4096;
    wr64(vomap, 8, 6); wr64(vomap, 16, 5); wr64(vomap, 48, 7);
    sign_apfs_block(vomap);

    u8 *vtree = p + 7 * 4096;
    wr64(vtree, 8, 7); wr64(vtree, 16, 5);
    wr16(vtree, 32, 4 | 2 | 1);
    wr16(vtree, 34, 0); wr32(vtree, 36, 1);
    wr16(vtree, 40, 0); wr16(vtree, 42, 16);
    wr16(vtree, 56, 0); wr16(vtree, 58, 16);
    wr64(vtree, 72, 0x500); wr64(vtree, 80, 5);
    wr32(vtree, 4040, 0); wr32(vtree, 4044, 4096); wr64(vtree, 4048, 9);
    sign_apfs_block(vtree);

    u8 *extref = p + 8 * 4096;
    wr64(extref, 8, 8); wr64(extref, 16, 5);
    wr32(extref, 24, 0x40000002U); wr32(extref, 28, 0x0fU);
    wr16(extref, 32, 3); wr16(extref, 34, 0); wr32(extref, 36, 1);
    wr16(extref, 40, 0); wr16(extref, 42, 16);
    wr16(extref, 56, 0); wr16(extref, 58, 8); wr16(extref, 60, 20); wr16(extref, 62, 20);
    wr64(extref, 72, (2ULL << 60) | ext_paddr);
    wr64(extref, 4036, (1ULL << 60) | 1536ULL);
    wr64(extref, 4044, 0x20ULL);
    wr32(extref, 4052, 1U);
    sign_apfs_block(extref);

    u8 *fsroot = p + 9 * 4096;
    wr64(fsroot, 8, 0x500); wr64(fsroot, 16, 5);
    wr16(fsroot, 32, 3); wr16(fsroot, 34, 0); wr32(fsroot, 36, 3);
    wr16(fsroot, 40, 0); wr16(fsroot, 42, 32);
    wr16(fsroot, 56, 0); wr16(fsroot, 58, 16); wr16(fsroot, 60, 16); wr16(fsroot, 62, 8);
    wr64(fsroot, 88, (9ULL << 60) | 2ULL); wr32(fsroot, 96, 4U); memcpy(fsroot + 100, ".gl", 4);
    wr64(fsroot, 4056 - 16, 0x10ULL);
    wr16(fsroot, 64, 16); wr16(fsroot, 66, 8); wr16(fsroot, 68, 128); wr16(fsroot, 70, 92);
    wr64(fsroot, 104, (3ULL << 60) | 0x10ULL);
    wr64(fsroot, 4056 - 128 + 8, 0x20ULL);
    wr16(fsroot, 72, 24); wr16(fsroot, 74, 16); wr16(fsroot, 76, 160); wr16(fsroot, 78, 24);
    wr64(fsroot, 112, (8ULL << 60) | 0x20ULL); wr64(fsroot, 120, 0);
    wr64(fsroot, 4056 - 160, 0x600000ULL);
    wr64(fsroot, 4056 - 160 + 8, ext_paddr);
    wr64(fsroot, 4056 - 160 + 16, 0);
    sign_apfs_block(fsroot);

    if (ext_paddr == SYNTH_GL_PADDR) {
        memset(synth_disk[SYNTH_ISC_FIRST + SYNTH_GL_PADDR + 0], 0x3C, 4096);
        memset(synth_disk[SYNTH_ISC_FIRST + SYNTH_GL_PADDR + 3], 0x7E, 4096);
    }
}

void nvme_set_xart_fence(u32 nsid, u64 first, u64 last, bool writable)
{ (void)nsid; (void)writable; fenced_first = first; fenced_last = last; }
void nvme_xart_set_writable(bool writable) { (void)writable; }
void nvme_clear_fence(void) {}
bool nvme_identify_ns(u32 nsid, void *buf)
{
    assert(nsid == 1);
    memset(buf, 0, 4096);
    wr64(buf, 0, SYNTH_DISK_BLOCKS);
    wr32(buf, 128, 12U << 16);
    return true;
}
bool nvme_read_blocks(u32 nsid, u64 lba, void *buf, u32 count)
{
    assert(nsid == 1);
    if (lba >= SYNTH_DISK_BLOCKS || count > SYNTH_DISK_BLOCKS - lba)
        return false;
    memcpy(buf, synth_disk[lba], (size_t)count * 4096);
    return true;
}
bool nvme_xart_read_block(u64 lba, void *buf)
{
    assert(lba >= fenced_first && lba <= fenced_last);
    return nvme_read_blocks(1, lba, buf, 1);
}
bool hv_ahci_nvme_read_only(void) { return true; }
bool hv_ahci_nvme_xart_read(u64 lba, void *buf) { (void)lba; (void)buf; return false; }
bool hv_ahci_nvme_xart_write(u64 lba, const void *buf)
{ (void)lba; (void)buf; ahci_write_called = true; return false; }

int main(void)
{
    build_t6030_adt();

    /* Seed T6030 dart-sep SID 1 & SID 2 registers, SID 0 unused. */
    *find_reg(0x29CAC0200UL, true) = 0x0;
    *find_reg(0x29CAC0C00UL, true) = 0x6;
    *find_reg(0x29CAC1004UL, true) = 0x00000001U;
    *find_reg(0x29CAC1404UL, true) = 0x12345601U;
    *find_reg(0x29CAC1008UL, true) = 0x00000001U;
    *find_reg(0x29CAC1408UL, true) = 0x23456701U;
    memset(fake_dram + 0x1000, 0x33, 0x120);
    memset(fake_dram + 0x2000, 0x44, 0x240);

    assert(hv_sep_j804_board_supported());
    assert(!hv_sep_j804_xart_snapshotted());

    /* 1. Crafted GPT ent_lba wrap and crafted APFS ext_paddr wrap must fail closed. */
    build_synth_disk(0xFFFFFFFFFFFFFFFEULL, SYNTH_GL_PADDR);
    assert(hv_sep_j804_snapshot_xart_nvme() < 0);
    build_synth_disk(2, 0xFFFFFFFFFFFFFC00ULL);
    assert(hv_sep_j804_snapshot_xart_nvme() < 0);
    assert(!hv_sep_j804_xart_snapshotted());

    /* 2. Valid GPT + APFS container produces writable native xART snapshot. */
    build_synth_disk(2, SYNTH_GL_PADDR);
    assert(hv_sep_j804_snapshot_xart_nvme() == 0);
    assert(hv_sep_j804_xart_snapshotted());

    /* 3. dart_map() failure calls dart_shutdown() and still unmaps dart-sep + asc_mbox. */
    dart_mode = 0;
    assert(hv_sep_j804_prepare() == 0);
    assert(!hv_sep_j804_ready());
    assert(dart_shutdown_calls == 1);
    assert(unmaps_n == 2);
    assert(unmaps[0].from == 0x29CAC0000UL && unmaps[0].size == SZ_16K);
    assert(unmaps[1].from == 0x29E408000UL && unmaps[1].size == SZ_16K);

    /* 4. Post-check failure (SID 0 TCR != 1) calls dart_shutdown() and rejects setup. */
    dart_mode = 1;
    assert(hv_sep_j804_prepare() == 0);
    assert(!hv_sep_j804_ready());
    assert(dart_shutdown_calls == 2);

    /* 5. Clean T6030 prepare succeeds, unmaps dart-sep + asc_mbox, and publishes XARTWIN1. */
    unmaps_n = 0;
    m_pmgr_enabled_n = 0;
    dart_mode = 2;
    assert(hv_sep_j804_prepare() == 0);
    assert(hv_sep_j804_ready());
    assert(unmaps_n == 2);
    assert(unmaps[0].from == 0x29CAC0000UL && unmaps[0].size == SZ_16K);
    assert(unmaps[1].from == 0x29E408000UL && unmaps[1].size == SZ_16K);
    assert(m_pmgr_enabled_n == 3);
    assert(!strcmp(m_pmgr_enabled[0], "/arm-io/spi2"));
    assert(!strcmp(m_pmgr_enabled[1], "/arm-io/nub-gpio"));
    assert(!strcmp(m_pmgr_enabled[2], "/arm-io/gpio0"));
    assert(handoff_pa != 0 && arena_pa != 0);

    const struct j804_mesa_handoff *h = (const struct j804_mesa_handoff *)(uintptr_t)handoff_pa;
    assert(h->magic == J804_MESA_HANDOFF_MAGIC);
    assert(h->arena_dva == HV_MESA_DVA_BASE);
    assert(h->board_tag == 0x3431356aU); /* "j514" */
    assert((h->flags & J804_MESA_FLAG_DART_MAPPED) != 0);
    assert((h->flags & J804_MESA_FLAG_XART_FOUND) != 0);
    assert((h->flags & J804_MESA_FLAG_XART_NATIVE_WINDOW) != 0);
    assert((h->flags & J804_MESA_FLAG_SENSOR_R3) != 0);
    assert((h->flags & (J804_MESA_FLAG_SPI_MODE2 | J804_MESA_FLAG_COLD_BOOT |
                        J804_MESA_FLAG_SEPOS13)) == 0);

    const struct j804_mesa_xart_window *w =
        (const struct j804_mesa_xart_window *)(uintptr_t)(handoff_pa + J804_MESA_XART_WINDOW_OFFSET);
    assert(w->magic == J804_MESA_XART_WINDOW_MAGIC && w->version == J804_MESA_XART_WINDOW_VERSION);
    assert(w->block_size == 4096 && w->blocks == 1536);
    assert(w->first_lba == SYNTH_ISC_FIRST + SYNTH_GL_PADDR);
    assert(w->part_first_lba == SYNTH_ISC_FIRST);
    assert(w->part_last_lba == SYNTH_ISC_FIRST + SYNTH_ISC_BLOCKS - 1);
    assert(w->disk_blocks == SYNTH_DISK_BLOCKS);

    /* 6. Native-snapshot HVC OP_INFO, OP_ARM_WRITES, and 64-bit arg1 wrap guards. */
    u64 r[4] = { HV_WINDOWS_J804_SEP_XART_CALL, HV_SEP_XART_OP_INFO, 0, 0 };
    assert(hv_sep_j804_xart_hvc(r) && r[0] == HV_WINDOWS_J804_SEP_XART_ACK && r[1] == 0);
    assert(r[2] == 1536 && (r[3] & HV_SEP_XART_INFO_NATIVE_WINDOW) != 0);

    r[0] = HV_WINDOWS_J804_SEP_XART_CALL; r[1] = HV_SEP_XART_OP_READ_BLOCK;
    r[2] = 0; r[3] = 0xFFFFFFFFFFFFF000ULL;
    assert(hv_sep_j804_xart_hvc(r) && r[1] != 0);

    u8 *arena = (u8 *)(uintptr_t)arena_pa;
    r[0] = HV_WINDOWS_J804_SEP_XART_CALL; r[1] = HV_SEP_XART_OP_READ_BLOCK;
    r[2] = 0; r[3] = HV_MESA_ARENA_SIZE - 4096;
    assert(hv_sep_j804_xart_hvc(r) && r[1] == 0);
    assert(arena[HV_MESA_ARENA_SIZE - 4096] == 0x3C);

    r[0] = HV_WINDOWS_J804_SEP_XART_CALL; r[1] = HV_SEP_XART_OP_WRITE_BLOCK; r[2] = 3; r[3] = 0;
    assert(hv_sep_j804_xart_hvc(r) && r[1] != 0);
    r[0] = HV_WINDOWS_J804_SEP_XART_CALL; r[1] = HV_SEP_XART_OP_ARM_WRITES;
    r[2] = HV_SEP_XART_ARM_MAGIC; r[3] = 0;
    assert(hv_sep_j804_xart_hvc(r) && r[1] != 0);
    r[0] = HV_WINDOWS_J804_SEP_XART_CALL; r[1] = HV_SEP_XART_OP_ARM_WRITES;
    r[2] = HV_SEP_XART_ARM_NATIVE_MAGIC; r[3] = 0;
    assert(hv_sep_j804_xart_hvc(r) && r[1] == 0);

    r[0] = HV_WINDOWS_J804_SEP_XART_CALL; r[1] = HV_SEP_XART_OP_WRITE_BLOCK;
    r[2] = 3; r[3] = 0xFFFFFFFFFFFFF000ULL;
    assert(hv_sep_j804_xart_hvc(r) && r[1] != 0);

    memset(arena, 0xA5, 4096);
    r[0] = HV_WINDOWS_J804_SEP_XART_CALL; r[1] = HV_SEP_XART_OP_WRITE_BLOCK; r[2] = 3; r[3] = 0;
    assert(hv_sep_j804_xart_hvc(r) && r[1] == 0);
    memset(arena + 4096, 0, 4096);
    r[0] = HV_WINDOWS_J804_SEP_XART_CALL; r[1] = HV_SEP_XART_OP_READ_BLOCK; r[2] = 3; r[3] = 4096;
    assert(hv_sep_j804_xart_hvc(r) && r[1] == 0);
    assert(arena[4096] == 0xA5 && arena[8191] == 0xA5 && !ahci_write_called);

    puts("SEP T6030 HOST TEST OK");
    return 0;
}
"""


def test_hv_sep_t6030_host(tmp_path):
    _compile_and_run(tmp_path, T6030_HARNESS, "sep-t6030-host", "SEP T6030 HOST TEST OK")


UNIVERSAL_HARNESS = r"""
#include <assert.h>
#include <stdlib.h>
#include <string.h>
#include "adt.h"
#include "adt_gpio.h"
#include "dart.h"
#include "exception.h"
#include "hv.h"
#include "hv_ahci_nvme.h"
#include "hv_sep_j804.h"
#include "hv_t8152.h"
#include "mock_adt.h"
#include "nvme.h"
#include "soc.h"
#include "utils.h"

u32 chip_id = T6031, board_id = 0x06;
volatile enum exc_guard_t exc_guard = GUARD_OFF;
volatile int exc_count = 0;
void *adt = (void *)1;
void udelay(u32 us) { (void)us; }

static u8 fake_dram[0x40000] __attribute__((aligned(0x4000)));
static const u8 fake_preboot_uuid[16] = {
    0x10, 0x20, 0x30, 0x40, 0x50, 0x60, 0x70, 0x80,
    0x90, 0xa0, 0xb0, 0xc0, 0xd0, 0xe0, 0xf0, 0x01,
};

struct regcell { u64 pa; u32 val; };
static struct regcell regs[128];
static unsigned regs_n;

static void reset_regs(void) { regs_n = 0; memset(regs, 0, sizeof(regs)); }

static u32 *find_reg(u64 pa, bool create)
{
    for (unsigned i = 0; i < regs_n; i++)
        if (regs[i].pa == pa)
            return &regs[i].val;
    if (!create)
        return NULL;
    assert(regs_n < 128);
    regs[regs_n].pa = pa;
    regs[regs_n].val = 0;
    return &regs[regs_n++].val;
}

u32 read32(u64 addr) { u32 *r = find_reg(addr, false); return r ? *r : 0; }
void write32(u64 addr, u32 val)
{
    /* Model W1S on Gen3 ENABLE_STREAMS */
    if (addr == 0x288C80C00UL) {
        *find_reg(addr, true) |= val;
        return;
    }
    *find_reg(addr, true) = val;
}
u64 read64(u64 addr) { return (u64)read32(addr) | ((u64)read32(addr + 4) << 32); }
void write64(u64 addr, u64 val) { write32(addr, (u32)val); write32(addr + 4, (u32)(val >> 32)); }

static u64 last_tlbi_ap, last_tlbi_lo, last_tlbi_hi;
static unsigned tlbi_calls;
void host_sep_tlbi(u64 ap, u64 lo, u64 hi)
{ last_tlbi_ap = ap; last_tlbi_lo = lo; last_tlbi_hi = hi; tlbi_calls++; }

static u64 last_mbox_ldp_pa, last_mbox_stp_pa;
void host_sep_mbox_ldp(u64 pa, u64 *lo, u64 *hi)
{ last_mbox_ldp_pa = pa; *lo = 0x1111ULL; *hi = 0x2222ULL; }
void host_sep_mbox_stp(u64 pa, u64 lo, u64 hi)
{ (void)lo; (void)hi; last_mbox_stp_pa = pa; }

void aura_sha256(const void *data, size_t size, u8 digest[32])
{
    memset(digest, 0, 32);
    const u8 *p = data;
    for (size_t i = 0; i < size; i++)
        digest[i & 31] ^= (u8)(p[i] + (u8)(i * 17U + 3U));
}

static void expected_uuid(const char *domain, u8 out[16])
{
    u8 msg[80], digest[32];
    size_t dlen = strlen(domain);
    memcpy(msg, domain, dlen);
    memcpy(msg + dlen, fake_preboot_uuid, 16);
    aura_sha256(msg, dlen + 16, digest);
    memcpy(out, digest, 16);
    out[6] = (u8)((out[6] & 0x0fU) | 0x50U);
    out[8] = (u8)((out[8] & 0x3fU) | 0x80U);
}

static struct { u64 from, size; } unmaps[16];
static unsigned unmaps_n;
static u64 handoff_pa, arena_pa;
static struct { u64 base, size; hv_hook_t *fn; } hooks[8];
static unsigned hooks_n;

bool hv_t8152_policy_armed(void) { return chip_id == T8152; }
int hv_t8152_gpu_deny(u64 start, u64 end, const char *name)
{ (void)start; (void)end; (void)name; return 0; }
int hv_t8152_allow(u64 ipa, u64 pa, u64 size, bool ro, const char *name)
{
    (void)size; (void)ro; (void)name;
    if (ipa == HV_MESA_HANDOFF_BASE) handoff_pa = pa;
    if (ipa == HV_MESA_ARENA_IPA) arena_pa = pa;
    return 0;
}
int hv_t8152_borealis_mmio_allow(u64 base, u64 size, const char *name)
{ (void)base; (void)size; (void)name; return 0; }
int hv_unmap(u64 from, u64 size)
{
    assert(unmaps_n < 16);
    unmaps[unmaps_n].from = from;
    unmaps[unmaps_n].size = size;
    unmaps_n++;
    return 0;
}
int hv_map_hw(u64 from, u64 to, u64 size)
{
    (void)size;
    if (from == HV_MESA_ARENA_IPA) arena_pa = to;
    return 0;
}
int hv_map_hw_ro(u64 from, u64 to, u64 size)
{
    (void)size;
    if (from == HV_MESA_HANDOFF_BASE) handoff_pa = to;
    return 0;
}
int hv_map_hook(u64 from, hv_hook_t *hook, u64 size)
{
    assert(hooks_n < 8);
    hooks[hooks_n].base = from;
    hooks[hooks_n].size = size;
    hooks[hooks_n].fn = hook;
    hooks_n++;
    return 0;
}

void nvme_set_xart_fence(u32 nsid, u64 first, u64 last, bool writable)
{ (void)nsid; (void)first; (void)last; (void)writable; }
void nvme_xart_set_writable(bool writable) { (void)writable; }
void nvme_clear_fence(void) {}
bool nvme_identify_ns(u32 nsid, void *buf) { (void)nsid; (void)buf; return false; }
bool nvme_read_blocks(u32 nsid, u64 lba, void *buf, u32 count)
{ (void)nsid; (void)lba; (void)buf; (void)count; return false; }
bool nvme_xart_read_block(u64 lba, void *buf) { (void)lba; (void)buf; return false; }
bool hv_ahci_nvme_read_only(void) { return true; }
bool hv_ahci_nvme_xart_read(u64 lba, void *buf) { (void)lba; (void)buf; return false; }
bool hv_ahci_nvme_xart_write(u64 lba, const void *buf) { (void)lba; (void)buf; return false; }

/* Mock DART supporting T8110, T8020, and T6000 with full call log */
struct dart_dev { uintptr_t base; enum dart_type_t type; };
static struct dart_dev mock_dart;
static struct { uintptr_t iova; void *bfr; size_t len; } dart_maps[8];
static unsigned dart_maps_n;
static unsigned dart_init_calls;
static unsigned dart_shutdown_calls;
static enum dart_type_t last_dart_type;
static uintptr_t last_dart_base;
static int fail_dart_map_at = -1;

dart_dev_t *dart_init(uintptr_t base, u8 device, bool keep_pts, enum dart_type_t type)
{
    assert(device == 0 && !keep_pts);
    dart_init_calls++;
    last_dart_type = type;
    last_dart_base = base;
    mock_dart.base = base;
    mock_dart.type = type;
    if (type == DART_T8110) {
        *find_reg(base + 0xC00UL, true) |= 1U;
        *find_reg(base + 0x1000UL, true) = 1U;
        *find_reg(base + 0x1400UL, true) = 0x55550001U;
    } else {
        /* DART_T8020 / DART_T6000 */
        *find_reg(base + 0xFCUL, true) |= 1U;
        *find_reg(base + 0x100UL, true) = (1U << 7);
        *find_reg(base + 0x200UL, true) = (1U << 31) | 0x12345U;
    }
    return &mock_dart;
}

int dart_map(dart_dev_t *dart, uintptr_t iova, void *bfr, size_t len)
{
    assert(dart == &mock_dart);
    if (fail_dart_map_at >= 0 && (int)dart_maps_n == fail_dart_map_at)
        return -1;
    assert(dart_maps_n < 8);
    dart_maps[dart_maps_n].iova = iova;
    dart_maps[dart_maps_n].bfr = bfr;
    dart_maps[dart_maps_n].len = len;
    dart_maps_n++;
    return 0;
}

void dart_shutdown(dart_dev_t *dart)
{
    assert(dart == &mock_dart);
    dart_shutdown_calls++;
}

static void reset_case(u32 chip)
{
    hv_sep_j804_host_reset();
    mock_adt_reset();
    mock_pmgr_reset();
    reset_regs();
    chip_id = chip;
    unmaps_n = 0;
    hooks_n = 0;
    handoff_pa = 0;
    arena_pa = 0;
    dart_maps_n = 0;
    dart_init_calls = 0;
    dart_shutdown_calls = 0;
    fail_dart_map_at = -1;
    tlbi_calls = 0;
    last_tlbi_ap = 0;
    last_mbox_ldp_pa = 0;
    last_mbox_stp_pa = 0;
    memset(fake_dram + 0x1000, 0x33, 0x120);
    memset(fake_dram + 0x2000, 0x44, 0x240);
}

static int add_common_chosen(int root, u64 sepfw_off, u64 sepfw_size)
{
    u64 base = (u64)(uintptr_t)fake_dram;
    int chosen = mock_add_node(root, "chosen");
    mock_set_prop(chosen, "apfs-preboot-uuid", fake_preboot_uuid, 16);
    mock_set_u64(chosen, "dram-base", base);
    mock_set_u64(chosen, "dram-size", sizeof(fake_dram));
    int mmap = mock_add_node(chosen, "memory-map");
    mock_set_u64_pair(mmap, "SEPFW", base + sepfw_off, sepfw_size);
    int man = mock_add_node(chosen, "boot-object-manifests");
    mock_set_u64_pair(man, "lpol", base + 0x1000, 0x120);
    mock_set_u64_pair(man, "ibot", base + 0x2000, 0x240);
    return chosen;
}

static void seed_t8110_dart_sids(u64 dart_base)
{
    *find_reg(dart_base + 0x200UL, true) = 0x0;
    *find_reg(dart_base + 0xC00UL, true) = 0x6;
    *find_reg(dart_base + 0x1004UL, true) = 0x1U;
    *find_reg(dart_base + 0x1404UL, true) = 0x11110001U;
    *find_reg(dart_base + 0x1008UL, true) = 0x1U;
    *find_reg(dart_base + 0x1408UL, true) = 0x22220001U;
}

static void seed_t8020_dart_sids(u64 dart_base)
{
    *find_reg(dart_base + 0x60UL, true) = 0x0; /* unlocked */
    *find_reg(dart_base + 0xFCUL, true) = 0x6; /* SID 1 & 2 enabled, SID 0 off */
    *find_reg(dart_base + 0x104UL, true) = (1U << 7);
    *find_reg(dart_base + 0x210UL, true) = (1U << 31) | 0x1111U;
    *find_reg(dart_base + 0x108UL, true) = (1U << 7);
    *find_reg(dart_base + 0x220UL, true) = (1U << 31) | 0x2222U;
}

static hv_hook_t *find_hook(u64 base)
{
    for (unsigned i = 0; i < hooks_n; i++)
        if (hooks[i].base == base) return hooks[i].fn;
    return NULL;
}

/* 1. J516c (T6031, M3 Max): /arm-io/nub-gpio0, virtual PMGR parent hops, R3 Mode 1 */
static void test_j516c_t6031(void)
{
    reset_case(T6031);
    int root = mock_add_node(-1, "");
    mock_set_str(root, "target-type", "J516c");
    add_common_chosen(root, 0x10000, 0x8000);

    int arm_io = mock_add_node(root, "arm-io");
    int spi2 = mock_add_node(arm_io, "spi2");
    mock_set_str(spi2, "compatible", "spi-1,spimc");
    mock_add_reg(spi2, 0x391108000UL, 0x4000UL);
    mock_set_u32(spi2, "clock-gates", 283);

    int mesa = mock_add_node(spi2, "mesa");
    mock_set_str(mesa, "compatible", "biosensor,mesa");
    mock_set_u32(mesa, "sensor-id", 0x3352U); /* R3 */
    mock_set_func(mesa, "function-mesa_pwr", 242, ADT_GPIO_FOURCC, 0x35, 0x101);
    mock_set_u32(mesa, "interrupt-parent", 240);
    u32 irqs[2] = { 34, 3 };
    mock_set_prop(mesa, "interrupts", irqs, sizeof(irqs));

    int nub_gpio0 = mock_add_node(arm_io, "nub-gpio0");
    mock_set_u32(nub_gpio0, "AAPL,phandle", 242);
    mock_set_str(nub_gpio0, "compatible", "gpio,t8101");
    mock_set_u32(nub_gpio0, "#gpio-pins", 59);
    mock_add_reg(nub_gpio0, 0x2A01F0000UL, 0x4000UL);

    int gpio0 = mock_add_node(arm_io, "gpio0");
    mock_set_u32(gpio0, "AAPL,phandle", 240);
    mock_set_str(gpio0, "compatible", "gpio,t8101");
    mock_set_u32(gpio0, "#gpio-pins", 200);
    mock_add_reg(gpio0, 0x2B3000000UL, 0x4000UL);

    int sep = mock_add_node(arm_io, "sep");
    mock_set_str(sep, "compatible", "iop-sep,ascwrap-v6");
    mock_add_reg(sep, 0x38A400000UL, 0x6C000UL);
    mock_set_u32(sep, "sepfw-booted", 1);

    int dart_sep = mock_add_node(arm_io, "dart-sep");
    mock_set_str(dart_sep, "compatible", "dart,t8110");
    mock_add_reg(dart_sep, 0x388AC0000UL, 0x4000UL);

    /* Walk 2 virtual parent hops: SPI2(283) -> V1(280) -> V2(278) -> SPI_P(275) */
    mock_add_gate(0, 275, "SPI_P", false, 0x292280278UL, 0);
    mock_add_gate(0, 278, "V2", true, 0, 275);
    mock_add_gate(0, 280, "V1", true, 0, 278);
    mock_add_gate(0, 283, "SPI2", false, 0x2922802B8UL, 280);

    seed_t8110_dart_sids(0x388AC0000UL);
    *find_reg(0x2A01F0000UL + 0x35 * 4, true) = 0x201;
    *find_reg(0x2B3000000UL + 34 * 4, true) = 0x301;
    *find_reg(0x292280278UL, true) = 0xFF;
    *find_reg(0x2922802B8UL, true) = 0xEE;

    assert(hv_sep_j804_board_supported());
    assert(hv_sep_j804_prepare() == 0);
    assert(hv_sep_j804_ready());

    /* Verify /arm-io/nub-gpio0 and /arm-io/gpio0 were enabled (not hardcoded /arm-io/nub-gpio!) */
    assert(m_pmgr_enabled_n == 3);
    assert(!strcmp(m_pmgr_enabled[0], "/arm-io/spi2"));
    assert(!strcmp(m_pmgr_enabled[1], "/arm-io/nub-gpio0"));
    assert(!strcmp(m_pmgr_enabled[2], "/arm-io/gpio0"));

    /* Verify Stage-2 unmap of dart-sep + asc_mbox */
    assert(unmaps_n == 2);
    assert(unmaps[0].from == 0x388AC0000UL && unmaps[0].size == SZ_16K);
    assert(unmaps[1].from == 0x38A408000UL && unmaps[1].size == SZ_16K);

    const struct j804_mesa_handoff *h = (const struct j804_mesa_handoff *)(uintptr_t)handoff_pa;
    assert(h->arena_dva == HV_MESA_DVA_BASE);
    assert(h->board_tag == 0x3631356aU); /* "j516" */
    assert((h->flags & J804_MESA_FLAG_SENSOR_R3) != 0);
    assert((h->flags & (J804_MESA_FLAG_SPI_MODE2 | J804_MESA_FLAG_COLD_BOOT |
                        J804_MESA_FLAG_SEPOS13)) == 0);
    u8 want_uuid[16];
    expected_uuid("aurora-windows-j516c-sep-os-id-v1", want_uuid);
    assert(memcmp(h->win_os_uuid, want_uuid, 16) == 0);

    hv_hook_t *gpio_hook = find_hook(HV_MESA_GPIO_ALIAS_BASE);
    assert(gpio_hook != NULL);
    u64 v[2] = {0, 0};
    assert(gpio_hook(NULL, HV_MESA_GPIO_ALIAS_BASE + 0x00, v, false, 2) && v[0] == 0x201);
    assert(gpio_hook(NULL, HV_MESA_GPIO_ALIAS_BASE + 0x04, v, false, 2) && v[0] == 0x301);
    assert(gpio_hook(NULL, HV_MESA_GPIO_ALIAS_BASE + 0x08, v, false, 2) && v[0] == 0xFF);
    assert(gpio_hook(NULL, HV_MESA_GPIO_ALIAS_BASE + 0x0C, v, false, 2) && v[0] == 0xEE);
}

/* 2. J813 (T8142): V3 Mode 2 + dart,t8110 reg[0] ignoring live GAPF reg[1..2] */
static void test_j813_t8142(void)
{
    reset_case(T8142);
    int root = mock_add_node(-1, "");
    mock_set_str(root, "target-type", "J813");
    add_common_chosen(root, 0x10000, 0x8000);

    int arm_io = mock_add_node(root, "arm-io");
    int spi2 = mock_add_node(arm_io, "spi2");
    mock_set_str(spi2, "device_type", "spi"); /* test device_type=="spi" discovery path */
    mock_add_reg(spi2, 0x3A5108000UL, 0x4000UL);
    mock_set_u32(spi2, "clock-gates", 200);

    int mesa = mock_add_node(spi2, "mesa");
    mock_set_str(mesa, "compatible", "biosensor,mesa");
    mock_set_u32(mesa, "sensor-id", 0x3356U); /* V3 */
    mock_set_func(mesa, "function-mesa_pwr", 101, ADT_GPIO_FOURCC, 36, 0x101);
    mock_set_u32(mesa, "interrupt-parent", 100);
    mock_set_u32(mesa, "interrupts", 200);

    int nub = mock_add_node(arm_io, "nub-gpio");
    mock_set_u32(nub, "AAPL,phandle", 101);
    mock_set_str(nub, "compatible", "gpio,t8101");
    mock_set_u32(nub, "#gpio-pins", 64);
    mock_add_reg(nub, 0x3881F0000UL, 0x4000UL);

    int gpio0 = mock_add_node(arm_io, "gpio0");
    mock_set_u32(gpio0, "AAPL,phandle", 100);
    mock_set_str(gpio0, "compatible", "gpio,t8101");
    mock_set_u32(gpio0, "#gpio-pins", 256);
    mock_add_reg(gpio0, 0x39A000000UL, 0x4000UL);

    int sep = mock_add_node(arm_io, "sep");
    mock_set_str(sep, "compatible", "iop-sep,ascwrap-v6");
    mock_add_reg(sep, 0x30A600000UL, 0x6C000UL);
    mock_set_u32(sep, "sepfw-booted", 1);

    int dart_sep = mock_add_node(arm_io, "dart-sep");
    mock_set_str(dart_sep, "compatible", "dart,t8110");
    mock_add_reg(dart_sep, 0x308B80000UL, 0x4000UL); /* reg[0]: DART */
    mock_add_reg(dart_sep, 0x308B84000UL, 0x4000UL); /* reg[1]: GAPF (must ignore!) */
    mock_add_reg(dart_sep, 0x308B88000UL, 0x4000UL); /* reg[2]: GAPF (must ignore!) */

    mock_add_gate(0, 199, "SPI_P", false, 0x380700390UL, 0);
    mock_add_gate(0, 200, "SPI2", false, 0x380700440UL, 199);

    seed_t8110_dart_sids(0x308B80000UL);

    assert(hv_sep_j804_board_supported());
    assert(hv_sep_j804_prepare() == 0);
    assert(hv_sep_j804_ready());
    assert(last_dart_base == 0x308B80000UL && last_dart_type == DART_T8110);
    assert(unmaps_n == 2 && unmaps[0].from == 0x308B80000UL && unmaps[1].from == 0x30A608000UL);

    const struct j804_mesa_handoff *h = (const struct j804_mesa_handoff *)(uintptr_t)handoff_pa;
    assert(h->arena_dva == HV_MESA_DVA_BASE);
    assert(h->board_tag == 0x3331386aU); /* "j813" */
    assert((h->flags & J804_MESA_FLAG_SPI_MODE2) != 0);
    assert((h->flags & (J804_MESA_FLAG_SENSOR_R3 | J804_MESA_FLAG_COLD_BOOT |
                        J804_MESA_FLAG_SEPOS13)) == 0);
    u8 want_uuid[16];
    expected_uuid("aurora-windows-j813-sep-os-id-v1", want_uuid);
    assert(memcmp(h->win_os_uuid, want_uuid, 16) == 0);
}

/* 3. T8112 (M2): 32-bit DVA (0x4000) + active-low power GPIO inversion */
static void test_t8112_32bit_dva_and_active_low(void)
{
    reset_case(T8112);
    int root = mock_add_node(-1, "");
    mock_set_str(root, "target-type", "J413");
    add_common_chosen(root, 0x10000, 0x8000);

    int arm_io = mock_add_node(root, "arm-io");
    int spi2 = mock_add_node(arm_io, "spi2");
    mock_set_str(spi2, "compatible", "spi-1,spimc");
    mock_add_reg(spi2, 0x235108000UL, 0x4000UL);
    mock_set_u32(spi2, "clock-gates", 120);

    int mesa = mock_add_node(spi2, "mesa");
    mock_set_str(mesa, "compatible", "biosensor,mesa");
    mock_set_u32(mesa, "sensor-id", 0x3352U); /* R3 */
    /* control = 0x0001 -> polarity byte 0 -> active_high = false! */
    mock_set_func(mesa, "function-mesa_pwr", 301, ADT_GPIO_FOURCC, 12, 0x0001);
    mock_set_u32(mesa, "interrupt-parent", 300);
    mock_set_u32(mesa, "interrupts", 45);

    int gpio = mock_add_node(arm_io, "gpio");
    mock_set_u32(gpio, "AAPL,phandle", 300);
    mock_set_str(gpio, "compatible", "gpio,t8101");
    mock_set_u32(gpio, "#gpio-pins", 256);
    mock_add_reg(gpio, 0x23C100000UL, 0x4000UL);

    int nub = mock_add_node(arm_io, "nub-gpio");
    mock_set_u32(nub, "AAPL,phandle", 301);
    mock_set_str(nub, "compatible", "gpio,t8101");
    mock_set_u32(nub, "#gpio-pins", 64);
    mock_add_reg(nub, 0x23D1F0000UL, 0x4000UL);

    int sep = mock_add_node(arm_io, "sep");
    mock_set_str(sep, "compatible", "iop-sep,ascwrap-v6");
    mock_add_reg(sep, 0x242400000UL, 0x40000UL);
    mock_set_u32(sep, "sepfw-booted", 1);

    int dart_sep = mock_add_node(arm_io, "dart-sep");
    mock_set_str(dart_sep, "compatible", "dart,t8110");
    mock_add_reg(dart_sep, 0x240AC0000UL, 0x4000UL);

    mock_add_gate(0, 119, "SPI_P", false, 0x23B700200UL, 0);
    mock_add_gate(0, 120, "SPI2", false, 0x23B700210UL, 119);

    seed_t8110_dart_sids(0x240AC0000UL);
    *find_reg(0x23D1F0000UL + 12 * 4, true) = 0x200; /* HW bit0=0 -> logical asserted (1) */

    assert(hv_sep_j804_prepare() == 0);
    assert(hv_sep_j804_ready());

    const struct j804_mesa_handoff *h = (const struct j804_mesa_handoff *)(uintptr_t)handoff_pa;
    assert(h->arena_dva == HV_MESA_DVA_BASE_32);
    assert(dart_maps_n == 1 && dart_maps[0].iova == HV_MESA_DVA_BASE_32);
    assert((h->flags & J804_MESA_FLAG_SENSOR_R3) != 0);
    assert((h->flags & J804_MESA_FLAG_SPI_MODE2) == 0);

    /* Verify active-low bit-0 inversion on GPIO alias +0x00 (read & write) */
    hv_hook_t *gpio_hook = find_hook(HV_MESA_GPIO_ALIAS_BASE);
    assert(gpio_hook != NULL);
    u64 v[2] = {0, 0};
    assert(gpio_hook(NULL, HV_MESA_GPIO_ALIAS_BASE + 0x00, v, false, 2) && v[0] == 0x201);
    v[0] = 0x201; /* guest asserts -> HW writes bit0=0 */
    assert(gpio_hook(NULL, HV_MESA_GPIO_ALIAS_BASE + 0x00, v, true, 2));
    assert(read32(0x23D1F0000UL + 12 * 4) == 0x200);
    v[0] = 0x200; /* guest deasserts -> HW writes bit0=1 */
    assert(gpio_hook(NULL, HV_MESA_GPIO_ALIAS_BASE + 0x00, v, true, 2));
    assert(read32(0x23D1F0000UL + 12 * 4) == 0x201);
    v[0] = 0;
    assert(gpio_hook(NULL, HV_MESA_GPIO_ALIAS_BASE + 0x00, v, false, 2) && v[0] == 0x200);
}

/* 4. T6020 (M2 Pro): R3 Mode 2 + 0x100_0000_4000 DVA */
static void test_t6020_r3_mode2(void)
{
    reset_case(T6020);
    int root = mock_add_node(-1, "");
    mock_set_str(root, "target-type", "J414s");
    add_common_chosen(root, 0x10000, 0x8000);

    int arm_io = mock_add_node(root, "arm-io");
    int spi2 = mock_add_node(arm_io, "spi2");
    mock_set_str(spi2, "compatible", "spi-1,spimc");
    mock_add_reg(spi2, 0x39B108000UL, 0x4000UL);
    mock_set_u32(spi2, "clock-gates", 220);

    int mesa = mock_add_node(spi2, "mesa");
    mock_set_str(mesa, "compatible", "biosensor,mesa");
    mock_set_u32(mesa, "sensor-id", 0x3352U); /* R3 */
    mock_set_func(mesa, "function-mesa_pwr", 301, ADT_GPIO_FOURCC, 10, 0x101);
    mock_set_u32(mesa, "interrupt-parent", 300);
    mock_set_u32(mesa, "interrupts", 22);

    int gpio0 = mock_add_node(arm_io, "gpio0");
    mock_set_u32(gpio0, "AAPL,phandle", 300);
    mock_set_str(gpio0, "compatible", "gpio,t8101");
    mock_set_u32(gpio0, "#gpio-pins", 256);
    mock_add_reg(gpio0, 0x39B1F0000UL, 0x4000UL);

    int nub = mock_add_node(arm_io, "nub-gpio");
    mock_set_u32(nub, "AAPL,phandle", 301);
    mock_set_str(nub, "compatible", "gpio,t8101");
    mock_set_u32(nub, "#gpio-pins", 64);
    mock_add_reg(nub, 0x3921F0000UL, 0x4000UL);

    int sep = mock_add_node(arm_io, "sep");
    mock_set_str(sep, "compatible", "iop-sep,ascwrap-v6");
    mock_add_reg(sep, 0x290400000UL, 0x40000UL);
    mock_set_u32(sep, "sepfw-booted", 1);

    int dart_sep = mock_add_node(arm_io, "dart-sep");
    mock_set_str(dart_sep, "compatible", "dart,t8110");
    mock_add_reg(dart_sep, 0x28EAC0000UL, 0x4000UL);

    mock_add_gate(0, 219, "SPI_P", false, 0x392700200UL, 0);
    mock_add_gate(0, 220, "SPI2", false, 0x392700210UL, 219);
    seed_t8110_dart_sids(0x28EAC0000UL);

    assert(hv_sep_j804_prepare() == 0 && hv_sep_j804_ready());
    const struct j804_mesa_handoff *h = (const struct j804_mesa_handoff *)(uintptr_t)handoff_pa;
    assert(h->arena_dva == HV_MESA_DVA_BASE);
    assert((h->flags & J804_MESA_FLAG_SENSOR_R3) != 0);
    assert((h->flags & J804_MESA_FLAG_SPI_MODE2) != 0);
    assert((h->flags & (J804_MESA_FLAG_COLD_BOOT | J804_MESA_FLAG_SEPOS13)) == 0);
}

/* 5. M1 (T8103 J293 Mode 2, T8103 J313 Mode 1, T6000 M1 Pro Mode 2): cold boot + Sepos13 */
static void run_m1_case(u32 chip, const char *target, const char *dart_compat,
                        enum dart_type_t expect_dtype, bool expect_mode2,
                        u64 sepfw_off, u64 sepfw_sz, bool expect_ready, int fail_map_idx)
{
    reset_case(chip);
    fail_dart_map_at = fail_map_idx;

    int root = mock_add_node(-1, "");
    mock_set_str(root, "target-type", target);
    add_common_chosen(root, sepfw_off, sepfw_sz);

    int arm_io = mock_add_node(root, "arm-io");
    int spi1 = mock_add_node(arm_io, "spi1");
    mock_set_str(spi1, "compatible", "spi-1,spimc");
    mock_add_reg(spi1, 0x235104000UL, 0x4000UL);
    mock_set_u32(spi1, "clock-gates", 90);

    int mesa = mock_add_node(spi1, "mesa");
    mock_set_str(mesa, "compatible", "biosensor,mesa");
    mock_set_u32(mesa, "sensor-id", 0x3352U); /* R3 */
    mock_set_func(mesa, "function-mesa_pwr", 400, ADT_GPIO_FOURCC, 18, 0x101);
    mock_set_u32(mesa, "interrupt-parent", 400);
    mock_set_u32(mesa, "interrupts", 19);

    int gpio = mock_add_node(arm_io, "gpio");
    mock_set_u32(gpio, "AAPL,phandle", 400);
    mock_set_str(gpio, "compatible", "gpio,t8101");
    mock_set_u32(gpio, "#gpio-pins", 212);
    mock_add_reg(gpio, 0x23C100000UL, 0x4000UL);

    int sep = mock_add_node(arm_io, "sep");
    mock_set_str(sep, "compatible", "iop-sep,ascwrap-v4");
    mock_add_reg(sep, 0x242400000UL, 0x40000UL);
    /* No sepfw-booted -> cold_boot = true, sepos13 = true! */

    int dart_sep = mock_add_node(arm_io, "dart-sep");
    mock_set_str(dart_sep, "compatible", dart_compat);
    mock_add_reg(dart_sep, 0x2412C0000UL, 0x4000UL);

    mock_add_gate(0, 89, "SPI_P", false, 0x23B700100UL, 0);
    mock_add_gate(0, 90, "SPI1", false, 0x23B700108UL, 89);

    seed_t8020_dart_sids(0x2412C0000UL);

    assert(hv_sep_j804_board_supported());
    assert(hv_sep_j804_prepare() == 0);
    assert(hv_sep_j804_ready() == expect_ready);
    assert(unmaps_n == 2 && unmaps[0].from == 0x2412C0000UL && unmaps[1].from == 0x242408000UL);

    if (!expect_ready) {
        if (fail_map_idx >= 0)
            assert(dart_shutdown_calls == 1);
        else
            assert(dart_init_calls == 0); /* invalid SEPFW rejected before dart_init */
        return;
    }

    assert(m_pmgr_enabled_n == 2);
    assert(!strcmp(m_pmgr_enabled[0], "/arm-io/spi1"));
    assert(!strcmp(m_pmgr_enabled[1], "/arm-io/gpio"));

    assert(last_dart_type == expect_dtype && last_dart_base == 0x2412C0000UL);
    assert(dart_maps_n == 2);
    assert(dart_maps[0].iova == HV_MESA_DVA_BASE_32 && dart_maps[0].len == HV_MESA_ARENA_SIZE);
    assert(dart_maps[1].iova == HV_MESA_SEPFW_DVA &&
           dart_maps[1].bfr == (void *)(fake_dram + sepfw_off) &&
           dart_maps[1].len == ALIGN_UP(sepfw_sz, SZ_16K));

    const struct j804_mesa_handoff *h = (const struct j804_mesa_handoff *)(uintptr_t)handoff_pa;
    assert(h->arena_dva == HV_MESA_DVA_BASE_32);
    assert((h->flags & J804_MESA_FLAG_SENSOR_R3) != 0);
    assert(((h->flags & J804_MESA_FLAG_SPI_MODE2) != 0) == expect_mode2);
    assert((h->flags & J804_MESA_FLAG_COLD_BOOT) != 0);
    assert((h->flags & J804_MESA_FLAG_SEPOS13) != 0);
    assert(h->sid1_tcr_before == h->sid1_tcr_after && h->sid1_ttbr_before == h->sid1_ttbr_after);
    assert(h->sid2_tcr_before == h->sid2_tcr_after && h->sid2_ttbr_before == h->sid2_ttbr_after);
}

/* 6. ASCWrap-v8 custom mailbox-num / postoffice / using-alias + TLBI fallback */
static void test_v8_mbox_params(void)
{
    reset_case(T8152);
    int root = mock_add_node(-1, "");
    mock_set_str(root, "target-type", "J804");
    add_common_chosen(root, 0x10000, 0x8000);

    int arm_io = mock_add_node(root, "arm-io");
    int spi2 = mock_add_node(arm_io, "spi2");
    mock_set_str(spi2, "compatible", "spi-1,spimc");
    mock_add_reg(spi2, 0x331108000UL, 0x4000UL);

    int mesa = mock_add_node(spi2, "mesa");
    mock_set_str(mesa, "compatible", "biosensor,mesa");
    mock_set_u32(mesa, "sensor-id", 0x3356U);
    mock_set_func(mesa, "function-mesa_pwr", 201, ADT_GPIO_FOURCC, 37, 0x101);
    mock_set_u32(mesa, "interrupt-parent", 200);
    mock_set_u32(mesa, "interrupts", 164);

    int nub = mock_add_node(arm_io, "nub-gpio");
    mock_set_u32(nub, "AAPL,phandle", 201);
    mock_set_str(nub, "compatible", "gpio,t8101");
    mock_set_u32(nub, "#gpio-pins", 64);
    mock_add_reg(nub, 0x3081F0000UL, 0x4000UL);

    int gpio0 = mock_add_node(arm_io, "gpio0");
    mock_set_u32(gpio0, "AAPL,phandle", 200);
    mock_set_str(gpio0, "compatible", "gpio,t8101");
    mock_set_u32(gpio0, "#gpio-pins", 256);
    mock_add_reg(gpio0, 0x31A000000UL, 0x4000UL);

    int sep = mock_add_node(arm_io, "sep");
    mock_set_str(sep, "compatible", "iop,ascwrap-v8");
    mock_add_reg(sep, 0x28A600000UL, 0x74000UL);
    mock_add_reg(sep, 0x28A050000UL, 0x60000UL);
    mock_add_reg(sep, 0x28A700000UL, 0x14000UL);
    mock_set_u32(sep, "msgbox-mailbox-num", 2);
    mock_set_str(sep, "msgbox-using-postoffice", "true");
    mock_set_str(sep, "msgbox-using-alias", "true");
    mock_set_u32(sep, "sepfw-booted", 1);

    int dart_sep = mock_add_node(arm_io, "dart-sep");
    mock_set_str(dart_sep, "compatible", "dart,gen3");
    mock_add_reg(dart_sep, 0x288C80000UL, 0x20000UL);
    /* Omit dart-tlbi-aperture & PMGR gates -> T8152 fallbacks (TLBI + PS_SPI_P/PS_SPI2) */
    *find_reg(0x288C80200UL, true) = 0x0;
    *find_reg(0x288C80C00UL, true) = 0x6;
    *find_reg(0x288C84604UL, true) = 0x2U;
    *find_reg(0x300700D40UL, true) = 0x55;
    *find_reg(0x3007010C0UL, true) = 0x66;

    assert(hv_sep_j804_prepare() == 0 && hv_sep_j804_ready());
    assert(tlbi_calls == 1 && last_tlbi_ap == 0x200000880UL);

    hv_hook_t *gpio_hook = find_hook(HV_MESA_GPIO_ALIAS_BASE);
    assert(gpio_hook != NULL);
    u64 v[2] = {0, 0};
    assert(gpio_hook(NULL, HV_MESA_GPIO_ALIAS_BASE + 0x08, v, false, 2) && v[0] == 0x55);
    assert(gpio_hook(NULL, HV_MESA_GPIO_ALIAS_BASE + 0x0C, v, false, 2) && v[0] == 0x66);

    /* offset = (2*2 + 0) * 0x80 + 0 = 0x200 -> 0x28A700200 */
    hv_hook_t *mbox_hook = find_hook(HV_MESA_MBOX_ALIAS_BASE);
    assert(mbox_hook != NULL);
    assert(mbox_hook(NULL, HV_MESA_MBOX_ALIAS_BASE + 0x00, v, false, 4));
    assert(last_mbox_ldp_pa == 0x28A700200UL);
    assert(mbox_hook(NULL, HV_MESA_MBOX_ALIAS_BASE + 0x10, v, true, 4));
    assert(last_mbox_stp_pa == 0x28A700210UL);
}

/* 7. Fail-closed scenarios: J700 SMC pcLD, desktop no-mesa, bad sensor-id, OOB pin, no PMGR */
static void test_fail_closed_cases(void)
{
    /* 7a. Desktop / sensorless SKU (no biosensor,mesa under /arm-io/spi*) */
    reset_case(T6031);
    {
        int root = mock_add_node(-1, "");
        mock_set_str(root, "target-type", "J575c");
        int arm_io = mock_add_node(root, "arm-io");
        int spi0 = mock_add_node(arm_io, "spi0");
        mock_set_str(spi0, "compatible", "spi-1,spimc");
        mock_add_reg(spi0, 0x391100000UL, 0x4000UL);
        assert(!hv_sep_j804_board_supported());
    }

    /* 7b. J700 non-GPIO power rail (SMC 'pcLD' instead of 'GPIO') */
    reset_case(T8132);
    {
        int root = mock_add_node(-1, "");
        mock_set_str(root, "target-type", "J700");
        int arm_io = mock_add_node(root, "arm-io");
        int spi2 = mock_add_node(arm_io, "spi2");
        mock_set_str(spi2, "compatible", "spi-1,spimc");
        mock_add_reg(spi2, 0x3AD108000UL, 0x4000UL);
        mock_set_u32(spi2, "clock-gates", 200);
        int mesa = mock_add_node(spi2, "mesa");
        mock_set_str(mesa, "compatible", "biosensor,mesa");
        mock_set_u32(mesa, "sensor-id", 0x3356U);
        /* SMC pcLD fourcc instead of 'GPIO' */
        mock_set_func(mesa, "function-mesa_pwr", 500, 0x70634C44U, 0, 0);
        mock_set_u32(mesa, "interrupt-parent", 240);
        mock_set_u32(mesa, "interrupts", 10);
        int smc = mock_add_node(arm_io, "smc");
        mock_set_u32(smc, "AAPL,phandle", 500);
        mock_set_str(smc, "compatible", "iop,ascwrap-v6");
        int gpio0 = mock_add_node(arm_io, "gpio0");
        mock_set_u32(gpio0, "AAPL,phandle", 240);
        mock_set_str(gpio0, "compatible", "gpio,t8101");
        mock_set_u32(gpio0, "#gpio-pins", 256);
        mock_add_reg(gpio0, 0x3AE100000UL, 0x4000UL);
        int sep = mock_add_node(arm_io, "sep");
        mock_set_str(sep, "compatible", "iop-sep,ascwrap-v6");
        mock_add_reg(sep, 0x38A400000UL, 0x6C000UL);
        mock_set_u32(sep, "sepfw-booted", 1);
        int dart_sep = mock_add_node(arm_io, "dart-sep");
        mock_set_str(dart_sep, "compatible", "dart,t8110");
        mock_add_reg(dart_sep, 0x388AC0000UL, 0x4000UL);
        mock_add_gate(0, 199, "SPI_P", false, 0x380700100UL, 0);
        mock_add_gate(0, 200, "SPI2", false, 0x380700110UL, 199);
        assert(!hv_sep_j804_board_supported());
    }

    /* 7c. Unknown sensor-id */
    reset_case(T6031);
    {
        int root = mock_add_node(-1, "");
        mock_set_str(root, "target-type", "J516c");
        int arm_io = mock_add_node(root, "arm-io");
        int spi2 = mock_add_node(arm_io, "spi2");
        mock_set_str(spi2, "compatible", "spi-1,spimc");
        mock_add_reg(spi2, 0x391108000UL, 0x4000UL);
        mock_set_u32(spi2, "clock-gates", 283);
        int mesa = mock_add_node(spi2, "mesa");
        mock_set_str(mesa, "compatible", "biosensor,mesa");
        mock_set_u32(mesa, "sensor-id", 0x9999U); /* invalid */
        mock_set_func(mesa, "function-mesa_pwr", 242, ADT_GPIO_FOURCC, 5, 0x101);
        mock_set_u32(mesa, "interrupt-parent", 240);
        mock_set_u32(mesa, "interrupts", 5);
        int nub = mock_add_node(arm_io, "nub-gpio0");
        mock_set_u32(nub, "AAPL,phandle", 242);
        mock_set_str(nub, "compatible", "gpio,t8101");
        mock_set_u32(nub, "#gpio-pins", 59);
        mock_add_reg(nub, 0x2A01F0000UL, 0x4000UL);
        int gpio0 = mock_add_node(arm_io, "gpio0");
        mock_set_u32(gpio0, "AAPL,phandle", 240);
        mock_set_str(gpio0, "compatible", "gpio,t8101");
        mock_set_u32(gpio0, "#gpio-pins", 256);
        mock_add_reg(gpio0, 0x392100000UL, 0x4000UL);
        int sep = mock_add_node(arm_io, "sep");
        mock_set_str(sep, "compatible", "iop-sep,ascwrap-v6");
        mock_add_reg(sep, 0x38A400000UL, 0x6C000UL);
        mock_set_u32(sep, "sepfw-booted", 1);
        int dart_sep = mock_add_node(arm_io, "dart-sep");
        mock_set_str(dart_sep, "compatible", "dart,t8110");
        mock_add_reg(dart_sep, 0x388AC0000UL, 0x4000UL);
        mock_add_gate(0, 275, "SPI_P", false, 0x392800238UL, 0);
        mock_add_gate(0, 283, "SPI2", false, 0x392800270UL, 275);
        assert(!hv_sep_j804_board_supported());
    }

    /* 7d. Out-of-bounds ready GPIO pin (pin == #gpio-pins) */
    reset_case(T6031);
    {
        int root = mock_add_node(-1, "");
        mock_set_str(root, "target-type", "J516c");
        int arm_io = mock_add_node(root, "arm-io");
        int spi2 = mock_add_node(arm_io, "spi2");
        mock_set_str(spi2, "compatible", "spi-1,spimc");
        mock_add_reg(spi2, 0x391108000UL, 0x4000UL);
        mock_set_u32(spi2, "clock-gates", 283);
        int mesa = mock_add_node(spi2, "mesa");
        mock_set_str(mesa, "compatible", "biosensor,mesa");
        mock_set_u32(mesa, "sensor-id", 0x3352U);
        mock_set_func(mesa, "function-mesa_pwr", 242, ADT_GPIO_FOURCC, 5, 0x101);
        mock_set_u32(mesa, "interrupt-parent", 240);
        mock_set_u32(mesa, "interrupts", 256); /* == npins -> OOB! */
        int nub = mock_add_node(arm_io, "nub-gpio0");
        mock_set_u32(nub, "AAPL,phandle", 242);
        mock_set_str(nub, "compatible", "gpio,t8101");
        mock_set_u32(nub, "#gpio-pins", 59);
        mock_add_reg(nub, 0x2A01F0000UL, 0x4000UL);
        int gpio0 = mock_add_node(arm_io, "gpio0");
        mock_set_u32(gpio0, "AAPL,phandle", 240);
        mock_set_str(gpio0, "compatible", "gpio,t8101");
        mock_set_u32(gpio0, "#gpio-pins", 256);
        mock_add_reg(gpio0, 0x392100000UL, 0x4000UL);
        int sep = mock_add_node(arm_io, "sep");
        mock_set_str(sep, "compatible", "iop-sep,ascwrap-v6");
        mock_add_reg(sep, 0x38A400000UL, 0x6C000UL);
        mock_set_u32(sep, "sepfw-booted", 1);
        int dart_sep = mock_add_node(arm_io, "dart-sep");
        mock_set_str(dart_sep, "compatible", "dart,t8110");
        mock_add_reg(dart_sep, 0x388AC0000UL, 0x4000UL);
        mock_add_gate(0, 275, "SPI_P", false, 0x392800238UL, 0);
        mock_add_gate(0, 283, "SPI2", false, 0x392800270UL, 275);
        assert(!hv_sep_j804_board_supported());
    }

    /* 7e. Missing PMGR ps_spi_p / ps_spi2 on non-T8152 must fail closed */
    reset_case(T6031);
    {
        int root = mock_add_node(-1, "");
        mock_set_str(root, "target-type", "J516c");
        int arm_io = mock_add_node(root, "arm-io");
        int spi2 = mock_add_node(arm_io, "spi2");
        mock_set_str(spi2, "compatible", "spi-1,spimc");
        mock_add_reg(spi2, 0x391108000UL, 0x4000UL);
        int mesa = mock_add_node(spi2, "mesa");
        mock_set_str(mesa, "compatible", "biosensor,mesa");
        mock_set_u32(mesa, "sensor-id", 0x3352U);
        mock_set_func(mesa, "function-mesa_pwr", 242, ADT_GPIO_FOURCC, 5, 0x101);
        mock_set_u32(mesa, "interrupt-parent", 240);
        mock_set_u32(mesa, "interrupts", 5);
        int nub = mock_add_node(arm_io, "nub-gpio0");
        mock_set_u32(nub, "AAPL,phandle", 242);
        mock_set_str(nub, "compatible", "gpio,t8101");
        mock_set_u32(nub, "#gpio-pins", 59);
        mock_add_reg(nub, 0x2A01F0000UL, 0x4000UL);
        int gpio0 = mock_add_node(arm_io, "gpio0");
        mock_set_u32(gpio0, "AAPL,phandle", 240);
        mock_set_str(gpio0, "compatible", "gpio,t8101");
        mock_set_u32(gpio0, "#gpio-pins", 256);
        mock_add_reg(gpio0, 0x392100000UL, 0x4000UL);
        int sep = mock_add_node(arm_io, "sep");
        mock_set_str(sep, "compatible", "iop-sep,ascwrap-v6");
        mock_add_reg(sep, 0x38A400000UL, 0x6C000UL);
        mock_set_u32(sep, "sepfw-booted", 1);
        int dart_sep = mock_add_node(arm_io, "dart-sep");
        mock_set_str(dart_sep, "compatible", "dart,t8110");
        mock_add_reg(dart_sep, 0x388AC0000UL, 0x4000UL);
        /* No PMGR gates registered at all */
        assert(!hv_sep_j804_board_supported());
    }
}

int main(void)
{
    test_j516c_t6031();
    test_j813_t8142();
    test_t8112_32bit_dva_and_active_low();
    test_t6020_r3_mode2();
    /* M1 J293 (R3 Mode 2 + cold boot), J313 (R3 Mode 1 + cold boot), T6000 (R3 Mode 2 + cold) */
    run_m1_case(T8103, "J293", "dart,t8020", DART_T8020, true,  0x10000, 0x5200, true,  -1);
    run_m1_case(T8103, "J313", "dart,t8020", DART_T8020, false, 0x10000, 0x8000, true,  -1);
    run_m1_case(T6000, "J314s", "dart,t6000", DART_T6000, true, 0x10000, 0x8000, true,  -1);
    /* M1 cold boot error paths: unaligned SEPFW PA, and dart_map failure on SEPFW */
    run_m1_case(T8103, "J293", "dart,t8020", DART_T8020, true,  0x10004, 0x8000, false, -1);
    run_m1_case(T6000, "J314s", "dart,t6000", DART_T6000, true, 0x10000, 0x8000, false,  1);
    test_v8_mbox_params();
    test_fail_closed_cases();

    hv_sep_j804_host_reset();
    puts("SEP UNIVERSAL ADT HOST TEST OK");
    return 0;
}
"""


def test_hv_sep_universal_adt_host(tmp_path):
    _compile_and_run(tmp_path, UNIVERSAL_HARNESS, "sep-universal-host",
                     "SEP UNIVERSAL ADT HOST TEST OK")
