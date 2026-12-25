# SPDX-License-Identifier: GPL-2.0-only
"""Host tests for J804 (T8152) Borealis SMC/KBL pass-through and Apple N1 handoff.

Compiles production src/hv/windows/hv_borealis_j804.c and src/hv/windows/j804_n1.c
unchanged against small stand-in headers with Clang + ASan/UBSan and checks:
  - Borealis SMC (NTAS0052) + KBL (NTAS0051) Stage-2 MMIO allowances and PMGR
    0x300700000 SPTE_HOOK forwarding ONLY aligned 32-bit RW at +0xC40 (PS_FPWM0).
  - J804 N1 link bring-up (j873_pcie_prep + j873_n1_power, PORT+0x130=0x208,
    Apple RC 106b:1000..10ff, Gen3 DART PARAMS3=0x2a2a0300 without +0x80,
    dart_gen3_tlbi_adt, 5 Stage-2 MMIO maps, gpio0 hook forwarding ONLY 32-bit
    RW at +0x00c, 128-byte NW1H v1 descriptor).
  - N1CAPS == 3 (RELINK | TLBI), N1TLBI HVC validation/execution, SMC-free N1RLNK
    HVC, and graceful -1 failure with PERST held.
  - Python validate_n1_descriptor() for both J813 and J804, and hv.c/hv_power.c
    ordering and non-contention invariants.
"""

from pathlib import Path
import shutil
import struct
import subprocess
import sys

import pytest

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "proxyclient"))

BOREALIS_STUBS = {
    "types.h": """
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
typedef uint64_t u64;
typedef uint32_t u32;
typedef uint16_t u16;
typedef uint8_t u8;
""",
    "soc.h": "#pragma once\n#define T8142 0x8142\n#define T8152 0x8152\n",
    "utils.h": """
#pragma once
#include <stdio.h>
#include "types.h"
#define UNUSED(x) ((void)(x))
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
extern u32 chip_id, board_id;
u32 read32(u64 addr);
void write32(u64 addr, u32 val);
""",
    "hv_t8152.h": """
#pragma once
#include "types.h"
bool hv_t8152_policy_armed(void);
int hv_t8152_borealis_mmio_allow(u64 base, u64 size, const char *name);
""",
    "hv.h": """
#pragma once
#include "types.h"
struct exc_info { int dummy; };
typedef bool(hv_hook_t)(struct exc_info *ctx, u64 addr, u64 *val, bool write, int width);
int hv_map_hook(u64 from, hv_hook_t *hook, u64 size);
""",
    "hv_audio_j804.h": """
#pragma once
#include "hv.h"
static inline int hv_audio_j804_prepare(void) { return 0; }
static inline bool hv_audio_j804_ready(void) { return false; }
static inline bool hv_audio_j804_pmgr0_hook(struct exc_info *ctx, u64 addr, u64 *val, bool write, int width)
{ (void)ctx; (void)addr; (void)val; (void)write; (void)width; return false; }
static inline bool hv_audio_j804_gpio_hook(struct exc_info *ctx, u64 addr, u64 *val, bool write, int width)
{ (void)ctx; (void)addr; (void)val; (void)write; (void)width; return false; }
""",
    "hv_isp_j804.h": """
#pragma once
#include "types.h"
static inline int hv_isp_j804_prepare(void) { return 0; }
static inline bool hv_isp_j804_ready(void) { return false; }
""",
    "hv_sep_j804.h": """
#pragma once
#include "types.h"
static inline int hv_sep_j804_prepare(void) { return 0; }
static inline bool hv_sep_j804_ready(void) { return false; }
""",
    "j804_n1.h": """
#pragma once
#include "types.h"
static inline bool hv_j804_n1_prepared(void) { return false; }
""",
}

BOREALIS_HARNESS = r"""
#include <assert.h>
#include <string.h>
#include "hv.h"
#include "hv_t8152.h"
#include "hv_borealis_j804.h"
#include "soc.h"
#include "utils.h"

u32 chip_id = T8152, board_id = 0x22;
static bool armed = true;
static struct { u64 base, size; const char *name; } allowed[16];
static unsigned allowed_n;
static u64 hooked_base, hooked_size;
static hv_hook_t *hooked_fn;
static u32 ps_fpwm0 = 0x000000ffU;
static unsigned hw_reads, hw_writes;

bool hv_t8152_policy_armed(void) { return armed; }

int hv_t8152_borealis_mmio_allow(u64 base, u64 size, const char *name)
{
    assert(allowed_n < 16);
    allowed[allowed_n].base = base;
    allowed[allowed_n].size = size;
    allowed[allowed_n].name = name;
    allowed_n++;
    return 0;
}

int hv_map_hook(u64 from, hv_hook_t *hook, u64 size)
{
    hooked_base = from;
    hooked_fn = hook;
    hooked_size = size;
    return 0;
}

u32 read32(u64 addr)
{
    assert(addr == 0x300700c40UL);
    hw_reads++;
    return ps_fpwm0;
}

void write32(u64 addr, u32 val)
{
    assert(addr == 0x300700c40UL);
    hw_writes++;
    ps_fpwm0 = val;
}

int main(void)
{
    /* Wrong chip/board: no-op. */
    chip_id = T8142;
    assert(hv_borealis_j804_prepare() == 0 && allowed_n == 0 && hooked_fn == NULL);
    chip_id = T8152;
    board_id = 0x24;
    assert(hv_borealis_j804_prepare() == 0 && allowed_n == 0 && hooked_fn == NULL);
    board_id = 0x22;

    assert(hv_borealis_j804_prepare() == 0);
    assert(allowed_n == 4);
    assert(allowed[0].base == 0x30C600000UL && allowed[0].size == 0x74000UL);
    assert(allowed[1].base == 0x30DE00000UL && allowed[1].size == 0x120000UL);
    assert(allowed[2].base == 0x30C710000UL && allowed[2].size == 0x4000UL);
    assert(allowed[3].base == 0x331040000UL && allowed[3].size == 0x4000UL);
    assert(hooked_base == 0x300700000UL && hooked_size == 0x4000UL && hooked_fn != NULL);

    /* Idempotent second call. */
    assert(hv_borealis_j804_prepare() == 0 && allowed_n == 4);

    /* PMGR hook: exact 32-bit (width==2) at +0xC40 forwards to physical 0x300700C40. */
    u64 val[2] = {0xdeadbeef, 0xdeadbeef};
    assert(hooked_fn(NULL, 0x300700c40UL, val, false, 2) && val[0] == 0xffU && hw_reads == 1);
    val[0] = 0x0fU;
    assert(hooked_fn(NULL, 0x300700c40UL, val, true, 2) && ps_fpwm0 == 0x0fU && hw_writes == 1);

    /* Every other offset in the 16 KiB PMGR page is RAZ/WI and never touches HW. */
    const u64 blocked[] = {0x300700000UL, 0x300700c3cUL, 0x300700c44UL, 0x300703ffcUL};
    for (unsigned i = 0; i < 4; i++) {
        val[0] = 0x12345678;
        assert(hooked_fn(NULL, blocked[i], val, false, 2) && val[0] == 0);
        val[0] = 0xdeadbeef;
        assert(hooked_fn(NULL, blocked[i], val, true, 2));
    }
    /* Non-32-bit widths at +0xC40 are also RAZ/WI. */
    const int bad_widths[] = {0, 1, 3, 4};
    for (unsigned i = 0; i < 4; i++) {
        val[0] = val[1] = 0xaaaaaaaaULL;
        assert(hooked_fn(NULL, 0x300700c40UL, val, false, bad_widths[i]) && val[0] == 0);
        if (bad_widths[i] > 3)
            assert(val[1] == 0);
        val[0] = 0x55;
        assert(hooked_fn(NULL, 0x300700c40UL, val, true, bad_widths[i]));
    }
    assert(hw_reads == 1 && hw_writes == 1 && ps_fpwm0 == 0x0fU);
    puts("BOREALIS J804 OK");
    return 0;
}
"""


N1_STUBS = {
    "types.h": """
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
typedef uint64_t u64;
typedef uint32_t u32;
typedef uint16_t u16;
typedef uint8_t u8;
""",
    "soc.h": "#pragma once\n#define T8142 0x8142\n#define T8152 0x8152\n",
    "string.h": "#pragma once\n#include <string.h>\n",
    "smp.h": "#pragma once\nextern int boot_cpu_idx;\nint smp_id(void);\n",
    "exception.h": """
#pragma once
enum exc_guard_t { GUARD_OFF, GUARD_SKIP, GUARD_MARK, GUARD_RETURN, GUARD_SILENT = 0x100 };
extern volatile enum exc_guard_t exc_guard;
extern volatile int exc_count;
""",
    "dart.h": """
#pragma once
int dart_gen3_tlbi_adt(const char *path, int instance, int device);
""",
    "bringup_t8152.h": """
#pragma once
int t8152_pcie_prep(void);
int t8152_n1_power(void);
""",
    "hv_audio_j804.h": """
#pragma once
#include "hv.h"
static inline bool hv_audio_j804_gpio_hook(struct exc_info *ctx, u64 addr, u64 *val, bool write, int width)
{ (void)ctx; (void)addr; (void)val; (void)write; (void)width; return false; }
""",
    "smc.h": """
#pragma once
#include "types.h"
int smc_adt_function_reset_keep_awake(const char *path, u32 settle_ms);
""",
    "tunables.h": """
#pragma once
#include "types.h"
int tunables_validate_local(const char *path, const char *prop, u64 max_size);
int tunables_apply_local_addr(const char *path, const char *prop, uintptr_t base);
""",
    "adt.h": """
#pragma once
#include "types.h"
extern void *adt;
int adt_path_offset(const void *adt, const char *path);
int adt_path_offset_trace(const void *adt, const char *path, int *offsets);
const void *adt_getprop(const void *adt, int node, const char *name, u32 *lenp);
int adt_get_reg(const void *adt, int *path, const char *prop, int idx, u64 *addr, u64 *size);
bool adt_is_compatible(const void *adt, int node, const char *compat);
""",
    "hv_t8152.h": """
#pragma once
#include "types.h"
int hv_t8152_borealis_mmio_allow(u64 base, u64 size, const char *name);
""",
    "hv.h": """
#pragma once
#include "types.h"
struct exc_info { int dummy; };
typedef bool(hv_hook_t)(struct exc_info *ctx, u64 addr, u64 *val, bool write, int width);
bool hv_windows_can_prepare_device(void);
int hv_map_hook(u64 from, hv_hook_t *hook, u64 size);
""",
    "utils.h": """
#pragma once
#include <stdio.h>
#include "types.h"
#define BIT(n) (1ULL << (n))
#define UNUSED(x) ((void)(x))
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
typedef int spinlock_t;
#define DECLARE_SPINLOCK(n) spinlock_t n = 0
static inline void spin_lock(spinlock_t *l) { (*l)++; }
static inline void spin_unlock(spinlock_t *l) { (*l)--; }
extern u32 chip_id, board_id;
extern u64 fake_DAIF, fake_ISR_EL1;
#define mrs(r) fake_##r
static inline void sysop(const char *op) { (void)op; }
static inline void udelay(u32 us) { (void)us; }
static inline void mdelay(u32 ms) { (void)ms; }
u32 read32(u64 addr);
u16 read16(u64 addr);
void write32(u64 addr, u32 val);
void write16(u64 addr, u16 val);
void set32(u64 addr, u32 bits);
void clear32(u64 addr, u32 bits);
void mask32(u64 addr, u32 clear, u32 set);
int poll32(u64 addr, u32 mask, u32 target, u32 timeout);
""",
}

N1_HARNESS = r"""
#include <assert.h>
#include <stdlib.h>
#include <string.h>
#include "adt.h"
#include "dart.h"
#include "exception.h"
#include "hv.h"
#include "hv_t8152.h"
#include "j804_n1.h"
#include "bringup_t8152.h"
#include "smp.h"
#include "soc.h"
#include "tunables.h"
#include "utils.h"
#include "windows_n1.h"

u32 chip_id = T8152, board_id = 0x22;
int boot_cpu_idx = 6;
static int cur_cpu = 6;
int smp_id(void) { return cur_cpu; }
volatile enum exc_guard_t exc_guard = GUARD_OFF;
volatile int exc_count = 0;
u64 fake_DAIF = 0, fake_ISR_EL1 = 0;
void *adt = (void *)1;

static bool fail_pcie_prep, fail_tlbi;
static unsigned pcie_prep_calls, n1_power_calls, tlbi_calls, tunables_applied;
static u32 port_130_val;
static struct { u64 base, size; } mapped[16];
static unsigned mapped_n;
static u64 gpio_hook_base, gpio_hook_size;
static hv_hook_t *gpio_hook_fn;

struct regcell { u64 addr; u32 val; };
static struct regcell regs_mem[512];
static unsigned regs_n;

static u32 get_reg(u64 a)
{
    for (unsigned i = 0; i < regs_n; i++)
        if (regs_mem[i].addr == a)
            return regs_mem[i].val;
    return 0;
}
static void set_reg(u64 a, u32 v)
{
    for (unsigned i = 0; i < regs_n; i++)
        if (regs_mem[i].addr == a) { regs_mem[i].val = v; return; }
    assert(regs_n < 512);
    regs_mem[regs_n++] = (struct regcell){a, v};
}

u32 read32(u64 addr)
{
    /* Gen3 DART must NEVER access legacy +0x80 command register! */
    assert(addr != 0x388000080ULL);
    return get_reg(addr);
}
u16 read16(u64 addr) { return (u16)read32(addr); }
void write32(u64 addr, u32 val)
{
    assert(addr != 0x388000080ULL);
    if (addr == 0x388028130ULL)
        port_130_val = val;
    if (addr == 0x388004000ULL) {
        /* W1C exception status */
        set_reg(addr, get_reg(addr) & ~val);
        return;
    }
    if (addr == 0x38f010000ULL) {
        if (val & BIT(0)) val |= BIT(2);
        if (val & BIT(1)) val |= BIT(3);
    }
    if (addr == 0x388028080ULL && (val & 1)) {
        /* LTSSM start -> link up */
        set_reg(0x388028208ULL, 1);
    }
    if (addr == 0x1cb0100010ULL && val == ~0U) {
        /* BAR0 size probe: 1 MiB 64-bit MMIO */
        set_reg(addr, 0xfff00004U);
        return;
    }
    if (addr == 0x1cb0100014ULL && val == ~0U) {
        set_reg(addr, ~0U);
        return;
    }
    set_reg(addr, val);
}
void write16(u64 addr, u16 val) { write32(addr, val); }
void set32(u64 addr, u32 bits) { write32(addr, read32(addr) | bits); }
void clear32(u64 addr, u32 bits) { write32(addr, read32(addr) & ~bits); }
void mask32(u64 addr, u32 clear, u32 set) { write32(addr, (read32(addr) & ~clear) | set); }
int poll32(u64 addr, u32 mask, u32 target, u32 timeout)
{
    (void)timeout;
    return (read32(addr) & mask) == target ? 0 : -1;
}

bool hv_windows_can_prepare_device(void) { return true; }
int hv_t8152_borealis_mmio_allow(u64 base, u64 size, const char *name)
{
    (void)name;
    assert(mapped_n < 16);
    mapped[mapped_n].base = base;
    mapped[mapped_n].size = size;
    mapped_n++;
    return 0;
}
int hv_map_hook(u64 from, hv_hook_t *hook, u64 size)
{
    gpio_hook_base = from;
    gpio_hook_fn = hook;
    gpio_hook_size = size;
    return 0;
}

int t8152_pcie_prep(void) { pcie_prep_calls++; return fail_pcie_prep ? -1 : 0; }
int t8152_n1_power(void) { n1_power_calls++; return 0; }
int smc_adt_function_reset_keep_awake(const char *path, u32 settle_ms) { (void)path; (void)settle_ms; return 0; }
int dart_gen3_tlbi_adt(const char *path, int instance, int device)
{
    assert(!strcmp(path, "/arm-io/dart-apcie0") && instance == 0 && device >= 0);
    tlbi_calls++;
    return fail_tlbi ? -1 : 0;
}
int tunables_validate_local(const char *path, const char *prop, u64 max_size)
{
    (void)path; (void)prop; (void)max_size;
    return 0;
}
int tunables_apply_local_addr(const char *path, const char *prop, uintptr_t base)
{
    (void)path; (void)prop; (void)base;
    if (!strncmp(prop, "pcie-rc-", 8))
        assert(get_reg(0x1cb00008bcULL) & 1U); /* DBI_RO_WR must be set! */
    tunables_applied++;
    return 0;
}

enum { N_CHOSEN = 1, N_APCIE, N_BRIDGE, N_DART, N_GPIO };
int adt_path_offset(const void *a, const char *path)
{
    (void)a;
    if (!strcmp(path, "/chosen")) return N_CHOSEN;
    if (!strcmp(path, "/arm-io/apcie")) return N_APCIE;
    if (!strcmp(path, "/arm-io/apcie/pci-bridge0")) return N_BRIDGE;
    if (!strcmp(path, "/arm-io/dart-apcie0")) return N_DART;
    if (!strcmp(path, "/arm-io/gpio0")) return N_GPIO;
    return -1;
}
int adt_path_offset_trace(const void *a, const char *path, int *offsets)
{
    int n = adt_path_offset(a, path);
    if (n < 0) return -1;
    offsets[0] = n; offsets[1] = 0;
    return n;
}
bool adt_is_compatible(const void *a, int node, const char *compat)
{
    (void)a;
    return node == N_DART && !strcmp(compat, "dart,gen3");
}
int adt_get_reg(const void *a, int *path, const char *prop, int idx, u64 *addr, u64 *size)
{
    (void)a; (void)prop;
    if (path[0] == N_APCIE && idx == 0) { *addr = 0x1cb0000000ULL; *size = 0x10000000ULL; return 0; }
    if (path[0] == N_APCIE && idx == 10) { *addr = 0x388028000ULL; *size = 0x8000ULL; return 0; }
    if (path[0] == N_APCIE && idx == 12) { *addr = 0x38f010000ULL; *size = 0x4000ULL; return 0; }
    if (path[0] == N_DART && idx == 0) { *addr = 0x388000000ULL; *size = 0x20000ULL; return 0; }
    if (path[0] == N_GPIO && idx == 0) { *addr = 0x31a000000ULL; *size = 0x100000ULL; return 0; }
    return -1;
}
const void *adt_getprop(const void *a, int node, const char *name, u32 *lenp)
{
    (void)a;
    static const u32 chip = T8152, brd = 0x22, gph = 0x42;
    static const u32 perst[4] = {0x42, 0x4750494fU, 3, 0};
    static const u32 dummy_tun = 1;
    static u8 ranges[28];
    static bool ranges_init;
    if (!ranges_init) {
        u32 flags = 0x02000000U;
        u64 bus = 0x80000000ULL, phys = 0xb80000000ULL, sz = 0x40000000ULL;
        memcpy(ranges, &flags, 4);
        memcpy(ranges + 4, &bus, 8);
        memcpy(ranges + 12, &phys, 8);
        memcpy(ranges + 20, &sz, 8);
        ranges_init = true;
    }
    if (node == N_CHOSEN && !strcmp(name, "chip-id")) { *lenp = 4; return &chip; }
    if (node == N_CHOSEN && !strcmp(name, "board-id")) { *lenp = 4; return &brd; }
    if (node == N_GPIO && !strcmp(name, "AAPL,phandle")) { *lenp = 4; return &gph; }
    if (node == N_BRIDGE && !strcmp(name, "function-perst")) { *lenp = 16; return perst; }
    if (node == N_APCIE && !strcmp(name, "ranges")) { *lenp = 28; return ranges; }
    if (node == N_BRIDGE && (!strcmp(name, "pcie-rc-gen3-shadow-tunables") ||
                             !strcmp(name, "pcie-rc-gen4-shadow-tunables") ||
                             !strcmp(name, "pcie-rc-gen5-shadow-tunables"))) {
        *lenp = 4; return &dummy_tun;
    }
    return NULL;
}

static void init_hw(void)
{
    regs_n = 0;
    set_reg(0x31a00000cULL, 0x00000002U);
    set_reg(0x3880280a8ULL, 1); /* PORT_PIPE_STS ready */
    set_reg(0x388028804ULL, 1); /* PORT_STATUS RUN */
    set_reg(0x1cb0000000ULL, 0x100d106bU); /* Apple RC 106b:100d */
    set_reg(0x1cb0100000ULL, 0x1900106bU); /* N1 control fn0 */
    set_reg(0x1cb0100010ULL, 0x00000004U); /* 64-bit BAR0 */
    set_reg(0x1cb0101000ULL, 0x1902106bU); /* fn1 */
    set_reg(0x1cb0102000ULL, 0xffffffffU); /* fn2 absent */
    set_reg(0x388000000ULL, 14U << 24); /* PARAMS1: 16K page */
    set_reg(0x388000008ULL, 0x2a2a0300U); /* Gen3 DART PARAMS3 */
    set_reg(0x38800000cULL, 19U); /* 19 streams */
    set_reg(0x388000200ULL, 0); /* unprotected */
    set_reg(0x388001000ULL, 1); /* initial TCR=1, TTBR=0 */
    set_reg(0x388004000ULL, 1); /* stale exception bit 0 */
    set_reg(0xb80008000ULL, 0); /* cold ROM stage 0 */
}

int main(int argc, char **argv)
{
    assert(argc == 2);
    init_hw();
    u8 desc[128];

    if (!strcmp(argv[1], "graceful-fail")) {
        fail_pcie_prep = true;
        int rc = hv_j804_n1_prepare(desc, sizeof(desc));
        assert(rc == -1); /* clean -1, NOT -2 quarantine! */
        assert(mapped_n == 0 && gpio_hook_fn == NULL);
        assert((get_reg(0x31a00000cULL) & 0xf) == 2U); /* PERST clamped */
        for (unsigned i = 0; i < sizeof(desc); i++)
            assert(desc[i] == 0);
        /* N1TLBI unavailable before prepare succeeds */
        u64 r[4] = {HV_WINDOWS_N1_TLBI_CALL, 0, 1, 0};
        assert(hv_j804_n1_tlbi_hvc(r) && r[0] == HV_WINDOWS_N1_TLBI_ACK && (long long)r[1] == -1);
        puts("J804 N1 GRACEFUL FAIL OK");
        return 0;
    }

    assert(!strcmp(argv[1], "success"));
    assert(hv_j804_n1_prepare(desc, sizeof(desc)) == 0);
    assert(pcie_prep_calls == 1 && n1_power_calls == 1);
    assert(port_130_val == 0x208U);
    assert(tunables_applied == 5); /* apcie-config + pcie-rc + gen3/4/5 */
    assert(tlbi_calls == 19); /* 19 SIDs invalidated via Gen3 TLBI */
    assert((get_reg(0x1cb00008bcULL) & 1U) == 0); /* DBI_RO_WR cleared */
    /* Stage-2 maps: exact 5 HW regions + gpio0 hook */
    assert(mapped_n == 5);
    assert(mapped[0].base == 0x1cb0000000ULL && mapped[0].size == 0x200000ULL);
    assert(mapped[1].base == 0x388000000ULL && mapped[1].size == 0x20000ULL);
    assert(mapped[2].base == 0x388028000ULL && mapped[2].size == 0x4000ULL);
    assert(mapped[3].base == 0x38f010000ULL && mapped[3].size == 0x4000ULL);
    assert(mapped[4].base == 0xb80000000ULL && mapped[4].size == 0x600000ULL);
    assert(gpio_hook_base == 0x31a000000ULL && gpio_hook_size == 0x4000ULL && gpio_hook_fn != NULL);

    /* gpio0 hook forwards ONLY aligned 32-bit RW at +0x00c */
    u64 v[2] = {0, 0};
    assert(gpio_hook_fn(NULL, 0x31a00000cULL, v, false, 2) && (v[0] & 0xf) == 3U);
    v[0] = 0xaa;
    assert(gpio_hook_fn(NULL, 0x31a000000ULL, v, true, 2) && get_reg(0x31a000000ULL) == 0);
    v[0] = 0xdead;
    assert(gpio_hook_fn(NULL, 0x31a000000ULL, v, false, 2) && v[0] == 0);
    v[0] = 0xdead;
    assert(gpio_hook_fn(NULL, 0x31a00000cULL, v, false, 1) && v[0] == 0);

    /* N1CAPS returns RELINK | TLBI (3u) on J804 */
    u64 r[4] = {HV_WINDOWS_N1_READ_CALL, HV_WINDOWS_N1_CAPS_ADDRESS, 1, 0};
    assert(hv_j804_n1_census_hvc(r) && r[0] == HV_WINDOWS_N1_READ_ACK && r[1] == 0 && r[2] == 3U && r[3] == 1);

    /* Census allows J804 PORT+0x208 and denies DART+0x80 */
    r[0] = HV_WINDOWS_N1_READ_CALL; r[1] = 0x388028208ULL; r[2] = 1; r[3] = 0;
    assert(hv_j804_n1_census_hvc(r) && r[1] == 0 && r[2] == 1);
    r[0] = HV_WINDOWS_N1_READ_CALL; r[1] = 0x388000080ULL; r[2] = 1; r[3] = 0;
    assert(hv_j804_n1_census_hvc(r) && (long long)r[1] == -2 && r[2] == 0);

    /* N1TLBI HVC checks: unknown magic, non-BSP, bad args, success, and failure */
    u64 unk[4] = {0x1234, 0, 1, 0};
    assert(!hv_j804_n1_tlbi_hvc(unk) && unk[0] == 0x1234);
    cur_cpu = 0;
    r[0] = HV_WINDOWS_N1_TLBI_CALL; r[1] = 0; r[2] = 1; r[3] = 0;
    assert(hv_j804_n1_tlbi_hvc(r) && r[0] == HV_WINDOWS_N1_TLBI_ACK && (long long)r[1] == -1);
    cur_cpu = 6;
    r[0] = HV_WINDOWS_N1_TLBI_CALL; r[1] = 1; r[2] = 1; r[3] = 0; /* SID != 0 */
    assert(hv_j804_n1_tlbi_hvc(r) && (long long)r[1] == -2);
    r[0] = HV_WINDOWS_N1_TLBI_CALL; r[1] = 0; r[2] = 2; r[3] = 0; /* version != 1 */
    assert(hv_j804_n1_tlbi_hvc(r) && (long long)r[1] == -2);
    r[0] = HV_WINDOWS_N1_TLBI_CALL; r[1] = 0; r[2] = 1; r[3] = 1; /* reserved != 0 */
    assert(hv_j804_n1_tlbi_hvc(r) && (long long)r[1] == -2);
    unsigned tlbi_before = tlbi_calls;
    r[0] = HV_WINDOWS_N1_TLBI_CALL; r[1] = 0; r[2] = 1; r[3] = 0;
    assert(hv_j804_n1_tlbi_hvc(r) && r[0] == HV_WINDOWS_N1_TLBI_ACK && r[1] == 0 && r[2] == 0 && r[3] == 1);
    assert(tlbi_calls == tlbi_before + 1);
    fail_tlbi = true;
    r[0] = HV_WINDOWS_N1_TLBI_CALL; r[1] = 0; r[2] = 1; r[3] = 0;
    assert(hv_j804_n1_tlbi_hvc(r) && (long long)r[1] == -3);
    fail_tlbi = false;

    /* N1RLNK on J804 MUST NOT call SMC (n1_power_calls stays 1!) and bounds to 8 relinks */
    for (u64 i = 1; i <= 8; i++) {
        set_reg(0x388028208ULL, 0);
        set_reg(0x1cb0000018ULL, 0);
        r[0] = HV_WINDOWS_N1_RELINK_CALL; r[1] = 0; r[2] = 1; r[3] = 0;
        assert(hv_j804_n1_relink_hvc(r) && r[0] == HV_WINDOWS_N1_RELINK_ACK && r[1] == 0 && r[2] == i && r[3] == 1);
    }
    assert(n1_power_calls == 1); /* NEVER touched SMC after prepare! */
    r[0] = HV_WINDOWS_N1_RELINK_CALL; r[1] = 0; r[2] = 1; r[3] = 0;
    assert(hv_j804_n1_relink_hvc(r) && (long long)r[1] == -4 && r[2] == 8);

    /* Emit descriptor hex for Python validate_n1_descriptor() cross-check */
    printf("DESC:");
    for (unsigned i = 0; i < sizeof(desc); i++)
        printf("%02x", desc[i]);
    printf("\nJ804 N1 SUCCESS OK\n");
    return 0;
}
"""


def _clang():
    cc = shutil.which("clang") or shutil.which("cc")
    if not cc:
        pytest.skip("no host C compiler")
    return cc


def test_hv_borealis_j804_host(tmp_path):
    cc = _clang()
    stubs = tmp_path / "stubs"
    stubs.mkdir()
    for name, text in BOREALIS_STUBS.items():
        (stubs / name).write_text(text)
    for name in ("hv_borealis_j804.c", "hv_borealis_j804.h"):
        shutil.copyfile(REPO / "src/hv/windows" / name, stubs / name)
    harness = tmp_path / "harness.c"
    harness.write_text(BOREALIS_HARNESS)
    exe = tmp_path / "borealis"
    subprocess.run(
        [cc, "-std=gnu11", "-O1", "-g", "-Wall", "-Wextra", "-Werror",
         "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
         "-iquote", str(stubs), str(stubs / "hv_borealis_j804.c"), str(harness), "-o", str(exe)],
        check=True,
    )
    res = subprocess.run([str(exe)], check=True, capture_output=True, text=True)
    assert "BOREALIS J804 OK" in res.stdout


def test_j804_n1_host_and_descriptor(tmp_path):
    cc = _clang()
    stubs = tmp_path / "stubs"
    stubs.mkdir()
    for name, text in N1_STUBS.items():
        (stubs / name).write_text(text)
    for name in ("j804_n1.c", "j804_n1.h", "windows_n1.h"):
        shutil.copyfile(REPO / "src/hv/windows" / name, stubs / name)
    harness = tmp_path / "harness.c"
    harness.write_text(N1_HARNESS)
    exe = tmp_path / "j804_n1"
    subprocess.run(
        [cc, "-std=gnu11", "-O1", "-g", "-Wall", "-Wextra", "-Werror",
         "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
         "-iquote", str(stubs), str(stubs / "j804_n1.c"), str(harness), "-o", str(exe)],
        check=True,
    )
    res_fail = subprocess.run([str(exe), "graceful-fail"], check=True, capture_output=True, text=True)
    assert "J804 N1 GRACEFUL FAIL OK" in res_fail.stdout

    res_ok = subprocess.run([str(exe), "success"], check=True, capture_output=True, text=True)
    assert "J804 N1 SUCCESS OK" in res_ok.stdout
    desc_line = [ln for ln in res_ok.stdout.splitlines() if ln.startswith("DESC:")][0]
    descriptor = bytes.fromhex(desc_line.split(":", 1)[1])

    from aura import windows as w
    receipt = w.validate_n1_descriptor(descriptor)
    assert receipt["profile"] == "j804-v1"
    assert len(receipt["resources"]) == 6
    assert receipt["resources"][0] == {"base": "0x1cb0000000", "length": "0x200000"}
    assert receipt["resources"][1] == {"base": "0x388000000", "length": "0x20000"}
    assert receipt["resources"][4] == {"base": "0x31a00000c", "length": "0x4"}

    # Verify J813 descriptor validation still passes unchanged.
    j813_desc = struct.pack("<IHHIIII4H", 0x4831574e, 1, 128, 7, 0x8142, 0x24, 0x32354776,
                            0x100, 0x101, 0x102, 0)
    for base, size in w.N1_RESOURCES:
        j813_desc += struct.pack("<QQ", base, size)
    assert w.validate_n1_descriptor(j813_desc)["profile"] == "j813-v1"


def test_ordering_and_non_contention_invariants():
    hv_c = (REPO / "src/hv/windows/hv.c").read_text()
    assert hv_c.index("hv_borealis_j804_prepare()") < hv_c.index("hv_t8152_verify(")
    assert "hv_cppc_guest_entered();" in hv_c

    hv_power = (REPO / "src/hv/windows/hv_power.c").read_text()
    assert "smc_init" not in hv_power
    assert "smc_read_key" not in hv_power
    assert "J804_FPWM0_BASE" not in hv_power

    hv_exc = (REPO / "src/hv/windows/hv_exc.c").read_text()
    assert "hv_windows_n1_tlbi_hvc(ctx->regs)" in hv_exc

    run_guest = (REPO / "proxyclient/tools/run_guest.py").read_text()
    assert "'--windows-n1'" in run_guest
    assert "windows_t8152_n1_attach(" in run_guest
