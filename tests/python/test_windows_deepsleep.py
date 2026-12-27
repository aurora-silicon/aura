# SPDX-License-Identifier: MIT
"""Unified M1-M6 Apple Silicon Deep Sleep + S4 Hibernation host test suite.

Covers every failure mode in the unified sleep stack:
  1. SoC descriptor coverage for all 16 M1-M6 chips (T8103..T8152), sleep tiers,
     cluster/CPM power-gate addresses, MCC/SLC geometry, T8132 s2idle AON auto-enable
     words, and S2RAM scaffolding addresses.
  2. hv_sleep_init() MMIO guarding, BIT(31) read-modify-write, and pre-SMP ordering.
  3. AURASLP HVC (QUERY/PREPARE/ENTER_IDLE/RESUME/STATS): packed QUERY layout,
     spinlock serialization, idempotency, SLC ways-off & retained-multicast sequences
     with timeout rollback, ENTER_IDLE guards (prepared/ISR/VI/rendezvous/NV2/T8152),
     M1-M3 CYC_OVRD WFI_MODE=3 vs M4-M5 EL2 WFI with FP/SIMD save/restore, and
     monotonic CNTVCT_EL0 tick accumulation.
  4. hv_standby_ctl() spinlock protection, zero unlocked printf on fast path, and
     tick-interval lowering/restoration on non-slow_primary_tick chips (e.g. T6031)
     without speeding up slow_primary_tick chips (e.g. T8142).
  5. hv_platform.c unified M1-M5 standby_wake & M1-M3 deep_wfi_cap coverage.
  6. PSCI CPU_SUSPEND: M1-M3 StateType==1 deep WFI, lockless hot path (no global
     hv_psci_calls atomic bounce on CPU_SUSPEND), and NV2 ELR re-sync on async exit.
  7. Universal /chosen sleep & hibernation contract across all M-series chips,
     unconditional 512 KiB nvstore_pa reservation under winhib=1, and proxyclient
     --winsleep / --winhib parity with standalone ESP Stage 2.
"""

from pathlib import Path
import re
import subprocess
import sys
from types import SimpleNamespace

import pytest

from host_compiler import host_cc

REPO = Path(__file__).resolve().parents[2]
WIN = REPO / "src/hv/windows"
sys.path.insert(0, str(REPO / "proxyclient"))


def no_comments(text):
    text = re.sub(r"/\*.*?\*/", "", text, flags=re.S)
    return re.sub(r"//[^\n]*", "", text)


def body(text, signature):
    start = text.index("{", text.index(signature))
    depth = 0
    for i in range(start, len(text)):
        depth += {"{": 1, "}": -1}.get(text[i], 0)
        if depth == 0:
            return text[start:i + 1]
    raise AssertionError(f"unterminated body for {signature}")


def caps_rows(text):
    rows = []
    depth = 0
    start = None
    table = text[text.index("{", text.index("hv_soc_caps_table[]")):]
    for i, ch in enumerate(table):
        if ch == "{":
            depth += 1
            if depth == 2:
                start = i
        elif ch == "}":
            if depth == 2:
                rows.append(table[start:i + 1])
            depth -= 1
            if depth == 0:
                break
    return rows


def row_field(row, name):
    m = re.search(rf"\.{name}\s*=\s*([^,]+),", row)
    return m.group(1).strip() if m else None


# ---- 1-3: Compiled C behavioral harness for hv_sleep.c -----------------------------------------

HV_SLEEP_HOST_HARNESS = r"""
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef uint64_t u64;
typedef int64_t s64;

#define BIT(x) (1ULL << (x))
#define GENMASK(h, l) (((~0ULL) - (1ULL << (l)) + 1) & (~0ULL >> (63 - (h))))
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#define ALIGNED(x) __attribute__((aligned(x)))
#define SZ_16K     (16U * 1024U)
#define UNUSED(x) ((void)(x))
#define FIELD_GET(mask, val) (((val) & (mask)) >> __builtin_ctzll(mask))
#define FIELD_PREP(mask, val) (((u64)(val) << __builtin_ctzll(mask)) & (mask))

/* SoC IDs matching src/soc.h */
#define T8103 0x8103
#define T6000 0x6000
#define T6001 0x6001
#define T8112 0x8112
#define T6020 0x6020
#define T6021 0x6021
#define T8122 0x8122
#define T6030 0x6030
#define T6031 0x6031
#define T6034 0x6034
#define T8132 0x8132
#define T6040 0x6040
#define T6041 0x6041
#define T8140 0x8140
#define T8142 0x8142
#define T6050 0x6050
#define T6051 0x6051
#define T8152 0x8152

typedef struct { int locked; int lock_ops; int unlock_ops; } spinlock_t;
#define SPINLOCK_INIT {0, 0, 0}
#define DECLARE_SPINLOCK(n) spinlock_t n = SPINLOCK_INIT
static inline void spin_lock(spinlock_t *l) { assert(!l->locked); l->locked = 1; l->lock_ops++; }
static inline void spin_unlock(spinlock_t *l) { assert(l->locked); l->locked = 0; l->unlock_ops++; }

struct midr_part_features {
    bool apple_sysregs_unlocked;
};

static u32 chip_id = T8142;
static u32 board_id = 0x24;
static struct midr_part_features mock_features = { .apple_sysregs_unlocked = false };
static const struct midr_part_features *cpu_features = &mock_features;

static u64 hv_rendezvous_pending = 0;
static bool mock_standby_wake_supported = true;
static bool mock_nested_el2 = false;
static int mock_pacing_enter_calls = 0;
static int mock_pacing_exit_calls = 0;
static int mock_pacing_active = 0;
static int mock_arm_wfi_wake_calls = 0;
static int mock_deep_wfi_calls = 0;
static int mock_el2_wfi_calls = 0;
static int mock_mcc_enable_cache_calls = 0;
static u64 mock_isr_el1 = 0;
static u64 mock_hcr_el2 = 0;
static u64 mock_cntfrq = 24000000ULL;
static u64 mock_cntvct = 1000000ULL;
static u64 mock_wfi_tick_step = 5000ULL;

#define HCR_VI BIT(7)
#define HCR_VF BIT(6)

struct hv_soc_caps {
    bool supports_standby_wake;
    bool wfi_wipes_state;
};
static struct hv_soc_caps mock_soc_caps = { .supports_standby_wake = true, .wfi_wipes_state = false };
static bool mock_fast_ipi = true;

static const struct hv_soc_caps *hv_soc_caps_get(void) { return &mock_soc_caps; }
static bool hv_fast_ipi(void) { return mock_fast_ipi; }
static bool hv_standby_wake_supported(void) { return mock_standby_wake_supported; }
static bool hv_windows_nested_el2_enabled(void) { return mock_nested_el2; }
static void hv_standby_pacing_enter(u32 client) { UNUSED(client); mock_pacing_enter_calls++; mock_pacing_active = 1; }
static void hv_standby_pacing_exit(u32 client) { UNUSED(client); mock_pacing_exit_calls++; mock_pacing_active = 0; }
static void hv_arm_wfi_wake(void) { mock_arm_wfi_wake_calls++; }
static int mcc_enable_cache(void) { mock_mcc_enable_cache_calls++; return 0; }
static u64 get_ticks(void) { return mock_cntvct; }
static void udelay(u32 us) { mock_cntvct += (u64)us * (mock_cntfrq / 1000000ULL); }

#define HV_STANDBY_CLIENT_SLEEP BIT(1)

/* Mock 32-bit and 64-bit register banks */
struct reg_entry {
    u64 addr;
    u32 val;
    u32 writes;
    u32 reads;
};
struct reg64_entry {
    u64 addr;
    u64 val;
    u32 writes;
    u32 reads;
};
static struct reg_entry regs[512];
static int nregs = 0;
static struct reg64_entry regs64[256];
static int nregs64 = 0;

static bool mock_t8142_flush_timeout = false;
static bool mock_t8142_ways_timeout = false;
static bool mock_mcast_drain_timeout = false;
static u32 mock_mcast_status_on = 0x18c0;
static int mock_mmio_write_order_idx = 0;
static u64 mock_write_log_addr[1024];
static u32 mock_write_log_val[1024];

static void regs_reset(void)
{
    memset(regs, 0, sizeof(regs));
    nregs = 0;
    memset(regs64, 0, sizeof(regs64));
    nregs64 = 0;
    mock_t8142_flush_timeout = false;
    mock_t8142_ways_timeout = false;
    mock_mcast_drain_timeout = false;
    mock_mmio_write_order_idx = 0;
}

static struct reg_entry *reg_find(u64 addr, bool create)
{
    for (int i = 0; i < nregs; i++) {
        if (regs[i].addr == addr)
            return &regs[i];
    }
    if (!create)
        return NULL;
    assert(nregs < 512);
    regs[nregs].addr = addr;
    regs[nregs].val = 0;
    regs[nregs].writes = 0;
    regs[nregs].reads = 0;
    return &regs[nregs++];
}

static struct reg64_entry *reg64_find(u64 addr, bool create)
{
    for (int i = 0; i < nregs64; i++) {
        if (regs64[i].addr == addr)
            return &regs64[i];
    }
    if (!create)
        return NULL;
    assert(nregs64 < 256);
    regs64[nregs64].addr = addr;
    regs64[nregs64].val = 0;
    regs64[nregs64].writes = 0;
    regs64[nregs64].reads = 0;
    return &regs64[nregs64++];
}

static void reg_seed(u64 addr, u32 val)
{
    struct reg_entry *e = reg_find(addr, true);
    e->val = val;
}

static void reg64_seed(u64 addr, u64 val)
{
    struct reg64_entry *e = reg64_find(addr, true);
    e->val = val;
}

static u64 read64(u64 addr)
{
    struct reg64_entry *e = reg64_find(addr, true);
    e->reads++;
    return e->val;
}

static void write64(u64 addr, u64 val)
{
    struct reg64_entry *e = reg64_find(addr, true);
    e->val = val;
    e->writes++;
}

static u32 read32(u64 addr)
{
    struct reg_entry *e = reg_find(addr, true);
    e->reads++;
    return e->val;
}

static void write32(u64 addr, u32 val)
{
    struct reg_entry *e = reg_find(addr, true);
    e->val = val;
    e->writes++;
    if (mock_mmio_write_order_idx < 1024) {
        mock_write_log_addr[mock_mmio_write_order_idx] = addr;
        mock_write_log_val[mock_mmio_write_order_idx] = val;
        mock_mmio_write_order_idx++;
    }
    /* Simulate T8142 MCC flush & ways power transitions */
    if ((addr & 0xffffULL) == 0x2844 && val == 1) {
        if (!mock_t8142_flush_timeout)
            e->val = 0;
    }
    if ((addr & 0xffffULL) == 0x2800) {
        u64 pwr_addr = (addr & ~0xffffULL) | 0x2804ULL;
        u32 ways = val & 0x1fU;
        if (!(ways == 0 && mock_t8142_ways_timeout)) {
            reg_seed(pwr_addr, (ways << 24) | (ways << 8));
        }
    }
    /* Simulate retained multicast SLC enable/disable */
    if ((addr & 0xffffffULL) == 0x1c1c00ULL) {
        u64 amcc = addr & ~0xffffffULL;
        for (int p = 0; p < 4; p++) {
            u64 pbase = amcc + (u64)p * 0x40000ULL;
            struct reg_entry *ce = reg_find(pbase + 0x1c00ULL, false);
            struct reg_entry *se = reg_find(pbase + 0x1c04ULL, false);
            if (!ce || !se)
                continue;
            if (val == 0) {
                if (!mock_mcast_drain_timeout) {
                    ce->val = 0;
                    se->val = 0;
                }
            } else if (val == 1) {
                ce->val = 1;
                se->val = mock_mcast_status_on;
            }
        }
    }
    /* Simulate PMGR PS / PS1 / AON register ACTUAL tracking TARGET */
    u64 hi = addr & 0xffff0000ULL;
    if (hi == 0x88280000ULL || hi == 0x80700000ULL || hi == 0x92280000ULL ||
        hi == 0x92800000ULL || hi == 0xa0280000ULL) {
        u32 target = val & 0xfU;
        e->val = (val & ~0xf0U) | (target << 4);
    }
}

#define sysop(x) do { (void)(x); } while (0)

enum { REG_ISR_EL1 = 1, REG_HCR_EL2 = 2, REG_CNTFRQ_EL0 = 3, REG_CNTVCT_EL0 = 4 };
#define ISR_EL1 REG_ISR_EL1
#define HCR_EL2 REG_HCR_EL2
#define CNTFRQ_EL0 REG_CNTFRQ_EL0
#define CNTVCT_EL0 REG_CNTVCT_EL0

static u64 mrs_mock(int r)
{
    switch (r) {
        case REG_ISR_EL1: return mock_isr_el1;
        case REG_HCR_EL2: return mock_hcr_el2;
        case REG_CNTFRQ_EL0: return mock_cntfrq;
        case REG_CNTVCT_EL0: return mock_cntvct;
        default: assert(0); return 0;
    }
}
#define mrs(r) mrs_mock(r)

#define HV_SLEEP_HOST_TEST 1

static void hv_sleep_host_deep_wfi_hook(void)
{
    assert(cpu_features->apple_sysregs_unlocked);
    hv_arm_wfi_wake();
    mock_deep_wfi_calls++;
    mock_cntvct += mock_wfi_tick_step;
}

static void hv_sleep_host_el2_wfi_hook(void)
{
    assert(!cpu_features->apple_sysregs_unlocked);
    assert(chip_id != T8152);
    hv_arm_wfi_wake();
    mock_el2_wfi_calls++;
    mock_cntvct += mock_wfi_tick_step;
}

#include "hv_sleep.c"

static void reset_sleep_runtime(void)
{
    hv_sleep_reset_for_test();
    regs_reset();
    hv_rendezvous_pending = 0;
    mock_standby_wake_supported = true;
    mock_soc_caps.supports_standby_wake = true;
    mock_fast_ipi = true;
    mock_nested_el2 = false;
    mock_pacing_enter_calls = 0;
    mock_pacing_exit_calls = 0;
    mock_pacing_active = 0;
    mock_arm_wfi_wake_calls = 0;
    mock_deep_wfi_calls = 0;
    mock_el2_wfi_calls = 0;
    mock_mcc_enable_cache_calls = 0;
    mock_isr_el1 = 0;
    mock_hcr_el2 = 0;
    mock_cntvct = 1000000ULL;
}

int main(void)
{
    /* 1. Verify all 16 M1-M6 SoC descriptors exist with expected tiers & addresses */
    static const u32 all_chips[] = {
        T8103, T6000, T6001, T8112, T6020, T6021,
        T8122, T6030, T6031, T6034, T8132, T6040, T6041,
        T8140, T8142, T6050, T6051, T8152,
    };
    for (size_t i = 0; i < ARRAY_SIZE(all_chips); i++) {
        const struct hv_sleep_soc_desc *d = hv_sleep_soc_desc_lookup(all_chips[i]);
        assert(d != NULL);
        assert(d->chip_id == all_chips[i]);
        assert(d->name != NULL && d->name[0] != '\0');
        assert(d->ps_pa != 0);
        assert(d->ps_aon_pa != 0);
    }
    assert(hv_sleep_soc_desc_lookup(0xdead) == NULL);

    /* Tier checks */
    assert(hv_sleep_soc_desc_lookup(T8103)->sleep_arch == HV_SLEEP_ARCH_CYC_OVRD);
    assert(hv_sleep_soc_desc_lookup(T8112)->sleep_arch == HV_SLEEP_ARCH_CYC_OVRD);
    assert(hv_sleep_soc_desc_lookup(T6021)->sleep_arch == HV_SLEEP_ARCH_CYC_OVRD);
    assert(hv_sleep_soc_desc_lookup(T8122)->sleep_arch == HV_SLEEP_ARCH_CYC_DEEP_EL1);
    assert(hv_sleep_soc_desc_lookup(T6031)->sleep_arch == HV_SLEEP_ARCH_CYC_DEEP_EL1);
    assert(hv_sleep_soc_desc_lookup(T8132)->sleep_arch == HV_SLEEP_ARCH_DEEP_EL2);
    assert(hv_sleep_soc_desc_lookup(T8140)->sleep_arch == HV_SLEEP_ARCH_DEEP_EL2);
    assert(hv_sleep_soc_desc_lookup(T6041)->sleep_arch == HV_SLEEP_ARCH_DEEP_EL2);
    assert(hv_sleep_soc_desc_lookup(T8142)->sleep_arch == HV_SLEEP_ARCH_M5_C1_6_EL2);
    assert(hv_sleep_soc_desc_lookup(T6050)->sleep_arch == HV_SLEEP_ARCH_M5_C1_6_EL2);
    assert(hv_sleep_soc_desc_lookup(T6051)->sleep_arch == HV_SLEEP_ARCH_M5_C1_6_EL2);
    assert(hv_sleep_soc_desc_lookup(T8152)->sleep_arch == HV_SLEEP_ARCH_M5_C1_6_EL2);

    /* Cluster pwrgate exact addresses */
    const struct hv_sleep_soc_desc *d8142 = hv_sleep_soc_desc_lookup(T8142);
    assert(d8142->cluster_pwrgate_count == 2);
    assert(d8142->cluster_pwrgate_addrs[0] == 0x380724000ULL);
    assert(d8142->cluster_pwrgate_addrs[1] == 0x380724060ULL);
    assert(d8142->cpm_pwrgate_count == 2);
    assert(d8142->cpm_pwrgate_addrs[0] == 0x3807240a0ULL);
    assert(d8142->cpm_pwrgate_addrs[1] == 0x3807240a8ULL);
    assert(d8142->slc_mode == HV_SLC_WAYS_OFF);
    assert(d8142->slc_base == 0x220000000ULL);
    assert(d8142->slc_planes_per_amcc == 4 && d8142->slc_plane_stride == 0x40000ULL);

    const struct hv_sleep_soc_desc *d8132 = hv_sleep_soc_desc_lookup(T8132);
    assert(d8132->cluster_pwrgate_count == 2 && d8132->cluster_pwrgate_addrs[0] == 0x380724000ULL);
    assert(d8132->cluster_pwrgate_addrs[1] == 0x380724060ULL);
    assert(d8132->cpm_pwrgate_count == 2 && d8132->cpm_pwrgate_addrs[0] == 0x3807240a0ULL);
    assert(d8132->s2idle_aon_auto_count == 7);
    assert(d8132->slc_mode == HV_SLC_RETAINED_MCAST && d8132->slc_amcc_count == 2 &&
           d8132->slc_planes_per_amcc == 2 && d8132->slc_status_on == 0x2100);

    const struct hv_sleep_soc_desc *d8140 = hv_sleep_soc_desc_lookup(T8140);
    assert(d8140->cluster_pwrgate_count == 2 && d8140->cluster_pwrgate_addrs[0] == 0x300724000ULL &&
           d8140->cluster_pwrgate_addrs[1] == 0x300724040ULL);

    const struct hv_sleep_soc_desc *d6041 = hv_sleep_soc_desc_lookup(T6041);
    assert(d6041->cluster_pwrgate_count == 2 && d6041->cluster_pwrgate_addrs[0] == 0x50282c000ULL &&
           d6041->cluster_pwrgate_addrs[1] == 0x50282c040ULL);

    const struct hv_sleep_soc_desc *d6050 = hv_sleep_soc_desc_lookup(T6050);
    assert(d6050->cluster_pwrgate_count == 2 && d6050->cluster_pwrgate_addrs[0] == 0x28062c000ULL &&
           d6050->cluster_pwrgate_addrs[1] == 0x28062c0c0ULL);

    const struct hv_sleep_soc_desc *d8152 = hv_sleep_soc_desc_lookup(T8152);
    assert(d8152->cluster_pwrgate_count == 2 && d8152->cluster_pwrgate_addrs[0] == 0x300724000ULL &&
           d8152->cluster_pwrgate_addrs[1] == 0x300724060ULL);

    const struct hv_sleep_soc_desc *d6031 = hv_sleep_soc_desc_lookup(T6031);
    assert(d6031->cluster_pwrgate_count == 2 && d6031->cluster_pwrgate_addrs[0] == 0x292828000ULL &&
           d6031->cluster_pwrgate_addrs[1] == 0x292828040ULL);
    assert(HV_SLEEP_MAX_CPM_GATES == 4);
    assert(d6031->cpm_pwrgate_count == 3 && d6031->cpm_pwrgate_addrs[0] == 0x292828100ULL &&
           d6031->cpm_pwrgate_addrs[1] == 0x292828108ULL &&
           d6031->cpm_pwrgate_addrs[2] == 0x292828110ULL);
    assert(d6031->slc_mode == HV_SLC_RETAINED_MCAST && d6031->slc_amcc_count == 8 &&
           d6031->slc_amcc_stride == 0x2000000ULL && d6031->slc_planes_per_amcc == 4 &&
           d6031->slc_plane_stride == 0x40000ULL && d6031->slc_status_on == 0x18c0);
    assert(d6031->dcs_base == 0x220200000ULL && d6031->dcs_amcc_count == 8 &&
           d6031->dcs_ch_per_amcc == 4 && d6031->dcs_reg_off == 0x20);
    assert(d6031->ps1_pa == 0x292800000ULL && d6031->s2idle_aon_auto_count == 12);
    assert(d8142->dcs_base == 0x221000000ULL && d8142->dcs_amcc_count == 1 &&
           d8142->dcs_ch_per_amcc == 8 && d8142->dcs_reg_off == 0x24);
    assert(d8142->s2idle_aon_auto_count == 6);
    /* Verify T8142 strictly excludes no_ps AON words and live-S0 AON/USB domains */
    for (u8 i = 0; i < d8142->s2idle_aon_auto_count; i++)
        assert(d8142->s2idle_aon_auto[i] != 0x0 && d8142->s2idle_aon_auto[i] != 0x80 &&
               d8142->s2idle_aon_auto[i] != 0x88 && d8142->s2idle_aon_auto[i] != 0x98 &&
               d8142->s2idle_aon_auto[i] != 0xa0 && d8142->s2idle_aon_auto[i] != 0xb0 &&
               d8142->s2idle_aon_auto[i] != 0xb8 && d8142->s2idle_aon_auto[i] != 0xc0 &&
               d8142->s2idle_aon_auto[i] != 0xc8 && d8142->s2idle_aon_auto[i] != 0xd0 &&
               d8142->s2idle_aon_auto[i] != 0xd8 && d8142->s2idle_aon_auto[i] != 0xe0);

    const struct hv_sleep_soc_desc *d6030 = hv_sleep_soc_desc_lookup(T6030);
    assert(d6030->cluster_pwrgate_count == 2 && d6030->cluster_pwrgate_addrs[0] == 0x350724000ULL &&
           d6030->cluster_pwrgate_addrs[1] == 0x350724060ULL);
    assert(d6030->cpm_pwrgate_count == 2 && d6030->cpm_pwrgate_addrs[0] == 0x3507240c0ULL &&
           d6030->cpm_pwrgate_addrs[1] == 0x3507240c8ULL);
    assert(d6030->slc_mode == HV_SLC_RETAINED_MCAST && d6030->slc_amcc_count == 2 &&
           d6030->slc_planes_per_amcc == 3 && d6030->slc_status_on == 0x2100);
    assert(d6030->dcs_base == 0x220400000ULL && d6030->dcs_amcc_count == 2 &&
           d6030->dcs_ch_per_amcc == 6 && d6030->dcs_reg_off == 0x18);
    assert(d6030->s2idle_aon_auto_count == 6);
    for (u8 i = 0; i < d6030->s2idle_aon_auto_count; i++)
        assert(d6030->s2idle_aon_auto[i] != 0x0 && d6030->s2idle_aon_auto[i] != 0x88 &&
               d6030->s2idle_aon_auto[i] != 0x90 && d6030->s2idle_aon_auto[i] != 0xa0 &&
               d6030->s2idle_aon_auto[i] != 0xa8 && d6030->s2idle_aon_auto[i] != 0xb0 &&
               d6030->s2idle_aon_auto[i] < 0xb8);

    const struct hv_sleep_soc_desc *d8122 = hv_sleep_soc_desc_lookup(T8122);
    assert(d8122->slc_mode == HV_SLC_RETAINED_MCAST && d8122->slc_amcc_count == 2 &&
           d8122->slc_planes_per_amcc == 2 && d8122->slc_status_on == 0x2100);

    /* M1 (T8103) has neither cluster pwrgate nor retained-mcast SLC */
    reset_sleep_runtime();
    chip_id = T8103;
    hv_sleep_init();
    assert(((hv_sleep_ctl(HV_SLEEP_CTL_QUERY) >> 1) & 1ULL) == 0);
    assert(mock_mcc_enable_cache_calls == 0);

    /* 2. Test T8142 full lifecycle: init -> QUERY -> PREPARE (idempotent) -> ENTER_IDLE -> STATS -> RESUME */
    reset_sleep_runtime();
    chip_id = T8142;
    mock_features.apple_sysregs_unlocked = false;
    reg_seed(0x380724000ULL, 0x80000005U);
    reg_seed(0x380724060ULL, 0x00000007U); /* P0 left clear by iBoot */
    reg_seed(0x3807240a0ULL, 0x00000011U);
    reg_seed(0x3807240a8ULL, 0x00000022U);
    for (int p = 0; p < 4; p++) {
        u64 base = 0x220000000ULL + (u64)p * 0x40000ULL;
        reg_seed(base + 0x2800ULL, 16);
        reg_seed(base + 0x2804ULL, (16U << 24) | (16U << 8));
        reg_seed(base + 0x82cULL, 0);
        reg_seed(base + 0x2844ULL, 0);
    }

    hv_sleep_init();
    assert(read32(0x380724000ULL) == 0x80000005U);
    assert(read32(0x380724060ULL) == 0x80000007U);
    assert(mock_mcc_enable_cache_calls == 0); /* T8142 uses HV_SLC_WAYS_OFF; iBoot enables ways */

    /* Before PREPARE, ENTER_IDLE must refuse */
    assert(hv_sleep_ctl(HV_SLEEP_CTL_ENTER_IDLE) == 0);
    assert(mock_el2_wfi_calls == 0);

    u64 q0 = hv_sleep_ctl(HV_SLEEP_CTL_QUERY);
    assert((q0 & 1ULL) == 0);                     /* prepared == 0 */
    assert(((q0 >> 1) & 1ULL) == 1);              /* cluster_pwrgate_applied == 1 */
    assert(((q0 >> 2) & 1ULL) == 0);              /* cpm_gate_active == 0 */
    assert(((q0 >> 3) & 1ULL) == 1);              /* slc_supported == 1 */
    assert(((q0 >> 4) & 0xfULL) == HV_SLEEP_ARCH_M5_C1_6_EL2);
    assert(((q0 >> 8) & 0xffffffULL) == 0);       /* deep_entries == 0 */
    assert(((q0 >> 32) & 0xffffffULL) == 0);      /* slc_off_cycles == 0 */
    assert(((q0 >> 56) & 0xffULL) == 0);          /* prepare_entries == 0 */

    assert(hv_sleep_ctl(HV_SLEEP_CTL_PREPARE) == 1);
    assert(mock_pacing_enter_calls == 1 && mock_pacing_active == 1);
    assert(read32(0x3807240a0ULL) == 0x80000011U);
    assert(read32(0x3807240a8ULL) == 0x80000022U);
    for (int p = 0; p < 4; p++) {
        u64 base = 0x220000000ULL + (u64)p * 0x40000ULL;
        assert(read32(base + 0x82cULL) == 1);
        assert(read32(base + 0x2800ULL) == 0);
        assert(read32(base + 0x2804ULL) == 0);
    }

    /* Idempotent second PREPARE must NOT bump counters or overwrite saved values */
    assert(hv_sleep_ctl(HV_SLEEP_CTL_PREPARE) == 1);
    assert(mock_pacing_enter_calls == 1);

    /* ENTER_IDLE guards */
    mock_isr_el1 = 1;
    assert(hv_sleep_ctl(HV_SLEEP_CTL_ENTER_IDLE) == 0);
    mock_isr_el1 = 0;
    hv_rendezvous_pending = 1;
    assert(hv_sleep_ctl(HV_SLEEP_CTL_ENTER_IDLE) == 0);
    hv_rendezvous_pending = 0;
    mock_hcr_el2 = HCR_VI;
    assert(hv_sleep_ctl(HV_SLEEP_CTL_ENTER_IDLE) == 0);
    mock_hcr_el2 = 0;

    /* Real ENTER_IDLE on M5 (EL2 WFI, not CYC_OVRD) */
    assert(hv_sleep_ctl(HV_SLEEP_CTL_ENTER_IDLE) == 1);
    assert(hv_sleep_ctl(HV_SLEEP_CTL_ENTER_IDLE) == 1);
    assert(mock_el2_wfi_calls == 2 && mock_deep_wfi_calls == 0);
    assert(mock_arm_wfi_wake_calls == 2);
    assert(hv_sleep_ctl(HV_SLEEP_CTL_STATS) == 2 * mock_wfi_tick_step);

    u64 q1 = hv_sleep_ctl(HV_SLEEP_CTL_QUERY);
    assert((q1 & 1ULL) == 1);
    assert(((q1 >> 2) & 1ULL) == 1);
    assert(((q1 >> 8) & 0xffffffULL) == 2);
    assert(((q1 >> 32) & 0xffffffULL) == 1);
    assert(((q1 >> 56) & 0xffULL) == 1);

    /* RESUME restores SLC ways, alloc_dis, CPM gates, and pacing */
    assert(hv_sleep_ctl(HV_SLEEP_CTL_RESUME) == 1);
    assert(mock_pacing_exit_calls == 1 && mock_pacing_active == 0);
    assert(read32(0x3807240a0ULL) == 0x00000011U);
    assert(read32(0x3807240a8ULL) == 0x00000022U);
    for (int p = 0; p < 4; p++) {
        u64 base = 0x220000000ULL + (u64)p * 0x40000ULL;
        assert(read32(base + 0x2800ULL) == 16);
        assert(read32(base + 0x2804ULL) == ((16U << 24) | (16U << 8)));
        assert(read32(base + 0x82cULL) == 0);
    }
    /* Idempotent second RESUME */
    assert(hv_sleep_ctl(HV_SLEEP_CTL_RESUME) == 1);
    assert(mock_pacing_exit_calls == 1);

    /* 3. T8142 SLC timeout rollback must NOT hang and must restore ways & alloc_dis */
    reset_sleep_runtime();
    chip_id = T8142;
    mock_features.apple_sysregs_unlocked = false;
    for (int p = 0; p < 4; p++) {
        u64 base = 0x220000000ULL + (u64)p * 0x40000ULL;
        reg_seed(base + 0x2800ULL, 12);
        reg_seed(base + 0x2804ULL, (12U << 24) | (12U << 8));
        reg_seed(base + 0x82cULL, 0);
    }
    mock_t8142_ways_timeout = true;
    assert(hv_sleep_ctl(HV_SLEEP_CTL_PREPARE) == 1);
    assert(((hv_sleep_ctl(HV_SLEEP_CTL_QUERY) >> 32) & 0xffffffULL) == 0);
    for (int p = 0; p < 4; p++) {
        u64 base = 0x220000000ULL + (u64)p * 0x40000ULL;
        assert(read32(base + 0x2800ULL) == 12);
        assert(read32(base + 0x82cULL) == 0);
    }
    assert(hv_sleep_ctl(HV_SLEEP_CTL_RESUME) == 1);

    /* 4. T6031 (M3 Max): pwrgate + boot SLC enable + retained multicast SLC (8 AMCCs x 4 planes, status_on=0x18c0) + CYC_OVRD WFI */
    reset_sleep_runtime();
    chip_id = T6031;
    mock_features.apple_sysregs_unlocked = true;
    mock_mcast_status_on = 0x18c0;
    reg_seed(0x292828000ULL, 0x00000000U);
    reg_seed(0x292828040ULL, 0x00000000U);
    for (int a = 0; a < 8; a++) {
        u64 amcc = 0x220000000ULL + (u64)a * 0x2000000ULL;
        for (int p = 0; p < 4; p++) {
            u64 pl = amcc + (u64)p * 0x40000ULL;
            /* Verify mcast-off relies on status register (0x1c04) even if per-plane ctrl (0x1c00) is 0 */
            reg_seed(pl + 0x1c00ULL, 0);
            reg_seed(pl + 0x1c04ULL, 0x18c0);
        }
    }
    hv_sleep_init();
    assert(read32(0x292828000ULL) == 0x80000000U);
    assert(read32(0x292828040ULL) == 0x80000000U);
    assert(((hv_sleep_ctl(HV_SLEEP_CTL_QUERY) >> 1) & 1ULL) == 1);
    assert(mock_mcc_enable_cache_calls == 1);
    assert(hv_sleep_ctl(HV_SLEEP_CTL_PREPARE) == 1);
    assert(((hv_sleep_ctl(HV_SLEEP_CTL_QUERY) >> 32) & 0xffffffULL) == 1);
    for (int a = 0; a < 8; a++) {
        u64 amcc = 0x220000000ULL + (u64)a * 0x2000000ULL;
        assert(read32(amcc + 0x1c1c00ULL) == 0);
        for (int p = 0; p < 4; p++)
            assert(read32(amcc + (u64)p * 0x40000ULL + 0x1c04ULL) == 0);
    }
    assert(hv_sleep_ctl(HV_SLEEP_CTL_ENTER_IDLE) == 1);
    assert(mock_deep_wfi_calls == 1 && mock_el2_wfi_calls == 0);
    assert(hv_sleep_ctl(HV_SLEEP_CTL_RESUME) == 1);
    for (int a = 0; a < 8; a++) {
        u64 amcc = 0x220000000ULL + (u64)a * 0x2000000ULL;
        assert(read32(amcc + 0x1c1c00ULL) == 1);
        for (int p = 0; p < 4; p++)
            assert((read32(amcc + (u64)p * 0x40000ULL + 0x1c04ULL) & 0x3ff0U) == 0x18c0);
    }

    /* 5. T6031 multicast timeout rollback */
    reset_sleep_runtime();
    chip_id = T6031;
    mock_features.apple_sysregs_unlocked = true;
    mock_mcast_status_on = 0x18c0;
    for (int a = 0; a < 8; a++) {
        u64 amcc = 0x220000000ULL + (u64)a * 0x2000000ULL;
        for (int p = 0; p < 4; p++) {
            u64 pl = amcc + (u64)p * 0x40000ULL;
            reg_seed(pl + 0x1c00ULL, 1);
            reg_seed(pl + 0x1c04ULL, 0x18c0);
        }
    }
    mock_mcast_drain_timeout = true;
    assert(hv_sleep_ctl(HV_SLEEP_CTL_PREPARE) == 1);
    assert(((hv_sleep_ctl(HV_SLEEP_CTL_QUERY) >> 32) & 0xffffffULL) == 0);
    assert(read32(0x220000000ULL + 0x1c1c00ULL) == 1);
    assert(hv_sleep_ctl(HV_SLEEP_CTL_RESUME) == 1);

    /* 6. T8132: AON auto-enable + CPM gates + 2x2 retained SLC */
    reset_sleep_runtime();
    chip_id = T8132;
    mock_features.apple_sysregs_unlocked = false;
    mock_mcast_status_on = 0x2100;
    static const u32 t8132_aon[] = {0x0, 0x58, 0x60, 0x68, 0x70, 0xa0, 0xa8};
    for (size_t i = 0; i < ARRAY_SIZE(t8132_aon); i++)
        reg_seed(0x388280000ULL + t8132_aon[i], (4U << 24) | 0xffU); /* AUTO_STATE=4, AUTO_ENABLE=0 */
    for (int a = 0; a < 2; a++) {
        u64 amcc = 0x220000000ULL + (u64)a * 0x2000000ULL;
        for (int p = 0; p < 2; p++) {
            u64 pl = amcc + (u64)p * 0x40000ULL;
            reg_seed(pl + 0x1c00ULL, 1);
            reg_seed(pl + 0x1c04ULL, 0x2100);
        }
    }
    assert(hv_sleep_ctl(HV_SLEEP_CTL_PREPARE) == 1);
    for (size_t i = 0; i < ARRAY_SIZE(t8132_aon); i++)
        assert(read32(0x388280000ULL + t8132_aon[i]) & BIT(28));
    assert(((hv_sleep_ctl(HV_SLEEP_CTL_QUERY) >> 32) & 0xffffffULL) == 1);
    assert(hv_sleep_ctl(HV_SLEEP_CTL_RESUME) == 1);
    for (size_t i = 0; i < ARRAY_SIZE(t8132_aon); i++)
        assert(!(read32(0x388280000ULL + t8132_aon[i]) & BIT(28)));

    /* 7. T8152: PREPARE and ENTER_IDLE refused, RESUME still returns 1 */
    reset_sleep_runtime();
    chip_id = T8152;
    mock_features.apple_sysregs_unlocked = false;
    mock_standby_wake_supported = false;
    mock_soc_caps.supports_standby_wake = false;
    assert(hv_sleep_ctl(HV_SLEEP_CTL_PREPARE) == 0);
    assert(hv_sleep_ctl(HV_SLEEP_CTL_ENTER_IDLE) == 0);
    assert(hv_sleep_ctl(HV_SLEEP_CTL_RESUME) == 1);

    /* 8. T6031 under nested_el2=true (Hyper-V/VBS): CPM boot init + 3-cluster CPM gates + DCS PG +
     * PMGR boot_auto (incl NUB_SRAM MIN_STATE=0) + CYC_OVRD WFI_MODE=3 + hv_sleep_idle_standby() */
    reset_sleep_runtime();
    chip_id = T6031;
    mock_features.apple_sysregs_unlocked = true;
    mock_nested_el2 = true;
    mock_mcast_status_on = 0x18c0;
    for (int c = 0; c < 3; c++) {
        u64 base = t6031_cpm_bases[c];
        reg64_seed(base + T6031_CPM_B63_0, 0x11ULL);
        reg64_seed(base + T6031_CPM_B63_1, 0x22ULL);
        reg64_seed(base + T6031_CPM_B63_2, 0x33ULL);
        reg64_seed(base + T6031_CPM_B63_3, 0x44ULL);
    }
    reg_seed(0x292828100ULL, 0x00000001U);
    reg_seed(0x292828108ULL, 0x00000002U);
    reg_seed(0x292828110ULL, 0x00000003U);
    for (int a = 0; a < 8; a++) {
        u64 amcc = 0x220000000ULL + (u64)a * 0x2000000ULL;
        for (int p = 0; p < 4; p++) {
            u64 pl = amcc + (u64)p * 0x40000ULL;
            reg_seed(pl + 0x1c00ULL, 1);
            reg_seed(pl + 0x1c04ULL, 0x18c0);
            reg_seed(amcc + 0x200000ULL + (u64)p * 0x200000ULL + 0x20ULL, 0x070a0100U);
        }
    }
    reg_seed(0x292280278ULL, 0x000000ffU); /* SPI_P ON without AUTO_ENABLE */
    reg_seed(0x292280108ULL, 0x000000ffU); /* APCIE_GP (must NOT be auto-gated live) */
    reg_seed(0x292280110ULL, 0x000000ffU); /* APCIE_GE (must NOT be auto-gated live) */
    reg_seed(0x292280118ULL, 0x000000ffU); /* APCIE_ST (must NOT be auto-gated live) */
    reg_seed(0x292800100ULL, 0x000000ffU); /* AIC (PS1) ON without AUTO_ENABLE */
    reg_seed(0x292800120ULL, 0x000000ffU); /* SOC_DPE (must NOT be auto-gated live) */
    reg_seed(0x292800128ULL, 0x000000ffU); /* PMS_C1PPT (must NOT be auto-gated live) */
    reg_seed(0x292800550ULL, 0x000000ffU); /* PMP (must NOT be auto-gated live) */
    reg_seed(0x292800560ULL, 0x000000ffU); /* PMS_SRAM (must NOT be auto-gated live) */
    reg_seed(0x2a0280120ULL, 0x0f0f00ffU); /* NUB_SRAM (must NOT be auto-gated live) */
    reg_seed(0x29020c000ULL, 0x00006606U); /* perf-soc SoC: hi=6, actual=6, lo=6 */
    reg_seed(0x29020c400ULL, 0x00009909U); /* perf-soc DCS: hi=9, actual=9, lo=9 */
    reg_seed(0x292280218ULL, 0x000000ffU); /* FPWM0 ON (must NOT be force-lowered live) */
    reg_seed(0x292800428ULL, 0x000000ffU); /* SCODEC ON (must NOT be force-lowered live) */

    hv_sleep_init();
    for (int c = 0; c < 3; c++) {
        u64 base = t6031_cpm_bases[c];
        assert(read64(base + T6031_CPM_CTL) == T6031_CPM_CTL_DEFAULT);
        assert(read64(base + T6031_CPM_ENA) == 1ULL);
        assert(read64(base + T6031_CPM_B63_0) == (0x11ULL | T6031_CPM_B63));
        assert(read64(base + T6031_CPM_TABLE) == 0x8a0fULL);
        assert(read64(base + T6031_CPM_CFG + 8ULL * 6) == 0x6665ULL);
        assert(read64(base + T6031_CPM_CFG) == T6031_CPM_CFG_ON);
    }
    for (int a = 0; a < 8; a++) {
        u64 amcc = 0x220000000ULL + (u64)a * 0x2000000ULL;
        for (int ch = 0; ch < 4; ch++)
            assert(read32(amcc + 0x200000ULL + (u64)ch * 0x200000ULL + 0x20ULL) == 0x070a1100U);
    }
    assert(read32(0x292280278ULL) & BIT(28));
    assert(read32(0x292800100ULL) & BIT(28));
    /* Live-S0 PCIe/PMP/PMS/NUB_SRAM domains stay untouched by boot_auto */
    assert(reg_find(0x292280108ULL, false)->writes == 0);
    assert(reg_find(0x292280110ULL, false)->writes == 0);
    assert(reg_find(0x292280118ULL, false)->writes == 0);
    assert(reg_find(0x292800120ULL, false)->writes == 0);
    assert(reg_find(0x292800128ULL, false)->writes == 0);
    assert(reg_find(0x292800550ULL, false)->writes == 0);
    assert(reg_find(0x292800560ULL, false)->writes == 0);
    assert(reg_find(0x2a0280120ULL, false)->writes == 0);

    assert(hv_sleep_supported());
    assert(hv_sleep_ctl(HV_SLEEP_CTL_PREPARE) == 1);
    assert(hv_sleep_is_prepared());
    assert(read32(0x292828100ULL) == 0x80000001U);
    assert(read32(0x292828108ULL) == 0x80000002U);
    assert(read32(0x292828110ULL) == 0x80000003U);
    /* Active PMGR domains and PMP-owned perf-soc/DCS stay untouched in live-S0 prepare */
    assert(reg_find(0x292280218ULL, false)->writes == 0);
    assert(reg_find(0x292800428ULL, false)->writes == 0);
    assert(reg_find(0x29020c000ULL, false)->writes == 0);
    assert(reg_find(0x29020c400ULL, false)->writes == 0);
    assert(((hv_sleep_ctl(HV_SLEEP_CTL_QUERY) >> 32) & 0xffffffULL) == 1);
    /* Under nested_el2=true on T6031, ENTER_IDLE and standby idle BOTH enter WFI_MODE=3! */
    assert(hv_sleep_ctl(HV_SLEEP_CTL_ENTER_IDLE) == 1);
    hv_sleep_idle_standby();
    assert(mock_deep_wfi_calls == 2 && mock_el2_wfi_calls == 0);
    assert(hv_sleep_wfi3_entries == 1);
    assert(hv_sleep_ctl(HV_SLEEP_CTL_RESUME) == 1);
    assert(!hv_sleep_is_prepared());
    assert(read32(0x292828100ULL) == 0x00000001U);
    assert(read32(0x292828108ULL) == 0x00000002U);
    assert(read32(0x292828110ULL) == 0x00000003U);
    /* PMP-owned perf-soc/DCS stay untouched across resume too */
    assert(reg_find(0x29020c000ULL, false)->writes == 0);
    assert(reg_find(0x29020c400ULL, false)->writes == 0);
    assert(read32(0x220000000ULL + 0x1c1c00ULL) == 1);

    /* 8b. T6030 (M3 Pro / J514s): 2-cluster CPM boot init, 12-ch DCS BIT(12), PMGR boot_auto,
     * CPM power-gating, s2idle_aon_auto, and WFI_MODE=3 under nested EL2 */
    reset_sleep_runtime();
    chip_id = T6030;
    mock_features.apple_sysregs_unlocked = true;
    mock_nested_el2 = true;
    mock_mcast_status_on = 0x2100;
    reg_seed(0x350724000ULL, 0x00000001U);
    reg_seed(0x350724060ULL, 0x00000002U);
    reg_seed(0x3507240c0ULL, 0x00000001U);
    reg_seed(0x3507240c8ULL, 0x00000002U);
    for (int c = 0; c < 2; c++) {
        u64 base = t6031_cpm_bases[c];
        reg64_seed(base + T6031_CPM_CTL, 0xa800000000000000ULL);
        reg64_seed(base + T6031_CPM_B63_0, 0x11ULL);
        reg64_seed(base + T6031_CPM_B63_1, 0x22ULL);
        reg64_seed(base + T6031_CPM_B63_2, 0x33ULL);
        reg64_seed(base + T6031_CPM_B63_3, 0x44ULL);
    }
    for (int a = 0; a < 2; a++) {
        u64 amcc = 0x220000000ULL + (u64)a * 0x2000000ULL;
        for (int p = 0; p < 3; p++) {
            reg_seed(amcc + (u64)p * 0x40000ULL + 0x1c00ULL, 1);
            reg_seed(amcc + (u64)p * 0x40000ULL + 0x1c04ULL, 0x2100);
        }
        reg_seed(amcc + 0x1c1c00ULL, 1);
        for (int ch = 0; ch < 6; ch++)
            reg_seed(amcc + 0x400000ULL + (u64)ch * 0x200000ULL + 0x18ULL, 0x070a0100U);
    }
    reg_seed(0x350700110ULL, 0x000000ffU); /* AIC ON (safe passive boot_auto) */
    reg_seed(0x350700238ULL, 0x000000ffU); /* SPI_P ON (safe passive boot_auto) */
    reg_seed(0x350700170ULL, 0x000000ffU); /* SOC_DPE (must NOT be auto-gated live) */
    reg_seed(0x3507004c8ULL, 0x000000ffU); /* PMP (must NOT be auto-gated live) */
    reg_seed(0x3507004d0ULL, 0x000000ffU); /* PMS_SRAM (must NOT be auto-gated live) */
    reg_seed(0x350700500ULL, 0x000000ffU); /* APCIE_GP (must NOT be auto-gated live) */
    reg_seed(0x350700510ULL, 0x000000ffU); /* ANS (must NOT be auto-gated live) */
    reg_seed(0x350700568ULL, 0x000000ffU); /* APCIE_ST (must NOT be auto-gated live) */
    reg_seed(0x364280058ULL, 0x0f0f00ffU); /* NUB_SPMI0 (safe AON boot_auto) */
    reg_seed(0x3642800a8ULL, 0x0f0f00ffU); /* NUB_SRAM (must NOT be auto-gated live) */
    reg_seed(0x3642800d8ULL, 0x0f0f00ffU); /* ATC0_USB (must NOT be auto-gated live) */

    hv_sleep_init();
    for (int c = 0; c < 2; c++) {
        u64 base = t6031_cpm_bases[c];
        assert(read64(base + T6031_CPM_CTL) == T6031_CPM_CTL_DEFAULT);
        assert(read64(base + T6031_CPM_ENA) == 1ULL);
        assert(read64(base + T6031_CPM_B63_0) == (0x11ULL | T6031_CPM_B63));
        assert(read64(base + T6031_CPM_TABLE) == 0x8a0fULL);
        assert(read64(base + T6031_CPM_CFG + 8ULL * 6) == 0x6665ULL);
        assert(read64(base + T6031_CPM_CFG) == T6031_CPM_CFG_ON);
    }
    for (int a = 0; a < 2; a++) {
        u64 amcc = 0x220000000ULL + (u64)a * 0x2000000ULL;
        for (int ch = 0; ch < 6; ch++)
            assert(read32(amcc + 0x400000ULL + (u64)ch * 0x200000ULL + 0x18ULL) == 0x070a1100U);
    }
    assert(read32(0x350700110ULL) & BIT(28));
    assert(read32(0x350700238ULL) & BIT(28));
    assert(read32(0x364280058ULL) & BIT(28));
    assert(reg_find(0x350700170ULL, false)->writes == 0);
    assert(reg_find(0x3507004c8ULL, false)->writes == 0);
    assert(reg_find(0x3507004d0ULL, false)->writes == 0);
    assert(reg_find(0x350700500ULL, false)->writes == 0);
    assert(reg_find(0x350700510ULL, false)->writes == 0);
    assert(reg_find(0x350700568ULL, false)->writes == 0);
    assert(reg_find(0x3642800a8ULL, false)->writes == 0);
    assert(reg_find(0x3642800d8ULL, false)->writes == 0);

    assert(hv_sleep_supported());
    assert(hv_sleep_ctl(HV_SLEEP_CTL_PREPARE) == 1);
    assert(hv_sleep_is_prepared());
    assert(read32(0x3507240c0ULL) == 0x80000001U);
    assert(read32(0x3507240c8ULL) == 0x80000002U);
    assert(((hv_sleep_ctl(HV_SLEEP_CTL_QUERY) >> 32) & 0xffffffULL) == 1);
    assert(hv_sleep_ctl(HV_SLEEP_CTL_ENTER_IDLE) == 1);
    hv_sleep_idle_standby();
    assert(mock_deep_wfi_calls == 2 && mock_el2_wfi_calls == 0);
    assert(hv_sleep_ctl(HV_SLEEP_CTL_RESUME) == 1);
    assert(!hv_sleep_is_prepared());
    assert(read32(0x3507240c0ULL) == 0x00000001U);
    assert(read32(0x3507240c8ULL) == 0x00000002U);
    assert(read32(0x220000000ULL + 0x1c1c00ULL) == 1);

    /* 9. T8142 (J813): DCS BIT(12) + PMGR boot_auto (strictly no_ps free) + live-S0 safety */
    reset_sleep_runtime();
    chip_id = T8142;
    board_id = 0x24; /* J813 Air */
    mock_features.apple_sysregs_unlocked = false;
    for (int ch = 0; ch < 8; ch++)
        reg_seed(0x221000024ULL + (u64)ch * 0x200000ULL, 0x07000100U);
    reg_seed(0x380700118ULL, 0x000000ffU); /* AIC ON (safe passive boot_auto) */
    reg_seed(0x380700348ULL, 0x000000ffU); /* GPIO ON (safe passive boot_auto) */
    reg_seed(0x380700290ULL, 0x000000ffU); /* DISP_SYS ON (live-S0: must NOT be auto-gated!) */
    reg_seed(0x3807002f0ULL, 0x000000ffU); /* APCIE_GP ON (live-S0: must NOT be auto-gated!) */
    reg_seed(0x380700300ULL, 0x000000ffU); /* ANS ON (live-S0: must NOT be auto-gated!) */
    reg_seed(0x380700598ULL, 0x000000ffU); /* PMP ON (live-S0: must NOT be auto-gated!) */
    reg_seed(0x3807005a0ULL, 0x000000ffU); /* PMS_SRAM ON (live-S0: must NOT be auto-gated!) */
    reg_seed(0x3807001d8ULL, 0x000000ffU); /* DCS0 (no_ps: must NEVER be touched!) */
    reg_seed(0x388280000ULL, 0x0f0000ffU); /* NUB_AON 0x0 (no_ps: must NEVER be touched!) */
    reg_seed(0x388280080ULL, 0x0f0000ffU); /* NUB_OCLA 0x80 (no_ps: must NEVER be touched!) */
    reg_seed(0x388280088ULL, 0x0f0000ffU); /* NUB_AON_NOGATE 0x88 (live-S0: must NOT be touched!) */
    reg_seed(0x3882800c8ULL, 0x0f0000ffU); /* ATC0_USB 0xc8 (live-S0: must NOT be touched!) */
    reg_seed(0x388280058ULL, 0x0f0000ffU); /* DEBUG_GATED AON boot_auto ON */
    reg_seed(0x380700518ULL, 0x000000ffU); /* SYS_GP_OCLA ON (must NOT be force-lowered live) */
    hv_sleep_init();
    for (int ch = 0; ch < 8; ch++)
        assert(read32(0x221000024ULL + (u64)ch * 0x200000ULL) == 0x07001100U);
    assert((read32(0x380700118ULL) & (BIT(28) | 0xfU)) == (BIT(28) | 0xfU));
    assert((read32(0x380700348ULL) & (BIT(28) | 0xfU)) == (BIT(28) | 0xfU));
    assert(read32(0x388280058ULL) & BIT(28));
    /* Live-S0 coprocessor/display/PCIe/NVMe/USB and no_ps words untouched by boot_auto */
    assert(reg_find(0x380700290ULL, false)->writes == 0);
    assert(reg_find(0x3807002f0ULL, false)->writes == 0);
    assert(reg_find(0x380700300ULL, false)->writes == 0);
    assert(reg_find(0x380700598ULL, false)->writes == 0);
    assert(reg_find(0x3807005a0ULL, false)->writes == 0);
    assert(reg_find(0x3807001d8ULL, false)->writes == 0);
    assert(reg_find(0x388280000ULL, false)->writes == 0);
    assert(reg_find(0x388280080ULL, false)->writes == 0);
    assert(reg_find(0x388280088ULL, false)->writes == 0);
    assert(reg_find(0x3882800c8ULL, false)->writes == 0);
    assert(hv_sleep_ctl(HV_SLEEP_CTL_PREPARE) == 1);
    assert(reg_find(0x380700518ULL, false)->writes == 0);
    /* Live-S0 and no_ps words untouched by prepare too */
    assert(reg_find(0x3807001d8ULL, false)->writes == 0);
    assert(reg_find(0x388280000ULL, false)->writes == 0);
    assert(reg_find(0x388280080ULL, false)->writes == 0);
    assert(reg_find(0x388280088ULL, false)->writes == 0);
    assert(reg_find(0x3882800c8ULL, false)->writes == 0);
    assert(hv_sleep_ctl(HV_SLEEP_CTL_RESUME) == 1);

    puts("ok");
    return 0;
}
"""


def test_hv_sleep_host_state_machine_and_soc_table(tmp_path):
    src = tmp_path / "test_hv_sleep.c"
    exe = tmp_path / "test_hv_sleep"
    src.write_text(HV_SLEEP_HOST_HARNESS)
    subprocess.run(
        [*host_cc(), "-std=c11", "-Wall", "-Wextra", "-Werror", "-Wno-unused-function",
         "-I", str(WIN), str(src), "-o", str(exe)],
        check=True,
    )
    out = subprocess.run([str(exe)], check=True, capture_output=True, text=True)
    assert out.stdout.strip() == "ok"


def test_hv_sleep_abi_and_wiring():
    h = (WIN / "hv_sleep.h").read_text()
    m = re.search(r"#define\s+HV_SLEEP_CTL_MAGIC\s+(0x[0-9A-Fa-f]+)", h)
    assert m
    assert int(m.group(1), 16).to_bytes(8, "big") == b"AURASLP\x00"
    for op, val in (("QUERY", 0), ("PREPARE", 1), ("ENTER_IDLE", 2), ("RESUME", 3), ("STATS", 4)):
        assert re.search(rf"#define\s+HV_SLEEP_CTL_{op}\s+{val}ULL\b", h), op

    hv_h = (WIN / "hv.h").read_text()
    assert re.search(r"#define\s+HV_AURA_CAP_SOC_SLEEP\s+BIT\(2\)", hv_h)

    mk = (REPO / "Makefile").read_text()
    assert "hv_sleep.o" in mk

    sysreg = no_comments((WIN / "hv_exc_sysreg.c").read_text())
    aura_call = body(sysreg, "bool hv_handle_aura_call(struct exc_info *ctx)")
    assert "HV_SLEEP_CTL_MAGIC" in aura_call and "hv_sleep_ctl(" in aura_call

    nv2 = (WIN / "hv_nv2.c").read_text()
    assert "ctx->regs[0] == HV_SLEEP_CTL_MAGIC ||" in nv2

    fb = no_comments((WIN / "hv_fb_shadow.c").read_text())
    assert "HV_AURA_CAP_SOC_SLEEP" in fb

    hv = no_comments((WIN / "hv.c").read_text())
    init_fn = body(hv, "int hv_init(void)")
    assert "hv_sleep_init();" in init_fn
    assert init_fn.index("hv_sleep_init();") < init_fn.index("smp_start_secondaries()")


# ---- 4: hv_standby_ctl() race, printf, and tick pacing -----------------------------------------

def test_standby_ctl_is_locked_silent_and_paces_tick_interval():
    hv = no_comments((WIN / "hv.c").read_text())
    assert "DECLARE_SPINLOCK(hv_standby_lock)" in hv
    for pacing in ("enter", "exit"):
        fn = body(hv, f"void hv_standby_pacing_{pacing}(u32 client)")
        assert "spin_lock(&hv_standby_lock)" in fn
        assert "spin_unlock(&hv_standby_lock)" in fn
        assert "printf(" not in fn
    # Must lower hv_tick_interval on non-slow_primary_tick chips and restore on exit,
    # without speeding up slow_primary_tick chips.
    assert "hv_tick_interval" in hv[hv.index("hv_standby_lock"):hv.index("void hv_arm_tick")]
    assert "slow_primary_tick" in hv[hv.index("hv_standby_lock"):hv.index("void hv_arm_tick")]


# ---- 5: hv_platform.c unified M1-M5 capabilities -----------------------------------------------

def test_platform_caps_unified_m1_through_m5():
    rows = caps_rows((WIN / "hv_platform.c").read_text())
    by_chip = {}
    for r in rows:
        chip = row_field(r, "chip_id")
        board = row_field(r, "board_id")
        by_chip.setdefault(chip, []).append((board, r))

    m1_m3 = ("T8103", "T6000", "T6001", "T6002", "T8112", "T6020", "T6021", "T6022",
             "T8122", "T6030", "T6031", "T6032", "T6034")
    m4_m5 = ("T8132", "T6040", "T6041", "T8140", "T8142", "T6050", "T6051")

    for chip in m1_m3:
        assert chip in by_chip, f"missing M1-M3 chip {chip}"
        assert any(b == "0" for b, _ in by_chip[chip]), f"missing chip default for {chip}"
        for b, r in by_chip[chip]:
            assert row_field(r, "supports_deep_wfi_cap") == "true", f"{chip} board {b}"
            assert row_field(r, "supports_standby_wake") == "true", f"{chip} board {b}"

    for chip in m4_m5:
        assert chip in by_chip, f"missing M4-M5 chip {chip}"
        assert any(b == "0" for b, _ in by_chip[chip]), f"missing chip default for {chip}"
        for b, r in by_chip[chip]:
            assert row_field(r, "supports_standby_wake") == "true", f"{chip} board {b}"
            assert row_field(r, "supports_deep_wfi_cap") != "true", f"{chip} board {b}"

    # T8152 must NOT advertise standby_wake or deep_wfi_cap (WFI_WIPES / polling IPI)
    for b, r in by_chip["T8152"]:
        assert row_field(r, "supports_standby_wake") != "true", f"T8152 board {b}"
        assert row_field(r, "supports_deep_wfi_cap") != "true", f"T8152 board {b}"


# ---- 6: PSCI_CPU_SUSPEND deep WFI, lockless hot path, NV2 ELR re-sync --------------------------

def test_psci_cpu_suspend_m1_m3_deep_wfi_lockless_and_nv2_elr():
    psci = no_comments((WIN / "hv_psci.c").read_text())
    susp = body(psci, "int hv_psci_suspend_cpu(uint64_t power_state")
    assert "hv_psci_suspend_is_powerdown(power_state)" in susp
    assert "apple_sysregs_unlocked" in susp
    assert "!hv_windows_nested_el2_enabled()" not in susp
    assert "hv_guest_deep_idle_wait();" in susp

    smc = body(psci, "bool hv_handle_psci_smc(struct exc_info *ctx)")
    # Hot CPU_SUSPEND path must skip global hv_psci_calls atomic increment
    assert re.search(
        r"if \(!hv_psci_is_cpu_suspend\(function_id\)\)\s*\{[^}]*__atomic_fetch_add\(&hv_psci_calls\[slot\]",
        smc, re.S,
    )

    exc = no_comments((WIN / "hv_exc.c").read_text())
    idle_wait = body(exc, "void hv_guest_idle_wait(void)")
    assert "hv_sleep_is_prepared()" in idle_wait
    assert "hv_sleep_idle_standby();" in idle_wait
    deep_wait = body(exc, "void hv_guest_deep_idle_wait(void)")
    assert "hv_deep_wfi_guest();" in deep_wait
    assert "hv_nv2_cpu_in_vm()" in deep_wait
    sync = body(exc, "void hv_exc_sync(struct exc_info *ctx)")
    handled_blk = body(sync, "if (handled)")
    # Every hv_nv2_child_exit_async(ctx, 1) in handled_blk must be followed by hv_set_elr(ctx->elr)
    for m in re.finditer(r"hv_nv2_child_exit_async\(ctx,\s*1\);", handled_blk):
        tail = handled_blk[m.end():m.end() + 80]
        assert "hv_set_elr(ctx->elr);" in tail

    # hv_deep_wfi_guest / hv_wfi_fp_safe_impl must save/restore q0-q31, FPCR, FPSR, CYC_OVRD WFI_MODE=3, sync NV2 tick, and arm wake timer
    sleep_c = no_comments((WIN / "hv_sleep.c").read_text())
    dwfi = body(sleep_c, "void hv_deep_wfi_guest(void)")
    assert "hv_wfi_fp_safe_impl(true);" in dwfi
    el2_wfi = body(sleep_c, "void hv_el2_wfi_fp_safe(void)")
    assert "hv_wfi_fp_safe_impl(false);" in el2_wfi
    wfi_impl = body(sleep_c, "static void hv_wfi_fp_safe_impl(bool set_cyc_ovrd)")
    assert "CYC_OVRD_WFI_MODE(3)" in wfi_impl
    assert "hv_arm_wfi_wake();" in wfi_impl
    assert "hv_nv2_child_sync_tick();" in wfi_impl
    assert "FPCR" in wfi_impl and "FPSR" in wfi_impl and "q30, q31" in wfi_impl
    assert "_deep_wfi_helper();" in wfi_impl

    # Secondary-core EL2 standby pacing drops to 1 Hz while primary tick owner stays at 25 Hz
    hv = no_comments((WIN / "hv.c").read_text())
    assert "HV_STANDBY_SECONDARY_WFI_WAKE_RATE 1" in hv
    arm_wfi = body(hv, "void hv_arm_wfi_wake(void)")
    assert "hv_sleep_is_prepared()" in arm_wfi
    assert "HV_STANDBY_SECONDARY_WFI_WAKE_RATE" in arm_wfi
    assert "hv_tick_owner()" in arm_wfi

    # NV2 L1 arms HCR_TWI so L1 WFI on T6031 traps into hv_guest_idle_wait() -> WFI_MODE=3
    nv2 = no_comments((WIN / "hv_nv2.c").read_text())
    arm_fn = body(nv2, "void hv_nv2_cpu_arm(void)")
    assert "HCR_TWI" in arm_fn

    # HV_AURA_CAP_DEEP_WFI & HV_DEEP_WFI_MAGIC unlocked under nested_el2=true
    fb = no_comments((WIN / "hv_fb_shadow.c").read_text())
    fb_ctl = body(fb, "u64 hv_fb_shadow_ctl(u64 action)")
    assert "HV_AURA_CAP_DEEP_WFI" in fb_ctl
    assert "!hv_windows_nested_el2_enabled()" not in fb_ctl
    sysreg = no_comments((WIN / "hv_exc_sysreg.c").read_text())
    aura_call = body(sysreg, "bool hv_handle_aura_call(struct exc_info *ctx)")
    dwfi_blk = body(aura_call, "if (ctx->regs[0] == HV_DEEP_WFI_MAGIC)")
    assert "!hv_windows_nested_el2_enabled()" not in dwfi_blk


# ---- 7: Universal /chosen contract, nvstore_pa invariance, proxyclient flags -------------------

def test_universal_chosen_and_nvstore_invariance():
    hv = no_comments((WIN / "hv.c").read_text())
    fn = body(hv, "int hv_boot_windows_mu_standalone(void *mu_image, size_t mu_size)")
    # Fixed 512 MiB guest RAM base applies universally (including T8152) when winhib=1
    assert "if (hv_windows_hib_requested)" in fn
    assert "chip_id != T8152" not in fn
    # Unconditional 512 KiB nvstore_pa reservation when winhib=1
    assert "if (has_nvstore || hv_windows_hib_requested)" in fn
    assert "AURA_AUTHVARS_STORE_SIZE" in fn
    # Sleep / hib /chosen properties are published once on the unified standalone path
    assert "} else if (chip_id == T8152) {" not in fn
    assert fn.index("HV_WINDOWS_PSCI_SUSPEND_PROPERTY") < fn.index("if (hv_s2r_standby_wanted())")
    assert fn.index("if (hv_s2r_standby_wanted())") < fn.index("HV_WINDOWS_S0IX_PROPERTY")
    assert fn.index("if (hv_windows_hib_fb) {") < fn.index("HV_WINDOWS_HIBER_WRITE_PROPERTY")

    # hv_guest_nvme_reset_close covers all guest_owns_ans and winhib=1 boots universally
    gate = body(hv, "bool hv_guest_nvme_reset_close(void)")
    assert "hv_soc_caps_get()->guest_owns_ans || hv_windows_hib_requested" in gate


def test_proxyclient_winsleep_and_winhib_flags_and_chosen():
    boot_src = (REPO / "proxyclient/tools/boot_windows.py").read_text()
    assert "--winsleep" in boot_src
    assert "--winhib" in boot_src

    from aura import windows as w
    assert w.PSCI_SUSPEND_PROPERTY == "aura,windows-psci-suspend-v1"
    assert w.S0IX_PROPERTY == "aura,windows-s0ix-v1"
    assert w.HIBER_WRITE_PROPERTY == "aura,windows-hiber-write-v1"

    hv_init_src = (REPO / "proxyclient/aura/hv/__init__.py").read_text()
    assert "PSCI_SUSPEND_PROPERTY" in hv_init_src
    assert "S0IX_PROPERTY" in hv_init_src
    assert "HIBER_WRITE_PROPERTY" in hv_init_src
    assert "windows_winsleep" in hv_init_src
    assert "windows_winhib" in hv_init_src

    # Verify launch_profile accepts winsleep and winhib keyword arguments
    import inspect
    sig = inspect.signature(w.launch_profile)
    assert "winsleep" in sig.parameters
    assert "winhib" in sig.parameters


@pytest.mark.parametrize("chip_id,model,soc_name", [
    (0x8142, "Mac17,3", "T8142"),
    (0x6031, "Mac15,9", "T6031"),
])
@pytest.mark.parametrize("winsleep,winhib", [
    (False, False),
    (True, False),
    (False, True),
    (True, True),
])
def test_proxyclient_setup_adt_publishes_chosen_sleep_contract(chip_id, model, soc_name,
                                                               winsleep, winhib):
    construct = pytest.importorskip("construct")
    pytest.importorskip("serial")
    from aura.adt import ADTNode, load_adt
    from aura.hv import HV
    from aura import windows as w

    root = ADTNode()
    root.name = "device-tree"
    root.model = model
    root.address_cells = root.size_cells = 2
    product = root.create_node("product")
    product.product_name = product.product_description = "Synthetic Mac"
    product.product_soc_name = soc_name
    root.create_node("defaults")
    chosen = root.create_node("chosen")
    chosen.chip_id = chip_id
    arm = root.create_node("arm-io")
    arm.address_cells = arm.size_cells = 2
    uart = arm.create_node("uart0")
    setattr(uart, "AAPL,phandle", 1)
    pmgr = arm.create_node("pmgr")
    pmgr.compatible = b"pmgr,synthetic\0"
    pmgr.devices = bytes(48 * 2)

    blob = root.build()
    hv = HV(None, None, SimpleNamespace(ba=SimpleNamespace()), windows=True)
    hv.adt = load_adt(blob)
    hv.iodev = 0
    hv.emulate_sprr = False
    hv.windows_winsleep = winsleep
    hv.windows_winhib = winhib
    hv.setup_adt()

    parsed = load_adt(hv.adt.build())
    props = parsed["/chosen"]._properties
    assert props[w.PSCI_SUSPEND_PROPERTY] == 1
    if winsleep:
        assert props[w.S0IX_PROPERTY] == 1
    else:
        assert w.S0IX_PROPERTY not in props
    if winhib:
        assert props[w.HIBER_WRITE_PROPERTY] == 1
    else:
        assert w.HIBER_WRITE_PROPERTY not in props

