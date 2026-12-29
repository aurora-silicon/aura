# SPDX-License-Identifier: MIT
"""Exercise pcie_t6050_init()'s phased parallel multi-port bring-up against a simulated clock and
MMIO model: parallel timing overlap, partial timeout, mixed adopted/down ports, per-port failure
isolation, and fail-closed storage checks."""

from pathlib import Path
import subprocess

import pytest

from host_compiler import host_cc


@pytest.fixture(scope="module")
def parallel_binaries(tmp_path_factory):
    repo = Path(__file__).resolve().parents[2]
    src = repo / "src"
    pcie = (src / "pcie.c").read_text()
    t6050 = (src / "pcie_t6050.c").read_text()

    # Drop #include lines from pcie_t6050.c so the host harness supplies its own mock MMIO,
    # clock, ADT, PMGR, SMC, tunables and libfdt stubs.
    t6050_body = "\n".join(line for line in t6050.splitlines() if not line.startswith("#include"))

    # Extract pcie_reset_port() for ESP_STAGE2=1 coverage as well.
    rp_start = pcie.index("void pcie_reset_port(")
    rp_end = pcie.index("\n#endif", rp_start)
    pcie_reset_port_src = pcie[rp_start:rp_end]

    harness = r'''
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "pcie_port.h"

typedef uint32_t fdt32_t;

#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#define min(a, b) (((a) < (b)) ? (a) : (b))
#define max(a, b) (((a) > (b)) ? (a) : (b))

#define FDT_ERR_NOTFOUND 1

struct tunable_excuse {
    u32 offset;
    u32 mask;
};

/* Fake address map (disjoint windows, high enough to never collide with zero) */
#define BASE_ECAM     0x100000000ULL
#define BASE_RC       0x200000000ULL
#define BASE_PHY      0x201000000ULL
#define BASE_PHY_CTL  0x202000000ULL
#define BASE_AXI2AF   0x203000000ULL
#define BASE_AUS5_TOP 0x204000000ULL
#define BASE_AUS5_AON 0x205000000ULL
#define BASE_GPIO     0x206000000ULL
#define BASE_ANS      0x207000000ULL
#define BASE_NVME     0x208000000ULL
#define BASE_SART     0x209000000ULL
#define BASE_PMGR     0x20a000000ULL
#define BASE_PORT(p)  (0x300000000ULL + ((u64)(p) << 20))
#define BASE_LANE(p)  (0x310000000ULL + ((u64)(p) << 20))
#define BASE_I2AXI(p) (0x320000000ULL + ((u64)(p) << 20))
#define BASE_DART(p)  (0x330000000ULL + ((u64)(p) << 20))

/* Simulated monotonic microsecond clock */
static u64 now_us;
static int mdelay_100_count;
static int udelay_refclk_count;
static u64 udelay_refclk_total;

static void udelay(u32 us)
{
    now_us += us;
    if (us == 100000)
        mdelay_100_count++;
    if (us >= 1000 && us < 50000) {
        udelay_refclk_count++;
        udelay_refclk_total += us;
    }
}
#define mdelay(m) udelay((m) * 1000u)

static u64 timeout_calculate(u32 usec)
{
    return now_us + usec;
}

static bool timeout_expired(u64 timeout)
{
    return now_us > timeout;
}

/* Scenario configuration */
static void *adt;
static bool port_present[4];
static bool port_adopted[4];
static u32 port_adopted_bus[4];
static bool port_has_smc_reset[4];
static bool port_smc_reset_fail[4];
static u32 port_refclk_us[4];
static bool port_perst_locked[4];
static bool port_corrupt_storage_on_perst[4];
static bool port_corrupt_storage_on_stage_f[4];
static bool port_ep_silent[4];
static u32 port_ep_cmd[4];
static bool port_bus_partial_write[4];
static bool port_bus_stuck[4];
static bool port_drop_link_in_phase4[4];
/* Relative link-up delay in us after LTSSM start; UINT64_MAX = never trains */
static u64 port_link_delay_us[4];
static bool shared_phy_already_up;

/* Simulated hardware state */
static u32 rc_regs[0x100 / 4];
static u32 phy_regs[0x4100 / 4];
static u32 phy_ctl_regs[0x40 / 4];
static u32 aus5_top_regs[0x100 / 4];
static u32 aus5_aon_regs[0x100 / 4];
static u32 gpio_regs[16];
static u32 port_ctl_regs[4][0x4000 / 4];
static u32 port_lane_regs[4][0x40 / 4];
static u32 port_i2axi_regs[4][0x100 / 4];
static u32 rp_cfg[4][0x1000 / 4];
static u32 dart_regs[4][0x1000 / 4];
static u32 ans_regs[0x8200 / 4];
static u32 nvme_regs[0x1400 / 4];
static u32 sart_regs[0x200 / 4];
static u32 pmgr_regs[16];

/* Trace / instrumentation */
static bool port_stage_b_seen[4];
static bool port_perst_released[4];
static u64 port_ltssm_start_us[4];
static u64 port_link_up_us[4];
static u64 port_stage_f_ep_read_us[4];
static int smc_reset_calls[4];
static int bus_clash_count;

static int port_for_base(u64 addr, u64 base0)
{
    if (addr < base0 || addr >= base0 + (4ULL << 20))
        return -1;
    return (int)((addr - base0) >> 20);
}

static u32 endpoint_id_for_port(int p)
{
    if (p == 0)
        return 0x1900106b;
    if (p == 2)
        return 0x812710ec;
    if (p == 3)
        return 0x21421b21;
    return 0xffffffff;
}

static u32 endpoint_class_for_port(int p)
{
    if (p == 2)
        return 0x02000000;
    return 0x0c033000;
}

static u32 read32(u64 addr)
{
    int p;
    if (addr >= BASE_RC && addr < BASE_RC + sizeof(rc_regs))
        return rc_regs[(addr - BASE_RC) / 4];
    if (addr >= BASE_PHY && addr < BASE_PHY + sizeof(phy_regs))
        return phy_regs[(addr - BASE_PHY) / 4];
    if (addr >= BASE_PHY_CTL && addr < BASE_PHY_CTL + sizeof(phy_ctl_regs))
        return phy_ctl_regs[(addr - BASE_PHY_CTL) / 4];
    if (addr >= BASE_AUS5_TOP && addr < BASE_AUS5_TOP + sizeof(aus5_top_regs))
        return aus5_top_regs[(addr - BASE_AUS5_TOP) / 4];
    if (addr >= BASE_AUS5_AON && addr < BASE_AUS5_AON + sizeof(aus5_aon_regs))
        return aus5_aon_regs[(addr - BASE_AUS5_AON) / 4];
    if (addr >= BASE_GPIO && addr < BASE_GPIO + sizeof(gpio_regs)) {
        int idx = (int)((addr - BASE_GPIO) / 4);
        if (idx >= 0 && idx < 4 && port_corrupt_storage_on_perst[idx] && port_perst_locked[idx] &&
            (port_lane_regs[idx][0] & BIT(10)))
            nvme_regs[0x1300 / 4] = 0; /* corrupt NVME_BOOT_STATUS on PERST failure in stage_e */
        return gpio_regs[idx];
    }
    if (addr >= BASE_ANS && addr < BASE_ANS + sizeof(ans_regs))
        return ans_regs[(addr - BASE_ANS) / 4];
    if (addr >= BASE_NVME && addr < BASE_NVME + sizeof(nvme_regs))
        return nvme_regs[(addr - BASE_NVME) / 4];
    if (addr >= BASE_SART && addr < BASE_SART + sizeof(sart_regs))
        return sart_regs[(addr - BASE_SART) / 4];
    if (addr >= BASE_PMGR && addr < BASE_PMGR + sizeof(pmgr_regs))
        return pmgr_regs[(addr - BASE_PMGR) / 4];

    if ((p = port_for_base(addr, BASE_PORT(0))) >= 0) {
        u32 off = (u32)(addr - BASE_PORT(p));
        if (off == 0x208) { /* PORT_LINKSTS */
            if (!(port_ctl_regs[p][off / 4] & BIT(0)) && port_ltssm_start_us[p] &&
                port_link_delay_us[p] != UINT64_MAX &&
                now_us >= port_ltssm_start_us[p] + port_link_delay_us[p]) {
                port_ctl_regs[p][off / 4] |= BIT(0);
                port_link_up_us[p] = now_us;
            }
            if (port_drop_link_in_phase4[p] && now_us > 0) {
                port_drop_link_in_phase4[p] = false;
                port_ctl_regs[p][off / 4] &= ~BIT(0);
            }
            return port_ctl_regs[p][off / 4];
        }
        return port_ctl_regs[p][off / 4];
    }
    if ((p = port_for_base(addr, BASE_LANE(0))) >= 0)
        return port_lane_regs[p][(addr - BASE_LANE(p)) / 4];
    if ((p = port_for_base(addr, BASE_I2AXI(0))) >= 0)
        return port_i2axi_regs[p][(addr - BASE_I2AXI(p)) / 4];
    if ((p = port_for_base(addr, BASE_DART(0))) >= 0)
        return dart_regs[p][(addr - BASE_DART(p)) / 4];

    if (addr >= BASE_ECAM && addr < BASE_ECAM + (5ULL << 20)) {
        u32 bus = (u32)((addr - BASE_ECAM) >> 20);
        u32 dev = (u32)(((addr - BASE_ECAM) >> 15) & 0x1f);
        u32 fn = (u32)(((addr - BASE_ECAM) >> 12) & 0x7);
        u32 off = (u32)(addr & 0xfff);
        if (bus == 0) {
            if (dev < 4 && fn == 0 && port_present[dev])
                return rp_cfg[dev][off / 4];
            return 0xffffffff;
        }
        /* Endpoint config space: detect dual-claimed buses and let the first matching RP answer */
        int first_rp = -1;
        int matches = 0;
        for (int rp = 0; rp < 4; rp++) {
            if (!port_present[rp])
                continue;
            u32 buses = rp_cfg[rp][0x18 / 4];
            u32 sec = (buses >> 8) & 0xff;
            u32 sub = (buses >> 16) & 0xff;
            if (sec == bus || (sec != 0 && bus >= sec && bus <= sub)) {
                if (first_rp < 0)
                    first_rp = rp;
                matches++;
            }
        }
        if (matches > 1)
            bus_clash_count++;
        if (first_rp >= 0) {
            int rp = first_rp;
            if (dev != 0 || fn != 0)
                return 0xffffffff;
            if (off == 0) {
                if (!port_stage_f_ep_read_us[rp])
                    port_stage_f_ep_read_us[rp] = now_us;
                if (port_corrupt_storage_on_stage_f[rp])
                    nvme_regs[0x1300 / 4] = 0;
                return port_ep_silent[rp] ? 0xffffffffu : endpoint_id_for_port(rp);
            }
            if (off == 0x04)
                return port_ep_cmd[rp]; /* PCI_COMMAND: decoding & bus master off by default */
            if (off == 0x08)
                return port_ep_silent[rp] ? 0xffffffffu : endpoint_class_for_port(rp);
            return 0;
        }
        return 0xffffffff;
    }
    abort();
}

static void write32(u64 addr, u32 val)
{
    int p;
    if (addr >= BASE_RC && addr < BASE_RC + sizeof(rc_regs)) {
        u32 off = (u32)(addr - BASE_RC);
        rc_regs[off / 4] = val;
        if (off == 0x50 && (val & BIT(0)))
            rc_regs[0x58 / 4] |= BIT(0); /* RC ready */
        return;
    }
    if (addr >= BASE_PHY && addr < BASE_PHY + sizeof(phy_regs)) {
        phy_regs[(addr - BASE_PHY) / 4] = val;
        return;
    }
    if (addr >= BASE_PHY_CTL && addr < BASE_PHY_CTL + sizeof(phy_ctl_regs)) {
        u32 off = (u32)(addr - BASE_PHY_CTL);
        phy_ctl_regs[off / 4] = val;
        if (off == 0x04) {
            if (val & BIT(4))
                phy_ctl_regs[0x08 / 4] |= BIT(4);
            if (!(val & BIT(5)))
                phy_ctl_regs[0x08 / 4] |= BIT(0);
        }
        return;
    }
    if (addr >= BASE_AUS5_AON && addr < BASE_AUS5_AON + sizeof(aus5_aon_regs)) {
        aus5_aon_regs[(addr - BASE_AUS5_AON) / 4] = val;
        return;
    }
    if (addr >= BASE_GPIO && addr < BASE_GPIO + sizeof(gpio_regs)) {
        int idx = (int)((addr - BASE_GPIO) / 4);
        gpio_regs[idx] = val;
        if (idx >= 0 && idx < 4 && (val & 1))
            port_perst_released[idx] = true;
        return;
    }
    if ((p = port_for_base(addr, BASE_PORT(0))) >= 0) {
        u32 off = (u32)(addr - BASE_PORT(p));
        port_ctl_regs[p][off / 4] = val;
        if (off == PORT_PME_TURN_OFF)
            port_stage_b_seen[p] = true;
        if (off == PORT_INT_RESET) {
            if (val & BIT(0))
                port_ctl_regs[p][0x0a8 / 4] |= BIT(0); /* PORT_CLKRST bit 0 */
            if (!(val & BIT(16)))
                port_ctl_regs[p][0x804 / 4] |= BIT(0); /* PORT_STATUS ready */
        }
        if (off == PORT_LTSSMCTL && (val & BIT(0))) {
            assert(port_perst_released[p]);
            port_ltssm_start_us[p] = now_us ? now_us : 1;
        }
        return;
    }
    if ((p = port_for_base(addr, BASE_LANE(0))) >= 0) {
        u32 off = (u32)(addr - BASE_LANE(p));
        if (off == 0) {
            if (val & BIT(0))
                val |= BIT(2); /* clk0 ack */
            if (val & BIT(1))
                val |= BIT(3); /* clk1 ack */
        }
        port_lane_regs[p][off / 4] = val;
        return;
    }
    if ((p = port_for_base(addr, BASE_I2AXI(0))) >= 0) {
        port_i2axi_regs[p][(addr - BASE_I2AXI(p)) / 4] = val;
        return;
    }
    if (addr >= BASE_ECAM && addr < BASE_ECAM + (1ULL << 20)) {
        u32 dev = (u32)(((addr - BASE_ECAM) >> 15) & 0x1f);
        u32 off = (u32)(addr & 0xfff);
        assert(dev < 4);
        if (off == 0x18 && port_bus_stuck[dev] && !(val & 0x00ffffffu))
            return; /* simulate stuck bus numbers that refuse to clear */
        if (off == 0x18 && port_bus_partial_write[dev])
            val &= ~0x00ff0000u; /* latch secondary bus but drop subordinate bus */
        rp_cfg[dev][off / 4] = val;
        return;
    }
    abort();
}

static u16 read16(u64 addr)
{
    u32 w = read32(addr & ~3ULL);
    return (u16)((addr & 2) ? (w >> 16) : (w & 0xffff));
}

static void write16(u64 addr, u16 val)
{
    u64 aligned = addr & ~3ULL;
    u32 w = read32(aligned);
    if (addr & 2)
        w = (w & 0x0000ffffu) | ((u32)val << 16);
    else
        w = (w & 0xffff0000u) | val;
    write32(aligned, w);
}

#ifdef ESP_STAGE2
''' + pcie_reset_port_src + r'''
#endif

/* ADT & platform stubs */
enum {
    NODE_APCIE = 1,
    NODE_GPIO = 2,
    NODE_ANS = 3,
    NODE_SART = 4,
    NODE_BRIDGE0 = 10,
    NODE_DART0 = 20,
};

static int adt_path_offset(const void *a, const char *path)
{
    (void)a;
    if (!strcmp(path, "/arm-io/apcie0"))
        return NODE_APCIE;
    if (!strcmp(path, "/arm-io/gpio0"))
        return NODE_GPIO;
    if (!strcmp(path, "/arm-io/ans"))
        return NODE_ANS;
    if (!strcmp(path, "/arm-io/sart-ans"))
        return NODE_SART;
    for (int p = 0; p < 4; p++) {
        char buf[64];
        snprintf(buf, sizeof(buf), "/arm-io/apcie0/pci-bridge%d", p);
        if (!strcmp(path, buf))
            return port_present[p] ? NODE_BRIDGE0 + p : -1;
        snprintf(buf, sizeof(buf), "/arm-io/dart-apcie%d", p);
        if (!strcmp(path, buf))
            return port_present[p] ? NODE_DART0 + p : -1;
    }
    return -1;
}

static int adt_path_offset_trace(const void *a, const char *path, int *trace)
{
    trace[0] = adt_path_offset(a, path);
    return trace[0];
}

static bool adt_is_compatible(const void *a, int node, const char *compat)
{
    (void)a;
    return node == NODE_APCIE && !strcmp(compat, "apcie,t6050");
}

static const void *adt_getprop(const void *a, int node, const char *prop, u32 *len)
{
    static const u8 dummy[16 * 40];
    (void)a;
    if (node == NODE_APCIE && !strcmp(prop, "reg")) {
        if (len)
            *len = 16 * (16 + 6 * 4);
        return dummy;
    }
    return NULL;
}

static int adt_getprop_copy(const void *a, int node, const char *prop, void *out, size_t len)
{
    (void)a;
    if (node == NODE_APCIE && !strcmp(prop, "lane-cfg")) {
        u32 v = 0;
        memcpy(out, &v, len);
        return (int)len;
    }
    if (node == NODE_GPIO && !strcmp(prop, "AAPL,phandle")) {
        u32 v = 0x5555;
        memcpy(out, &v, len);
        return (int)len;
    }
    if (node >= NODE_BRIDGE0 && node < NODE_BRIDGE0 + 4) {
        int p = node - NODE_BRIDGE0;
        if (!strcmp(prop, "apcie-port")) {
            u32 v = (u32)p;
            memcpy(out, &v, len);
            return (int)len;
        }
        if (!strcmp(prop, "function-perst")) {
            struct { u32 phandle, fourcc, pin, flags; } perst = {0x5555, 0x4750494f, (u32)p, 0};
            memcpy(out, &perst, len);
            return (int)len;
        }
        if (!strcmp(prop, "t-refclk-to-perst")) {
            u32 v = port_refclk_us[p];
            memcpy(out, &v, len);
            return (int)len;
        }
    }
    return -1;
}
#define ADT_GETPROP(a, n, p, v) adt_getprop_copy(a, n, p, v, sizeof(*(v)))

static int adt_get_reg(const void *a, int *path, const char *prop, int idx, u64 *base, u64 *span)
{
    (void)a;
    (void)prop;
    int node = path[0];
    if (node == NODE_APCIE) {
        switch (idx) {
            case 0: *base = BASE_ECAM; *span = 5ULL << 20; return 0;
            case 1: *base = BASE_RC; *span = 0x100; return 0;
            case 2: *base = BASE_PHY; *span = 0x4100; return 0;
            case 3: *base = BASE_PHY_CTL; *span = 0x40; return 0;
            case 5: *base = BASE_AXI2AF; *span = 0x500; return 0;
            case 10: *base = BASE_AUS5_TOP; *span = 0x100; return 0;
            case 11: *base = BASE_AUS5_AON; *span = 0x100; return 0;
            default:
                if (idx >= 16) {
                    int p = (idx - 16) / 6;
                    int sub = (idx - 16) % 6;
                    if (sub == 0) { *base = BASE_PORT(p); *span = 0x4000; return 0; }
                    if (sub == 2) { *base = BASE_LANE(p); *span = 0x40; return 0; }
                    if (sub == 3) { *base = BASE_I2AXI(p); *span = 0x100; return 0; }
                }
        }
    } else if (node == NODE_GPIO && idx == 0) {
        *base = BASE_GPIO; *span = sizeof(gpio_regs); return 0;
    } else if (node == NODE_ANS && idx == 0) {
        *base = BASE_ANS; *span = sizeof(ans_regs); return 0;
    } else if (node == NODE_ANS && idx == 9) {
        *base = BASE_NVME; *span = sizeof(nvme_regs); return 0;
    } else if (node == NODE_SART && idx == 0) {
        *base = BASE_SART; *span = sizeof(sart_regs); return 0;
    } else if (node >= NODE_DART0 && node < NODE_DART0 + 4 && idx == 0) {
        *base = BASE_DART(node - NODE_DART0); *span = 0x1000; return 0;
    }
    return -1;
}

static int pcie_adt_link_speed(int bridge, u32 *speed)
{
    (void)bridge;
    *speed = 3;
    return 0;
}

static int tunables_validate_local(const char *path, const char *prop, u64 span)
{
    (void)path; (void)prop; (void)span;
    return 0;
}
static int tunables_apply_local_addr(const char *path, const char *prop, u64 base)
{
    (void)path; (void)prop; (void)base;
    return 0;
}
static int tunables_check_local_addr(const char *path, const char *prop, u64 base,
                                     const struct tunable_excuse *excuses)
{
    (void)path; (void)prop; (void)base; (void)excuses;
    return 0;
}

static int pmgr_power_is_on(int die, const char *name) { (void)die; (void)name; return 1; }
static int pmgr_power_on(int die, const char *name) { (void)die; (void)name; return 0; }
static uintptr_t pmgr_psreg_by_name(int die, const char *name)
{
    (void)die;
    static const char *const names[] = {
        "APCIE_ST0", "APCIE_ST1", "FAB6_SOC", "ANS", "APCIE_SYS_ST0", "APCIE_SYS_ST1",
        "APCIE_SYS_GP", "APCIE_PHY_SW", "APHY_GP_AUS5",
    };
    for (size_t i = 0; i < ARRAY_SIZE(names); i++)
        if (!strcmp(name, names[i]))
            return (uintptr_t)(BASE_PMGR + 4 * i);
    return 0;
}

static int smc_adt_function_reset(const char *path, u32 settle_ms)
{
    int p = -1;
    for (int i = 0; i < 4; i++) {
        char buf[64];
        snprintf(buf, sizeof(buf), "/arm-io/apcie0/pci-bridge%d", i);
        if (!strcmp(path, buf))
            p = i;
    }
    assert(p >= 0);
    smc_reset_calls[p]++;
    if (!port_has_smc_reset[p])
        return 1;
    if (port_smc_reset_fail[p])
        return -1;
    /* Mimic smc_adt_function_reset: 2 writes * settle_ms */
    now_us += 2ULL * settle_ms * 1000ULL;
    return 0;
}

/* libfdt stubs (unused in pcie_t6050_init tests) */
static u32 cpu_to_fdt32(u32 v) { return v; }
static u32 fdt32_ld(const fdt32_t *p) { return *p; }
static int fdt_node_offset_by_compatible(const void *dt, int off, const char *c) { (void)dt; (void)off; (void)c; return -1; }
static int fdt_subnode_offset(const void *dt, int parent, const char *n) { (void)dt; (void)parent; (void)n; return -1; }
static int fdt_node_offset_by_phandle(const void *dt, u32 ph) { (void)dt; (void)ph; return -1; }
static int fdt_setprop(void *dt, int off, const char *n, const void *v, int len) { (void)dt; (void)off; (void)n; (void)v; (void)len; return -1; }
static int fdt_setprop_string(void *dt, int off, const char *n, const char *s) { (void)dt; (void)off; (void)n; (void)s; return -1; }
static int fdt_setprop_u32(void *dt, int off, const char *n, u32 v) { (void)dt; (void)off; (void)n; (void)v; return -1; }
static int fdt_setprop_inplace(void *dt, int off, const char *n, const void *v, int len) { (void)dt; (void)off; (void)n; (void)v; (void)len; return -1; }
static int fdt_setprop_inplace_namelen_partial(void *dt, int off, const char *n, int nl, u32 idx, const void *v, int len) { (void)dt; (void)off; (void)n; (void)nl; (void)idx; (void)v; (void)len; return -1; }
static const void *fdt_getprop(const void *dt, int off, const char *n, int *len) { (void)dt; (void)off; (void)n; (void)len; return NULL; }
static int fdt_first_subnode(const void *dt, int off) { (void)dt; (void)off; return -1; }
static int fdt_next_subnode(const void *dt, int off) { (void)dt; (void)off; return -1; }
#define fdt_for_each_subnode(n, dt, p) for (n = fdt_first_subnode(dt, p); n >= 0; n = fdt_next_subnode(dt, n))

''' + t6050_body + r'''

static void init_common_hw(void)
{
    ans_regs[0x44 / 4] = BIT(4);        /* ANS running */
    nvme_regs[0x1300 / 4] = 0xde71ce55; /* NVME_BOOT_STATUS_OK */
    phy_regs[0x4000 / 4] = BIT(31);     /* refclk ready */

    for (int p = 0; p < 4; p++) {
        gpio_regs[p] = port_perst_locked[p] ? (GPIO_PERST_LOW | GPIO_PERST_LOCK) : GPIO_PERST_LOW;
        /* Root port config space: PCIe capability at 0x70, Gen5 LNKCAP2, Gen3 x1 LNKSTA */
        rp_cfg[p][0x00 / 4] = 0x1000106b;
        rp_cfg[p][0x34 / 4] = 0x70;
        rp_cfg[p][0x70 / 4] = PCI_CAP_ID_EXP;
        rp_cfg[p][(0x70 + PCI_EXP_LNKCAP2) / 4] = 0x3e;
        /* PCI_EXP_LNKSTA at 0x70 + 0x12 (upper 16 bits of 0x80): Gen3 x1 */
        rp_cfg[p][(0x70 + 0x10) / 4] = ((3u | (1u << 4)) << 16);
        if (port_adopted[p]) {
            port_ctl_regs[p][PORT_STATUS / 4] = BIT(0);
            port_ctl_regs[p][PORT_LINKSTS / 4] = BIT(0);
            rp_cfg[p][PCI_PRIMARY_BUS / 4] = (port_adopted_bus[p] << 8) | (port_adopted_bus[p] << 16);
            rp_cfg[p][(0x70 + PCI_EXP_LNKCTL2) / 4] = 3;
        }
    }
    if (shared_phy_already_up) {
        phy_ctl_regs[0x08 / 4] = BIT(4);
        rc_regs[0x58 / 4] = BIT(0);
    }
}

int main(int argc, char **argv)
{
    assert(argc == 2);
    const char *mode = argv[1];

    if (!strcmp(mode, "all_up")) {
        port_present[0] = port_present[2] = port_present[3] = true;
        port_has_smc_reset[0] = port_has_smc_reset[2] = true;
        port_refclk_us[2] = 100;
        port_refclk_us[3] = 2500;
        port_refclk_us[0] = 500;
        port_link_delay_us[2] = 20000;
        port_link_delay_us[3] = 50000;
        port_link_delay_us[0] = 10000;
        init_common_hw();

        assert(pcie_t6050_init() == 0);
        assert(pcie_t6050_init() == 0); /* cached */
        /* All three up, renumbered in Linux devfn order: port 0 -> 1, port 2 -> 2, port 3 -> 3 */
        assert(pr[0].up && pr[0].bus == 2);
        assert(pr[1].up && pr[1].bus == 3);
        assert(pr[2].up && pr[2].bus == 1);
        /* Shared post-SMC-reset 100 ms settle ran ONCE, not once per reset port */
        assert(mdelay_100_count == 1);
        /* Phase 2 shared 1 ms lane settle + ONE max(refclk_to_perst_us) = 2500 us wait */
        assert(udelay_refclk_count == 2);
        assert(udelay_refclk_total == 1000 + 2500);
        /* Every port respected its full 100 ms post-link settle before stage F */
        for (int i = 0; i < 3; i++) {
            int p = ports[i].port;
            assert(port_stage_f_ep_read_us[p] >= port_link_up_us[p] + 100000);
        }
        /* Total time from LTSSM start to completion is ~150 ms (50 ms max train + 100 ms settle),
         * nowhere near serial ~380 ms */
        u64 train_elapsed = now_us - port_ltssm_start_us[2];
        assert(train_elapsed >= 150000 && train_elapsed < 160000);
    } else if (!strcmp(mode, "one_timeout")) {
        port_present[0] = port_present[2] = port_present[3] = true;
        port_refclk_us[0] = port_refclk_us[2] = port_refclk_us[3] = 100;
        port_link_delay_us[2] = 15000;
        port_link_delay_us[3] = UINT64_MAX; /* never trains */
        port_link_delay_us[0] = 30000;
        init_common_hw();

        assert(pcie_t6050_init() == 0);
        assert(pr[0].up && pr[0].bus == 2);  /* port 2 up */
        assert(!pr[1].up);                   /* port 3 timed out and left down */
        assert(pr[2].up && pr[2].bus == 1);  /* port 0 up */
        /* Shared 500 ms deadline; ports 2 and 0 paid zero extra post-link settle after 500 ms */
        u64 train_elapsed = now_us - port_ltssm_start_us[2];
        assert(train_elapsed >= 500000 && train_elapsed < 510000);
        assert(port_stage_f_ep_read_us[2] >= port_link_up_us[2] + 100000);
        assert(port_stage_f_ep_read_us[0] >= port_link_up_us[0] + 100000);
    } else if (!strcmp(mode, "adopted_mixed")) {
        /* Port 0 (index 2) already up on bus 1; port 2 (index 0) down and trained; port 3 absent */
        port_present[0] = port_present[2] = true;
        port_adopted[0] = true;
        port_adopted_bus[0] = 1;
        shared_phy_already_up = true;
        port_has_smc_reset[0] = true;
        port_refclk_us[2] = 100;
        port_link_delay_us[2] = 25000;
        init_common_hw();

        assert(pcie_t6050_init() == 0);
        assert(pr[0].up && pr[0].bus == 2); /* port 2 trained, bus 2 (no collision with bus 1) */
        assert(!pr[1].up && pr[1].absent);  /* port 3 absent */
        assert(pr[2].up && pr[2].bus == 1); /* port 0 adopted, kept bus 1 */
        /* Adopted port 0 was never reset or re-trained */
        assert(smc_reset_calls[0] == 0);
        assert(!port_stage_b_seen[0]);
        assert(!port_perst_released[0]);
        /* Newly trained port 2 got full 100 ms post-link settle */
        assert(port_stage_f_ep_read_us[2] >= port_link_up_us[2] + 100000);
    } else if (!strcmp(mode, "storage_fail_on_stop")) {
        port_present[2] = port_present[3] = true;
        port_refclk_us[2] = port_refclk_us[3] = 100;
        port_perst_locked[3] = true;
        port_corrupt_storage_on_perst[3] = true;
        port_link_delay_us[2] = 10000;
        init_common_hw();

        assert(pcie_t6050_init() == -1);
        /* Verify port 2 started LTSSM (past stage_a/stage_s) and abort happened in port_stop(),
         * before stage_f could run its own after-F storage check on port 2. */
        assert(port_ltssm_start_us[2] != 0);
        assert(port_stage_f_ep_read_us[2] == 0);
        assert(pcie_t6050_init() == -1); /* sticky failure: never retries partial state */
    } else if (!strcmp(mode, "storage_fail_after_f")) {
        port_present[2] = port_present[3] = true;
        port_refclk_us[2] = port_refclk_us[3] = 100;
        port_link_delay_us[2] = 10000;
        port_link_delay_us[3] = 15000;
        port_corrupt_storage_on_stage_f[2] = true;
        init_common_hw();

        assert(pcie_t6050_init() == -1);
        assert(!pr[0].up && !pr[1].up);
        assert(pr[0].bus == 0 && (rp_cfg[2][PCI_PRIMARY_BUS / 4] & 0x00ffffffu) == 0);
    } else if (!strcmp(mode, "stage_f_fail_clears_bus")) {
        /* Port 2 endpoint reads 0xffffffff (stops in stage_f): its bus numbers must be cleared so
         * ports 3 and 0 can reuse bus 1 without a dual-claimed secondary bus clash. */
        port_present[0] = port_present[2] = port_present[3] = true;
        port_refclk_us[0] = port_refclk_us[2] = port_refclk_us[3] = 100;
        port_link_delay_us[2] = 10000;
        port_link_delay_us[3] = 20000;
        port_link_delay_us[0] = 30000;
        port_ep_silent[2] = true;
        init_common_hw();
        rp_cfg[2][PCI_PRIMARY_BUS / 4] = 0xab000000u; /* preserve Secondary Latency Timer [31:24] */

        assert(pcie_t6050_init() == 0);
        assert(!pr[0].up && pr[0].bus == 0);
        assert((rp_cfg[2][PCI_PRIMARY_BUS / 4] & 0x00ffffffu) == 0);
        assert(rp_cfg[2][PCI_PRIMARY_BUS / 4] == 0xab000000u);
        assert(bus_clash_count == 0);
        assert(pr[1].up && pr[1].bus == 3);
        assert((rp_cfg[3][PCI_PRIMARY_BUS / 4] & 0x00ffffffu) == 0x00030300u);
        assert(pr[2].up && pr[2].bus == 1);
        assert((rp_cfg[0][PCI_PRIMARY_BUS / 4] & 0x00ffffffu) == 0x00010100u);
    } else if (!strcmp(mode, "stage_g_fail_clears_bus")) {
        /* Port 2 passes stage_f but fails stage_g (PCI_COMMAND decoding/bus-master enabled): its
         * bus numbers must be cleared before port_stop so ports 3 and 0 come up with no clash. */
        port_present[0] = port_present[2] = port_present[3] = true;
        port_refclk_us[0] = port_refclk_us[2] = port_refclk_us[3] = 100;
        port_link_delay_us[2] = 10000;
        port_link_delay_us[3] = 20000;
        port_link_delay_us[0] = 30000;
        port_ep_cmd[2] = 0x0006u; /* memory space + bus master enabled */
        init_common_hw();
        rp_cfg[2][PCI_PRIMARY_BUS / 4] = 0xcd000000u;

        assert(pcie_t6050_init() == 0);
        assert(!pr[0].up && pr[0].bus == 0);
        assert((rp_cfg[2][PCI_PRIMARY_BUS / 4] & 0x00ffffffu) == 0);
        assert(rp_cfg[2][PCI_PRIMARY_BUS / 4] == 0xcd000000u);
        assert(bus_clash_count == 0);
        assert(pr[1].up && pr[1].bus == 3);
        assert((rp_cfg[3][PCI_PRIMARY_BUS / 4] & 0x00ffffffu) == 0x00030300u);
        assert(pr[2].up && pr[2].bus == 1);
        assert((rp_cfg[0][PCI_PRIMARY_BUS / 4] & 0x00ffffffu) == 0x00010100u);
    } else if (!strcmp(mode, "adopted_stage_g_fail_clears_bus")) {
        /* Adopted port 2 fails stage_g (non-zero DART reg): clears its bus without touching
         * adopted port 0, and newly trained port 3 reuses bus 1 with no clash. */
        port_present[0] = port_present[2] = port_present[3] = true;
        port_adopted[0] = port_adopted[2] = true;
        port_adopted_bus[0] = 2;
        port_adopted_bus[2] = 1;
        shared_phy_already_up = true;
        port_refclk_us[3] = 100;
        port_link_delay_us[3] = 15000;
        init_common_hw();
        dart_regs[2][0x200 / 4] = 1;

        assert(pcie_t6050_init() == 0);
        assert(!pr[0].up && pr[0].bus == 0);
        assert((rp_cfg[2][PCI_PRIMARY_BUS / 4] & 0x00ffffffu) == 0);
        assert(bus_clash_count == 0);
        assert(pr[1].up && pr[1].bus == 3);
        assert((rp_cfg[3][PCI_PRIMARY_BUS / 4] & 0x00ffffffu) == 0x00030300u);
        assert(pr[2].up && pr[2].bus == 1);
        assert((rp_cfg[0][PCI_PRIMARY_BUS / 4] & 0x00ffffffu) == 0x00010100u);
    } else if (!strcmp(mode, "adopted_bad_bus_clears_bus")) {
        /* Adopted port 2 has invalid sec/sub (1..2): fails stage_f bus check and clears its bus
         * numbers so adopted port 0 (bus 2) and newly trained port 3 (bus 1) never clash. */
        port_present[0] = port_present[2] = port_present[3] = true;
        port_adopted[0] = port_adopted[2] = true;
        port_adopted_bus[0] = 2;
        port_adopted_bus[2] = 1;
        shared_phy_already_up = true;
        port_refclk_us[3] = 100;
        port_link_delay_us[3] = 15000;
        init_common_hw();
        rp_cfg[2][PCI_PRIMARY_BUS / 4] = 0xef020100u; /* pri=0, sec=1, sub=2 (invalid) */

        assert(pcie_t6050_init() == 0);
        assert(!pr[0].up && pr[0].bus == 0);
        assert(rp_cfg[2][PCI_PRIMARY_BUS / 4] == 0xef000000u);
        assert(bus_clash_count == 0);
        assert(pr[1].up && pr[1].bus == 3);
        assert((rp_cfg[3][PCI_PRIMARY_BUS / 4] & 0x00ffffffu) == 0x00030300u);
        assert(pr[2].up && pr[2].bus == 1);
        assert((rp_cfg[0][PCI_PRIMARY_BUS / 4] & 0x00ffffffu) == 0x00010100u);
    } else if (!strcmp(mode, "set_bus_partial_fail_clears_bus")) {
        /* Port 2's set_bus() fails after partially latching secondary bus: clear_bus() must still
         * clear bits [23:0] so ports 3 and 0 reuse bus 1 without a clash. */
        port_present[0] = port_present[2] = port_present[3] = true;
        port_refclk_us[0] = port_refclk_us[2] = port_refclk_us[3] = 100;
        port_link_delay_us[2] = 10000;
        port_link_delay_us[3] = 20000;
        port_link_delay_us[0] = 30000;
        port_bus_partial_write[2] = true;
        init_common_hw();

        assert(pcie_t6050_init() == 0);
        assert(!pr[0].up && pr[0].bus == 0);
        assert((rp_cfg[2][PCI_PRIMARY_BUS / 4] & 0x00ffffffu) == 0);
        assert(bus_clash_count == 0);
        assert(pr[1].up && pr[1].bus == 3);
        assert((rp_cfg[3][PCI_PRIMARY_BUS / 4] & 0x00ffffffu) == 0x00030300u);
        assert(pr[2].up && pr[2].bus == 1);
        assert((rp_cfg[0][PCI_PRIMARY_BUS / 4] & 0x00ffffffu) == 0x00010100u);
    } else if (!strcmp(mode, "adopted_link_drop_clears_bus")) {
        /* Adopted port 2 loses link before Phase 4 stage_f: fails before reading PCI_PRIMARY_BUS
         * into pp->bus, yet clear_bus() must still clear its hardware bus numbers. */
        port_present[0] = port_present[2] = port_present[3] = true;
        port_adopted[0] = port_adopted[2] = true;
        port_adopted_bus[0] = 2;
        port_adopted_bus[2] = 1;
        /* Drop link after Phases 1-3 advance now_us, before Phase 4 stage_f runs on port 2 */
        port_drop_link_in_phase4[2] = true;
        shared_phy_already_up = true;
        port_refclk_us[3] = 100;
        port_link_delay_us[3] = 15000;
        init_common_hw();
        rp_cfg[2][PCI_PRIMARY_BUS / 4] |= 0xab000000u;

        assert(pcie_t6050_init() == 0);
        assert(!pr[0].up && pr[0].bus == 0);
        assert(rp_cfg[2][PCI_PRIMARY_BUS / 4] == 0xab000000u);
        assert(bus_clash_count == 0);
        assert(pr[1].up && pr[1].bus == 3);
        assert((rp_cfg[3][PCI_PRIMARY_BUS / 4] & 0x00ffffffu) == 0x00030300u);
        assert(pr[2].up && pr[2].bus == 1);
        assert((rp_cfg[0][PCI_PRIMARY_BUS / 4] & 0x00ffffffu) == 0x00010100u);
    } else if (!strcmp(mode, "adopted_no_cap_clears_bus")) {
        /* Adopted port 2 has no PCIe capability: fails find_pcie_cap() before setting pp->bus,
         * yet clear_bus() must clear its hardware bus numbers so port 3 reuses bus 1 cleanly. */
        port_present[0] = port_present[2] = port_present[3] = true;
        port_adopted[0] = port_adopted[2] = true;
        port_adopted_bus[0] = 2;
        port_adopted_bus[2] = 1;
        shared_phy_already_up = true;
        port_refclk_us[3] = 100;
        port_link_delay_us[3] = 15000;
        init_common_hw();
        rp_cfg[2][PCI_CAPABILITY_LIST / 4] = 0;

        assert(pcie_t6050_init() == 0);
        assert(!pr[0].up && pr[0].bus == 0);
        assert((rp_cfg[2][PCI_PRIMARY_BUS / 4] & 0x00ffffffu) == 0);
        assert(bus_clash_count == 0);
        assert(pr[1].up && pr[1].bus == 3);
        assert((rp_cfg[3][PCI_PRIMARY_BUS / 4] & 0x00ffffffu) == 0x00030300u);
        assert(pr[2].up && pr[2].bus == 1);
        assert((rp_cfg[0][PCI_PRIMARY_BUS / 4] & 0x00ffffffu) == 0x00010100u);
    } else if (!strcmp(mode, "clear_bus_readback_fail")) {
        /* Stopped port 2 refuses to clear PCI_PRIMARY_BUS: clear_bus() must fail readback and
         * abort pcie_t6050_init() rather than letting a later port clash on ECAM. */
        port_present[0] = port_present[2] = port_present[3] = true;
        port_refclk_us[0] = port_refclk_us[2] = port_refclk_us[3] = 100;
        port_link_delay_us[2] = 10000;
        port_link_delay_us[3] = 20000;
        port_link_delay_us[0] = 30000;
        port_ep_silent[2] = true;
        port_bus_stuck[2] = true;
        init_common_hw();

        assert(pcie_t6050_init() < 0);
        assert(!pr[0].up && pr[0].bus == 0);
        assert(bus_clash_count == 0);
    } else if (!strcmp(mode, "one_stage_fail")) {
        /* Port 2 fails PERST# lock (storage clean), ports 3 and 0 still train in parallel */
        port_present[0] = port_present[2] = port_present[3] = true;
        port_refclk_us[0] = port_refclk_us[2] = port_refclk_us[3] = 100;
        port_perst_locked[2] = true;
        port_link_delay_us[3] = 20000;
        port_link_delay_us[0] = 35000;
        init_common_hw();

        assert(pcie_t6050_init() == 0);
        assert(!pr[0].up);
        assert(pr[1].up && pr[1].bus == 3);
        assert(pr[2].up && pr[2].bus == 1);
        u64 train_elapsed = now_us - port_ltssm_start_us[3];
        assert(train_elapsed >= 135000 && train_elapsed < 145000);
    } else if (!strcmp(mode, "smc_reset_fail")) {
        /* Port 0 fails SMC function-reset while port 2 succeeds: port 2 still settles and trains */
        port_present[0] = port_present[2] = true;
        port_has_smc_reset[0] = port_has_smc_reset[2] = true;
        port_smc_reset_fail[0] = true;
        port_refclk_us[0] = port_refclk_us[2] = 100;
        port_link_delay_us[2] = 15000;
        init_common_hw();

        assert(pcie_t6050_init() == 0);
        assert(pr[0].up && pr[0].bus == 2); /* port 2 up (port 0 RP still answers ECAM dev 0) */
        assert(!pr[2].up);                  /* port 0 left down after SMC reset failure */
        assert(mdelay_100_count == 1);      /* port 2 still got its 100 ms post-reset settle */
        assert(!port_stage_b_seen[0]);
    } else if (!strcmp(mode, "all_adopted")) {
        /* All present ports already trained: no reset, no refclk wait, no post-link settle */
        port_present[0] = port_present[2] = true;
        port_adopted[0] = port_adopted[2] = true;
        port_adopted_bus[0] = 1;
        port_adopted_bus[2] = 2;
        shared_phy_already_up = true;
        port_has_smc_reset[0] = true;
        init_common_hw();

        assert(pcie_t6050_init() == 0);
        assert(pr[0].up && pr[0].bus == 2);
        assert(pr[2].up && pr[2].bus == 1);
        assert(now_us == 0);
        assert(smc_reset_calls[0] == 0 && smc_reset_calls[2] == 0);
        assert(!port_stage_b_seen[0] && !port_stage_b_seen[2]);
    } else {
        fprintf(stderr, "unknown mode %s\n", mode);
        return 2;
    }

    assert(bus_clash_count == 0);
    puts("ok");
    return 0;
}
'''

    folder = tmp_path_factory.mktemp("pcie-t6050-parallel")
    bins = {}
    for label, flags in [("default", []), ("esp-stage2", ["-DESP_STAGE2=1"])]:
        c_file = folder / f"test_{label}.c"
        exe = folder / f"test_{label}"
        c_file.write_text(harness)
        # aura prints u64 as long; on macOS uint64_t is long long.
        subprocess.run(
            [*host_cc(), "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-Wno-unused-function",
             "-Wno-format", "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
             "-iquote", str(src), *flags, str(c_file), "-o", str(exe)],
            check=True,
        )
        bins[label] = exe
    return bins


@pytest.mark.parametrize("build", ["default", "esp-stage2"])
@pytest.mark.parametrize("mode", [
    "all_up",
    "one_timeout",
    "adopted_mixed",
    "storage_fail_on_stop",
    "storage_fail_after_f",
    "stage_f_fail_clears_bus",
    "stage_g_fail_clears_bus",
    "adopted_stage_g_fail_clears_bus",
    "adopted_bad_bus_clears_bus",
    "set_bus_partial_fail_clears_bus",
    "adopted_link_drop_clears_bus",
    "adopted_no_cap_clears_bus",
    "clear_bus_readback_fail",
    "one_stage_fail",
    "smc_reset_fail",
    "all_adopted",
])
def test_pcie_t6050_parallel(parallel_binaries, build, mode):
    out = subprocess.check_output([str(parallel_binaries[build]), mode], text=True)
    assert out.splitlines()[-1] == "ok"
