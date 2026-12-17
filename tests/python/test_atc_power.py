# SPDX-License-Identifier: GPL-2.0-only
"""Run the ATC3 PMGR2 resolver and power sequence on relocated synthetic registers."""

from pathlib import Path
import subprocess

from fdt_harness import definition
from host_compiler import host_cc


def test_atc_power(tmp_path):
    src = Path(__file__).resolve().parents[2] / "src"
    pmgr = (src / "pmgr.c").read_text()
    atc = (src / "dcp/atc_phy.c").read_text()

    def section(source, first, after):
        start = source.index(first)
        return source[start:source.index(after, start)]

    code = r'''
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "types.h"

typedef struct atc_phy atc_phy_t;
''' + section(atc, "#define ATC_CFG ", "struct atc_tunable {") + section(
        atc, "static const u32 gate_idle", "static int atc_tunable_check"
    ) + section(pmgr, "#define PMGR_FLAG_VIRTUAL", "static int pmgr_initialized") + r'''
static bool pmgr_u8id;
/* The DP names consume the full 16-byte field, without a terminator. */
#define DP_NAME(n) {'A','T','C','3','_','C','O','M','M','O','N','_','D','P','_',n}
static struct pmgr_device devices[] = {
    {.id2 = 10, .name = DP_NAME('1'), .group_and_offset = {.group = 1, .offset = 0x40}},
    {.id2 = 11, .name = "ATC3_USB_AON", .group_and_offset = {.group = 1, .offset = 0x10}},
    {.id2 = 12, .name = DP_NAME('0'), .group_and_offset = {.group = 1, .offset = 0x30}},
    {.id2 = 13, .flags = PMGR_FLAG_VIRTUAL, .u16id.parent = {11, 0}},
};
static u16 records[][18] ALIGNED(4) = {
    {1, 0, 1, 0, 10, 0xffff, 0xffff, 0xffff, 0, 202},
    {1, 0, 1, 0, 13, 0xffff, 0xffff, 0xffff, 0, 200},
    {1, 0, 1, 0, 12, 0xffff, 0xffff, 0xffff, 0, 201},
};
static u32 record_len = sizeof(records);
static struct pmgr_device *pmgr_devices = devices;
static u32 pmgr_devices_len = 4;
static u32 pmgr_ps_regs[] = {0, 0, 0, 2, 0x800, 0};
static u32 pmgr_ps_regs_len = sizeof(pmgr_ps_regs);
static bool pmgr_initialized = true, pmgr_use_group_and_offset = true;
static int pmgr_offset = 7, pmgr_path[] = {7};
static const void *adt;
static u32 virt_start = 170, phandle = 44, parent = 44, port, endpoint = 3;
static u64 xbar = 0x440074000, xbar_size = 0x4000;
static u32 services[] = {200, 58, 201, 202};
static u32 link[] = {0x20004, 0x20, 0x10, 4};
static u32 groups[] = {(11 << 16) | 0x20, 0x300, (15 << 16) | 0x1d, 0x400};
static u32 maps[] = {(15 << 16) | 1, (11 << 16) | 3};
static u64 bases[] = {0, 0x180000000, 0x220000000, 0x350000000};
static u64 sizes[] = {0, 0x3f00, 0x844, 0x354};
static u32 group_len = sizeof(groups), map_len = sizeof(maps), link_len = sizeof(link);
static u32 service_len = sizeof(services);

#define ADT_GETPROP(a, n, k, v) (*(v) = virt_start, sizeof(*(v)))
static int adt_path_offset_trace(const void *a, const char *path, int *trace)
{
    assert(a == adt);
    if (!strcmp(path, "/arm-io/atc3-dpxbar"))
        return trace[0] = 8;
    assert(!strcmp(path, "/arm-io/pmgr-child"));
    return trace[0] = 7;
}
static int adt_path_offset(const void *a, const char *path)
{
    assert(a == adt && !strcmp(path, "/arm-io/atc3-dpphy"));
    return 9;
}
static bool adt_is_compatible(const void *a, int node, const char *name)
{
    assert(a == adt);
    return (node == 8 && !strcmp(name, "atc-dpxbar,t8142")) ||
           (node == 9 && !strcmp(name, "atc-dpphy,t8152"));
}
static int adt_get_reg(const void *a, int *trace, const char *key, int i, u64 *base, u64 *size)
{
    assert(a == adt && !strcmp(key, "reg"));
    if (trace[0] == 8 && !i) {
        *base = xbar;
        *size = xbar_size;
        return 0;
    }
    assert(trace[0] == 7);
    if (i < 0 || i >= 4)
        return -1;
    *base = bases[i];
    *size = sizes[i];
    return 0;
}
static const void *adt_getprop(const void *a, int node, const char *key, u32 *len)
{
    assert(a == adt);
    if (node == 3 && !strcmp(key, "service-gates")) {
        *len = service_len;
        return services;
    }
    *len = sizeof(u32);
    if (node == 8 && !strcmp(key, "AAPL,phandle")) return &phandle;
    if (node == 9 && !strcmp(key, "dpxbar-parent")) return &parent;
    if (node == 9 && !strcmp(key, "dp-switch-dfp-port")) return &port;
    if (node == 9 && !strcmp(key, "dp-switch-dfp-endpoint")) return &endpoint;
    assert(node == 7);
    if (!strcmp(key, "service")) { *len = record_len; return records; }
    if (!strcmp(key, "reg-groups")) { *len = group_len; return groups; }
    if (!strcmp(key, "reg-maps")) { *len = map_len; return maps; }
    if (!strcmp(key, "atc-dp-link")) { *len = link_len; return link; }
    return NULL;
}

static const u64 expected[] = {0x220000810, 0x180003e00, 0x220000830, 0x220000840};
static u32 values[] = {0x300, 6, 0x244, 0x244};
static u32 order[8], count;
static bool fail_dp0;

static u32 read32(u64 addr)
{
    if (addr == expected[1] + 0xbc)
        return 1;
    for (int i = 0; i < 4; i++)
        if (addr == expected[i] + (i == 1 ? 0x80 : 0))
            return values[i];
    assert(0);
    return 0;
}
static void write32(u64 addr, u32 value)
{
    for (int i = 0; i < 4; i++) {
        if (addr != expected[i] + (i == 1 ? 0x90 : 0))
            continue;
        assert(count < 8);
        order[count++] = i;
        /* DP words preserve the previous actual-mode nibble in the request. */
        const u32 request[] = {0xf, 0, 0x4f, 0x4f};
        assert(value == gate_idle[i] || value == request[i]);
        values[i] = value == request[i] && i != 1 ? 0xff : value;
        return;
    }
    assert(0);
}
static int poll32(u64 addr, u32 mask, u32 want, u32 timeout)
{
    assert(timeout == ATC_TIMEOUT);
    if (fail_dp0 && addr == expected[2] && want == 0xf0)
        return -1;
    return (read32(addr) & mask) == want ? 0 : -1;
}
static u64 timeout_calculate(u32 n) { return n; }
static bool timeout_expired(u64 d) { return d != 0; }
static void udelay(u32 us) { (void)us; }
''' + "".join(definition(pmgr, sig) for sig in (
        "static u16 pmgr_adt_get_id(", "static int pmgr_find_device(",
        "static void pmgr_adt_get_parents(", "u64 pmgr_service_psreg(",
    )) + "".join(definition(atc, sig) for sig in (
        "static bool atc_crossbar_check(", "static u64 atc_group_reg(",
        "static bool atc_power_layout(", "static int atc_psd_wait(",
        "static int atc_gates_restore(", "static int atc_gates_enable(",
    )) + r'''
int main(void)
{
    atc_phy_t phy = {0};
    u64 base = 0x440000000;
#define RESOLVE() atc_power_layout(&phy.power, 3, 7, base)
#define REJECT(x, bad) do { __typeof__(x) saved = (x); (x) = (bad); \
                            assert(!RESOLVE()); (x) = saved; } while (0)
    assert(atc_crossbar_check(base));
    assert(!atc_crossbar_check(base + 4));
    xbar_size--;
    assert(!atc_crossbar_check(base));
    xbar_size++;
    parent++;
    assert(!atc_crossbar_check(base));
    parent--;
    assert(RESOLVE());
    assert(!memcmp(phy.power.gate_addr, expected, sizeof(expected)));
    assert(phy.power.dp_clock == 0x350000350);
    REJECT(pmgr_initialized, false);
    REJECT(pmgr_use_group_and_offset, false);
    REJECT(pmgr_offset, 5);
    REJECT(pmgr_ps_regs_len, 12);
    REJECT(pmgr_ps_regs[3], 9);
    REJECT(devices[0].flags, PMGR_FLAG_VIRTUAL);
    REJECT(devices[3].flags, 0);
    REJECT(virt_start, 58);
    REJECT(services[1], 55); /* another PHY's service, inside the same map */
    REJECT(services[2], 202);
    REJECT(services[2], 210);
    REJECT(record_len, sizeof(records) - 1);
    REJECT(records[0][0], 5);
    REJECT(records[0][4], 99);
    REJECT(records[0][5], 11);
    REJECT(records[0][9], 200);
    REJECT(devices[3].u16id.parent[0], 13);
    REJECT(devices[3].u16id.parent[1], 12);
    REJECT(service_len, 12);
    REJECT(group_len, 15);
    REJECT(map_len, 7);
    REJECT(link_len, 12);
    REJECT(link[0], 0);
    REJECT(link[1], 0xfffffff0);
    REJECT(link[2], 4);
    REJECT(link[2], 9);
    REJECT(link[3], 8);
    REJECT(groups[2], groups[0]); /* duplicate the link group */
    REJECT(maps[0], maps[1]); /* duplicate the link map */
    REJECT(groups[0], groups[2]);
    REJECT(maps[1], maps[0]);
    REJECT(maps[0], (15 << 16) | 8);
    REJECT(sizes[1], 0x3eff);
    REJECT(sizes[2], 0x843);
    REJECT(sizes[3], 0x353);
    REJECT(bases[1], UINT64_MAX - 0x3eff);
    REJECT(bases[2], 0);
    REJECT(bases[3], 1);
    REJECT(bases[3], expected[1] + 0x80 - 0x350);
    REJECT(bases[3], expected[2] - 0x350);
    REJECT(base, expected[1] + 4);
    REJECT(base, expected[0]);
    assert(!count && RESOLVE());

    values[3] = 0xff;
    assert(atc_gates_enable(&phy) && !count);
    values[3] = gate_idle[3];
    assert(!atc_gates_enable(&phy) && phy.gates == 4);
    assert(!atc_gates_restore(&phy) && !phy.gates);
    assert(count == 8 && !memcmp(order, (u32[]){0,1,2,3,3,2,1,0}, sizeof(order)));
    assert(!memcmp(values, gate_idle, sizeof(values)));

    count = 0;
    fail_dp0 = true;
    assert(atc_gates_enable(&phy) && !phy.gates);
    assert(count == 6 && !memcmp(order, (u32[]){0,1,2,2,1,0}, 6 * sizeof(u32)));
    assert(!memcmp(values, gate_idle, sizeof(values)));
}
'''
    exe = tmp_path / "atc-power"
    subprocess.run([*host_cc(), "-DESP_STAGE2", "-Wall", "-Wextra", "-Werror", "-std=gnu11",
                    "-iquote", str(src), "-x", "c", "-", "-o", str(exe)],
                   input=code, text=True, check=True)
    subprocess.run([str(exe)], check=True)
