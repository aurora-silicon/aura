/* SPDX-License-Identifier: GPL-2.0-only */

/*
 * J714s (T6050, board_id 0x08) Genesys Logic GL9755 SDXC card reader
 * (apcie0 port 1, 00:01.0 -> 02:00.0, 17a0:9755) EL2 pass-through.
 *
 * Keeps dart-apcie1 (dart,t8110) carrier-owned with a 4-level identity map
 * strictly confined to guest RAM [ram_base, ram_end), and exposes GL9755 to
 * Windows pci.sys via a synthetic single-bus ECAM hook at 0xF90000000
 * (00:00.0 -> physical 02:00.0) so it never collides with Port 0 (N1).
 */

#include "hv_sdxc_t6050.h"
#include "adt.h"
#include "cpu_regs.h"
#include "exception.h"
#include "hv.h"
#include "hv_usb_dart.h"
#include "malloc.h"
#include "memory.h"
#include "pcie_port.h"
#include "smc.h"
#include "soc.h"
#include "string.h"
#include "t6050_n1.h"
#include "tunables.h"
#include "utils.h"

#define T6050_BOARD_J714S 0x08

#define T6050_APCIE_PATH   "/arm-io/apcie0"
#define T6050_BRIDGE1_PATH "/arm-io/apcie0/pci-bridge1"
#define T6050_SDREADER_PATH "/arm-io/apcie0/pci-bridge1/pcie-sdreader"
#define T6050_DART1_PATH   "/arm-io/dart-apcie1"
#define T6050_GPIO0_PATH   "/arm-io/gpio0"

/* /arm-io/apcie0 reg[] indices for port 1 (verified from live J714s ADT) */
#define APCIE0_REG_ECAM      0
#define APCIE0_REG_PORT1     22 /* 0x411028000 +0x8000 */
#define APCIE0_REG_PORT1_PHY 24 /* 0x417014000 +0x4000 */
#define APCIE0_REG_PORT1_I2A 25 /* 0x411024000 +0x4000 */

/* Port registers */
#define PORT_CLKRST    0x0a8
#define PORT_LINKSTS   0x208
#define PORT_STATUS    0x804
#define PORT_RID2SID   0x3000
#define PORT_RID2SID_V BIT(31)

/* Root port DBI / PCI config */
#define DBI_GEN3_EQ         0x194
#define DBI_LINK_WIDTH      0x710
#define DBI_GEN2_CTRL       0x80c
#define DBI_SHADOW_SEL      0x890
#define DBI_RO_WR_EN        0x8bc
#define PCI_CAPABILITY_LIST 0x34
#define PCI_CAP_ID_EXP      0x10
#define PCI_EXP_LNKCAP      0x0c
#define PCI_EXP_LNKCTL      0x10
#define PCI_EXP_LNKCTL2     0x30

#define GPIO_PERST_MASK  0x27fU
#define GPIO_PERST_LOW   0x202U
#define GPIO_PERST_LOCK  BIT(21)
#define GPIO_FOURCC_GPIO 0x4750494fU /* "OIPG" */

/* T8110 DART registers */
#define DART_PARAMS1         0x000
#define DART_PARAMS3         0x008
#define DART_PARAMS4         0x00c
#define DART_TLB_CMD         0x080
#define DART_ERROR           0x100
#define DART_PROTECT         0x200
#define DART_ENABLE_STREAMS  0xc00
#define DART_DISABLE_STREAMS 0xc20
#define DART_TCR(sid)        (0x1000 + 4u * (sid))
#define DART_TTBR(sid)       (0x1400 + 4u * (sid))
#define DART_EXCEPTION       0x4000

/* Up to 1024 16 KiB tables (16 MiB arena): covers 32 GiB RAM (24 GiB uses ~722 tables). */
#define SDXC_DART_MAX_TABLES 1024u
#define SDXC_DART_PTES       USB_DART_PTES
#define SDXC_DART_TABLE_SZ   (SDXC_DART_PTES * sizeof(u64))
#define SDXC_DART_IAS_LIMIT  (1UL << USB_DART_IAS)
#define SDXC_DART_L2_SPAN    (1UL << USB_DART_L2_SHIFT)

#define GL9755_VENDOR_DEVICE 0x975517a0u
#define SDXC_SID             0u
#define SDXC_RID             0x0200u /* bus 2, dev 0, fn 0 */

static bool sdxc_ready;
static bool sdxc_attempted;
static u64 sdxc_ecam_base;
static u64 sdxc_rc_ecam;
static u64 sdxc_ep_ecam;
static u64 sdxc_port_base;
static u64 sdxc_phy_base;
static u64 sdxc_i2axi_base;
static u64 sdxc_dart_base;
static u32 sdxc_dart_ver;
static u64 sdxc_perst_pad;
static bool sdxc_dart_active;

static int sdxc_guarded_read32(u64 addr, u32 *out)
{
    enum exc_guard_t saved = exc_guard;
    int before = exc_count;
    exc_guard = GUARD_MARK | GUARD_SILENT;
    *out = read32(addr);
    sysop("dsb sy");
    sysop("isb");
    exc_guard = saved;
    return exc_count == before ? 0 : -1;
}

static int sdxc_rmw_check(const char *what, u64 addr, u32 clear, u32 set)
{
    u32 old = read32(addr);
    write32(addr, (old & ~clear) | set);
    u32 v = read32(addr);
    if ((v & (clear | set)) != set) {
        printf("HV: T6050 SDXC: %s: 0x%llx 0x%08x -> 0x%08x\n", what, (unsigned long long)addr, old,
               v);
        return -1;
    }
    return 0;
}

static int sdxc_wait_mask(const char *what, u64 addr, u32 mask, u32 want, u32 ms)
{
    u64 timeout = timeout_calculate(ms * 1000);
    u32 v;
    while (true) {
        v = read32(addr);
        if ((v & mask) == want)
            return 0;
        if (timeout_expired(timeout)) {
            printf("HV: T6050 SDXC: timeout %s: 0x%llx = 0x%08x after %u ms\n", what,
                   (unsigned long long)addr, v, ms);
            return -1;
        }
        udelay(10);
    }
}

static int sdxc_adt_get_reg(const char *path, int idx, u64 *addr, u64 *size)
{
    int offsets[8];
    if (adt_path_offset_trace(adt, path, offsets) < 0)
        return -1;
    return adt_get_reg(adt, offsets, "reg", idx, addr, size);
}

static int sdxc_resolve_adt(void)
{
    int apcie = adt_path_offset(adt, T6050_APCIE_PATH);
    int bridge = adt_path_offset(adt, T6050_BRIDGE1_PATH);
    int reader = adt_path_offset(adt, T6050_SDREADER_PATH);
    int dart = adt_path_offset(adt, T6050_DART1_PATH);
    int gpio = adt_path_offset(adt, T6050_GPIO0_PATH);

    if (apcie < 0 || bridge < 0 || reader < 0 || dart < 0 || gpio < 0)
        return -1;
    if (!adt_is_compatible(adt, apcie, "apcie,t6050") ||
        !adt_is_compatible(adt, dart, "dart,t8110"))
        return -1;

    u64 ecam_sz = 0, port_sz = 0, phy_sz = 0, i2a_sz = 0, dart_sz = 0;
    u64 gpio_base = 0, gpio_sz = 0;
    if (sdxc_adt_get_reg(T6050_APCIE_PATH, APCIE0_REG_ECAM, &sdxc_ecam_base, &ecam_sz) < 0 ||
        sdxc_adt_get_reg(T6050_APCIE_PATH, APCIE0_REG_PORT1, &sdxc_port_base, &port_sz) < 0 ||
        sdxc_adt_get_reg(T6050_APCIE_PATH, APCIE0_REG_PORT1_PHY, &sdxc_phy_base, &phy_sz) < 0 ||
        sdxc_adt_get_reg(T6050_APCIE_PATH, APCIE0_REG_PORT1_I2A, &sdxc_i2axi_base, &i2a_sz) < 0 ||
        sdxc_adt_get_reg(T6050_DART1_PATH, 0, &sdxc_dart_base, &dart_sz) < 0 ||
        sdxc_adt_get_reg(T6050_GPIO0_PATH, 0, &gpio_base, &gpio_sz) < 0)
        return -1;

    if (ecam_sz < 0x300000UL || port_sz < 0x4000UL || phy_sz < 0x1000UL || i2a_sz < 0x84UL ||
        dart_sz < 0x4100UL)
        return -1;

    u32 perst_len = 0;
    const u32 *perst = adt_getprop(adt, bridge, "function-perst", &perst_len);
    if (!perst || perst_len < 16 || perst[1] != GPIO_FOURCC_GPIO)
        return -1;
    u32 perst_pin = perst[2];
    if (perst_pin * 4UL + 4UL > gpio_sz)
        return -1;

    sdxc_perst_pad = gpio_base + 4UL * perst_pin;
    sdxc_rc_ecam = sdxc_ecam_base + (1UL << 15); /* 00:01.0 */
    sdxc_ep_ecam = sdxc_ecam_base + (2UL << 20); /* 02:00.0 (bus 2, disjoint from N1 bus 1) */
    return 0;
}

static int sdxc_find_pcie_cap(u64 rp)
{
    u32 cap = read32(rp + PCI_CAPABILITY_LIST) & 0xfc;
    for (int i = 0; i < 48 && cap >= 0x40 && !(cap & 3); i++) {
        u32 hdr = read32(rp + cap);
        if ((hdr & 0xff) == PCI_CAP_ID_EXP)
            return (int)cap;
        cap = (hdr >> 8) & 0xfc;
    }
    return -1;
}

static int sdxc_apply_shadows(int bridge)
{
    static const struct {
        u32 sel;
        const char *prop;
    } shadows[] = {
        {0, "pcie-rc-gen3-shadow-tunables"},
        {1u << 24, "pcie-rc-gen4-shadow-tunables"},
        {0, "pcie-rc-gen5-shadow-tunables"},
    };
    for (size_t i = 0; i < ARRAY_SIZE(shadows); i++) {
        u32 len = 0;
        if (!adt_getprop(adt, bridge, shadows[i].prop, &len) || !len)
            continue;
        if (sdxc_rmw_check("shadow select", sdxc_rc_ecam + DBI_SHADOW_SEL, 3u << 24,
                           shadows[i].sel) ||
            tunables_apply_local_addr(T6050_BRIDGE1_PATH, shadows[i].prop, sdxc_rc_ecam) < 0)
            return -1;
    }
    return 0;
}

static int sdxc_train_port1(void)
{
    static const u32 port_reset[][2] = {
        {0x088, 0x110},   {0x100, 0xffffffff}, {0x148, 0xffffffff}, {0x210, 0xffffffff},
        {0x080, 0},       {0x084, 0},          {0x104, 0xffffffff}, {0x124, 0x100},
        {0x16c, 0},       {0x13c, 0},          {0x800, 0x100100},   {0x808, 0x1001ff},
        {0x82c, 0x10000}, {0x130, 0x03020000}, {0x140, 0x10},       {0x144, 0x253770},
        {0x21c, 0},       {0x834, 0},          {0x83c, 0},
    };
    int bridge = adt_path_offset(adt, T6050_BRIDGE1_PATH);
    if (bridge < 0)
        return -1;

    /* Assert PERST# low before port reset. */
    u32 pad = 0;
    if (sdxc_guarded_read32(sdxc_perst_pad, &pad) < 0 || (pad & GPIO_PERST_LOCK))
        return -1;
    write32(sdxc_perst_pad, (pad & ~GPIO_PERST_MASK) | GPIO_PERST_LOW);
    udelay(1000);

    enum exc_guard_t saved = exc_guard;
    int before = exc_count;
    int ret = -1;
    exc_guard = GUARD_MARK | GUARD_SILENT;

    for (size_t i = 0; i < ARRAY_SIZE(port_reset); i++)
        write32(sdxc_port_base + port_reset[i][0], port_reset[i][1]);
    for (u32 i = 0; i < 16; i++)
        write32(sdxc_port_base + PORT_RID2SID + 4u * i, 0);

    if (tunables_apply_local_addr(T6050_BRIDGE1_PATH, "apcie-config-tunables", sdxc_port_base) < 0)
        goto out;
    if (sdxc_rmw_check("APPCLK", sdxc_port_base + PORT_APPCLK, 0, BIT(0)))
        goto out;
    {
        u64 timeout = timeout_calculate(10 * 1000);
        while ((read32(sdxc_port_base + PORT_CLKRST) & (BIT(0) | BIT(16))) == (BIT(0) | BIT(16))) {
            if (timeout_expired(timeout))
                goto out;
            udelay(10);
        }
    }
    if (sdxc_rmw_check("int reset bit 0", sdxc_port_base + PORT_INT_RESET, 0, BIT(0)) ||
        sdxc_wait_mask("clk/rst bit 0", sdxc_port_base + PORT_CLKRST, BIT(0), BIT(0), 20) ||
        sdxc_rmw_check("int reset bit 16 clear", sdxc_port_base + PORT_INT_RESET, BIT(16), 0) ||
        sdxc_wait_mask("port ready", sdxc_port_base + PORT_STATUS, BIT(0), BIT(0), 250) ||
        sdxc_rmw_check("APPCLK bit 8", sdxc_port_base + PORT_APPCLK, 0, BIT(8)) ||
        sdxc_wait_mask("port not busy", sdxc_port_base + PORT_LINKSTS, BIT(2), 0, 250))
        goto out;

    int cap = sdxc_find_pcie_cap(sdxc_rc_ecam);
    if (cap < 0)
        goto out;
    if (sdxc_rmw_check("DBI write enable", sdxc_rc_ecam + DBI_RO_WR_EN, 0, BIT(0)))
        goto out;
    if (tunables_apply_local_addr(T6050_BRIDGE1_PATH, "pcie-rc-tunables", sdxc_rc_ecam) < 0 ||
        sdxc_apply_shadows(bridge) < 0) {
        clear32(sdxc_rc_ecam + DBI_RO_WR_EN, BIT(0));
        goto out;
    }
    if (sdxc_rmw_check("Gen3 EQ", sdxc_rc_ecam + DBI_GEN3_EQ, 0, BIT(0))) {
        clear32(sdxc_rc_ecam + DBI_RO_WR_EN, BIT(0));
        goto out;
    }
    /* GL9755 initial link speed = Gen1 x1 (max Gen2 x1) */
    u16 lnkctl2 = read16(sdxc_rc_ecam + cap + PCI_EXP_LNKCTL2);
    write16(sdxc_rc_ecam + cap + PCI_EXP_LNKCTL2, (lnkctl2 & ~0xfU) | 1U);
    if (sdxc_rmw_check("link width 1", sdxc_rc_ecam + DBI_LINK_WIDTH, 0x3fU << 16, 1U << 16) ||
        sdxc_rmw_check("lanes 1", sdxc_rc_ecam + DBI_GEN2_CTRL, 0x1fU << 8, 1U << 8) ||
        sdxc_rmw_check("link cap x1", sdxc_rc_ecam + cap + PCI_EXP_LNKCAP, 0x3fU << 4, 1U << 4) ||
        sdxc_rmw_check("DBI write lock", sdxc_rc_ecam + DBI_RO_WR_EN, BIT(0), 0))
        goto out;
    write16(sdxc_rc_ecam + cap + PCI_EXP_LNKCTL,
            read16(sdxc_rc_ecam + cap + PCI_EXP_LNKCTL) | 0x400U);
    if (sdxc_rmw_check("speed change", sdxc_rc_ecam + DBI_GEN2_CTRL, 0, BIT(17)))
        goto out;
    write32(sdxc_i2axi_base + 0x80, 1);

    /* Refclk buffer on Port 1 lane PHY */
    if (read32(sdxc_phy_base) & BIT(28))
        goto out;
    if (sdxc_rmw_check("lane clk0 req", sdxc_phy_base, 0, BIT(0)) ||
        sdxc_wait_mask("lane clk0 ack", sdxc_phy_base, BIT(2), BIT(2), 50) ||
        sdxc_rmw_check("lane clk1 req", sdxc_phy_base, 0, BIT(1)) ||
        sdxc_wait_mask("lane clk1 ack", sdxc_phy_base, BIT(3), BIT(3), 50) ||
        sdxc_rmw_check("lane bit 4 clear", sdxc_phy_base, BIT(4), 0))
        goto out;
    mdelay(1);
    if (sdxc_rmw_check("lane bit 9", sdxc_phy_base, 0, BIT(9)) ||
        sdxc_rmw_check("lane bit 10", sdxc_phy_base, 0, BIT(10)))
        goto out;
    udelay(1000);

    /* Release PERST# */
    u32 old_pad = read32(sdxc_perst_pad);
    if (old_pad & GPIO_PERST_LOCK)
        goto out;
    u32 want_pad = (old_pad & ~GPIO_PERST_MASK) | GPIO_PERST_LOW | 1U;
    write32(sdxc_perst_pad, want_pad);
    if ((read32(sdxc_perst_pad) ^ want_pad) & GPIO_PERST_MASK)
        goto out;

    /* Start LTSSM and wait for link up */
    if (sdxc_rmw_check("LTSSM start", sdxc_port_base + PORT_LTSSMCTL, 0, BIT(0)) ||
        sdxc_wait_mask("link up", sdxc_port_base + PORT_LINKSTS, BIT(0), BIT(0), 1000))
        goto out;

    /* Assign secondary/subordinate bus 2 and 1 MiB BAR window [0x81000000, 0x810FFFFF] */
    write32(sdxc_rc_ecam + 0x18, 0x00020200u);
    write32(sdxc_rc_ecam + 0x20, 0x81008100u);
    write32(sdxc_rc_ecam + 0x24, 0x0000fff0u);
    write16(sdxc_rc_ecam + 0x04, 0x0006u); /* MSE | BME on RC */
    mdelay(100);

    u32 linksts = read32(sdxc_port_base + PORT_LINKSTS);
    u32 rc_id = read32(sdxc_rc_ecam);
    u32 ep_id = read32(sdxc_ep_ecam);
    if (ep_id != GL9755_VENDOR_DEVICE) {
        printf("HV: T6050 SDXC: unexpected EP ID 0x%08x (RC 0x%08x linksts 0x%x)\n", ep_id, rc_id,
               linksts);
        goto out;
    }

    /* Probe BAR0 cleanly and leave BME/MSE clear for pci.sys. */
    write16(sdxc_ep_ecam + 0x04, 0x0000u);
    write32(sdxc_ep_ecam + 0x10, 0xffffffffu);
    u32 bar0_mask = read32(sdxc_ep_ecam + 0x10);
    write32(sdxc_ep_ecam + 0x14, 0xffffffffu);
    u32 bar1_mask = read32(sdxc_ep_ecam + 0x14);
    write32(sdxc_ep_ecam + 0x10, HV_SDXC_T6050_BAR_BUS);
    write32(sdxc_ep_ecam + 0x14, 0u);

    /* Program RID2SID[0]: 02:00.0 -> SID 0 */
    u32 r2s = PORT_RID2SID_V | (SDXC_SID << 16) | SDXC_RID;
    write32(sdxc_port_base + PORT_RID2SID, r2s);
    u32 r2s_rb = read32(sdxc_port_base + PORT_RID2SID);

    sysop("dsb sy");
    sysop("isb");
    if (exc_count == before && (linksts & BIT(0)) && r2s_rb == r2s) {
        printf("HV: T6050 SDXC: link up (0x%x) GL9755 %04x:%04x BAR0_MASK=%08x/%08x "
               "RID2SID=%08x\n",
               linksts, ep_id & 0xffff, ep_id >> 16, bar0_mask, bar1_mask, r2s_rb);
        ret = 0;
    }
out:
    exc_guard = saved;
    return ret;
}

static int sdxc_t8110_tlbi(u32 sid)
{
    u32 cmd = 0x100u | (sid & 0xffu) | (sdxc_dart_ver >= 0x202u ? 0x8000u : 0u);
    if (poll32(sdxc_dart_base + DART_TLB_CMD, BIT(31), 0, 100000))
        return -1;
    write32(sdxc_dart_base + DART_TLB_CMD, cmd);
    sysop("dsb sy");
    return poll32(sdxc_dart_base + DART_TLB_CMD, BIT(31), 0, 100000) ? -1 : 0;
}

static int sdxc_build_identity_map(u64 start, u64 end, u64 **out_arena, u32 *out_n, u32 *out_ttbr)
{
    if (start >= end || end > SDXC_DART_IAS_LIMIT ||
        ((start | end) & (USB_DART_PAGE - 1)))
        return -1;

    u64 l1_first = start >> USB_DART_L1_SHIFT;
    u64 l1_count = ((end - 1) >> USB_DART_L1_SHIFT) - l1_first + 1;
    u64 blk_first = start >> USB_DART_L2_SHIFT;
    u64 blk_last = (end - 1) >> USB_DART_L2_SHIFT;
    u64 leaves = blk_last - blk_first + 1;
    u64 need = 1 + l1_count + leaves;
    if (need > SDXC_DART_MAX_TABLES) {
        printf("HV: T6050 SDXC: RAM [0x%lx, 0x%lx) needs %llu tables (max %u)\n", start, end,
               (unsigned long long)need, SDXC_DART_MAX_TABLES);
        return -1;
    }

    size_t bytes = (size_t)need * SDXC_DART_TABLE_SZ;
    u64 *arena = memalign(USB_DART_PAGE, bytes);
    if (!arena)
        return -1;
    u64 arena_pa = (u64)arena;
    if (arena_pa >= SDXC_DART_IAS_LIMIT || bytes > SDXC_DART_IAS_LIMIT - arena_pa ||
        (arena_pa < end && arena_pa + bytes > start)) {
        printf("HV: T6050 SDXC: DART arena [0x%lx, +0x%zx) overlaps guest RAM or >42b\n", arena_pa,
               bytes);
        free(arena);
        return -1;
    }

    memset(arena, 0, bytes);
    u64 *root = arena;
    u64 idx_mask = SDXC_DART_PTES - 1;
    for (u64 blk = blk_first; blk <= blk_last; blk++) {
        u64 l1_idx = blk >> (USB_DART_L1_SHIFT - USB_DART_L2_SHIFT);
        u64 l2_slot = 1 + (l1_idx - l1_first);
        u64 leaf_slot = 1 + l1_count + (blk - blk_first);
        u64 *l2 = arena + l2_slot * SDXC_DART_PTES;
        u64 *leaf = arena + leaf_slot * SDXC_DART_PTES;

        root[l1_idx & idx_mask] = usb_dart_table_pte(arena_pa + l2_slot * SDXC_DART_TABLE_SZ);
        l2[blk & idx_mask] = usb_dart_table_pte(arena_pa + leaf_slot * SDXC_DART_TABLE_SZ);

        u64 lo = blk << USB_DART_L2_SHIFT;
        u64 hi = lo + SDXC_DART_L2_SPAN;
        if (lo < start)
            lo = start;
        if (hi > end)
            hi = end;
        for (u64 pa = lo; pa < hi; pa += USB_DART_PAGE)
            leaf[(pa >> USB_DART_LEAF_SHIFT) & idx_mask] = usb_dart_leaf_pte(pa);
    }

    u32 ttbr = 0;
    if (usb_dart_self_check(arena, arena_pa, (u32)need, arena_pa, start, end) ||
        usb_dart_ttbr(arena_pa, &ttbr)) {
        free(arena);
        return -1;
    }
    dc_cvac_range(arena, bytes);
    sysop("dsb sy");

    *out_arena = arena;
    *out_n = (u32)need;
    *out_ttbr = ttbr;
    return 0;
}

static int sdxc_setup_dart(u64 ram_base, u64 ram_end)
{
    u32 p1 = 0, p3 = 0, p4 = 0, prot = 0;
    if (sdxc_guarded_read32(sdxc_dart_base + DART_PARAMS1, &p1) < 0 ||
        sdxc_guarded_read32(sdxc_dart_base + DART_PARAMS3, &p3) < 0 ||
        sdxc_guarded_read32(sdxc_dart_base + DART_PARAMS4, &p4) < 0 ||
        sdxc_guarded_read32(sdxc_dart_base + DART_PROTECT, &prot) < 0)
        return -1;

    u32 ver = p3 & 0xffffu;
    u32 sids = p4 & 0x1ffu;
    if (((p1 >> 24) & 0xfu) != 14u || ((p3 >> 24) & 63u) != 42u || ((p3 >> 16) & 63u) < 36u ||
        ver < 0x100u || ver >= 0x300u || sids <= SDXC_SID || (prot & 1u)) {
        printf("HV: T6050 SDXC: dart-apcie1 params rejected (p1=%#x p3=%#x p4=%#x prot=%#x)\n", p1,
               p3, p4, prot);
        return -1;
    }
    sdxc_dart_ver = ver;

    u64 *arena = NULL;
    u32 n = 0, ttbr = 0;
    if (sdxc_build_identity_map(ram_base, ram_end, &arena, &n, &ttbr) < 0)
        return -1;

    write32(sdxc_dart_base + DART_DISABLE_STREAMS, 0xffffffffu);
    write32(sdxc_dart_base + DART_TTBR(SDXC_SID), ttbr);
    write32(sdxc_dart_base + DART_TCR(SDXC_SID), USB_DART_TCR_ON);
    sysop("dsb sy");
    if (sdxc_t8110_tlbi(SDXC_SID) < 0) {
        printf("HV: T6050 SDXC: dart-apcie1 TLBI failed\n");
        write32(sdxc_dart_base + DART_TCR(SDXC_SID), 0);
        write32(sdxc_dart_base + DART_TTBR(SDXC_SID), 0);
        free(arena);
        return -1;
    }
    write32(sdxc_dart_base + DART_ENABLE_STREAMS, BIT(SDXC_SID));
    sysop("dsb sy");

    u32 en = read32(sdxc_dart_base + DART_ENABLE_STREAMS);
    u32 tcr_rb = read32(sdxc_dart_base + DART_TCR(SDXC_SID));
    u32 ttbr_rb = read32(sdxc_dart_base + DART_TTBR(SDXC_SID));
    if ((en & BIT(SDXC_SID)) == 0 || tcr_rb != USB_DART_TCR_ON || ttbr_rb != ttbr) {
        printf("HV: T6050 SDXC: dart-apcie1 verify failed (en=%#x tcr=%#x ttbr=%#x)\n", en, tcr_rb,
               ttbr_rb);
        write32(sdxc_dart_base + DART_DISABLE_STREAMS, BIT(SDXC_SID));
        write32(sdxc_dart_base + DART_TCR(SDXC_SID), 0);
        write32(sdxc_dart_base + DART_TTBR(SDXC_SID), 0);
        free(arena);
        return -1;
    }

    sdxc_dart_active = true;
    printf("HV: T6050 SDXC: dart-apcie1 (0x%lx v%x) SID %u identity map [0x%lx, 0x%lx) "
           "(%u tables, TTBR 0x%x)\n",
           sdxc_dart_base, ver, SDXC_SID, ram_base, ram_end, n, ttbr);
    return 0;
}

static bool sdxc_ecam_hook(struct exc_info *ctx, u64 addr, u64 *val, bool write, int width)
{
    UNUSED(ctx);
    u64 off = addr - HV_SDXC_T6050_ECAM_BASE;

    /* Only synthetic 00:00.0 (offset 0x000..0xFFF) maps to physical 02:00.0 (GL9755). */
    if (off >= 0x1000UL || !sdxc_ready) {
        if (!write) {
            val[0] = ~0ULL;
            if (width > 3)
                val[1] = ~0ULL;
        }
        return true;
    }

    u64 pa = sdxc_ep_ecam + off;
    if (write) {
        switch (width) {
            case 0:
                write8(pa, (u8)val[0]);
                break;
            case 1:
                write16(pa, (u16)val[0]);
                break;
            case 2:
                write32(pa, (u32)val[0]);
                break;
            case 3:
                write32(pa, (u32)val[0]);
                if (off + 4UL < 0x1000UL)
                    write32(pa + 4UL, (u32)(val[0] >> 32));
                break;
            default:
                break;
        }
    } else {
        switch (width) {
            case 0:
                val[0] = read8(pa);
                break;
            case 1:
                val[0] = read16(pa);
                break;
            case 2:
                val[0] = read32(pa);
                break;
            case 3: {
                u64 lo = read32(pa);
                u64 hi = (off + 4UL < 0x1000UL) ? read32(pa + 4UL) : 0xffffffffULL;
                val[0] = lo | (hi << 32);
                break;
            }
            default:
                val[0] = ~0ULL;
                break;
        }
    }
    return true;
}

int hv_sdxc_t6050_prepare(u64 guest_ram_base, u64 guest_ram_size)
{
    if (chip_id != T6050 || board_id != T6050_BOARD_J714S)
        return 0;
    if (sdxc_ready || sdxc_attempted)
        return 0;
    sdxc_attempted = true;

    u64 ram_base = ALIGN_DOWN(guest_ram_base, USB_DART_PAGE);
    u64 ram_end = ALIGN_UP(guest_ram_base + guest_ram_size, USB_DART_PAGE);
    if (!guest_ram_size || ram_end <= ram_base) {
        printf("HV: T6050 SDXC: invalid guest RAM window\n");
        return 0;
    }

    if (sdxc_resolve_adt() < 0) {
        printf("HV: T6050 SDXC: ADT probe skipped/missing\n");
        return 0;
    }

    if (hv_t6050_apcie0_shared_prep() < 0) {
        printf("HV: T6050 SDXC: apcie0 shared prep failed\n");
        return 0;
    }

    /* Power the SD reader rail while EL2 owns SMC (before guest entry). */
    (void)smc_adt_function_set(T6050_SDREADER_PATH, "function-sd_pwr_en", 1, 50);

    if (sdxc_train_port1() < 0) {
        printf("HV: T6050 SDXC: port 1 link training failed; leaving disabled\n");
        return 0;
    }

    if (sdxc_setup_dart(ram_base, ram_end) < 0) {
        printf("HV: T6050 SDXC: dart-apcie1 setup failed; leaving disabled\n");
        return 0;
    }

    if (hv_map_hw(HV_SDXC_T6050_BAR_CPU, HV_SDXC_T6050_BAR_CPU, HV_SDXC_T6050_BAR_SIZE) < 0) {
        hv_sdxc_t6050_teardown("BAR stage-2 map failed");
        return -1;
    }
    if (hv_map_hook(HV_SDXC_T6050_ECAM_BASE, sdxc_ecam_hook, HV_SDXC_T6050_ECAM_SIZE) < 0) {
        hv_sdxc_t6050_teardown("ECAM hook failed");
        return -1;
    }

    sdxc_ready = true;
    printf("HV: T6050 SDXC: ready (synthetic ECAM 0x%lx -> 02:00.0, BAR 0x%lx +0x%lx)\n",
           HV_SDXC_T6050_ECAM_BASE, HV_SDXC_T6050_BAR_CPU, HV_SDXC_T6050_BAR_SIZE);
    return 0;
}

bool hv_sdxc_t6050_ready(void)
{
    return sdxc_ready;
}

void hv_sdxc_t6050_teardown(const char *why)
{
    if (!sdxc_ready && !sdxc_dart_active)
        return;

    sdxc_ready = false;
    if (sdxc_ep_ecam) {
        enum exc_guard_t saved = exc_guard;
        exc_guard = GUARD_MARK | GUARD_SILENT;
        write16(sdxc_ep_ecam + 0x04, 0x0000u);
        sysop("dsb sy");
        exc_guard = saved;
    }
    if (sdxc_port_base)
        write32(sdxc_port_base + PORT_RID2SID, 0);
    if (sdxc_dart_active && sdxc_dart_base) {
        u32 exc = read32(sdxc_dart_base + DART_EXCEPTION);
        write32(sdxc_dart_base + DART_DISABLE_STREAMS, BIT(SDXC_SID));
        write32(sdxc_dart_base + DART_TCR(SDXC_SID), 0);
        write32(sdxc_dart_base + DART_TTBR(SDXC_SID), 0);
        (void)sdxc_t8110_tlbi(SDXC_SID);
        sdxc_dart_active = false;
        printf("HV: T6050 SDXC: torn down (%s), dart-apcie1 exc=0x%x\n", why ? why : "exit", exc);
    }
}
