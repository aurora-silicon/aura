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
#include "smp.h"
#include "adt.h"
#include "cpu_regs.h"
#include "exception.h"
#include "hv.h"
#include "malloc.h"
#include "memory.h"
#include "pcie_port.h"
#include "smc.h"
#include "soc.h"
#include "string.h"
#include "t6050_n1.h"
#include "tunables.h"
#include "utils.h"
#include "windows_compat.h"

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
#define DART_PARAMS2         0x004
#define DART_PARAMS3         0x008
#define DART_PARAMS4         0x00c
#define DART_TLB_CMD         0x080
#define DART_ERROR           0x100
#define DART_PROTECT         0x200
#define DART_CTC_FLUSH       0x600
#define DART_ENABLE_STREAMS  0xc00
#define DART_DISABLE_STREAMS 0xc20
#define DART_TCR(sid)        (0x1000 + 4u * (sid))
#define DART_TTBR(sid)       (0x1400 + 4u * (sid))
#define DART_TCR_BYPASS      (BIT(1) | BIT(2))
#define DART_EXCEPTION       0x4000

/* 4-level T8110 DART identity page table layout (16 KiB pages, 42-bit IAS). */
#define SDXC_DART_PAGE        0x4000UL
#define SDXC_DART_PTES        2048u
#define SDXC_DART_IAS         42
#define SDXC_DART_L1_SHIFT    36
#define SDXC_DART_L2_SHIFT    25
#define SDXC_DART_LEAF_SHIFT  14
#define SDXC_DART_PTE_VALID   0x1UL
#define SDXC_DART_PTE_FLAGS   0xeUL                /* NO_READ | NO_WRITE | NO_CACHE */
#define SDXC_DART_PTE_ADDR    0x0000003ffffffc00UL /* GENMASK(37, 10) */
#define SDXC_DART_PTE_SP_END  0x000fff0000000000UL /* GENMASK(51, 40) */
#define SDXC_DART_PTE_SP_STRT 0xfff0000000000000UL /* GENMASK(63, 52) */
#define SDXC_DART_TCR_ON      0x9u                 /* TRANSLATE_ENABLE | FOUR_LEVEL */

/* Up to 4096 16 KiB tables (covers up to 128 GiB RAM; 24 GiB allocates ~722 tables). */
#define SDXC_DART_MAX_TABLES 4096u
#define SDXC_DART_TABLE_SZ   (SDXC_DART_PTES * sizeof(u64))
#define SDXC_DART_IAS_LIMIT  (1UL << SDXC_DART_IAS)
#define SDXC_DART_L2_SPAN    (1UL << SDXC_DART_L2_SHIFT)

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
    /* Mixed MMIO reads and writes: use GUARD_SKIP so faulting stores never clobber Rt. */
    exc_guard = GUARD_SKIP | GUARD_SILENT;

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

    /* Arm apcie0 port 1 MSI bridge for FEAT_NV2 GICv2m (SPIs 208..239)
     * and bare-metal EL1 native AIC3 (MessageData 0..31).
     * On T6050 apcie0 (GP PCIe), PORT_MSIADDR is 32-bit at 0x16C (0x168 is RO-0). */
    write32(sdxc_port_base + PORT_MSICFG, 0u);
    write32(sdxc_port_base + PORT_MSIMAP + 4u * 255u, 0xffffffffu);
    u32 msimap255_mask = read32(sdxc_port_base + PORT_MSIMAP + 4u * 255u);
    write32(sdxc_port_base + PORT_MSIMAP + 4u * 255u, 0u);
    write32(sdxc_port_base + PORT_MSICFG, 0xfffffffeu);
    u32 msicfg_mask = read32(sdxc_port_base + PORT_MSICFG);
    write32(sdxc_port_base + PORT_MSICFG, 0u);

    u32 msi_addr = hv_windows_nested_el2_enabled() ? 0xfffff040u : 0xfffff000u;
    write32(sdxc_port_base + PORT_MSIADDR, msi_addr);
    /* apcie0 port 1 ADT msi-vector-base = 32 (AIC3 1824 + 32 = 1856..1887). */
    for (u32 vec = 0; vec < 32u; vec++)
        write32(sdxc_port_base + PORT_MSIMAP + 4u * vec, BIT(31) | (32u + vec));
    for (u32 vec = 0; vec < 32u; vec++)
        write32(sdxc_port_base + PORT_MSIMAP + 4u * (208u + vec), BIT(31) | (32u + vec));
    write32(sdxc_port_base + PORT_MSICFG, 0x1u);
    write32(sdxc_port_base + PORT_INTSTAT, 0xC0000u);

    sysop("dsb sy");
    sysop("isb");
    if (exc_count == before && (linksts & BIT(0)) && r2s_rb == r2s) {
        printf("HV: T6050 SDXC: link up (0x%x) GL9755 %04x:%04x BAR0_MASK=%08x/%08x "
               "RID2SID=%08x\n",
               linksts, ep_id & 0xffff, ep_id >> 16, bar0_mask, bar1_mask, r2s_rb);
        printf("HV: T6050 SDXC MSI: addr16c=%08x addr168=%08x cfg=%08x cfgMask=%08x map255Mask=%08x "
               "13c=%08x i2a(00=%08x 40=%08x 84=%08x)\n",
               read32(sdxc_port_base + PORT_MSIADDR),
               read32(sdxc_port_base + 0x168u),
               read32(sdxc_port_base + PORT_MSICFG), msicfg_mask, msimap255_mask,
               read32(sdxc_port_base + 0x13cu), read32(sdxc_i2axi_base + 0x00u),
               read32(sdxc_i2axi_base + 0x40u), read32(sdxc_i2axi_base + 0x84u));
        ret = 0;
    }
out:
    exc_guard = saved;
    return ret;
}

static int sdxc_t8110_tlbi(u32 sid)
{
    u32 p2 = read32(sdxc_dart_base + DART_PARAMS2);
    if (p2 & BIT(4)) {
        write32(sdxc_dart_base + DART_CTC_FLUSH, 1u);
        sysop("dsb sy");
        if (poll32(sdxc_dart_base + DART_CTC_FLUSH, 1u, 0, 100000))
            return -1;
    }
    u32 cmd = 0x100u | (sid & 0xffu) | (sdxc_dart_ver >= 0x202u ? 0x8000u : 0u);
    if (poll32(sdxc_dart_base + DART_TLB_CMD, BIT(31), 0, 100000))
        return -1;
    write32(sdxc_dart_base + DART_TLB_CMD, cmd);
    sysop("dsb sy");
    return poll32(sdxc_dart_base + DART_TLB_CMD, BIT(31), 0, 100000) ? -1 : 0;
}

static inline u64 sdxc_dart_leaf_pte(u64 pa)
{
    return SDXC_DART_PTE_SP_END | ((pa >> 4) & SDXC_DART_PTE_ADDR) | SDXC_DART_PTE_VALID;
}

static inline u64 sdxc_dart_table_pte(u64 table_pa)
{
    return ((table_pa >> 4) & SDXC_DART_PTE_ADDR) | SDXC_DART_PTE_VALID;
}

static inline int sdxc_dart_ttbr(u64 root_pa, u32 *ttbr)
{
    if ((root_pa & (SDXC_DART_PAGE - 1)) || root_pa >= SDXC_DART_IAS_LIMIT)
        return -1;
    *ttbr = (u32)(((root_pa >> 14) << 2) | 1u);
    return 0;
}

static const u64 *sdxc_dart_next_table(const u64 *arena, u64 arena_pa, u32 n_tables, u64 pte)
{
    if (!(pte & SDXC_DART_PTE_VALID) || (pte & ~(SDXC_DART_PTE_ADDR | SDXC_DART_PTE_VALID)))
        return NULL;
    u64 pa = (pte & SDXC_DART_PTE_ADDR) << 4;
    if (pa < arena_pa || (pa - arena_pa) % SDXC_DART_TABLE_SZ ||
        (pa - arena_pa) / SDXC_DART_TABLE_SZ >= n_tables)
        return NULL;
    return arena + (pa - arena_pa) / SDXC_DART_TABLE_SZ * SDXC_DART_PTES;
}

static int sdxc_dart_walk(const u64 *arena, u64 arena_pa, u32 n_tables, u64 root_pa, u64 dva,
                          u64 *pa_out)
{
    u64 idx_mask = SDXC_DART_PTES - 1;
    if (!arena || !n_tables || dva >= SDXC_DART_IAS_LIMIT)
        return -1;
    const u64 *l1 = sdxc_dart_next_table(arena, arena_pa, n_tables, sdxc_dart_table_pte(root_pa));
    if (!l1)
        return -1;
    const u64 *l2 =
        sdxc_dart_next_table(arena, arena_pa, n_tables, l1[(dva >> SDXC_DART_L1_SHIFT) & idx_mask]);
    if (!l2)
        return -1;
    const u64 *leaf =
        sdxc_dart_next_table(arena, arena_pa, n_tables, l2[(dva >> SDXC_DART_L2_SHIFT) & idx_mask]);
    if (!leaf)
        return -1;
    u64 pte = leaf[(dva >> SDXC_DART_LEAF_SHIFT) & idx_mask];
    if (!(pte & SDXC_DART_PTE_VALID) || (pte & SDXC_DART_PTE_FLAGS) ||
        (pte & SDXC_DART_PTE_SP_STRT) || (pte & SDXC_DART_PTE_SP_END) != SDXC_DART_PTE_SP_END)
        return -1;
    *pa_out = ((pte & SDXC_DART_PTE_ADDR) << 4) | (dva & (SDXC_DART_PAGE - 1));
    return 0;
}

static int sdxc_dart_self_check(const u64 *arena, u64 arena_pa, u32 n_tables, u64 root_pa,
                                u64 start, u64 end)
{
    u64 pa = 0;
    int bad = 0;
    bad += (sdxc_dart_walk(arena, arena_pa, n_tables, root_pa, start, &pa) != 0 || pa != start);
    bad += (sdxc_dart_walk(arena, arena_pa, n_tables, root_pa, end - SDXC_DART_PAGE, &pa) != 0 ||
            pa != end - SDXC_DART_PAGE);
    if (start >= SDXC_DART_PAGE)
        bad += (sdxc_dart_walk(arena, arena_pa, n_tables, root_pa, start - SDXC_DART_PAGE, &pa) == 0);
    if (end < SDXC_DART_IAS_LIMIT)
        bad += (sdxc_dart_walk(arena, arena_pa, n_tables, root_pa, end, &pa) == 0);
    bad += (sdxc_dart_walk(arena, arena_pa, n_tables, root_pa, arena_pa, &pa) == 0);
    return bad;
}

static int sdxc_build_identity_map(u64 start, u64 end, u64 **out_arena, u32 *out_n, u32 *out_ttbr)
{
    if (start >= end || end > SDXC_DART_IAS_LIMIT ||
        ((start | end) & (SDXC_DART_PAGE - 1)))
        return -1;

    u64 l1_first = start >> SDXC_DART_L1_SHIFT;
    u64 l1_count = ((end - 1) >> SDXC_DART_L1_SHIFT) - l1_first + 1;
    u64 blk_first = start >> SDXC_DART_L2_SHIFT;
    u64 blk_last = (end - 1) >> SDXC_DART_L2_SHIFT;
    u64 leaves = blk_last - blk_first + 1;
    u64 need = 1 + l1_count + leaves;
    if (need > SDXC_DART_MAX_TABLES) {
        printf("HV: T6050 SDXC: RAM [0x%lx, 0x%lx) needs %llu tables (max %u)\n", start, end,
               (unsigned long long)need, SDXC_DART_MAX_TABLES);
        return -1;
    }

    size_t bytes = (size_t)need * SDXC_DART_TABLE_SZ;
    u64 *arena = memalign(SDXC_DART_PAGE, bytes);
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
        u64 l1_idx = blk >> (SDXC_DART_L1_SHIFT - SDXC_DART_L2_SHIFT);
        u64 l2_slot = 1 + (l1_idx - l1_first);
        u64 leaf_slot = 1 + l1_count + (blk - blk_first);
        u64 *l2 = arena + l2_slot * SDXC_DART_PTES;
        u64 *leaf = arena + leaf_slot * SDXC_DART_PTES;

        root[l1_idx & idx_mask] = sdxc_dart_table_pte(arena_pa + l2_slot * SDXC_DART_TABLE_SZ);
        l2[blk & idx_mask] = sdxc_dart_table_pte(arena_pa + leaf_slot * SDXC_DART_TABLE_SZ);

        u64 lo = blk << SDXC_DART_L2_SHIFT;
        u64 hi = lo + SDXC_DART_L2_SPAN;
        if (lo < start)
            lo = start;
        if (hi > end)
            hi = end;
        for (u64 pa = lo; pa < hi; pa += SDXC_DART_PAGE)
            leaf[(pa >> SDXC_DART_LEAF_SHIFT) & idx_mask] = sdxc_dart_leaf_pte(pa);
    }

    u32 ttbr = 0;
    if (sdxc_dart_self_check(arena, arena_pa, (u32)need, arena_pa, start, end) ||
        sdxc_dart_ttbr(arena_pa, &ttbr)) {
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
    write32(sdxc_dart_base + DART_TCR(SDXC_SID), SDXC_DART_TCR_ON);
    u32 en_mask = BIT(SDXC_SID);
    /* T6050 dart-apcie1 ADT requires bypass-16 and bypass-18 for Intr2Axi MSI writes. */
    if (sids > 18u) {
        write32(sdxc_dart_base + DART_TTBR(16u), 0);
        write32(sdxc_dart_base + DART_TCR(16u), DART_TCR_BYPASS);
        write32(sdxc_dart_base + DART_TTBR(18u), 0);
        write32(sdxc_dart_base + DART_TCR(18u), DART_TCR_BYPASS);
        en_mask |= BIT(16u) | BIT(18u);
    }
    sysop("dsb sy");
    if (sdxc_t8110_tlbi(SDXC_SID) < 0) {
        printf("HV: T6050 SDXC: dart-apcie1 TLBI failed\n");
        write32(sdxc_dart_base + DART_DISABLE_STREAMS, en_mask);
        write32(sdxc_dart_base + DART_TCR(SDXC_SID), 0);
        write32(sdxc_dart_base + DART_TTBR(SDXC_SID), 0);
        if (sids > 18u) {
            write32(sdxc_dart_base + DART_TCR(16u), 0);
            write32(sdxc_dart_base + DART_TTBR(16u), 0);
            write32(sdxc_dart_base + DART_TCR(18u), 0);
            write32(sdxc_dart_base + DART_TTBR(18u), 0);
        }
        free(arena);
        return -1;
    }
    if (sids > 18u) {
        (void)sdxc_t8110_tlbi(16u);
        (void)sdxc_t8110_tlbi(18u);
    }
    write32(sdxc_dart_base + DART_ENABLE_STREAMS, en_mask);
    sysop("dsb sy");

    u32 en = read32(sdxc_dart_base + DART_ENABLE_STREAMS);
    u32 tcr_rb = read32(sdxc_dart_base + DART_TCR(SDXC_SID));
    u32 ttbr_rb = read32(sdxc_dart_base + DART_TTBR(SDXC_SID));
    if ((en & BIT(SDXC_SID)) == 0 || tcr_rb != SDXC_DART_TCR_ON || ttbr_rb != ttbr) {
        printf("HV: T6050 SDXC: dart-apcie1 verify failed (en=%#x tcr=%#x ttbr=%#x)\n", en, tcr_rb,
               ttbr_rb);
        write32(sdxc_dart_base + DART_DISABLE_STREAMS, en_mask);
        write32(sdxc_dart_base + DART_TCR(SDXC_SID), 0);
        write32(sdxc_dart_base + DART_TTBR(SDXC_SID), 0);
        if (sids > 18u) {
            write32(sdxc_dart_base + DART_TCR(16u), 0);
            write32(sdxc_dart_base + DART_TTBR(16u), 0);
            write32(sdxc_dart_base + DART_TCR(18u), 0);
            write32(sdxc_dart_base + DART_TTBR(18u), 0);
        }
        free(arena);
        return -1;
    }

    sdxc_dart_active = true;
    printf("HV: T6050 SDXC: dart-apcie1 (0x%lx v%x) SID %u identity map [0x%lx, 0x%lx) "
           "(%u tables, TTBR 0x%x)\n",
           sdxc_dart_base, ver, SDXC_SID, ram_base, ram_end, n, ttbr);
    return 0;
}

static inline void pci_ecam_fill_ones(u64 *val, int width)
{
    if (width >= 0 && width <= 6) {
        size_t bytes = 1UL << width;
        if (bytes > HV_MAX_RW_SIZE)
            bytes = HV_MAX_RW_SIZE;
        memset(val, 0xff, bytes);
    } else {
        val[0] = ~0ULL;
    }
}

static bool sdxc_ecam_hook(struct exc_info *ctx, u64 addr, u64 *val, bool write, int width)
{
    UNUSED(ctx);
    u64 off = addr - HV_SDXC_T6050_ECAM_BASE;

    /* Only synthetic 00:00.0 (offset 0x000..0xFFF) maps to physical 02:00.0 (GL9755). */
    if (off >= 0x1000UL || !sdxc_ready) {
        if (!write)
            pci_ecam_fill_ones(val, width);
        return true;
    }

    u64 pa = sdxc_ep_ecam + off;
    enum exc_guard_t saved = exc_guard;
    int before = exc_count;
    if (write) {
        exc_guard = GUARD_SKIP | GUARD_SILENT;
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
        sysop("dsb sy");
        sysop("isb");
    } else {
        exc_guard = GUARD_MARK | GUARD_SILENT;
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
                pci_ecam_fill_ones(val, width);
                break;
        }
        sysop("dsb sy");
        sysop("isb");
        if (exc_count != before)
            pci_ecam_fill_ones(val, width);
    }
    exc_guard = saved;
    return true;
}

static void sdxc_disarm_port1(void)
{
    enum exc_guard_t saved = exc_guard;
    exc_guard = GUARD_SKIP | GUARD_SILENT;
    if (sdxc_ep_ecam)
        write16(sdxc_ep_ecam + 0x04, 0x0000u);
    if (sdxc_rc_ecam)
        write16(sdxc_rc_ecam + 0x04, 0x0000u);
    if (sdxc_port_base) {
        write32(sdxc_port_base + PORT_MSICFG, 0x100u);
        write32(sdxc_port_base + PORT_MSIADDR, 0u);
        write32(sdxc_port_base + PORT_RID2SID, 0u);
    }
    sysop("dsb sy");
    exc_guard = saved;

    if (sdxc_perst_pad) {
        u32 pad = 0;
        if (sdxc_guarded_read32(sdxc_perst_pad, &pad) == 0 && !(pad & GPIO_PERST_LOCK)) {
            exc_guard = GUARD_SKIP | GUARD_SILENT;
            write32(sdxc_perst_pad, (pad & ~GPIO_PERST_MASK) | GPIO_PERST_LOW);
            sysop("dsb sy");
            exc_guard = saved;
        }
    }
}

int hv_sdxc_t6050_prepare(u64 guest_ram_base, u64 guest_ram_size)
{
    if (chip_id != T6050 || board_id != T6050_BOARD_J714S)
        return 0;
    if (sdxc_ready || sdxc_attempted)
        return 0;
    sdxc_attempted = true;

    u64 ram_base = ALIGN_DOWN(guest_ram_base, SDXC_DART_PAGE);
    u64 ram_end = ALIGN_UP(guest_ram_base + guest_ram_size, SDXC_DART_PAGE);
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
        printf("HV: T6050 SDXC: dart-apcie1 setup failed; disarming port 1 and leaving disabled\n");
        sdxc_disarm_port1();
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
        exc_guard = GUARD_SKIP | GUARD_SILENT;
        write16(sdxc_ep_ecam + 0x04, 0x0000u);
        sysop("dsb sy");
        exc_guard = saved;
    }
    if (sdxc_port_base) {
        write32(sdxc_port_base + PORT_MSICFG, 0x100u);
        write32(sdxc_port_base + PORT_MSIADDR, 0u);
        write32(sdxc_port_base + PORT_RID2SID, 0);
    }
    if (sdxc_dart_active && sdxc_dart_base) {
        u32 exc = read32(sdxc_dart_base + DART_EXCEPTION);
        u32 sids = read32(sdxc_dart_base + DART_PARAMS4) & 0x1ffu;
        u32 dis_mask = BIT(SDXC_SID) | ((sids > 18u) ? (BIT(16u) | BIT(18u)) : 0u);
        write32(sdxc_dart_base + DART_DISABLE_STREAMS, dis_mask);
        write32(sdxc_dart_base + DART_TCR(SDXC_SID), 0);
        write32(sdxc_dart_base + DART_TTBR(SDXC_SID), 0);
        if (sids > 18u) {
            write32(sdxc_dart_base + DART_TCR(16u), 0);
            write32(sdxc_dart_base + DART_TTBR(16u), 0);
            write32(sdxc_dart_base + DART_TCR(18u), 0);
            write32(sdxc_dart_base + DART_TTBR(18u), 0);
        }
        (void)sdxc_t8110_tlbi(SDXC_SID);
        sdxc_dart_active = false;
        printf("HV: T6050 SDXC: torn down (%s), dart-apcie1 exc=0x%x\n", why ? why : "exit", exc);
    }
}

/*
 * J714s (T6050) /arm-io/apciec0..2 (Thunderbolt / USB4 Ports 0, 1, 2 PCIe-C)
 * guarded ECAM hooks so Windows pci.sys can safely bind \_SB.PCI1 (_SEG=1,
 * apciec1), \_SB.PCI2 (_SEG=2, apciec2), and \_SB.PCI3 (_SEG=3, apciec0) from
 * early boot before AppleUsb4.sys powers ATC*_PCIE and trains tunneled PCIe
 * links (supporting docks and eGPUs on any USB-C/TB5 port simultaneously).
 */
#define T6050_PMGR_ATC0_PCIE_PA 0x0000000280600288UL
#define T6050_PMGR_ATC1_PCIE_PA 0x0000000280600298UL
#define T6050_PMGR_ATC2_PCIE_PA 0x00000002806002F0UL

#define TBT_TRACE_RING 32u

struct tbt_trace_entry {
    u32 off;
    u32 val;
    u8 write;
    u8 width;
    u8 flags; /* bit0=fault, bit1=gated */
};

struct tbt_port_cfg {
    u32 index;
    const char *adt_path;
    u64 ecam_base;
    u64 bar64_cpu;
    u64 bar32_cpu;
    u64 pmgr_pa;
};

static const struct tbt_port_cfg tbt_port_cfgs[HV_TBT_T6050_MAX_PORTS] = {
    {
        .index = 0u,
        .adt_path = "/arm-io/apciec0",
        .ecam_base = HV_TBT0_T6050_ECAM_BASE,
        .bar64_cpu = HV_TBT0_T6050_BAR64_CPU,
        .bar32_cpu = HV_TBT0_T6050_BAR32_CPU,
        .pmgr_pa = T6050_PMGR_ATC0_PCIE_PA,
    },
    {
        .index = 1u,
        .adt_path = "/arm-io/apciec1",
        .ecam_base = HV_TBT1_T6050_ECAM_BASE,
        .bar64_cpu = HV_TBT1_T6050_BAR64_CPU,
        .bar32_cpu = HV_TBT1_T6050_BAR32_CPU,
        .pmgr_pa = T6050_PMGR_ATC1_PCIE_PA,
    },
    {
        .index = 2u,
        .adt_path = "/arm-io/apciec2",
        .ecam_base = HV_TBT2_T6050_ECAM_BASE,
        .bar64_cpu = HV_TBT2_T6050_BAR64_CPU,
        .bar32_cpu = HV_TBT2_T6050_BAR32_CPU,
        .pmgr_pa = T6050_PMGR_ATC2_PCIE_PA,
    },
};

struct tbt_port_state {
    const struct tbt_port_cfg *cfg;
    bool ready;
    bool bars_direct;
    u64 fenced_ticks;
    u32 fenced_serrors;
    u64 ecam_base;
    u64 port0_base;
    struct tbt_trace_entry trace[TBT_TRACE_RING];
    u32 trace_idx;
};

static struct tbt_port_state tbt_ports[HV_TBT_T6050_MAX_PORTS];
static bool tbt_attempted;
static u32 tbt_ready_mask;

static bool tbt_bar_ur_hook(struct exc_info *ctx, u64 addr, u64 *val, bool write, int width)
{
    UNUSED(ctx);
    UNUSED(addr);
    if (!write)
        pci_ecam_fill_ones(val, width);
    return true;
}

static bool tbt_port_link_is_up(const struct tbt_port_state *p)
{
    u32 ps = 0, sts = 0, linksts = 0;
    if (!p || !p->ready)
        return false;
    return sdxc_guarded_read32(p->cfg->pmgr_pa, &ps) == 0 && (ps & 0xffu) == 0xffu &&
           sdxc_guarded_read32(p->port0_base + PORT_STATUS, &sts) == 0 &&
           (sts & BIT(0)) != 0u &&
           sdxc_guarded_read32(p->port0_base + PORT_LINKSTS, &linksts) == 0 &&
           (linksts & BIT(0)) != 0u;
}

/*
 * Toggle a port's BAR64/BAR32 Stage-2 mappings between zero-overhead native
 * Device-nGnRE pass-through (while the tunneled PCIe link is up) and a pure
 * PCIe Unsupported-Request (UR) hook (while powered off or link-down). Calling
 * this per-port prevents unplugging an eGPU or dock on one port from wedging
 * the AXI fabric or disturbing live devices on sibling USB-C/TB5 ports.
 * Returns true when bars_direct transitioned to the requested state.
 * Caller holds bhl.
 */
static bool tbt_set_bars_direct(struct tbt_port_state *p, bool direct)
{
    if (!p || !p->ready || p->bars_direct == direct)
        return false;
    if (direct) {
        if (hv_map_hw_ngnre(p->cfg->bar64_cpu, p->cfg->bar64_cpu, HV_TBT_T6050_BAR64_SIZE) < 0)
            return false;
        if (hv_map_hw_ngnre(p->cfg->bar32_cpu, p->cfg->bar32_cpu, HV_TBT_T6050_BAR32_SIZE) < 0) {
            (void)hv_map_hook(p->cfg->bar64_cpu, tbt_bar_ur_hook, HV_TBT_T6050_BAR64_SIZE);
            sysop("dsb ishst");
            sysop("tlbi vmalls12e1is");
            sysop("dsb ish");
            sysop("isb");
            return false;
        }
        p->fenced_ticks = 0ULL;
        p->fenced_serrors = 0u;
    } else {
        int r64 = hv_map_hook(p->cfg->bar64_cpu, tbt_bar_ur_hook, HV_TBT_T6050_BAR64_SIZE);
        int r32 = hv_map_hook(p->cfg->bar32_cpu, tbt_bar_ur_hook, HV_TBT_T6050_BAR32_SIZE);
        if (r64 < 0 || r32 < 0) {
            if (r64 == 0 || r32 == 0) {
                sysop("dsb ishst");
                sysop("tlbi vmalls12e1is");
                sysop("dsb ish");
                sysop("isb");
            }
            return false;
        }
        p->fenced_ticks = mrs(CNTPCT_EL0);
        p->fenced_serrors = 0u;
    }
    sysop("dsb ishst");
    sysop("tlbi vmalls12e1is");
    sysop("dsb ish");
    sysop("isb");
    p->bars_direct = direct;
    printf("HV: T6050 TBT%u: BAR64/32 Stage-2 switched to %s\n", p->cfg->index,
           direct ? "direct nGnRE" : "UR guard hook");
    return true;
}

static void tbt_trace_push(struct tbt_port_state *p, u32 off, u32 val, bool write, int width,
                           u8 flags)
{
    u32 slot = p->trace_idx++ & (TBT_TRACE_RING - 1u);
    p->trace[slot].off = off;
    p->trace[slot].val = val;
    p->trace[slot].write = write ? 1u : 0u;
    p->trace[slot].width = (u8)width;
    p->trace[slot].flags = flags;
}

static struct tbt_port_state *tbt_port_for_ecam(u64 addr)
{
    for (u32 i = 0u; i < HV_TBT_T6050_MAX_PORTS; i++) {
        struct tbt_port_state *p = &tbt_ports[i];
        if (p->ready && addr >= p->ecam_base && addr < p->ecam_base + HV_TBT_T6050_ECAM_SIZE)
            return p;
    }
    return NULL;
}

static struct tbt_port_state *tbt_port_for_bar_ipa(u64 ipa)
{
    for (u32 i = 0u; i < HV_TBT_T6050_MAX_PORTS; i++) {
        struct tbt_port_state *p = &tbt_ports[i];
        if (!p->ready)
            continue;
        if ((ipa >= p->cfg->bar64_cpu &&
             ipa < p->cfg->bar64_cpu + HV_TBT_T6050_BAR64_SIZE) ||
            (ipa >= p->cfg->bar32_cpu &&
             ipa < p->cfg->bar32_cpu + HV_TBT_T6050_BAR32_SIZE))
            return p;
    }
    return NULL;
}

static bool tbt_ecam_hook(struct exc_info *ctx, u64 addr, u64 *val, bool write, int width)
{
    UNUSED(ctx);
    struct tbt_port_state *p = tbt_port_for_ecam(addr);
    if (!p) {
        if (!write)
            pci_ecam_fill_ones(val, width);
        return true;
    }

    u64 off = addr - p->ecam_base;
    u32 bus = (u32)((off >> 20) & 0xffu);
    u32 dev = (u32)((off >> 15) & 0x1fu);
    u32 fn = (u32)((off >> 12) & 0x7u);

    /* Apple apciec* exposes only Root Port 00:00.0 on bus 0. */
    if (bus == 0u && (dev != 0u || fn != 0u)) {
        if (!write)
            pci_ecam_fill_ones(val, width);
        return true;
    }

    /* Check PMGR PS_ATC*_PCIE active before touching any apciec* MMIO/ECAM. */
    u32 ps = 0;
    if (sdxc_guarded_read32(p->cfg->pmgr_pa, &ps) < 0 || (ps & 0xffu) != 0xffu) {
        tbt_set_bars_direct(p, false);
        if (!write)
            pci_ecam_fill_ones(val, width);
        return true;
    }

    u32 sts = 0;
    if (sdxc_guarded_read32(p->port0_base + PORT_STATUS, &sts) < 0 || (sts & BIT(0)) == 0u) {
        tbt_set_bars_direct(p, false);
        if (!write)
            pci_ecam_fill_ones(val, width);
        return true;
    }

    if (bus != 0u) {
        u32 linksts = 0;
        if (sdxc_guarded_read32(p->port0_base + PORT_LINKSTS, &linksts) < 0 ||
            (linksts & BIT(0)) == 0u) {
            tbt_set_bars_direct(p, false);
            if (!write)
                pci_ecam_fill_ones(val, width);
            return true;
        }
        tbt_set_bars_direct(p, true);
    } else if (p->bars_direct) {
        u32 linksts = 0;
        if (sdxc_guarded_read32(p->port0_base + PORT_LINKSTS, &linksts) < 0 ||
            (linksts & BIT(0)) == 0u)
            tbt_set_bars_direct(p, false);
    }

    u64 pa = p->ecam_base + off;
    enum exc_guard_t saved = exc_guard;
    int before = exc_count;

    if (write) {
        exc_guard = GUARD_SKIP | GUARD_SILENT;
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
                if ((off & 0xfffUL) + 4UL < 0x1000UL)
                    write32(pa + 4UL, (u32)(val[0] >> 32));
                break;
            default:
                break;
        }
        sysop("dsb sy");
        sysop("isb");
        u8 fl = (exc_count != before) ? 1u : 0u;
        tbt_trace_push(p, (u32)off, (u32)val[0], true, width, fl);
        if (fl)
            printf("HV: T6050 TBT%u: ECAM W FAULT %02x:%02x.%u+%03x w=%d v=0x%x\n", p->cfg->index,
                   bus, dev, fn, (u32)(off & 0xfffu), width, (u32)val[0]);
    } else {
        exc_guard = GUARD_MARK | GUARD_SILENT;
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
                u64 hi = ((off & 0xfffUL) + 4UL < 0x1000UL) ? read32(pa + 4UL) : 0xffffffffULL;
                val[0] = lo | (hi << 32);
                break;
            }
            default:
                pci_ecam_fill_ones(val, width);
                break;
        }
        sysop("dsb sy");
        sysop("isb");
        u8 fl = (exc_count != before) ? 1u : 0u;
        if (fl) {
            pci_ecam_fill_ones(val, width);
            printf("HV: T6050 TBT%u: ECAM R FAULT %02x:%02x.%u+%03x w=%d\n", p->cfg->index, bus,
                   dev, fn, (u32)(off & 0xfffu), width);
        }
        tbt_trace_push(p, (u32)off, (u32)val[0], false, width, fl);
    }

    exc_guard = saved;
    return true;
}

int hv_tbt_t6050_prepare(void)
{
    if (chip_id != T6050 || board_id != T6050_BOARD_J714S)
        return 0;
    if (tbt_ready_mask != 0u || tbt_attempted)
        return 0;
    tbt_attempted = true;

    for (u32 i = 0u; i < HV_TBT_T6050_MAX_PORTS; i++) {
        const struct tbt_port_cfg *cfg = &tbt_port_cfgs[i];
        struct tbt_port_state *p = &tbt_ports[i];
        memset(p, 0, sizeof(*p));
        p->cfg = cfg;

        int node = adt_path_offset(adt, cfg->adt_path);
        if (node < 0 || !adt_is_compatible(adt, node, "apciec,t6050")) {
            printf("HV: T6050 TBT%u: %s missing; skipping\n", cfg->index, cfg->adt_path);
            continue;
        }

        u64 ecam_sz = 0, port0_sz = 0;
        if (sdxc_adt_get_reg(cfg->adt_path, 0, &p->ecam_base, &ecam_sz) < 0 ||
            sdxc_adt_get_reg(cfg->adt_path, 2, &p->port0_base, &port0_sz) < 0 ||
            p->ecam_base != cfg->ecam_base || ecam_sz < HV_TBT_T6050_ECAM_SIZE ||
            port0_sz < 0x8000UL) {
            printf("HV: T6050 TBT%u: unexpected %s reg layout (ecam=0x%lx port0=0x%lx)\n",
                   cfg->index, cfg->adt_path, p->ecam_base, p->port0_base);
            continue;
        }

        /* Match Apple pmap-io-ranges (Device-nGnRE) for apciec* ECAM (EL2 S1) and BAR windows (S2). */
        mmu_add_mapping(cfg->ecam_base, cfg->ecam_base, HV_TBT_T6050_ECAM_SIZE,
                        MAIR_IDX_DEVICE_nGnRE, PERM_RW_EL0);
        mmu_flush_own_tlb();

        /* Start BAR64/BAR32 under the UR guard hook until a live tunneled PCIe link
         * comes up in tbt_ecam_hook(), which switches them to native Device-nGnRE. */
        if (hv_map_hook(cfg->bar64_cpu, tbt_bar_ur_hook, HV_TBT_T6050_BAR64_SIZE) < 0 ||
            hv_map_hook(cfg->bar32_cpu, tbt_bar_ur_hook, HV_TBT_T6050_BAR32_SIZE) < 0) {
            printf("HV: T6050 TBT%u: BAR stage-2 UR guard map failed\n", cfg->index);
            return -1;
        }
        p->bars_direct = false;
        if (hv_map_hook(cfg->ecam_base, tbt_ecam_hook, HV_TBT_T6050_ECAM_SIZE) < 0) {
            printf("HV: T6050 TBT%u: ECAM hook failed\n", cfg->index);
            return -1;
        }

        p->ready = true;
        tbt_ready_mask |= BIT(cfg->index);
        printf("HV: T6050 TBT%u: ready (guarded nGnRE ECAM 0x%lx +0x%lx, dynamic BAR64/32 guard, "
               "port0 0x%lx)\n",
               cfg->index, p->ecam_base, HV_TBT_T6050_ECAM_SIZE, p->port0_base);
    }

    return 0;
}

bool hv_tbt_t6050_ready(void)
{
    return tbt_ready_mask != 0u;
}

u32 hv_tbt_t6050_ready_mask(void)
{
    return tbt_ready_mask;
}

bool hv_tbt_t6050_is_bar_ipa(u64 ipa)
{
    return tbt_port_for_bar_ipa(ipa) != NULL;
}

void hv_tbt_t6050_on_bar_fault(u64 ipa)
{
    if (chip_id != T6050 || tbt_ready_mask == 0u)
        return;
    /* Fence only the port whose BAR faulted (leaving sibling live ports alone). */
    struct tbt_port_state *p = tbt_port_for_bar_ipa(ipa);
    if (p) {
        tbt_set_bars_direct(p, false);
        return;
    }
    for (u32 i = 0u; i < HV_TBT_T6050_MAX_PORTS; i++) {
        if (tbt_ports[i].ready && !tbt_port_link_is_up(&tbt_ports[i]))
            tbt_set_bars_direct(&tbt_ports[i], false);
    }
}

#define TBT_SERROR_DRAIN_MS  500ULL
#define TBT_SERROR_MAX_DRAIN 16u

/*
 * On T6050 (M5 Pro), when a tunneled Thunderbolt/USB4 PCIe device loses power
 * or hot-unplugs, an in-flight posted BAR MMIO access on apciec0..2 can raise an
 * asynchronous kernel SError (ESR_EC_SERROR) in addition to synchronous external
 * aborts. Only absorb when:
 *  - the guest was in EL1 (kernel) with an architectural non-UC async SError
 *    (or IMPDEF syndrome) and, where accessible, a non-recursive L2C access fault;
 *  - a port is actively transitioning bars_direct from true -> false on link
 *    loss right now, or is within a bounded drain window (<= 500 ms, <= 16
 *    SErrors) immediately after such a transition.
 * Idle or empty ports never trigger absorption.
 * Caller holds bhl.
 */
bool hv_tbt_t6050_try_absorb_serror(const struct exc_info *ctx)
{
    static u32 total_absorbed;

    if (!ctx || chip_id != T6050 || tbt_ready_mask == 0u)
        return false;
    if (FIELD_GET(ESR_EC, ctx->esr) != ESR_EC_SERROR)
        return false;

    /* Never absorb EL0 or non-kernel SErrors. */
    if ((FIELD_GET(SPSR_M, ctx->spsr) >> 2) == 0u || ctx->elr < 0xffff800000000000ULL)
        return false;

    /* When ESR_EL2 reports an architectural RAS syndrome (IDS == 0), require
     * async SError (DFSC == 0x11) and reject Uncontainable (AET == 0). */
    if (!(ctx->esr & ESR_ISS_SERROR_IDS)) {
        if (FIELD_GET(ESR_ISS_SERROR_DFSC, ctx->esr) != ESR_ISS_SERROR_DFSC_ASYNC)
            return false;
        if (FIELD_GET(ESR_ISS_SERROR_AET, ctx->esr) == ESR_ISS_SERROR_AET_UC)
            return false;
    }

    u64 l2c_sts = 0;
    bool have_l2c = cpu_features->apple_sysregs_unlocked;
    if (have_l2c) {
        l2c_sts = mrs(SYS_IMP_APL_L2C_ERR_STS);
        if (!(l2c_sts & L2C_ERR_STS_ACCESS_FAULT) || (l2c_sts & L2C_ERR_STS_RECURSIVE_FAULT))
            return false;
    }

    u64 now = mrs(CNTPCT_EL0);
    u64 freq = mrs(CNTFRQ_EL0);
    u64 drain_ticks = freq ? ((freq * TBT_SERROR_DRAIN_MS) / 1000ULL) : 12000000ULL;

    struct tbt_port_state *matched = NULL;
    bool transitioned = false;
    u32 up_mask = 0u;
    for (u32 i = 0u; i < HV_TBT_T6050_MAX_PORTS; i++) {
        struct tbt_port_state *p = &tbt_ports[i];
        if (!p->ready)
            continue;
        if (tbt_port_link_is_up(p)) {
            up_mask |= BIT(i);
            continue;
        }
        if (p->bars_direct) {
            if (tbt_set_bars_direct(p, false)) {
                transitioned = true;
                matched = p;
            }
        } else if (!matched && p->fenced_ticks != 0ULL &&
                   (now - p->fenced_ticks) <= drain_ticks &&
                   p->fenced_serrors < TBT_SERROR_MAX_DRAIN) {
            matched = p;
        }
    }

    if (!matched)
        return false;

    if (have_l2c) {
        msr(SYS_IMP_APL_L2C_ERR_STS, l2c_sts);
        sysop("dsb sy");
        sysop("isb");
    }

    matched->fenced_serrors++;
    total_absorbed++;

    if (total_absorbed <= 8u || (total_absorbed & 15u) == 0u) {
        printf("HV: T6050 TBT%u: absorbed %s guest PCIe UR SError #%u on cpu%d "
               "(ELR=0x%lx ESR=0x%lx up_mask=0x%x)\n",
               matched->cfg->index, transitioned ? "transition" : "drain", total_absorbed,
               smp_id(), ctx->elr, ctx->esr, up_mask);
    }
    return true;
}

void hv_tbt_t6050_teardown(void)
{
    for (u32 pi = 0u; pi < HV_TBT_T6050_MAX_PORTS; pi++) {
        struct tbt_port_state *p = &tbt_ports[pi];
        if (p->trace_idx > 0u) {
            u32 total = p->trace_idx;
            u32 count = total < 16u ? total : 16u;
            u32 start = total - count;
            printf("HV: T6050 TBT%u: last %u/%u ECAM ops before exit:\n", pi, count, total);
            for (u32 i = 0u; i < count; i++) {
                const struct tbt_trace_entry *e = &p->trace[(start + i) & (TBT_TRACE_RING - 1u)];
                printf("  TBT%u[%u] %c%u %02x:%02x.%u+%03x = 0x%08x%s\n", pi, start + i,
                       e->write ? 'W' : 'R', 1u << e->width, (e->off >> 20) & 0xffu,
                       (e->off >> 15) & 0x1fu, (e->off >> 12) & 0x7u, e->off & 0xfffu, e->val,
                       (e->flags & 1u) ? " FAULT" : "");
            }
        }
        p->bars_direct = false;
        p->ready = false;
    }
    tbt_ready_mask = 0u;
}

/*
 * T6050 shares the 32-SPI GICv2m window (208..239) across all five PCIe
 * MSI domains:
 *   apcie0 port 0 (N1 Wi-Fi/BT):  AIC3 1824..1855 (primary hv_aic_alias table)
 *   apcie0 port 1 (GL9755 SDXC):  AIC3 1856..1887 (offset +32)
 *   apciec0 (Thunderbolt port 0): AIC3 1952..1983 (offset +128)
 *   apciec1 (Thunderbolt port 1): AIC3 1984..2015 (offset +160)
 *   apciec2 (Thunderbolt port 2): AIC3 2016..2047 (offset +192)
 */
static const u32 t6050_pcie_msi_companion_bases[] = { 1856u, 1952u, 1984u, 2016u };

void hv_t6050_pcie_msi_set_mask(u32 guest_spi, bool mask)
{
    if (chip_id != T6050 || guest_spi < 208u || guest_spi >= 240u)
        return;
    u32 off = guest_spi - 208u;
    for (size_t i = 0; i < ARRAY_SIZE(t6050_pcie_msi_companion_bases); i++) {
        aic_set_mask((int)(t6050_pcie_msi_companion_bases[i] + off), mask);
    }
}

bool hv_t6050_pcie_msi_to_guest_spi(u32 phys_irq, u32 *guest_spi)
{
    if (chip_id != T6050 || !guest_spi)
        return false;
    for (size_t i = 0; i < ARRAY_SIZE(t6050_pcie_msi_companion_bases); i++) {
        u32 base = t6050_pcie_msi_companion_bases[i];
        if (phys_irq >= base && phys_irq < base + 32u) {
            *guest_spi = 208u + (phys_irq - base);
            return true;
        }
    }
    return false;
}
