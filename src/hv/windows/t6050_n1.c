/* SPDX-License-Identifier: GPL-2.0-only */

/*
 * J714s (T6050, board_id 0x08) Apple N1 Wi-Fi/Bluetooth (AppleCentauriBus,
 * ACPI\AURA8130) pre-guest bring-up, guarded census, and guest relink HVC.
 *
 * Uses the cold bring-up sequence measured in src/pcie_t6050.c (Stages A, S,
 * B-E) and exposes the NW1H v1 descriptor + N1RD32/N1RLNK HVCs consumed by
 * Mu (AuraN1Handoff.c) and Glass (AppleCentauriBus).
 */

#include "t6050_n1.h"
#include "adt.h"
#include "exception.h"
#include "hv.h"
#include "pcie_port.h"
#include "pmgr.h"
#include "smc.h"
#include "smp.h"
#include "soc.h"
#include "string.h"
#include "tunables.h"
#include "utils.h"
#include "windows_n1.h"

#define T6050_BOARD_J714S 0x08

#define T6050_APCIE      "/arm-io/apcie0"
#define T6050_APCIE_PORT "/arm-io/apcie0/pci-bridge0"
#define T6050_DART_PATH  "/arm-io/dart-apcie0"

#define T6050_N1_ECAM 0x1cb0000000ULL
#define T6050_N1_DART 0x410000000ULL
#define T6050_N1_PORT 0x410028000ULL
#define T6050_N1_PHY  0x417010000ULL
#define T6050_N1_PAD  0x29c000140ULL
#define T6050_N1_BAR  0xb80000000ULL
#define T6050_N1_CTRL (T6050_N1_ECAM + 0x100000ULL)

#define T6050_N1_ECAM_SIZE 0x200000ULL
#define T6050_N1_DART_SIZE 0x20000ULL
#define T6050_N1_PORT_SIZE 0x4000ULL
#define T6050_N1_PHY_SIZE  0x1000ULL
#define T6050_N1_PAD_SIZE  4ULL
#define T6050_N1_BAR_SIZE  0x600000ULL

/* Port registers */
#define PORT_CLKRST  0x0a8
#define PORT_LINKSTS 0x208
#define PORT_STATUS  0x804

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
#define J714S_PERST_PIN  0x50U

static const u64 t6050_n1_resources[6][2] = {
    {T6050_N1_ECAM, T6050_N1_ECAM_SIZE}, {T6050_N1_DART, T6050_N1_DART_SIZE},
    {T6050_N1_PORT, T6050_N1_PORT_SIZE}, {T6050_N1_PHY, T6050_N1_PHY_SIZE},
    {T6050_N1_PAD, T6050_N1_PAD_SIZE},   {T6050_N1_BAR, T6050_N1_BAR_SIZE},
};

/* Shared apcie0 MMIO bases discovered & checked against the live ADT */
static struct {
    u64 rc;
    u64 phy, phy_span;
    u64 phy_ctl;
    u64 axi2af, axi2af_span;
    u64 aus5_top;
    u64 aus5_aon;
    u64 i2axi;
} shared;

static bool t6050_n1_prepared;
static bool t6050_n1_attempted;
static unsigned t6050_n1_relinks;

/* AXI2AF records whose written bit reads back 0 (matches src/pcie_t6050.c). */
static const struct tunable_excuse t6050_axi2af_excuses[] = {
#define B31(o) {o, BIT(31)}
#define B23(o) {o, BIT(23)}
    B31(0x000), B31(0x004), B31(0x008), B31(0x00c), B31(0x010), B31(0x014), B31(0x018), B31(0x01c),
    B31(0x020), B31(0x024), B31(0x028), B31(0x02c), B31(0x030), B31(0x034), B31(0x038), B31(0x03c),
    B23(0x310), B23(0x314), B23(0x318), B23(0x31c), B23(0x320), B23(0x324), B23(0x328), B23(0x32c),
    B23(0x330), B23(0x334), B23(0x338), B23(0x33c), B23(0x340), B31(0x410), B31(0x414), B31(0x418),
    B31(0x41c), B31(0x420), B31(0x424), B31(0x428), B31(0x42c), B31(0x430), B31(0x434), B31(0x438),
    B31(0x43c), B31(0x440), {0, 0},
#undef B31
#undef B23
};

static u32 t6050_le32(const void *data)
{
    const u8 *p = data;
    return (u32)p[0] | (u32)p[1] << 8 | (u32)p[2] << 16 | (u32)p[3] << 24;
}

static u64 t6050_le64(const void *data)
{
    const u8 *p = data;
    return t6050_le32(p) | (u64)t6050_le32(p + 4) << 32;
}

static void t6050_put_le(u8 *p, u64 value, unsigned bytes)
{
    for (unsigned i = 0; i < bytes; i++, value >>= 8)
        p[i] = value;
}

static int t6050_prop_u32(int node, const char *name, u32 *words, unsigned count)
{
    u32 length;
    const u8 *p = adt_getprop(adt, node, name, &length);
    if (!p || length != count * 4)
        return -1;
    for (unsigned i = 0; i < count; i++)
        words[i] = t6050_le32(p + i * 4);
    return 0;
}

static int t6050_reg_min(const char *path, int index, u64 base, u64 min_size)
{
    int offsets[8];
    u64 address, size;
    if (adt_path_offset_trace(adt, path, offsets) < 0 ||
        adt_get_reg(adt, offsets, "reg", index, &address, &size) < 0)
        return -1;
    return (address == base && size >= min_size) ? 0 : -1;
}

static int t6050_read(u64 address, unsigned width, u32 *value)
{
    enum exc_guard_t saved = exc_guard;
    int before = exc_count;
    exc_guard = GUARD_MARK | GUARD_SILENT;
    *value = width == 2 ? read16(address) : read32(address);
    sysop("dsb sy");
    sysop("isb");
    exc_guard = saved;
    return before == exc_count ? 0 : -1;
}

static int t6050_write(u64 address, unsigned width, u32 value)
{
    enum exc_guard_t saved = exc_guard;
    int before = exc_count;
    exc_guard = GUARD_SKIP | GUARD_SILENT;
    if (width == 2)
        write16(address, value);
    else
        write32(address, value);
    sysop("dsb sy");
    sysop("isb");
    exc_guard = saved;
    return before == exc_count ? 0 : -1;
}

static int t6050_checked(u64 address, unsigned width, u32 value, u32 mask)
{
    u32 back;
    return t6050_write(address, width, value) || t6050_read(address, width, &back) ||
                   ((back ^ value) & mask)
               ? -1
               : 0;
}

static int t6050_poll(u64 address, u32 mask, u32 target, unsigned timeout_us)
{
    for (unsigned elapsed = 0; elapsed < timeout_us; elapsed += 100) {
        u32 value;
        if (t6050_read(address, 4, &value))
            return -1;
        if ((value & mask) == target)
            return 0;
        udelay(100);
    }
    return -1;
}

static int t6050_rmw_check(const char *what, u64 addr, u32 clear, u32 set)
{
    u32 old = read32(addr);
    write32(addr, (old & ~clear) | set);
    u32 v = read32(addr);
    if ((v & (clear | set)) != set) {
        printf("Windows N1 (T6050): %s: 0x%llx 0x%08x -> 0x%08x\n", what, (unsigned long long)addr,
               old, v);
        return -1;
    }
    return 0;
}

static int t6050_wait_clear_or_set(const char *what, u64 addr, u32 mask, u32 want, u32 ms)
{
    u64 timeout = timeout_calculate(ms * 1000);
    u32 v;
    while (true) {
        v = read32(addr);
        if ((v & mask) == want)
            return 0;
        if (timeout_expired(timeout)) {
            printf("Windows N1 (T6050): timeout %s: 0x%llx = 0x%08x after %u ms\n", what,
                   (unsigned long long)addr, v, ms);
            return -1;
        }
        udelay(10);
    }
}

static int t6050_resolve_shared(void);
static int t6050_n1_shared_prep(void);

int hv_t6050_apcie0_shared_prep(void)
{
    if (chip_id != T6050 || board_id != T6050_BOARD_J714S)
        return -1;
    if (t6050_resolve_shared() < 0)
        return -1;
    if (tunables_validate_local(T6050_APCIE, "apcie-axi2af-tunables", shared.axi2af_span) ||
        tunables_validate_local(T6050_APCIE, "apcie-phy-tunables", shared.phy_span))
        return -1;
    return t6050_n1_shared_prep();
}

bool hv_t6050_n1_prepared(void)
{
    return t6050_n1_prepared;
}

static bool t6050_shared_resolved;

static int t6050_resolve_shared(void)
{
    if (t6050_shared_resolved)
        return 0;
    int apcie_nodes[8];
    if (adt_path_offset_trace(adt, T6050_APCIE, apcie_nodes) < 0)
        return -1;
    u64 unused;
    struct {
        u64 *dst, *span;
        int idx;
        u64 min_span;
    } regs[] = {
        {&shared.rc, &unused, 1, 0x60},
        {&shared.phy, &shared.phy_span, 2, 0x4004},
        {&shared.phy_ctl, &unused, 3, 0xc},
        {&shared.axi2af, &shared.axi2af_span, 5, 0x444},
        {&shared.aus5_top, &unused, 10, 0x98},
        {&shared.aus5_aon, &unused, 11, 0x60},
        {&shared.i2axi, &unused, 19, 0x84},
    };
    for (size_t i = 0; i < ARRAY_SIZE(regs); i++) {
        if (adt_get_reg(adt, apcie_nodes, "reg", regs[i].idx, regs[i].dst, regs[i].span) ||
            !*regs[i].dst || *regs[i].span < regs[i].min_span) {
            printf("Windows N1 (T6050): apcie0 reg[%d] missing or short\n", regs[i].idx);
            return -1;
        }
    }
    t6050_shared_resolved = true;
    return 0;
}

static int t6050_n1_identity(void)
{
    if (chip_id != T6050 || board_id != T6050_BOARD_J714S)
        return -1;

    int chosen = adt_path_offset(adt, "/chosen");
    int apcie = adt_path_offset(adt, T6050_APCIE);
    int bridge = adt_path_offset(adt, T6050_APCIE_PORT);
    int dart = adt_path_offset(adt, T6050_DART_PATH);
    int gpio = adt_path_offset(adt, "/arm-io/gpio0");
    int smc = adt_path_offset(adt, "/arm-io/smc");
    int smc_nub = adt_path_offset(adt, "/arm-io/smc/iop-smc-nub");
    int smc_pmu = adt_path_offset(adt, "/arm-io/smc/iop-smc-nub/smc-pmu");
    u32 val;

    if (chosen < 0 || apcie < 0 || bridge < 0 || dart < 0 || gpio < 0 || smc < 0 || smc_nub < 0 ||
        smc_pmu < 0)
        return -1;
    if (t6050_prop_u32(chosen, "chip-id", &val, 1) || val != T6050 ||
        t6050_prop_u32(chosen, "board-id", &val, 1) || val != T6050_BOARD_J714S ||
        !adt_is_compatible(adt, apcie, "apcie,t6050") ||
        !adt_is_compatible(adt, dart, "dart,t8110") ||
        !adt_is_compatible(adt, gpio, "gpio,t8101") ||
        !adt_is_compatible(adt, smc, "iop,ascwrap-v6") ||
        !adt_is_compatible(adt, smc_nub, "iop-nub,rtbuddy-v2") ||
        !adt_is_compatible(adt, smc_pmu, "smc-pmu")) {
        printf("Windows N1 (T6050): ADT identity mismatch\n");
        return -1;
    }

    if (t6050_reg_min(T6050_APCIE, 0, T6050_N1_ECAM, T6050_N1_ECAM_SIZE) ||
        t6050_reg_min(T6050_APCIE, 16, T6050_N1_PORT, T6050_N1_PORT_SIZE) ||
        t6050_reg_min(T6050_APCIE, 18, T6050_N1_PHY, T6050_N1_PHY_SIZE) ||
        t6050_reg_min(T6050_DART_PATH, 0, T6050_N1_DART, T6050_N1_DART_SIZE) ||
        t6050_reg_min("/arm-io/gpio0", 0, T6050_N1_PAD - 4 * J714S_PERST_PIN,
                      4 * (J714S_PERST_PIN + 1))) {
        printf("Windows N1 (T6050): ADT primary reg mismatch\n");
        return -1;
    }

    if (t6050_resolve_shared() < 0)
        return -1;

    u32 fn[4], phandle;
    if (t6050_prop_u32(gpio, "AAPL,phandle", &phandle, 1) ||
        t6050_prop_u32(bridge, "function-perst", fn, 4) || fn[0] != phandle ||
        fn[1] != GPIO_FOURCC_GPIO || fn[2] != J714S_PERST_PIN) {
        printf("Windows N1 (T6050): function-perst mismatch\n");
        return -1;
    }
    if (t6050_prop_u32(smc_pmu, "AAPL,phandle", &phandle, 1) ||
        t6050_prop_u32(bridge, "function-reset", fn, 4) || fn[0] != phandle ||
        fn[1] != 0x704b5734U || fn[2] != 0x67503133U || fn[3] != 0x800000U) {
        printf("Windows N1 (T6050): function-reset mismatch\n");
        return -1;
    }

    u32 len;
    const u8 *ranges = adt_getprop(adt, apcie, "ranges", &len);
    if (!ranges || len % 28)
        return -1;
    unsigned found = 0;
    for (u32 off = 0; off < len; off += 28) {
        if (t6050_le32(ranges + off) == 0x02000000U &&
            t6050_le64(ranges + off + 4) == 0x80000000ULL &&
            t6050_le64(ranges + off + 12) == T6050_N1_BAR &&
            t6050_le64(ranges + off + 20) >= T6050_N1_BAR_SIZE)
            found++;
    }
    return found == 1 ? 0 : -1;
}

static int t6050_n1_validate_tunables(void)
{
    int bridge = adt_path_offset(adt, T6050_APCIE_PORT);
    if (bridge < 0)
        return -1;
    if (tunables_validate_local(T6050_APCIE, "apcie-axi2af-tunables", shared.axi2af_span) ||
        tunables_validate_local(T6050_APCIE, "apcie-phy-tunables", shared.phy_span) ||
        tunables_validate_local(T6050_APCIE_PORT, "apcie-config-tunables", T6050_N1_PORT_SIZE) ||
        tunables_validate_local(T6050_APCIE_PORT, "pcie-rc-tunables", 0x1000)) {
        printf("Windows N1 (T6050): required tunables missing or out of bounds\n");
        return -1;
    }
    static const char *const shadows[] = {
        "pcie-rc-gen3-shadow-tunables",
        "pcie-rc-gen4-shadow-tunables",
        "pcie-rc-gen5-shadow-tunables",
    };
    for (unsigned i = 0; i < ARRAY_SIZE(shadows); i++) {
        u32 len = 0;
        if (adt_getprop(adt, bridge, shadows[i], &len) && len &&
            tunables_validate_local(T6050_APCIE_PORT, shadows[i], 0x1000))
            return -1;
    }
    return 0;
}

static int t6050_n1_gpio_hold(void)
{
    u32 pad;
    if (t6050_read(T6050_N1_PAD, 4, &pad) || (pad & GPIO_PERST_LOCK))
        return -1;
    return t6050_checked(T6050_N1_PAD, 4, (pad & ~GPIO_PERST_MASK) | GPIO_PERST_LOW,
                         GPIO_PERST_MASK);
}

static int t6050_n1_shared_prep(void)
{
    if (t6050_resolve_shared() < 0)
        return -1;
    static const char *const keep[] = {"GPIO", "APCIE_GP", "FAB6_SOC", "APHY_GP_AUS5_A"};
    static const char *const raise[] = {"APCIE_SYS_GP", "APCIE_PHY_SW", "APHY_GP_AUS5"};

    for (size_t i = 0; i < ARRAY_SIZE(keep); i++) {
        if (pmgr_power_is_on(0, keep[i]) != 1) {
            printf("Windows N1 (T6050): %s is not active\n", keep[i]);
            return -1;
        }
    }
    for (size_t i = 0; i < ARRAY_SIZE(raise); i++) {
        uintptr_t ps = pmgr_psreg_by_name(0, raise[i]);
        if (!ps || pmgr_power_on(0, raise[i]) || (read32(ps) & BIT(28))) {
            printf("Windows N1 (T6050): failed to power on %s\n", raise[i]);
            return -1;
        }
    }
    if (t6050_wait_clear_or_set("AUS5 top +0x94 bit 1", shared.aus5_top + 0x94, BIT(1), 0, 100))
        return -1;

    if ((read32(shared.phy_ctl + 0x08) & BIT(4)) && (read32(shared.rc + 0x58) & BIT(0))) {
        printf("Windows N1 (T6050): shared GP init already active\n");
        return 0;
    }

    if (read32(shared.phy_ctl + 0x08)) {
        printf("Windows N1 (T6050): shared PHY status 0x%x not cold\n",
               read32(shared.phy_ctl + 0x08));
        return -1;
    }
    if (t6050_rmw_check("AUS5 aon +0x5c bit 2", shared.aus5_aon + 0x5c, 0, BIT(2)))
        return -1;
    if (tunables_apply_local_addr(T6050_APCIE, "apcie-axi2af-tunables", shared.axi2af) ||
        tunables_check_local_addr(T6050_APCIE, "apcie-axi2af-tunables", shared.axi2af,
                                  t6050_axi2af_excuses)) {
        printf("Windows N1 (T6050): axi2af tunables failed\n");
        return -1;
    }
    write32(shared.rc + 0x04, 0);
    if (read32(shared.rc + 0x04))
        return -1;
    if (tunables_apply_local_addr(T6050_APCIE, "apcie-phy-tunables", shared.phy) ||
        tunables_check_local_addr(T6050_APCIE, "apcie-phy-tunables", shared.phy, NULL)) {
        printf("Windows N1 (T6050): phy tunables failed\n");
        return -1;
    }
    if (t6050_wait_clear_or_set("refclk", shared.phy + 0x4000, BIT(31), BIT(31), 250) ||
        t6050_rmw_check("H+0x04 bit 4", shared.phy_ctl + 0x04, 0, BIT(4)) ||
        t6050_wait_clear_or_set("H+0x08 bit 4", shared.phy_ctl + 0x08, BIT(4), BIT(4), 250) ||
        t6050_rmw_check("H+0x04 bit 5 clear", shared.phy_ctl + 0x04, BIT(5), 0) ||
        t6050_wait_clear_or_set("H+0x08 bit 0", shared.phy_ctl + 0x08, BIT(0), BIT(0), 250) ||
        t6050_rmw_check("refclk enable", shared.phy + 0x4000, 0, BIT(0)) ||
        t6050_rmw_check("H+0x00 bit 27", shared.phy_ctl + 0x00, 0, BIT(27)))
        return -1;
    write32(shared.rc + 0x54, 0x140);
    if (t6050_rmw_check("RC run", shared.rc + 0x50, 0, BIT(0)) ||
        t6050_wait_clear_or_set("RC ready", shared.rc + 0x58, BIT(0), BIT(0), 250))
        return -1;
    return 0;
}

static int t6050_find_pcie_cap(u64 rp)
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

static int t6050_n1_port_train(bool *port_ready)
{
    static const u32 port_reset[][2] = {
        {0x088, 0x110},   {0x100, 0xffffffff}, {0x148, 0xffffffff}, {0x210, 0xffffffff},
        {0x080, 0},       {0x084, 0},          {0x104, 0xffffffff}, {0x124, 0x100},
        {0x16c, 0},       {0x13c, 0},          {0x800, 0x100100},   {0x808, 0x1001ff},
        {0x82c, 0x10000}, {0x130, 0x03020000}, {0x140, 0x10},       {0x144, 0x253770},
        {0x21c, 0},       {0x834, 0},          {0x83c, 0},
    };
    static const struct {
        u32 sel;
        const char *prop;
    } shadows[] = {
        {0, "pcie-rc-gen3-shadow-tunables"},
        {1 << 24, "pcie-rc-gen4-shadow-tunables"},
        {0, "pcie-rc-gen5-shadow-tunables"},
    };

    enum exc_guard_t saved = exc_guard;
    int before = exc_count;
    int ret = -1;
    /* Mixed MMIO reads and writes: use GUARD_SKIP so faulting stores never clobber Rt. */
    exc_guard = GUARD_SKIP | GUARD_SILENT;

    /* Stage B: port-local reset table */
    for (size_t i = 0; i < ARRAY_SIZE(port_reset); i++)
        write32(T6050_N1_PORT + port_reset[i][0], port_reset[i][1]);
    for (unsigned i = 0; i < 64; i++)
        write32(T6050_N1_PORT + PORT_RID2SID + 4u * i, 0);
    for (unsigned i = 0; i < 3; i++)
        write32(T6050_N1_PORT + PORT_RID2SID + 4u * i, BIT(31) | (0x0100u + i));
    if ((read32(T6050_N1_PORT + PORT_LTSSMCTL) & BIT(0)) ||
        (read32(T6050_N1_PORT + PORT_MSICFG) & BIT(0)) ||
        (read32(T6050_N1_PORT + PORT_APPCLK) & BIT(0)) ||
        !(read32(T6050_N1_PORT + PORT_INT_RESET) & BIT(16)) ||
        (read32(T6050_N1_PORT + PORT_INT_RESET) & BIT(0)))
        goto out;

    /* Stage C: config tunables, app clock, internal reset handshake */
    if (tunables_apply_local_addr(T6050_APCIE_PORT, "apcie-config-tunables", T6050_N1_PORT) < 0)
        goto out;
    if (t6050_rmw_check("APPCLK", T6050_N1_PORT + PORT_APPCLK, 0, BIT(0)))
        goto out;
    {
        u64 timeout = timeout_calculate(10 * 1000);
        while ((read32(T6050_N1_PORT + PORT_CLKRST) & (BIT(0) | BIT(16))) == (BIT(0) | BIT(16))) {
            if (timeout_expired(timeout))
                goto out;
            udelay(10);
        }
    }
    if (t6050_rmw_check("int reset bit 0", T6050_N1_PORT + PORT_INT_RESET, 0, BIT(0)) ||
        t6050_wait_clear_or_set("clk/rst bit 0", T6050_N1_PORT + PORT_CLKRST, BIT(0), BIT(0), 20) ||
        t6050_rmw_check("int reset bit 16 clear", T6050_N1_PORT + PORT_INT_RESET, BIT(16), 0) ||
        t6050_wait_clear_or_set("port ready", T6050_N1_PORT + PORT_STATUS, BIT(0), BIT(0), 250) ||
        t6050_rmw_check("APPCLK bit 8", T6050_N1_PORT + PORT_APPCLK, 0, BIT(8)) ||
        t6050_wait_clear_or_set("port not busy", T6050_N1_PORT + PORT_LINKSTS, BIT(2), 0, 250))
        goto out;

    /* Stage D: root-port DBI tunables, Gen3 x1 */
    int cap = t6050_find_pcie_cap(T6050_N1_ECAM);
    if (cap < 0)
        goto out;
    if (t6050_rmw_check("DBI write enable", T6050_N1_ECAM + DBI_RO_WR_EN, 0, BIT(0)))
        goto out;
    if (tunables_apply_local_addr(T6050_APCIE_PORT, "pcie-rc-tunables", T6050_N1_ECAM) < 0) {
        clear32(T6050_N1_ECAM + DBI_RO_WR_EN, BIT(0));
        goto out;
    }
    for (size_t i = 0; i < ARRAY_SIZE(shadows); i++) {
        u32 len = 0;
        if (!adt_getprop(adt, adt_path_offset(adt, T6050_APCIE_PORT), shadows[i].prop, &len) ||
            !len)
            continue;
        if (t6050_rmw_check("shadow select", T6050_N1_ECAM + DBI_SHADOW_SEL, 3U << 24,
                            shadows[i].sel) ||
            tunables_apply_local_addr(T6050_APCIE_PORT, shadows[i].prop, T6050_N1_ECAM) < 0) {
            clear32(T6050_N1_ECAM + DBI_RO_WR_EN, BIT(0));
            goto out;
        }
    }
    if (t6050_rmw_check("Gen3 EQ", T6050_N1_ECAM + DBI_GEN3_EQ, 0, BIT(0))) {
        clear32(T6050_N1_ECAM + DBI_RO_WR_EN, BIT(0));
        goto out;
    }
    u16 lnkctl2 = read16(T6050_N1_ECAM + cap + PCI_EXP_LNKCTL2);
    write16(T6050_N1_ECAM + cap + PCI_EXP_LNKCTL2, (lnkctl2 & ~0xfU) | 3U);
    if ((read16(T6050_N1_ECAM + cap + PCI_EXP_LNKCTL2) & 0xfU) != 3U) {
        clear32(T6050_N1_ECAM + DBI_RO_WR_EN, BIT(0));
        goto out;
    }
    if (t6050_rmw_check("link width 1", T6050_N1_ECAM + DBI_LINK_WIDTH, 0x3fU << 16, 1U << 16) ||
        t6050_rmw_check("lanes 1", T6050_N1_ECAM + DBI_GEN2_CTRL, 0x1fU << 8, 1U << 8) ||
        t6050_rmw_check("link cap x1", T6050_N1_ECAM + cap + PCI_EXP_LNKCAP, 0x3fU << 4, 1U << 4) ||
        t6050_rmw_check("DBI write lock", T6050_N1_ECAM + DBI_RO_WR_EN, BIT(0), 0))
        goto out;
    write16(T6050_N1_ECAM + cap + PCI_EXP_LNKCTL,
            read16(T6050_N1_ECAM + cap + PCI_EXP_LNKCTL) | 0x400U);
    if (t6050_rmw_check("speed change", T6050_N1_ECAM + DBI_GEN2_CTRL, 0, BIT(17)))
        goto out;
    write32(shared.i2axi + 0x80, 1);

    sysop("dsb sy");
    sysop("isb");
    if (exc_count != before)
        goto out;
    if (port_ready)
        *port_ready = true;

    /* Stage E: lane PHY, refclk, PERST# release, LTSSM, link up */
    if (read32(T6050_N1_PHY) & BIT(28))
        goto out;
    if (t6050_rmw_check("lane clk0 req", T6050_N1_PHY, 0, BIT(0)) ||
        t6050_wait_clear_or_set("lane clk0 ack", T6050_N1_PHY, BIT(2), BIT(2), 50) ||
        t6050_rmw_check("lane clk1 req", T6050_N1_PHY, 0, BIT(1)) ||
        t6050_wait_clear_or_set("lane clk1 ack", T6050_N1_PHY, BIT(3), BIT(3), 50) ||
        t6050_rmw_check("lane bit 4 clear", T6050_N1_PHY, BIT(4), 0))
        goto out;
    mdelay(1);
    if (t6050_rmw_check("lane bit 9", T6050_N1_PHY, 0, BIT(9)) ||
        t6050_rmw_check("lane bit 10", T6050_N1_PHY, 0, BIT(10)))
        goto out;
    udelay(1000); /* t-refclk-to-perst */

    u32 old_pad = read32(T6050_N1_PAD);
    if (old_pad & GPIO_PERST_LOCK)
        goto out;
    u32 want_pad = (old_pad & ~GPIO_PERST_MASK) | GPIO_PERST_LOW | 1U;
    write32(T6050_N1_PAD, want_pad);
    if ((read32(T6050_N1_PAD) ^ want_pad) & GPIO_PERST_MASK)
        goto out;

    if (t6050_rmw_check("LTSSM start", T6050_N1_PORT + PORT_LTSSMCTL, 0, BIT(0)) ||
        t6050_poll(T6050_N1_PORT + PORT_LINKSTS, BIT(0), BIT(0), 1000000))
        goto out;
    mdelay(100);
    write32(T6050_N1_ECAM + 0x18, 0x00010100U);

    u32 linksts = read32(T6050_N1_PORT + PORT_LINKSTS);
    u32 rc_id = read32(T6050_N1_ECAM);
    u32 ep_id = read32(T6050_N1_CTRL);
    printf("Windows N1 (T6050): link up (0x%x), RC %04x:%04x, EP %04x:%04x\n", linksts,
           rc_id & 0xffff, rc_id >> 16, ep_id & 0xffff, ep_id >> 16);
    sysop("dsb sy");
    sysop("isb");
    if ((linksts & BIT(0)) && exc_count == before)
        ret = 0;

out:
    exc_guard = saved;
    return ret;
}

static int t6050_n1_endpoints_clean(void)
{
    u32 id = 0, command = 0;
    if (t6050_read(T6050_N1_ECAM, 4, &id) || (id & 0xffffU) != 0x106bU ||
        ((id >> 16) & 0xff00U) != 0x1000U) {
        printf("Windows N1 (T6050): RC id=%#x\n", id);
        return -1;
    }
    for (unsigned function = 0; function < 3; function++) {
        u64 base = T6050_N1_CTRL + function * 0x1000ULL;
        if (t6050_read(base, 4, &id))
            return -1;
        if (function && (id & 0xffffU) == 0xffffU)
            continue;
        if ((!function && id != 0x1900106bU && id != 0x1901106bU) ||
            (function && id != (((0x1901U + function) << 16) | 0x106bU)) ||
            t6050_read(base + 4, 2, &command) || (command & 4U)) {
            printf("Windows N1 (T6050): EP f%u id=%#x cmd=%#x\n", function, id, command);
            return -1;
        }
    }
    return 0;
}

static int t6050_n1_dart_clean(void)
{
    const u32 offsets[] = {0, 8, 12, 0x200, 0x1000, 0x1400, 0x80};
    u32 v[ARRAY_SIZE(offsets)];
    for (unsigned i = 0; i < ARRAY_SIZE(offsets); i++) {
        if (t6050_read(T6050_N1_DART + offsets[i], 4, &v[i]))
            return -1;
    }
    u32 p1 = v[0], p3 = v[1], p4 = v[2], protect = v[3], tcr = v[4], ttbr = v[5], cmd = v[6];
    u32 ver = p3 & 0xffffU;
    u32 sids = p4 & 0x1ffU;
    if (((p1 >> 24) & 15U) != 14U || ((p3 >> 24) & 63U) != 42U || ((p3 >> 16) & 63U) < 36U ||
        ((p3 >> 16) & 63U) > 42U || ver < 0x100U || ver >= 0x300U || !sids || sids > 256U ||
        (protect & 1U) || tcr || ttbr || (cmd & 0x80000000U)) {
        printf("Windows N1 (T6050): DART unclean p1=%#x p3=%#x p4=%#x prot=%#x tcr=%#x ttbr=%#x "
               "cmd=%#x\n",
               p1, p3, p4, protect, tcr, ttbr, cmd);
        return -1;
    }
    return 0;
}

static int t6050_n1_dart_acquire(bool allow_stale_ttbr)
{
    u32 p1, p2, p3, p4, protect;
    if (t6050_read(T6050_N1_DART, 4, &p1) || t6050_read(T6050_N1_DART + 4, 4, &p2) ||
        t6050_read(T6050_N1_DART + 8, 4, &p3) || t6050_read(T6050_N1_DART + 12, 4, &p4) ||
        t6050_read(T6050_N1_DART + 0x200, 4, &protect))
        return -1;
    u32 ver = p3 & 0xffffU;
    u32 sids = p4 & 0x1ffU;
    printf("Windows N1 (T6050): DART p1=%#x p3=%#x p4=%#x prot=%#x\n", p1, p3, p4, protect);
    if (((p1 >> 24) & 15U) != 14U || ((p3 >> 24) & 63U) != 42U || ((p3 >> 16) & 63U) < 36U ||
        ((p3 >> 16) & 63U) > 42U || ver < 0x100U || ver >= 0x300U || !sids || sids > 256U ||
        (protect & 1U))
        return -1;

    for (unsigned sid = 0; sid < sids; sid++) {
        u32 tcr, ttbr;
        if (t6050_read(T6050_N1_DART + 0x1000 + 4 * sid, 4, &tcr) ||
            t6050_read(T6050_N1_DART + 0x1400 + 4 * sid, 4, &ttbr))
            return -1;
        if (tcr > 1U || (!allow_stale_ttbr && (ttbr & 1U))) {
            printf("Windows N1 (T6050): active DART SID%u (TCR=%#x TTBR=%#x)\n", sid, tcr, ttbr);
            return -1;
        }
    }
    for (unsigned sid = 0; sid < sids; sid++) {
        if (t6050_checked(T6050_N1_DART + 0x1000 + 4 * sid, 4, 0, ~0U) ||
            t6050_checked(T6050_N1_DART + 0x1400 + 4 * sid, 4, 0, ~0U))
            return -1;
    }
    if (t6050_write(T6050_N1_DART + 0xc00, 4, ~0U))
        return -1;
    if (ver >= 0x202U) {
        u32 pending;
        if (t6050_read(T6050_N1_DART + 0x4000, 4, &pending))
            return -1;
        if (pending && t6050_write(T6050_N1_DART + 0x4000, 4, pending))
            return -1;
        if (t6050_read(T6050_N1_DART + 0x4000, 4, &pending) || pending)
            return -1;
    }
    if (t6050_checked(T6050_N1_DART + 0x104, 4, 0, ~0U))
        return -1;

    /* T8110 v2 CTC flush (if supported) + per-SID TLB invalidation across all cleared SIDs */
    if (p2 & BIT(4)) {
        if (t6050_write(T6050_N1_DART + 0x600, 4, 1U) ||
            t6050_poll(T6050_N1_DART + 0x600, 1U, 0, 100000))
            return -1;
    }
    u32 flush_base = 0x100U | (ver >= 0x202U ? 0x8000U : 0U);
    for (unsigned sid = 0; sid < sids; sid++) {
        u32 flush_cmd = flush_base | (sid & 0xffU);
        if (t6050_poll(T6050_N1_DART + 0x80, 0x80000000U, 0, 100000) ||
            t6050_write(T6050_N1_DART + 0x80, 4, flush_cmd) ||
            t6050_poll(T6050_N1_DART + 0x80, 0x80000000U, 0, 100000))
            return -1;
    }

    for (unsigned sid = 0; sid < sids; sid++) {
        u32 tcr, ttbr;
        if (t6050_read(T6050_N1_DART + 0x1000 + 4 * sid, 4, &tcr) ||
            t6050_read(T6050_N1_DART + 0x1400 + 4 * sid, 4, &ttbr) || tcr || ttbr)
            return -1;
    }
    return 0;
}

static int t6050_n1_assign_control(void)
{
    u32 old, high = 0, mask = 0, high_mask = ~0U;
    if (t6050_checked(T6050_N1_CTRL + 4, 2, 0, 7) || t6050_read(T6050_N1_CTRL + 0x10, 4, &old))
        return -1;
    u32 memory_type = old & 6U;
    if ((old & 1U) || (memory_type != 0 && memory_type != 4U))
        return -1;
    bool wide = (old & 6U) == 4U;
    if ((wide && t6050_read(T6050_N1_CTRL + 0x14, 4, &high)) ||
        t6050_write(T6050_N1_CTRL + 0x10, 4, ~0U) ||
        (wide && t6050_write(T6050_N1_CTRL + 0x14, 4, ~0U)))
        return -1;
    int res = t6050_read(T6050_N1_CTRL + 0x10, 4, &mask) ||
              (wide && t6050_read(T6050_N1_CTRL + 0x14, 4, &high_mask));
    if (t6050_write(T6050_N1_CTRL + 0x10, 4, old) ||
        (wide && t6050_write(T6050_N1_CTRL + 0x14, 4, high)))
        return -1;
    u32 size = ~(mask & ~15U) + 1U;
    if (res || high_mask != ~0U || (mask & 15U) != (old & 15U) || !size || (size & (size - 1U)) ||
        size < 0x10000U || size > 0x200000U)
        return -1;
    return t6050_checked(T6050_N1_ECAM + 0x18, 4, 0x00010100U, 0x00ffffffU) ||
                   t6050_checked(T6050_N1_ECAM + 0x20, 4, 0x80508000U, 0xfff0fff0U) ||
                   t6050_checked(T6050_N1_ECAM + 0x24, 4, 0x0000fff0U, 0xfff0fff0U) ||
                   t6050_checked(T6050_N1_ECAM + 4, 2, 2U, 7U) ||
                   t6050_checked(T6050_N1_CTRL + 0x10, 4, 0x80000000U | (old & 15U), ~0U) ||
                   (wide && t6050_checked(T6050_N1_CTRL + 0x14, 4, 0, ~0U)) ||
                   t6050_checked(T6050_N1_CTRL + 4, 2, 2U, 7U)
               ? -1
               : 0;
}

static int t6050_n1_hold(void)
{
    u32 pad, value;
    int failed = 0;
    if (t6050_read(T6050_N1_PAD, 4, &pad) || (pad & GPIO_PERST_LOCK))
        return -1;
    if (t6050_read(T6050_N1_PORT + 0x800, 4, &value) ||
        t6050_write(T6050_N1_PORT + 0x800, 4, value | 0x100U))
        failed = 1;
    if (t6050_write(T6050_N1_PORT + 0x88, 4, 0x11U))
        failed = 1;
    (void)t6050_poll(T6050_N1_PORT + 0x88, 1, 0, 500000);
    if (t6050_write(T6050_N1_ECAM + 4, 2, 0) || t6050_write(T6050_N1_ECAM + 0x18, 4, 0))
        failed = 1;
    if (t6050_read(T6050_N1_PHY, 4, &value) || t6050_write(T6050_N1_PHY, 4, value & ~0x80000000U))
        failed = 1;
    if (t6050_checked(T6050_N1_PAD, 4, (pad & ~GPIO_PERST_MASK) | GPIO_PERST_LOW,
                      GPIO_PERST_MASK))
        failed = 1;
    if (t6050_poll(T6050_N1_PORT + 0x804, 4, 0, 50000) ||
        t6050_poll(T6050_N1_PORT + 0x820, 0x1ff, 0, 100000) ||
        t6050_read(T6050_N1_PORT + 0x13c, 4, &value) ||
        t6050_write(T6050_N1_PORT + 0x13c, 4, value | 0x100U) ||
        t6050_poll(T6050_N1_ECAM + 0x728, 0x3f, 0x14, 200000) ||
        t6050_poll(T6050_N1_PORT + 0x208, 0x1001, 0, 200000))
        failed = 1;
    return failed ? -1 : 0;
}

int hv_t6050_n1_prepare(void *descriptor, size_t size)
{
    if (!descriptor || size != HV_WINDOWS_N1_DESCRIPTOR_SIZE) {
        printf("Windows N1 (T6050): descriptor buffer/size rejected\n");
        return -1;
    }
    memset(descriptor, 0, size);
    if (!hv_windows_can_prepare_device()) {
        printf("Windows N1 (T6050): Windows lifecycle rejected before admission\n");
        return -1;
    }
    if (t6050_n1_attempted) {
        printf("Windows N1 (T6050): repeated attempt rejected\n");
        return -1;
    }
    if (t6050_n1_identity() || t6050_n1_validate_tunables()) {
        printf("Windows N1 (T6050): identity or tunables rejected before hardware changes\n");
        return -1;
    }
    t6050_n1_attempted = true;

    bool port_ready = false;
    u32 rom_stage = ~0U;
    const char *phase = "GPIO clamp";
    if (t6050_n1_gpio_hold())
        goto fail;

    phase = "shared GP power/PHY prep";
    if (t6050_n1_shared_prep())
        goto fail;

    /* Pre-guest only: EL2 owns SMC before Windows boots. */
    phase = "SMC function-reset";
    if (smc_adt_function_reset(T6050_APCIE_PORT, 50) < 0)
        goto fail;
    mdelay(100);

    phase = "port/LTSSM training";
    if (t6050_n1_port_train(&port_ready))
        goto fail;

    phase = "initial endpoint BME";
    if (t6050_n1_endpoints_clean())
        goto fail;

    phase = "DART acquire";
    if (t6050_n1_dart_acquire(false))
        goto fail;

    phase = "DART before BAR";
    if (t6050_n1_dart_clean())
        goto fail;

    phase = "control BAR assign";
    if (t6050_n1_assign_control())
        goto fail;

    phase = "DART after BAR";
    if (t6050_n1_dart_clean())
        goto fail;

    phase = "final endpoint BME";
    if (t6050_n1_endpoints_clean())
        goto fail;

    phase = "control ROM";
    if (t6050_read(T6050_N1_BAR + 0x8000, 4, &rom_stage) || rom_stage != 0)
        goto fail;

    u8 *out = descriptor;
    t6050_put_le(out, 0x4831574eU, 4); /* "NW1H" */
    t6050_put_le(out + 4, 1U, 2);
    t6050_put_le(out + 6, size, 2);
    t6050_put_le(out + 8, 7U, 4);
    t6050_put_le(out + 12, T6050, 4);
    t6050_put_le(out + 16, T6050_BOARD_J714S, 4);
    t6050_put_le(out + 20, 0x32354776U, 4);
    for (unsigned i = 0; i < 3; i++)
        t6050_put_le(out + 24 + i * 2, 0x100U + i, 2);
    for (unsigned i = 0; i < 6; i++) {
        t6050_put_le(out + 32 + i * 16, t6050_n1_resources[i][0], 8);
        t6050_put_le(out + 40 + i * 16, t6050_n1_resources[i][1], 8);
    }
    t6050_n1_prepared = true;
    printf("Windows N1 (T6050): NW1H v1 ready; cold ROM, DART SID0 clean, BME off\n");
    return 0;

fail:
    printf("Windows N1 (T6050): failure at %s (port_ready=%d rom=%#x)\n", phase, port_ready,
           rom_stage);
    if (!port_ready) {
        if (t6050_n1_gpio_hold()) {
            printf("Windows N1 (T6050): GPIO PERST clamp failed; quarantining session\n");
            return -2;
        }
        printf("Windows N1 (T6050): PERST held; continuing without N1\n");
        return -1;
    }
    if (t6050_n1_hold()) {
        printf("Windows N1 (T6050): cannot prove PERST/link drain; quarantining session\n");
        return -2;
    }
    printf("Windows N1 (T6050): held in reset; continuing without N1\n");
    return -1;
}

static bool t6050_n1_census_address(u64 address)
{
    static const u64 addresses[] = {
        T6050_N1_PORT + 0x208, T6050_N1_ECAM,          T6050_N1_CTRL,          T6050_N1_CTRL + 4,
        T6050_N1_CTRL + 0x10,  T6050_N1_CTRL + 0x14,   T6050_N1_CTRL + 0x1000, T6050_N1_CTRL + 0x1004,
        T6050_N1_CTRL + 0x2000, T6050_N1_CTRL + 0x2004, T6050_N1_BAR + 0x8000, T6050_N1_DART,
        T6050_N1_DART + 8,     T6050_N1_DART + 0xc,    T6050_N1_DART + 0x200,  T6050_N1_DART + 0x1000,
        T6050_N1_DART + 0x1400,
    };
    for (unsigned i = 0; i < ARRAY_SIZE(addresses); ++i)
        if (address == addresses[i])
            return true;
    return false;
}

bool hv_t6050_n1_census_hvc(u64 regs[4])
{
    if (regs[0] != HV_WINDOWS_N1_READ_CALL)
        return false;

    int status = HV_WINDOWS_N1_READ_UNAVAILABLE;
    u32 value = 0;
    if (!t6050_n1_prepared || smp_id() != boot_cpu_idx || exc_guard != GUARD_OFF ||
        (mrs(DAIF) & BIT(8)) || (mrs(ISR_EL1) & BIT(8)))
        goto out;
    status = HV_WINDOWS_N1_READ_INVALID;
    if (regs[1] == HV_WINDOWS_N1_CAPS_ADDRESS && regs[2] == HV_WINDOWS_N1_READ_VERSION &&
        !regs[3]) {
        status = HV_WINDOWS_N1_READ_OK;
        value = HV_WINDOWS_N1_CAP_RELINK;
        goto out;
    }
    if (regs[2] != HV_WINDOWS_N1_READ_VERSION || regs[3] || !t6050_n1_census_address(regs[1]))
        goto out;
    status = t6050_read(regs[1], 4, &value) ? HV_WINDOWS_N1_READ_FAULT : HV_WINDOWS_N1_READ_OK;
out:
    regs[0] = HV_WINDOWS_N1_READ_ACK;
    regs[1] = (u64)(long long)status;
    regs[2] = status == HV_WINDOWS_N1_READ_OK ? value : 0;
    regs[3] = HV_WINDOWS_N1_READ_VERSION;
    return true;
}

static int t6050_n1_relink(u32 *detail)
{
    u32 value;
    bool port_ready = false;
    if (t6050_n1_relinks >= 8) {
        *detail = t6050_n1_relinks;
        return HV_WINDOWS_N1_RELINK_EXHAUSTED;
    }
    t6050_n1_relinks++;
    printf("Windows N1 (T6050): guest relink %u requested; clamping PERST + SMC radio reset\n",
           t6050_n1_relinks);
    *detail = 1;
    if (t6050_n1_gpio_hold())
        goto fail;
    mdelay(20);
    if (smc_adt_function_reset_keep_awake(T6050_APCIE_PORT, 50))
        goto fail;
    mdelay(100);
    *detail = 2;
    if (t6050_n1_port_train(&port_ready))
        goto fail;
    *detail = 3;
    if (t6050_n1_endpoints_clean())
        goto fail;
    if (t6050_n1_dart_clean()) {
        if (t6050_n1_dart_acquire(true) || t6050_n1_dart_clean())
            goto fail;
    }
    *detail = 4;
    if (t6050_n1_assign_control())
        goto fail;
    *detail = 5;
    if (t6050_n1_dart_clean() || t6050_n1_endpoints_clean())
        goto fail;
    *detail = 6;
    if (t6050_read(T6050_N1_BAR + 0x8000, 4, &value) || value != 0)
        goto fail;
    *detail = t6050_n1_relinks;
    printf("Windows N1 (T6050): guest relink %u complete\n", t6050_n1_relinks);
    return HV_WINDOWS_N1_RELINK_OK;
fail:
    printf("Windows N1 (T6050): guest relink %u failed at phase %u (port_ready=%d); holding PERST\n",
           t6050_n1_relinks, *detail, port_ready);
    (void)t6050_n1_gpio_hold();
    return HV_WINDOWS_N1_RELINK_FAILED;
}

bool hv_t6050_n1_relink_hvc(u64 regs[4])
{
    if (regs[0] != HV_WINDOWS_N1_RELINK_CALL)
        return false;
    int status = HV_WINDOWS_N1_RELINK_UNAVAILABLE;
    u32 detail = 0;
    if (!t6050_n1_prepared || smp_id() != boot_cpu_idx || exc_guard != GUARD_OFF ||
        (mrs(DAIF) & BIT(8)) || (mrs(ISR_EL1) & BIT(8)))
        goto out;
    status = HV_WINDOWS_N1_RELINK_INVALID;
    if (regs[1] || regs[2] != HV_WINDOWS_N1_RELINK_VERSION || regs[3])
        goto out;
    status = t6050_n1_relink(&detail);
out:
    regs[0] = HV_WINDOWS_N1_RELINK_ACK;
    regs[1] = (u64)(long long)status;
    regs[2] = detail;
    regs[3] = HV_WINDOWS_N1_RELINK_VERSION;
    return true;
}
