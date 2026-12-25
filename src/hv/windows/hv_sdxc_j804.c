/* SPDX-License-Identifier: GPL-2.0-only */

/*
 * J804 (T8152, board_id 0x22) Genesys Logic GL9755 SDXC card reader
 * (PCIe apcie port 2, 00:02.0 -> 02:00.0, 17a0:9755) EL2 pass-through.
 *
 * Keeps dart-apcie2 carrier-owned with a 4-level Gen3 DART identity map
 * strictly confined to guest RAM [ram_base, ram_end), and exposes GL9755
 * to Windows pci.sys via a synthetic single-bus ECAM hook at 0xF90000000
 * (00:00.0 -> physical 02:00.0) so it never collides with Port 0 (N1).
 */

#include "hv_sdxc_j804.h"
#include "adt.h"
#include "cpu_regs.h"
#include "dart.h"
#include "exception.h"
#include "hv.h"
#include "hv_t8152.h"
#include "hv_usb_dart.h"
#include "malloc.h"
#include "memory.h"
#include "soc.h"
#include "bringup_t8152.h"
#include "tunables.h"
#include "utils.h"

#define J804_BOARD_ID 0x22

#define J804_APCIE_PATH   "/arm-io/apcie"
#define J804_BRIDGE2_PATH "/arm-io/apcie/pci-bridge2"
#define J804_DART2_PATH   "/arm-io/dart-apcie2"
#define J804_GPIO0_PATH   "/arm-io/gpio0"

/* /arm-io/apcie reg[] indices for port 2 (verified from ADT) */
#define APCIE_REG_ECAM      0
#define APCIE_REG_PORT2     22
#define APCIE_REG_PORT2_PHY 24

/* Port register offsets (T8152) */
#define PORT_LTSSMCTL  0x080
#define PORT_PIPE_STS  0x0a8
#define PORT_LINKSTS   0x208
#define PORT_APPCLK    0x800
#define PORT_STATUS    0x804
#define PORT_PERST     0x82c
#define PORT_RID2SID   0x3000
#define PORT_RID2SID_V BIT(31)

#define DBI_RO_WR 0x8bc

/* Gen3 DART registers */
#define DART_PARAMS1         0x000
#define DART_PARAMS3         0x008
#define DART_PARAMS4         0x00c
#define DART_PROTECT         0x200
#define DART_ENABLE_STREAMS  0xc00
#define DART_DISABLE_STREAMS 0xc20
#define DART_TCR(sid)        (0x1000 + 4u * (sid))
#define DART_TTBR(sid)       (0x1400 + 4u * (sid))
#define DART_EXCEPTION       0x4000
#define DART_GEN3_PARAMS3    0x2a2a0300u

#define GL9755_VENDOR_DEVICE 0x975517a0u
#define SDXC_SID             0u
#define SDXC_RID             0x0200u /* bus 2, dev 0, fn 0 */

static bool sdxc_ready;
static u64 sdxc_ecam_base;
static u64 sdxc_rc_ecam;
static u64 sdxc_ep_ecam;
static u64 sdxc_port_base;
static u64 sdxc_phy_base;
static u64 sdxc_dart_base;
static u64 sdxc_perst_pad;
static u64 *sdxc_dart_tables;
static u32 sdxc_dart_ntables;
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

static int sdxc_apply_optional_tunables(int node, const char *prop, u64 base)
{
    if (!adt_getprop(adt, node, prop, NULL))
        return 0;
    return tunables_apply_local_addr(J804_BRIDGE2_PATH, prop, base);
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
    int apcie = adt_path_offset(adt, J804_APCIE_PATH);
    int bridge = adt_path_offset(adt, J804_BRIDGE2_PATH);
    int dart = adt_path_offset(adt, J804_DART2_PATH);
    int gpio = adt_path_offset(adt, J804_GPIO0_PATH);

    if (apcie < 0 || bridge < 0 || dart < 0 || gpio < 0)
        return -1;
    if (!adt_is_compatible(adt, dart, "dart,gen3"))
        return -1;

    u64 ecam_sz = 0, port_sz = 0, phy_sz = 0, dart_sz = 0, gpio_base = 0, gpio_sz = 0;
    if (sdxc_adt_get_reg(J804_APCIE_PATH, APCIE_REG_ECAM, &sdxc_ecam_base, &ecam_sz) < 0 ||
        sdxc_adt_get_reg(J804_APCIE_PATH, APCIE_REG_PORT2, &sdxc_port_base, &port_sz) < 0 ||
        sdxc_adt_get_reg(J804_APCIE_PATH, APCIE_REG_PORT2_PHY, &sdxc_phy_base, &phy_sz) < 0 ||
        sdxc_adt_get_reg(J804_DART2_PATH, 0, &sdxc_dart_base, &dart_sz) < 0 ||
        sdxc_adt_get_reg(J804_GPIO0_PATH, 0, &gpio_base, &gpio_sz) < 0)
        return -1;

    if (ecam_sz < 0x300000UL || port_sz < 0x4000UL || dart_sz < 0x4700UL)
        return -1;

    /* Resolve PERST# pin from pci-bridge2 function-perst = <phandle, "GPIO", pin, flags>. */
    u32 perst_len = 0;
    const u32 *perst = adt_getprop(adt, bridge, "function-perst", &perst_len);
    if (!perst || perst_len < 16 || perst[1] != 0x4750494fu)
        return -1;
    u32 perst_pin = perst[2];
    if (perst_pin * 4UL + 4UL > gpio_sz)
        return -1;

    sdxc_perst_pad = gpio_base + 4UL * perst_pin;
    sdxc_rc_ecam = sdxc_ecam_base + (2UL << 15);  /* 00:02.0 */
    sdxc_ep_ecam = sdxc_ecam_base + (2UL << 20);  /* 02:00.0 */
    return 0;
}

static int sdxc_train_port2(void)
{
    int bridge = adt_path_offset(adt, J804_BRIDGE2_PATH);
    if (bridge < 0)
        return -1;

    /* Assert PERST# low before port reset. */
    u32 pad = 0;
    if (sdxc_guarded_read32(sdxc_perst_pad, &pad) < 0 || (pad & BIT(21)))
        return -1;
    write32(sdxc_perst_pad, (pad & ~0xfu) | 0x2u);
    udelay(1000);

    enum exc_guard_t saved = exc_guard;
    int before = exc_count;
    exc_guard = GUARD_MARK | GUARD_SILENT;

    static const u32 port_reset[][2] = {
        {0x88, 0x110},       {0x148, 0xffffffff}, {0x210, 0xffffffff}, {0x84, 0},
        {0x104, 0xfffffff0}, {0x124, 0x100},      {0x16c, 0},          {0x13c, 0},
        {0x800, 0x100100},   {0x808, 0x1001ff},   {0x82c, 0x10000},    {0x130, 0x208},
        {0x140, 0x10},       {0x144, 0x253770},   {0x834, 0},          {0x83c, 0},
    };
    int ret = -1;
    for (size_t i = 0; i < ARRAY_SIZE(port_reset); i++)
        write32(sdxc_port_base + port_reset[i][0], port_reset[i][1]);
    for (u32 i = 0; i < 16; i++)
        write32(sdxc_port_base + PORT_RID2SID + 4u * i, 0);

    if (tunables_apply_local_addr(J804_BRIDGE2_PATH, "apcie-config-tunables", sdxc_port_base) < 0)
        goto out;
    set32(sdxc_port_base + PORT_APPCLK, BIT(0));

    /* Refclk buffer on Port 2 PHY */
    set32(sdxc_phy_base, BIT(0));
    if (poll32(sdxc_phy_base, BIT(2), BIT(2), 100000))
        goto out;
    set32(sdxc_phy_base, BIT(1));
    if (poll32(sdxc_phy_base, BIT(3), BIT(3), 100000))
        goto out;
    clear32(sdxc_phy_base, BIT(4));
    udelay(1000);
    set32(sdxc_phy_base, BIT(9));
    set32(sdxc_phy_base, BIT(10));
    udelay(1000);

    /* Release PERST# */
    set32(sdxc_port_base + PORT_PERST, BIT(0));
    mask32(sdxc_perst_pad, 0xfu, 0x3u);
    if (poll32(sdxc_port_base + PORT_PIPE_STS, BIT(0), BIT(0), 100000) ||
        poll32(sdxc_port_base + PORT_STATUS, BIT(0), BIT(0), 250000) ||
        poll32(sdxc_port_base + PORT_LINKSTS, BIT(2), 0, 500000))
        goto out;

    /* Root port DBI tunables */
    set32(sdxc_rc_ecam + DBI_RO_WR, BIT(0));
    if (tunables_apply_local_addr(J804_BRIDGE2_PATH, "pcie-rc-tunables", sdxc_rc_ecam) < 0 ||
        sdxc_apply_optional_tunables(bridge, "pcie-rc-gen3-shadow-tunables", sdxc_rc_ecam) < 0 ||
        sdxc_apply_optional_tunables(bridge, "pcie-rc-gen4-shadow-tunables", sdxc_rc_ecam) < 0 ||
        sdxc_apply_optional_tunables(bridge, "pcie-rc-gen5-shadow-tunables", sdxc_rc_ecam) < 0) {
        clear32(sdxc_rc_ecam + DBI_RO_WR, BIT(0));
        goto out;
    }
    clear32(sdxc_rc_ecam + DBI_RO_WR, BIT(0));

    sysop("dsb sy");
    sysop("isb");
    if (exc_count != before)
        goto out;

    /* Start LTSSM and wait for link up */
    write32(sdxc_port_base + PORT_LTSSMCTL, 1);
    if (poll32(sdxc_port_base + PORT_LINKSTS, BIT(0), BIT(0), 1000000))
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
        printf("HV: T8152 SDXC: unexpected EP ID 0x%08x (RC 0x%08x linksts 0x%x)\n", ep_id, rc_id,
               linksts);
        goto out;
    }

    /* Keep endpoint BME/MSE off while probing BAR0 cleanly. */
    write16(sdxc_ep_ecam + 0x04, 0x0000u);
    write32(sdxc_ep_ecam + 0x10, 0xffffffffu);
    u32 bar0_mask = read32(sdxc_ep_ecam + 0x10);
    write32(sdxc_ep_ecam + 0x14, 0xffffffffu);
    u32 bar1_mask = read32(sdxc_ep_ecam + 0x14);
    write32(sdxc_ep_ecam + 0x10, HV_SDXC_J804_BAR_BUS);
    write32(sdxc_ep_ecam + 0x14, 0u);
    u32 int_reg = read32(sdxc_ep_ecam + 0x3c);
    u8 cap_ptr = read8(sdxc_ep_ecam + 0x34) & 0xfcu;
    u32 msi_cap = 0, msi_off = 0;
    for (int hops = 0; cap_ptr >= 0x40 && hops < 16; hops++) {
        u32 hdr = read32(sdxc_ep_ecam + cap_ptr);
        if ((hdr & 0xffu) == 0x05u) {
            msi_off = cap_ptr;
            msi_cap = hdr;
            break;
        }
        cap_ptr = (u8)((hdr >> 8) & 0xfcu);
    }
    write16(sdxc_ep_ecam + 0x04, 0x0002u); /* MSE only for read-only cap check */
    sysop("dsb sy");
    u32 cap0 = read32(HV_SDXC_J804_BAR_CPU + 0x40);
    u32 cap1 = read32(HV_SDXC_J804_BAR_CPU + 0x44);
    u32 pstate = read32(HV_SDXC_J804_BAR_CPU + 0x24);
    u32 hver = read32(HV_SDXC_J804_BAR_CPU + 0xfc);
    write16(sdxc_ep_ecam + 0x04, 0x0000u); /* hand back quiet to pci.sys */

    /* Program RID2SID[0]: 02:00.0 -> SID 0 */
    u32 r2s = PORT_RID2SID_V | (SDXC_SID << 16) | SDXC_RID;
    write32(sdxc_port_base + PORT_RID2SID, r2s);
    u32 r2s_rb = read32(sdxc_port_base + PORT_RID2SID);

    sysop("dsb sy");
    sysop("isb");
    if (exc_count == before && (linksts & BIT(0)) && r2s_rb == r2s) {
        printf("HV: T8152 SDXC: link up (0x%x) GL9755 %04x:%04x BAR0_MASK=%08x/%08x INT=%08x "
               "MSI=@%02x:%08x CAP=%08x/%08x PSTATE=%08x HVER=%08x RID2SID=%08x\n",
               linksts, ep_id & 0xffff, ep_id >> 16, bar0_mask, bar1_mask, int_reg, msi_off, msi_cap,
               cap0, cap1, pstate, hver, r2s_rb);
        ret = 0;
    }
out:
    exc_guard = saved;
    return ret;
}

static int sdxc_setup_dart(void)
{
    u64 ram_base = 0, ram_size = 0;
    if (!hv_t8152_guest_ram(&ram_base, &ram_size) || !ram_size)
        return -1;

    u32 p1 = 0, p3 = 0, p4 = 0, prot = 0;
    if (sdxc_guarded_read32(sdxc_dart_base + DART_PARAMS1, &p1) < 0 ||
        sdxc_guarded_read32(sdxc_dart_base + DART_PARAMS3, &p3) < 0 ||
        sdxc_guarded_read32(sdxc_dart_base + DART_PARAMS4, &p4) < 0 ||
        sdxc_guarded_read32(sdxc_dart_base + DART_PROTECT, &prot) < 0)
        return -1;

    u32 sids = p4 & 0x1ffu;
    if (((p1 >> 24) & 0xfu) != 14u || p3 != DART_GEN3_PARAMS3 || sids <= SDXC_SID || (prot & 1u)) {
        printf("HV: T8152 SDXC: dart-apcie2 params rejected (p1=%#x p3=%#x p4=%#x prot=%#x)\n", p1,
               p3, p4, prot);
        return -1;
    }

    u32 n = 0;
    if (usb_dart_tables_needed(ram_base, ram_base + ram_size, &n))
        return -1;
    size_t bytes = (size_t)n * USB_DART_PAGE;
    u64 *t = memalign(USB_DART_PAGE, bytes);
    if (!t)
        return -1;

    u64 pa = (u64)t;
    u64 root = 0;
    u32 ttbr = 0;
    if (usb_dart_build_identity(ram_base, ram_base + ram_size, t, pa, n, &root) ||
        usb_dart_self_check(t, pa, n, root, ram_base, ram_base + ram_size) ||
        usb_dart_ttbr(root, &ttbr)) {
        free(t);
        return -1;
    }
    if (hv_t8152_reserve_carrier(pa, pa + bytes, "SDXC Gen3 DART tables")) {
        free(t);
        return -1;
    }
    dc_cvac_range(t, bytes);
    sysop("dsb sy");

    /* Quiesce all SIDs first, then enable SID 0 with 4-level identity map. */
    write32(sdxc_dart_base + DART_DISABLE_STREAMS, 0xffffffffu);
    write32(sdxc_dart_base + DART_TTBR(SDXC_SID), ttbr);
    write32(sdxc_dart_base + DART_TCR(SDXC_SID), USB_DART_TCR_ON);
    sysop("dsb sy");
    if (dart_gen3_tlbi_adt(J804_DART2_PATH, 0, SDXC_SID) < 0) {
        printf("HV: T8152 SDXC: dart-apcie2 TLBI failed\n");
        write32(sdxc_dart_base + DART_TCR(SDXC_SID), 0);
        write32(sdxc_dart_base + DART_TTBR(SDXC_SID), 0);
        return -1;
    }
    write32(sdxc_dart_base + DART_ENABLE_STREAMS, BIT(SDXC_SID));
    sysop("dsb sy");

    u32 en = read32(sdxc_dart_base + DART_ENABLE_STREAMS);
    u32 tcr_rb = read32(sdxc_dart_base + DART_TCR(SDXC_SID));
    u32 ttbr_rb = read32(sdxc_dart_base + DART_TTBR(SDXC_SID));
    if ((en & BIT(SDXC_SID)) == 0 || tcr_rb != USB_DART_TCR_ON || ttbr_rb != ttbr) {
        printf("HV: T8152 SDXC: dart-apcie2 verify failed (en=%#x tcr=%#x ttbr=%#x)\n", en, tcr_rb,
               ttbr_rb);
        return -1;
    }

    sdxc_dart_tables = t;
    sdxc_dart_ntables = n;
    sdxc_dart_active = true;
    printf("HV: T8152 SDXC: dart-apcie2 (0x%lx) SID %u identity map [0x%lx, 0x%lx) "
           "(%u tables, TTBR 0x%x)\n",
           sdxc_dart_base, SDXC_SID, ram_base, ram_base + ram_size, n, ttbr);
    return 0;
}

static bool sdxc_ecam_hook(struct exc_info *ctx, u64 addr, u64 *val, bool write, int width)
{
    UNUSED(ctx);
    u64 off = addr - HV_SDXC_J804_ECAM_BASE;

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

int hv_sdxc_j804_prepare(void)
{
    if (chip_id != T8152 || board_id != J804_BOARD_ID || !hv_t8152_policy_armed())
        return 0;
    if (sdxc_ready)
        return 0;

    if (sdxc_resolve_adt() < 0) {
        printf("HV: T8152 SDXC: ADT probe skipped/missing\n");
        return 0;
    }

    if (t8152_pcie_prep() < 0) {
        printf("HV: T8152 SDXC: apcie common prep failed\n");
        return 0;
    }
    /* Power the SD reader rail while EL2 owns SMC (before guest entry). */
    t8152_sdreader_power();
    mdelay(50);

    if (sdxc_train_port2() < 0) {
        printf("HV: T8152 SDXC: port 2 link training failed; leaving disabled\n");
        return 0;
    }

    if (sdxc_setup_dart() < 0) {
        printf("HV: T8152 SDXC: dart-apcie2 setup failed; leaving disabled\n");
        return 0;
    }

    if (hv_t8152_borealis_mmio_allow(HV_SDXC_J804_BAR_CPU, HV_SDXC_J804_BAR_SIZE,
                                     "J804 SDXC GL9755 BAR") < 0) {
        hv_sdxc_j804_teardown("mmio allow refused");
        return -1;
    }
    if (hv_map_hw(HV_SDXC_J804_BAR_CPU, HV_SDXC_J804_BAR_CPU, HV_SDXC_J804_BAR_SIZE) < 0) {
        hv_sdxc_j804_teardown("BAR stage-2 map failed");
        return -1;
    }
    if (hv_map_hook(HV_SDXC_J804_ECAM_BASE, sdxc_ecam_hook, HV_SDXC_J804_ECAM_SIZE) < 0) {
        hv_sdxc_j804_teardown("ECAM hook failed");
        return -1;
    }

    sdxc_ready = true;
    printf("HV: T8152 SDXC: ready (synthetic ECAM 0x%lx -> 02:00.0, BAR 0x%lx +0x%lx)\n",
           HV_SDXC_J804_ECAM_BASE, HV_SDXC_J804_BAR_CPU, HV_SDXC_J804_BAR_SIZE);
    return 0;
}

bool hv_sdxc_j804_ready(void)
{
    return sdxc_ready;
}

void hv_sdxc_j804_teardown(const char *why)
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
        dart_gen3_tlbi_adt(J804_DART2_PATH, 0, SDXC_SID);
        sdxc_dart_active = false;
        printf("HV: T8152 SDXC: torn down (%s), dart-apcie2 exc=0x%x\n", why ? why : "exit", exc);
    }
}
