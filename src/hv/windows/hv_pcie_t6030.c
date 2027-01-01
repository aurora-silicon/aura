/* SPDX-License-Identifier: MIT */
/*
 * Standalone Windows (winmu=) PCIe bring-up and NWH2 v2 DART handoff for T6030
 * (J514s/J516s: BCM4388 Wi-Fi/BT on port 0, GL9755 SDXC on port 1).
 *
 * Mirrors proxyclient/aura/windows_pcie_t6031.py so untethered ESP Stage 2
 * winmu= boots publish the same authenticated NWH2 v2 wireless DART carveout
 * and PCIe port state that Mu's NtasiWirelessReservationLib and Windows'
 * AppleBcmWifi / AppleSdHost drivers expect.
 */

#include "hv_pcie_t6030.h"
#include "string.h"
#include "tinf/tinf.h"

#ifndef HV_PCIE_T6030_HOST
#include "adt.h"
#include "hv.h"
#include "memory.h"
#include "pcie.h"
#include "smc.h"
#include "utils.h"
#endif

static u32 le32_rd(const void *p)
{
    u32 v;
    memcpy(&v, p, sizeof(v));
    return v;
}

static u64 le64_rd(const void *p)
{
    u64 v;
    memcpy(&v, p, sizeof(v));
    return v;
}

static void le64_wr(void *p, u64 v)
{
    memcpy(p, &v, sizeof(v));
}

u64 hv_nwh2_pte(u64 pa)
{
    return (0xfffULL << 40) | (((pa >> HV_NWH2_PAGE_SHIFT) & 0x3fffffffULL) << 10) | 1ULL;
}

bool hv_apcie_port_regs_from_geometry(u32 shared_regs, u32 total_regs, u32 num_ports, u32 port_idx,
                                      u32 *port_reg_out, u32 *phy_reg_out)
{
    if (!port_reg_out || !phy_reg_out || num_ports < 2 || num_ports > 8 || port_idx >= num_ports)
        return false;
    if (total_regs < shared_regs || total_regs - shared_regs < 3U * num_ports)
        return false;
    u32 rem = total_regs - shared_regs;
    if (rem % num_ports != 0)
        return false;
    u32 per_port = rem / num_ports;
    u32 port_reg = shared_regs + port_idx * per_port;
    *port_reg_out = port_reg;
    *phy_reg_out = port_reg + 2U;
    return true;
}

bool hv_apcie_parse_function_perst(const u8 *prop, u32 prop_len, u32 gpio_phandle, u32 *pin_out)
{
    if (!prop || !pin_out || prop_len < 16U)
        return false;
    u32 phandle = le32_rd(prop + 0);
    u32 fourcc = le32_rd(prop + 4);
    u32 pin = le32_rd(prop + 8);
    if (phandle != gpio_phandle || fourcc != HV_ADT_GPIO_FOURCC || pin >= 256U)
        return false;
    *pin_out = pin;
    return true;
}

bool hv_nwh2_derive_reservation(u64 guest_top, u64 phys_top, const u8 *pmap_io_ranges, u32 pmap_len,
                                const struct mcc_carveout *carveouts, size_t carveout_count,
                                u64 *rsv_base_out)
{
    if (!rsv_base_out || !pmap_io_ranges || phys_top <= HV_NWH2_RSV_SIZE)
        return false;
    if (!carveouts && carveout_count > 0)
        return false;
    if (guest_top > UINT64_MAX - HV_NWH2_PAGE_SIZE)
        return false;

    u64 rsv = (phys_top - HV_NWH2_RSV_SIZE) & ~(HV_NWH2_PAGE_SIZE - 1UL);
    u64 rsv_end = rsv + HV_NWH2_RSV_SIZE;
    if (rsv < guest_top + HV_NWH2_PAGE_SIZE || rsv_end < rsv || rsv_end > phys_top)
        return false;
    /* dart,t8110 TTBR encodes a 28-bit 16 KiB PFN in bits [29:2]. */
    if ((rsv >> HV_NWH2_PAGE_SHIFT) > 0xfffffffUL)
        return false;

    for (u32 off = 0; pmap_len - off >= 24U; off += 24U) {
        u64 rb = le64_rd(pmap_io_ranges + off);
        u64 rs = le64_rd(pmap_io_ranges + off + 8U);
        if (!rs || rb > UINT64_MAX - rs)
            continue;
        if (rsv < rb + rs && rb < rsv_end)
            return false;
    }

    for (size_t i = 0; i < carveout_count; i++) {
        u64 cb = carveouts[i].base;
        u64 cs = carveouts[i].size;
        if (!cs || cb > UINT64_MAX - cs)
            continue;
        if (rsv < cb + cs && cb < rsv_end)
            return false;
    }

    *rsv_base_out = rsv;
    return true;
}

void hv_nwh2_build_carveout(u8 *rsv_buf, u64 rsv_base, u64 guest_top, u64 phys_top, u64 dart0_base,
                            u32 *desc_crc_out)
{
    u64 l1_pa = rsv_base;
    u64 msi_l2_pa = rsv_base + HV_NWH2_PAGE_SIZE;
    u64 desc_pa = rsv_base + 3UL * HV_NWH2_PAGE_SIZE;
    u8 *l1 = rsv_buf;
    u8 *msi_l2 = rsv_buf + HV_NWH2_PAGE_SIZE;
    u8 *desc_slot = rsv_buf + 3UL * HV_NWH2_PAGE_SIZE;

    memset(rsv_buf, 0, HV_NWH2_RSV_SIZE);
    le64_wr(l1 + 127U * 8U, hv_nwh2_pte(msi_l2_pa));
    le64_wr(msi_l2 + 2047U * 8U, hv_nwh2_pte(HV_NWH2_MSI_PA));

    struct hv_nwh2_desc d = {
        .magic = HV_NWH2_MAGIC,
        .version = HV_NWH2_VERSION,
        .size = sizeof(d),
        .count = 1U,
        .sid = 1U,
        .page_shift = HV_NWH2_PAGE_SHIFT,
        .rsv_base = rsv_base,
        .rsv_size = HV_NWH2_RSV_SIZE,
        .guest_top = guest_top,
        .phys_top = phys_top,
        .dart_base = dart0_base,
        .l1 = l1_pa,
        .msi_l2 = msi_l2_pa,
        .desc = desc_pa,
        .l1_crc = tinf_crc32(l1, HV_NWH2_PAGE_SIZE),
        .msi_l2_crc = tinf_crc32(msi_l2, HV_NWH2_PAGE_SIZE),
        .desc_crc = 0U,
        .reserved = 0U,
    };
    d.desc_crc = tinf_crc32(&d, sizeof(d));
    memcpy(desc_slot, &d, sizeof(d));
    if (desc_crc_out)
        *desc_crc_out = d.desc_crc;
}

#ifndef HV_PCIE_T6030_HOST

#define SMC_KEY(a, b, c, d) (((u32)(a) << 24) | ((u32)(b) << 16) | ((u32)(c) << 8) | (u32)(d))

#define HV_PCIE_T6030_ECAM_MIN_SIZE ((1UL << 20) + 0x2000UL)
#define HV_PCIE_T6030_PORT_MIN_SIZE (0x3800UL + 4UL * (HV_PCIE_T6030_V2M_SPI + HV_PCIE_T6030_V2M_COUNT))
#define HV_PCIE_T6030_PHY_MIN_SIZE  0x4UL
#define HV_PCIE_T6030_DART_MIN_SIZE 0x1408UL
#define HV_PCIE_T6030_TLBI_TIMEOUT  10000U

static bool t6030_handoff_active;
static u64 t6030_handoff_dart0;
static u64 t6030_handoff_rsv;

static int pcie_reg(const char *path, int idx, u64 min_size, u64 *base)
{
    int trace[8];
    u64 size = 0;
    if (adt_path_offset_trace(adt, path, trace) < 0 ||
        adt_get_reg(adt, trace, "reg", idx, base, &size) < 0 || size < min_size)
        return -1;
    return 0;
}

static int pcie_dart_quiesce_sid1(u64 dart_base)
{
    write32(dart_base + 0xc20, BIT(1));
    write32(dart_base + 0x1004, 0);
    write32(dart_base + 0x1404, 0);
    write32(dart_base + 0x80, 0x101U);
    if (poll32(dart_base + 0x80, 0x80000000U, 0, HV_PCIE_T6030_TLBI_TIMEOUT) < 0)
        return -1;
    if (read32(dart_base + 0x1004) || read32(dart_base + 0x1404) ||
        (read32(dart_base + 0xc00) & BIT(1)))
        return -1;
    return 0;
}

void hv_pcie_t6030_teardown(void)
{
    if (!t6030_handoff_active)
        return;
    if (t6030_handoff_dart0)
        (void)pcie_dart_quiesce_sid1(t6030_handoff_dart0);
    if (t6030_handoff_rsv) {
        memset((void *)t6030_handoff_rsv, 0, HV_NWH2_RSV_SIZE);
        dc_civac_range((void *)t6030_handoff_rsv, HV_NWH2_RSV_SIZE);
        sysop("dsb sy");
    }
    pcie_shutdown();
    t6030_handoff_active = false;
    t6030_handoff_dart0 = 0;
    t6030_handoff_rsv = 0;
}

static void pcie_gpio_set_out(u64 gpio0, u32 pin, bool level)
{
    u64 addr = gpio0 + 4UL * pin;
    write32(addr, (read32(addr) & ~0xfU) | BIT(1) | (level ? 1U : 0U));
}

static int pcie_program_port_msi(u64 pbase)
{
    u32 msi_addr = hv_windows_nested_el2_enabled() ? 0xfffff040U : 0xfffff000U;
    write32(pbase + 0x16c, msi_addr);
    write32(pbase + 0x170, 0);
    for (u32 vec = 0; vec < 32U; vec++)
        write32(pbase + 0x3800 + 4UL * vec, 0x80000000U | vec);
    for (u32 vec = 0; vec < HV_PCIE_T6030_V2M_COUNT; vec++)
        write32(pbase + 0x3800 + 4UL * (HV_PCIE_T6030_V2M_SPI + vec), 0x80000000U | vec);
    if (read32(pbase + 0x16c) != msi_addr || read32(pbase + 0x170) != 0)
        return -1;
    for (u32 vec = 0; vec < 32U; vec++)
        if (read32(pbase + 0x3800 + 4UL * vec) != (0x80000000U | vec))
            return -1;
    for (u32 vec = 0; vec < HV_PCIE_T6030_V2M_COUNT; vec++)
        if (read32(pbase + 0x3800 + 4UL * (HV_PCIE_T6030_V2M_SPI + vec)) != (0x80000000U | vec))
            return -1;
    write32(pbase + 0x124, 1U);
    if (!(read32(pbase + 0x124) & 1U))
        return -1;
    write32(pbase + 0x100, 0xc0000U); /* W1C MSI_ERR (18) | MSI_BAD_DATA (19) */
    return 0;
}

int hv_pcie_t6030_power_rails(void)
{
    smc_dev_t *smc = smc_init();
    if (!smc) {
        printf("HV: T6030 PCIe: smc_init() failed\n");
        return -1;
    }
    int ret = smc_write_u32(smc, SMC_KEY('g', 'P', '1', '3'), 0x01000001U);
    if (!ret)
        ret = smc_write_u32(smc, SMC_KEY('g', 'P', '1', '9'), 0x01000001U);
    smc_shutdown(smc);
    if (ret) {
        printf("HV: T6030 PCIe: SMC rail power-on (gP13/gP19) failed (%d)\n", ret);
        return -1;
    }
    mdelay(100); /* Tpvperl >= 100 ms */
    return 0;
}

int hv_pcie_t6030_handoff(u64 guest_top, u64 phys_top)
{
    int apcie_node = adt_path_offset(adt, "/arm-io/apcie");
    int gpio_node = adt_path_offset(adt, "/arm-io/gpio0");
    int br0_node = adt_path_offset(adt, "/arm-io/apcie/pci-bridge0");
    int br1_node = adt_path_offset(adt, "/arm-io/apcie/pci-bridge1");
    int dart0_node = adt_path_offset(adt, "/arm-io/dart-apcie0");
    int dart1_node = adt_path_offset(adt, "/arm-io/dart-apcie1");
    if (apcie_node < 0 || gpio_node < 0 || br0_node < 0 || br1_node < 0 || dart0_node < 0 ||
        dart1_node < 0 || !adt_is_compatible(adt, apcie_node, "apcie,t6030") ||
        !adt_is_compatible(adt, dart0_node, "dart,t8110") ||
        !adt_is_compatible(adt, dart1_node, "dart,t8110")) {
        printf("HV: T6030 PCIe: required apcie/gpio0/dart-apcie ADT nodes missing\n");
        return -1;
    }

    u32 num_ports = 0, reg_len = 0, gpio_phandle = 0;
    if (ADT_GETPROP(adt, apcie_node, "#ports", &num_ports) != sizeof(num_ports) ||
        !adt_getprop(adt, apcie_node, "reg", &reg_len) || (reg_len % 16U) != 0 ||
        ADT_GETPROP(adt, gpio_node, "AAPL,phandle", &gpio_phandle) != sizeof(gpio_phandle)) {
        printf("HV: T6030 PCIe: invalid apcie/gpio0 ADT metadata\n");
        return -1;
    }

    u32 p0_reg = 0, p0_phy_reg = 0, p1_reg = 0, p1_phy_reg = 0;
    u32 total_regs = reg_len / 16U;
    if (!hv_apcie_port_regs_from_geometry(HV_PCIE_T6030_SHARED, total_regs, num_ports, 0, &p0_reg,
                                          &p0_phy_reg) ||
        !hv_apcie_port_regs_from_geometry(HV_PCIE_T6030_SHARED, total_regs, num_ports, 1, &p1_reg,
                                          &p1_phy_reg)) {
        printf("HV: T6030 PCIe: unexpected apcie reg geometry (%u regs, %u ports)\n", total_regs,
               num_ports);
        return -1;
    }

    u32 fp0_len = 0, fp1_len = 0, perst0 = 0, perst1 = 0;
    const u8 *fp0 = adt_getprop(adt, br0_node, "function-perst", &fp0_len);
    const u8 *fp1 = adt_getprop(adt, br1_node, "function-perst", &fp1_len);
    if (!hv_apcie_parse_function_perst(fp0, fp0_len, gpio_phandle, &perst0) ||
        !hv_apcie_parse_function_perst(fp1, fp1_len, gpio_phandle, &perst1)) {
        printf("HV: T6030 PCIe: cannot resolve pci-bridge0/1 function-perst\n");
        return -1;
    }

    u64 gpio_min = 4UL * ((perst0 > perst1 ? perst0 : perst1) + 1U);
    u64 ecam = 0, gpio0 = 0, p0 = 0, p0phy = 0, p1 = 0, p1phy = 0, dart0 = 0, dart1 = 0;
    if (pcie_reg("/arm-io/apcie", 0, HV_PCIE_T6030_ECAM_MIN_SIZE, &ecam) ||
        pcie_reg("/arm-io/gpio0", 0, gpio_min, &gpio0) ||
        pcie_reg("/arm-io/apcie", (int)p0_reg, HV_PCIE_T6030_PORT_MIN_SIZE, &p0) ||
        pcie_reg("/arm-io/apcie", (int)p0_phy_reg, HV_PCIE_T6030_PHY_MIN_SIZE, &p0phy) ||
        pcie_reg("/arm-io/apcie", (int)p1_reg, HV_PCIE_T6030_PORT_MIN_SIZE, &p1) ||
        pcie_reg("/arm-io/apcie", (int)p1_phy_reg, HV_PCIE_T6030_PHY_MIN_SIZE, &p1phy) ||
        pcie_reg("/arm-io/dart-apcie0", 0, HV_PCIE_T6030_DART_MIN_SIZE, &dart0) ||
        pcie_reg("/arm-io/dart-apcie1", 0, HV_PCIE_T6030_DART_MIN_SIZE, &dart1) ||
        dart0 == dart1) {
        printf("HV: T6030 PCIe: missing or undersized apcie/gpio0/dart-apcie register windows\n");
        return -1;
    }

    /* Validate NWH2 v2 top-of-DRAM reservation before powering PCIe links. */
    int def_node = adt_path_offset(adt, "/defaults");
    u32 pmap_len = 0;
    const u8 *pmap = def_node < 0 ? NULL : adt_getprop(adt, def_node, "pmap-io-ranges", &pmap_len);
    u64 rsv = 0;
    if (!hv_nwh2_derive_reservation(guest_top, phys_top, pmap, pmap_len, mcc_carveouts,
                                    mcc_carveout_count, &rsv)) {
        printf("HV: T6030 PCIe: NWH2 v2 reservation invalid (guest_top=0x%lx phys_top=0x%lx)\n",
               guest_top, phys_top);
        return -1;
    }

    /* 1. Initialize root complex and PHYs (after hv_init()'s pcie_shutdown()). */
    if (pcie_init()) {
        printf("HV: T6030 PCIe: pcie_init() failed\n");
        return -1;
    }

    bool rsv_written = false;
    bool dart0_armed = false;

    /* 2. PERST#, LTSSM train, and secondary bus routing for ports 0 (BCM4388) and 1 (GL9755). */
    const struct {
        u64 base, phy;
        u32 perst;
    } ports[2] = {{p0, p0phy, perst0}, {p1, p1phy, perst1}};
    bool link[2] = {false, false};
    for (int idx = 0; idx < 2; idx++) {
        u64 pbase = ports[idx].base;
        pcie_gpio_set_out(gpio0, ports[idx].perst, false);
        mdelay(1);
        set32(pbase + 0x82c, 1U); /* APCIE_T602X_PORT_RESET_DIS */
        pcie_gpio_set_out(gpio0, ports[idx].perst, true);
        mdelay(110); /* Tperst-to-config >= 100 ms */
        set32(ports[idx].phy + 0x0, BIT(30)); /* REFCLKCGEN */
        write32(pbase + 0x80, 1U);            /* LTSSMCTL_START */
        u32 ls = 0;
        for (int i = 0; i < 50; i++) {
            ls = read32(pbase + 0x208);
            if (ls & 1U)
                break;
            mdelay(10);
        }
        link[idx] = (ls & 1U) != 0;
        if (link[idx]) {
            u64 rc = ecam + ((u64)idx << 15);
            u32 sec = (u32)(idx + 1);
            write32(rc + 0x18, (read32(rc + 0x18) & 0xff000000U) | (sec << 16) | (sec << 8));
        }
        printf("HV: T6030 PCIe port %d link %s (0x%x)\n", idx, link[idx] ? "up" : "down", ls);
    }

    if (!link[0]) {
        printf("HV: T6030 PCIe: port 0 (BCM4388) link failed to train\n");
        goto fail;
    }

    u64 ep0 = ecam + (1UL << 20);
    u64 ep1 = ep0 + (1UL << 12);
    u32 id0 = read32(ep0);
    u32 id1 = read32(ep1);
    u32 cmd0 = read32(ep0 + 4) & 0xffffU;
    u32 cmd1 = read32(ep1 + 4) & 0xffffU;
    if (id0 != 0x443414e4U || id1 != 0x5f7214e4U) {
        printf("HV: T6030 PCIe: unexpected BCM4388 IDs 0x%x 0x%x\n", id0, id1);
        goto fail;
    }
    if ((cmd0 & 4U) || (cmd1 & 4U)) {
        printf("HV: T6030 PCIe: BCM4388 already bus-mastering 0x%x 0x%x\n", cmd0, cmd1);
        goto fail;
    }

    /* 3. Port 1 (GL9755 SDXC): quiesce dart-apcie1 SID 1, program RID2SID & MSI. */
    if (pcie_dart_quiesce_sid1(dart1) < 0) {
        printf("HV: T6030 PCIe: dart-apcie1 SID 1 failed to quiesce\n");
        goto fail;
    }
    write32(p1 + 0x3000, 0x80010200U); /* VALID | SID=1 | RID=02:00.0 */
    if (read32(p1 + 0x3000) != 0x80010200U || pcie_program_port_msi(p1)) {
        printf("HV: T6030 PCIe: port 1 RID2SID/MSI readback mismatch\n");
        goto fail;
    }

    /* 4. Port 0 (BCM4388): verify dart-apcie0 idle, install NWH2 v2, arm SID 1, RID2SID & MSI. */
    u32 d1 = read32(dart0 + 0x000);
    u32 d3 = read32(dart0 + 0x008);
    u32 d4 = read32(dart0 + 0x00c);
    if (((d1 >> 24) & 0xfU) != 14U || ((d3 >> 24) & 0x3fU) < 14U || (d4 & 0x1ffU) <= 1U ||
        (read32(dart0 + 0x200) & 1U) || (read32(dart0 + 0x080) & 0x80000000U) ||
        (read32(dart0 + 0x1404) & 1U) || (read32(dart0 + 0xc00) & 2U) ||
        (read32(dart0 + 0x100) & 0x80000000U) || read32(dart0 + 0x1c0)) {
        printf("HV: T6030 PCIe: dart-apcie0 not in expected idle state\n");
        goto fail;
    }

    u32 desc_crc = 0;
    hv_nwh2_build_carveout((u8 *)rsv, rsv, guest_top, phys_top, dart0, &desc_crc);
    rsv_written = true;
    dc_civac_range((void *)rsv, HV_NWH2_RSV_SIZE);
    sysop("dsb sy");

    struct hv_nwh2_desc rb;
    memcpy(&rb, (const void *)(rsv + 3UL * HV_NWH2_PAGE_SIZE), sizeof(rb));
    if (rb.magic != HV_NWH2_MAGIC || rb.desc_crc != desc_crc) {
        printf("HV: T6030 PCIe: NWH2 v2 descriptor readback mismatch\n");
        goto fail;
    }

    u64 rsv_pfn = rsv >> HV_NWH2_PAGE_SHIFT;
    if (rsv_pfn > 0xfffffffUL) {
        printf("HV: T6030 PCIe: NWH2 reservation PFN 0x%lx exceeds 28-bit TTBR\n", rsv_pfn);
        goto fail;
    }
    u32 ttbr = 1U | (u32)(rsv_pfn << 2);
    dart0_armed = true;
    write32(dart0 + 0x1004, 0);
    write32(dart0 + 0x1404, 0);
    write32(dart0 + 0xc00, BIT(1));
    write32(dart0 + 0x1404, ttbr);
    write32(dart0 + 0x1004, 1U);
    if (read32(dart0 + 0x1404) != ttbr || read32(dart0 + 0x1004) != 1U) {
        printf("HV: T6030 PCIe: dart-apcie0 SID 1 TTBR/TCR readback mismatch\n");
        goto fail;
    }
    write32(dart0 + 0x80, 0x101U);
    if (poll32(dart0 + 0x80, 0x80000000U, 0, HV_PCIE_T6030_TLBI_TIMEOUT) < 0) {
        printf("HV: T6030 PCIe: dart-apcie0 TLB flush timed out\n");
        goto fail;
    }

    write32(p0 + 0x3000, 0x80010100U); /* VALID | SID=1 | RID=01:00.0 */
    write32(p0 + 0x3004, 0x80010101U); /* VALID | SID=1 | RID=01:00.1 */
    if (read32(p0 + 0x3000) != 0x80010100U || read32(p0 + 0x3004) != 0x80010101U ||
        pcie_program_port_msi(p0)) {
        printf("HV: T6030 PCIe: port 0 RID2SID/MSI readback mismatch\n");
        goto fail;
    }

    t6030_handoff_dart0 = dart0;
    t6030_handoff_rsv = rsv;
    t6030_handoff_active = true;

    printf("HV: T6030 PCIe handoff: NWH2 v2 @ 0x%lx+0x%lx (crc 0x%x, regs %u/%u & %u/%u, "
           "perst 0x%x/0x%x)\n",
           rsv, HV_NWH2_RSV_SIZE, desc_crc, p0_reg, p0_phy_reg, p1_reg, p1_phy_reg, perst0, perst1);
    return 0;

fail:
    if (dart0_armed)
        (void)pcie_dart_quiesce_sid1(dart0);
    if (rsv_written) {
        memset((void *)rsv, 0, HV_NWH2_RSV_SIZE);
        dc_civac_range((void *)rsv, HV_NWH2_RSV_SIZE);
        sysop("dsb sy");
    }
    pcie_shutdown();
    return -1;
}

#endif /* !HV_PCIE_T6030_HOST */
