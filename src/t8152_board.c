/* SPDX-License-Identifier: GPL-2.0-only */

/*
 * J873g (Mac mini M6) hardware that iBoot leaves half set up and that Linux
 * cannot finish yet (no T8152 PMGR, eUSB2 PHY or Type-C driver).
 *
 * USB: usb-drd1 (back-left USB-C, HPM hpm1), usb-drd2 (VL822 hub behind
 * the front USB-C ports) and usb-drd3 (back-right USB-C, HPM hpm3) are powered
 * and their eUSB2 PHYs put into host mode with both DARTs still disabled;
 * usb-drd0 (back-middle USB-C, HPM hpm0) is brought up the same way on Linux
 * handoff so the USB CDC proxy still gets it cold if entered. Linux describes
 * them as plain DWC3 hosts. Every step checks its precondition first, so a
 * controller is either left as iBoot left it or fully set up.
 *
 * Nothing in the J873 path is keyed on the board: each step runs only where the ADT describes the
 * hardware it drives (a T8152 usb-drd node at the controller's address, the port controller's node,
 * the hub's reset pin, the apcie layout), so a sibling T8152 board with the same blocks gets the
 * same setup and anything else is left alone.
 *
 * J804 (14-inch MacBook Pro M6) shares the SoC and this preparation: its
 * left-rear (usb-drd1) and right (usb-drd3 on nub-spmi-a1) USB-C ports, N1,
 * SD reader and internal PCIe are set up the same way.
 */

#include "t8152_board.h"
#include "adt.h"
#include "adt_gpio.h"
#include "malloc.h"
#include "smc.h"
#include "spmi.h"
#include "string.h"
#include "tps6598x.h"
#include "tunables.h"
#include "utils.h"

#define POLL_US 1000000

struct j873_usb {
    unsigned id;
    u64 aon, bank, gate, dart0, dart1, pipe, phy, evt, dwc;
    const char *hpm;
    const char *spmi; /* the HPM's SPMI bus (default nub-spmi-a0) */
    const char *hub;  /* ADT node whose function-usb3hub_rst holds a hub behind this port in reset */
    const char *name;
};

/*
 * usb-drd0 (back-middle) is also the USB CDC console port if the proxy runs,
 * so it is left cold here and only brought up in host mode on Linux handoff
 * (j873_usb_prep_host0()).
 */
static const struct j873_usb j873_usb0 = {
    .id = 0,
    .aon = 0x308290100,
    .bank = 0x303a14700,
    .gate = 0x308290120,
    .dart0 = 0x403020000,
    .dart1 = 0x403040000,
    .pipe = 0x402414000,
    .phy = 0x402418000,
    .evt = 0x402448000,
    .dwc = 0x402430000,
    .hpm = "/arm-io/nub-spmi-a0/hpm0",
    .name = "usb-drd0",
};

static const struct j873_usb j873_usb[] = {
    {
        .id = 1,
        .aon = 0x308290140,
        .bank = 0x303a14800,
        .gate = 0x308290160,
        .dart0 = 0x40b020000,
        .dart1 = 0x40b040000,
        .pipe = 0x40a414000,
        .phy = 0x40a418000,
        .evt = 0x40a448000,
        .dwc = 0x40a430000,
        .hpm = "/arm-io/nub-spmi-a0/hpm1",
        .name = "usb-drd1",
    },
    {
        .id = 2,
        .aon = 0x308290180,
        .bank = 0x303a14900,
        .gate = 0x3082901a0,
        .dart0 = 0x383020000,
        .dart1 = 0x383040000,
        .pipe = 0x382414000,
        .phy = 0x382418000,
        .evt = 0x382448000,
        .dwc = 0x382430000,
        /* J873g: function-usb3hub_rst = nub-gpio GPIO(0x27); iBoot leaves the
         * VL822 RESET# driven low. */
        .hub = "/arm-io/spi3/usb3hub-flash/usb3hub-fw",
        .name = "usb-drd2",
    },
    {
        .id = 3,
        .aon = 0x3082901c0,
        .bank = 0x303a14a00,
        .gate = 0x3082901e0,
        .dart0 = 0x413020000,
        .dart1 = 0x413040000,
        .pipe = 0x412414000,
        .phy = 0x412418000,
        .evt = 0x412448000,
        .dwc = 0x412430000,
        .hpm = "/arm-io/nub-spmi-a0/hpm3",
        .name = "usb-drd3",
    },
};

/*
 * J804 (14-inch MacBook Pro M6): the left-rear port (usb-drd1, hpm1 on
 * nub-spmi-a0) has J873's usb-drd1 registers (same SoC, ADT checked); the
 * right port is usb-drd3 (hpm3 on nub-spmi-a1). ATC n power: AON 0x308290100
 * + 0x40 n, gate AON + 0x20, PSD bank 0x303a14700 + 0x100 n (n = 0 is USB0,
 * usb_t8152.c). USB0 stays the gadget console.
 */
static const struct j873_usb j804_usb[] = {
    {
        .id = 1,
        .aon = 0x308290140,
        .bank = 0x303a14800,
        .gate = 0x308290160,
        .dart0 = 0x40b020000,
        .dart1 = 0x40b040000,
        .pipe = 0x40a414000,
        .phy = 0x40a418000,
        .evt = 0x40a448000,
        .dwc = 0x40a430000,
        .hpm = "/arm-io/nub-spmi-a0/hpm1",
        .name = "usb-drd1",
    },
    {
        .id = 3,
        .aon = 0x3082901c0,
        .bank = 0x303a14a00,
        .gate = 0x3082901e0,
        .dart0 = 0x413020000,
        .dart1 = 0x413040000,
        .pipe = 0x412414000,
        .phy = 0x412418000,
        .evt = 0x412448000,
        .dwc = 0x412430000,
        .hpm = "/arm-io/nub-spmi-a1/hpm3",
        .spmi = "/arm-io/nub-spmi-a1",
        .name = "usb-drd3",
    },
};

/*
 * The controller this table entry drives is the one the ADT describes: a T8152 usb-drd node whose
 * DWC3 and PIPE handler registers are at the addresses below. The power, DART and PHY registers
 * are the same block's on this chip.
 */
static bool j873_usb_described(const struct j873_usb *u)
{
    char path[24];
    int trace[8];
    u64 dwc, pipe;

    snprintf(path, sizeof(path), "/arm-io/usb-drd%u", u->id);
    int node = adt_path_offset_trace(adt, path, trace);
    return node >= 0 && adt_is_compatible(adt, node, "usb-drd,t8152") &&
           !adt_get_reg(adt, trace, "reg", 0, &dwc, NULL) && dwc == u->dwc &&
           !adt_get_reg(adt, trace, "reg", 3, &pipe, NULL) && pipe == u->pipe;
}

/* The port controller is woken only where the ADT has it. */
static bool j873_hpm_described(const struct j873_usb *u)
{
    return u->hpm && adt_path_offset(adt, u->hpm) >= 0;
}

static int expect(u64 addr, u32 want, u32 mask, const char *what)
{
    u32 val = read32(addr);
    if ((val & mask) == want)
        return 0;
    printf("j873: USB %s: 0x%lx = 0x%x, expected 0x%x (mask 0x%x)\n", what, addr, val, want, mask);
    return -1;
}

static int wait32(u64 addr, u32 mask, u32 want, const char *what)
{
    if (!poll32(addr, mask, want, POLL_US))
        return 0;
    printf("j873: USB %s: timed out at 0x%lx = 0x%x\n", what, addr, read32(addr));
    return -1;
}

/* iBoot leaves the port controller in power state 7, where it does not
 * detect a plug; wake it the way usb_init() does on other machines. */
static int j873_hpm_wake(const char *path, const char *bus)
{
    spmi_dev_t *spmi = spmi_init(bus ? bus : "/arm-io/nub-spmi-a0");
    if (!spmi)
        return -1;
    tps6598x_dev_t *tps = tps6598x_init_spmi(path, spmi);
    int ret = tps ? tps6598x_powerup(tps) : -1;
    /* No tps6598x_shutdown(): it would send the controller back to sleep. */
    free(tps);
    spmi_shutdown(spmi);
    if (ret)
        printf("j873: %s: SSPS 0 failed\n", path);
    return ret;
}

static int j873_usb_power(const struct j873_usb *u)
{
    u32 aon = read32(u->aon), psd = read32(u->bank + 0x80), gate = read32(u->gate);

    /*
     * A USB-C display on ATC3 may already have powered ATC3_USB_AON (0x3ff)
     * during display_init(); accept either cold (0x300) or already-on AON,
     * while still requiring PSD and gate to be cold.
     */
    if ((aon != 768 && aon != 1023) || (psd & 7) != 6 || gate != 768) {
        printf("j873: USB power state 0x%x 0x%x 0x%x is not iBoot's, not touching it\n", aon, psd,
               gate);
        return -1;
    }
    if (aon != 1023) {
        write32(u->aon, (aon & 0xfffffcf0) | 15);
        if (wait32(u->aon, 0xf0, 0xf0, "AON"))
            return -1;
    }
    write32(u->bank + 0x90, 0);
    if (wait32(u->bank + 0xbc, 1, 1, "PSD ack") || wait32(u->bank + 0x80, 7, 0, "PSD state"))
        return -1;
    write32(u->gate, (gate & 0xfffffcf0) | 15);
    return wait32(u->gate, 0xf0, 0xf0, "gate");
}

static int j873_usb_phy_host(const struct j873_usb *u)
{
    if (expect(u->aon, 1023, ~0, "AON") || expect(u->bank + 0x80, 0, 7, "PSD") ||
        expect(u->gate, 1023, ~0, "gate") || expect(u->dart0 + 0xc00, 0, ~0, "DART0") ||
        expect(u->dart1 + 0xc00, 0, ~0, "DART1") || expect(u->pipe + 0xc, 66, ~0, "PIPE") ||
        expect(u->pipe + 0x1c, 0, ~0, "PIPE") || expect(u->phy, 4, ~0, "PHY") ||
        expect(u->phy + 4, 11, ~0, "PHY"))
        return -1;

    /* USB2-only dummy PIPE path, already selected by firmware. Keep USB3 mux. */
    mask32(u->dwc + 0xc200, 0x40, 0);
    mask32(u->dwc + 0xc2c0, 0x20000, 0);
    write32(u->pipe + 0x1c, 1);
    if (expect(u->dwc + 0xc120, 0x33313130, ~0, "DWC3 ID") ||
        expect(u->dwc + 0xc704, 0, 0x80000000, "DWC3 DCTL"))
        return -1;
    write32(u->pipe + 0x1c, 0);

    /* eUSB2 PHY init in host mode with the USB1/USB2 DFLT/HOST tunables; the
     * device-only VBUS force bits are omitted. */
    mask32(u->phy + 8, 0x7003, 3);
    mask32(u->phy + 0x10, 3, 1);
    mask32(u->phy + 0x14, 0x7f000000, 0x23000000);
    mask32(u->phy + 0x18, 0x703, 0x103);
    mask32(u->phy + 8, 0x7003, 0x7003);
    mdelay(10);
    mask32(u->phy + 4, 8, 0);
    udelay(1000);
    mask32(u->phy + 4, 1, 0);
    mask32(u->phy + 4, 2, 0);
    mask32(u->evt, 0, 9);
    mask32(u->phy + 4, 0, 4);
    mask32(u->phy + 0x1c, 0x20000000, 0);
    mask32(u->phy + 0x1c, 0x40000000, 0);
    udelay(1000);
    if (!read32(u->evt + 0x20)) {
        printf("j873: USB: no UTMI clock events, PHY did not start\n");
        return -1;
    }
    mdelay(5);
    mask32(u->phy, 7, 2);
    write32(u->pipe + 0x1c, 1);
    mask32(u->pipe + 0x20, 0, 0x8000);
    /* Host personality (GCTL.PRTCAPDIR = host) while both DARTs stay disabled. */
    mask32(u->dwc + 0xc110, 0x3000, 0x1000);
    return 0;
}

static bool j873_usb_is_up(const struct j873_usb *u)
{
    return read32(u->aon) == 1023 && !(read32(u->bank + 0x80) & 7) && read32(u->gate) == 1023 &&
           (read32(u->dwc + 0xc110) & 0x3000) == 0x1000;
}

static int j873_usb_prep_one(const struct j873_usb *u)
{
    int ret = 0;

    if (j873_usb_is_up(u)) {
        printf("j873: usb-drd%u already in host mode\n", u->id);
        return 0;
    }
    if (j873_hpm_described(u) && j873_hpm_wake(u->hpm, u->spmi))
        ret = -1;
    if (j873_usb_power(u) || j873_usb_phy_host(u)) {
        printf("j873: usb-drd%u setup failed\n", u->id);
        return -1;
    }
    int hub = u->hub ? adt_path_offset(adt, u->hub) : -1;
    if (hub >= 0) {
        struct adt_gpio_pin rst;
        int found = adt_gpio_function_pin(adt, hub, "function-usb3hub_rst", &rst);
        if (found < 0) {
            printf("j873: usb-drd%u: hub reset pin not usable\n", u->id);
            return -1;
        }
        if (!found) {
            /* An output (mode 1) driving the asserted level; drive the other one to release. */
            u32 out = FIELD_PREP(ADT_GPIO_PIN_MODE, ADT_GPIO_PIN_MODE_OUT);
            if (expect(rst.reg, out | (rst.active_high ? ADT_GPIO_PIN_DATA : 0), 0xf,
                       "hub reset GPIO"))
                return -1;
            mask32(rst.reg, ADT_GPIO_PIN_DATA, rst.active_high ? 0 : ADT_GPIO_PIN_DATA);
        }
    }
    printf("j873: usb-drd%u in host mode\n", u->id);
    return ret;
}

int j873_usb_prep(void)
{
    int ret = 0;

    for (size_t i = 0; i < ARRAY_SIZE(j873_usb); i++)
        if (j873_usb_described(&j873_usb[i]) && j873_usb_prep_one(&j873_usb[i]))
            ret = -1;
    return ret;
}

int j873_usb_prep_host0(void)
{
    if (!j873_usb_described(&j873_usb0))
        return -1;
    return j873_usb_prep_one(&j873_usb0);
}

int j804_usb_prep(void)
{
    int ret = 0;

    if (chip_id != T8152 || board_id != 0x22)
        return -1;
    for (size_t i = 0; i < ARRAY_SIZE(j804_usb); i++)
        if (j873_usb_prep_one(&j804_usb[i]))
            ret = -1;
    return ret;
}

/* Wake the USB hosts' port controllers again after something sent them back to sleep. */
void j873_usb_wake_hpms(void)
{
    if (j873_usb_described(&j873_usb0) && j873_hpm_described(&j873_usb0) &&
        j873_usb_is_up(&j873_usb0))
        j873_hpm_wake(j873_usb0.hpm, j873_usb0.spmi);
    for (size_t i = 0; i < ARRAY_SIZE(j873_usb); i++)
        if (j873_usb_described(&j873_usb[i]) && j873_hpm_described(&j873_usb[i]))
            j873_hpm_wake(j873_usb[i].hpm, j873_usb[i].spmi);
    if (j873_usb_described(&j804_usb[1]) && j873_hpm_described(&j804_usb[1]))
        j873_hpm_wake(j804_usb[1].hpm, j804_usb[1].spmi);
}

/*
 * D4 (the Windows carrier's hv_usb.c): the fixed J804 bases of usb-drd1 (port 1) or usb-drd3
 * (port 3) and whether j804_usb_prep() left that port in host mode.  Read only; usb-drd0, the
 * proxy's port, is not in j804_usb[] and is refused.
 */
int t8152_usb_port_state(int port, struct t8152_usb_port *out)
{
    if (chip_id != T8152 || board_id != 0x22 || (port != 1 && port != 3) || !out)
        return -1;
    const struct j873_usb *u = &j804_usb[port == 1 ? 0 : 1];
    out->dwc = u->dwc;
    out->evt = u->evt;
    out->dart0 = u->dart0;
    out->dart1 = u->dart1;
    out->name = u->name;
    out->up = j873_usb_is_up(u);
    return 0;
}

/*
 * Internal PCIe (apcie): iBoot leaves the root complex enabled, but the AUS5
 * PHY gated and RC reg 4 (lane configuration) at 0x103, which gives every
 * lane to port 0. Apply the PHY tunables, ungate the PHY, enable PHY common,
 * write the ADT lane-cfg, and apply the port 0 (N1) and port 2 (10GbE) DART
 * tunables while those DARTs are still unused (writing them under live DMA
 * faults the DART). Port bring-up is left to Linux pcie-apple.
 */
/* The ADT's apcie, when it is the T8152 block at the addresses this file programs. */
static int j873_apcie_described(u64 *rc, u64 *phy, u64 *phyphy, u32 *lane_cfg)
{
    int path[8];
    u64 size;

    int node = adt_path_offset_trace(adt, "/arm-io/apcie", path);
    if (node < 0 || adt_get_reg(adt, path, "reg", 1, rc, &size) < 0 ||
        adt_get_reg(adt, path, "reg", 2, phy, &size) < 0 ||
        adt_get_reg(adt, path, "reg", 3, phyphy, &size) < 0 ||
        ADT_GETPROP(adt, node, "lane-cfg", lane_cfg) < 0) {
        printf("j873: apcie: ADT node incomplete\n");
        return -1;
    }
    if (*rc != 0x38c000000 || *phy != 0x38f000000 || *phyphy != 0x38f020000) {
        printf("j873: apcie: unexpected layout\n");
        return -1;
    }
    return 0;
}

/* A port's DART tunables, where the ADT has that port's DART. */
static int j873_apcie_dart_tunables(const char *dart)
{
    if (adt_path_offset(adt, dart) < 0)
        return 0;
    return tunables_apply_local(dart, "dart-tunables-instance-0", 0);
}

int j873_pcie_prep(void)
{
    u64 rc, phy, phyphy;
    u32 lane_cfg;

    if (j873_apcie_described(&rc, &phy, &phyphy, &lane_cfg))
        return -1;
    if (!(read32(rc + 0x50) & 1)) {
        printf("j873: apcie: root complex not enabled by iBoot, not touching it\n");
        return -1;
    }
    if (read32(rc + 4) == lane_cfg && !(read32(phyphy + 4) & 0x20)) {
        printf("j873: apcie: PHY already up, lane-cfg 0x%x\n", lane_cfg);
        return 0;
    }

    if (tunables_apply_local("/arm-io/apcie", "apcie-phy-tunables", 2) < 0) {
        printf("j873: apcie: PHY tunables failed\n");
        return -1;
    }
    if (read32(phyphy + 4) & 0x20) {
        set32(phyphy + 4, 0x10);
        if (poll32(phyphy + 8, 0x10, 0x10, POLL_US)) {
            printf("j873: apcie: AUS5 PHY did not report ready\n");
            return -1;
        }
        clear32(phyphy + 4, 0x20);
        set32(phyphy, 0x200000);
    }
    set32(phy + 0x4000, 1);
    write32(rc + 4, lane_cfg);

    if (j873_apcie_dart_tunables("/arm-io/dart-apcie0") < 0 ||
        j873_apcie_dart_tunables("/arm-io/dart-apcie2") < 0) {
        printf("j873: apcie: DART tunables failed\n");
        return -1;
    }
    printf("j873: apcie: PHY up, lane-cfg 0x%x\n", lane_cfg);
    return 0;
}

/*
 * The SMC holds the N1 (Wi-Fi/Bluetooth on apcie port 0) in reset: ADT
 * pci-bridge0 function-reset = pKW8('pcIO', 0x800000, 0x130000). Write
 * level 0, then 1; without it the port 0 link stays in detect. Only on the
 * apcie this file brings up; the reset itself is whatever the ADT names.
 */
int j873_n1_power(void)
{
    u64 rc, phy, phyphy;
    u32 lane_cfg;

    if (j873_apcie_described(&rc, &phy, &phyphy, &lane_cfg))
        return -1;

    int ret = smc_adt_function_reset("/arm-io/apcie/pci-bridge0", 10);
    if (ret > 0)
        printf("j873: N1: no SMC function-reset in the ADT\n");
    return ret ? -1 : 0;
}

/*
 * J804: the SD reader on apcie port 2 is powered by the SMC (ADT
 * pci-bridge2/pcie-sdreader function-sd_pwr_en). Write level 1 so the port
 * can train; without it the link stays in detect.
 */
int j804_sdreader_power(void)
{
    if (chip_id != T8152 || board_id != 0x22)
        return -1;

    int ret = smc_adt_function_set("/arm-io/apcie/pci-bridge2/pcie-sdreader", "function-sd_pwr_en",
                                   1, 10);
    if (ret > 0)
        printf("j804: SD reader: no SMC function-sd_pwr_en in the ADT\n");
    return ret ? -1 : 0;
}
