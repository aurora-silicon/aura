/* SPDX-License-Identifier: MIT AND GPL-2.0-only */

#include "../build/build_cfg.h"

#include "usb.h"
#include "adt.h"
#include "boot_options.h"
#include "dart.h"
#include "i2c.h"
#include "iodev.h"
#include "malloc.h"
#include "memory.h"
#include "pmgr.h"
#include "sptm_virt.h"
#include "string.h"
#include "tps6598x.h"
#include "tunables.h"
#include "types.h"
#include "usb_cdc.h"
#include "usb_cdc_atc.h"
#include "usb_dwc3.h"
#include "usb_dwc3_regs.h"
#include "utils.h"
#include "vsprintf.h"

struct usb_drd_regs {
    uintptr_t drd_regs;
    uintptr_t drd_regs_unk3;
    uintptr_t atc;
    uintptr_t atc_evt;
};

#if USB_IODEV_COUNT > 100
#error "USB_IODEV_COUNT is limited to 100 to prevent overflow in ADT path names"
#endif

#ifdef USE_DEBUG_USB
#define FIRST_USB_IODEV 1
#else
#define FIRST_USB_IODEV 0
#endif

// length of the format string is is used as buffer size
// limits the USB instance numbers to reasonable 2 digits
#define FMT_DART_PATH        "/arm-io/dart-usb%u"
#define FMT_DART_MAPPER_PATH "/arm-io/dart-usb%u/mapper-usb%u"
#define FMT_ATC_PATH         "/arm-io/atc-phy%u"
#define FMT_DRD_PATH         "/arm-io/usb-drd%u"
// HPM_PATH string is at most
// "/arm-io/i2cX" (12) + "/" + hpmBusManagerX (14) + "/" + "hpmX" (4) + '\0'
#define MAX_HPM_PATH_LEN 40

static tps6598x_irq_state_t tps6598x_irq_state[USB_IODEV_COUNT];
static bool usb_is_initialized = false;

/* USB2 PHY regs */
#define USB2PHY_USBCTL           0x00
#define USB2PHY_USBCTL_USB_MODE  0x7
#define USB2PHY_USBCTL_RUN       2
#define USB2PHY_USBCTL_ISOLATION 4

#define USB2PHY_CTL             0x04
#define USB2PHY_CTL_RESET       BIT(0)
#define USB2PHY_CTL_PORT_RESET  BIT(1)
#define USB2PHY_CTL_APB_RESET_N BIT(2)
#define USB2PHY_CTL_SIDDQ       BIT(3)

#define USB2PHY_SIG                      0x08
#define USB2PHY_SIG_VBUSDET_FORCE_VAL    BIT(0)
#define USB2PHY_SIG_VBUSDET_FORCE_EN     BIT(1)
#define USB2PHY_SIG_VBUSVLDEXT_FORCE_VAL BIT(2)
#define USB2PHY_SIG_VBUSVLDEXT_FORCE_EN  BIT(3)
#define USB2PHY_SIG_HOST                 (7 << 12)

#define USB2PHY_MISCTUNE                 0x1c
#define USB2PHY_MISCTUNE_APBCLK_GATE_OFF BIT(29)
#define USB2PHY_MISCTUNE_REFCLK_GATE_OFF BIT(30)

#define USB2PHY_EVT_CTL        0x00
#define USB2PHY_EVT_CTL_EVT_EN BIT(0)
#define USB2PHY_EVT_CTL_LOAD   BIT(3)

#define USB2PHY_SIG_VBUS                                                                           \
    (USB2PHY_SIG_VBUSDET_FORCE_VAL | USB2PHY_SIG_VBUSDET_FORCE_EN |                                \
     USB2PHY_SIG_VBUSVLDEXT_FORCE_VAL | USB2PHY_SIG_VBUSVLDEXT_FORCE_EN)

#define PIPEHANDLER_MUX_CTRL             0x0c
#define PIPEHANDLER_MUX_CTRL_USB3        0x08
#define PIPEHANDLER_MUX_CTRL_USB4_TUNNEL 0x11
#define PIPEHANDLER_MUX_CTRL_DUMMY       0x22

#define PIPEHANDLER_LOCK_REQ 0x10
#define PIPEHANDLER_LOCK_ACK 0x14
#define PIPEHANDLER_LOCK_EN  BIT(0)

#define PIPEHANDLER_AON_GEN                     0x1C
#define PIPEHANDLER_AON_GEN_DWC3_FORCE_CLAMP_EN BIT(4)
#define PIPEHANDLER_AON_GEN_DWC3_RESET_N        BIT(0)

#define PIPEHANDLER_NONSELECTED_OVERRIDE 0x20
#define PIPEHANDLER_NATIVE_RESET         BIT(12)
#define PIPEHANDLER_DUMMY_PHY_EN         BIT(15)
#define PIPEHANDLER_NATIVE_POWER_DOWN    GENMASK(3, 0)

/*
 * Resolve the ADT path of a USB port node. Most ADTs number every port's nodes
 * (usb-drd0, dart-usb0/mapper-usb0), but an ADT with a single port may name them
 * without an index (J700: usb-drd, dart-usb/mapper-usb). Use the numbered node
 * whenever it exists; for port 0 only, fall back to the unnumbered name when the
 * numbered node is missing and the unnumbered one exists. An unnumbered node can
 * only stand for the one port, so other indices never fall back.
 */
static void usb_adt_node_path(char *path, size_t size, const char *fmt, const char *unindexed,
                              u32 idx)
{
    snprintf(path, size, fmt, idx, idx);
    if (idx != 0 || adt_path_offset(adt, path) >= 0)
        return;
    if (adt_path_offset(adt, unindexed) >= 0) {
        printf("usb: %s missing, using %s\n", path, unindexed);
        snprintf(path, size, "%s", unindexed);
    }
}

static dart_dev_t *usb_dart_init(u32 idx)
{
    int mapper_offset;
    char path[sizeof(FMT_DART_MAPPER_PATH)];

    usb_adt_node_path(path, sizeof(path), FMT_DART_MAPPER_PATH, "/arm-io/dart-usb/mapper-usb", idx);
    mapper_offset = adt_path_offset(adt, path);
    if (mapper_offset < 0) {
        // Device not present
        return NULL;
    }

    u32 dart_idx;
    if (ADT_GETPROP(adt, mapper_offset, "reg", &dart_idx) < 0) {
        printf("usb: Error getting DART %s device index/\n", path);
        return NULL;
    }

    usb_adt_node_path(path, sizeof(path), FMT_DART_PATH, "/arm-io/dart-usb", idx);
    return dart_init_adt(path, 1, dart_idx, false);
}

static int usb_drd_adt_offset(u32 idx, char drd_path[sizeof(FMT_DRD_PATH)], int *adt_drd_path)
{
    usb_adt_node_path(drd_path, sizeof(FMT_DRD_PATH), FMT_DRD_PATH, "/arm-io/usb-drd", idx);
    return adt_path_offset_trace(adt, drd_path, adt_drd_path);
}

/* ATC0 is the tether/debug port. Select the T6040 explicit USB2 handoff by the port's PHY IP
 * revision in the ADT, not by board: any machine whose atc-phy0 is atc-phy,t6040 gets it (proven
 * on the J616s, the 16-inch M4 Pro MacBook Pro), and usb_t6040_get_regs() still refuses a port
 * whose DRD, DART or register layout does not match. */
static bool usb_atc0_phy_is_t6040(void)
{
    if (!adt)
        return false;
    int node = adt_path_offset(adt, "/arm-io/atc-phy0");
    return node >= 0 && adt_is_compatible(adt, node, "atc-phy,t6040") &&
           !adt_is_compatible(adt, node, "atc-phy,t6050");
}

bool usb_cdc_t6040_usb2(void)
{
    return usb_atc0_phy_is_t6040();
}

/* Select the T8142/T8152 explicit USB2 CDC handoff by USB0's PHY, controller, and HPM0
 * port association in the ADT rather than by board ID: usb_cdc_poll() routes
 * /arm-io/nub-spmi-a0/hpm0, so all three nodes must agree on a non-zero port-number and
 * external USB-C port-type (2), T8142 reuses the live USB0 gadget, and usb_t8152_init()
 * still validates every T8152 register window, PMGR2 power layout, and USB2 PHY tunable
 * before touching hardware. */
static bool usb_atc0_usb2_capable(const char *phy_compat, const char *drd_compat)
{
    if (!adt)
        return false;
    int phy = adt_path_offset(adt, "/arm-io/atc-phy0");
    int drd = adt_path_offset(adt, "/arm-io/usb-drd0");
    int hpm = adt_path_offset(adt, "/arm-io/nub-spmi-a0/hpm0");
    u32 phy_port, drd_port, hpm_port, port_type;
    if (phy < 0 || drd < 0 || hpm < 0 || !adt_is_compatible(adt, phy, phy_compat) ||
        !adt_is_compatible(adt, drd, drd_compat) ||
        adt_get_property(adt, drd, "usb-device-disable") ||
        ADT_GETPROP(adt, phy, "port-number", &phy_port) < 0 ||
        ADT_GETPROP(adt, drd, "port-number", &drd_port) < 0 ||
        ADT_GETPROP(adt, hpm, "port-number", &hpm_port) < 0 || !phy_port || phy_port != drd_port ||
        phy_port != hpm_port || ADT_GETPROP(adt, phy, "port-type", &port_type) < 0 ||
        port_type != 2)
        return false;
    return true;
}

bool usb_cdc_t8142_usb2(void)
{
    static int capable = -1;
    if (!adt)
        return false;
    /* Queried on every proxy poll; the firmware ADT is fixed. */
    if (capable < 0)
        capable = chip_id == T8142 && usb_atc0_usb2_capable("atc-phy,t8142", "usb-drd,t8142");
    return capable;
}

bool usb_cdc_t8152_usb2(void)
{
    static int capable = -1;
    if (!adt)
        return false;
    /* Queried on every proxy poll; the firmware ADT is fixed. */
    if (capable < 0)
        capable = chip_id == T8152 && usb_atc0_usb2_capable("atc-phy,t8152", "usb-drd,t8152");
    return capable;
}

/* The T6050 ATC PHY has a different PIPE clock field. Never run the older automatic gadget
 * initialization on it, including when the explicit setup is refused. The T6040 keeps the generic
 * gadget and proxy on boots without the inherited debug carrier; only the explicit USB2 CDC handoff
 * (usb_cdc_link_start()) selects usb_t6040_init(), by usb_cdc_t6040_usb2(). */
bool usb_cdc_deferred_usb2(void)
{
    static int deferred = -1;
    if (!adt)
        return false;
    /* This is also queried on every proxy poll; the firmware ADT is fixed. */
    if (deferred < 0) {
        int node = adt_path_offset(adt, "/arm-io/atc-phy0");
        /*
         * M5 Max boards (J714c, J716c, K114c, K116c) enumerate through the generic gadget path
         * on every port, as the omacom m1n1 Stage 1 does there; the explicit port-0 setup never
         * comes up on them.
         */
        deferred = node >= 0 && adt_is_compatible(adt, node, "atc-phy,t6050") &&
                   !adt_is_compatible(adt, 0, "J714cAP") &&
                   !adt_is_compatible(adt, 0, "J716cAP") &&
                   !adt_is_compatible(adt, 0, "K114cAP") &&
                   !adt_is_compatible(adt, 0, "K116cAP");
    }
    return deferred;
}

struct usb_t6050_regs {
    u64 phy, phy_size;
    u64 digital;
    u64 pipe, pipe_size;
    u64 dwc;
};

/* This API explicitly selects USB0/HPM0. Prove that the ADT associates all
 * three with the same external port, rather than adding a board-ID table. */
static int usb_t6050_get_regs(struct usb_t6050_regs *regs)
{
    int phy_path[8], drd_path[8], dart_path[8];
    int phy = adt_path_offset_trace(adt, "/arm-io/atc-phy0", phy_path);
    int drd = adt_path_offset_trace(adt, "/arm-io/usb-drd0", drd_path);
    int hpm = adt_path_offset(adt, "/arm-io/nub-spmi-a0/hpm0");
    int dart = adt_path_offset_trace(adt, "/arm-io/dart-usb0", dart_path);
    int mapper = adt_path_offset(adt, "/arm-io/dart-usb0/mapper-usb0");
    u32 phy_port, drd_port, hpm_port, port_type, sid;
    u64 digital_size, dwc_size, dart_base, dart_size;

    if (phy < 0 || drd < 0 || hpm < 0 || dart < 0 || mapper < 0 ||
        !adt_is_compatible(adt, phy, "atc-phy,t6050") ||
        !adt_is_compatible(adt, drd, "usb-drd,t6050") ||
        !adt_is_compatible(adt, dart, "dart,t8110") ||
        adt_get_property(adt, drd, "usb-device-disable") ||
        ADT_GETPROP(adt, phy, "port-number", &phy_port) < 0 ||
        ADT_GETPROP(adt, drd, "port-number", &drd_port) < 0 ||
        ADT_GETPROP(adt, hpm, "port-number", &hpm_port) < 0 || !phy_port || phy_port != drd_port ||
        phy_port != hpm_port || ADT_GETPROP(adt, phy, "port-type", &port_type) < 0 ||
        port_type != 2 || ADT_GETPROP(adt, mapper, "reg", &sid) < 0 || sid >= 256 ||
        adt_get_reg(adt, phy_path, "reg", 0, &regs->phy, &regs->phy_size) < 0 ||
        adt_get_reg(adt, phy_path, "reg", 1, &regs->digital, &digital_size) < 0 ||
        adt_get_reg(adt, drd_path, "reg", 0, &regs->dwc, &dwc_size) < 0 ||
        adt_get_reg(adt, drd_path, "reg", 3, &regs->pipe, &regs->pipe_size) < 0 ||
        adt_get_reg(adt, dart_path, "reg", 1, &dart_base, &dart_size) < 0 ||
        regs->phy_size < 0x20 || digital_size < 0x24 || dwc_size < DWC3_DSTS + 4 ||
        regs->pipe_size < 0x48 || dart_size < 0x1800 ||
        tunables_validate_compact("/arm-io/atc-phy0", "tunable_USB2PHY_DFLT", regs->phy_size) ||
        tunables_validate_compact("/arm-io/atc-phy0", "tunable_USB2PHY_DEV", regs->phy_size))
        return -1;

    return 0;
}

/* Public Aurora Linux c24e75ca9d99fd43d890daea8fae9e0e2eb2ae2a:
 * drivers/phy/apple/usb-t6050/apple_t6050_usb_phy.h (USB2 sequence),
 * apple_t6050_usb3_pipe.h (cold dummy), atc-t6050-combo.h (reset).
 * Only USB2 is needed: no ACIO firmware, high-speed lanes or internal PHY3.
 * Device-role values come from this machine's ADT, not the host-role table. */
static dwc3_dev_t *usb_t6050_init(void (*set_step)(unsigned step))
{
    struct usb_t6050_regs regs;
    if (usb_t6050_get_regs(&regs)) {
        printf("CDC USB2: unsupported T6050 ADT layout\n");
        return NULL;
    }

    set_step(2);
    if (pmgr_adt_power_enable("/arm-io/atc-phy0") < 0 ||
        pmgr_adt_power_enable("/arm-io/dart-usb0") < 0 ||
        pmgr_adt_power_enable("/arm-io/usb-drd0") < 0)
        return NULL;

    u64 pipe = regs.pipe;
    u32 aon = read32(pipe + PIPEHANDLER_AON_GEN);
    u32 mux = read32(pipe + PIPEHANDLER_MUX_CTRL) & 0x73;
    if (dart_adt_locked("/arm-io/dart-usb0", 1)) {
        printf("CDC USB2: T6050 USB DART is locked; leaving it alone\n");
        return NULL;
    }
    /* An in-place raw chainload retires Stage 1's gadget before this stage
     * starts. Older loaders leave its dummy PIPE released (0x22). Accept
     * only that fully stopped device, never a live or native PIPE producer. */
    if ((aon & PIPEHANDLER_AON_GEN_DWC3_RESET_N) || mux == 0x22) {
        u32 gctl = read32(regs.dwc + DWC3_GCTL);
        bool retired = (mux == 0x22 || mux == 0x42) &&
                       (gctl & DWC3_GCTL_PRTCAPDIR(DWC3_GCTL_PRTCAP_OTG)) ==
                           DWC3_GCTL_PRTCAPDIR(DWC3_GCTL_PRTCAP_DEVICE) &&
                       !(read32(regs.dwc + DWC3_DCTL) & DWC3_DCTL_RUN_STOP) &&
                       (read32(regs.dwc + DWC3_DSTS) & DWC3_DSTS_DEVCTRLHLT) &&
                       !read32(regs.dwc + DWC3_DEVTEN) && !read32(regs.dwc + DWC3_DALEPENA);
        if (!retired) {
            printf("CDC USB2: T6050 PIPE consumer is not retired (aon=%x mux=%x)\n", aon, mux);
            return NULL;
        }
        set32(pipe + PIPEHANDLER_AON_GEN, PIPEHANDLER_AON_GEN_DWC3_FORCE_CLAMP_EN);
        clear32(pipe + PIPEHANDLER_AON_GEN, PIPEHANDLER_AON_GEN_DWC3_RESET_N);
        if (poll32(pipe + PIPEHANDLER_AON_GEN, PIPEHANDLER_AON_GEN_DWC3_RESET_N, 0, 1000))
            return NULL;
        udelay(10);
        printf("CDC USB2: retired Stage 1 gadget held in reset\n");
    } else if (mux != 0 && mux != 2 && mux != 0x42) {
        printf("CDC USB2: unknown T6050 PIPE producer (aon=%x mux=%x)\n", aon, mux);
        return NULL;
    }
    set32(pipe + PIPEHANDLER_AON_GEN, PIPEHANDLER_AON_GEN_DWC3_FORCE_CLAMP_EN);
    mask32(pipe + PIPEHANDLER_MUX_CTRL, 0x70, 0);
    udelay(10);
    mask32(pipe + PIPEHANDLER_MUX_CTRL, 3, 2);
    udelay(10);
    mask32(pipe + PIPEHANDLER_MUX_CTRL, 0x70, 0x40);
    udelay(10);
    if ((read32(pipe + PIPEHANDLER_MUX_CTRL) & 0x73) != 0x42)
        return NULL;

    set_step(3);
    if (tunables_apply_compact_addr("/arm-io/atc-phy0", "tunable_USB2PHY_DFLT", regs.phy,
                                    regs.phy_size) ||
        tunables_apply_compact_addr("/arm-io/atc-phy0", "tunable_USB2PHY_DEV", regs.phy,
                                    regs.phy_size))
        return NULL;
    set32(regs.phy + USB2PHY_SIG, USB2PHY_SIG_VBUSDET_FORCE_VAL | USB2PHY_SIG_VBUSDET_FORCE_EN |
                                      USB2PHY_SIG_VBUSVLDEXT_FORCE_VAL |
                                      USB2PHY_SIG_VBUSVLDEXT_FORCE_EN);
    udelay(10000);
    clear32(regs.phy + USB2PHY_CTL, USB2PHY_CTL_SIDDQ);
    udelay(10);
    clear32(regs.phy + USB2PHY_CTL, USB2PHY_CTL_RESET | USB2PHY_CTL_PORT_RESET);
    set32(regs.digital, BIT(0) | BIT(3)); /* USB2 event counter enable/load */
    set32(regs.phy + USB2PHY_CTL, USB2PHY_CTL_APB_RESET_N);
    clear32(regs.phy + USB2PHY_MISCTUNE,
            USB2PHY_MISCTUNE_APBCLK_GATE_OFF | USB2PHY_MISCTUNE_REFCLK_GATE_OFF);
    udelay(30);
    udelay(5000);
    mask32(regs.phy + USB2PHY_USBCTL, USB2PHY_USBCTL_USB_MODE, USB2PHY_USBCTL_RUN);

    set32(pipe + PIPEHANDLER_NONSELECTED_OVERRIDE, PIPEHANDLER_DUMMY_PHY_EN);
    clear32(pipe + PIPEHANDLER_AON_GEN, PIPEHANDLER_AON_GEN_DWC3_FORCE_CLAMP_EN);
    set32(pipe + PIPEHANDLER_AON_GEN, PIPEHANDLER_AON_GEN_DWC3_RESET_N);
    if (poll32(pipe + PIPEHANDLER_AON_GEN,
               PIPEHANDLER_AON_GEN_DWC3_FORCE_CLAMP_EN | PIPEHANDLER_AON_GEN_DWC3_RESET_N,
               PIPEHANDLER_AON_GEN_DWC3_RESET_N, 1000) ||
        (read32(regs.phy + USB2PHY_USBCTL) & USB2PHY_USBCTL_USB_MODE) != USB2PHY_USBCTL_RUN ||
        (read32(regs.phy + USB2PHY_CTL) & 0xf) != USB2PHY_CTL_APB_RESET_N) {
        printf("CDC USB2: T6050 reset/clock setup did not latch\n");
        return NULL;
    }

    set_step(4);
    dart_dev_t *dart = usb_dart_init(0); /* ADT mapper SID, t8110 on T6050 */
    if (!dart)
        return NULL;
    dwc3_dev_t *dwc = usb_dwc3_init(regs.dwc, dart);
    if (!dwc)
        return NULL;
    printf("CDC USB2: T6050 controller initialized, PIPE=%x; link unverified\n",
           read32(pipe + PIPEHANDLER_MUX_CTRL));
    return dwc;
}

/* The T6040 ATC0 tether/debug port. ATC0 USB-drd0/dart-usb0/atc-phy0 are the same roles as the
 * M5's, so this mirrors usb_t6050_init: resolve the DWC3 core (usb-drd0 reg 0), the PIPEHANDLER
 * (usb-drd0 reg 3), the USB2 PHY (atc-phy0 reg 0) and the T8110 DART (dart-usb0 reg 1, mapper SID)
 * from the ADT, validate by compatible and size, then park the dummy PIPE and bring up the USB2
 * device PHY from the ADT's own tunable_USB2PHY_DFLT/DEV. The qualified high-speed path
 * (docs/j616s-bringup.md: 480 Mb/s + an exact 64 KiB transfer) leaves the ATC PHY in its initial
 * state and needs neither the event-counter/"digital" bank the M5 writes (the generic bring-up that
 * proved 480 Mb/s never touched atc-phy0 reg 1) nor the ACIO SuperSpeed PHY processor. SuperSpeed
 * stays unqualified: it needs the CIO80 ACIOPHY processor (acio-phy-cpu0) brought to firmware
 * tunables-done, which is not done yet; a USB2-only or forced-FS link runs at full speed. */
static int usb_t6040_get_regs(struct usb_t6050_regs *regs)
{
    int phy_path[8], drd_path[8], dart_path[8];
    int phy = adt_path_offset_trace(adt, "/arm-io/atc-phy0", phy_path);
    int drd = adt_path_offset_trace(adt, "/arm-io/usb-drd0", drd_path);
    int hpm = adt_path_offset(adt, "/arm-io/nub-spmi-a0/hpm0");
    int dart = adt_path_offset_trace(adt, "/arm-io/dart-usb0", dart_path);
    int mapper = adt_path_offset(adt, "/arm-io/dart-usb0/mapper-usb0");
    u32 phy_port, drd_port, hpm_port, port_type, sid;
    u64 dwc_size, dart_base, dart_size;

    regs->digital = 0; /* T6040 high speed needs no event-counter bank; see usb_t6040_init. */
    if (phy < 0 || drd < 0 || hpm < 0 || dart < 0 || mapper < 0 ||
        !adt_is_compatible(adt, phy, "atc-phy,t6040") ||
        !adt_is_compatible(adt, drd, "usb-drd,t6040") ||
        !adt_is_compatible(adt, dart, "dart,t8110") ||
        adt_get_property(adt, drd, "usb-device-disable") ||
        ADT_GETPROP(adt, phy, "port-number", &phy_port) < 0 ||
        ADT_GETPROP(adt, drd, "port-number", &drd_port) < 0 ||
        ADT_GETPROP(adt, hpm, "port-number", &hpm_port) < 0 || !phy_port || phy_port != drd_port ||
        phy_port != hpm_port || ADT_GETPROP(adt, phy, "port-type", &port_type) < 0 ||
        port_type != 2 || ADT_GETPROP(adt, mapper, "reg", &sid) < 0 || sid >= 256 ||
        adt_get_reg(adt, phy_path, "reg", 0, &regs->phy, &regs->phy_size) < 0 ||
        adt_get_reg(adt, drd_path, "reg", 0, &regs->dwc, &dwc_size) < 0 ||
        adt_get_reg(adt, drd_path, "reg", 3, &regs->pipe, &regs->pipe_size) < 0 ||
        adt_get_reg(adt, dart_path, "reg", 1, &dart_base, &dart_size) < 0 ||
        regs->phy_size < 0x20 || dwc_size < DWC3_DSTS + 4 || regs->pipe_size < 0x48 ||
        dart_size < 0x1800 ||
        tunables_validate_compact("/arm-io/atc-phy0", "tunable_USB2PHY_DFLT", regs->phy_size) ||
        tunables_validate_compact("/arm-io/atc-phy0", "tunable_USB2PHY_DEV", regs->phy_size))
        return -1;

    return 0;
}

static dwc3_dev_t *usb_t6040_init(void (*set_step)(unsigned step))
{
    struct usb_t6050_regs regs;
    if (usb_t6040_get_regs(&regs)) {
        printf("CDC USB2: unsupported T6040 ADT layout\n");
        return NULL;
    }

    set_step(2);
    if (pmgr_adt_power_enable("/arm-io/atc-phy0") < 0 ||
        pmgr_adt_power_enable("/arm-io/dart-usb0") < 0 ||
        pmgr_adt_power_enable("/arm-io/usb-drd0") < 0)
        return NULL;

    u64 pipe = regs.pipe;
    u32 aon = read32(pipe + PIPEHANDLER_AON_GEN);
    u32 mux = read32(pipe + PIPEHANDLER_MUX_CTRL) & 0x73;
    if (dart_adt_locked("/arm-io/dart-usb0", 1)) {
        printf("CDC USB2: T6040 USB DART is locked; leaving it alone\n");
        return NULL;
    }
    /* A chainload over the DockChannel/KIS proxy leaves usb-drd0 cold (mux 0, no DWC3 reset). An
     * in-place raw chainload past a USB Stage 1 leaves its dummy PIPE released (0x22); accept only
     * a fully stopped device, never a live or native PIPE producer. The installed Stage 1 also
     * leaves the released PIPE with the DWC3 still held in reset (aon 0, mux 0x22): a core in
     * reset produces nothing, and its registers can't be read to prove it, so that state is
     * taken as retired as it is. */
    if (!(aon & PIPEHANDLER_AON_GEN_DWC3_RESET_N) && mux == 0x22) {
        printf("CDC USB2: released PIPE with the DWC3 held in reset; already retired\n");
    } else if ((aon & PIPEHANDLER_AON_GEN_DWC3_RESET_N) || mux == 0x22) {
        u32 gctl = read32(regs.dwc + DWC3_GCTL);
        bool retired = (mux == 0x22 || mux == 0x42) &&
                       (gctl & DWC3_GCTL_PRTCAPDIR(DWC3_GCTL_PRTCAP_OTG)) ==
                           DWC3_GCTL_PRTCAPDIR(DWC3_GCTL_PRTCAP_DEVICE) &&
                       !(read32(regs.dwc + DWC3_DCTL) & DWC3_DCTL_RUN_STOP) &&
                       (read32(regs.dwc + DWC3_DSTS) & DWC3_DSTS_DEVCTRLHLT) &&
                       !read32(regs.dwc + DWC3_DEVTEN) && !read32(regs.dwc + DWC3_DALEPENA);
        if (!retired) {
            printf("CDC USB2: T6040 PIPE consumer is not retired (aon=%x mux=%x)\n", aon, mux);
            return NULL;
        }
        set32(pipe + PIPEHANDLER_AON_GEN, PIPEHANDLER_AON_GEN_DWC3_FORCE_CLAMP_EN);
        clear32(pipe + PIPEHANDLER_AON_GEN, PIPEHANDLER_AON_GEN_DWC3_RESET_N);
        if (poll32(pipe + PIPEHANDLER_AON_GEN, PIPEHANDLER_AON_GEN_DWC3_RESET_N, 0, 1000))
            return NULL;
        udelay(10);
        printf("CDC USB2: retired Stage 1 gadget held in reset\n");
    } else if (mux != 0 && mux != 2 && mux != 0x42) {
        printf("CDC USB2: unknown T6040 PIPE producer (aon=%x mux=%x)\n", aon, mux);
        return NULL;
    }
    set32(pipe + PIPEHANDLER_AON_GEN, PIPEHANDLER_AON_GEN_DWC3_FORCE_CLAMP_EN);
    mask32(pipe + PIPEHANDLER_MUX_CTRL, 0x70, 0);
    udelay(10);
    mask32(pipe + PIPEHANDLER_MUX_CTRL, 3, 2);
    udelay(10);
    /* T6040's MUX_CTRL has no bit 6: the M5's 0x42 reads back 0x02 here (J616s hardware row,
     * 2026-11-19). The dummy USB2 route is 0x22, the value the generic port bring-up writes. */
    mask32(pipe + PIPEHANDLER_MUX_CTRL, 0x70, PIPEHANDLER_MUX_CTRL_DUMMY & 0x70);
    udelay(10);
    if ((read32(pipe + PIPEHANDLER_MUX_CTRL) & 0x73) != PIPEHANDLER_MUX_CTRL_DUMMY) {
        printf("CDC USB2: T6040 PIPE mux did not latch (mux=%x)\n",
               read32(pipe + PIPEHANDLER_MUX_CTRL));
        return NULL;
    }

    set_step(3);
    if (tunables_apply_compact_addr("/arm-io/atc-phy0", "tunable_USB2PHY_DFLT", regs.phy,
                                    regs.phy_size) ||
        tunables_apply_compact_addr("/arm-io/atc-phy0", "tunable_USB2PHY_DEV", regs.phy,
                                    regs.phy_size))
        return NULL;
    /* The J616s tunables leave the PHY in host mode (SIG read 0x01c0700f after them on hardware,
     * 2026-11-19): no device pull-up, so the host never sees a connect. Device mode clears it. */
    clear32(regs.phy + USB2PHY_SIG, USB2PHY_SIG_HOST);
    set32(regs.phy + USB2PHY_SIG, USB2PHY_SIG_VBUSDET_FORCE_VAL | USB2PHY_SIG_VBUSDET_FORCE_EN |
                                      USB2PHY_SIG_VBUSVLDEXT_FORCE_VAL |
                                      USB2PHY_SIG_VBUSVLDEXT_FORCE_EN);
    udelay(10000);
    clear32(regs.phy + USB2PHY_CTL, USB2PHY_CTL_SIDDQ);
    udelay(10);
    clear32(regs.phy + USB2PHY_CTL, USB2PHY_CTL_RESET | USB2PHY_CTL_PORT_RESET);
    /* No USB2 event-counter/"digital" write: the generic bring-up that qualified 480 Mb/s on the
     * J616s never touched atc-phy0 reg 1 (the M5 does this on its separate digital bank). */
    set32(regs.phy + USB2PHY_CTL, USB2PHY_CTL_APB_RESET_N);
    clear32(regs.phy + USB2PHY_MISCTUNE,
            USB2PHY_MISCTUNE_APBCLK_GATE_OFF | USB2PHY_MISCTUNE_REFCLK_GATE_OFF);
    udelay(30);
    udelay(5000);
    mask32(regs.phy + USB2PHY_USBCTL, USB2PHY_USBCTL_USB_MODE, USB2PHY_USBCTL_RUN);

    set32(pipe + PIPEHANDLER_NONSELECTED_OVERRIDE, PIPEHANDLER_DUMMY_PHY_EN);
    clear32(pipe + PIPEHANDLER_AON_GEN, PIPEHANDLER_AON_GEN_DWC3_FORCE_CLAMP_EN);
    set32(pipe + PIPEHANDLER_AON_GEN, PIPEHANDLER_AON_GEN_DWC3_RESET_N);
    if (poll32(pipe + PIPEHANDLER_AON_GEN,
               PIPEHANDLER_AON_GEN_DWC3_FORCE_CLAMP_EN | PIPEHANDLER_AON_GEN_DWC3_RESET_N,
               PIPEHANDLER_AON_GEN_DWC3_RESET_N, 1000) ||
        (read32(regs.phy + USB2PHY_USBCTL) & USB2PHY_USBCTL_USB_MODE) != USB2PHY_USBCTL_RUN ||
        (read32(regs.phy + USB2PHY_CTL) & 0xf) != USB2PHY_CTL_APB_RESET_N) {
        printf("CDC USB2: T6040 reset/clock setup did not latch\n");
        return NULL;
    }

    set_step(4);
    dart_dev_t *dart = usb_dart_init(0); /* ADT mapper SID, t8110 on T6040 */
    if (!dart)
        return NULL;
    dwc3_dev_t *dwc = usb_dwc3_init(regs.dwc, dart);
    if (!dwc)
        return NULL;
    printf("CDC USB2: T6040 controller initialized, PIPE=%x; link unverified\n",
           read32(pipe + PIPEHANDLER_MUX_CTRL));
    return dwc;
}

/*
 * The ADT marks ports that must never run as a USB device with usb-device-disable, for
 * example the J773 front ports, whose hub prohibits device mode. Leave those alone.
 *
 * The T8140 CDC handoff (usb_cdc_link_start) is the exception: J700's ATC0 usb-drd carries
 * the property too, yet that port is the debug port. The handoff has already cold-reset its
 * HPM and taken the carrier over, and explicitly asks for device mode on it, so it bypasses
 * the property. Every other bring-up still honours it.
 */
static bool usb_cdc_device_override;

static bool usb_device_mode_disabled(u32 idx)
{
    if (usb_cdc_device_override && chip_id == T8140 && idx == 0)
        return false;

    int adt_drd_path[8];
    char drd_path[sizeof(FMT_DRD_PATH)];
    int node = usb_drd_adt_offset(idx, drd_path, adt_drd_path);

    return node >= 0 && adt_get_property(adt, node, "usb-device-disable");
}

static int usb_drd_get_regs(u32 idx, struct usb_drd_regs *regs)
{
    int adt_drd_path[8];
    int adt_drd_offset;
    int adt_phy_path[8];
    int adt_phy_offset;
    char phy_path[sizeof(FMT_ATC_PATH)];
    char drd_path[sizeof(FMT_DRD_PATH)];

    adt_drd_offset = usb_drd_adt_offset(idx, drd_path, adt_drd_path);
    if (adt_drd_offset < 0) {
        // Nonexistent device
        return -1;
    }

    snprintf(phy_path, sizeof(phy_path), FMT_ATC_PATH, idx);
    adt_phy_offset = adt_path_offset_trace(adt, phy_path, adt_phy_path);
    if (adt_phy_offset < 0) {
        printf("usb: Error getting phy node %s\n", phy_path);
        return -1;
    }

    if (adt_get_reg(adt, adt_phy_path, "reg", 0, &regs->atc, NULL) < 0) {
        printf("usb: Error getting reg with index 0 for %s.\n", phy_path);
        return -1;
    }
    regs->atc_evt = 0;
    (void)adt_get_reg(adt, adt_phy_path, "reg", 1, &regs->atc_evt, NULL);
    if (adt_get_reg(adt, adt_drd_path, "reg", 0, &regs->drd_regs, NULL) < 0) {
        printf("usb: Error getting reg with index 0 for %s.\n", drd_path);
        return -1;
    }
    if (adt_get_reg(adt, adt_drd_path, "reg", 3, &regs->drd_regs_unk3, NULL) < 0) {
        printf("usb: Error getting reg with index 3 for %s.\n", drd_path);
        return -1;
    }

    return 0;
}

/*
 * T6030 MacBook Pros (J514s/J516s) run USB2 through eUSB2 repeaters, and a Windows build hands
 * ports 1 and 2 to the guest. The M1 MISCTUNE/SIG constants usb_phy_bringup() writes are wrong
 * for them, and atc-phy,t8122 has no tunable_USB2PHY_DFLT to put the PHY back, so a Windows
 * build on T6030 brings up and serves the proxy on USB0 only using the T8122 eUSB2 sequence.
 */
static inline bool usb_j514s_windows_ports(void)
{
#ifdef AURA_WINDOWS
    return chip_id == T6030;
#else
    return false;
#endif
}

#ifdef AURA_WINDOWS
static uintptr_t usb0_proxy_phy_base;
static uintptr_t usb0_proxy_evt_base;
static bool usb0_proxy_eusb2;
static u32 usb_proxy_pending_ctl;

static void usb_usb2phy_power_off_regs(uintptr_t atc)
{
    set32(atc + USB2PHY_CTL, USB2PHY_CTL_PORT_RESET);
    udelay(10);
    set32(atc + USB2PHY_CTL, USB2PHY_CTL_RESET);
    udelay(10);
    clear32(atc + USB2PHY_CTL, USB2PHY_CTL_APB_RESET_N);
    udelay(10);
    set32(atc + USB2PHY_CTL, USB2PHY_CTL_SIDDQ);
    udelay(10);
    set32(atc + USB2PHY_MISCTUNE,
          USB2PHY_MISCTUNE_APBCLK_GATE_OFF | USB2PHY_MISCTUNE_REFCLK_GATE_OFF);
    udelay(10);
    clear32(atc + USB2PHY_SIG, USB2PHY_SIG_VBUS);
    udelay(10);
    mask32(atc + USB2PHY_USBCTL, USB2PHY_USBCTL_USB_MODE, USB2PHY_USBCTL_ISOLATION);
    udelay(10);
}

static void usb_usb2phy_power_on_device_begin_regs(uintptr_t atc, uintptr_t atc_evt)
{
    mask32(atc + USB2PHY_SIG, USB2PHY_SIG_HOST | USB2PHY_SIG_VBUS, USB2PHY_SIG_VBUS);
    udelay(10);
    clear32(atc + USB2PHY_CTL, USB2PHY_CTL_SIDDQ);
    udelay(10);
    clear32(atc + USB2PHY_CTL, USB2PHY_CTL_RESET);
    udelay(10);
    clear32(atc + USB2PHY_CTL, USB2PHY_CTL_PORT_RESET);
    udelay(10);
    if (atc_evt) {
        set32(atc_evt + USB2PHY_EVT_CTL, USB2PHY_EVT_CTL_EVT_EN | USB2PHY_EVT_CTL_LOAD);
        udelay(10);
    }
    set32(atc + USB2PHY_CTL, USB2PHY_CTL_APB_RESET_N);
    udelay(10);
    clear32(atc + USB2PHY_MISCTUNE,
            USB2PHY_MISCTUNE_APBCLK_GATE_OFF | USB2PHY_MISCTUNE_REFCLK_GATE_OFF);
}

static void usb_usb2phy_power_on_device_finish_regs(uintptr_t atc)
{
    mask32(atc + USB2PHY_USBCTL, USB2PHY_USBCTL_USB_MODE, USB2PHY_USBCTL_RUN);
}

bool usb_proxy_phy_supported(void)
{
    return usb0_proxy_eusb2 && usb0_proxy_phy_base != 0;
}

void usb_proxy_phy_power_off(void)
{
    if (!usb_proxy_phy_supported())
        return;
    usb_usb2phy_power_off_regs(usb0_proxy_phy_base);
}

void usb_proxy_phy_power_on_begin(void)
{
    if (!usb_proxy_phy_supported())
        return;
    usb_usb2phy_power_on_device_begin_regs(usb0_proxy_phy_base, usb0_proxy_evt_base);
}

void usb_proxy_phy_power_on_finish(void)
{
    if (!usb_proxy_phy_supported())
        return;
    usb_usb2phy_power_on_device_finish_regs(usb0_proxy_phy_base);
}

u64 usb_proxy_ctl_request(u64 action)
{
    if (!usb_proxy_phy_supported())
        return 0;
    if (action < USB_DWC3_PROXY_CTL_REATTACH || action > USB_DWC3_PROXY_CTL_PAUSE)
        return 0;
    __atomic_store_n(&usb_proxy_pending_ctl, (u32)action, __ATOMIC_RELEASE);
    return 1;
}

void usb_proxy_ctl_service(iodev_id_t iodev)
{
    if (!usb_proxy_phy_supported())
        return;
    u32 action = __atomic_exchange_n(&usb_proxy_pending_ctl, 0, __ATOMIC_ACQ_REL);
    if (!action)
        return;
    if (iodev < IODEV_USB0 || iodev >= IODEV_USB0 + USB_IODEV_COUNT)
        return;
    dwc3_dev_t *dev = iodev_get_opaque(iodev);
    if (!dev)
        return;
    usb_dwc3_proxy_ctl(dev, action);
}
#endif

int usb_phy_bringup(u32 idx)
{
    char path[24];

    if (idx >= USB_IODEV_COUNT)
        return -1;

    if (usb_cdc_deferred_usb2())
        return -1;

    if (usb_device_mode_disabled(idx)) {
        printf("usb: usb-drd%u has usb-device-disable, leaving it alone\n", idx);
        return -1;
    }

    struct usb_drd_regs usb_regs;
    if (usb_drd_get_regs(idx, &usb_regs) < 0)
        return -1;

    snprintf(path, sizeof(path), FMT_ATC_PATH, idx);
    if (pmgr_adt_power_enable(path) < 0)
        return -1;

    usb_adt_node_path(path, sizeof(path), FMT_DART_PATH, "/arm-io/dart-usb", idx);
    if (pmgr_adt_power_enable(path) < 0)
        return -1;

    usb_adt_node_path(path, sizeof(path), FMT_DRD_PATH, "/arm-io/usb-drd", idx);
    if (pmgr_adt_power_enable(path) < 0)
        return -1;

    if (chip_id == T8140 && idx == 0)
        return usb_cdc_atc_power_on(usb_regs.drd_regs_unk3);

#ifdef AURA_WINDOWS
    if (usb_j514s_windows_ports() && idx == 0) {
        usb0_proxy_phy_base = usb_regs.atc;
        usb0_proxy_evt_base = usb_regs.atc_evt;
        usb0_proxy_eusb2 = true;

        /*
         * J514s runs Port 0 USB2 through an eUSB2 repeater. Isolate/reset the
         * USB2 PHY first, release DWC3 on DUMMY PIPE, then execute the T8122
         * device-mode power-on sequence (including USB2 event block and
         * APB_RESET_N) so the PHY and repeater synchronize cleanly on both
         * tethered and hot-plugged boots.
         */
        usb_usb2phy_power_off_regs(usb_regs.atc);
        write32(usb_regs.drd_regs_unk3 + PIPEHANDLER_MUX_CTRL, PIPEHANDLER_MUX_CTRL_DUMMY);
        write32(usb_regs.drd_regs_unk3 + PIPEHANDLER_NONSELECTED_OVERRIDE, 0x9332);
        write32(usb_regs.drd_regs_unk3 + PIPEHANDLER_AON_GEN, PIPEHANDLER_AON_GEN_DWC3_RESET_N);
        udelay(1000);
        usb_usb2phy_power_on_device_begin_regs(usb_regs.atc, usb_regs.atc_evt);
        udelay(5000);
        usb_usb2phy_power_on_device_finish_regs(usb_regs.atc);
        return 0;
    }
#endif

    write32(usb_regs.atc + USB2PHY_SIG, 0x01c1000f);
    write32(usb_regs.atc + USB2PHY_CTL, USB2PHY_CTL_RESET | USB2PHY_CTL_PORT_RESET);
    clear32(usb_regs.atc + USB2PHY_CTL, USB2PHY_CTL_RESET);
    clear32(usb_regs.atc + USB2PHY_CTL, USB2PHY_CTL_PORT_RESET);
    write32(usb_regs.atc + USB2PHY_MISCTUNE, 0x008c0813);
    write32(usb_regs.atc + USB2PHY_USBCTL, USB2PHY_USBCTL_RUN);

    write32(usb_regs.drd_regs_unk3 + PIPEHANDLER_MUX_CTRL, PIPEHANDLER_MUX_CTRL_DUMMY);
    write32(usb_regs.drd_regs_unk3 + PIPEHANDLER_AON_GEN, PIPEHANDLER_AON_GEN_DWC3_RESET_N);
    write32(usb_regs.drd_regs_unk3 + PIPEHANDLER_NONSELECTED_OVERRIDE, 0x9332);

    return 0;
}

dwc3_dev_t *usb_iodev_bringup(u32 idx)
{
    if (usb_cdc_deferred_usb2())
        return NULL;
    if (usb_device_mode_disabled(idx))
        return NULL;

    dart_dev_t *usb_dart = usb_dart_init(idx);
    if (!usb_dart)
        return NULL;

    struct usb_drd_regs usb_reg;
    if (usb_drd_get_regs(idx, &usb_reg) < 0)
        return NULL;

    return usb_dwc3_init_mode(usb_reg.drd_regs, usb_dart, chip_id == T8140);
}

#ifdef SPTM_VIRT
/*
 * IODEV_USB0 (CDC pipe 0) and IODEV_USB_VUART (CDC pipe 1) share one dwc3_dev_t with separate
 * iodev->locks. Under SMP SPTM-virt guests, serialize all DWC3 operations across both pipes once
 * the MMU is up, and keep console prints inside DWC3 error paths off console_lock to avoid a
 * cross-CPU ABBA with iodev_console_write() -> USB0.
 */
static DECLARE_SPINLOCK(usb_dwc3_lock);

static __attribute__((noinline)) bool usb_dwc3_lock_enter(void)
{
    if (!mmu_active())
        return false;
    spin_lock(&usb_dwc3_lock);
    iodev_console_enter_nolock();
    return true;
}

static __attribute__((noinline)) void usb_dwc3_lock_leave(bool lk)
{
    if (!lk)
        return;
    iodev_console_leave_nolock();
    spin_unlock(&usb_dwc3_lock);
}

static ssize_t usb_pipe_can_read(void *dev, cdc_acm_pipe_id_t pipe)
{
    bool lk = usb_dwc3_lock_enter();
    ssize_t r = usb_dwc3_can_read(dev, pipe);
    usb_dwc3_lock_leave(lk);
    return r;
}

static bool usb_pipe_can_write(void *dev, cdc_acm_pipe_id_t pipe)
{
    bool lk = usb_dwc3_lock_enter();
    bool r = usb_dwc3_can_write(dev, pipe);
    usb_dwc3_lock_leave(lk);
    return r;
}

static ssize_t usb_pipe_read(void *dev, cdc_acm_pipe_id_t pipe, void *buf, size_t count)
{
    bool lk = usb_dwc3_lock_enter();
    ssize_t r = usb_dwc3_read(dev, pipe, buf, count);
    usb_dwc3_lock_leave(lk);
    return r;
}

static ssize_t usb_pipe_write(void *dev, cdc_acm_pipe_id_t pipe, const void *buf, size_t count)
{
    bool lk = usb_dwc3_lock_enter();
    ssize_t r = usb_dwc3_write(dev, pipe, buf, count);
    usb_dwc3_lock_leave(lk);
    return r;
}

static ssize_t usb_pipe_queue(void *dev, cdc_acm_pipe_id_t pipe, const void *buf, size_t count)
{
    bool lk = usb_dwc3_lock_enter();
    ssize_t r = usb_dwc3_queue(dev, pipe, buf, count);
    usb_dwc3_lock_leave(lk);
    return r;
}

static void usb_pipe_handle_events(void *dev)
{
    bool lk = usb_dwc3_lock_enter();
    usb_dwc3_handle_events(dev);
    usb_dwc3_lock_leave(lk);
}

static void usb_pipe_flush(void *dev, cdc_acm_pipe_id_t pipe)
{
    bool lk = usb_dwc3_lock_enter();
    usb_dwc3_flush(dev, pipe);
    usb_dwc3_lock_leave(lk);
}

#define USB_IODEV_WRAPPER(name, pipe)                                                              \
    static ssize_t usb_##name##_can_read(void *dev)                                                \
    {                                                                                              \
        return usb_pipe_can_read(dev, pipe);                                                       \
    }                                                                                              \
                                                                                                   \
    static bool usb_##name##_can_write(void *dev)                                                  \
    {                                                                                              \
        return usb_pipe_can_write(dev, pipe);                                                      \
    }                                                                                              \
                                                                                                   \
    static ssize_t usb_##name##_read(void *dev, void *buf, size_t count)                           \
    {                                                                                              \
        return usb_pipe_read(dev, pipe, buf, count);                                               \
    }                                                                                              \
                                                                                                   \
    static ssize_t usb_##name##_write(void *dev, const void *buf, size_t count)                    \
    {                                                                                              \
        return usb_pipe_write(dev, pipe, buf, count);                                              \
    }                                                                                              \
                                                                                                   \
    static ssize_t usb_##name##_queue(void *dev, const void *buf, size_t count)                    \
    {                                                                                              \
        return usb_pipe_queue(dev, pipe, buf, count);                                              \
    }                                                                                              \
                                                                                                   \
    static void usb_##name##_handle_events(void *dev)                                              \
    {                                                                                              \
        usb_pipe_handle_events(dev);                                                               \
    }                                                                                              \
                                                                                                   \
    static void usb_##name##_flush(void *dev)                                                      \
    {                                                                                              \
        usb_pipe_flush(dev, pipe);                                                                 \
    }
#else
#define USB_IODEV_WRAPPER(name, pipe)                                                              \
    static ssize_t usb_##name##_can_read(void *dev)                                                \
    {                                                                                              \
        return usb_dwc3_can_read(dev, pipe);                                                       \
    }                                                                                              \
                                                                                                   \
    static bool usb_##name##_can_write(void *dev)                                                  \
    {                                                                                              \
        return usb_dwc3_can_write(dev, pipe);                                                      \
    }                                                                                              \
                                                                                                   \
    static ssize_t usb_##name##_read(void *dev, void *buf, size_t count)                           \
    {                                                                                              \
        return usb_dwc3_read(dev, pipe, buf, count);                                               \
    }                                                                                              \
                                                                                                   \
    static ssize_t usb_##name##_write(void *dev, const void *buf, size_t count)                    \
    {                                                                                              \
        return usb_dwc3_write(dev, pipe, buf, count);                                              \
    }                                                                                              \
                                                                                                   \
    static ssize_t usb_##name##_queue(void *dev, const void *buf, size_t count)                    \
    {                                                                                              \
        return usb_dwc3_queue(dev, pipe, buf, count);                                              \
    }                                                                                              \
                                                                                                   \
    static void usb_##name##_handle_events(void *dev)                                              \
    {                                                                                              \
        usb_dwc3_handle_events(dev);                                                               \
    }                                                                                              \
                                                                                                   \
    static void usb_##name##_flush(void *dev)                                                      \
    {                                                                                              \
        usb_dwc3_flush(dev, pipe);                                                                 \
    }
#endif

USB_IODEV_WRAPPER(0, CDC_ACM_PIPE_0)
#ifndef AURA_WINDOWS
USB_IODEV_WRAPPER(1, CDC_ACM_PIPE_1)
#else
static ssize_t usb_1_can_read(void *dev)
{
    return usb_dwc3_can_read(dev, CDC_ACM_PIPE_1);
}

static ssize_t usb_1_read(void *dev, void *buf, size_t count)
{
    return usb_dwc3_read(dev, CDC_ACM_PIPE_1, buf, count);
}

static void usb_1_flush(void *dev)
{
    usb_dwc3_flush(dev, CDC_ACM_PIPE_1);
}
#endif

#ifdef AURA_WINDOWS
/* G5b C-3: console output never waits for the host (iodev_console_write's only device write). */
static ssize_t usb_0_write_nonblocking(void *dev, const void *buf, size_t count)
{
    return usb_dwc3_console_write(dev, CDC_ACM_PIPE_0, buf, count);
}
#endif

struct iodev_ops iodev_usb_ops = {
    .can_read = usb_0_can_read,
    .can_write = usb_0_can_write,
    .read = usb_0_read,
    .write = usb_0_write,
#ifdef AURA_WINDOWS
    .write_nonblocking = usb_0_write_nonblocking,
#endif
    .queue = usb_0_queue,
    .flush = usb_0_flush,
    .handle_events = usb_0_handle_events,
};

#ifdef AURA_WINDOWS
static bool usb_vuart_can_write(void *dev)
{
    return usb_dwc3_vuart_capacity(dev) != 0;
}

static ssize_t usb_vuart_write(void *dev, const void *buf, size_t count)
{
    return usb_dwc3_vuart_write(dev, buf, count);
}

static void usb_vuart_handle_events(void *dev)
{
    usb_dwc3_vuart_poll(dev);
}
#endif

static struct iodev_ops iodev_usb_sec_ops = {
    .can_read = usb_1_can_read,
#ifdef AURA_WINDOWS
    .can_write = usb_vuart_can_write,
    .write = usb_vuart_write,
    .queue = usb_vuart_write,
    .handle_events = usb_vuart_handle_events,
#else
    .can_write = usb_1_can_write,
    .write = usb_1_write,
    .queue = usb_1_queue,
    .handle_events = usb_1_handle_events,
#endif
    .read = usb_1_read,
    .flush = usb_1_flush,
};

struct iodev iodev_usb_vuart = {
    .ops = &iodev_usb_sec_ops,
    .usage = 0,
    .lock = SPINLOCK_INIT,
#ifdef AURA_WINDOWS
    /* The vUART is the second CDC interface of the console's DWC3 (usb_iodev_vuart_setup). */
    .console_controller = true,
#endif
};

static int hpm_idx(char *hpm_path)
{
    size_t len = strlen(hpm_path);
    if (len < 4)
        return -1;
    if (memcmp(hpm_path + len - 4, "hpm", 3))
        return -1; // unexpected hpm node name
    u8 idx = hpm_path[len - 1] - '0';
    if (idx > 9)
        return -2; // unexpected hpm index
    return idx;
}

static bool usb_init_match(char *hpm_path, void *unused)
{
    (void)unused;
    int idx = hpm_idx(hpm_path);
    if (idx < FIRST_USB_IODEV)
        return false;
    if (idx >= USB_IODEV_COUNT)
        return false;
    return true;
}

static int usb_init_one(char *hpm_path, tps6598x_dev_t *tps, void *unused)
{
    (void)unused;
    int idx = hpm_idx(hpm_path);

    if (tps6598x_powerup(tps) < 0)
        printf("usb: tps6598x_powerup failed for %s.\n", hpm_path);

    if (tps6598x_disable_irqs(tps, &tps6598x_irq_state[idx]))
        printf("usb: unable to disable IRQ masks for %s.\n", hpm_path);

    if (usb_j514s_windows_ports() && idx == 0) {
        /* Keep the DFU proxy port controller awake for USB2 hot-plug and prefer UFP data role. */
        tps6598x_keep_awake(tps);
        if (tps6598x_ensure_ufp(tps) < 0)
            printf("usb: SWUF on %s failed (non-fatal)\n", hpm_path);
    }

    return 0;
}

/*
 * T6030 (J514s/J516s) and T8122 (J613/J615/J504) use atc-phy,t8122 without tunable_USB2PHY_DFLT
 * and run USB2 through eUSB2 repeaters. A Windows build serves the proxy on USB0 only and resets
 * the non-proxy ATC<N>_USB* PMGR domains before handing those ports to the guest.
 */
static inline bool usb_windows_proxy_usb0_only(void)
{
#ifdef AURA_WINDOWS
    if (chip_id == T6030)
        return true;
    if (chip_id == T8122 && adt) {
        int node = adt_path_offset(adt, "/arm-io/atc-phy0");
        return node >= 0 && adt_is_compatible(adt, node, "atc-phy,t8122");
    }
    return false;
#else
    return false;
#endif
}

void usb_init(void)
{
    /* Preserve the debug carrier; normal USB initialization can retire it. */
    if (aura_debug_enabled())
        return;
    if (usb_cdc_deferred_usb2()) {
        if (!usb_is_initialized && !usb_cdc_ready() && !usb_cdc_owns_carrier()) {
            if (usb_cdc_schedule(1000, 0, 0))
                printf("usb: unable to schedule T6050 USB2 proxy transport\n");
            else
                usb_is_initialized = true;
        }
        return;
    }
    if (usb_is_initialized)
        return;

    /* This PHY requires a deferred carrier transition; normal boots never
     * enter this fallback path before handing over to the OS. The schedule
     * takes 1 to 15 s (usb_cdc_state_schedule()); a shorter delay is refused,
     * which left a host-less proxy here with no carrier and without the CDC
     * watchdog (usb_cdc_arm_watchdog()) that resets a proxy nobody opens. */
    if (chip_id == T8140) {
        if (!usb_cdc_ready() && !usb_cdc_owns_carrier() &&
            usb_cdc_schedule(1000, 0, BIT(1) | BIT(2)))
            printf("usb: unable to schedule proxy transport\n");
        return;
    }

    /*
     * A7-A11 uses a custom internal otg controller with the peripheral part
     * being dwc2.
     */
    if (adt_path_offset(adt, "/arm-io/otgphyctrl") > 0 &&
        adt_path_offset(adt, "/arm-io/usb-complex") > 0) {
        /* We do not support the custom controller and dwc2 (yet). */
        return;
    }

    tps6598x_foreach_hpm(usb_init_match, usb_init_one, NULL);

    for (int idx = 0; idx < USB_IODEV_COUNT; ++idx) {
        if (usb_windows_proxy_usb0_only() && idx != 0)
            continue;
        usb_phy_bringup(idx); /* Fails on missing devices, just continue */
    }

    usb_is_initialized = true;
}

static bool usb_hpm_restore_irqs_match(char *hpm_path, void *state)
{
    int idx = hpm_idx(hpm_path);
    if (idx < FIRST_USB_IODEV || idx >= USB_IODEV_COUNT)
        return false;

    bool force = *(bool *)state;
    if (iodev_get_usage(IODEV_USB0 + idx) && !force)
        return false;

    if (!tps6598x_irq_state[idx].valid)
        return false;

    return true;
}

static int usb_hpm_restore_irqs_one(char *hpm_path, tps6598x_dev_t *tps, void *unused)
{
    (void)unused;
    int idx = hpm_idx(hpm_path);

    if (tps6598x_restore_irqs(tps, &tps6598x_irq_state[idx]))
        printf("usb: unable to restore IRQ masks for %s\n", hpm_path);

    if (usb_j514s_windows_ports() && idx == 0 && iodev_get_usage(IODEV_USB0))
        tps6598x_keep_awake(tps);

    return 0;
}

void usb_hpm_restore_irqs(bool force)
{
    /*
     * Do not try to restore irqs on A7-A11 which don't use i2c
     */
    if (adt_path_offset(adt, "/arm-io/otgphyctrl") > 0 &&
        adt_path_offset(adt, "/arm-io/usb-complex") > 0)
        return;

    tps6598x_foreach_hpm(usb_hpm_restore_irqs_match, usb_hpm_restore_irqs_one, &force);
}

/*
 * Hand a guest the USB-C ports it owns as a power-on would: cold reset each one's controller, then
 * give back the interrupt masks usb_init() saved. A port keeps its PD contract and alternate mode
 * across a SoC reset, so without this the guest's port is still in whatever DisplayPort state the
 * previous OS left (mode, lanes, HPD), and macOS reconfigures it while its display coprocessor is
 * already reading the sink. After the reset the port attaches from scratch under the guest's own
 * driver, as on a cold boot. Ports aura still uses are skipped, like usb_hpm_restore_irqs(false).
 */
static int usb_hpm_fresh_attach_one(char *hpm_path, tps6598x_dev_t *tps, void *unused)
{
    (void)unused;
    int idx = hpm_idx(hpm_path);

    if (tps6598x_cold_reset(tps) || tps6598x_wait_app(tps, 2000)) {
        printf("usb: %s did not come back from a cold reset\n", hpm_path);
        return 0;
    }
    if (tps6598x_powerup(tps) < 0)
        printf("usb: tps6598x_powerup failed for %s\n", hpm_path);
    if (tps6598x_restore_irqs(tps, &tps6598x_irq_state[idx]))
        printf("usb: unable to restore IRQ masks for %s\n", hpm_path);
    printf("usb: %s cold reset for the guest\n", hpm_path);
    return 0;
}

void usb_hpm_fresh_attach(void)
{
    if (adt_path_offset(adt, "/arm-io/otgphyctrl") > 0 &&
        adt_path_offset(adt, "/arm-io/usb-complex") > 0)
        return;

    bool force = false;
    tps6598x_foreach_hpm(usb_hpm_restore_irqs_match, usb_hpm_fresh_attach_one, &force);
}

void usb_iodev_init(void)
{
    /* Preserve the debug carrier; normal USB initialization can retire it. */
    if (aura_debug_enabled())
        return;
    if (usb_cdc_deferred_usb2())
        return;
    if (chip_id == T8140)
        return;

    for (int i = FIRST_USB_IODEV; i < USB_IODEV_COUNT; i++) {
        if (usb_windows_proxy_usb0_only() && i != 0)
            continue;
        dwc3_dev_t *opaque;
        struct iodev *usb_iodev;

        opaque = usb_iodev_bringup(i);
        if (!opaque)
            continue;

        usb_iodev = memalign(SPINLOCK_ALIGN, sizeof(*usb_iodev));
        if (!usb_iodev)
            continue;

        usb_iodev->ops = &iodev_usb_ops;
        usb_iodev->opaque = opaque;
        usb_iodev->usage = USAGE_CONSOLE | USAGE_UARTPROXY;
        spin_init(&usb_iodev->lock);

        iodev_register_device(IODEV_USB0 + i, usb_iodev);
        printf("USB%d: initialized at %p\n", i, opaque);
    }
}

/* False when a controller may still reach its DMA buffers (they are retained, see usb_dwc3.h). */
bool usb_iodev_shutdown(void)
{
    return usb_iodev_shutdown_except(IODEV_MAX);
}

/* usb_iodev_shutdown(), but the controller behind keep stays up. */
bool usb_iodev_shutdown_except(iodev_id_t keep)
{
    bool stopped = true;

    for (int i = FIRST_USB_IODEV; i < USB_IODEV_COUNT; i++) {
        if ((iodev_id_t)(IODEV_USB0 + i) == keep)
            continue;
        struct iodev *usb_iodev = iodev_unregister_device(IODEV_USB0 + i);
        if (!usb_iodev)
            continue;

        printf("USB%d: shutdown\n", i);
        if (!usb_dwc3_shutdown(usb_iodev->opaque)) {
            printf("USB%d: controller not stopped, its DMA buffers are retained\n", i);
            stopped = false;
        }
        free(usb_iodev);
    }
    return stopped;
}

/*
 * Release every non-proxy USB-C port on T8142 for Mu/Windows host ownership:
 * 1. Shut down Aura's device-mode DWC3 gadget and unregister its iodev so
 *    usb_hpm_restore_irqs(0) restores its Ace3 HPM interrupts while keeping
 *    the active proxy port untouched.
 * 2. Hold DWC3 in reset+clamped (AON_GEN), park T8142 PIPEHANDLER on DUMMY
 *    (0x42 = CLK_DUMMY<<4 | DATA_DUMMY), clear BOOT_HOLD (BIT(16)), and keep
 *    DUMMY_PHY_EN (BIT(15)) set so AppleDartIoMmuDxe can reprogram dart-usbN
 *    safely before AppleUsbTypeCBringupDxe releases DWC3.
 * 3. Put the USB2 PHY into quiescent off + HOST role with live ADT DFLT/HOST
 *    tunables applied, matching Mu's AtcPhyPowerOnUsb2AfterDwc3Release()
 *    precondition.
 */
void usb_release_non_proxy_for_guest(iodev_id_t keep)
{
    usb_iodev_shutdown_except(keep);
#ifdef AURA_WINDOWS
    if (keep != IODEV_USB0) {
        usb0_proxy_eusb2 = false;
        usb0_proxy_phy_base = 0;
        usb0_proxy_evt_base = 0;
        __atomic_store_n(&usb_proxy_pending_ctl, 0, __ATOMIC_RELEASE);
    }
#endif

    for (u32 idx = FIRST_USB_IODEV; idx < USB_IODEV_COUNT; idx++) {
        if ((iodev_id_t)(IODEV_USB0 + idx) == keep)
            continue;

        struct usb_drd_regs regs;
        if (usb_drd_get_regs(idx, &regs) < 0)
            continue;

        char phy_path[sizeof(FMT_ATC_PATH)];
        char dart_path[sizeof(FMT_DART_PATH)];
        char drd_path[sizeof(FMT_DRD_PATH)];
        snprintf(phy_path, sizeof(phy_path), FMT_ATC_PATH, idx);
        usb_adt_node_path(dart_path, sizeof(dart_path), FMT_DART_PATH, "/arm-io/dart-usb", idx);
        usb_adt_node_path(drd_path, sizeof(drd_path), FMT_DRD_PATH, "/arm-io/usb-drd", idx);

        if (pmgr_adt_power_enable(phy_path) < 0 || pmgr_adt_power_enable(dart_path) < 0 ||
            pmgr_adt_power_enable(drd_path) < 0) {
            printf("USB%u: failed to enable power domains for guest handoff\n", idx);
            continue;
        }

        u64 pipe = regs.drd_regs_unk3;
        u64 usb2 = regs.atc;

        if (usb_windows_proxy_usb0_only())
            printf("USB%u: pre-release (AON_GEN=0x%x MUX=0x%x NSO=0x%x USBCTL=0x%x CTL=0x%x "
                   "SIG=0x%x MISCTUNE=0x%x)\n",
                   idx, read32(pipe + PIPEHANDLER_AON_GEN), read32(pipe + PIPEHANDLER_MUX_CTRL),
                   read32(pipe + PIPEHANDLER_NONSELECTED_OVERRIDE), read32(usb2 + USB2PHY_USBCTL),
                   read32(usb2 + USB2PHY_CTL), read32(usb2 + USB2PHY_SIG),
                   read32(usb2 + USB2PHY_MISCTUNE));

        /* Hold DWC3 reset and clamp before Mu reprograms dart-usbN. */
        set32(pipe + PIPEHANDLER_AON_GEN, PIPEHANDLER_AON_GEN_DWC3_FORCE_CLAMP_EN);
        clear32(pipe + PIPEHANDLER_AON_GEN, PIPEHANDLER_AON_GEN_DWC3_RESET_N);
        poll32(pipe + PIPEHANDLER_AON_GEN, PIPEHANDLER_AON_GEN_DWC3_RESET_N, 0, 1000);
        udelay(10);

        /* Park PIPEHANDLER on DUMMY:
         * - T8142/T6050/T6051/T8152: CLK[6:4]=4, DATA[1:0]=2 -> 0x42, clear BOOT_HOLD, set
         * DUMMY_PHY_EN
         * - T603x/T8122/T8132/T604x: CLK[5:3]=4, DATA[2:0]=2 -> 0x22, set DUMMY_PHY_EN */
        if (chip_id == T8142 || chip_id == T6050 || chip_id == T6051 || chip_id == T8152) {
            mask32(pipe + PIPEHANDLER_MUX_CTRL, 0x70, 0);
            udelay(10);
            mask32(pipe + PIPEHANDLER_MUX_CTRL, 0x3, 2);
            udelay(10);
            mask32(pipe + PIPEHANDLER_MUX_CTRL, 0x70, 0x40);
            udelay(10);
            clear32(pipe + PIPEHANDLER_NONSELECTED_OVERRIDE, BIT(16)); /* BOOT_HOLD */
            set32(pipe + PIPEHANDLER_NONSELECTED_OVERRIDE, PIPEHANDLER_DUMMY_PHY_EN);
        } else if (chip_id == T6030 || chip_id == T6031 || chip_id == T6034 || chip_id == T8122 ||
                   chip_id == T8132 || chip_id == T6040 || chip_id == T6041) {
            mask32(pipe + PIPEHANDLER_MUX_CTRL, 0x38, 0);
            udelay(10);
            mask32(pipe + PIPEHANDLER_MUX_CTRL, 0x7, 2);
            udelay(10);
            mask32(pipe + PIPEHANDLER_MUX_CTRL, 0x38, 0x20);
            udelay(10);
            set32(pipe + PIPEHANDLER_NONSELECTED_OVERRIDE, PIPEHANDLER_DUMMY_PHY_EN);
        } else {
            write32(pipe + PIPEHANDLER_MUX_CTRL, PIPEHANDLER_MUX_CTRL_DUMMY);
            udelay(10);
            set32(pipe + PIPEHANDLER_NONSELECTED_OVERRIDE, PIPEHANDLER_DUMMY_PHY_EN);
        }

        /* On T6030 and T8122 boards (atc-phy,t8122), Stage 1 aura-stage1.macho already ran
         * usb_phy_bringup() with M1 constants (MISCTUNE=0x008c0813, SIG=0x01c1000f) before
         * chainloading us, and atc-phy,t8122 has no tunable_USB2PHY_DFLT to restore them. Both
         * clock-gates on /arm-io/atc-phyN are virtual wrappers, so reset the dedicated real PMGR
         * domains ATC<N>_USB and ATC<N>_USB_AON to restore POR defaults before configuring HOST
         * role (the active proxy port was already skipped at the top of the loop; standalone
         * winmu= boots release port 0 too). pmgr_reset() looks each name up in the ADT's PMGR
         * device table. A port whose reset or re-power fails stays clamped and parked on the
         * dummy PHY and is not configured for the guest. */
        if (usb_windows_proxy_usb0_only()) {
            char dev_usb[24], dev_aon[24];
            snprintf(dev_usb, sizeof(dev_usb), "ATC%u_USB", idx);
            snprintf(dev_aon, sizeof(dev_aon), "ATC%u_USB_AON", idx);
            int r_usb = pmgr_reset(0, dev_usb);
            int r_aon = r_usb < 0 ? -1 : pmgr_reset(0, dev_aon);
            if (r_usb < 0 || r_aon < 0) {
                printf("USB%u: PMGR reset %s=%d %s=%d failed; port left clamped, not released "
                       "to the guest\n",
                       idx, dev_usb, r_usb, dev_aon, r_aon);
                continue;
            }
            udelay(20);
            if (pmgr_adt_power_enable(phy_path) < 0 || pmgr_adt_power_enable(dart_path) < 0 ||
                pmgr_adt_power_enable(drd_path) < 0) {
                printf("USB%u: re-powering after PMGR reset failed; port left clamped, not "
                       "released to the guest\n",
                       idx);
                continue;
            }
            udelay(20);
            /* Re-clamp and park DWC3 after PMGR reset before configuring USB2PHY. */
            set32(pipe + PIPEHANDLER_AON_GEN, PIPEHANDLER_AON_GEN_DWC3_FORCE_CLAMP_EN);
            clear32(pipe + PIPEHANDLER_AON_GEN, PIPEHANDLER_AON_GEN_DWC3_RESET_N);
            poll32(pipe + PIPEHANDLER_AON_GEN, PIPEHANDLER_AON_GEN_DWC3_RESET_N, 0, 1000);
            mask32(pipe + PIPEHANDLER_MUX_CTRL, 0x38, 0);
            udelay(10);
            mask32(pipe + PIPEHANDLER_MUX_CTRL, 0x7, 2);
            udelay(10);
            mask32(pipe + PIPEHANDLER_MUX_CTRL, 0x38, 0x20);
            udelay(10);
            set32(pipe + PIPEHANDLER_NONSELECTED_OVERRIDE, PIPEHANDLER_DUMMY_PHY_EN);
            printf("USB%u: post-pmgr-reset (usb=%d aon=%d USBCTL=0x%x CTL=0x%x SIG=0x%x "
                   "MISCTUNE=0x%x)\n",
                   idx, r_usb, r_aon, read32(usb2 + USB2PHY_USBCTL), read32(usb2 + USB2PHY_CTL),
                   read32(usb2 + USB2PHY_SIG), read32(usb2 + USB2PHY_MISCTUNE));
        }

        /* Power down USB2 PHY cleanly and configure HOST role + live ADT tunables. */
        mask32(usb2 + USB2PHY_USBCTL, USB2PHY_USBCTL_USB_MODE, USB2PHY_USBCTL_ISOLATION);
        udelay(10);
        set32(usb2 + USB2PHY_CTL,
              USB2PHY_CTL_RESET | USB2PHY_CTL_PORT_RESET | USB2PHY_CTL_SIDDQ);
        clear32(usb2 + USB2PHY_CTL, USB2PHY_CTL_APB_RESET_N);
        clear32(usb2 + USB2PHY_SIG,
                USB2PHY_SIG_VBUSDET_FORCE_VAL | USB2PHY_SIG_VBUSDET_FORCE_EN |
                    USB2PHY_SIG_VBUSVLDEXT_FORCE_VAL | USB2PHY_SIG_VBUSVLDEXT_FORCE_EN);
        int phy_node = adt_path_offset(adt, phy_path);
        if (phy_node >= 0 && adt_get_property(adt, phy_node, "tunable_USB2PHY_DFLT"))
            tunables_apply_compact_addr(phy_path, "tunable_USB2PHY_DFLT", usb2, 0x4000);
        if (phy_node >= 0 && adt_get_property(adt, phy_node, "tunable_USB2PHY_HOST"))
            tunables_apply_compact_addr(phy_path, "tunable_USB2PHY_HOST", usb2, 0x4000);
        set32(usb2 + USB2PHY_SIG, USB2PHY_SIG_HOST);

        printf("USB%u: releasing controller for guest (AON_GEN=0x%x MUX=0x%x NSO=0x%x SIG=0x%x "
               "MISCTUNE=0x%x)\n",
               idx, read32(pipe + PIPEHANDLER_AON_GEN), read32(pipe + PIPEHANDLER_MUX_CTRL),
               read32(pipe + PIPEHANDLER_NONSELECTED_OVERRIDE), read32(usb2 + USB2PHY_SIG),
               read32(usb2 + USB2PHY_MISCTUNE));
    }
}

void usb_iodev_vuart_setup(iodev_id_t iodev)
{
    if (iodev < IODEV_USB0 || iodev >= IODEV_USB0 + USB_IODEV_COUNT)
        return;

    iodev_usb_vuart.opaque = iodev_get_opaque(iodev);
}

/*
 * The waits of the CDC link's bring-up. Under the virtualized SPTM the link can come back on a
 * running macOS, where the bring-up runs on a coroutine and these give the core back to the guest
 * instead of spinning.
 */
void usb_cdc_wait_us(u32 us)
{
    if (!sptm_virt_s2r_usb_yield(us) && us)
        udelay(us);
}

int usb_cdc_poll32(u64 addr, u32 mask, u32 target, u32 timeout_us)
{
    if (!sptm_virt_s2r_usb_yieldable())
        return poll32(addr, mask, target, timeout_us);
    u64 end = mrs(CNTPCT_EL0) + (u64)timeout_us * mrs(CNTFRQ_EL0) / 1000000;
    while ((read32(addr) & mask) != target) {
        if (mrs(CNTPCT_EL0) >= end)
            return -1;
        usb_cdc_wait_us(0);
    }
    return 0;
}

int usb_cdc_link_start(void (*set_step)(unsigned step), bool force_swapped)
{
    if (chip_id == T8142) {
        /* Normal T8142 startup already initialized USB0. Do not reinitialize
         * its live controller or DART during the carrier transition. */
        return !force_swapped && usb_cdc_t8142_usb2() && iodev_get_opaque(IODEV_USB0) ? 0 : -1;
    }
    bool t6040 = usb_cdc_t6040_usb2();
    bool t8152 = usb_cdc_t8152_usb2();
    if (t8152 || usb_cdc_deferred_usb2() || t6040) {
        /* On the T6040 a live generic gadget owns USB0 when there was no debug carrier to keep:
         * refuse the explicit handoff and leave that gadget running. */
        if (force_swapped || iodev_get_opaque(IODEV_USB0))
            return -1;
        struct iodev *device = memalign(SPINLOCK_ALIGN, sizeof(*device));
        if (!device)
            return -1;
        dwc3_dev_t *dwc;
        if (t6040)
            dwc = usb_t6040_init(set_step);
        else if (t8152)
            dwc = usb_t8152_init(set_step);
        else
            dwc = usb_t6050_init(set_step);
        if (!dwc) {
            free(device);
            return -1;
        }
        device->ops = &iodev_usb_ops;
        device->opaque = dwc;
        device->usage = USAGE_CONSOLE | USAGE_UARTPROXY;
        spin_init(&device->lock);
        iodev_register_device(IODEV_USB0, device);
        return 0;
    }
    if (chip_id != T8140 || iodev_get_usage(IODEV_USB0))
        return -1;
    set_step(3);
    usb_cdc_atc_force_swapped(force_swapped);
    usb_cdc_device_override = true;
    int phy = usb_phy_bringup(0);
    if (phy) {
        usb_cdc_device_override = false;
        return -1;
    }

    set_step(4);
    dwc3_dev_t *dwc = usb_iodev_bringup(0);
    usb_cdc_device_override = false;
    if (!dwc)
        return -1;

    struct iodev *device = memalign(SPINLOCK_ALIGN, sizeof(*device));
    if (!device) {
        usb_dwc3_shutdown(dwc);
        return -1;
    }
    device->ops = &iodev_usb_ops;
    device->opaque = dwc;
    device->usage = USAGE_CONSOLE | USAGE_UARTPROXY;
    spin_init(&device->lock);
    iodev_register_device(IODEV_USB0, device);

    set_step(5);
    if (usb_cdc_atc_switch_pipe()) {
        iodev_unregister_device(IODEV_USB0);
        usb_dwc3_shutdown(dwc);
        free(device);
        return -1;
    }
    return 0;
}
