/* SPDX-License-Identifier: GPL-2.0-only */

/*
 * J813 (T8142, MacBook Air M5): train the PCIe link to the N1 Wi-Fi/Bluetooth
 * module on apcie port 0, so Linux can use the root port as a generic ECAM
 * host. The sequence follows macOS 25G76 AppleT8142PCIe / APCIECoreRCGen4:
 * AUS5 PHY power-up, root complex, N1 reset, port reset, refclk buffer,
 * PERST, root complex init and LTSSM.
 *
 * ADT /arm-io/apcie reg map: 0 config (ECAM),
 * 1 APCIe common (RC), 2 PHY (common block at +0x4000), 3 PHY-PHY, 4 PHY IP,
 * 5 AXI2AF, 8.. port 0 (8 config, 10 PHY glue).
 */

#include "j813_n1.h"
#include "adt.h"
#include "pmgr.h"
#include "smc.h"
#include "tunables.h"
#include "utils.h"

#include "libfdt/libfdt.h"

#define APCIE      "/arm-io/apcie"
#define APCIE_PORT "/arm-io/apcie/pci-bridge0"

#define PHY_COMMON_OFF 0x4000

#define PORT_LTSSMCTL 0x80
#define PORT_PIPE_STS 0xa8
#define PORT_LINKSTS  0x208
#define PORT_APPCLK   0x800
#define PORT_STATUS   0x804
#define PORT_PERST    0x82c

#define DBI_RO_WR 0x8bc

/* RC common control word the earlier J704 loader cleared before the PHY came up. */
#define RC_CTRL_4 0x4

/* The device tree describes J704's SD reader port (pci@2,0): j704_sd_prepare(). */
static bool j704_sd_wanted;

/* ADT GPIO(pin, flags) function: the GPIO controller's phandle, 'GPIO', then its arguments */
#define GPIO_FOURCC_GPIO 0x4750494f /* "OIPG" in ADT byte order */

/*
 * What the ADT names for the endpoint behind a port: its SMC reset (pKW4/pKW8, released level 0
 * then 1) and its PERST# pin on /arm-io/gpio0 (driven high as output to release it).
 */
struct j813_endpoint {
    struct smc_adt_function reset;
    u64 perst;
};

static int j813_reg(int *path, int idx, u64 *addr)
{
    if (adt_get_reg(adt, path, "reg", idx, addr, NULL) < 0) {
        printf("j813-n1: missing %s reg[%d]\n", APCIE, idx);
        return -1;
    }
    return 0;
}

static int j813_wait(u64 addr, u32 mask, u32 target, u32 timeout_us, const char *what)
{
    if (poll32(addr, mask, target, timeout_us)) {
        printf("j813-n1: timeout waiting for %s (0x%x)\n", what, read32(addr));
        return -1;
    }
    return 0;
}

static int j813_tunables(const char *path, const char *prop, u64 base)
{
    if (tunables_apply_local_addr(path, prop, base)) {
        printf("j813-n1: applying %s failed\n", prop);
        return -1;
    }
    return 0;
}

/* A bridge's function-perst = GPIO(pin, flags) of /arm-io/gpio0: the pin's register. */
static int j813_perst(const char *bridge, u64 *addr)
{
    struct {
        u32 phandle, fourcc, pin, flags;
    } perst;
    int path[8];
    u32 phandle;
    u64 base, span;
    int node = adt_path_offset(adt, bridge);
    int gpio = adt_path_offset_trace(adt, "/arm-io/gpio0", path);

    if (node < 0 || gpio < 0 ||
        adt_getprop_copy(adt, node, "function-perst", &perst, sizeof(perst)) < 0 ||
        perst.fourcc != GPIO_FOURCC_GPIO || ADT_GETPROP(adt, gpio, "AAPL,phandle", &phandle) < 0 ||
        phandle != perst.phandle || adt_get_reg(adt, path, "reg", 0, &base, &span) ||
        span < 4 * ((u64)perst.pin + 1)) {
        printf("j813-n1: cannot resolve %s function-perst\n", bridge);
        return -1;
    }
    *addr = base + 4 * perst.pin;
    printf("j813-n1: %s PERST# GPIO %u (flags 0x%x)\n", bridge, perst.pin, perst.flags);
    return 0;
}

/*
 * Port 0's endpoint. J813/J815's N1 has its reset as pci-bridge0 function-reset =
 * pKW4('gP13', 0x800000); J704's BCM4388 has none there, and the same action is
 * /amfm function-reg_on (as on J713, see pcie_fdt.c). Anything else is refused,
 * and the port is left off.
 */
static int j813_port0_endpoint(struct j813_endpoint *ep)
{
    const char *path = APCIE_PORT, *prop = "function-reset";
    int ret = smc_adt_function_get(path, prop, &ep->reset);

    /* A function-reset aimed elsewhere (logged by smc_adt_function_get()) is a mismatch with
     * what this code expects of J813/J815: leave the port off rather than try /amfm. */
    if (ret < 0)
        return -1;
    if (ret) {
        path = "/amfm";
        prop = "function-reg_on";
        ret = smc_adt_function_get(path, prop, &ep->reset);
        if (ret > 0)
            printf("j813-n1: no SMC %s function-reset or /amfm function-reg_on\n", APCIE_PORT);
        if (ret)
            return -1;
    }
    printf("j813-n1: radio reset %s %s = %c%c%c%c 0x%x\n", path, prop, ep->reset.key >> 24,
           ep->reset.key >> 16, ep->reset.key >> 8, ep->reset.key, ep->reset.lo);
    return j813_perst(APCIE_PORT, &ep->perst);
}

static int j813_endpoint_reset(const struct j813_endpoint *ep)
{
    smc_dev_t *smc = smc_init();
    int ret = 0;

    if (!smc)
        return -1;
    for (u32 level = 0; level < 2 && !ret; level++) {
        ret = smc_adt_function_write(smc, &ep->reset, level);
        mdelay(50);
    }
    smc_shutdown(smc);
    return ret;
}

static int j813_n1_link(void)
{
    int path[8];
    u64 ecam, rc, phy, phyphy, phyip, axi, port, lane;
    struct j813_endpoint ep;

    if (adt_path_offset_trace(adt, APCIE, path) < 0)
        return -1;
    if (j813_reg(path, 0, &ecam) || j813_reg(path, 1, &rc) || j813_reg(path, 2, &phy) ||
        j813_reg(path, 3, &phyphy) || j813_reg(path, 4, &phyip) || j813_reg(path, 5, &axi) ||
        j813_reg(path, 8, &port) || j813_reg(path, 10, &lane))
        return -1;
    /* Before touching the hardware: what the ADT says drives the endpoint. */
    if (j813_port0_endpoint(&ep))
        return -1;
    u64 phycommon = phy + PHY_COMMON_OFF;

    if (pmgr_adt_power_enable(APCIE))
        return -1;

    /*
     * J704: port 2 only leaves its busy state after a reset when this word is
     * clear, as the earlier J704 loader left it before the PHY came up.
     */
    if (j704_sd_wanted) {
        printf("j704-sd: RC control word 0x4 was 0x%x\n", read32(rc + RC_CTRL_4));
        write32(rc + RC_CTRL_4, 0);
    }

    /* _apcieGPInit: PHY tunables, reference PLL. */
    if (j813_tunables(APCIE, "apcie-phy-tunables", phy) ||
        j813_wait(phycommon, BIT(31), BIT(31), 1000000, "refpll_clk_good"))
        return -1;

    /* Gen4 PHY: power the PHY-PHY block up and wait for it to leave sleep */
    set32(phyphy, BIT(0));
    if (j813_wait(phyphy, BIT(2), BIT(2), 1000000, "sleep_b_sml_out"))
        return -1;
    udelay(1000);
    set32(phyphy, BIT(1));
    if (j813_wait(phyphy, BIT(3), BIT(3), 1000000, "sleep_b_big_out"))
        return -1;
    clear32(phyphy, BIT(4));
    udelay(1000);
    set32(phyphy + 4, BIT(0));
    if (j813_tunables(APCIE, "apcie-phy-ip-pll-tunables", phyip) ||
        j813_tunables(APCIE, "apcie-phy-ip-auspma-tunables", phyip))
        return -1;
    clear32(phyip + 0x90, BIT(16));
    set32(phyphy + 4, BIT(4));
    if (j813_wait(phyphy + 8, BIT(0), BIT(0), 1000000, "max_pclk_good"))
        return -1;

    set32(phycommon, BIT(0));
    set32(phyphy, BIT(27));
    if (j813_tunables(APCIE, "apcie-axi2af-tunables", axi))
        return -1;

    /* _enableRootComplex */
    write32(rc + 0x54, 0x140);
    set32(rc + 0x50, BIT(0));
    if (j813_wait(rc + 0x58, BIT(0), BIT(0), 250000, "gtb_initialized"))
        return -1;

    if (j813_endpoint_reset(&ep)) {
        printf("j813-n1: SMC radio reset release failed\n");
        return -1;
    }
    mdelay(100);

    /* APCIECoreRCGen4Port::_resetPortHardware */
    static const u32 port_reset[][2] = {
        {0x88, 0x110},       {0x148, 0xffffffff}, {0x210, 0xffffffff}, {0x84, 0},
        {0x104, 0xfffffff0}, {0x124, 0x100},      {0x16c, 0},          {0x13c, 0},
        {0x800, 0x100100},   {0x808, 0x1001ff},   {0x82c, 0x10000},    {0x130, 0x3020000},
        {0x140, 0x10},       {0x144, 0x253770},   {0x834, 0},          {0x83c, 0},
    };
    for (size_t i = 0; i < ARRAY_SIZE(port_reset); i++)
        write32(port + port_reset[i][0], port_reset[i][1]);
    if (j813_tunables(APCIE_PORT, "apcie-config-tunables", port))
        return -1;
    set32(port + PORT_APPCLK, BIT(0));

    /* APCIECoreRCGen4Port::_initializeRefclkBuffer (port PHY lane reg 0) */
    set32(lane, BIT(0));
    if (j813_wait(lane, BIT(2), BIT(2), 100000, "refclk buffer (1)"))
        return -1;
    set32(lane, BIT(1));
    if (j813_wait(lane, BIT(3), BIT(3), 100000, "refclk buffer (2)"))
        return -1;
    clear32(lane, BIT(4));
    udelay(1000);
    set32(lane, BIT(9));
    set32(lane, BIT(10));
    udelay(1000); /* t-refclk-to-perst */

    set32(port + PORT_PERST, BIT(0));
    mask32(ep.perst, 0xf, 0x3);
    if (j813_wait(port + PORT_PIPE_STS, BIT(0), BIT(0), 100000, "lane pipe reset") ||
        j813_wait(port + PORT_STATUS, BIT(0), BIT(0), 250000, "port RUN") ||
        j813_wait(port + PORT_LINKSTS, BIT(2), 0, 500000, "port idle"))
        return -1;

    /* _initializeRootComplex: root port DBI tunables, then the LTSSM. */
    set32(ecam + DBI_RO_WR, BIT(0));
    if (j813_tunables(APCIE_PORT, "pcie-rc-tunables", ecam) ||
        j813_tunables(APCIE_PORT, "pcie-rc-gen3-shadow-tunables", ecam) ||
        j813_tunables(APCIE_PORT, "pcie-rc-gen4-shadow-tunables", ecam))
        return -1;
    clear32(ecam + DBI_RO_WR, BIT(0));
    write32(port + PORT_LTSSMCTL, 1);
    if (j813_wait(port + PORT_LINKSTS, BIT(0), BIT(0), 1000000, "link up"))
        return -1;

    /*
     * Root port bus numbers, then check the endpoint: the link still up and something answering
     * config space (J813/J815: Apple's N1, 106b; J704: a Broadcom BCM4388, 14e4).
     */
    write32(ecam + 0x18, 0x00010100);
    mdelay(100);
    u32 linksts = read32(port + PORT_LINKSTS);
    u32 ident = read32(ecam + 0x100000);
    u16 vendor = ident & 0xffff;
    printf("j813-n1: link up (0x%x), endpoint %04x:%04x\n", linksts, vendor, ident >> 16);
    return ((linksts & BIT(0)) && vendor != 0xffff && vendor != 0x0000) ? 0 : -1;
}

/*
 * J704: the GL9755 SD card reader on apcie port 2 (ADT pci-bridge2 with a pcie-sdreader child).
 * The root complex and its PHY are already up from port 0; this follows the per-port part of
 * macOS's APCIECoreRCGen4Port start as the earlier J704 loader did: the lane's refclk buffer
 * first (port 2's register bank is not accessible before it), the port reset and its tunables,
 * the root port's DBI tunables and link speed, CLKREQ# to its function, then the reader's power
 * (function-sd_pwr_en, an SMC pKW4), PERST# and the LTSSM. Bus 2 is the reader's.
 */
#define APCIE_SD_PORT     "/arm-io/apcie/pci-bridge2"
#define APCIE_SD_READER   APCIE_SD_PORT "/pcie-sdreader"
#define APCIE_SHARED_REGS 8
#define APCIE_PORT_REGS   6
#define ECAM_PORT_STRIDE  (1 << 15)
#define ECAM_BUS_SHIFT    20
#define SD_BUS            2

#define PHY_CLK0REQ  BIT(0)
#define PHY_CLK1REQ  BIT(1)
#define PHY_CLK0ACK  BIT(2)
#define PHY_CLK1ACK  BIT(3)
#define PHY_RESET    BIT(4)
#define PHY_LANE_EN0 BIT(9)
#define PHY_LANE_EN1 BIT(10)

#define PORT_APPCLK_CGDIS BIT(8)

#define PCIE_LNKCAP          (0x70 + 0x0c)
#define PCIE_LNKCAP_SLS      GENMASK(3, 0)
#define PCIE_LNKCAP_MLW      GENMASK(9, 4)
#define PCIE_LNKCAP2         (0x70 + 0x2c)
#define PCIE_LNKCAP2_SLS     GENMASK(6, 1)
#define PCIE_LNKCTL2         (0x70 + 0x30)
#define PCIE_LNKCTL2_TLS     GENMASK(3, 0)
#define DWC_PORT_LINK_CTRL   0x710
#define DWC_PORT_LINK_MODE   GENMASK(21, 16)
#define DWC_LINK_WIDTH_SPEED 0x80c
#define DWC_LINK_WIDTH       GENMASK(12, 8)
#define DWC_SPEED_CHANGE     BIT(17)

#define GPIO_DATA     BIT(0)
#define GPIO_MODE     GENMASK(3, 1)
#define GPIO_MODE_OUT 1
#define GPIO_PERIPH   GENMASK(6, 5)
#define GPIO_INPUT_EN BIT(9)

/* A bridge's function-<prop> = GPIO(pin, arg) of /arm-io/gpio0: the pin's register and arg. */
static int j704_gpio(const char *bridge, const char *prop, u64 *addr, u32 *arg)
{
    struct {
        u32 phandle, fourcc, pin, arg;
    } fn;
    int path[8];
    u32 phandle;
    u64 base, span;
    int node = adt_path_offset(adt, bridge);
    int gpio = adt_path_offset_trace(adt, "/arm-io/gpio0", path);

    if (node < 0 || gpio < 0 || adt_getprop_copy(adt, node, prop, &fn, sizeof(fn)) < 0 ||
        fn.fourcc != GPIO_FOURCC_GPIO || ADT_GETPROP(adt, gpio, "AAPL,phandle", &phandle) < 0 ||
        phandle != fn.phandle || adt_get_reg(adt, path, "reg", 0, &base, &span) ||
        span < 4 * ((u64)fn.pin + 1)) {
        printf("j704-sd: cannot resolve %s %s\n", bridge, prop);
        return -1;
    }
    *addr = base + 4 * fn.pin;
    *arg = fn.arg;
    return 0;
}

/* Request both clocks of a PHY lane register and release its reset. */
static int j704_lane_clocks(u64 lane)
{
    set32(lane, PHY_CLK0REQ);
    if (j813_wait(lane, PHY_CLK0ACK, PHY_CLK0ACK, 100000, "port 2 lane clock 0"))
        return -1;
    udelay(1);
    set32(lane, PHY_CLK1REQ);
    if (j813_wait(lane, PHY_CLK1ACK, PHY_CLK1ACK, 100000, "port 2 lane clock 1"))
        return -1;
    clear32(lane, PHY_RESET);
    udelay(1);
    set32(lane, PHY_LANE_EN0);
    set32(lane, PHY_LANE_EN1);
    return 0;
}

static u32 j704_sd_speed(void)
{
    int bridge = adt_path_offset(adt, APCIE_SD_PORT);
    u32 speed = 0;

    if (bridge < 0 || ADT_GETPROP(adt, bridge, "maximum-link-speed", &speed) < 0)
        return 0;
    /* Some endpoints supply the real limit below a bridge capped at Gen1. */
    if (speed == 1) {
        int child = adt_first_child_offset(adt, bridge);
        u32 target;
        if (child >= 0) {
            if (ADT_GETPROP(adt, child, "target-link-speed", &target) == sizeof(target) && target)
                speed = target;
            else if (ADT_GETPROP(adt, child, "expected-link-speed", &target) == sizeof(target) &&
                     target)
                speed = target;
        }
    }
    return min(speed, 4U);
}

static int j704_sd_link(void)
{
    int path[8];
    u64 ecam, config, lane, perst, clkreq;
    u32 perst_arg, clkreq_arg, speed;
    struct smc_adt_function power;
    int base = APCIE_SHARED_REGS + APCIE_PORT_REGS * 2;

    if (adt_path_offset_trace(adt, APCIE, path) < 0 || j813_reg(path, 0, &ecam) ||
        j813_reg(path, base + 0, &config) || j813_reg(path, base + 2, &lane))
        return -1;
    u64 root = ecam + 2 * ECAM_PORT_STRIDE;
    /* Before touching the hardware: everything the ADT says drives the reader. */
    if (j704_gpio(APCIE_SD_PORT, "function-perst", &perst, &perst_arg) ||
        j704_gpio(APCIE_SD_PORT, "function-clkreq", &clkreq, &clkreq_arg))
        return -1;
    if (smc_adt_function_get(APCIE_SD_READER, "function-sd_pwr_en", &power)) {
        printf("j704-sd: no SMC function-sd_pwr_en\n");
        return -1;
    }
    speed = j704_sd_speed();
    if (!speed) {
        printf("j704-sd: no maximum-link-speed\n");
        return -1;
    }
    /* Never assert a reset an earlier stage released, nor take over a started port. */
    if ((read32(perst) & (GPIO_DATA | GPIO_MODE | GPIO_PERIPH)) !=
        FIELD_PREP(GPIO_MODE, GPIO_MODE_OUT)) {
        printf("j704-sd: PERST# is not asserted (0x%x), leaving port 2 alone\n", read32(perst));
        return -1;
    }
    if (read32(lane) & (PHY_CLK0REQ | PHY_CLK1REQ)) {
        printf("j704-sd: port 2 lane clocks already requested (0x%x)\n", read32(lane));
        return -1;
    }

    if (j704_lane_clocks(lane))
        return -1;
    if (read32(config + PORT_LINKSTS) & BIT(0))
        return -1;

    /* APCIECoreRCGen4Port::enablePortHardware */
    static const u32 port_reset[][2] = {
        {0x88, 0x110},     {0x80, 0},        {0x84, 0},          {0x104, 0xfffffff0},
        {0x124, 0x100},    {0x16c, 0},       {0x13c, 0},         {0x800, 0x100100},
        {0x808, 0x1001ff}, {0x82c, 0x10000}, {0x130, 0x3020000}, {0x140, 0x10},
        {0x144, 0x253770}, {0x21c, 0},       {0x834, 0},         {0x83c, 0},
    };
    for (size_t i = 0; i < ARRAY_SIZE(port_reset); i++)
        write32(config + port_reset[i][0], port_reset[i][1]);
    if (j813_tunables(APCIE_SD_PORT, "apcie-config-tunables", config))
        return -1;
    set32(config + PORT_APPCLK, BIT(0));
    set32(config + PORT_PERST, BIT(0));
    if (j813_wait(config + PORT_STATUS, BIT(0), BIT(0), 250000, "port 2 RUN"))
        return -1;
    clear32(config + PORT_APPCLK, PORT_APPCLK_CGDIS);
    /* Not fatal: the LTSSM below decides, and an untrained port is dropped. */
    if (j813_wait(config + PORT_LINKSTS, BIT(2), 0, 1000000, "port 2 idle"))
        printf("j704-sd: port 2 still busy (0x%x), trying the link anyway\n",
               read32(config + PORT_LINKSTS));

    /* Root port DBI: the ADT tunables, then the ADT link speed on one lane. */
    set32(root + DBI_RO_WR, BIT(0));
    if (j813_tunables(APCIE_SD_PORT, "pcie-rc-tunables", root) ||
        j813_tunables(APCIE_SD_PORT, "pcie-rc-gen3-shadow-tunables", root) ||
        j813_tunables(APCIE_SD_PORT, "pcie-rc-gen4-shadow-tunables", root)) {
        clear32(root + DBI_RO_WR, BIT(0));
        return -1;
    }
    mask32(root + PCIE_LNKCAP, PCIE_LNKCAP_SLS | PCIE_LNKCAP_MLW,
           FIELD_PREP(PCIE_LNKCAP_SLS, speed) | FIELD_PREP(PCIE_LNKCAP_MLW, 1));
    mask32(root + PCIE_LNKCAP2, PCIE_LNKCAP2_SLS, FIELD_PREP(PCIE_LNKCAP2_SLS, (1 << speed) - 1));
    mask16(root + PCIE_LNKCTL2, PCIE_LNKCTL2_TLS, FIELD_PREP(PCIE_LNKCTL2_TLS, speed));
    mask32(root + DWC_PORT_LINK_CTRL, DWC_PORT_LINK_MODE, FIELD_PREP(DWC_PORT_LINK_MODE, 1));
    mask32(root + DWC_LINK_WIDTH_SPEED, DWC_LINK_WIDTH, FIELD_PREP(DWC_LINK_WIDTH, 1));
    set32(root + DWC_LINK_WIDTH_SPEED, DWC_SPEED_CHANGE);
    clear32(root + DBI_RO_WR, BIT(0));
    mask32(clkreq, GPIO_PERIPH | GPIO_INPUT_EN,
           FIELD_PREP(GPIO_PERIPH, clkreq_arg) | GPIO_INPUT_EN);

    /* The reader's power, PERST#, then the LTSSM, as the macOS port start does. */
    smc_dev_t *smc = smc_init();
    if (!smc)
        return -1;
    printf("j704-sd: reader power %c%c%c%c = 0x%x\n", power.key >> 24, power.key >> 16,
           power.key >> 8, power.key, power.lo | 1);
    int ret = smc_adt_function_write(smc, &power, 1);
    smc_shutdown(smc);
    if (ret)
        return -1;
    /* PCIe CEM T_PVPERL: power stable for at least 100 ms before PERST# is released. */
    mdelay(150);
    mask32(perst, GPIO_DATA | GPIO_MODE | GPIO_PERIPH,
           FIELD_PREP(GPIO_MODE, GPIO_MODE_OUT) | GPIO_DATA);
    /* PCIe Base, Conventional Reset: the reader enters LTSSM Detect within 20 ms of PERST#. */
    mdelay(100);
    write32(config + PORT_LTSSMCTL, 1);
    if (j813_wait(config + PORT_LINKSTS, BIT(0), BIT(0), 1000000, "port 2 link up"))
        return -1;

    /*
     * PCIe Base, Conventional Reset: no Configuration Request below the port until 100 ms after
     * its link trains (after the reset, for a port of at most 5 GT/s); port 0 waits the same.
     */
    write32(root + 0x18, (SD_BUS << 16) | (SD_BUS << 8));
    mdelay(100);
    u32 ident = read32(ecam + ((u64)SD_BUS << ECAM_BUS_SHIFT));
    u16 vendor = ident & 0xffff;
    printf("j704-sd: link up (0x%x), bus %u endpoint %04x:%04x\n", read32(config + PORT_LINKSTS),
           SD_BUS, vendor, ident >> 16);
    return (vendor != 0xffff && vendor != 0x0000) ? 0 : -1;
}

/* The ECAM host's port 2 root port node (pci@2,0), or a negative error. */
static int j704_sd_node(void *dt, int host)
{
    int child;

    fdt_for_each_subnode(child, dt, host)
    {
        int len;
        const fdt32_t *reg = fdt_getprop(dt, child, "reg", &len);
        if (reg && len >= 4 && fdt32_to_cpu(reg[0]) == (2 << 11))
            return child;
    }
    return -FDT_ERR_NOTFOUND;
}

/* Port 2 untrained: shrink the host back to port 0 so Linux never reaches bus 2. */
static int j704_sd_drop(void *dt, int host, int port)
{
    fdt32_t range[2] = {cpu_to_fdt32(0), cpu_to_fdt32(1)};
    const fdt32_t *reg;
    int len;

    if (fdt_del_node(dt, port))
        return -1;
    host = fdt_node_offset_by_compatible(dt, -1, "pci-host-ecam-generic");
    if (host < 0 || fdt_setprop(dt, host, "bus-range", range, sizeof(range)))
        return -1;
    reg = fdt_getprop(dt, host, "reg", &len);
    if (reg && len == 16) {
        fdt32_t r[4];
        memcpy(r, reg, sizeof(r));
        r[3] = cpu_to_fdt32(0x200000);
        if (fdt_setprop(dt, host, "reg", r, sizeof(r)))
            return -1;
    }
    printf("j704-sd: port 2 left untrained; removed from the ECAM host\n");
    return 0;
}

static int j704_sd_prepare(void *dt, int host)
{
    int port = j704_sd_node(dt, host);

    if (port < 0)
        return 0;
    if (adt_path_offset(adt, APCIE_SD_READER) < 0)
        return j704_sd_drop(dt, host, port);
    if (!j704_sd_link())
        return 0;
    return j704_sd_drop(dt, host, port);
}

int j813_n1_prepare(void *dt)
{
    if (chip_id != T8142)
        return 0;

    int node = fdt_node_offset_by_compatible(dt, -1, "pci-host-ecam-generic");
    if (node < 0)
        return 0;

    int len;
    const char *status = fdt_getprop(dt, node, "status", &len);
    if (status && strcmp(status, "okay") && strcmp(status, "ok"))
        return 0;

    j704_sd_wanted = j704_sd_node(dt, node) >= 0;
    if (!j813_n1_link())
        return j704_sd_prepare(dt, node);

    /* An untrained link would hang Linux's first config access. */
    printf("j813-n1: radio PCIe bring-up failed; disabling the ECAM host\n");
    return fdt_setprop_string(dt, node, "status", "disabled") ? -1 : 0;
}
