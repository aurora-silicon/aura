/* SPDX-License-Identifier: GPL-2.0-only */

/*
 * J813 (T8142, MacBook Air M5): train the PCIe link to the N1 Wi-Fi/Bluetooth
 * module on apcie port 0, so Linux can use the root port as a generic ECAM
 * host. The sequence follows the traced bring-up on this machine:
 * AUS5 PHY power-up, root complex, N1 reset, port reset, refclk buffer,
 * PERST, root complex init and LTSSM.
 *
 * ADT /arm-io/apcie reg map: 0 config (ECAM),
 * 1 APCIe common (RC), 2 PHY (common block at +0x4000), 3 PHY-PHY, 4 PHY IP,
 * 5 AXI2AF, 8.. port 0 (8 config, 10 PHY glue).
 */

#include "../build/build_cfg.h"

#include "j813_n1.h"
#include "adt.h"
#include "pcie.h"
#include "pcie_port.h"
#include "pmgr.h"
#include "smc.h"
#include "tunables.h"
#include "utils.h"

#include "libfdt/libfdt.h"

#define APCIE      "/arm-io/apcie"
#define APCIE_PORT "/arm-io/apcie/pci-bridge0"

#define PHY_COMMON_OFF 0x4000

#define PORT_PIPE_STS 0xa8
#define PORT_LINKSTS  0x208
#define PORT_STATUS   0x804

#define DBI_RO_WR 0x8bc

/* SMC endpoint reset level hold, per level (j813_endpoint_reset()) */
#define N1_RESET_SETTLE_MS 50

/* function-perst pad: output (bits 3:1 = 1), data bit 0 high releases PERST# */
#define GPIO_PERST_MODE_MASK 0xf
#define GPIO_PERST_RELEASE   0x3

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
        mdelay(N1_RESET_SETTLE_MS);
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

    int bridge = adt_path_offset(adt, APCIE_PORT);
    u32 refclk_to_perst_us;
    if (bridge < 0 || ADT_GETPROP(adt, bridge, "t-refclk-to-perst", &refclk_to_perst_us) < 0) {
        printf("j813-n1: %s has no t-refclk-to-perst\n", APCIE_PORT);
        return -1;
    }

    if (pmgr_adt_power_enable(APCIE))
        return -1;

    /* PHY tunables, reference PLL. */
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

    /* Root complex run, then its ready bit */
    write32(rc + 0x54, 0x140);
    set32(rc + 0x50, BIT(0));
    if (j813_wait(rc + 0x58, BIT(0), BIT(0), 250000, "gtb_initialized"))
        return -1;

    if (j813_endpoint_reset(&ep)) {
        printf("j813-n1: SMC radio reset release failed\n");
        return -1;
    }
    /* The N1 is out of its SMC reset: T_PVPERL before PERST# is released below. */
    mdelay(PCIE_CEM_T_PVPERL_MS);

#ifdef ESP_STAGE2
    pcie_reset_port(port, PCIE_PORT_GP_GEN4);
#else
    /* Port register reset table */
    static const u32 port_reset[][2] = {
        {0x88, 0x110},       {0x148, 0xffffffff}, {0x210, 0xffffffff}, {0x84, 0},
        {0x104, 0xfffffff0}, {0x124, 0x100},      {0x16c, 0},          {0x13c, 0},
        {0x800, 0x100100},   {0x808, 0x1001ff},   {0x82c, 0x10000},    {0x130, 0x3020000},
        {0x140, 0x10},       {0x144, 0x253770},   {0x834, 0},          {0x83c, 0},
    };
    for (size_t i = 0; i < ARRAY_SIZE(port_reset); i++)
        write32(port + port_reset[i][0], port_reset[i][1]);
#endif
    if (j813_tunables(APCIE_PORT, "apcie-config-tunables", port))
        return -1;
    set32(port + PORT_APPCLK, BIT(0));

    /* Port refclk buffer (port PHY lane reg 0) */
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
    /* refclk to PERST#: the bridge's t-refclk-to-perst */
    udelay(max(refclk_to_perst_us, (u32)APCIE_REFCLK_TO_PERST_MIN_US));

    set32(port + PORT_INT_RESET, BIT(0));
    mask32(ep.perst, GPIO_PERST_MODE_MASK, GPIO_PERST_RELEASE);
    if (j813_wait(port + PORT_PIPE_STS, BIT(0), BIT(0), 100000, "lane pipe reset") ||
        j813_wait(port + PORT_STATUS, BIT(0), BIT(0), 250000, "port RUN") ||
        j813_wait(port + PORT_LINKSTS, BIT(2), 0, 500000, "port idle"))
        return -1;

    /* Root port DBI tunables, then the LTSSM. */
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
    mdelay(pcie_adt_perst_to_config_ms(APCIE_PORT));
    u32 ident;
    if (pcie_wait_config_ready(ecam + 0x100000, &ident))
        return -1;
    u32 linksts = read32(port + PORT_LINKSTS);
    u16 vendor = ident & 0xffff;
    printf("j813-n1: link up (0x%x), endpoint %04x:%04x\n", linksts, vendor, ident >> 16);
    return ((linksts & BIT(0)) && vendor != 0xffff && vendor != 0x0000) ? 0 : -1;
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

    if (!j813_n1_link())
        return 0;

    /* An untrained link would hang Linux's first config access. */
    printf("j813-n1: radio PCIe bring-up failed; disabling the ECAM host\n");
    return fdt_setprop_string(dt, node, "status", "disabled") ? -1 : 0;
}
