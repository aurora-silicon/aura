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
#include "exception.h"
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

static int j813_endpoint_reset(const struct j813_endpoint *ep, bool relink)
{
    smc_dev_t *smc = relink ? smc_init_adopt_timed(2 * USEC_PER_SEC) : smc_init();
    int ret = 0;

    if (!smc)
        return -1;
    for (u32 level = 0; level < 2 && !ret; level++) {
        ret = smc_adt_function_write(smc, &ep->reset, level);
        mdelay(50);
    }
    if (relink)
        smc_detach(smc);
    else
        smc_shutdown(smc);
    return ret;
}

struct j813_n1_regs {
    u64 ecam, rc, phy, phyphy, phyip, axi, port, lane;
    struct j813_endpoint ep;
};

static int j813_n1_regs(struct j813_n1_regs *r)
{
    int path[8];
    if (adt_path_offset_trace(adt, APCIE, path) < 0)
        return -1;
    if (j813_reg(path, 0, &r->ecam) || j813_reg(path, 1, &r->rc) || j813_reg(path, 2, &r->phy) ||
        j813_reg(path, 3, &r->phyphy) || j813_reg(path, 4, &r->phyip) ||
        j813_reg(path, 5, &r->axi) || j813_reg(path, 8, &r->port) || j813_reg(path, 10, &r->lane))
        return -1;
    /* Before touching the hardware: what the ADT says drives the endpoint. */
    if (j813_port0_endpoint(&r->ep))
        return -1;
    return 0;
}

static int j813_n1_fabric(const struct j813_n1_regs *r)
{
    u64 rc = r->rc, phy = r->phy, phyphy = r->phyphy, phyip = r->phyip, axi = r->axi;
    u64 phycommon = phy + PHY_COMMON_OFF;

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

    return 0;
}

static int j813_n1_finish(const struct j813_n1_regs *r, bool *port_ready, bool relink)
{
    int before = exc_count;
    u64 ecam = r->ecam, port = r->port, lane = r->lane;
    if (j813_endpoint_reset(&r->ep, relink)) {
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
    mask32(r->ep.perst, 0xf, 0x3);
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
    if (port_ready) {
        sysop("dsb sy");
        sysop("isb");
        if (exc_count != before)
            return -1;
        *port_ready = true;
    }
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

static int j813_n1_link(void)
{
    struct j813_n1_regs r;
    if (j813_n1_regs(&r) || pmgr_adt_power_enable(APCIE) || j813_n1_fabric(&r))
        return -1;
    return j813_n1_finish(&r, NULL, false);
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

/* The producer owns admission and PERST; these stages never run by default. */
static bool windows_fabric_ready, windows_finish_attempted;

int j813_n1_validate_windows(void)
{
    struct j813_n1_regs r;
    /* Keep the explicit board allowlist even though callers run n1_identity()
     * first so a future caller cannot silently bypass it. */
    if (chip_id != T8142 || (board_id != 0x24 && board_id != 0x26) || j813_n1_regs(&r))
        return -1;
    return tunables_validate_local(APCIE, "apcie-phy-tunables", 0x40000) ||
                   tunables_validate_local(APCIE, "apcie-phy-ip-pll-tunables", 0x20000) ||
                   tunables_validate_local(APCIE, "apcie-phy-ip-auspma-tunables", 0x20000) ||
                   tunables_validate_local(APCIE, "apcie-axi2af-tunables", 0x1000000) ||
                   tunables_validate_local(APCIE_PORT, "apcie-config-tunables", 0x8000) ||
                   tunables_validate_local(APCIE_PORT, "pcie-rc-tunables", 0x1000) ||
                   tunables_validate_local(APCIE_PORT, "pcie-rc-gen3-shadow-tunables", 0x1000) ||
                   tunables_validate_local(APCIE_PORT, "pcie-rc-gen4-shadow-tunables", 0x1000)
               ? -1
               : 0;
}

static int j813_n1_prepare_fabric_windows_mode(bool acquired)
{
    static bool attempted;
    struct j813_n1_regs r;
    if (attempted || j813_n1_validate_windows() || j813_n1_regs(&r))
        return -1;
    attempted = true;
    if (!acquired && (pmgr_adt_power_enable(APCIE) || pmgr_adt_is_powered(APCIE) != 1))
        return -1;
    printf("Windows N1: power active; starting Linux PHY/root prefix\n");
    enum exc_guard_t saved = exc_guard;
    int before = exc_count;
    exc_guard = GUARD_MARK | GUARD_SILENT;
    int result = j813_n1_fabric(&r);
    sysop("dsb sy");
    sysop("isb");
    exc_guard = saved;
    if (result || exc_count != before)
        return -1;
    windows_fabric_ready = true;
    printf("Windows N1: Linux PHY/root prefix complete; endpoint still clamped\n");
    return 0;
}

int j813_n1_prepare_fabric_windows(void)
{
    return j813_n1_prepare_fabric_windows_mode(false);
}

/* Caller proved the whole ownership graph and activated only its seven gates. */
int j813_n1_prepare_fabric_acquired_windows(void)
{
    return j813_n1_prepare_fabric_windows_mode(true);
}

/* Guest-requested re-link under Windows (hv_windows_n1_relink_hvc). Only after
 * the one-shot handoff ran: repeats the port sequence, including the SMC N1
 * reset, on a port/PHY whose prefix is already programmed. */
int j813_n1_relink_windows(bool *port_ready)
{
    struct j813_n1_regs r;
    if (!port_ready)
        return -1;
    *port_ready = false;
    if (!windows_fabric_ready || !windows_finish_attempted || j813_n1_regs(&r))
        return -1;
    enum exc_guard_t saved = exc_guard;
    int before = exc_count;
    exc_guard = GUARD_MARK | GUARD_SILENT;
    int result = j813_n1_finish(&r, port_ready, true);
    sysop("dsb sy");
    sysop("isb");
    exc_guard = saved;
    return result || exc_count != before ? -1 : 0;
}

int j813_n1_finish_windows(bool *port_ready)
{
    struct j813_n1_regs r;
    if (!port_ready)
        return -1;
    *port_ready = false;
    if (!windows_fabric_ready || windows_finish_attempted || j813_n1_regs(&r))
        return -1;
    windows_finish_attempted = true;
    enum exc_guard_t saved = exc_guard;
    int before = exc_count;
    exc_guard = GUARD_MARK | GUARD_SILENT;
    int result = j813_n1_finish(&r, port_ready, false);
    sysop("dsb sy");
    sysop("isb");
    exc_guard = saved;
    return result || exc_count != before ? -1 : 0;
}
