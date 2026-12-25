/* SPDX-License-Identifier: GPL-2.0-only */

/*
 * T8152 (M6) hardware that iBoot leaves half set up and that Linux cannot
 * finish yet (no T8152 PMGR or eUSB2 PHY bring-up). The port positions
 * below are those of the J873g (Mac mini M6).
 *
 * USB: usb-drd1 (back-left USB-C, HPM hpm1), usb-drd2 (VL822 hub behind
 * the front USB-C ports) and usb-drd3 (back-right USB-C, HPM hpm3) are powered
 * and their eUSB2 PHYs put into host mode with both DARTs still disabled;
 * usb-drd0 (back-middle USB-C, HPM hpm0) is brought up the same way on Linux
 * handoff so the USB CDC proxy still gets it cold if entered. Linux describes
 * them as plain DWC3 hosts. Every step checks its precondition first, so a
 * controller is either left as iBoot left it or fully set up.
 *
 * The port controllers belong to whoever runs the ports' USB hosts: iBoot leaves them in their
 * boot power state, where a port's partner gets no power, and the kernel's driver takes each to
 * S0 when the port's host is about to run (tipd_boot_power_on() in Linux, which holds the macOS
 * trace it follows). Nothing here wakes one for a kernel that drives it, and one that something
 * else in the boot chain woke goes back to that state at the handoff (t8152_usb_handoff()).
 *
 * Nothing here is keyed on the board: each step runs only where the ADT describes the hardware it
 * drives (a T8152 usb-drd node at the controller's address, the port controller's node, the hub's
 * reset pin, the apcie layout), so a sibling T8152 board with the same blocks gets the same setup
 * and anything else is left alone.
 */

#include "bringup_t8152.h"
#include "adt.h"
#include "adt_gpio.h"
#include "malloc.h"
#include "smc.h"
#include "spmi.h"
#include "string.h"
#include "tps6598x.h"
#include "tunables.h"
#include "utils.h"

#include "libfdt/libfdt.h"

#define POLL_US 1000000

struct t8152_usb {
    unsigned id;
    u64 aon, bank, gate, dart0, dart1, pipe, phy, evt, dwc;
    bool has_hpm;
    const char *hub; /* ADT node whose function-usb3hub_rst holds a hub behind this port in reset */
};

/*
 * usb-drd0 (back-middle) is also the USB CDC console port if the proxy runs,
 * so it is left cold here and only brought up in host mode on Linux handoff
 * (t8152_usb_handoff()).
 */
static const struct t8152_usb t8152_usb0 = {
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
    .has_hpm = true,
};

static const struct t8152_usb t8152_usb[] = {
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
        .has_hpm = true,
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
        .has_hpm = true,
    },
};

/*
 * The controller this table entry drives is the one the ADT describes: a T8152 usb-drd node whose
 * DWC3 and PIPE handler registers are at the addresses below. The power, DART and PHY registers
 * are the same block's on this chip.
 */
static bool t8152_usb_described(const struct t8152_usb *u)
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

/* Locate the port controller under whichever SPMI bus the board's ADT wires it to. */
static bool t8152_hpm_find(const struct t8152_usb *u, char *bus, size_t bus_len, char *path,
                           size_t path_len)
{
    static const char *const buses[] = {"/arm-io/nub-spmi-a0", "/arm-io/nub-spmi-a1"};

    if (!u->has_hpm)
        return false;
    for (size_t i = 0; i < ARRAY_SIZE(buses); i++) {
        snprintf(path, path_len, "%s/hpm%u", buses[i], u->id);
        if (adt_path_offset(adt, path) >= 0) {
            snprintf(bus, bus_len, "%s", buses[i]);
            return true;
        }
    }
    return false;
}

static int expect(u64 addr, u32 want, u32 mask, const char *what)
{
    u32 val = read32(addr);
    if ((val & mask) == want)
        return 0;
    printf("t8152: USB %s: 0x%lx = 0x%x, expected 0x%x (mask 0x%x)\n", what, addr, val, want, mask);
    return -1;
}

static int wait32(u64 addr, u32 mask, u32 want, const char *what)
{
    if (!poll32(addr, mask, want, POLL_US))
        return 0;
    printf("t8152: USB %s: timed out at 0x%lx = 0x%x\n", what, addr, read32(addr));
    return -1;
}

/*
 * For a device tree that gives the port controller no driver: iBoot leaves it in power state 7,
 * where it does not detect a plug, so wake it the way usb_init() does on other machines.
 */
static int t8152_hpm_wake(const char *bus, const char *path)
{
    spmi_dev_t *spmi = spmi_init(bus);
    if (!spmi)
        return -1;
    tps6598x_dev_t *tps = tps6598x_init_spmi(path, spmi);
    int ret = tps ? tps6598x_powerup(tps) : -1;
    /* No tps6598x_shutdown(): it would send the controller back to sleep. */
    free(tps);
    spmi_shutdown(spmi);
    if (ret)
        printf("t8152: %s: SSPS 0 failed\n", path);
    return ret;
}

static bool t8152_fdt_enabled(const void *fdt, int node)
{
    const char *status = fdt_getprop(fdt, node, "status", NULL);

    return !status || !strcmp(status, "okay") || !strcmp(status, "ok");
}

/*
 * Whether the device tree gives the port controller a driver: an enabled apple,sn201202x node
 * with the controller's SPMI address, below the enabled bus at the ADT bus's address (two address
 * cells, as every Apple SoC bus has).
 */
static bool t8152_hpm_has_driver(const void *fdt, const char *bus, const char *path)
{
    int trace[8], len;
    u32 adt_len;
    u64 base;
    int hpm = adt_path_offset(adt, path);
    const u32 *addr = hpm < 0 ? NULL : adt_getprop(adt, hpm, "reg", &adt_len);

    if (!fdt || !addr || adt_len < sizeof(*addr) || adt_path_offset_trace(adt, bus, trace) < 0 ||
        adt_get_reg(adt, trace, "reg", 0, &base, NULL))
        return false;

    int node = -1;
    while ((node = fdt_node_offset_by_compatible(fdt, node, "apple,sn201202x")) >= 0) {
        const fdt32_t *reg = fdt_getprop(fdt, node, "reg", &len);
        if (!reg || len < 4 || fdt32_to_cpu(reg[0]) != *addr || !t8152_fdt_enabled(fdt, node))
            continue;
        int parent = fdt_parent_offset(fdt, node);
        if (parent < 0 || !t8152_fdt_enabled(fdt, parent))
            continue;
        reg = fdt_getprop(fdt, parent, "reg", &len);
        if (reg && len >= 8 && (((u64)fdt32_to_cpu(reg[0]) << 32) | fdt32_to_cpu(reg[1])) == base)
            return true;
    }
    return false;
}

#define HPM_RESET_US     3000000
#define HPM_RESET_MIN_US 100000
#define HPM_READ_TRIES   6
#define HPM_CMD_IDLE_MS  100

enum hpm_handoff {
    HPM_FAILED = -1,
    HPM_DONE,  /* nothing more to do */
    HPM_RESET, /* cold reset sent: wait for it with t8152_hpm_reset_wait() */
};

/*
 * A partner the reset would take something from: left attached, with the reason for the log. The
 * boot display can be on any of these ports, over the partner that display_init() takes for it
 * (atc_phy_find_port()), and the reset would end its DisplayPort mode.
 */
static const char *t8152_hpm_partner_kept(u32 status, u32 data_status)
{
    if (!(status & TPS6598X_STATUS_PLUG_PRESENT))
        return NULL;
    if (!(status & TPS6598X_STATUS_PORT_ROLE_SOURCE))
        return "its partner supplies power";
    if ((data_status & TPS6598X_DATA_CONNECTION) && (data_status & TPS6598X_DATA_ROLE_UFP))
        return "its partner is a USB host";
    if (tps6598x_dp_display(data_status))
        return "the boot display may be on it";
    return NULL;
}

struct hpm_state {
    u32 status, data_status;
    u8 power, mode[4];
};

static bool t8152_hpm_read(tps6598x_dev_t *tps, struct hpm_state *s)
{
    memset(s, 0, sizeof(*s));
    if (tps6598x_power_state(tps, &s->power))
        return false;
    /* Outside S0 nothing else decides anything. */
    return s->power || (!tps6598x_read_mode(tps, s->mode) &&
                        !tps6598x_read_status(tps, &s->status, &s->data_status));
}

/*
 * The state as two readings in a row give it. One reading can fail, or catch a partner halfway
 * through attaching, and every answer but "in S0 with a device this port powers" leaves the
 * controller as it is.
 */
static bool t8152_hpm_read_settled(tps6598x_dev_t *tps, struct hpm_state *s)
{
    struct hpm_state prev;
    bool have_prev = false;

    for (int i = 0; i < HPM_READ_TRIES; i++) {
        if (i)
            mdelay(5);
        if (!t8152_hpm_read(tps, s)) {
            have_prev = false;
            continue;
        }
        if (have_prev && !memcmp(&prev, s, sizeof(prev)))
            return true;
        /* With its padding: t8152_hpm_read() clears all of *s, and memcmp() compares all of it. */
        memcpy(&prev, s, sizeof(prev));
        have_prev = true;
    }
    return false;
}

/* No command is running: a cold reset is not written over one. */
static bool t8152_hpm_cmd_idle(tps6598x_dev_t *tps)
{
    u64 deadline = timeout_calculate(HPM_CMD_IDLE_MS * 1000);

    for (;;) {
        int busy = tps6598x_command_busy(tps);
        if (busy <= 0)
            return !busy;
        if (timeout_expired(deadline))
            return false;
        mdelay(5);
    }
}

/*
 * Hand a port controller to a kernel that has a driver for it. iBoot leaves the controller in its
 * boot power state, where the port's partner is not attached and gets no power. The driver keeps
 * that state until the port's USB host is about to run and only then asks for S0, as it records
 * macOS doing: the partner is powered and attaches with a host there to enumerate it.
 *
 * A controller that this boot chain took to S0 (the USB-C display probe, which looks for a monitor
 * on every one of these ports in each stage; the debug port check; an older Stage 1 that woke every
 * USB host's controller) has powered its partner since then, long before any host: on a J873g
 * from about 4.6 s after power-on, with U-Boot's host starting at 18.9 s and the kernel's at 28 s.
 * A device that waits only so long for a host gives up. A split keyboard there (QMK firmware,
 * which gives a host SPLIT_USB_TIMEOUT, 2 s, to configure it) was off the bus when either host
 * started and stayed off it until its power was cycled, and the kernel's driver records a
 * monitor's USB3 hub that came back late or, on some boots, not at all. A cold reset puts the
 * controller back in its boot power state, which takes the partner's power away, so the partner
 * starts again under a running host.
 *
 * Left as they are: a controller already in its boot power state; one that is not running its
 * application firmware in the plain mode (a debug mode belongs to whoever set it); and one whose
 * partner supplies this machine's power, is a USB host (the debug link), or is a monitor the boot
 * display may be on.
 */
static enum hpm_handoff t8152_hpm_to_boot_state(const char *bus, const char *path)
{
    enum hpm_handoff ret = HPM_FAILED;
    struct hpm_state s;
    const char *kept;

    spmi_dev_t *spmi = spmi_init(bus);
    if (!spmi)
        return HPM_FAILED;
    tps6598x_dev_t *tps = tps6598x_init_spmi(path, spmi);
    if (!tps || !t8152_hpm_read_settled(tps, &s)) {
        printf("t8152: %s: state unreadable or changing, left as it is\n", path);
    } else if (s.power) {
        printf("t8152: %s: in boot power state %u for the kernel\n", path, s.power);
        ret = HPM_DONE;
    } else if (memcmp(s.mode, "APP ", sizeof(s.mode))) {
        printf("t8152: %s: in mode %.4s, left in S0\n", path, (const char *)s.mode);
        ret = HPM_DONE;
    } else if ((kept = t8152_hpm_partner_kept(s.status, s.data_status))) {
        printf("t8152: %s: %s (status 0x%x, data status 0x%x), left in S0\n", path, kept, s.status,
               s.data_status);
        ret = HPM_DONE;
    } else if (!t8152_hpm_cmd_idle(tps)) {
        printf("t8152: %s: a command is still running, left in S0\n", path);
    } else if (tps6598x_cold_reset(tps)) {
        printf("t8152: %s: cold reset failed\n", path);
    } else {
        ret = HPM_RESET;
    }
    /* A controller left as it is gets the SPMI sleep that iBoot hands it over in. One that is
     * resetting gets no SPMI command while it starts (tps6598x_shutdown() frees it only). */
    if (tps)
        tps6598x_shutdown(tps);
    spmi_shutdown(spmi);
    return ret;
}

/* After a cold reset: the application firmware runs again, in a power state other than S0. */
static int t8152_hpm_reset_wait(const char *bus, const char *path, u64 deadline)
{
    for (;;) {
        u8 state = 0;
        spmi_dev_t *spmi = spmi_init(bus);
        tps6598x_dev_t *tps = spmi ? tps6598x_init_spmi(path, spmi) : NULL;
        bool done =
            tps && !tps6598x_wait_app(tps, 0) && !tps6598x_power_state(tps, &state) && state;

        /* No tps6598x_shutdown(): a controller that has just started is not sent to SPMI sleep;
         * the kernel's driver wakes it on the bus either way. */
        free(tps);
        if (spmi)
            spmi_shutdown(spmi);
        if (done) {
            printf("t8152: %s: cold reset, in boot power state %u for the kernel\n", path, state);
            return 0;
        }
        if (timeout_expired(deadline)) {
            printf("t8152: %s: not back in its boot power state after a cold reset\n", path);
            return -1;
        }
        mdelay(20);
    }
}

static int t8152_usb_power(const struct t8152_usb *u)
{
    u32 aon = read32(u->aon), psd = read32(u->bank + 0x80), gate = read32(u->gate);

    /*
     * A USB-C display on ATC3 may already have powered ATC3_USB_AON (0x3ff)
     * during display_init(); accept either cold (0x300) or already-on AON,
     * while still requiring PSD and gate to be cold.
     */
    if ((aon != 768 && aon != 1023) || (psd & 7) != 6 || gate != 768) {
        printf("t8152: USB power state 0x%x 0x%x 0x%x is not iBoot's, not touching it\n", aon, psd,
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

static int t8152_usb_phy_host(const struct t8152_usb *u)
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
        printf("t8152: USB: no UTMI clock events, PHY did not start\n");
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

static bool t8152_usb_is_up(const struct t8152_usb *u)
{
    return read32(u->aon) == 1023 && !(read32(u->bank + 0x80) & 7) && read32(u->gate) == 1023 &&
           (read32(u->dwc + 0xc110) & 0x3000) == 0x1000;
}

static int t8152_usb_prep_one(const struct t8152_usb *u)
{
    if (t8152_usb_is_up(u)) {
        printf("t8152: usb-drd%u already in host mode\n", u->id);
        return 0;
    }
    if (t8152_usb_power(u) || t8152_usb_phy_host(u)) {
        printf("t8152: usb-drd%u setup failed\n", u->id);
        return -1;
    }
    int hub = u->hub ? adt_path_offset(adt, u->hub) : -1;
    if (hub >= 0) {
        struct adt_gpio_pin rst;
        int found = adt_gpio_function_pin(adt, hub, "function-usb3hub_rst", &rst);
        if (found < 0) {
            printf("t8152: usb-drd%u: hub reset pin not usable\n", u->id);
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
    printf("t8152: usb-drd%u in host mode\n", u->id);
    return 0;
}

int t8152_usb_prep(void)
{
    int ret = 0;

    for (size_t i = 0; i < ARRAY_SIZE(t8152_usb); i++)
        if (t8152_usb_described(&t8152_usb[i]) && t8152_usb_prep_one(&t8152_usb[i]))
            ret = -1;
    return ret;
}

/* What t8152_usb_reset_early() did with the controllers of usb-drd0 and t8152_usb[]. */
static struct {
    bool done;  /* nothing more to do */
    bool reset; /* cold reset sent, to be waited for */
    u64 deadline;
} early_handoff[1 + ARRAY_SIZE(t8152_usb)];

void t8152_usb_reset_early(const void *fdt)
{
    char bus[32], path[48];

    for (size_t i = 0; i < ARRAY_SIZE(early_handoff); i++) {
        const struct t8152_usb *u = i ? &t8152_usb[i - 1] : &t8152_usb0;

        if (!t8152_usb_described(u) || !t8152_hpm_find(u, bus, sizeof(bus), path, sizeof(path)) ||
            !t8152_hpm_has_driver(fdt, bus, path))
            continue;
        enum hpm_handoff state = t8152_hpm_to_boot_state(bus, path);
        early_handoff[i].done = state == HPM_DONE;
        early_handoff[i].reset = state == HPM_RESET;
        early_handoff[i].deadline = timeout_calculate(HPM_RESET_US);
    }
}

/* Its result for port i, once a reset is over: 0 or -1. 1 if there is none, or it was asked for. */
static int t8152_early_handoff_end(size_t i, const char *bus, const char *path)
{
    int ret = early_handoff[i].done ? 0 : 1;

    if (early_handoff[i].reset) {
        /* However long the steps between took, a failed read must not be the last. */
        u64 min = timeout_calculate(HPM_RESET_MIN_US);
        ret = t8152_hpm_reset_wait(bus, path, max(early_handoff[i].deadline, min));
    }
    early_handoff[i].done = early_handoff[i].reset = false;
    return ret;
}

void t8152_usb_reset_early_wait(void)
{
    char bus[32], path[48];

    for (size_t i = 0; i < ARRAY_SIZE(early_handoff); i++)
        if ((early_handoff[i].done || early_handoff[i].reset) &&
            t8152_hpm_find(i ? &t8152_usb[i - 1] : &t8152_usb0, bus, sizeof(bus), path,
                           sizeof(path)))
            t8152_early_handoff_end(i, bus, path);
}

/*
 * On the way to the kernel, with its device tree: bring up usb-drd0, then hand over the USB
 * hosts' port controllers. A device tree with a driver for a controller gets it in its boot
 * power state (t8152_hpm_to_boot_state()); one without gets it awake in S0, as before.
 */
int t8152_usb_handoff(const void *fdt)
{
    const struct t8152_usb *ports[1 + ARRAY_SIZE(t8152_usb)] = {&t8152_usb0};
    char bus[ARRAY_SIZE(ports)][32], path[ARRAY_SIZE(ports)][48];
    bool reset[ARRAY_SIZE(ports)] = {false};
    int ret = 0;

    if (t8152_usb_described(&t8152_usb0))
        ret = t8152_usb_prep_one(&t8152_usb0);
    for (size_t i = 0; i < ARRAY_SIZE(t8152_usb); i++)
        ports[1 + i] = &t8152_usb[i];

    for (size_t i = 0; i < ARRAY_SIZE(ports); i++) {
        if (!t8152_usb_described(ports[i]) ||
            !t8152_hpm_find(ports[i], bus[i], sizeof(bus[i]), path[i], sizeof(path[i])))
            continue;
        int early = t8152_early_handoff_end(i, bus[i], path[i]);
        if (early < 0)
            ret = -1;
        if (!t8152_hpm_has_driver(fdt, bus[i], path[i])) {
            if (!t8152_usb_is_up(ports[i]))
                printf("t8152: %s: no driver in the device tree, host not up: left as it is\n",
                       path[i]);
            else if (t8152_hpm_wake(bus[i], path[i]))
                ret = -1;
            else
                printf("t8152: %s: no driver in the device tree, woken to S0\n", path[i]);
            continue;
        }
        if (early <= 0)
            continue;
        enum hpm_handoff state = t8152_hpm_to_boot_state(bus[i], path[i]);
        if (state == HPM_FAILED)
            ret = -1;
        reset[i] = state == HPM_RESET;
    }
    /* The resets run side by side; one wait covers them. */
    u64 deadline = timeout_calculate(HPM_RESET_US);
    for (size_t i = 0; i < ARRAY_SIZE(ports); i++)
        if (reset[i] && t8152_hpm_reset_wait(bus[i], path[i], deadline))
            ret = -1;
    return ret;
}

/*
 * D4 (the Windows carrier's hv_usb.c): the fixed J804 bases of usb-drd1 (port 1) or usb-drd3
 * (port 3) and whether t8152_usb_prep() left that port in host mode.  Read only; usb-drd0, the
 * proxy's port, is not in t8152_usb[] and is refused.
 */
int t8152_usb_port_state(int port, struct t8152_usb_port *out)
{
    if (chip_id != T8152 || (port != 1 && port != 3) || !out)
        return -1;
    const struct t8152_usb *u = NULL;
    for (size_t i = 0; i < ARRAY_SIZE(t8152_usb); i++) {
        if (t8152_usb[i].id == (u32)port && t8152_usb_described(&t8152_usb[i])) {
            u = &t8152_usb[i];
            break;
        }
    }
    if (!u)
        return -1;
    out->dwc = u->dwc;
    out->evt = u->evt;
    out->dart0 = u->dart0;
    out->dart1 = u->dart1;
    out->name = (port == 1) ? "usb-drd1" : "usb-drd3";
    out->up = t8152_usb_is_up(u);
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
static int t8152_apcie_described(u64 *rc, u64 *phy, u64 *phyphy, u32 *lane_cfg)
{
    int path[8];
    u64 size;

    int node = adt_path_offset_trace(adt, "/arm-io/apcie", path);
    if (node < 0 || adt_get_reg(adt, path, "reg", 1, rc, &size) < 0 ||
        adt_get_reg(adt, path, "reg", 2, phy, &size) < 0 ||
        adt_get_reg(adt, path, "reg", 3, phyphy, &size) < 0 ||
        ADT_GETPROP(adt, node, "lane-cfg", lane_cfg) < 0) {
        printf("t8152: apcie: ADT node incomplete\n");
        return -1;
    }
    if (*rc != 0x38c000000 || *phy != 0x38f000000 || *phyphy != 0x38f020000) {
        printf("t8152: apcie: unexpected layout\n");
        return -1;
    }
    return 0;
}

/* A port's DART tunables, where the ADT has that port's DART. */
static int t8152_apcie_dart_tunables(const char *dart)
{
    if (adt_path_offset(adt, dart) < 0)
        return 0;
    return tunables_apply_local(dart, "dart-tunables-instance-0", 0);
}

int t8152_pcie_prep(void)
{
    u64 rc, phy, phyphy;
    u32 lane_cfg;

    if (t8152_apcie_described(&rc, &phy, &phyphy, &lane_cfg))
        return -1;
    if (!(read32(rc + 0x50) & 1)) {
        printf("t8152: apcie: root complex not enabled by iBoot, not touching it\n");
        return -1;
    }
    if (read32(rc + 4) == lane_cfg && !(read32(phyphy + 4) & 0x20)) {
        printf("t8152: apcie: PHY already up, lane-cfg 0x%x\n", lane_cfg);
        return 0;
    }

    if (tunables_apply_local("/arm-io/apcie", "apcie-phy-tunables", 2) < 0) {
        printf("t8152: apcie: PHY tunables failed\n");
        return -1;
    }
    if (read32(phyphy + 4) & 0x20) {
        set32(phyphy + 4, 0x10);
        if (poll32(phyphy + 8, 0x10, 0x10, POLL_US)) {
            printf("t8152: apcie: AUS5 PHY did not report ready\n");
            return -1;
        }
        clear32(phyphy + 4, 0x20);
        set32(phyphy, 0x200000);
    }
    set32(phy + 0x4000, 1);
    write32(rc + 4, lane_cfg);

    if (t8152_apcie_dart_tunables("/arm-io/dart-apcie0") < 0 ||
        t8152_apcie_dart_tunables("/arm-io/dart-apcie2") < 0) {
        printf("t8152: apcie: DART tunables failed\n");
        return -1;
    }
    printf("t8152: apcie: PHY up, lane-cfg 0x%x\n", lane_cfg);
    return 0;
}

/*
 * The SMC holds the N1 (Wi-Fi/Bluetooth on apcie port 0) in reset: ADT
 * pci-bridge0 function-reset = pKW8('pcIO', 0x800000, 0x130000). Write
 * level 0, then 1; without it the port 0 link stays in detect. Only on the
 * apcie this file brings up; the reset itself is whatever the ADT names.
 */
int t8152_n1_power(void)
{
    u64 rc, phy, phyphy;
    u32 lane_cfg;

    if (t8152_apcie_described(&rc, &phy, &phyphy, &lane_cfg))
        return -1;

    int ret = smc_adt_function_reset("/arm-io/apcie/pci-bridge0", 10);
    if (ret > 0)
        printf("t8152: N1: no SMC function-reset in the ADT\n");
    return ret ? -1 : 0;
}

/*
 * Power the PCIe SD card reader on T8152 boards whose ADT describes an SMC
 * function-sd_pwr_en gate (e.g. J804). Boards without one are left alone.
 */
int t8152_sdreader_power(void)
{
    static const char *const paths[] = {
        "/pcie-sdreader-helper",
        "/arm-io/apcie/pci-bridge2/pcie-sdreader",
    };
    struct smc_adt_function fn;
    const char *found = NULL;

    for (size_t i = 0; i < ARRAY_SIZE(paths); i++) {
        int ret = smc_adt_function_get(paths[i], "function-sd_pwr_en", &fn);
        if (ret < 0)
            return -1;
        if (ret == 0) {
            found = paths[i];
            break;
        }
    }
    if (!found)
        return 0;

    smc_dev_t *smc = smc_init();
    if (!smc)
        return -1;
    int ret = smc_adt_function_write(smc, &fn, 1);
    mdelay(10);
    smc_shutdown(smc);
    printf("t8152: SD reader: %s function-sd_pwr_en %c%c%c%c enabled: %d\n", found, fn.key >> 24,
           fn.key >> 16, fn.key >> 8, fn.key, ret);
    return ret ? -1 : 0;
}
