# SPDX-License-Identifier: MIT
"""USB 3 setup of the J416s lower-left port (atc-phy1) before Mu starts.

Mu's AtcPhyFinishDeferredUsb3Switch() completes a USB 3 handoff only when the
loader has powered the ATC PHY, applied the ADT's tunables, routed the lanes to
USB 3 and released PHY_RESET_N, with the PIPE mux still on the dummy PHY. macOS
leaves the PHY like that across a warm start; after a cold start nothing does,
and the port stays on USB 2.

The order follows atcphy_configure() of Linux's drivers/phy/apple/atc.c
(GPL-2.0 OR BSD-2-Clause, Copyright The Asahi Linux Contributors). The USB 2 PHY
is not touched here and the PIPE mux is only read.
"""
import struct
import time

# Explicit only: the generic passthrough policy must not program this PHY.
J416S_XHC1 = "j416s-xhc1-v1"
XHC1 = 0xb02280000
XHC1_ALIAS = 0x60000000
XHC1_SIZE = 0x10000
PORT = 1
CORE = 0xb03000000
AXI2AF = 0xb00000000
AXI2AF_SIZE = 0x4000
CORE_REG = 3  # reg index of the PHY core in /arm-io/atc-phyN
CORE_REG_SIZE = 0x4000
PIPE = 0xb02a84000
PIPE_REG = 3  # reg index of the PIPE handler in /arm-io/usb-drdN, as in src/usb.c and Mu
PIPE_MUX_CTRL = 0x0c
PIPE_MUX_DUMMY = 0x22

CFG0 = 0x08
LANE_MODE = 0x48
CROSSBAR = 0x4c
SLEEP_CTRL = 0x1b0
AUSPLL_FSM_CTRL = 0x1014
AUSPLL_APB_CMD_OVERRIDE = 0x2000
CIO3PLL_CLK_CTRL = 0x2a00
POWER_CTRL = 0x20000
POWER_STAT = 0x20004
MISC = 0x20008

SLEEP_SMALL, SLEEP_BIG, CLAMP_EN, APB_RESET_N, PHY_RESET_N = (1 << i for i in range(5))
MISC_RESET_N, MISC_LANE_SWAP = 1 << 0, 1 << 2

LANE_USB3, LANE_DP = 1, 2
XBAR_USB3_DP, XBAR_USB3_DP_SWAPPED = 0x10, 0x11
XBAR_DP_SINGLE_PMA = 0xfff << 5
XBAR_DP_SINGLE_PMA_UNK008 = 0x008 << 5
XBAR_DP_BOTH_PMA = 1 << 17

RX_TOP_PMAFSM = (0x9010, 0x10010)
PMAFSM_PCS_OV, PMAFSM_PCS_REQ = 1 << 0, 1 << 9

# kboot_atc.c, atc_tunables: ADT property, offset in the core window.
COMMON = (
    ("tunable_ATC_FABRIC", 0x45000),
    ("tunable_USB_ACIOPHY_TOP", 0x0),
    ("tunable_AUS_CMN_SHM", 0xa00),
    ("tunable_AUS_CMN_TOP", 0x800),
    ("tunable_AUSPLL_CORE", 0x2200),
    ("tunable_AUSPLL_TOP", 0x2000),
    ("tunable_CIO3PLL_CORE", 0x2a00),
    ("tunable_CIO3PLL_TOP", 0x2800),
)
LANE_USB = (
    (("tunable_USB_LN0_AUSPMA_TX_TOP", 0xc000), ("tunable_USB_LN0_AUSPMA_RX_TOP", 0x9000),
     ("tunable_USB_LN0_AUSPMA_RX_SHM", 0xb000), ("tunable_USB_LN0_AUSPMA_RX_EQ", 0xa000)),
    (("tunable_USB_LN1_AUSPMA_TX_TOP", 0x13000), ("tunable_USB_LN1_AUSPMA_RX_TOP", 0x10000),
     ("tunable_USB_LN1_AUSPMA_RX_SHM", 0x12000), ("tunable_USB_LN1_AUSPMA_RX_EQ", 0x11000)),
)
LANE_DPTX = (("tunable_DP_LN0_AUSPMA_TX_TOP", 0xc000), ("tunable_DP_LN1_AUSPMA_TX_TOP", 0x13000))


class Usb3SetupError(Exception):
    pass


def _phy_windows(phy):
    """Match translated ADT ranges, not a presumed AXI2AF index."""
    regs = phy.getprop("reg") or []  # an empty property decodes to None
    if len(regs) <= CORE_REG:
        raise Usb3SetupError("missing PHY core")
    # The ADT splits the core into many windows; J416s has 0x4000 in this one.
    core, span = phy.get_reg(CORE_REG)
    if core != CORE or span < CORE_REG_SIZE:
        raise Usb3SetupError("unexpected PHY core window")
    for i in range(len(regs)):
        addr, span = phy.get_reg(i)
        if addr == AXI2AF and span >= AXI2AF_SIZE:
            return core, addr
    raise Usb3SetupError("missing or short PHY AXI2AF window")


def _pipe_handler(drd):
    if len(drd.getprop("reg") or []) <= PIPE_REG:
        raise Usb3SetupError("missing PIPE handler")
    pipe, span = drd.get_reg(PIPE_REG)
    if pipe != PIPE or span < PIPE_MUX_CTRL + 4:
        raise Usb3SetupError(f"unexpected PIPE handler window {pipe:#x}/{span:#x}")
    return pipe


def validate_j416s_xhc1(adt, iodev):
    """Check Mu's static resources during read-only launcher preflight."""
    from .proxy import IODEV
    chosen = adt["/chosen"]
    if (adt.model != "Mac14,10" or chosen.chip_id != 0x6020 or
            getattr(chosen, "board_id", None) != 0x06 or iodev != IODEV.USB0):
        raise ValueError("J416s XHC1 requires T6020 Mac14,10 board 0x06 with the proxy on USB0")
    for name, index, base, size in (
            ("usb-drd1", 0, XHC1, XHC1_SIZE),
            ("dart-usb1", 0, 0xb02f00000, 0x4000),
            ("dart-usb1", 1, 0xb02f80000, 0x4000),
            ("atc-phy1", 0, 0xb02a90000, 0x4000)):
        path = "/arm-io/" + name
        if path not in adt or len(adt[path].getprop("reg") or []) <= index:
            raise ValueError(f"J416s XHC1 missing {name} reg[{index}]")
        addr, span = adt[path].get_reg(index)
        if addr != base or span < size:
            raise ValueError(f"J416s XHC1 unexpected {name} reg[{index}]")
    try:
        _phy_windows(adt["/arm-io/atc-phy1"])
    except Usb3SetupError as exc:
        raise ValueError(f"J416s XHC1 {exc}") from exc
    interrupts = adt["/arm-io/usb-drd1"].getprop("interrupts", [])
    if not interrupts or interrupts[0] != 1274:
        raise ValueError("J416s XHC1 requires AIC 1274")


def power_j416s_xhc1(p):
    """Mu needs these domains for USB 2 as well, so there is no fallback without them."""
    # Same order as src/usb.c. PMGR's negative error return is decoded as an
    # unsigned proxy result.
    for path in ("/arm-io/atc-phy1", "/arm-io/dart-usb1", "/arm-io/usb-drd1"):
        if p.pmgr_adt_power_enable(path) != 0:
            raise RuntimeError(f"J416s XHC1: no power for {path}")


def prepare_j416s_usb_handoff(hv):
    """The J41x XHC1 resource is a low IPA, GSIV 37 aliases AIC 1274."""
    from .hv.types import TraceMode
    from .utils import irange
    power_j416s_xhc1(hv.u.proxy)
    hv.map_hw(XHC1_ALIAS, XHC1, XHC1_SIZE)
    hv.add_tracer(irange(XHC1_ALIAS, XHC1_SIZE), "J416s XHC1", TraceMode.RESERVED)
    print(f"J416s USB 3: {prepare_j416s_usb3(hv.u)}", flush=True)


def tunable(node, name, span):
    """(offset, mask, value) triples of a compact ATC tunable."""
    raw = node._properties.get(name)
    if raw is None:
        raise Usb3SetupError(f"ADT has no {name}")
    # The ADT parser turns 4, 8 and some 16 byte values into other types.
    if not isinstance(raw, bytes):
        raise Usb3SetupError(f"{name} is not a table: {raw!r}")
    if not raw or len(raw) % 12:
        raise Usb3SetupError(f"{name} has {len(raw)} bytes")
    out = []
    for word, mask, value in struct.iter_unpack("<III", raw):
        if word >> 24 != 32 or word & 3 or (word & 0xffffff) >= span:
            raise Usb3SetupError(f"{name} has a bad entry {word:#x}")
        out.append((word & 0xffffff, mask, value))
    return out


def collect(node, swapped):
    """Everything the ADT has to provide, read before the first register write."""
    usb, dp = (1, 0) if swapped else (0, 1)
    core = []
    for tables, span in ((COMMON, 0x4000), ((*LANE_USB[usb], LANE_DPTX[dp]), 0x1000)):
        for name, offset in tables:
            core.extend((offset + reg, mask, value) for reg, mask, value in tunable(node, name, span))
    return tunable(node, "tunable_ATC0AXI2AF", AXI2AF_SIZE), core


def wait_stat(p, core, bit, *, awake=True):
    end = time.monotonic() + 0.2
    while bool((stat := p.read32(core + POWER_STAT)) & bit) != awake:
        if time.monotonic() > end:
            action = "wake up" if awake else "power down"
            raise Usb3SetupError(f"PHY did not {action} (stat {stat:#x})")


def power_off(p, core):
    p.clear32(core + POWER_CTRL, PHY_RESET_N)
    p.set32(core + POWER_CTRL, CLAMP_EN)
    p.clear32(core + MISC, MISC_RESET_N | MISC_LANE_SWAP)
    p.clear32(core + POWER_CTRL, APB_RESET_N)
    p.clear32(core + POWER_CTRL, SLEEP_BIG)
    wait_stat(p, core, SLEEP_BIG, awake=False)
    p.clear32(core + POWER_CTRL, SLEEP_SMALL)
    wait_stat(p, core, SLEEP_SMALL, awake=False)


def setup_usb3(p, core, axi2af, axi_tunables, core_tunables, swapped):
    """atcphy_configure() for USB 3, up to the PIPE switch that Mu does."""
    p.set32(core + MISC, MISC_RESET_N)
    p.set32(core + POWER_CTRL, SLEEP_SMALL)
    wait_stat(p, core, SLEEP_SMALL)
    p.set32(core + POWER_CTRL, SLEEP_BIG)
    wait_stat(p, core, SLEEP_BIG)
    p.clear32(core + POWER_CTRL, CLAMP_EN)
    p.set32(core + POWER_CTRL, APB_RESET_N)

    for reg, mask, value in axi_tunables:
        p.mask32(axi2af + reg, mask, value)
    for reg, mask, value in core_tunables:
        p.mask32(core + reg, mask, value)

    p.set32(core + AUSPLL_FSM_CTRL, 0x1fe000)
    p.set32(core + AUSPLL_APB_CMD_OVERRIDE, 1 << 28)
    for bit in (3, 1, 5):  # common small, big, clamp
        p.set32(core + CFG0, 1 << bit)
    for shift in (6, 2, 10):  # TX small, big, clamp
        p.set32(core + SLEEP_CTRL, 3 << shift)
    for shift in (12, 8, 16):  # RX big before small, then clamp (atcphy_power_on)
        p.set32(core + CFG0, 3 << shift)

    p.set32(core + CIO3PLL_CLK_CTRL, 1 << 1)
    p.set32(core + CIO3PLL_CLK_CTRL, 1 << 5)

    # USB 3 on one lane pair, "DP" on the other: USB 3 on both does not work.
    lane0, lane1 = (LANE_DP, LANE_USB3) if swapped else (LANE_USB3, LANE_DP)
    p.mask32(core + LANE_MODE, 0xfff, lane0 | lane0 << 3 | lane1 << 6 | lane1 << 9)
    p.mask32(core + CROSSBAR, 0x1f, XBAR_USB3_DP_SWAPPED if swapped else XBAR_USB3_DP)
    if swapped:
        p.set32(core + MISC, MISC_LANE_SWAP)
    else:
        p.clear32(core + MISC, MISC_LANE_SWAP)
    p.mask32(core + CROSSBAR, XBAR_DP_SINGLE_PMA, XBAR_DP_SINGLE_PMA_UNK008)
    p.clear32(core + CROSSBAR, XBAR_DP_BOTH_PMA)
    for mode, reg in zip((lane0, lane1), RX_TOP_PMAFSM):
        fsm = core + reg
        if mode == LANE_DP:
            p.set32(fsm, PMAFSM_PCS_OV)
            p.clear32(fsm, PMAFSM_PCS_REQ)
        else:
            p.clear32(fsm, PMAFSM_PCS_OV)

    p.set32(core + POWER_CTRL, PHY_RESET_N)


def plug_status(u):
    """STATUS of the port's USB-C controller: bit 0 plug present, bit 4 upside down."""
    from .hw.i2c import I2C
    bus = "/arm-io/i2c0"
    try:
        hpm = u.adt[f"{bus}/hpmBusManager/hpm{PORT}"]
        addr = hpm.getprop("hpm-iic-addr")
    except KeyError as exc:
        raise Usb3SetupError("no USB-C controller or address") from exc
    if addr != 0x3f:
        raise Usb3SetupError(f"unexpected USB-C controller address {addr!r}")
    # PMGR does not count users and Aura's own USB-C code shares this bus, so
    # it stays on, as after i2c_shutdown() in src/i2c.c.
    if u.proxy.pmgr_adt_power_enable(bus) != 0:
        raise Usb3SetupError("no power for i2c0")
    try:
        i2c = I2C(u, bus)
        # read_reg() sets its own clock and leaves the controller off. Aura's
        # C driver, which uses this bus too, relies on the value from iBoot.
        ctl = i2c.regs.CTL.val
        try:
            data = bytes(i2c.read_reg(addr, 0x1a, 5))
        finally:
            i2c.regs.CTL.val = ctl
    except Exception as exc:  # I2C._fifo_read raises plain Exception on timeout.
        raise Usb3SetupError(f"USB-C status read failed: {exc}") from exc
    # The first byte is the register's length, at most 64. A floating bus reads 0xff.
    if len(data) != 5 or not 4 <= data[0] <= 64:
        raise Usb3SetupError(f"bad plug status {data.hex()}")
    return struct.unpack("<I", data[1:5])[0]


def prepare_j416s_usb3(u):
    """Returns a one-line result. The port keeps USB 2 whenever this does not work out.
    The caller has powered the port with power_j416s_xhc1()."""
    p = u.proxy
    phy = u.adt[f"/arm-io/atc-phy{PORT}"]
    try:
        core, axi2af = _phy_windows(phy)
        pipe = _pipe_handler(u.adt[f"/arm-io/usb-drd{PORT}"])
        status = plug_status(u)
        if not status & 1:
            return "nothing plugged in, port left on USB 2"
        swapped = bool(status & 1 << 4)
        axi_tunables, core_tunables = collect(phy, swapped)
        # The PHY must not lose its clocks under a PIPE that still uses them.
        # Mu also refuses the switch from any other mux state.
        mux = p.read32(pipe + PIPE_MUX_CTRL)
        if mux != PIPE_MUX_DUMMY:
            raise Usb3SetupError(f"PIPE mux {mux:#x} is not on the dummy PHY")
        # A previous boot may have left the PHY live or partially awake.
        if (p.read32(core + POWER_CTRL) & (PHY_RESET_N | APB_RESET_N | SLEEP_BIG | SLEEP_SMALL)
                or p.read32(core + POWER_STAT) & (SLEEP_BIG | SLEEP_SMALL)):
            power_off(p, core)
    except Usb3SetupError as e:
        return f"not set up ({e}), port left on USB 2"
    try:
        setup_usb3(p, core, axi2af, axi_tunables, core_tunables, swapped)
    except Usb3SetupError as e:
        try:
            power_off(p, core)
        except Usb3SetupError as shutdown:
            return f"failed ({e}; {shutdown}), port left on USB 2"
        return f"failed ({e}), PHY off, port left on USB 2"
    return (f"PHY ready, plug {'swapped' if swapped else 'normal'}, "
            f"power {p.read32(core + POWER_CTRL):#x} crossbar {p.read32(core + CROSSBAR):#x} "
            f"lanes {p.read32(core + LANE_MODE):#x}")
