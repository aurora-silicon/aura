# SPDX-License-Identifier: MIT
"""T6000/T6001 (J314s/J316s/J314c/J316c) apcie port bring-up and NWH2 v2 wireless DART handoff."""
import os
import struct
import time
import zlib

from .windows import require

_T6000_PCIE_PROFILES = ("j314s-v1", "j316s-v1", "j314c-v1", "j316c-v1")

J316S_DART0 = 0x581008000
J316S_ECAM = 0x590000000
J316S_RC = 0x580000000
J316S_PORTS = ((0, 0x581000000, 4),)
J316S_BAR_WINDOW = (0x5a0000000, 0x600000000)
J316S_XHCI = 0xf02280000
J316S_XHCI_ALIAS = 0x60000000
J316S_XHCI_SIZE = 0x10000
S2_MEMATTR_DEVICE_NGNRE = 0b0001 << 2


def prepare_j316s_pcie_power(hv):
    """Power the BCM4387 (gP0d) and GL9755 (gP1a) rails through SMC before hv.init()."""
    if getattr(hv, "windows_pcie", "disabled") not in _T6000_PCIE_PROFILES:
        return None
    from .fw.smc import SMCClient
    p, u = hv.p, hv.u
    p.get_exc_count()
    smc = SMCClient(u, u.adt["/arm-io/smc"].get_reg(0)[0])
    smc.start()
    try:
        smc.start_ep(0x20)
        for key in ("gP0d", "gP1a"):
            smc.smcep.write(key, struct.pack("<I", 0x01000001))
    finally:
        smc.stop()
    time.sleep(0.15)
    return True


def prepare_j316s_pcie_handoff(hv):
    """Train apcie ports 0/1 after hv.init()'s pcie_shutdown(), program RID2SID/MSI and SID 1."""
    pcie_profile = getattr(hv, "windows_pcie", "disabled")
    if pcie_profile not in _T6000_PCIE_PROFILES:
        return None
    p, u = hv.p, hv.u
    adt, ba = u.adt, u.ba
    p.get_exc_count()
    gpio0 = adt["/arm-io/gpio0"].get_reg(0)[0]
    require(adt["/arm-io/dart-apcie0"].get_reg(0)[0] == J316S_DART0, "unexpected dart-apcie0 base")
    require(p.pcie_init() == 0, f"p.pcie_init() failed for {pcie_profile} apcie")

    def gpio_out(pin, level):
        addr = gpio0 + 4 * pin
        p.write32(addr, (p.read32(addr) & ~0xF) | (1 << 1) | (1 if level else 0))

    def poll(addr, mask, want, tries=200, delay=0.001):
        for _ in range(tries):
            if (p.read32(addr) & mask) == want:
                return True
            time.sleep(delay)
        return False

    p.set32(J316S_RC + 0x24, 1)
    require(poll(J316S_RC + 0x28, 0x10, 0x10), "apcie PHYIF refclk did not come up")
    ports = {}
    for idx, pbase, pin in J316S_PORTS:
        lane_cfg = J316S_RC + 0x84000 + 0x4000 * idx
        lane_ctl = lane_cfg + 4
        p.set32(pbase + 0x800, 1)
        gpio_out(pin, False)
        p.set32(lane_ctl, 1 << 15)
        p.set32(lane_cfg, 1 << 0)
        require(poll(lane_cfg, 1 << 2, 1 << 2), f"port {idx} REFCLK0 ack")
        p.set32(lane_cfg, 1 << 1)
        require(poll(lane_cfg, 1 << 3, 1 << 3), f"port {idx} REFCLK1 ack")
        p.clear32(lane_ctl, 1 << 15)
        p.set32(lane_cfg, (1 << 9) | (1 << 10))
        p.set32(pbase + 0x810, 1)
        time.sleep(0.001)
        p.set32(pbase + 0x814, 1)
        gpio_out(pin, True)
        time.sleep(0.11)
        require(poll(pbase + 0x804, 1, 1, 100, 0.005), f"port {idx} not ready")
        p.clear32(pbase + 0x810, 1 << 8)
        p.clear32(pbase + 0x800, 1 << 8)
        require(poll(pbase + 0x208, 4, 0, 100, 0.005), f"port {idx} link busy")
        p.write32(pbase + 0x80, 1)
        up = poll(pbase + 0x208, 1, 1, 100, 0.01)
        eps = []
        if up:
            rc = J316S_ECAM + (idx << 15)
            sec = idx + 1
            p.write32(rc + 0x18, (p.read32(rc + 0x18) & 0xff000000) | (sec << 16) | (sec << 8))
            for fn in range(2):
                v = p.read32(J316S_ECAM + (sec << 20) + (fn << 12))
                if v != 0xffffffff:
                    eps.append({"bdf": f"{sec:02x}:00.{fn}", "id": hex(v)})
        ports[f"port{idx}"] = {"link_up": up, "endpoints": eps}
        # MSI: doorbell 0xfffff000, 32 shared vectors from MSIBASE 0.
        p.write32(pbase + 0x168, 0xfffff000)
        p.write32(pbase + 0x128, 0)
        p.write32(pbase + 0x124, (5 << 4) | 1)
        p.write32(pbase + 0x104, 0xffffffff)
        p.write32(pbase + 0x100, 0xffffffff)
        ports[f"port{idx}"]["intmsk"] = hex(p.read32(pbase + 0x104))
        ports[f"port{idx}"]["intstat"] = hex(p.read32(pbase + 0x100))

    require(ports["port0"]["link_up"], f"BCM4387 link did not train: {ports}")
    ep0 = p.read32(J316S_ECAM + (1 << 20))
    require(ep0 == 0x443314e4, f"unexpected port 0 endpoint {ep0:#x}")

    # Port 0 RID2SID: 01:00.0 and 01:00.1 -> SID 1 (Asahi t600x iommu-map).
    p.write32(0x581000000 + 0x828, 0x80010100)
    p.write32(0x581000000 + 0x82c, 0x80010101)
    require(p.read32(0x581000000 + 0x828) == 0x80010100, "port 0 RID2SID readback")

    phys_top = (ba.phys_base & ~0xffffffff) + ba.mem_size_actual
    guest_top = ba.phys_base + ba.mem_size
    rsv_size = 0x10000
    rsv_base = (phys_top - rsv_size) & ~0x3fff
    require(rsv_base >= guest_top + 0x4000, "wireless reservation overlaps the guest window")
    pmap = getattr(adt["/defaults"], "pmap_io_ranges", None)
    require(pmap is not None, "/defaults pmap-io-ranges missing")
    for entry in pmap:
        require(not (rsv_base < entry.addr + entry.size and entry.addr < rsv_base + rsv_size),
                f"wireless reservation overlaps pmap-io-range {entry.addr:#x}+{entry.size:#x}")

    def pte(pa):
        return (0xfff << 40) | (((pa >> 14) & 0x3fffffff) << 10) | 1

    l1_phys, msi_l2_phys, desc_phys = rsv_base, rsv_base + 0x4000, rsv_base + 0xc000
    l1 = bytearray(0x4000)
    msi_l2 = bytearray(0x4000)
    struct.pack_into("<Q", l1, 127 * 8, pte(msi_l2_phys))
    struct.pack_into("<Q", msi_l2, 2047 * 8, pte(0xffffc000))
    l1_crc = zlib.crc32(l1) & 0xffffffff
    l2_crc = zlib.crc32(msi_l2) & 0xffffffff

    def desc(crc):
        return struct.pack("<IHHIHHQQQQQQQQIIII", 0x3248574e, 2, 96, 1, 1, 14,
                           rsv_base, rsv_size, guest_top, phys_top, J316S_DART0,
                           l1_phys, msi_l2_phys, desc_phys, l1_crc, l2_crc, crc, 0)
    dcrc = zlib.crc32(desc(0)) & 0xffffffff
    d = desc(dcrc)
    page = bytearray(0x4000)
    page[:96] = d
    hv.iface.writemem(rsv_base, bytes(l1 + msi_l2 + bytearray(0x4000) + page))
    p.dc_civac(rsv_base, rsv_size)
    require(hv.iface.readmem(desc_phys, 96) == d, "NWH2 descriptor readback mismatch")

    # dart,t6000 (T8020 register layout): SID 1 TTBR0 at 0x210, TCR at 0x104.
    dart = J316S_DART0
    p.write32(dart + 0x104, 0)
    p.write32(dart + 0x210, 0)
    p.write32(dart + 0x210, (1 << 31) | (l1_phys >> 12))
    p.write32(dart + 0x104, 1 << 7)
    p.set32(dart + 0xfc, 1 << 1)
    p.write32(dart + 0x34, 1 << 1)
    p.write32(dart + 0x20, 1 << 20)
    require(poll(dart + 0x20, 1 << 2, 0, 1000, 0), "dart-apcie0 SID 1 invalidate timed out")

    receipt = {"profile": pcie_profile, "reservation_base": hex(rsv_base), "reservation_size": hex(rsv_size),
               "guest_top": hex(guest_top), "phys_top": hex(phys_top), "descriptor_crc32": hex(dcrc),
               "ports": ports}
    hv.windows_pcie_handoff = receipt
    from .hv.types import TraceMode
    from .utils import irange
    bar_lo, bar_hi = J316S_BAR_WINDOW
    if os.environ.get("J316S_PCIE_BAR_MODE", "ngnre") == "emulate":
        hv.add_tracer(irange(bar_lo, bar_hi - bar_lo), "J316sPcieEmulate", TraceMode.BYPASS)
    else:
        map_hw = hv.map_hw
        attrs = (hv.PTE_ATTRIBUTES & ~hv.PTE_MEMATTR_UNCHANGED) | S2_MEMATTR_DEVICE_NGNRE | hv.PTE_VALID

        def map_hw_bar_ngnre(ipa, pa, size):
            map_hw(ipa, pa, size)
            lo, hi = max(ipa, bar_lo), min(ipa + size, bar_hi)
            if lo < hi and ipa == pa:
                require(hv.p.hv_map(lo, lo | attrs, hi - lo, 1) >= 0,
                        "stage-2 Device-nGnRE remap of the PCIe BAR window failed")

        hv.map_hw = map_hw_bar_ngnre
    trace = os.environ.get("J316S_PCIE_TRACE")
    if trace:
        for spec in trace.split(","):
            spec, _, flags = spec.partition(":")
            start, size = (int(x, 16) for x in spec.split("+"))
            hv.trace_range(irange(start, size), TraceMode.ASYNC, read=True, write=flags != "r")
    print(f"{pcie_profile} PCIe handoff: NWH2 v2 @ {rsv_base:#x}+{rsv_size:#x}, {ports}", flush=True)
    return receipt


def prepare_j316s_usb_handoff(hv):
    """Alias the right USB-C port's (usb-drd2) xHCI at a low IPA for Mu's XHC2 node."""
    usb_profile = getattr(hv, "windows_usb", "disabled")
    if usb_profile not in _T6000_PCIE_PROFILES:
        return None
    require(hv.u.adt["/arm-io/usb-drd2"].get_reg(0)[0] == J316S_XHCI, "unexpected usb-drd2 base")
    hv.map_hw(J316S_XHCI_ALIAS, J316S_XHCI, J316S_XHCI_SIZE)
    print(f"{usb_profile} USB handoff: usb-drd2 xHCI {J316S_XHCI:#x} at IPA {J316S_XHCI_ALIAS:#x}", flush=True)
    return True
