# SPDX-License-Identifier: MIT
"""T6031 (J516c) / T6030 (J514s) apcie PCIe rail power-on and NWH2 v2 DART handoff."""
import struct
import zlib

from .windows import require

_T6000_PCIE_PROFILES = ("j314s-v1", "j316s-v1", "j314c-v1", "j316c-v1")

_PCIE_PROFILES = {
    "j516c-v1": {
        "name": "J516c", "apcie_path": "/arm-io/apcie0", "handoff_ports": 2,
        "smc_writes": (("gP13", 0x01000001), ("gP19", 0x01000001)), "v2m_spi_base": 136,
    },
    "j514c-v1": {
        "name": "J514c", "apcie_path": "/arm-io/apcie0", "handoff_ports": 2,
        "smc_writes": (("gP13", 0x01000001), ("gP19", 0x01000001)), "v2m_spi_base": 136,
    },
    "j514m-v1": {
        "name": "J514m", "apcie_path": "/arm-io/apcie0", "handoff_ports": 2,
        "smc_writes": (("gP13", 0x01000001), ("gP19", 0x01000001)), "v2m_spi_base": 136,
    },
    "j516m-v1": {
        "name": "J516m", "apcie_path": "/arm-io/apcie0", "handoff_ports": 2,
        "smc_writes": (("gP13", 0x01000001), ("gP19", 0x01000001)), "v2m_spi_base": 136,
    },
    "j514s-v1": {
        "name": "J514s", "apcie_path": "/arm-io/apcie", "handoff_ports": 2,
        "smc_writes": (("gP13", 0x01000001), ("gP19", 0x01000001)), "v2m_spi_base": 144,
    },
    "j516s-v1": {
        "name": "J516s", "apcie_path": "/arm-io/apcie", "handoff_ports": 2,
        "smc_writes": (("gP13", 0x01000001), ("gP19", 0x01000001)), "v2m_spi_base": 144,
    },
    "j713-v1": {
        "name": "J713", "apcie_path": "/arm-io/apcie", "handoff_ports": 1,
        "smc_writes": (("gP13", 0x00800001),), "v2m_spi_base": 160,
    },
    "j715-v1": {
        "name": "J715", "apcie_path": "/arm-io/apcie", "handoff_ports": 1,
        "smc_writes": (("gP13", 0x00800001),), "v2m_spi_base": 160,
    },
    # J604 (T8132 14" MBP): BCM4388 Wi-Fi/BT on port 0 (gP13 native pKW4 template 0x00800001)
    # and GL9755 SDXC on port 2 (pci-bridge2 / dart-apcie2, bus 2 / RID 02:00.0, SMC gP19
    # CMD_OUTPUT 0x01000001); port 1 is unwired (see Linux t8132-j604.dts & t8132-apcie-port2.dtsi).
    "j604-v1": {
        "name": "J604", "apcie_path": "/arm-io/apcie", "handoff_ports": 2,
        "port_indices": (0, 2),
        "smc_writes": (("gP13", 0x00800001), ("gP19", 0x01000001)), "v2m_spi_base": 160,
    },
    "j773g-v1": {
        "name": "J773g", "apcie_path": "/arm-io/apcie", "handoff_ports": 1,
        "smc_writes": (("gP13", 0x00800001),), "v2m_spi_base": 160,
    },
    "j614s-v1": {
        "name": "J614s", "apcie_path": "/arm-io/apcie0", "handoff_ports": 2,
        "smc_writes": (("gP13", 0x01000001), ("gP19", 0x01000001)), "v2m_spi_base": 144,
    },
    "j616s-v1": {
        "name": "J616s", "apcie_path": "/arm-io/apcie0", "handoff_ports": 2,
        "smc_writes": (("gP13", 0x01000001), ("gP19", 0x01000001)), "v2m_spi_base": 144,
    },
    "j614c-v1": {
        "name": "J614c", "apcie_path": "/arm-io/apcie0", "handoff_ports": 2,
        "smc_writes": (("gP13", 0x01000001), ("gP19", 0x01000001)), "v2m_spi_base": 144,
    },
    "j616c-v1": {
        "name": "J616c", "apcie_path": "/arm-io/apcie0", "handoff_ports": 2,
        "smc_writes": (("gP13", 0x01000001), ("gP19", 0x01000001)), "v2m_spi_base": 144,
    },
}

# Register entries the controller lists ahead of its per-port ones, by compatible: the
# shared_reg_count of src/pcie.c's reg_info (regs_t6031, regs_t8122, and regs_t8132).
_APCIE_SHARED_REGS = {
    "apcie,t6031": 8,
    "apcie,t6030": 7,
    "apcie,t8132": 7,
    "apcie,t6040": 7,
}
# Ports the Wi-Fi/BT + SDXC handoff drives: 0 (BCM4388) and 1 (GL9755).
_HANDOFF_PORTS = 2


def apcie_port_regs(apcie, handoff_ports=_HANDOFF_PORTS, port_indices=None):
    """The (port, PHY) reg indices of the selected ports, from ADT geometry.

    Same rule as pcie_init_controller(): the per-port entry count is what the reg list holds
    after the shared entries, divided by #ports; a port's own registers come first and its PHY
    window is the third entry.
    """
    compat = next((c for c in getattr(apcie, "compatible", []) if c in _APCIE_SHARED_REGS), None)
    require(compat is not None,
            "PCIe handoff needs an apcie,t6030, apcie,t6031, apcie,t8132, or apcie,t6040 controller")
    shared = _APCIE_SHARED_REGS[compat]
    ports = apcie.getprop("#ports")
    entries = len(apcie.reg)
    indices = tuple(range(handoff_ports)) if port_indices is None else tuple(port_indices)
    require(len(indices) >= 1 and min(indices) >= 0 and
            type(ports) is int and max(indices) < ports <= 8 and
            entries >= shared + 3 * ports and (entries - shared) % ports == 0,
            f"invalid apcie ADT port geometry ({entries} reg entries, #ports {ports!r})")
    per_port = (entries - shared) // ports
    return [(shared + port * per_port, shared + port * per_port + 2)
            for port in indices]


def bridge_perst_pin(adt, apcie_path, port):
    """The gpio0 pin of pci-bridge<port>'s function-perst, as j813_n1.c reads it."""
    gpio_phandle = getattr(adt["/arm-io/gpio0"], "AAPL,phandle")
    bridge = adt[f"{apcie_path}/pci-bridge{port}"]
    fn = bridge.getprop("function-perst")
    require(fn is not None and not isinstance(fn, str) and fn.name == "GPIO" and
            fn.phandle == gpio_phandle and len(fn.args) >= 1,
            f"{apcie_path}/pci-bridge{port} has no gpio0 function-perst")
    return fn.args[0]


def prepare_j516c_pcie_power(hv):
    """Power on T6031/T6034/T6030/M4 Wi-Fi/BT (gP13) and SDXC (gP19) rails via SMC before hv.init()."""
    pcie_profile = getattr(hv, "windows_pcie", "disabled")
    if pcie_profile in ("disabled", "passthrough-handoff") or pcie_profile in _T6000_PCIE_PROFILES:
        return None
    require(pcie_profile in _PCIE_PROFILES,
            f"unsupported PCIe handoff profile: {pcie_profile!r}")
    import time
    from .fw.smc import SMCClient

    p = hv.p
    u = hv.u
    adt = u.adt
    p.get_exc_count()  # clear any benign pre-existing exception count before SMCClient MMIO
    smc = SMCClient(u, adt["/arm-io/smc"].get_reg(0)[0])
    smc.start()
    try:
        smc.start_ep(0x20)
        for key, val in _PCIE_PROFILES[pcie_profile]["smc_writes"]:
            smc.smcep.write(key, struct.pack("<I", val))
    finally:
        smc.stop()
    time.sleep(0.10)  # Tpvperl >= 100 ms
    return True


def prepare_j516c_pcie_handoff(hv):
    """Bring up T6031/J516c or T6030/J514s apcie (BCM4388 Wi-Fi/BT + GL9755 SDXC) and install NWH2 v2 DART handoff.

    Runs after hv.init() because hv_init() unconditionally calls pcie_shutdown().
    SMC rail power-on (gP13/gP19) already ran in prepare_j516c_pcie_power() before hv.init().
    """
    pcie_profile = getattr(hv, "windows_pcie", "disabled")
    if pcie_profile in ("disabled", "passthrough-handoff") or pcie_profile in _T6000_PCIE_PROFILES:
        return None
    require(pcie_profile in _PCIE_PROFILES,
            f"unsupported PCIe handoff profile: {pcie_profile!r}")
    cfg = _PCIE_PROFILES[pcie_profile]
    board_name = cfg["name"]
    import time
    import zlib

    p = hv.p
    u = hv.u
    adt = u.adt
    ba = u.ba
    p.get_exc_count()
    apcie = adt[cfg["apcie_path"]]
    ecam = apcie.get_reg(0)[0]
    gpio0 = adt["/arm-io/gpio0"].get_reg(0)[0]
    handoff_ports = cfg["handoff_ports"]
    port_indices = cfg.get("port_indices", tuple(range(handoff_ports)))
    port_reg_pairs = apcie_port_regs(apcie, handoff_ports=handoff_ports, port_indices=port_indices)
    port0_idx = port_indices[0]
    port0_reg, port0_phy_reg = port_reg_pairs[0]
    port0_base, port0_phy = apcie.get_reg(port0_reg)[0], apcie.get_reg(port0_phy_reg)[0]
    port0_perst = bridge_perst_pin(adt, cfg["apcie_path"], port0_idx)
    dart0 = adt[f"/arm-io/dart-apcie{port0_idx}"]
    dart0_base = dart0.get_reg(0)[0]
    require(dart0_base and list(getattr(dart0, "compatible", [])),
            f"unexpected {board_name} dart0={dart0_base:#x} {list(getattr(dart0, 'compatible', []))}")
    if handoff_ports >= 2:
        port1_idx = port_indices[1]
        port1_reg, port1_phy_reg = port_reg_pairs[1]
        port1_base, port1_phy = apcie.get_reg(port1_reg)[0], apcie.get_reg(port1_phy_reg)[0]
        port1_perst = bridge_perst_pin(adt, cfg["apcie_path"], port1_idx)
        dart1 = adt[f"/arm-io/dart-apcie{port1_idx}"]
        dart1_base = dart1.get_reg(0)[0]
        # The NWH2 handoff programs both as the same DART generation (TCR/TTBR at 0x1000/0x1400).
        require(dart1_base and dart0_base != dart1_base and
                list(getattr(dart0, "compatible", [])) == list(getattr(dart1, "compatible", [])),
                f"unexpected {board_name} DARTs: dart{port0_idx}={dart0_base:#x} "
                f"{list(getattr(dart0, 'compatible', []))} dart{port1_idx}={dart1_base:#x} "
                f"{list(getattr(dart1, 'compatible', []))}")
    else:
        port1_idx = port1_reg = port1_phy_reg = port1_base = port1_phy = port1_perst = None
        dart1_base = 0

    # 1. Initialize apcie root complex and PHYs (after hv.init()'s pcie_shutdown()).
    require(p.pcie_init() == 0, f"p.pcie_init() failed for {board_name} {cfg['apcie_path']}")

    def _gpio_set_out(pin, level):
        addr = gpio0 + 4 * pin
        v = (p.read32(addr) & ~0xF) | (1 << 1) | (1 if level else 0)
        p.write32(addr, v)

    use_gicv2m = bool(getattr(hv, "windows_nested_el2", False))
    msi_addr = 0xfffff040 if use_gicv2m else 0xfffff000
    v2m_spi_base = cfg["v2m_spi_base"]
    v2m_spi_count = 16

    def _program_port_msi(pbase):
        p.write32(pbase + 0x16c, msi_addr)
        p.write32(pbase + 0x170, 0x0)
        # Bare-metal EL1 native AIC3 HAL uses MessageData 0..31 -> AIC3 1854..1885.
        for vec in range(32):
            p.write32(pbase + 0x3800 + 4 * vec, 0x80000000 | vec)
        # Hyper-V / FEAT_NV2 GICv2m uses MessageData 136..151 -> AIC3 1854..1869.
        for vec in range(v2m_spi_count):
            p.write32(pbase + 0x3800 + 4 * (v2m_spi_base + vec), 0x80000000 | vec)
        require(p.read32(pbase + 0x16c) == msi_addr and p.read32(pbase + 0x170) == 0,
                f"MSI doorbell readback mismatch on port {pbase:#x}")
        for vec in range(32):
            require(p.read32(pbase + 0x3800 + 4 * vec) == (0x80000000 | vec),
                    f"MSIMAP[{vec}] readback mismatch on port {pbase:#x}")
        for vec in range(v2m_spi_count):
            idx = v2m_spi_base + vec
            require(p.read32(pbase + 0x3800 + 4 * idx) == (0x80000000 | vec),
                    f"MSIMAP[{idx}] readback mismatch on port {pbase:#x}")
        p.write32(pbase + 0x124, 0x1)
        require((p.read32(pbase + 0x124) & 0x1) != 0,
                f"MSICFG enable readback mismatch on port {pbase:#x}")
        p.write32(pbase + 0x100, 0xC0000)  # W1C MSI_ERR (18) | MSI_BAD_DATA (19)

    # 3. Release PERST#, train LTSSM, route secondary buses, and enable MSI on configured ports.
    port_results = {}
    ports_to_train = [(port0_idx, 1, port0_base, port0_phy, port0_perst)]
    if handoff_ports >= 2:
        ports_to_train.append((port1_idx, 2, port1_base, port1_phy, port1_perst))
    for idx, sec, pbase, pphy, pin in ports_to_train:
        _gpio_set_out(pin, False)
        time.sleep(0.001)
        p.set32(pbase + 0x82c, 1)  # APCIE_T602X_PORT_RESET_DIS
        _gpio_set_out(pin, True)
        time.sleep(0.11)  # perst-to-config >= 100 ms
        p.set32(pphy + 0x0, 1 << 30)  # REFCLKCGEN
        p.write32(pbase + 0x80, 1)  # LTSSMCTL_START
        ls = 0
        for _ in range(50):
            ls = p.read32(pbase + 0x208)
            if ls & 1:
                break
            time.sleep(0.01)
        link_up = bool(ls & 1)
        endpoints = []
        if link_up:
            rc = ecam + (idx << 15)
            bus_val = (p.read32(rc + 0x18) & 0xff000000) | (sec << 16) | (sec << 8)
            p.write32(rc + 0x18, bus_val)
            for fn in range(4):
                ep = ecam + (sec << 20) + (fn << 12)
                vid = p.read32(ep)
                if vid != 0xffffffff:
                    cmd = p.read32(ep + 0x04) & 0xffff
                    endpoints.append({"bdf": f"{sec:02x}:00.{fn}", "id": hex(vid), "cmd": hex(cmd)})
        port_results[f"port{idx}"] = {"link_up": link_up, "linksts": hex(ls), "endpoints": endpoints}

    require(port_results["port0"]["link_up"],
            f"J516c apcie0 port 0 (BCM4388) link failed to train: {port_results['port0']}")
    ep0_id = p.read32(ecam + (1 << 20))
    ep1_id = p.read32(ecam + (1 << 20) + (1 << 12))
    ep0_cmd = p.read32(ecam + (1 << 20) + 4) & 0xffff
    ep1_cmd = p.read32(ecam + (1 << 20) + (1 << 12) + 4) & 0xffff
    require(ep0_id == 0x443414e4 and ep1_id == 0x5f7214e4,
            f"unexpected BCM4388 endpoint IDs: fn0={ep0_id:#x} fn1={ep1_id:#x}")
    require((ep0_cmd & 4) == 0 and (ep1_cmd & 4) == 0,
            f"BCM4388 already bus-mastering: fn0_cmd={ep0_cmd:#x} fn1_cmd={ep1_cmd:#x}")

    # 4. Port 1 (GL9755 SDXC): quiesce dart-apcie1 SID 1 (clear reset TCR=0x701),
    #    program RID2SID[0] for 02:00.0 -> SID 1, and arm MSI decoder.
    if handoff_ports >= 2:
        p.write32(dart1_base + 0xc20, 1 << 1)  # DISABLE_STREAMS SID 1
        p.write32(dart1_base + 0x1004, 0)      # TCR(1) = 0
        p.write32(dart1_base + 0x1404, 0)      # TTBR(1) = 0
        p.write32(dart1_base + 0x80, 0x101)    # TLB flush SID 1
        for _ in range(1000):
            if (p.read32(dart1_base + 0x80) & 0x80000000) == 0:
                break
        require(p.read32(dart1_base + 0x1004) == 0 and p.read32(dart1_base + 0x1404) == 0,
                "dart-apcie1 SID 1 failed to quiesce")
        p.write32(port1_base + 0x3000, 0x80010200)  # VALID | SID=1 | RID=02:00.0
        require(p.read32(port1_base + 0x3000) == 0x80010200, "port 1 RID2SID[0] readback mismatch")
        _program_port_msi(port1_base)

    # 5. Port 0 (BCM4388): derive canonical 64-KiB reservation at top of DRAM, verify free,
    #    install NWH2 ABI v2 page tables + descriptor, flush to DRAM, arm dart-apcie0 SID 1,
    #    program RID2SID[0..1], and arm port 0 MSI decoder.
    phys_top = (ba.phys_base & ~0xffffffff) + ba.mem_size_actual
    guest_top = ba.phys_base + ba.mem_size
    rsv_size = 0x10000
    rsv_base = (phys_top - rsv_size) & ~0x3fff
    require(rsv_base >= guest_top + 0x4000 and rsv_base + rsv_size <= phys_top,
            f"wireless reservation {rsv_base:#x}+{rsv_size:#x} out of bounds (guest_top={guest_top:#x} phys_top={phys_top:#x})")

    # Verify no overlap with /defaults pmap-io-ranges.
    pmap = getattr(adt["/defaults"], "pmap_io_ranges", None)
    require(pmap is not None, "/defaults pmap-io-ranges missing; cannot prove reservation free")
    if isinstance(pmap, bytes):
        for off in range(0, len(pmap), 24):
            rb, rs, _, _ = struct.unpack_from("<QQII", pmap, off)
            require(not (rsv_base < rb + rs and rb < rsv_base + rsv_size),
                    f"wireless reservation {rsv_base:#x}+{rsv_size:#x} overlaps pmap-io-range {rb:#x}+{rs:#x}")
    else:
        for entry in pmap:
            rb, rs = entry.addr, entry.size
            require(not (rsv_base < rb + rs and rb < rsv_base + rsv_size),
                    f"wireless reservation {rsv_base:#x}+{rsv_size:#x} overlaps pmap-io-range {rb:#x}+{rs:#x}")

    # Verify dart-apcie0 parameters and quiescence (on T6031 reset TCR1=0x701 with EN=0 and TTBR1.VALID=0).
    p1 = p.read32(dart0_base + 0x000)
    p3 = p.read32(dart0_base + 0x008)
    p4 = p.read32(dart0_base + 0x00c)
    require(((p1 >> 24) & 0xf) == 14 and 14 <= ((p3 >> 24) & 0x3f) <= 63 and (p4 & 0x1ff) > 1,
            f"unexpected dart-apcie0 params: p1={p1:#x} p3={p3:#x} p4={p4:#x}")
    require((p.read32(dart0_base + 0x200) & 1) == 0, "dart-apcie0 is locked")
    require((p.read32(dart0_base + 0x080) & 0x80000000) == 0, "dart-apcie0 TLB busy")
    require((p.read32(dart0_base + 0x1404) & 1) == 0 and (p.read32(dart0_base + 0xc00) & 2) == 0,
            "dart-apcie0 SID 1 is already live")
    require((p.read32(dart0_base + 0x100) & 0x80000000) == 0 and p.read32(dart0_base + 0x1c0) == 0,
            "dart-apcie0 has pre-existing fault")

    def _encode_pte(pa):
        return (0xfff << 40) | (((pa >> 14) & 0x3fffffff) << 10) | 1

    def _encode_ttbr(pa):
        return 1 | (((pa >> 14) & 0xfffffff) << 2)

    l1_phys = rsv_base + 0x0000
    msi_l2_phys = rsv_base + 0x4000
    desc_phys = rsv_base + 0xc000

    l1_page = bytearray(0x4000)
    msi_l2_page = bytearray(0x4000)
    client_l2_page = bytearray(0x4000)
    desc_page = bytearray(0x4000)

    struct.pack_into("<Q", l1_page, 127 * 8, _encode_pte(msi_l2_phys))
    struct.pack_into("<Q", msi_l2_page, 2047 * 8, _encode_pte(0xffffc000))

    l1_crc = zlib.crc32(l1_page) & 0xffffffff
    msi_l2_crc = zlib.crc32(msi_l2_page) & 0xffffffff
    desc_zero = struct.pack(
        "<IHHIHHQQQQQQQQIIII",
        0x3248574e, 2, 96, 1, 1, 14,
        rsv_base, rsv_size, guest_top, phys_top, dart0_base,
        l1_phys, msi_l2_phys, desc_phys,
        l1_crc, msi_l2_crc, 0, 0,
    )
    desc_crc = zlib.crc32(desc_zero) & 0xffffffff
    desc_bytes = struct.pack(
        "<IHHIHHQQQQQQQQIIII",
        0x3248574e, 2, 96, 1, 1, 14,
        rsv_base, rsv_size, guest_top, phys_top, dart0_base,
        l1_phys, msi_l2_phys, desc_phys,
        l1_crc, msi_l2_crc, desc_crc, 0,
    )
    desc_page[:96] = desc_bytes

    carveout = bytes(l1_page + msi_l2_page + client_l2_page + desc_page)
    hv.iface.writemem(rsv_base, carveout)
    p.dc_civac(rsv_base, rsv_size)

    # Read back descriptor from DRAM and confirm byte-for-byte match.
    rb_desc = hv.iface.readmem(desc_phys, 96)
    require(rb_desc == desc_bytes, "NWH2 v2 descriptor DRAM readback mismatch")

    # Arm dart-apcie0 SID 1 translate mode with deny-all + MSI doorbell tables.
    ttbr_val = _encode_ttbr(l1_phys)
    p.write32(dart0_base + 0x1004, 0)
    p.write32(dart0_base + 0x1404, 0)
    p.write32(dart0_base + 0xc00, 1 << 1)
    p.write32(dart0_base + 0x1404, ttbr_val)
    p.write32(dart0_base + 0x1004, 1)
    require(p.read32(dart0_base + 0x1404) == ttbr_val and p.read32(dart0_base + 0x1004) == 1,
            "dart-apcie0 SID 1 TTBR/TCR readback mismatch")
    p.write32(dart0_base + 0x80, 0x101)
    tlb_ok = False
    for _ in range(1000):
        if (p.read32(dart0_base + 0x80) & 0x80000000) == 0:
            tlb_ok = True
            break
    require(tlb_ok, "dart-apcie0 SID 1 TLB flush timed out")

    # Program Port 0 RID2SID for BCM4388 fn0 (01:00.0) & fn1 (01:00.1) -> SID 1, then MSI decoder.
    p.write32(port0_base + 0x3000, 0x80010100)
    p.write32(port0_base + 0x3004, 0x80010101)
    require(p.read32(port0_base + 0x3000) == 0x80010100 and p.read32(port0_base + 0x3004) == 0x80010101,
            "port 0 RID2SID readback mismatch")
    _program_port_msi(port0_base)

    receipt = {
        "profile": pcie_profile,
        "reservation_base": hex(rsv_base),
        "reservation_size": hex(rsv_size),
        "guest_top": hex(guest_top),
        "phys_top": hex(phys_top),
        "dart0_base": hex(dart0_base),
        "dart1_base": hex(dart1_base) if dart1_base else None,
        "adt_port_regs": ([[port0_reg, port0_phy_reg], [port1_reg, port1_phy_reg]]
                          if handoff_ports >= 2 else [[port0_reg, port0_phy_reg]]),
        "adt_perst_pins": ([port0_perst, port1_perst] if handoff_ports >= 2 else [port0_perst]),
        "descriptor_crc32": hex(desc_crc),
        "ports": port_results,
    }
    hv.windows_pcie_handoff = receipt
    sdxc_key = f"port{port1_idx}" if port1_idx is not None else None
    port1_str = f", {sdxc_key}={port_results[sdxc_key]['endpoints']}" if sdxc_key in port_results else ""
    print(f"{board_name} PCIe handoff: NWH2 v2 installed @ {rsv_base:#x}+{rsv_size:#x}, "
          f"port{port0_idx}={port_results[f'port{port0_idx}']['endpoints']}{port1_str}", flush=True)
    return receipt


