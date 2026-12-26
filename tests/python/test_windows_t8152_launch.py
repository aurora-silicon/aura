# SPDX-License-Identifier: GPL-2.0-only
"""Host lifecycle of the unified T8152 (M6) Windows launch against a recording proxy model.

Runs the real HV.init / load_raw / start of proxyclient/aura/hv against a synthetic
T8152 ADT and checks that T8152 boots through the exact same unified M1-M6 architecture
(full /arm-io passthrough, heap_top RAM layout, unmap_carveouts, trapped software GIC).
"""

import struct
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "proxyclient"))

from construct import Array, Container, Int64ul  # noqa: E402
from aura.adt import ADTNode, load_adt  # noqa: E402
from aura.hv import HV  # noqa: E402
from aura.proxy import IODEV, ProxyRemoteError, UartTimeout  # noqa: E402
from aura.tgtypes import BootArgs_r2  # noqa: E402
from aura import windows  # noqa: E402

DRAM, DRAM_SIZE = 0x10000000000, 0x100000000
HEAP_TOP = 0x10024000000
AIC = (0x2a0000000, 0x100000)
ARM_IO_RANGE = (0x200000000, 0x200000000)
VALID = 1
CAPS = (windows.CAPS_MAGIC | 1 << 16 | windows.REQUIRED_CAPS | windows.CONFIGURATION |
        windows.FRAMEBUFFER_SHADOW | windows.SERIAL_CDC_ISOLATED)
CAPS2 = windows.CAPS2_MAGIC | windows.CAPS2_T8152_GIC_TRAPALL | windows.CAPS2_NESTED_EL2


def u64_pair(node, name, value):
    setattr(node, name, value)
    node._types[name] = (Array(2, Int64ul), False)


def fixture():
    root = ADTNode()
    root.name = "device-tree"
    root.model = "Mac18,1"
    root.address_cells = root.size_cells = 2
    product = root.create_node("product")
    product.product_name = product.product_description = "Synthetic Mac"
    product.product_soc_name = "T8152"
    root.create_node("defaults")
    chosen = root.create_node("chosen")
    chosen.chip_id = 0x8152
    memory = chosen.create_node("memory-map")
    for name, value in (("SEPFW", (0x10007100000, 0x4000)),
                        ("TrustCache", (0x10007104000, 0x4000)),
                        ("DeviceTree", (0x10007200000, 0x20000)),
                        ("BootArgs", (0x10007300000, 0x4000))):
        u64_pair(memory, name, value)
    cpus = root.create_node("cpus")
    cpu = cpus.create_node("cpu6")
    cpu.cpu_id, cpu.cluster_id, cpu.state = 6, 1, "running"
    arm = root.create_node("arm-io")
    arm.address_cells = arm.size_cells = 2
    arm.ranges = struct.pack("<QQQ", 0, ARM_IO_RANGE[0], ARM_IO_RANGE[1])
    for name, base in (("aic", AIC[0]), ("uart0", 0x2c0000000), ("sep", 0x2a8000000)):
        node = arm.create_node(name)
        node.reg = [Container(addr=base, size=AIC[1] if name == "aic" else 0x4000)]
        if name == "uart0":
            node.interrupts = (10,)
            setattr(node, "AAPL,phandle", 1)
    arm.create_node("usb-drd0")
    pmgr = arm.create_node("pmgr")
    pmgr.compatible = b"pmgr,synthetic\0"
    pmgr.devices = bytes(48 * 2)
    blob = root.build()
    args = Container(revision=2, version=2, virt_base=0xfffffe0010000000, phys_base=DRAM,
                     mem_size=DRAM_SIZE, mem_size_actual=DRAM_SIZE,
                     top_of_kernel_data=0x10012000000,
                     video=Container(base=0x10180000000, display=1, stride=4096, width=1024,
                                     height=768, depth=30),
                     machine_type=0, devtree=0xfffffe0011200000, devtree_size=0x20000,
                     cmdline="", boot_flags=0)
    return blob, args


def run(case="success"):
    blob, args = fixture()
    trace, maps, writes = [], [], {}

    class Proxy:
        def hv_windows_capabilities(self):
            trace.append("caps")
            return CAPS

        def hv_windows_capabilities2(self):
            if case == "hardware-gic-cpuif":
                return CAPS2 & ~windows.CAPS2_T8152_GIC_TRAPALL
            if case == "no-nv2":
                return CAPS2 & ~windows.CAPS2_NESTED_EL2
            return CAPS2

        def hv_windows_configure(self, flags):
            trace.append(("config", flags))
            return -1 if case == "configure-refused" else 0

        def iodev_whoami(self): return IODEV.USB0
        def iodev_set_usage(self, *a): pass

        def hv_init(self):
            trace.append("hv_init")
            if case == "resident-hv-init-fails":
                raise ProxyRemoteError("Reply error: Remote operation failed")
            if case == "link-lost":
                raise UartTimeout("timeout")
            return 0

        def hv_map_vuart(self, *a): trace.append(("vuart", *a))

        def hv_map(self, ipa, to, size, incr):
            maps.append((ipa, to, size, incr))
            return 0

        def mcc_get_carveouts(self):
            trace.append("carveouts")
            return 0x1000

        def read64(self, addr): return 0
        def dc_cvau(self, *a): pass
        def ic_ivau(self, *a): pass
        def memcpy8(self, *a): pass
        def fb_improve_logo(self): pass
        def fb_shutdown(self, *a): pass

        def hv_start(self, entry, bootargs):
            trace.append(("start", entry, bootargs))
            return 2

        def write64(self, *a): raise AssertionError("RVBAR write")

    class Interface:
        dev = SimpleNamespace(timeout=3)
        def set_handler(self, *a): pass
        def set_event_handler(self, *a): pass
        def writemem(self, address, data): writes[address] = bytes(data)

    class Utils:
        def __init__(self):
            self.adt, self.ba = load_adt(blob), args
            self.heap_top = HEAP_TOP
            self.cpu_features = SimpleNamespace(apple_sysregs_unlocked=False)
        def get_adt(self): return blob
        def compressed_writemem(self, address, data, *a): writes[address] = bytes(data)
        def inst(self, instruction): assert instruction == 0xd50c83df
        def msr(self, *a): raise AssertionError("host wrote a C-owned register")
        def mrs(self, *a): raise AssertionError("host read a C-owned register")

    hv = HV(Interface(), Proxy(), Utils(), windows=True)
    hv.windows_framebuffer = "bgra-shadow"
    hv.windows_serial = "cdc"
    if case == "carrier-cpuif":
        hv.windows_gic_cpuif = "carrier"
    if case == "pmu-undef":
        hv.windows_guest_compatibility = "t8152-pmu-undef"
    if case == "t8142-compat":
        hv.windows_guest_compatibility = "t8142-experimental"
    if case in ("nv2", "no-nv2"):
        hv.windows_nested_el2 = True
    hv.init()
    payload = bytes(range(256)) * 64
    hv.load_raw(payload, 0)
    result = hv.start()
    return SimpleNamespace(hv=hv, trace=trace, maps=maps, writes=writes, result=result)


def test_t8152_unified_host_maps_arm_io_and_ram():
    r = run()
    assert r.result == 2
    assert "carveouts" in r.trace
    hw = [(ipa, to & ~0x3fff, size) for ipa, to, size, incr in r.maps if to & VALID]
    assert any(pa == ARM_IO_RANGE[0] for _, pa, _ in hw)
    assert any(pa <= 0x2a8000000 < pa + size for _, pa, size in hw)
    assert any(pa == HEAP_TOP for _, pa, _ in hw)
    config = next(t for t in r.trace if isinstance(t, tuple) and t[0] == "config")
    assert config[1] & windows.CONFIG_FRAMEBUFFER_SHADOW
    assert config[1] & windows.CONFIG_SOFT_GIC_TRAPALL


def test_t8152_guest_placement_and_adt():
    r = run()
    hv = r.hv
    assert hv.guest_base % 0x10000 == 0
    assert HEAP_TOP <= hv.adt_base < hv.guest_base < DRAM + DRAM_SIZE
    start = next(t for t in r.trace if isinstance(t, tuple) and t[0] == "start")
    assert start[1] == hv.guest_base and start[2] == hv.guest_base + hv.bootargs_off
    boot = BootArgs_r2.parse(r.writes[start[2]])
    assert boot.phys_base == HEAP_TOP and boot.mem_size == DRAM + DRAM_SIZE - HEAP_TOP
    guest = load_adt(r.writes[hv.adt_base])
    assert "/arm-io/uart0" in guest and "/arm-io/aic" in guest and "/arm-io/sep" in guest
    assert "/arm-io/usb-drd0" not in guest


@pytest.mark.parametrize("case, message", [
    ("hardware-gic-cpuif", "trapped software GIC CPU interface"),
    ("carrier-cpuif", "GIC_CPUIF_UNDEF"),
    ("no-nv2", "FEAT_NV2"),
    ("t8142-compat", "none or t8152-pmu-undef"),
])
def test_t8152_launch_refusals(case, message):
    with pytest.raises((ValueError, RuntimeError), match=message):
        run(case)


def test_t8152_vuart_gets_no_physical_interrupt():
    r = run()
    vuart = [t for t in r.trace if isinstance(t, tuple) and t[0] == "vuart"]
    assert vuart == [("vuart", 0x2c0000000, 0, IODEV.USB0)]


def test_t8152_configure_refusal_is_typed():
    with pytest.raises(windows.WindowsLaunchRefused):
        run("configure-refused")


@pytest.mark.parametrize("case, error", [("resident-hv-init-fails", ProxyRemoteError),
                                         ("link-lost", UartTimeout)])
def test_t8152_resident_and_link_failures_are_not_refusals(case, error):
    with pytest.raises(error) as info:
        run(case)
    assert not isinstance(info.value, windows.WindowsLaunchRefused)


def test_t8152_pmu_undef_and_nv2_config_bits():
    flags = [t[1] for t in run().trace if isinstance(t, tuple) and t[0] == "config"]
    assert len(flags) == 1 and not flags[0] & windows.CONFIG_GUEST_COMPAT
    flags = [t[1] for t in run("pmu-undef").trace if isinstance(t, tuple) and t[0] == "config"]
    assert len(flags) == 1 and flags[0] & windows.CONFIG_GUEST_COMPAT
    assert flags[0] & ~windows.CONFIG_GUEST_COMPAT == (
        windows.CONFIG_FRAMEBUFFER_SHADOW | windows.CONFIG_SERIAL_CDC |
        windows.CONFIG_SOFT_GIC_TRAPALL)
    flags_nv2 = [t[1] for t in run("nv2").trace if isinstance(t, tuple) and t[0] == "config"]
    assert len(flags_nv2) == 1 and (flags_nv2[0] & windows.CONFIG_NESTED_EL2)
