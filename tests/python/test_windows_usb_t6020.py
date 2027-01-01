# SPDX-License-Identifier: MIT
import struct
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "proxyclient"))

from aura import windows_usb_t6020 as usb  # noqa: E402


class FakePort:
    """The PHY's registers. POWER_STAT follows POWER_CTRL unless the PHY is dead."""

    def __init__(self, dead=False):
        self.mem, self.dead, self.writes = {}, dead, []

    def read32(self, addr):
        if addr == usb.CORE + usb.POWER_STAT:
            return 0 if self.dead else self.mem.get(usb.CORE + usb.POWER_CTRL, 0) & 3
        return self.mem.get(addr, 0)

    def mask32(self, addr, clear, set_):
        self.mem[addr] = self.read32(addr) & ~clear | set_
        self.writes.append(addr)

    def set32(self, addr, bits):
        self.mask32(addr, 0, bits)

    def clear32(self, addr, bits):
        self.mask32(addr, bits, 0)

    def core(self, reg):
        return self.mem.get(usb.CORE + reg, 0)


def adt(missing=None, core=usb.CORE):
    names = [n for n, _ in usb.COMMON] + [n for lane in usb.LANE_USB for n, _ in lane]
    names += [n for n, _ in usb.LANE_DPTX] + ["tunable_ATC0AXI2AF"]
    # Every table writes its own number to a register of its own.
    props = {n: struct.pack("<III", 32 << 24 | 0x700 + 4 * i, 0xffffffff, 0x100 + i)
             for i, n in enumerate(names) if n != missing}
    return SimpleNamespace(_properties=props, get_reg=lambda i: (core, 0x4c000)), names


def run(status, port, missing=None, core=usb.CORE):
    phy, names = adt(missing, core)
    u = SimpleNamespace(proxy=port, adt={"/arm-io/atc-phy1": phy})
    with mock.patch.object(usb, "plug_status", return_value=status):
        return usb.prepare_j416s_usb3(u), names


class Usb3Setup(unittest.TestCase):
    def check_mu_accepts(self, port, protocol):
        """What Mu's AtcPhyFinishDeferredUsb3Switch() asks for."""
        self.assertEqual(port.core(usb.POWER_CTRL) & (usb.APB_RESET_N | usb.PHY_RESET_N),
                         usb.APB_RESET_N | usb.PHY_RESET_N)
        self.assertEqual(port.core(usb.POWER_CTRL) & usb.CLAMP_EN, 0)
        self.assertEqual(port.core(usb.CROSSBAR) & 0x1f, protocol)

    def test_both_plug_directions(self):
        for status, protocol, lanes, swap, usb_lane in (
                (0x01, 0x10, 0o2211, 0, 0), (0x11, 0x11, 0o1122, usb.MISC_LANE_SWAP, 1)):
            with self.subTest(status=status):
                port = FakePort()
                result, names = run(status, port)
                self.assertIn("PHY ready", result)
                self.check_mu_accepts(port, protocol)
                self.assertEqual(port.core(usb.LANE_MODE), lanes)
                self.assertEqual(port.core(usb.MISC), usb.MISC_RESET_N | swap)
                self.assertEqual(port.core(usb.CROSSBAR) & usb.XBAR_DP_SINGLE_PMA, 8 << 5)
                dp_fsm = port.core(usb.RX_TOP_PMAFSM[1 - usb_lane])
                self.assertEqual(dp_fsm & usb.PMAFSM_PCS_OV, usb.PMAFSM_PCS_OV)
                self.assertEqual(port.core(usb.RX_TOP_PMAFSM[usb_lane]) & usb.PMAFSM_PCS_OV, 0)
                # The USB tables of the used lane only, at the right place.
                for lane in (0, 1):
                    for name, offset in usb.LANE_USB[lane]:
                        reg = offset + 0x700 + 4 * names.index(name)
                        want = 0x100 + names.index(name) if lane == usb_lane else 0
                        self.assertEqual(port.core(reg), want, name)
                i = names.index("tunable_ATC0AXI2AF")
                self.assertEqual(port.mem[usb.AXI2AF + 0x700 + 4 * i], 0x100 + i)
                # The PHY leaves reset last.
                self.assertEqual(port.writes[-1], usb.CORE + usb.POWER_CTRL)

    def test_nothing_is_written_without_a_plug_or_a_table(self):
        for kwargs in ({"status": 0}, {"status": 1, "missing": "tunable_AUSPLL_CORE"},
                       {"status": 1, "missing": "tunable_ATC0AXI2AF"}, {"status": 1, "core": 0x1000}):
            with self.subTest(**kwargs):
                port = FakePort()
                result, _ = run(port=port, **kwargs)
                self.assertIn("left on USB 2", result)
                self.assertEqual(port.writes, [])

    def test_out_of_range_tunable_does_not_touch_the_phy(self):
        for table, limit in (("tunable_ATC_FABRIC", 0x4000), ("tunable_ATC0AXI2AF", 0x4000),
                             ("tunable_USB_LN0_AUSPMA_TX_TOP", 0x1000)):
            with self.subTest(table=table):
                port = FakePort()
                phy, _ = adt()
                phy._properties[table] = struct.pack("<III", 32 << 24 | limit, 0xffffffff, 1)
                u = SimpleNamespace(proxy=port, adt={"/arm-io/atc-phy1": phy})
                with mock.patch.object(usb, "plug_status", return_value=1):
                    self.assertIn("left on USB 2", usb.prepare_j416s_usb3(u))
                self.assertEqual(port.writes, [])

    def test_dead_phy_is_switched_off_again(self):
        port = FakePort(dead=True)
        with mock.patch.object(usb.time, "monotonic", side_effect=[0, 1]):
            result, _ = run(1, port)
        self.assertIn("left on USB 2", result)
        self.assertEqual(port.core(usb.POWER_CTRL), usb.CLAMP_EN)
        self.assertEqual(port.core(usb.CROSSBAR), 0)


if __name__ == "__main__":
    unittest.main()
