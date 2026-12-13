# SPDX-License-Identifier: MIT
"""Pin the S2R discovery of five SoCs on synthetic ADTs and check the watchdog page refusal."""
import struct
import subprocess

import pytest

from adt_host import adt_blob, strs, u32
import test_sptm_virt_generic as s2r_generic


def _node(name, props=None, children=None):
    return {"name": name, "props": props or {}, "children": children or []}


def _reg(*ranges):
    return b"".join(struct.pack("<QQ", addr, size) for addr, size in ranges)


def _sibling_adt(soc, wdt_addr=None, aon=0x308280000):
    ps = 0x300700000
    regs = [
        (ps, 0x180000), (aon, 0x80000), (ps - 0x700000, 0x80000), (aon - 0x27C000, 0x1000),
        (ps, 0x18000), (ps + 0x24000, 0x4000), (ps + 0x30000, 0x14000), (ps + 0x68000, 0x4000),
        (ps + 0x80000, 0x4000), (aon + 0x50000, 0x8000), (0x302000000, 0x1000000),
    ]
    if soc == "t6050":
        regs = ([(ps, 0x4000), (aon, 0x4000)]
                + [(ps + (i + 1) * 0x4000, 0x4000) for i in range(9)]
                + [(aon + 0x50000, 0x8000)])
    ph = 42
    io_kids = [
        _node("pmgr", {"compatible": strs("pmgr1," + soc), "reg": _reg(*regs),
                       "ps-regs": u32(0, 0, 15, 1, 0, 1)}),
        _node("mcc", {"compatible": strs("mcc," + soc), "reg": _reg((0x220000000, 0x40000)),
                      "amcc-reg-idx": u32(0)}),
        _node("atc-phy0", {"AAPL,phandle": u32(ph)}),
        _node("dart-usb0", children=[_node("mapper", {"AAPL,phandle": u32(43)})]),
        _node("usb-drd0", {"atc-phy-parent": u32(ph), "iommu-parent": u32(43)}),
    ]
    if wdt_addr is not None:
        io_kids.append(_node("wdt", {"compatible": strs("wdt,t6030"),
                                     "reg": _reg((wdt_addr, 0x4000))}))
    io = _node("arm-io", {
        "#address-cells": u32(2),
        "#size-cells": u32(2),
        "ranges": struct.pack("<QQQ", 0, 0, 0x1000000000),
    }, io_kids)
    cpus = _node("cpus", children=[
        _node("cpu0", {
            "cpu-id": u32(0),
            "cpu-impl-reg": _reg((0x210000000, 0x4000)),
            "acc-impl-reg": _reg((0x211000000, 0x8000)),
            "cpm-impl-reg": _reg((0x212000000, 0x4000)),
        }),
    ])
    return adt_blob(_node("device-tree", {
        "#address-cells": u32(2),
        "#size-cells": u32(2),
    }, [io, cpus]))


# The host harness's output, before the watchdog check, for the places-based fixtures
# (t6030/t6040/t6041/t8140).
GOLDEN_PLACES = [
    "rc 0 missing -",
    "soc_ps 0x300700000 0x18000",
    "cluster_ctl 0x300780000 0x4000",
    "pwrgate 0x300724000 0x4000",
    "cllt 0x300768000 0x4000",
    "nub_ap 0x308004000 0x1000",
    "aon 0x308280000 0x80000",
    "clkgen 0x300000000 0x80000",
    "soc_misc 0x300730000 0x14000",
    "aon_pst 0x3082d0000 0x8000",
    "pms_pmc 0x302800000 0x3028a8000",
    "nub_wake_status 0x308004028",
    "amcc 0x220025000 1",
    "timer_only 0 0x0 0 0",
    "link /arm-io/usb-drd0",
    "link /arm-io/dart-usb0",
    "link /arm-io/atc-phy0",
]

# The same for the timer-only fixture (t6050).
GOLDEN_T6050 = [
    "rc 0 missing -",
    "soc_ps 0x0 0x0",
    "cluster_ctl 0x0 0x0",
    "pwrgate 0x0 0x0",
    "cllt 0x0 0x0",
    "nub_ap 0x0 0x0",
    "aon 0x0 0x0",
    "clkgen 0x0 0x0",
    "soc_misc 0x0 0x0",
    "aon_pst 0x0 0x0",
    "pms_pmc 0x0 0x0",
    "nub_wake_status 0x0",
    "amcc 0x0 0",
    "timer_only 1 0x3082d4000 6 8",
]

SIBLING_GOLDENS = {
    "t6030": GOLDEN_PLACES,
    "t6040": GOLDEN_PLACES,
    "t6041": GOLDEN_PLACES,
    "t6050": GOLDEN_T6050,
    "t8140": GOLDEN_PLACES,
}


@pytest.fixture(scope="module")
def s2r_host(tmp_path_factory):
    return s2r_generic.build(tmp_path_factory.mktemp("s2r_siblings"))


@pytest.mark.parametrize("soc", ["t6030", "t6040", "t6041", "t6050", "t8140"])
def test_s2r_soc_sibling_golden(s2r_host, tmp_path, soc):
    adt_path = tmp_path / f"{soc}.adt"
    adt_path.write_bytes(_sibling_adt(soc))
    proc = subprocess.run([str(s2r_host), str(adt_path), "42"], check=True,
                          capture_output=True, text=True)
    lines = proc.stdout.splitlines()

    # Every field the harness printed before stays identical verbatim.
    new_prefixes = ("wdt ", "wdt_collisions ")
    base_lines = [l for l in lines if not l.startswith(new_prefixes)]
    assert base_lines == SIBLING_GOLDENS[soc]
    assert "wdt_collisions 0" in lines


@pytest.mark.parametrize("soc", ["t6030", "t6050"])
def test_s2r_soc_refuses_wdt_commit_page(s2r_host, tmp_path, soc):
    adt_path = tmp_path / f"{soc}-wdt-hit.adt"
    adt_path.write_bytes(_sibling_adt(soc, wdt_addr=0x3082D4000))
    proc = subprocess.run([str(s2r_host), str(adt_path), "42"], check=True,
                          capture_output=True, text=True)
    lines = proc.stdout.splitlines()
    assert lines[0] == "rc -1 missing S2R timer clear of /arm-io/wdt"


def test_s2r_soc_refuses_wdt_commit_page_unaligned(s2r_host, tmp_path):
    # The hooks cover an unaligned aon_pst from the start of its first page, so the check does too.
    for wdt_addr, rc in ((None, "rc 0 missing -"),
                         (0x3082D4000, "rc -1 missing S2R timer clear of /arm-io/wdt")):
        adt_path = tmp_path / f"unaligned-{wdt_addr}.adt"
        adt_path.write_bytes(_sibling_adt("t6030", wdt_addr=wdt_addr, aon=0x308280004))
        proc = subprocess.run([str(s2r_host), str(adt_path), "42"], check=True,
                              capture_output=True, text=True)
        assert proc.stdout.splitlines()[0] == rc
