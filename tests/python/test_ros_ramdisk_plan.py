# SPDX-License-Identifier: MIT
"""End-to-end host plan of a paired-recoveryOS boot with the real extracted images.

Opt-in (the images are large and tainted): point AURA_ROS_SET at a set dir with sptm.bin, txm.bin,
kernelcache.release.recovery, dtree, trustcache.bin, basesystem-trustcache.bin, arm64eBaseSystem.dmg
and OSLV.txt (work/hv-fleet/ros/extract-ros.sh makes one). This is the repeatable artifact that the
RAMDisk ramdisk path and the merged trust cache plan a whole recoveryOS boot, no Mac needed.
"""

import importlib.util
import os
import struct
import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[2]
SET = os.environ.get("AURA_ROS_SET")
pytestmark = pytest.mark.skipif(not SET, reason="recoveryOS set not given (AURA_ROS_SET)")

sys.path.insert(0, str(REPO / "proxyclient"))
from aura import sptm_virt_plan as plan_mod  # noqa: E402

spec = importlib.util.spec_from_file_location("rgs", REPO / "proxyclient/tools/run_guest_sptm.py")
rgs = importlib.util.module_from_spec(spec)
spec.loader.exec_module(rgs)

DRAM = 0x10000000000
PHYS, END = DRAM + 0x18000000, DRAM + 0x200000000  # a J473-sized window (7.6 GiB)


def test_recoveryos_ramdisk_plans_end_to_end():
    d = Path(SET)
    ramdisk = (d / "arm64eBaseSystem.dmg").read_bytes()
    tc = rgs.merge_trustcaches([d / "trustcache.bin", d / "basesystem-trustcache.bin"])
    adt = (d / "dtree").read_bytes()
    _phys, port = rgs.debug_port(adt)
    _rel, quirks = rgs.xnu_quirks((d / "kernelcache.release.recovery").read_bytes())
    hide = tuple(port) + rgs.STRIP_NODES + (rgs.ERROR_HANDLER,) + rgs.EXCLAVE_NODES \
        + tuple(quirks["hide"])
    bootargs = rgs.ramdisk_bootargs(rgs.DEFAULT_BOOTARGS)
    plan = plan_mod.plan_boot(
        (d / "sptm.bin").read_bytes(), (d / "txm.bin").read_bytes(),
        (d / "kernelcache.release.recovery").read_bytes(), adt, dram_base=DRAM, phys_base=PHYS,
        mem_size=END - PHYS, mem_size_actual=0x200000000, cmdline=bootargs, blob_base=PHYS,
        trustcache=tc, ramdisk=ramdisk, hide_nodes=hide, drop_props=rgs.ROUTES_PROPS,
        os_long_version=(d / "OSLV.txt").read_text().strip())

    # The dmg is written into the window and published so XNU's md driver roots from it.
    rd = [ld for ld in plan.loads if ld.what == "RAMDisk"]
    assert len(rd) == 1 and rd[0].payload == ramdisk
    assert plan.regions["RAMDisk"] == (rd[0].pa, rd[0].total)
    assert plan.top_of_kernel_data >= rd[0].pa + rd[0].total  # XNU keeps the ramdisk's RAM
    root, _ = plan_mod.adt_parse(plan.adt)
    mm = plan_mod.adt_find(root, "chosen/memory-map")
    got = {n: struct.unpack("<QQ", v) for n, v, _f in mm.props if len(v) == 16}
    assert got["RAMDisk"] == plan.regions["RAMDisk"]
    # Both the static and the BaseSystem trust caches reach TXM (two-module container, verbatim).
    tcl = [ld for ld in plan.loads if ld.what == "TrustCache"]
    assert len(tcl) == 1 and tcl[0].payload.startswith(tc)
    assert len(rgs._tc_modules(tc)) == 2
    # Rooted from the ramdisk, not from a media-graph disk image.
    assert "rd=md0" in bootargs.split() and "-nobsdmgroot" not in bootargs.split()
    # Everything fits the window and is laid out without overlap.
    assert plan.blob_end <= END
    spans = sorted((ld.pa, ld.pa + ld.total) for ld in plan.loads)
    for (a0, a1), (b0, b1) in zip(spans, spans[1:]):
        assert a1 <= b0
