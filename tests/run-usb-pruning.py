#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Run the production USB and CIO pruning passes against synthetic ADTs and real FDTs.

Requires a host C compiler, dtc and fdtget. Uses the bundled libfdt.
"""
import os
import shlex
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
HARNESS, MAIN = (ROOT / "tests/usb_pruning_host.c").read_text().split("/* PRODUCTION ROUTINE */")
source = (ROOT / "src/kboot.c").read_text()
start = source.index("static bool dt_port_available(")
end = source.index("\n__attribute__", start)


def check(t, nodes, expected, present=2, root=""):
    dts = """
/dts-v1/;
/ {
    #address-cells = <2>;
    #size-cells = <2>;
    soc {
        #address-cells = <2>;
        #size-cells = <2>;
        ranges;
        phy: phy@703000000 { reg = <7 0x03000000 0 0x1000>; #phy-cells = <1>; };
        dart: iommu@702f00000 { reg = <7 0x02f00000 0 0x1000>; #iommu-cells = <1>; };
""" + nodes + """
    };
""" + root + """
};
"""
    subprocess.run(["dtc", "-q", "-I", "dts", "-O", "dtb", "-o", str(t / "in.dtb"), "-"],
                   input=dts, text=True, check=True)
    subprocess.run([str(t / "test"), str(t / "in.dtb"), str(t / "out.dtb"), str(present)],
                   check=True)
    for node, status in expected.items():
        path = node if node.startswith("/") else "/soc/" + node
        got = subprocess.run(["fdtget", "-t", "s", "-d", "absent", str(t / "out.dtb"),
                              path, "status"], check=True,
                             capture_output=True, text=True).stdout.strip()
        assert got == status, (node, status, got, present, nodes)


PHY, DART = "phy@703000000", "iommu@702f00000"
DRD, OTG, CIO = "usb@702280000", "usb@702100000", "cio@701ac0000"
usb = """
        usb@702280000 {
            reg = <7 0x02280000 0 0x1000>;
            phys = <&phy 3>;
            iommus = <&dart 0>;
        };
"""
cio = """
        cio@701ac0000 {
            reg = <7 0x01ac0000 0 0x1000>;
            phys = <&phy 2>;
            cdart: iommu { #iommu-cells = <1>; };
            nhi { iommus = <&cdart 1>, <&cdart 2>; };
        };
"""

with tempfile.TemporaryDirectory(prefix="aura-usb-pruning-") as tmp:
    t = Path(tmp)
    (t / "test.c").write_text(HARNESS + source[start:end] + MAIN)
    sources = ("fdt", "fdt_addresses", "fdt_check", "fdt_empty_tree", "fdt_ro",
               "fdt_rw", "fdt_strerror", "fdt_sw", "fdt_wip")
    subprocess.run([*shlex.split(os.environ.get("CC", "cc")), "-std=gnu11",
                    "-I", str(ROOT / "src"), str(t / "test.c"), str(ROOT / "src/devicetree.c"),
                    *(str(ROOT / f"src/libfdt/{name}.c") for name in sources),
                    "-o", str(t / "test")], check=True)
    for state in ("disabled", "reserved", "fail", "fail-phy", None, "okay", "ok"):
        status = f'status = "{state}";' if state else ""
        otg = """
        usb@702100000 {
            reg = <7 0x02100000 0 0x1000>;
            phys = <&phy 3>;
            iommus = <&dart 0>;
        """ + status + "};"
        available = state in (None, "okay", "ok")
        result = "disabled" if available else state
        # The missing OTG shares both suppliers with a live DRD.
        check(t, usb + otg, {OTG: result, DRD: "absent", PHY: "absent", DART: "absent"})
        # No other user. Only actually pruning the OTG can withdraw its suppliers.
        unused = "disabled" if available else "absent"
        check(t, otg, {OTG: result, PHY: unused, DART: unused})

    # First both ADT entries exist. Remove the router, then the DRD too.
    for present in (2, 1, 0):
        router = "absent" if present == 2 else "disabled"
        controller = "absent" if present else "disabled"
        check(t, cio + usb, {CIO: router, CIO + "/iommu": router, CIO + "/nhi": router,
                            DRD: controller, PHY: controller, DART: controller}, present)

    # Some boards have root controllers alongside /soc. Others have both an
    # addressed SoC and a separate /soc. Neither sibling may hide the other.
    addressed = """
    soc@700000000 {
        #address-cells = <2>;
        #size-cells = <2>;
        ranges;
    """ + cio + "};"
    for present in (0, 2):
        state = "absent" if present else "disabled"
        check(t, "", {"/" + DRD: state, "/" + CIO: state, PHY: state, DART: state},
              present, root=usb + cio)
        check(t, usb, {DRD: state, "/soc@700000000/" + CIO: state, PHY: state, DART: state},
              present, root=addressed)

    # A disabled bus must stay unchanged. Unrelated USB descendants are not DRDs.
    check(t, "hub { " + usb + " };",
          {"hub/" + DRD: "absent", "/soc@700000000/" + CIO: "absent"}, 0,
          root=addressed.replace("ranges;", 'ranges; status = "disabled";'))

    # A different subsystem can keep either provider alive. Skip unavailable subtrees.
    check(t, usb + """
        dp: dp-phy { #phy-cells = <0>; };
        display { phys = <&dp>, <&phy 6>; };
        pci { iommu-map = <0 &dart 2 1>; };
    """, {PHY: "absent", DART: "absent"}, 0)
    check(t, usb + """
        bus { status = "disabled"; child { phys = <&phy 1>; iommus = <&dart 3>; }; };
    """, {PHY: "disabled", DART: "disabled"}, 0)

    # A SID that happens to equal the pending phandle is not a reference to it.
    check(t, usb + """
        other: other-iommu { #iommu-cells = <1>; };
        child { iommus = <&other &dart>; };
    """, {PHY: "disabled", DART: "disabled"}, 0)

    # An incomplete live specifier cannot establish that the provider is unused.
    check(t, usb + """
        child { iommus = <&dart>; };
    """, {DART: "absent"}, 0)

print("PASS: USB and CIO pruning preserves live suppliers and disables private ones")
