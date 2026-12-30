# SPDX-License-Identifier: GPL-2.0-only
"""The HDMI port's display engine, chosen from the ADT (src/display_route.c).

src/display_route.c and src/adt.c are built on the host and run against a binary ADT. The model
ADT has the shape of a single-die T6050 desktop's display path: the DPTX PHY with the DP-to-HDMI
converter (lpdptx-phy0) behind display-crossbar0, whose inputs are dispext0..7 and scodec0; the
internal DCP, whose crossbar endpoint is not one of those inputs, and four external engines,
dcpext0..3, each behind a virtual power gate whose parent is its processor, and the DPTX AUX
engines, which sit on crossbar inputs too. PMGR is a model: the devices the ADT names and which
of them are on.

The route comes from the ADT alone. On the J775c the boot loader may leave only a dummy
framebuffer, the HDMI PHY selecting source 0 and any engine off, so neither what the PHY was left
selecting nor which engine is on may decide it. The harness links no PHY access at all; whether
dptx_phy_init() drives the PHY (dptx_phy_drives()) is modelled from its compatible.

Set AURA_TEST_HDMI_ADT to a raw ADT dump (and AURA_TEST_HDMI_EXPECT to the DCP path expected) to
run the same lookup against a real machine's tree as well.
"""

import os
from pathlib import Path
import re
import shutil
import struct
import subprocess
import sys

import pytest

from adt_host import ROOT, adt_blob, adt_library, strs, u32
from host_compiler import host_cc


XBAR, GPIO = 275, 665
BLOCK = 0x10000000  # the register space of one display subsystem and its engine
INPUTS = strs(*[f"dispext{n}" for n in range(8)], "scodec0")

# PMGR model: id -> (name, virtual, first parent[, second parent]). Ids are the ones the J775c ADT uses.
PMGR = {
    606: ("DISP_CPU_V", True, 153), 153: ("DISP0_CPU", False, 0),
    229: ("DPTX_PHY", False, 0),
    135: ("DPTX0_AUX", False, 0), 136: ("DPTX1_AUX", False, 0),
}
for n, (gate, cpu) in enumerate(((610, 69), (611, 82), (612, 76), (613, 79))):
    PMGR[gate] = (f"DISPEXT{n}_CPU_V", True, cpu)
    PMGR[cpu] = (f"DISPEXT{n}_CPU", False, 0)


def reg(*ranges):
    return b"".join(struct.pack("<QQ", base, size) for base, size in ranges)


def subsystem_reg(block):
    """A display subsystem's windows: its own registers, then the one that holds its engine."""
    return reg((block, 0x4000000), (block + 0x5800000, 0x800000))


def model(external=True, has_disp0=True, hdmi_phys=1, dcp_ep=15, inputs=INPUTS, disp_dart=True,
          twin=None, domains=(0, 0, 0, 0), first=0, phy_compat="dptx-phy,t6050", windows=True):
    arm_io = []
    if has_disp0:
        disp0 = {"compatible": strs("disp0,t605x"), "device_type": strs("display-subsystem"),
                 "reg": subsystem_reg(BLOCK), "iommu-parent": u32(724 + 13)}
        if external:
            disp0["external"] = u32(1)
        arm_io.append({"name": "disp0", "props": disp0})
    arm_io.append({"name": "display-crossbar0", "props": {
        "AAPL,phandle": u32(XBAR), "ufp-endpoints": inputs,
        "dfp-endpoints": strs(*[f"atc{n}" for n in range(8)], "lpdptx-phy0", "lpdptx-phy1")}})
    arm_io.append({"name": "dp2hdmi-gpio0", "props": {"AAPL,phandle": u32(GPIO)}})
    for p in range(hdmi_phys):
        arm_io.append({"name": f"lpdptx-phy{p}", "props": {
            "compatible": strs(phy_compat), "AAPL,phandle": u32(666 + p),
            "dp2hdmi-gpio-parent": u32(GPIO), "dp-switch-parent": u32(XBAR),
            "dp-switch-dfp-endpoint": u32(4), "dp-switch-dfp-domain": u32(0),
            "source-select-offset": u32(1), "power-gates": u32(229)}})
    # The crossbar's DPTX AUX engines sit on inputs too, and are powered
    for n in range(2):
        arm_io.append({"name": f"dptx{n}-aux", "props": {
            "device_type": strs("AAPL,dptx-aux"), "dp-switch-parent": u32(XBAR),
            "dp-switch-ufp-endpoint": u32(5 + n), "power-gates": u32(135 + n)}})
    # A PHY without a converter (a Type-C one) is not the HDMI output
    arm_io.append({"name": "atc0-dpphy", "props": {
        "dp-switch-parent": u32(XBAR), "dp-switch-dfp-endpoint": u32(0)}})
    arm_io.append({"name": "dart-disp0", "props": {"AAPL,phandle": u32(724 + 12)},
                   "children": [{"name": "mapper-disp0",
                                 "props": {"AAPL,phandle": u32(724 + 13)}}]})
    engines = [("dcp", dcp_ep, 606, 724, None, 0)] + [
        (f"dcpext{n}", n, 610 + n, 750 + 15 * n, f"dispext{n}", domains[n])
        for n in range(first, 4)]
    if twin is not None:
        engines.append(("dcpext9", twin, 611, 900, None, 0))
    for i, (name, ep, gate, ph, disp, domain) in enumerate(engines):
        block = BLOCK * (i + 1)
        arm_io.append({"name": name, "props": {
            "AAPL,phandle": u32(ph), "device_type": strs("dcp"),
            "reg": reg((block + 0x5c00000, 0x6c000), (block + 0x5850000, 0x4000)),
            "compatible": strs("iop,ascwrap-v6"), "dp-switch-parent": u32(XBAR),
            "dp-switch-ufp-endpoint": u32(ep), "dp-switch-ufp-port": u32(0),
            "dp-switch-ufp-domain": u32(domain), "power-gates": u32(gate), "clock-gates": u32(gate),
            "iommu-parent": u32(ph + 3, ph + 4)},
            "children": [{"name": f"iop-{name}-nub", "props": {"running": u32(1)}}]})
        arm_io.append({"name": f"dart-{name}", "props": {"AAPL,phandle": u32(ph + 2)},
                       "children": [{"name": f"mapper-{name}",
                                     "props": {"AAPL,phandle": u32(ph + 3)}},
                                    {"name": f"mapper-{name}-exclave",
                                     "props": {"AAPL,phandle": u32(ph + 4)}}]})
        if disp:
            dprops = {"AAPL,phandle": u32(ph + 10), "external": u32(2),
                      "device_type": strs("ext-display-subsystem")}
            if windows:
                dprops["reg"] = subsystem_reg(block)
            if disp_dart:
                dprops["iommu-parent"] = u32(ph + 13, ph + 14)
            arm_io.append({"name": disp, "props": dprops})
            arm_io.append({"name": f"dart-{disp}", "props": {"AAPL,phandle": u32(ph + 12)},
                           "children": [{"name": f"mapper-{disp}",
                                         "props": {"AAPL,phandle": u32(ph + 13)}}]})
    return {"name": "device-tree", "props": {"compatible": strs("J775cAP", "AppleARM")},
            "children": [{"name": "arm-io", "children": arm_io, "props": {
                "#address-cells": u32(2), "#size-cells": u32(2)}}]}


HARNESS = r'''
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "adt.h"
#include "dcp/dptx_phy.h"
#include "display_route.h"
#include "pmgr.h"

void *adt;
static u32 adt_size;
u32 adt_get_size(void)
{
    return adt_size;
}

struct dev { unsigned id; const char *name; int virt; unsigned parent[2]; };
static const struct dev devs[] = { PMGR_DEVS };
static const char *on[] = { POWERED NULL };

static void fill(unsigned die, unsigned id, struct pmgr_gate *g)
{
    memset(g, 0, sizeof(*g));
    g->id = id;
    g->die = die;
    for (size_t i = 0; i < sizeof(devs) / sizeof(devs[0]); i++)
        if (devs[i].id == id) {
            g->found = true;
            g->virt = devs[i].virt;
            g->name = devs[i].name;
            g->parent[0] = devs[i].parent[0];
            g->parent[1] = devs[i].parent[1];
        }
}

int pmgr_adt_gate(const char *path, const char *prop, u32 index, struct pmgr_gate *g)
{
    u32 len;
    int node = adt_path_offset(adt, path);
    const u32 *v = node < 0 ? NULL : adt_getprop(adt, node, prop, &len);
    if (!v || index >= len / 4)
        return -1;
    fill(v[index] >> 16 & 0xff, v[index] & 0xffff, g);
    return 0;
}

int pmgr_device_gate(u8 die, u16 id, struct pmgr_gate *g)
{
    if (!id)
        return -1;
    fill(die, id, g);
    return 0;
}

/* The PHYs dptx_phy_init() drives, by compatible, and nothing else of it */
bool dptx_phy_drives(int node)
{
    static const char *const phys[] = { DPTX_PHYS };
    for (size_t i = 0; i < sizeof(phys) / sizeof(phys[0]); i++)
        if (adt_is_compatible(adt, node, phys[i]))
            return true;
    return false;
}

int pmgr_power_is_on(int die, const char *name)
{
    for (const char **p = on; *p; p++)
        if (!strcmp(*p, name))
            return 1;
    return 0;
}

int main(int argc, char **argv)
{
    FILE *f = fopen(argv[1], "rb");
    static unsigned char blob[4 << 20];
    size_t n = fread(blob, 1, sizeof(blob), f);
    fclose(f);
    adt = blob;
    adt_size = n;

    struct display_route r;
    int ret = display_route_hdmi(&r);
    printf("result=%d\n", ret);
    if (!ret)
        printf("dcp=%s dcp_dart=%s disp_dart=%s phy=%s gpio=%s pmgr=%s alias=%s source=%u die=%u\n",
               r.dcp, r.dcp_dart, r.disp_dart, r.dptx_phy, r.dp2hdmi_gpio, r.pmgr_dev,
               r.dcp_alias, r.source, r.die);
    return 0;
}
'''


def driven_phys():
    """The compatibles dptx_phy_type() accepts, from its source."""
    source = (ROOT / "src/dcp/dptx_phy.c").read_text()
    body = source.split("static int dptx_phy_type(", 1)[1].split("\n}\n", 1)[0]
    phys = re.findall(r'adt_is_compatible\(adt, node, "([^"]+)"\)', body)
    assert "dptx-phy,t8112" in phys and "dptx-phy,t6050" in phys, phys
    return phys


def build(tmp_path, pmgr, powered, harness=HARNESS):
    src = tmp_path / "src"
    src.mkdir(exist_ok=True)
    for f in ("adt.h", "types.h", "pmgr.h", "display_route.c", "display_route.h",
              "dcp/dptx_phy.h"):
        (src / f).parent.mkdir(exist_ok=True)
        shutil.copy(ROOT / "src" / f, src / f)
    # The host's libc stands in for aura's string.h and utils.h printf
    shim = tmp_path / "shim"
    shim.mkdir(exist_ok=True)
    (shim / "string.h").write_text("#include_next <string.h>\n")
    (shim / "utils.h").write_text("#include <stdio.h>\n")
    devs = ",".join('{%d,"%s",%d,{%s}}' % (i, name, virt, ",".join(map(str, parents)))
                    for i, (name, virt, *parents) in pmgr.items())
    on = "".join('"%s",' % p for p in powered)
    phys = ",".join('"%s"' % p for p in driven_phys())
    program = (harness.replace("PMGR_DEVS", devs).replace("POWERED", on)
               .replace("DPTX_PHYS", phys))
    (src / "main.c").write_text(program)
    lib = adt_library(tmp_path)
    exe = tmp_path / "route"
    subprocess.run([*host_cc(), "-std=gnu11", "-g", "-fsanitize=address,undefined",
                    "-fno-sanitize-recover=all", "-Wall", "-Werror", "-Wno-unused-function",
                    "-I", str(shim), "-I", str(src), str(src / "main.c"),
                    str(src / "display_route.c"), str(lib), "-o", str(exe)], check=True)
    return exe


ALL_ON = ["DISP0_CPU", "DPTX0_AUX", "DPTX1_AUX"] + [f"DISPEXT{n}_CPU" for n in range(4)]


def route(tmp_path, tree, powered=ALL_ON, pmgr=PMGR, raw=None):
    exe = build(tmp_path, pmgr, powered)
    adt = tmp_path / "adt.bin"
    adt.write_bytes(raw if raw is not None else adt_blob(tree))
    out = subprocess.run([str(exe), str(adt)], check=True, capture_output=True, text=True).stdout
    lines = dict(kv.split("=", 1) for line in out.splitlines() for kv in line.split(" ")
                 if "=" in kv and not line.startswith("display:"))
    return out, lines


SETUP = r'''
    chip_id = strtoul(argv[2], NULL, 0);
    const display_config_t *c = display_get_config();
    if (c)
        printf("dcp=%s dcp_dart=%s disp_dart=%s phy=%s gpio=%s pmgr=%s alias=%s source=%u die=%u "
               "ports=%u\n",
               c->dcp, c->dcp_dart, c->disp_dart, c->dptx_phy, c->dp2hdmi_gpio, c->pmgr_dev,
               c->dcp_alias, c->dcp_index, c->die, c->num_dptxports);
    return 0;
}
'''


def setup_harness():
    """HARNESS, but it prints display_get_config(): display.c's own choice, with its own tables."""
    display = (ROOT / "src/display.c").read_text()
    chips = re.findall(r"^#define T\d{4}\s+0x[0-9a-f]+$", (ROOT / "src/soc.h").read_text(), re.M)
    config = re.search(r"^typedef struct \{[^}]*\} display_config_t;$",
                       (ROOT / "src/dcp.h").read_text(), re.M)[0]
    chosen = re.findall(r"^static const display_config_t \*\w+ = [^;]+;$", display, re.M)
    for name in ("static const display_config_t *display_hdmi_route_config(void)",
                 "const display_config_t *display_get_config(void)"):
        chosen.append(re.search("^" + re.escape(name) + r"\n\{.*?^\}$", display, re.M | re.S)[0])
    tables = [re.search(rf"^static const display_config_t {name} = \{{.*?^\}};$", display,
                        re.M | re.S)[0]
              for name in sorted(set(re.findall(r"&(display_config_\w+)", "\n".join(chosen))))]
    head = HARNESS.split("    struct display_route r;\n")[0]
    parts = [*chips, config, "static u32 chip_id;", "static bool has_dcp;", *tables, *chosen]
    return head.replace("int main(", "\n".join(parts) + "\n\nint main(") + SETUP


@pytest.fixture(scope="module")
def setup(tmp_path_factory):
    """The display setup of a tree on a chip, as display_get_config() gives it; {} for none."""
    tmp = tmp_path_factory.mktemp("setup")
    exe = build(tmp, PMGR, ALL_ON, setup_harness())

    def run(tree, chip):
        (tmp / "adt.bin").write_bytes(adt_blob(tree))
        out = subprocess.run([str(exe), str(tmp / "adt.bin"), hex(chip)], check=True,
                             capture_output=True, text=True).stdout
        return dict(kv.split("=", 1) for line in out.splitlines() for kv in line.split(" ")
                    if "=" in kv and not line.startswith("display:"))
    return run


def m2_ultra():
    """A Mac Pro or M2 Ultra Mac Studio: only external engines, no disp0 and no dcp."""
    tree = model(first=4)
    arm_io = tree["children"][0]["children"]
    arm_io[:] = [n for n in arm_io if n["name"] not in ("disp0", "dcp")]
    arm_io.append({"name": "dcpext4", "props": {"device_type": strs("dcp")}})
    return tree


def test_the_m2_ultra_gets_the_port_of_die_1(setup):
    """The route cannot tell that these two have no panel, so display.c goes by the chip."""
    assert setup(m2_ultra(), 0x6022) == {
        "dcp": "/arm-io/dcpext4", "dcp_dart": "/arm-io/dart-dcpext4",
        "disp_dart": "/arm-io/dart-dispext4", "phy": "/arm-io/lpdptx-phy1",
        "gpio": "/arm-io/dp2hdmi-gpio1", "pmgr": "DISPEXT0_CPU0", "alias": "dcpext4",
        "source": "1", "die": "1", "ports": "2"}


def test_a_desktop_without_an_internal_engine_gets_no_setup(setup):
    """The same tree on another chip, as the M3 Ultra Mac Studio (J575d) has it."""
    assert setup(m2_ultra(), 0x6032) == {}


def test_a_routed_desktop_gets_what_the_route_says(setup):
    assert setup(model(), 0x6021) == {
        "dcp": "/arm-io/dcpext0", "dcp_dart": "/arm-io/dart-dcpext0",
        "disp_dart": "/arm-io/dart-dispext0", "phy": "/arm-io/lpdptx-phy0",
        "gpio": "/arm-io/dp2hdmi-gpio0", "pmgr": "DISPEXT0_CPU", "alias": "dcpext0",
        "source": "1", "die": "0", "ports": "2"}


def test_a_laptop_gets_the_internal_engine(setup):
    assert setup(model(external=False), 0x6021) == {
        "dcp": "/arm-io/dcp", "dcp_dart": "/arm-io/dart-dcp", "disp_dart": "/arm-io/dart-disp0",
        "phy": "", "gpio": "", "pmgr": "DISP0_CPU0", "alias": "dcp",
        "source": "0", "die": "0", "ports": "0"}


def test_the_lowest_engine_the_crossbar_routes_to_the_phy(tmp_path):
    """As on the J775c's HDMI boot: dummy framebuffer, PHY left on source 0, engines on."""
    out, r = route(tmp_path, model())
    assert r["result"] == "0", out
    assert r["dcp"] == "/arm-io/dcpext0"
    assert r["dcp_dart"] == "/arm-io/dart-dcpext0"
    assert r["disp_dart"] == "/arm-io/dart-dispext0"
    assert r["phy"] == "/arm-io/lpdptx-phy0"
    assert r["gpio"] == "/arm-io/dp2hdmi-gpio0"
    assert r["pmgr"] == "DISPEXT0_CPU"
    assert r["alias"] == "dcpext0"
    # crossbar input 0, plus the PHY's source-select-offset of 1
    assert r["source"] == "1"
    assert r["die"] == "0"


def test_the_internal_engine_on_the_lowest_input(tmp_path):
    """The T8112 mini's port: the internal DCP is on input 0, which the crossbar names dispext0."""
    out, r = route(tmp_path, model(dcp_ep=0, first=1, phy_compat="dptx-phy,t8112"))
    assert r["result"] == "0", out
    assert r["dcp"] == "/arm-io/dcp" and r["dcp_dart"] == "/arm-io/dart-dcp", out
    assert r["disp_dart"] == "/arm-io/dart-disp0", out
    assert r["pmgr"] == "DISP0_CPU" and r["alias"] == "dcp", out


def test_the_processor_is_not_the_first_parent(tmp_path):
    """The M2 Pro mini's macOS 13.2 ADT: the front end first, then the engine's processor."""
    pmgr = {**PMGR, 610: ("DISPEXT0_CPU0-V", True, 72, 69), 72: ("DISPEXT0_FE", False, 0),
            69: ("DISPEXT0_CPU0", False, 0)}
    out, r = route(tmp_path, model(), pmgr=pmgr)
    assert r["result"] == "0", out
    assert r["pmgr"] == "DISPEXT0_CPU0", out


def test_engine_in_no_display_subsystem(tmp_path):
    out, r = route(tmp_path, model(windows=False))
    assert r["result"] == "-2", out


def test_engines_left_off(tmp_path):
    """The engine need not have been left on: dcp_init() powers it."""
    out, r = route(tmp_path, model(), powered=[])
    assert r["result"] == "0", out
    assert r["dcp"] == "/arm-io/dcpext0" and r["pmgr"] == "DISPEXT0_CPU", out


def test_an_engine_on_another_domain_is_skipped(tmp_path):
    out, r = route(tmp_path, model(domains=(1, 0, 0, 0)))
    assert r["result"] == "0", out
    assert r["dcp"] == "/arm-io/dcpext1" and r["source"] == "2" and r["pmgr"] == "DISPEXT1_CPU"


def test_the_lowest_input_present(tmp_path):
    out, r = route(tmp_path, model(first=2))
    assert r["result"] == "0", out
    assert r["dcp"] == "/arm-io/dcpext2" and r["source"] == "3", out


def test_aux_engines_are_not_display_engines(tmp_path):
    """Only the DPTX AUX engines and the internal DCP left: no display engine on the crossbar."""
    out, r = route(tmp_path, model(first=4))
    assert r["result"] == "-5", out


def test_two_engines_on_the_lowest_input(tmp_path):
    out, r = route(tmp_path, model(twin=0))
    assert r["result"] == "-4", out


def test_a_second_engine_on_a_higher_input_is_no_ambiguity(tmp_path):
    out, r = route(tmp_path, model(twin=1))
    assert r["result"] == "0", out
    assert r["dcp"] == "/arm-io/dcpext0", out


def test_internal_panel_keeps_the_internal_engine(tmp_path):
    """A laptop's disp0 has no "external": its panel stays on the internal engine."""
    out, r = route(tmp_path, model(external=False))
    assert r["result"] == "-1", out


def test_desktop_without_disp0_routes_hdmi(tmp_path):
    """A desktop without /arm-io/disp0 (e.g. J873s Mac mini M5 Pro) routes to dcpext0."""
    out, r = route(tmp_path, model(has_disp0=False))
    assert r["result"] == "0", out
    assert r["dcp"] == "/arm-io/dcpext0"
    assert r["dcp_dart"] == "/arm-io/dart-dcpext0"
    assert r["disp_dart"] == "/arm-io/dart-dispext0"
    assert r["phy"] == "/arm-io/lpdptx-phy0"
    assert r["gpio"] == "/arm-io/dp2hdmi-gpio0"
    assert r["pmgr"] == "DISPEXT0_CPU"
    assert r["alias"] == "dcpext0"
    assert r["source"] == "1"
    assert r["die"] == "0"


def test_a_phy_the_driver_does_not_drive(tmp_path):
    """A converter PHY dptx_phy_init() refuses (a T8132 one) keeps the internal engine."""
    out, r = route(tmp_path, model(phy_compat="dptx-phy,t8132"))
    assert r["result"] == "-1", out


def test_no_hdmi_phy(tmp_path):
    out, r = route(tmp_path, model(hdmi_phys=0))
    assert r["result"] == "-1", out


def test_two_hdmi_phys(tmp_path):
    out, r = route(tmp_path, model(hdmi_phys=2))
    assert r["result"] == "-4", out


def test_display_subsystem_without_dart(tmp_path):
    out, r = route(tmp_path, model(disp_dart=False))
    assert r["result"] == "-2", out


def test_unterminated_crossbar_inputs(tmp_path):
    """An engine whose input entry runs off the end of the list is not on the crossbar."""
    out, r = route(tmp_path, model(inputs=INPUTS[:12]))
    assert r["result"] == "0", out
    assert r["dcp"] == "/arm-io/dcpext0", out
    out, r = route(tmp_path, model(inputs=INPUTS[:3]))
    assert r["result"] == "-5", out


def test_display_config_uses_the_route():
    """display_get_config() falls back to the ADT route before the internal engine."""
    src = (ROOT / "src/display.c").read_text()
    body = src[src.index("const display_config_t *display_get_config(void)"):]
    body = body[:body.index("\n}\n")]
    assert "display_hdmi_route_config()" in body
    assert body.index("display_hdmi_route_config()") < body.index("&display_config_m1")


@pytest.mark.skipif(not os.environ.get("AURA_TEST_HDMI_ADT"), reason="no ADT dump given")
def test_real_adt(tmp_path):
    """The lookup on a machine's own ADT, with its PMGR table read by the proxyclient parser."""
    sys.path.insert(0, str(ROOT / "proxyclient"))
    from aura.adt import load_adt

    raw = Path(os.environ["AURA_TEST_HDMI_ADT"]).read_bytes()
    tree = load_adt(raw)
    pmgr = {}
    for d in tree["/arm-io/pmgr"].devices:
        parents = list(d.parents_un.u16id.parents)
        pmgr[d.id2] = (d.name, int(bool(d.flags.no_ps)), parents[0])
    out, r = route(tmp_path, None, [], pmgr=pmgr, raw=raw)
    print(out)
    expect = os.environ.get("AURA_TEST_HDMI_EXPECT")
    if expect:
        assert r.get("dcp") == expect, out
