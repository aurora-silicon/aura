# SPDX-License-Identifier: GPL-2.0-only
"""The HDMI port's display engine, chosen from the ADT (src/display_route.c).

src/display_route.c and src/adt.c are built on the host and run against a binary ADT. The model
ADT has the shape of a single-die T6050 desktop's display path: the DPTX PHY with the DP-to-HDMI
converter (lpdptx-phy0) behind display-crossbar0, whose inputs are dispext0..7 and scodec0; the
internal DCP, whose crossbar endpoint is not one of those inputs, and four external engines,
dcpext0..3, each behind a virtual power gate whose parent is its processor, and the DPTX AUX
engines, which sit on crossbar inputs too. PMGR is a model: the devices the ADT names and which
of them are on. The PHY's inherited source select (dptx_phy_inherited_source()) is a model too.

Set AURA_TEST_HDMI_ADT to a raw ADT dump, AURA_TEST_HDMI_POWERED to the processor names left on
(comma separated) and AURA_TEST_HDMI_SOURCE to the PHY's source to run the same lookup against
a real machine's tree as well.
"""

import os
from pathlib import Path
import shutil
import subprocess
import sys

import pytest

from adt_host import ROOT, adt_blob, adt_library, strs, u32
from host_compiler import host_cc


XBAR, GPIO = 275, 665
INPUTS = strs(*[f"dispext{n}" for n in range(8)], "scodec0")

# PMGR model: id -> (name, virtual, first parent). Ids are the ones the J775c ADT uses.
PMGR = {
    606: ("DISP_CPU_V", True, 153), 153: ("DISP0_CPU", False, 0),
    229: ("DPTX_PHY", False, 0),
    135: ("DPTX0_AUX", False, 0), 136: ("DPTX1_AUX", False, 0),
}
for n, (gate, cpu) in enumerate(((610, 69), (611, 82), (612, 76), (613, 79))):
    PMGR[gate] = (f"DISPEXT{n}_CPU_V", True, cpu)
    PMGR[cpu] = (f"DISPEXT{n}_CPU", False, 0)


def model(external=True, hdmi_phys=1, dcp_ep=15, inputs=INPUTS, disp_dart=True, twin=False):
    arm_io = []
    disp0 = {"compatible": strs("disp0,t605x")}
    if external:
        disp0["external"] = u32(1)
    arm_io.append({"name": "disp0", "props": disp0})
    arm_io.append({"name": "display-crossbar0", "props": {
        "AAPL,phandle": u32(XBAR), "ufp-endpoints": inputs,
        "dfp-endpoints": strs(*[f"atc{n}" for n in range(8)], "lpdptx-phy0", "lpdptx-phy1")}})
    arm_io.append({"name": "dp2hdmi-gpio0", "props": {"AAPL,phandle": u32(GPIO)}})
    for p in range(hdmi_phys):
        arm_io.append({"name": f"lpdptx-phy{p}", "props": {
            "compatible": strs("dptx-phy,t6050"), "AAPL,phandle": u32(666 + p),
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
    engines = [("dcp", dcp_ep, 606, 724, None)] + [
        (f"dcpext{n}", n, 610 + n, 737 + 15 * n, f"dispext{n}") for n in range(4)]
    if twin:
        engines.append(("dcpext9", 1, 611, 900, None))
    for name, ep, gate, ph, disp in engines:
        arm_io.append({"name": name, "props": {
            "AAPL,phandle": u32(ph), "device_type": strs("dcp"),
            "compatible": strs("iop,ascwrap-v6"), "dp-switch-parent": u32(XBAR),
            "dp-switch-ufp-endpoint": u32(ep), "dp-switch-ufp-port": u32(0),
            "power-gates": u32(gate), "clock-gates": u32(gate),
            "iommu-parent": u32(ph + 3, ph + 4)},
            "children": [{"name": f"iop-{name}-nub", "props": {"running": u32(1)}}]})
        arm_io.append({"name": f"dart-{name}", "props": {"AAPL,phandle": u32(ph + 2)},
                       "children": [{"name": f"mapper-{name}",
                                     "props": {"AAPL,phandle": u32(ph + 3)}},
                                    {"name": f"mapper-{name}-exclave",
                                     "props": {"AAPL,phandle": u32(ph + 4)}}]})
        if disp:
            dprops = {"AAPL,phandle": u32(ph + 10), "external": u32(2)}
            if disp_dart:
                dprops["iommu-parent"] = u32(ph + 13, ph + 14)
            arm_io.append({"name": disp, "props": dprops})
            arm_io.append({"name": f"dart-{disp}", "props": {"AAPL,phandle": u32(ph + 12)},
                           "children": [{"name": f"mapper-{disp}",
                                         "props": {"AAPL,phandle": u32(ph + 13)}}]})
    return {"name": "device-tree", "props": {"compatible": strs("J775cAP", "AppleARM")},
            "children": [{"name": "arm-io", "children": arm_io}]}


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

struct dev { unsigned id; const char *name; int virt; unsigned parent; };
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
            g->parent[0] = devs[i].parent;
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

int dptx_phy_inherited_source(const char *path, u32 *source)
{
    if (strcmp(path, "/arm-io/lpdptx-phy0") || SOURCE < 0)
        return -1;
    *source = SOURCE;
    return 0;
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


def build(tmp_path, pmgr, powered, source):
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
    devs = ",".join('{%d,"%s",%d,%d}' % (i, name, virt, parent)
                    for i, (name, virt, parent) in pmgr.items())
    on = "".join('"%s",' % p for p in powered)
    program = HARNESS.replace("PMGR_DEVS", devs).replace("POWERED", on)
    program = program.replace("SOURCE", f"({source})")
    (src / "main.c").write_text(program)
    lib = adt_library(tmp_path)
    exe = tmp_path / "route"
    subprocess.run([*host_cc(), "-std=gnu11", "-g", "-fsanitize=address,undefined",
                    "-fno-sanitize-recover=all", "-Wall", "-Werror", "-Wno-unused-function",
                    "-I", str(shim), "-I", str(src), str(src / "main.c"),
                    str(src / "display_route.c"), str(lib), "-o", str(exe)], check=True)
    return exe


ALL_ON = ["DISP0_CPU", "DPTX0_AUX", "DPTX1_AUX"] + [f"DISPEXT{n}_CPU" for n in range(4)]


def route(tmp_path, tree, powered=ALL_ON, source=2, pmgr=PMGR, raw=None):
    exe = build(tmp_path, pmgr, powered, source)
    adt = tmp_path / "adt.bin"
    adt.write_bytes(raw if raw is not None else adt_blob(tree))
    out = subprocess.run([str(exe), str(adt)], check=True, capture_output=True, text=True).stdout
    lines = dict(kv.split("=", 1) for line in out.splitlines() for kv in line.split(" ")
                 if "=" in kv and not line.startswith("display:"))
    return out, lines


def test_the_engine_on_the_phys_source(tmp_path):
    """Every engine is on, as the J775c's boot loader leaves them: the PHY's source decides."""
    out, r = route(tmp_path, model())
    assert r["result"] == "0", out
    assert r["dcp"] == "/arm-io/dcpext1"
    assert r["dcp_dart"] == "/arm-io/dart-dcpext1"
    assert r["disp_dart"] == "/arm-io/dart-dispext1"
    assert r["phy"] == "/arm-io/lpdptx-phy0"
    assert r["gpio"] == "/arm-io/dp2hdmi-gpio0"
    assert r["pmgr"] == "DISPEXT1_CPU"
    assert r["alias"] == "dcpext1"
    # crossbar input 1, plus the PHY's source-select-offset of 1
    assert r["source"] == "2"
    assert r["die"] == "0"


def test_another_source(tmp_path):
    out, r = route(tmp_path, model(), source=4)
    assert r["result"] == "0", out
    assert r["dcp"] == "/arm-io/dcpext3" and r["source"] == "4" and r["pmgr"] == "DISPEXT3_CPU"


def test_phy_not_driven(tmp_path):
    """A PHY that does not respond was not driven: no route, the internal engine stays."""
    out, r = route(tmp_path, model(), source=-1)
    assert r["result"] == "-3", out


def test_engine_on_the_source_is_off(tmp_path):
    out, r = route(tmp_path, model(), powered=["DISPEXT0_CPU", "DISPEXT2_CPU"])
    assert r["result"] == "-3", out


def test_source_below_the_offset(tmp_path):
    out, r = route(tmp_path, model(), source=0)
    assert r["result"] == "-5", out


def test_aux_engines_are_not_display_engines(tmp_path):
    """A source on a DPTX AUX engine's input is no display engine's."""
    out, r = route(tmp_path, model(), source=6)
    assert r["result"] == "-5", out


def test_the_internal_engine_is_not_on_the_crossbar(tmp_path):
    """The internal DCP's endpoint (15) is none of the crossbar's inputs."""
    out, r = route(tmp_path, model(), source=16)
    assert r["result"] == "-5", out


def test_two_engines_on_one_input(tmp_path):
    out, r = route(tmp_path, model(twin=True))
    assert r["result"] == "-4", out


def test_internal_panel_keeps_the_internal_engine(tmp_path):
    """A laptop's disp0 has no "external": its panel stays on the internal engine."""
    out, r = route(tmp_path, model(external=False))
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
    powered = os.environ.get("AURA_TEST_HDMI_POWERED", "").split(",")
    source = int(os.environ.get("AURA_TEST_HDMI_SOURCE", "-1"))
    out, r = route(tmp_path, None, [p for p in powered if p], source=source, pmgr=pmgr, raw=raw)
    print(out)
    expect = os.environ.get("AURA_TEST_HDMI_EXPECT")
    if expect:
        assert r.get("dcp") == expect, out
