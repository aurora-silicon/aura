# SPDX-License-Identifier: MIT
"""The description of a DCP handed on running (kboot.c dt_publish_live_rtkit()).

dt_publish_live_rtkit() and the reserved-memory helpers it calls are copied out of src/kboot.c
unchanged and run against in-tree libfdt on a small device tree. The RTKit session is a fixed
stand-in with the shape the M2 Mac mini's dcpext hands on: a firmware-placed crashlog and two
loader-owned buffers (syslog, ioreport).

Checked: the description lands on the DCP's node even though the buffer reservations move the
tree first, with the RTKit handoff properties other handed-over co-processors use
(apple,rtkit-handoff "dcp-live-v1", apple,rtkit-buffers in <ep dva_hi dva_lo size is_mapped>
tuples) plus apple,rtkit-version and apple,rtkit-epmap; every loader-owned buffer gets a
no-map reserved-memory region whose iommu-addresses name the DCP and the buffer's IOVA, referenced from
the DCP's memory-region; a firmware-placed buffer has is_mapped 1 and gets a region only when no
no-map region the DCP's memory-region names holds it (then the whole 16K pages it touches, as for
the T6050 external DCPs' OSLog buffer of 0x5ff8 bytes); and a loader-owned
buffer outside the reserved range, or not in whole 16K pages, fails the boot (the DCP is already
running and DMAs into it) without describing anything.

The session reaches dt_publish_live_rtkit() through display.c's display_live_rtkit_state(), also
copied unchanged with the record layout of display.h and rtkit.h. In an installed Stage 1 ->
Stage 2 chain the stage that handed the DCP on is not the one that boots the kernel: Stage 1's
display_live_rtkit_record() makes the record chainload.c passes on in /chosen
(test_chainload_run_base.py checks where it lands and that the receiver must advertise
CHAINLOAD_HDR_F_LIVE_RTKIT) and Stage 2 publishes from it. Checked: the tree Stage 2 produces from
the record is the one the handing stage itself produces; the same buffer checks stop its boot; a
record that is missing, of another size or version, names another DCP, has unknown buffer flags,
a used slot past n_buffers or an address range that wraps, or is otherwise malformed, stops the
boot without describing anything. A session the handing stage could not describe (a crashed IOP
or an incomplete endpoint map) fails closed: that stage makes no record and stops its own Linux
boot, and a record without a session, as the first version of this code passed one on, stops the
chained stage's boot.
"""
from pathlib import Path
import os
import subprocess

import pytest

SOURCE = Path(os.environ.get("AURA_SOURCE", Path(__file__).resolve().parents[2]))

FUNCTIONS = (
    "static int dt_device_set_reserved_mem(int node, const char *name, uint32_t phandle, u64 iova,",
    "static int dt_get_or_add_reserved_mem(const char *node_name, const char *compat, bool nomap,",
    "static int dt_device_add_mem_region(const char *alias, uint32_t phandle, const char *name)",
    "static int dt_reserve_live_rtkit_buffer(const char *path, const char *alias,",
    "static bool dt_live_rtkit_covered(const char *path, u64 phys, u64 size)",
    "static int dt_publish_one_live_rtkit(const struct rtkit_live_state *st, const char *alias,",
    "static int dt_publish_live_rtkit(u64 lo, u64 hi)",
)

DISPLAY_FUNCTIONS = (
    "int display_live_rtkit_record(struct display_live_rtkit_record *rec)",
    "static int display_parse_live_rtkit_record(const void *prop, u32 len,",
    "const struct rtkit_live_state *display_local_live_rtkit_state(const char **alias)",
    "const struct rtkit_live_state *display_inherited_live_rtkit_state(const char **alias)",
    "const struct rtkit_live_state *display_live_rtkit_state(const char **alias)",
    "const char *display_scanout_dcp(void)",
)

HARNESS = r'''
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "libfdt.h"
typedef uint8_t u8;
typedef uint32_t u32;
typedef uint64_t u64;
#define BIT(x) (1UL << (x))
#define SZ_16K 0x4000
#define T8103 0x8103
static u32 chip_id;
#define ALIGN_UP(x, a) (((x) + ((a) - 1)) & ~((a) - 1))
@LAYOUT@
#define bail(...) do { printf(__VA_ARGS__); return -1; } while (0)
static void *dt;
static struct rtkit_live_state session = {
    12, {0x11f, 0x821fff}, 3,
    {{1, 0, 0x802424000, 0x9e5010000, 0x10000},
     {2, 1, 0x810004000, 0x80696c000, 0x4000},
     {4, 1, 0x810000000, 0x80695c000, 0x4000}}};

/* What display.c sees: this stage's own hand-on, or the private ADT an earlier stage left. */
typedef struct { const char *dcp; const char dcp_alias[8]; } display_config_t;
static const display_config_t config = {"/arm-io/dcpext0", "dcpext"};
static const char *display_scanout;
static bool handed_on, described = true, inherited;
static u8 chosen_prop[2 * sizeof(struct display_live_rtkit_record)];
static u32 chosen_len;
static bool have_prop;
static void *adt = chosen_prop;
static const display_config_t *display_get_config(void) { return &config; }
static bool dcp_handed_on_live(void) { return handed_on; }
static bool display_handed_on_live(void) { return handed_on; }
static const struct rtkit_live_state *dcp_live_rtkit_state(void)
{
    return handed_on && described ? &session : NULL;
}
static bool display_inherited_live_heap(u64 *start) { (void)start; return inherited; }
static int adt_path_offset(const void *tree, const char *path)
{
    if (tree != adt)
        return -1;
    if (!strcmp(path, "/chosen"))
        return 8;
    if (chip_id == T8103 && (!strcmp(path, "/arm-io/dcp") || !strcmp(path, "/arm-io/dcpext")))
        return 16;
    return -1;
}
static const void *adt_getprop(const void *tree, int node, const char *name, u32 *len)
{
    if (tree != adt || node != 8 || strcmp(name, DISPLAY_LIVE_RTKIT_ADT_PROP) || !have_prop)
        return NULL;
    *len = chosen_len;
    return chosen_prop;
}
@DISPLAY_FUNCTIONS@
static int dt_reserve_live_rtkit_buffer(const char *path, const char *alias,
                                        const struct rtkit_live_buffer *b);
@FUNCTIONS@

/* Stage 1 hands the DCP on and records it; the stage under test only inherits the record. */
static int chain(const char *how)
{
    struct display_live_rtkit_record rec;
    handed_on = true;
    described = strcmp(how, "chain-undescribed");
    if (display_live_rtkit_record(&rec) < 0) {
        printf("sender: no record\n");
        return -1;
    }
    handed_on = false;
    inherited = true;
    /* Nothing of Stage 1 but the record survives the chainload */
    memset(&session, 0xee, sizeof(session));

    have_prop = strcmp(how, "chain-missing");
    chosen_len = sizeof(rec);
    if (!strcmp(how, "chain-short"))
        chosen_len -= sizeof(struct rtkit_live_buffer);
    else if (!strcmp(how, "chain-long"))
        chosen_len += 4;
    else if (!strcmp(how, "chain-version"))
        rec.version++;
    else if (!strcmp(how, "chain-size"))
        rec.size -= 4;
    else if (!strcmp(how, "chain-reserved"))
        rec.reserved[0] = 1;
    else if (!strcmp(how, "chain-reserved1"))
        rec.reserved[1] = 2;
    else if (!strcmp(how, "chain-unterminated"))
        memset(rec.alias, 'd', sizeof(rec.alias));
    else if (!strcmp(how, "chain-noalias"))
        rec.alias[0] = 0;
    else if (!strcmp(how, "chain-otheralias"))
        strcpy(rec.alias, "dcp");
    else if (!strcmp(how, "chain-buffers"))
        rec.rtkit.n_buffers = RTKIT_LIVE_MAX_BUFFERS + 1;
    else if (!strcmp(how, "chain-bufflags"))
        rec.rtkit.buffers[0].flags |= 2;
    else if (!strcmp(how, "chain-unused"))
        rec.rtkit.buffers[rec.rtkit.n_buffers].ep = 5;
    else if (!strcmp(how, "chain-iova"))
        rec.rtkit.buffers[0].iova = UINT64_MAX - 0xfff;
    else if (!strcmp(how, "chain-phys"))
        rec.rtkit.buffers[0].phys = UINT64_MAX - 0xfff;
    else if (!strcmp(how, "chain-nosession")) {
        /* What the first version passed on for a session it could not describe */
        memset(&rec, 0, sizeof(rec));
        rec.version = DISPLAY_LIVE_RTKIT_VERSION;
        rec.size = sizeof(rec);
    }
    memcpy(chosen_prop, &rec, sizeof(rec));
    return 0;
}

int main(int argc, char **argv)
{
    static char in[1 << 16];
    FILE *f = fopen(argv[1], "rb");
    size_t n = fread(in, 1, sizeof(in), f);
    fclose(f);
    (void)n;
    /* The local and chained DTBs are compared byte for byte, including unused space. */
    dt = calloc(1, 1 << 20);
    if (!dt || fdt_open_into(in, dt, 1 << 20))
        return 2;
    if (strcmp(argv[5], "-")) /* move the syslog buffer */
        session.buffers[1].phys = strtoull(argv[5], NULL, 0);
    if (!strcmp(argv[6], "local"))
        handed_on = true;
    else if (!strncmp(argv[6], "local-oslog", 11)) {
        /* T6050 dcpext: the firmware places its OSLog buffer, sized in bytes, outside the DT */
        handed_on = true;
        session.buffers[session.n_buffers++] = (struct rtkit_live_buffer){
            8, 0, 0x8039b4000, !strcmp(argv[6], "local-oslog-skew") ? 0x9fd71dd000 : 0x9fd71dc000,
            0x5ff8};
    }
    else if (!strcmp(argv[6], "local-undescribed"))
        handed_on = true, described = false;
    else if (!strcmp(argv[6], "scanout-local")) {
        display_scanout = "/arm-io/dcpext1";
        if (chain("chain") < 0)
            return 4;
    } else if (!strcmp(argv[6], "scanout-t8103-mismatch")) {
        chip_id = T8103;
        if (chain("chain-otheralias") < 0)
            return 4;
    } else if (!strcmp(argv[6], "scanout-none")) {
        handed_on = false;
        inherited = false;
    } else if (chain(argv[6]) < 0)
        return 4;
    const char *scanout = display_scanout_dcp();
    printf("scanout_dcp=%s\n", scanout ? scanout : "(null)");
    int ret = dt_publish_live_rtkit(strtoull(argv[3], NULL, 0), strtoull(argv[4], NULL, 0));
    if (fdt_check_full(dt, fdt_totalsize(dt)))
        return 3;
    f = fopen(argv[2], "wb");
    fwrite(dt, 1, fdt_totalsize(dt), f);
    fclose(f);
    return ret ? 1 : 0;
}
'''

# The DCP node sits after /reserved-memory, so adding regions there moves it.
DTS = """/dts-v1/;
/ {
	#address-cells = <2>;
	#size-cells = <2>;
	aliases { dcpext = "/soc/dcp@271c00000"; };
	reserved-memory {
		#address-cells = <2>;
		#size-cells = <2>;
		ranges;
	};
	soc {
		#address-cells = <2>;
		#size-cells = <2>;
		dart: iommu@27130c000 { reg = <0x2 0x7130c000 0x0 0x4000>; #iommu-cells = <1>; };
		dcp@271c00000 {
			reg = <0x2 0x71c00000 0x0 0x4000>;
			iommus = <&dart 5>;
		};
	};
};
"""


def _fdt_cells(dtb, path, prop):
    out = subprocess.run(["fdtget", "-t", "x", str(dtb), path, prop], capture_output=True,
                         text=True)
    return [int(x, 16) for x in out.stdout.split()] if out.returncode == 0 else None


def _fdt_strings(dtb, path, prop):
    out = subprocess.run(["fdtget", "-t", "s", str(dtb), path, prop], capture_output=True,
                         text=True)
    return out.stdout.split() if out.returncode == 0 else None


def _between(text, start, end):
    start = text.index(start)
    return text[start:text.index(end, start)]


def _functions(text, heads):
    bodies = []
    for head in heads:
        # the definition, not a forward declaration: the first of '{' and ';' after it is '{'
        start = text.index(head)
        while text.index(";", start) < text.index("{", start):
            start = text.index(head, start + 1)
        end = text.index("\n}\n", start) + 3
        bodies.append(text[start:end])
    return "\n".join(bodies)


def _publish(harness, name, mode, lo="0x806000000", hi="0x807000000", syslog="-", dtb=None):
    exe, in_dtb, tmp = harness
    out = tmp / (name + ".dtb")
    run = subprocess.run([str(exe), str(dtb or in_dtb), str(out), lo, hi, syslog, mode],
                         capture_output=True, text=True)
    return run, out


def _undescribed(out):
    dcp = "/soc/dcp@271c00000"
    return all(_fdt_cells(out, dcp, prop) is None
               for prop in ("apple,rtkit-handoff", "apple,rtkit-buffers", "apple,rtkit-version",
                            "apple,rtkit-epmap", "memory-region"))


@pytest.fixture(scope="module")
def harness(tmp_path_factory):
    for tool in ("cc", "dtc", "fdtget"):
        if subprocess.run(["sh", "-c", "command -v " + tool], capture_output=True).returncode:
            pytest.skip(tool + " not available")
    tmp = tmp_path_factory.mktemp("live_rtkit")
    code = tmp / "live.c"
    rtkit_h = (SOURCE / "src/rtkit.h").read_text()
    display_h = (SOURCE / "src/display.h").read_text()
    display_c = (SOURCE / "src/display.c").read_text()
    layout = (_between(rtkit_h, "#define RTKIT_LIVE_MAX_BUFFERS", "bool rtkit_get_live_state(") +
              _between(display_h, "#define DISPLAY_LIVE_RTKIT_ADT_PROP",
                       "int display_live_rtkit_record(") +
              _between(display_c, "_Static_assert(sizeof(struct display_live_rtkit_record)",
                       "/*\n * The record of the DCP this stage handed on running"))
    code.write_text(HARNESS.replace("@LAYOUT@", layout)
                    .replace("@DISPLAY_FUNCTIONS@", _functions(display_c, DISPLAY_FUNCTIONS))
                    .replace("@FUNCTIONS@", _functions((SOURCE / "src/kboot.c").read_text(),
                                                       FUNCTIONS)))
    libfdt = SOURCE / "src/libfdt"
    exe = tmp / "live"
    subprocess.run(["cc", "-std=gnu11", "-O1", "-g", "-Wall", "-Wno-unused-function",
                    "-I", str(libfdt), str(code)] +
                   [str(libfdt / f) for f in ("fdt.c", "fdt_ro.c", "fdt_rw.c", "fdt_wip.c",
                                              "fdt_sw.c", "fdt_strerror.c", "fdt_check.c")] +
                   ["-o", str(exe)], check=True)
    dts = tmp / "in.dts"
    dts.write_text(DTS)
    dtb = tmp / "in.dtb"
    subprocess.run(["dtc", "-q", "-I", "dts", "-O", "dtb", "-o", str(dtb), str(dts)], check=True)
    return exe, dtb, tmp


def test_description_and_buffer_regions(harness):
    run, out = _publish(harness, "ok", "local")
    assert run.returncode == 0, run.stdout
    dcp = "/soc/dcp@271c00000"
    assert _fdt_strings(out, dcp, "apple,rtkit-handoff") == ["dcp-live-v1"]
    assert _fdt_cells(out, dcp, "apple,rtkit-version") == [12]
    assert _fdt_cells(out, dcp, "apple,rtkit-epmap") == [0x11f, 0x821fff, 0, 0, 0, 0, 0, 0]
    assert _fdt_cells(out, dcp, "apple,rtkit-buffers") == [
        1, 0x8, 0x02424000, 0x10000, 1,
        2, 0x8, 0x10004000, 0x4000, 0,
        4, 0x8, 0x10000000, 0x4000, 0]
    assert _fdt_cells(out, dcp, "apple,rtkit-live") is None
    assert _fdt_cells(out, dcp, "apple,rtkit-live-buffers") is None
    phandle = _fdt_cells(out, dcp, "phandle")
    assert phandle and phandle[0]
    assert _fdt_strings(out, dcp, "memory-region-names") == ["rtkit-ep2", "rtkit-ep4", "rtkit-ep1"]
    regions = _fdt_cells(out, dcp, "memory-region")
    assert regions and len(regions) == 3
    for ep, iova, phys in ((2, 0x810004000, 0x80696c000), (4, 0x810000000, 0x80695c000)):
        node = "/reserved-memory/dcpext-rtkit-ep%d@%x" % (ep, phys)
        assert _fdt_cells(out, node, "reg") == [phys >> 32, phys & 0xffffffff, 0, 0x4000]
        assert _fdt_cells(out, node, "iommu-addresses") == [phandle[0], iova >> 32,
                                                             iova & 0xffffffff, 0, 0x4000]
        assert _fdt_cells(out, node, "phandle")[0] in regions
        # no-map: the kernel maps the pages write-combined, never also in its linear map
        assert _fdt_cells(out, node, "no-map") == []
    # The DT here has no carveout for the firmware-placed crashlog: it gets one of its own
    node = "/reserved-memory/dcpext-rtkit-ep1@9e5010000"
    assert _fdt_cells(out, node, "reg") == [0x9, 0xe5010000, 0, 0x10000]
    assert _fdt_cells(out, node, "iommu-addresses") == [phandle[0], 0x8, 0x02424000, 0, 0x10000]
    assert _fdt_cells(out, node, "no-map") == []
    assert _fdt_cells(out, node, "phandle")[0] in regions


def _carveout_dtb(harness):
    # A DT that describes the firmware's dcp_data carveout holding the crashlog
    exe, dtb, tmp = harness
    dts = tmp / "carveout.dts"
    dts.write_text(DTS.replace("ranges;\n", "ranges;\n\t\tdcp_data: dcp-data@9e5000000 {\n"
                               "\t\t\treg = <0x9 0xe5000000 0x0 0x300000>;\n\t\t\tno-map;\n"
                               "\t\t};\n")
                   .replace("iommus = <&dart 5>;",
                            "iommus = <&dart 5>;\n\t\t\tmemory-region = <&dcp_data>;\n"
                            "\t\t\tmemory-region-names = \"dcp_data\";"))
    out = tmp / "carveout.dtb.in"
    subprocess.run(["dtc", "-q", "-I", "dts", "-O", "dtb", "-o", str(out), str(dts)], check=True)
    return out


def test_firmware_buffer_in_a_carveout_gets_no_region(harness):
    run, out = _publish(harness, "carveout", "local", dtb=_carveout_dtb(harness))
    assert run.returncode == 0, run.stdout
    dcp = "/soc/dcp@271c00000"
    assert _fdt_cells(out, dcp, "apple,rtkit-buffers")[:5] == [1, 0x8, 0x02424000, 0x10000, 1]
    assert _fdt_strings(out, dcp, "memory-region-names") == ["dcp_data", "rtkit-ep2", "rtkit-ep4"]
    assert _fdt_cells(out, "/reserved-memory/dcpext-rtkit-ep1@9e5010000", "reg") is None


def test_firmware_oslog_outside_the_dt_gets_its_pages(harness):
    run, out = _publish(harness, "oslog", "local-oslog", dtb=_carveout_dtb(harness))
    assert run.returncode == 0, run.stdout
    dcp = "/soc/dcp@271c00000"
    # Published as the firmware gave it: OSLog states its size in bytes
    assert _fdt_cells(out, dcp, "apple,rtkit-buffers")[15:] == [8, 0x8, 0x039b4000, 0x5ff8, 1]
    assert _fdt_strings(out, dcp, "memory-region-names") == [
        "dcp_data", "rtkit-ep2", "rtkit-ep4", "rtkit-ep8"]
    phandle = _fdt_cells(out, dcp, "phandle")[0]
    node = "/reserved-memory/dcpext-rtkit-ep8@9fd71dc000"
    assert _fdt_cells(out, node, "reg") == [0x9f, 0xd71dc000, 0, 0x8000]
    assert _fdt_cells(out, node, "iommu-addresses") == [phandle, 0x8, 0x039b4000, 0, 0x8000]
    assert _fdt_cells(out, node, "no-map") == []
    assert _fdt_cells(out, node, "phandle")[0] in _fdt_cells(out, dcp, "memory-region")


def test_firmware_buffer_its_pages_cannot_map_fails_the_boot(harness):
    # The buffer's pages would not start at the IOVA of the page that holds its IOVA
    run, out = _publish(harness, "oslog-skew", "local-oslog-skew", dtb=_carveout_dtb(harness))
    assert run.returncode == 1, run.stdout
    assert ("buffer ep 8 [0x9fd71dd000+0x5ff8) at IOVA 0x8039b4000 cannot be given a region"
            in run.stdout)
    assert _fdt_cells(out, "/soc/dcp@271c00000", "apple,rtkit-handoff") is None
    assert _fdt_strings(out, "/soc/dcp@271c00000", "memory-region-names") == ["dcp_data"]


def test_unreserved_owned_buffer_fails_the_boot(harness):
    # The reserved range misses the syslog buffer
    run, out = _publish(harness, "unreserved", "local", "0x80695c000", "0x806960000")
    assert run.returncode == 1, run.stdout
    assert "buffer ep 2 [0x80696c000+0x4000) outside [0x80695c000, 0x806960000)" in run.stdout
    assert _fdt_cells(out, "/soc/dcp@271c00000", "apple,rtkit-handoff") is None
    assert _fdt_cells(out, "/soc/dcp@271c00000", "memory-region") is None


def test_missing_node_fails_the_boot(harness):
    exe, dtb, tmp = harness
    nodts = tmp / "nonode.dts"
    nodts.write_text(DTS.replace('dcpext = "/soc/dcp@271c00000";', 'dcpext = "/soc/dcp@0";'))
    nodtb = tmp / "nonode.dtb.in"
    subprocess.run(["dtc", "-q", "-I", "dts", "-O", "dtb", "-o", str(nodtb), str(nodts)],
                   check=True)
    run, out = _publish(harness, "nonode", "local", dtb=nodtb)
    assert run.returncode == 1, run.stdout
    assert "no node for alias dcpext" in run.stdout


def test_unaligned_owned_buffer_fails_the_boot(harness):
    # A no-map region that is not whole pages would unmap the kernel's neighbouring pages too
    run, out = _publish(harness, "unaligned", "local", syslog="0x80696e000")
    assert run.returncode == 1, run.stdout
    assert "buffer ep 2 [0x80696e000+0x4000) not 16K aligned" in run.stdout
    assert _fdt_cells(out, "/soc/dcp@271c00000", "apple,rtkit-handoff") is None
    assert _fdt_cells(out, "/soc/dcp@271c00000", "memory-region") is None


def test_chained_stage_publishes_the_record_like_the_handing_stage(harness):
    local, local_out = _publish(harness, "local", "local")
    chain, chain_out = _publish(harness, "chain", "chain")
    assert local.returncode == 0 and chain.returncode == 0, local.stdout + chain.stdout
    assert _fdt_strings(chain_out, "/soc/dcp@271c00000", "apple,rtkit-handoff") == ["dcp-live-v1"]
    assert _fdt_strings(chain_out, "/soc/dcp@271c00000",
                        "memory-region-names") == ["rtkit-ep2", "rtkit-ep4", "rtkit-ep1"]
    assert _fdt_cells(chain_out, "/reserved-memory/dcpext-rtkit-ep2@80696c000",
                      "iommu-addresses")[1:] == [0x8, 0x10004000, 0, 0x4000]
    assert chain_out.read_bytes() == local_out.read_bytes()


def test_chained_stage_applies_the_buffer_checks(harness):
    run, out = _publish(harness, "chain-unreserved", "chain", "0x80695c000", "0x806960000")
    assert run.returncode == 1, run.stdout
    assert "buffer ep 2 [0x80696c000+0x4000) outside [0x80695c000, 0x806960000)" in run.stdout
    assert _undescribed(out)
    run, out = _publish(harness, "chain-unaligned", "chain", syslog="0x80696e000")
    assert run.returncode == 1, run.stdout
    assert "buffer ep 2 [0x80696e000+0x4000) not 16K aligned" in run.stdout
    assert _undescribed(out)


@pytest.mark.parametrize("how", ["missing", "short", "long", "version", "size", "reserved",
                                 "reserved1", "unterminated", "noalias", "otheralias", "buffers",
                                 "bufflags", "unused", "iova", "phys", "nosession"])
def test_chained_stage_without_a_usable_record_fails_the_boot(harness, how):
    run, out = _publish(harness, "chain-" + how, "chain-" + how)
    assert run.returncode == 1, run.stdout
    assert "the running DCP's session cannot be described" in run.stdout
    assert _undescribed(out)


def test_undescribed_local_session_fails_the_boot(harness):
    # rtkit_get_live_state() had nothing to describe (no complete endpoint map, or a crash)
    run, out = _publish(harness, "local-undescribed", "local-undescribed")
    assert run.returncode == 1, run.stdout
    assert "the running DCP's session cannot be described" in run.stdout
    assert _undescribed(out)


def test_undescribed_session_makes_no_record(harness):
    # The handing stage has no record to pass on: chainload.c then refuses to chainload
    run, _ = _publish(harness, "chain-undescribed", "chain-undescribed")
    assert run.returncode == 4 and "sender: no record" in run.stdout, run.stdout


def test_both_owners_publish_after_the_display_handoff():
    # One call for the stage that handed the DCP on and for the stage that inherited it, after
    # dt_set_display(): its handoff paths refuse a DCP node that already has a memory-region.
    text = (SOURCE / "src/kboot.c").read_text()
    prepare = text[text.index("int kboot_prepare_dt("):]
    call = ("    if ((local_dcp || inherited_dcp) && "
            "dt_publish_live_rtkit(live_rtkit_lo, live_rtkit_hi))")
    assert text.count("dt_publish_live_rtkit(live_rtkit_lo") == 1
    assert prepare.index("dt_set_display()") < prepare.index(call)


def test_display_scanout_dcp_reports_inherited_live_rtkit(harness):
    # Stage 2 inheriting a live DCP from Stage 1 did not run a modeset itself, so
    # display_scanout_dcp() resolves the inherited live RTKit alias to conf->dcp.
    run, _ = _publish(harness, "scanout-chain", "chain")
    assert run.returncode == 0, run.stdout
    assert "scanout_dcp=/arm-io/dcpext0\n" in run.stdout

    # Local modeset takes precedence over an inherited record.
    run, _ = _publish(harness, "scanout-local", "scanout-local")
    assert run.returncode == 0, run.stdout
    assert "scanout_dcp=/arm-io/dcpext1\n" in run.stdout

    # No local modeset and no inherited live heap -> NULL.
    run, _ = _publish(harness, "scanout-none", "scanout-none")
    assert "scanout_dcp=(null)\n" in run.stdout

    # Inherited live heap with missing/corrupt/mismatched record -> NULL.
    for bad in ("missing", "otheralias", "version", "nosession"):
        run, _ = _publish(harness, "scanout-bad-" + bad, "chain-" + bad)
        assert "scanout_dcp=(null)\n" in run.stdout, (bad, run.stdout)

    # T8103 alias override ("dcp" accepted while conf->dcp_alias is "dcpext") must not
    # misreport conf->dcp.
    run, _ = _publish(harness, "scanout-t8103", "scanout-t8103-mismatch")
    assert "scanout_dcp=(null)\n" in run.stdout
