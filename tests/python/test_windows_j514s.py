# SPDX-License-Identifier: GPL-2.0-only
"""Host checks of the T6030 (J514s, Mac15,6) Windows rules.

The caps row, the launch profile, the vUART file bridge, the PCIe handoff's ADT geometry, the
P cluster's boot target, and the reset path's shutdown of the guest's NVMe controller.
Synthetic values only: no ADT, boot_args or address from a real machine.
"""

import hashlib
import json
import re
import subprocess
import sys
import threading
import time
from pathlib import Path
from types import SimpleNamespace

import pytest

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "proxyclient"))
sys.path.insert(0, str(Path(__file__).resolve().parent))

from aura import windows  # noqa: E402
from aura import windows_pcie_t6031 as pcie  # noqa: E402
from test_windows_t8142_caps import caps_rows, field  # noqa: E402

PLATFORM = REPO / "src/hv/windows/hv_platform.c"


# ---- caps -------------------------------------------------------------------------------------

def j514s_row():
    rows = [r for r in caps_rows(PLATFORM.read_text())
            if field(r, "chip_id") == "T6030" and field(r, "board_id") == "0"]
    assert len(rows) == 1
    return rows[0]


def test_j514s_caps_row():
    row = j514s_row()
    for name in ("release_non_proxy_usb", "supports_cpufreq_hvc", "supports_t6031_boot_dvfs",
                 "guest_owns_ans"):
        assert field(row, name) == "true", name


def test_only_explicit_guest_ans_boards_claim_guest_owns_ans():
    # The flag makes the reset path park unless CC.SHN completes: only SoCs with explicit
    # guest ANS ownership (including unified T8152) set it.
    rows = [r for r in caps_rows(PLATFORM.read_text()) if field(r, "guest_owns_ans") == "true"]
    assert [(field(r, "chip_id"), field(r, "board_id")) for r in rows] == [
        ("T8142", "0"),
        ("T6030", "0"),
        ("T8122", "0"),
        ("T8152", "0"),
        ("T8132", "0x2a"), ("T8132", "0"),
        ("T6040", "0"),
        ("T6041", "0"),
    ]


# ---- profile ----------------------------------------------------------------------------------

def write_profile(tmp_path, **fields):
    fd = tmp_path / "mu.fd"
    fd.write_bytes(bytes(range(256)) * 64)
    profile = {"schema": "aura.windows.boot.v1", "name": "j514s-fixture",
               "target": {"chip_id": "0x6030", "model": "Mac15,6"},
               "mu": {"path": fd.name, "sha256": hashlib.sha256(fd.read_bytes()).hexdigest(),
                      "entry_offset": "0x0"}}
    profile.update(fields)
    for key in [k for k, v in profile.items() if v is None]:
        del profile[key]
    path = tmp_path / "profile.json"
    path.write_text(json.dumps(profile))
    return path


J416S = {"chip_id": "0x6020", "model": "Mac14,10"}


def test_j416s_profile_resolves_board_policies(tmp_path):
    plan = windows.plan_profile(write_profile(tmp_path, target=J416S, pcie="passthrough-handoff"))
    assert plan.pcie == "j416s-v1"
    assert plan.usb == plan.unified_display == "disabled"
    plan = windows.plan_profile(write_profile(
        tmp_path, target=J416S, nested_el2=True, usb="passthrough-adt",
        unified_display="direct-dcp-gpu"))
    assert plan.pcie == "disabled"
    assert plan.usb == plan.unified_display == "j416s-v1"
    assert windows.unified_display_marker(plan.unified_display, 0x6020, 0x06, "Mac14,10") == b"\x01\0\0\0"


@pytest.mark.parametrize("selection", ["passthrough-handoff", "j416s-v1"])
def test_j416s_nested_pcie_refused_at_planning(tmp_path, selection):
    with pytest.raises(ValueError, match="requires GICv2m vectors"):
        windows.plan_profile(write_profile(tmp_path, target=J416S, pcie=selection, nested_el2=True))


@pytest.mark.parametrize("prepare", [pcie.prepare_j516c_pcie_power, pcie.prepare_j516c_pcie_handoff])
def test_j416s_nested_pcie_refused_before_hardware_access(prepare):
    hv = SimpleNamespace(windows_pcie="j416s-v1", windows_nested_el2=True)
    with pytest.raises(ValueError, match="requires GICv2m vectors"):
        prepare(hv)


@pytest.mark.parametrize("profile, nested, doorbell, spi_base", [
    ("j416s-v1", False, 0xfffff000, None),
    ("j516c-v1", False, 0xfffff000, 136),
    ("j514s-v1", True, 0xfffff040, 144),
])
def test_port_msi_ranges(profile, nested, doorbell, spi_base):
    cfg = pcie.pcie_handoff_config(profile, nested)
    regs = {}
    port = 0x10000
    p = SimpleNamespace(write32=regs.__setitem__, read32=regs.__getitem__)
    pcie._program_port_msi(p, port, nested, cfg["v2m_spi_base"])
    assert (regs[port + 0x16c], regs[port + 0x170]) == (doorbell, 0)
    assert regs[port + 0x124] & 1
    expected = {4 * i: 0x80000000 | i for i in range(32)}
    if spi_base is not None:
        expected.update({4 * (spi_base + i): 0x80000000 | i for i in range(16)})
    start = port + 0x3800
    assert {addr - start: val for addr, val in regs.items() if addr >= start} == expected


def test_j514s_profile_resolves_board_policies(tmp_path):
    plan = windows.plan_profile(write_profile(
        tmp_path, usb="passthrough-adt", pcie="passthrough-handoff", cpufreq="boot-dvfs",
        on_reset="reboot", on_poweroff="reboot"))
    assert plan.usb == "j514s-v1"
    assert plan.pcie == "j514s-v1"
    assert plan.cpufreq == "j514s-boot-v1"
    assert plan.on_reset == "reboot" and plan.on_poweroff == "reboot"
    plan = windows.plan_profile(write_profile(tmp_path))
    assert (plan.usb, plan.pcie, plan.cpufreq, plan.on_poweroff) == (
        "disabled", "disabled", "disabled", "stay")


@pytest.mark.parametrize("target, fields, message", [
    ({"chip_id": "0x6031", "model": "Mac15,9"}, {"cpufreq": "j514s-boot-v1"},
     "j514s-boot-v1 CPU frequency boot policy requires"),
    ({"chip_id": "0x6031", "model": "Mac15,9"}, {"pcie": "j514s-v1"},
     "j514s-v1 PCIe handoff requires"),
    ({"chip_id": "0x6031", "model": "Mac15,9"}, {"usb": "j514s-v1"},
     "j514s-v1 USB-C/USB4 handoff requires"),
    ({"chip_id": "0x6030", "model": "Mac15,6"}, {"cpufreq": "j516c-boot-v1"},
     "j516c-boot-v1 CPU frequency boot policy requires"),
    ({"chip_id": "0x6030", "model": "Mac15,6"}, {"on_poweroff": "now"},
     "on_poweroff must be"),
])
def test_j514s_profile_refusals(tmp_path, target, fields, message):
    with pytest.raises(ValueError, match=message):
        windows.plan_profile(write_profile(tmp_path, target=target, **fields))


def test_j514s_cpufreq_marker_needs_the_exact_board():
    assert windows.cpufreq_handoff_marker("j514s-boot-v1", 0x6030, 0x04, "Mac15,6") is None
    for chip, board, model in ((0x6030, 0x05, "Mac15,6"), (0x6030, 0x04, "Mac15,7"),
                               (0x6031, 0x04, "Mac15,6")):
        with pytest.raises(ValueError, match="exact J514s target"):
            windows.cpufreq_handoff_marker("j514s-boot-v1", chip, board, model)


# ---- vUART file bridge ------------------------------------------------------------------------

class FakeSerial:
    def __init__(self, fail_first=0):
        self.fail_first = fail_first
        self.written = bytearray()

    def write(self, data):
        import serial
        if self.fail_first:
            self.fail_first -= 1
            raise serial.SerialTimeoutException("Write timeout")
        self.written += data
        return len(data)

    def flush(self):
        pass


def recorder(tmp_path, dev):
    from aura import windows_cdc
    rec = object.__new__(windows_cdc.CdcSerialRecorder)
    rec.stop = threading.Event()
    rec.issues = []
    rec.bridge_issues = []
    rec._write_lock = threading.Lock()
    rec._bridge_dir = str(tmp_path / "vuart")
    rec._bridge_rx = None
    rec._bridge_tx_thread = None
    rec.dev = dev
    return rec


def wait_for(condition, seconds=5.0):
    deadline = time.monotonic() + seconds
    while not condition():
        assert time.monotonic() < deadline, "timed out"
        time.sleep(0.01)


def test_bridge_start_clears_only_its_own_request_files(tmp_path):
    pytest.importorskip("serial")
    tx = tmp_path / "vuart/tx"
    (tx / "folder.bin").mkdir(parents=True)
    (tx / "stale.bin").write_bytes(b"old")
    (tx / "notes.txt").write_text("keep")
    rec = recorder(tmp_path, FakeSerial())
    rec.stop.set()  # the poll thread exits at once
    rec._start_bridge()
    rec._bridge_tx_thread.join(1)
    rec._stop_bridge()
    assert not (tx / "stale.bin").exists()
    assert (tx / "notes.txt").read_text() == "keep"
    assert (tx / "folder.bin").is_dir()
    assert rec.bridge_issues == [] and rec.issues == []


def test_bridge_write_timeout_drops_one_request_and_goes_on(tmp_path):
    pytest.importorskip("serial")
    tx = tmp_path / "vuart/tx"
    tx.mkdir(parents=True)
    (tx / "0001.bin").write_bytes(b"lost")
    (tx / "0002.bin").write_bytes(b"sent")
    (tx / "folder.bin").mkdir()  # never read, and never spun on
    dev = FakeSerial(fail_first=1)
    rec = recorder(tmp_path, dev)
    thread = threading.Thread(target=rec._tx_poll_loop, args=(tx,), daemon=True)
    thread.start()
    try:
        wait_for(lambda: bytes(dev.written) == b"sent")
    finally:
        rec.stop.set()
        thread.join(2)
    assert not thread.is_alive()
    assert len(rec.bridge_issues) == 1
    assert rec.bridge_issues[0].startswith("write 0001.bin: SerialTimeoutException")
    assert rec.issues == []  # check() still passes: the log capture is unaffected
    assert sorted(p.name for p in tx.iterdir()) == ["folder.bin"]


# ---- PCIe handoff geometry --------------------------------------------------------------------

class Node(SimpleNamespace):
    def getprop(self, name, default=None):
        return getattr(self, name, default)


def apcie(compatible, ports, per_port, shared, extra=0):
    node = Node(compatible=[compatible], reg=[None] * (shared + ports * per_port + extra))
    setattr(node, "#ports", ports)
    return node


@pytest.mark.parametrize("compatible, ports, per_port, expected", [
    # J516c (apcie,t6031, regs_t6031 shared 8): the indices the profile had fixed.
    ("apcie,t6031", 4, 5, [(8, 10), (13, 15)]),
    # J416s (apcie,t6020, regs_t602x shared 8).
    ("apcie,t6020", 4, 5, [(8, 10), (13, 15)]),
    # J514s (apcie,t6030, regs_t8122 shared 7).
    ("apcie,t6030", 4, 4, [(7, 9), (11, 13)]),
    ("apcie,t6030", 2, 4, [(7, 9), (11, 13)]),
])
def test_apcie_port_regs_follow_the_adt(compatible, ports, per_port, expected):
    shared = pcie._APCIE_SHARED_REGS[compatible]
    assert pcie.apcie_port_regs(apcie(compatible, ports, per_port, shared)) == expected


@pytest.mark.parametrize("node", [
    apcie("apcie,t8122", 4, 4, 7),                 # not a handoff controller
    apcie("apcie,t6030", 1, 4, 7),                 # one port: no SDXC port
    apcie("apcie,t6030", 4, 4, 7, extra=1),        # entries do not divide among the ports
    apcie("apcie,t6030", 4, 2, 7),                 # under three entries per port (port, ?, PHY)
])
def test_apcie_port_regs_refuse_other_geometry(node):
    with pytest.raises(ValueError):
        pcie.apcie_port_regs(node)


def perst_adt(fn0, fn1, phandle=0x55):
    gpio0 = Node()
    setattr(gpio0, "AAPL,phandle", phandle)
    nodes = {"/arm-io/gpio0": gpio0}
    for port, fn in enumerate((fn0, fn1)):
        bridge = Node()
        if fn is not None:
            setattr(bridge, "function-perst", fn)
        nodes[f"/arm-io/apcie/pci-bridge{port}"] = bridge
    return nodes


def gpio(pin, phandle=0x55, name="GPIO"):
    return SimpleNamespace(phandle=phandle, name=name, args=[pin, 0])


def test_bridge_perst_pin_reads_function_perst():
    adt = perst_adt(gpio(0xA7), gpio(0xA8))
    assert pcie.bridge_perst_pin(adt, "/arm-io/apcie", 0) == 0xA7
    assert pcie.bridge_perst_pin(adt, "/arm-io/apcie", 1) == 0xA8


@pytest.mark.parametrize("fn", [None, "GPIO", gpio(4, phandle=0x66), gpio(4, name="PMGR"),
                                SimpleNamespace(phandle=0x55, name="GPIO", args=[])])
def test_bridge_perst_pin_refuses_anything_but_gpio0(fn):
    with pytest.raises(ValueError, match="function-perst"):
        pcie.bridge_perst_pin(perst_adt(fn, gpio(5)), "/arm-io/apcie", 0)


# ---- P cluster boot target --------------------------------------------------------------------

def section(source, first, last):
    start = source.index(first)
    return source[start:source.index(last, start)]


def test_t6030_boot_target_comes_from_the_adt_ladder(tmp_path):
    source = (REPO / "src/cpufreq.c").read_text()
    cluster = section(source, "struct cluster_t {", "};") + "};"
    ladder = section(source, "struct cluster_ladder {", "static bool cluster_failed[")
    target = section(source, "static int windows_boot_ladder_target(",
                     "int cpufreq_t6000_windows_boot(void)")
    macros = "\n".join(re.search(r"^#define " + name + r"\s+[^\n]+", source, re.M)[0]
                       for name in ("CLUSTER_PSTATE_DESIRED1", "WINDOWS_BOOT_PCPU_CEILING"))
    program = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
typedef uint32_t u32;
typedef uint64_t u64;
#define GENMASK(h, l) ((UINT64_MAX << (l)) & (UINT64_MAX >> (63 - (h))))
#define FIELD_GET(mask, value) (((value) & (mask)) >> __builtin_ctzll(mask))
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#define ADT_GETPROP(adt, node, name, val) (-1)
#define max(a, b) ((a) > (b) ? (a) : (b))
''' + macros + "\n" + cluster + r'''
static void *adt;
static unsigned count;
static u32 opps[64];
static bool mismatch;
static int adt_path_offset(void *tree, const char *path)
{ (void)tree; return strcmp(path, "/arm-io/pmgr") ? -1 : 1; }
static const void *adt_getprop(void *tree, int node, const char *name, u32 *len)
{
    (void)tree; (void)node;
    if (strcmp(name, "voltage-states5-sram") || !count)
        return NULL;
    *len = count * 8;
    return opps;
}
static bool cluster_matches_adt(const struct cluster_t *c) { (void)c; return !mismatch; }
''' + ladder + target + r'''
/* n states from request state 1 in kHz; states from `top` on at the top tier. */
static void ladder_of(unsigned n, unsigned top)
{
    count = n;
    for (unsigned i = 0; i < n; i++) {
        opps[2 * i] = 600000 + 200000 * i;
        opps[2 * i + 1] = i + 1 >= top ? 1200 : 700 + 25 * i;
    }
}

int main(void)
{
    const struct cluster_t p = {.name = "PCPU0", .pcluster = true, .default_pstate = 6};
    u32 t = 0;

    ladder_of(17, 15); assert(!windows_boot_ladder_target(&p, "voltage-states5-sram", &t) && t == 14);
    ladder_of(17, 12); assert(!windows_boot_ladder_target(&p, "voltage-states5-sram", &t) && t == 11);
    ladder_of(10, 10); assert(!windows_boot_ladder_target(&p, "voltage-states5-sram", &t) && t == 9);
    /* Nothing above firmware's state below the top tier: stay where cpufreq_init() left it. */
    ladder_of(17, 6); assert(!windows_boot_ladder_target(&p, "voltage-states5-sram", &t) && t == 6);
    ladder_of(17, 1); assert(!windows_boot_ladder_target(&p, "voltage-states5-sram", &t) && t == 6);
    /* No ladder, a bad one, or a cluster the ADT does not place: nothing is raised. */
    t = 99;
    count = 0; assert(windows_boot_ladder_target(&p, "voltage-states5-sram", &t) == -1 && t == 99);
    ladder_of(17, 15); opps[4] = opps[2];
    assert(windows_boot_ladder_target(&p, "voltage-states5-sram", &t) == -1 && t == 99);
    ladder_of(17, 15); mismatch = true;
    assert(windows_boot_ladder_target(&p, "voltage-states5-sram", &t) == -1 && t == 99);
    puts("T6030 boot ladder target passed");
}
'''
    file = tmp_path / "ladder.c"
    file.write_text(program)
    binary = tmp_path / "ladder"
    subprocess.run(["cc", "-Wall", "-Wextra", "-Werror", "-Wno-unused-function",
                    "-Wno-missing-field-initializers", str(file), "-o", str(binary)], check=True)
    subprocess.run([str(binary)], check=True)


# ---- reset path -------------------------------------------------------------------------------

def test_reset_shuts_the_guest_controller_down_before_reboot():
    utils = (REPO / "src/utils.c").read_text()
    body = section(utils, "void flush_and_reboot(", "void spin_init(")
    guest = body.index("hv_guest_nvme_reset_close()")
    assert guest < body.index("reboot();")
    assert "goto park" in body[guest:body.index("reboot();")]
    hv = (REPO / "src/hv/windows/hv.c").read_text()
    gate = section(hv, "bool hv_guest_nvme_reset_close(void)", "\n}\n")
    assert "guest_owns_ans" in gate and "hv_windows_entered" in gate
    shutdown = section((REPO / "src/nvme.c").read_text(),
                       "bool nvme_guest_controller_shutdown(void)", "\n}\n")
    # CSTS only: never the guest's queues or its RTKit mailbox, and never before checking power.
    assert "rtkit" not in shutdown.lower() and "nvme_base" not in shutdown
    assert shutdown.index("pmgr_adt_is_powered") < shutdown.index("NVME_CC_SHN")
    assert "timeout_expired" in shutdown
