# SPDX-License-Identifier: MIT
"""The virtualized SPTM's host tools import and start (proxyclient/tools)."""

import ast
import importlib
import importlib.util
import os
import subprocess
import sys
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest

REPO = Path(__file__).resolve().parents[2]
TOOLS = ("run_guest_sptm.py", "console_tail.py")


def load_runner():
    spec = importlib.util.spec_from_file_location(
        "run_guest_sptm", REPO / "proxyclient/tools/run_guest_sptm.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def aura_imports(path):
    """Every `from aura... import name` in a tool, including those inside functions."""
    for node in ast.walk(ast.parse(path.read_text())):
        if isinstance(node, ast.ImportFrom) and node.module and node.module.split(".")[0] == "aura":
            for alias in node.names:
                yield node.module, alias.name


@pytest.mark.parametrize("tool", TOOLS)
def test_aura_imports_resolve(tool, monkeypatch):
    monkeypatch.syspath_prepend(str(REPO / "proxyclient"))
    for module, name in aura_imports(REPO / "proxyclient/tools" / tool):
        mod = importlib.import_module(module)
        submodule = hasattr(mod, "__path__") and importlib.util.find_spec(f"{module}.{name}")
        assert hasattr(mod, name) or submodule, f"{tool}: {module} has no {name}"


@pytest.mark.parametrize("tool", TOOLS)
def test_help(tool):
    env = dict(os.environ, PYTHONPATH=str(REPO / "proxyclient"))
    r = subprocess.run([sys.executable, str(REPO / "proxyclient/tools" / tool), "--help"],
                       capture_output=True, text=True, env=env, timeout=60)
    assert r.returncode == 0, r.stderr
    assert "usage:" in r.stdout


@pytest.mark.parametrize(("chip", "model", "override", "expected_mib"), [
    (0x8142, "Mac17,3", None, 112),
    (0x8142, "Mac17,4", None, 128),
    (0x8140, "Mac17,2", None, 128),
    (0x6041, "Mac16,7", None, 128),
    (0x8142, "Mac17,3", "128", 128),
    (0x6041, "Mac16,7", "96", 96),
])
def test_aura_heap_reservation_before_proxy_limit(chip, model, override, expected_mib, monkeypatch):
    monkeypatch.syspath_prepend(str(REPO / "proxyclient"))
    from aura import proxyutils

    path = REPO / "proxyclient/tools/run_guest_sptm.py"
    spec = importlib.util.spec_from_file_location("run_guest_sptm", path)
    tool = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(tool)
    if override is None:
        monkeypatch.delenv("AURA_AURA_HEAP_MIB", raising=False)
    else:
        monkeypatch.setenv("AURA_AURA_HEAP_MIB", override)
    monkeypatch.delenv("AURAHEAP", raising=False)

    proxy = MagicMock()
    proxy.get_bootargs_rev.return_value = (0x1000, 3)
    proxy.heapblock_alloc.return_value = 0x40000000
    proxy.iface.readstruct.return_value = SimpleNamespace(
        devtree=0x80001000, virt_base=0x80000000, phys_base=0x100000, devtree_size=32,
    )
    proxy.iface.readmem.return_value = b"adt"
    tree = MagicMock(model=model)
    tree.__getitem__.return_value = SimpleNamespace(chip_id=chip)
    monkeypatch.setattr(proxyutils.adt, "load_adt", lambda data: tree)

    utils = proxyutils.ProxyUtils(proxy, heap_size=2 * 1024 * 1024, aura_heap=tool.aura_heap_size)
    proxy.heapblock_set_limit.assert_called_once_with(0x40000000 + expected_mib * 1024 * 1024)
    if override is None:
        calls = [call[0] for call in proxy.mock_calls]
        assert calls.index("iface.readmem") < calls.index("heapblock_set_limit")
    else:
        proxy.iface.readmem.assert_not_called()
    assert utils.adt.model == model
    proxy.iface.readmem.assert_called_once_with(0x101000, 32)


@pytest.mark.parametrize(("offset", "instruction", "selected", "hidden_radio"), [
    (0x1CA30C, 0xAA0003E8, True, False),   # T8112 keeps networking visible with its quirks.
    (0x1BDF0C, 0xAA0003E8, True, False),   # T6041 uses only the NVRAM write quirk.
    (0x3B53C20, 0x540002A9, True, True),   # T8142 keeps its distinct fingerprint.
    (0x3B53C20, 0xD503201F, False, False), # The release string alone is insufficient.
])
def test_same_release_selects_exact_kernel(offset, instruction, selected, hidden_radio, monkeypatch):
    path = REPO / "proxyclient/tools/run_guest_sptm.py"
    spec = importlib.util.spec_from_file_location("run_guest_sptm", path)
    tool = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(tool)
    monkeypatch.setattr(tool, "kernelcache_word",
                        lambda _kernel, seg, off: instruction if (seg, off) == ("__TEXT_EXEC", offset) else None)
    release, quirks = tool.xnu_quirks(b"xnu-13432.41.4~")
    assert (release == "xnu-13432.41.4") == selected
    assert ("/arm-io/centauri" in quirks["hide"]) == hidden_radio


@pytest.mark.parametrize(("port", "is_kis", "expected"), (
    ("/dev/ttyAMA10", False, True),
    ("/dev/ttyACM0", False, False),
    ("/dev/cu.usbmodemP_01", False, False),
    ("/dev/tty.kis-1", True, False),
))
def test_post_entry_drain_needed(port, is_kis, expected):
    runner = load_runner()
    iface = type("Iface", (), {
        "devpath": port,
        "dev": type("Serial", (), {"port": port})(),
        "is_kis": is_kis,
    })()
    assert runner.post_entry_drain_needed(iface) is expected


def test_post_entry_drain_resolves_aura_symlink(monkeypatch):
    runner = load_runner()
    monkeypatch.setattr(runner.os.path, "realpath", lambda path: "/dev/ttyACM0")
    iface = type("Iface", (), {
        "devpath": "/dev/aura",
        "dev": type("Serial", (), {"port": "/dev/aura"})(),
        "is_kis": False,
    })()
    assert runner.post_entry_drain_needed(iface) is False


def test_debug_port_preserves_hpm_bus_manager(monkeypatch):
    """Hiding a debug USB-C port under i2c*/hpmBusManager must hide only that port's hpm child,
    not the shared hpmBusManager parent of sibling ports."""
    import struct
    monkeypatch.syspath_prepend(str(REPO / "proxyclient"))
    from aura import sptm_virt_plan as plan_mod
    path = REPO / "proxyclient/tools/run_guest_sptm.py"
    spec = importlib.util.spec_from_file_location("run_guest_sptm", path)
    tool = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(tool)

    def u32(v):
        return struct.pack("<I", v)

    def node(name, props, kids=()):
        n = plan_mod.RawNode()
        n.props = [[k, v, 0] for k, v in props]
        n.kids = list(kids)
        return n

    hpm0 = node("hpm0", [
        ("name", b"hpm0\0"), ("AAPL,phandle", u32(0x20)),
        ("port-number", u32(1)), ("port-type", u32(2)), ("atc-phy-parent", u32(0x10)),
    ])
    hpm1 = node("hpm1", [
        ("name", b"hpm1\0"), ("AAPL,phandle", u32(0x21)),
        ("port-number", u32(2)), ("port-type", u32(2)), ("atc-phy-parent", u32(0x11)),
    ])
    hpm_mgr = node("hpmBusManager", [("name", b"hpmBusManager\0")], [hpm0, hpm1])
    i2c0 = node("i2c0", [("name", b"i2c0\0")], [hpm_mgr])
    phy0 = node("atc-phy0", [
        ("name", b"atc-phy0\0"), ("device_type", b"atc-phy\0"),
        ("AAPL,phandle", u32(0x10)), ("port-number", u32(1)), ("port-type", u32(2)),
    ])
    phy1 = node("atc-phy1", [
        ("name", b"atc-phy1\0"), ("device_type", b"atc-phy\0"),
        ("AAPL,phandle", u32(0x11)), ("port-number", u32(2)), ("port-type", u32(2)),
    ])
    arm_io = node("arm-io", [("name", b"arm-io\0")], [phy0, phy1, i2c0])
    root = node("device-tree", [("name", b"device-tree\0")], [arm_io])
    adt = plan_mod.adt_build(root)

    phys, hidden = tool.debug_port(adt, proxy_phy=0x10)
    assert phys == [0x10]
    assert "/arm-io/atc-phy0" in hidden
    assert "/arm-io/i2c0/hpmBusManager/hpm0" in hidden
    assert "/arm-io/i2c0/hpmBusManager" not in hidden
    assert "/arm-io/i2c0/hpmBusManager/hpm1" not in hidden
    assert "/arm-io/atc-phy1" not in hidden


def test_debug_port_keeps_hdmi_phy(monkeypatch):
    """With the proxy on DockChannel (KIS) every USB-C ATC PHY is hidden, but an HDMI port's
    PHY (port-type 6) is never a debug link: it and its DP PHY/crossbar stay with the guest,
    even when it shares a port-number with a USB-C port (J616s: atc-phy0 and atc-phy3 are both 1)."""
    import struct
    monkeypatch.syspath_prepend(str(REPO / "proxyclient"))
    from aura import sptm_virt_plan as plan_mod
    path = REPO / "proxyclient/tools/run_guest_sptm.py"
    spec = importlib.util.spec_from_file_location("run_guest_sptm", path)
    tool = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(tool)

    def u32(v):
        return struct.pack("<I", v)

    def node(name, props, kids=()):
        n = plan_mod.RawNode()
        n.props = [[k, v, 0] for k, v in [("name", name.encode() + b"\0")] + props]
        n.kids = list(kids)
        return n

    phy0 = node("atc-phy0", [("device_type", b"atc-phy\0"), ("AAPL,phandle", u32(0x10)),
                             ("port-number", u32(1)), ("port-type", u32(2))])
    phy3 = node("atc-phy3", [("device_type", b"atc-phy\0"), ("AAPL,phandle", u32(0x13)),
                             ("port-number", u32(1)), ("port-type", u32(6))])
    dpphy0 = node("atc0-dpphy", [("atc-phy", u32(0x10)), ("port-number", u32(1)), ("port-type", u32(2))])
    dpphy3 = node("atc3-dpphy", [("atc-phy", u32(0x13)), ("port-number", u32(1)), ("port-type", u32(6))])
    arm_io = node("arm-io", [], [phy0, phy3, dpphy0, dpphy3])
    adt = plan_mod.adt_build(node("device-tree", [], [arm_io]))

    for kw in ({"proxy_phy": 0}, {"proxy_phy": 0, "port": 1}):
        phys, hidden = tool.debug_port(adt, **kw)
        assert phys == [0x10]
        assert {"/arm-io/atc-phy0", "/arm-io/atc0-dpphy"} <= set(hidden)
        assert "/arm-io/atc-phy3" not in hidden
        assert "/arm-io/atc3-dpphy" not in hidden


@pytest.mark.parametrize(("env_val", "expected_write"), [
    (None, False),
    ("0", False),
    ("1", True),
])
def test_gpu_stop_reboot_configure(env_val, expected_write, monkeypatch):
    monkeypatch.syspath_prepend(str(REPO / "proxyclient"))
    path = REPO / "proxyclient/tools/run_guest_sptm.py"
    spec = importlib.util.spec_from_file_location("run_guest_sptm", path)
    tool = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(tool)

    assert "AURA_GPU_STOP_REBOOT" in tool.KNOWN_ENV
    for k in list(os.environ):
        if k.startswith("AURA_"):
            monkeypatch.delenv(k, raising=False)
    if env_val is not None:
        monkeypatch.setenv("AURA_GPU_STOP_REBOOT", env_val)

    proxy = MagicMock()
    sym = {
        "sptm_virt_diag_pa": 0x1000,
        "sptm_virt_config": 0x2000,
        "sptm_virt_gpu_stop_reboot": 0x3000,
    }
    plan = SimpleNamespace(diag_pa=0)
    tool.configure(proxy, sym, plan, b"")

    writes = [call.args for call in proxy.write32.call_args_list]
    if expected_write:
        assert (0x3000, 1) in writes
    else:
        assert all(addr != 0x3000 for addr, _ in writes)


def test_gpu_trace_size_and_explicit_pmp_disable(monkeypatch):
    monkeypatch.syspath_prepend(str(REPO / "proxyclient"))
    tool = load_runner()
    for k in list(os.environ):
        if k.startswith("AURA_"):
            monkeypatch.delenv(k)
    assert {"AURA_GPU_RING_MIB", "AURA_GPU_PMP"} <= tool.KNOWN_ENV
    monkeypatch.setenv("AURA_GPU_RING_MIB", "16")
    monkeypatch.setenv("AURA_GPU_PMP", "0")
    proxy = MagicMock()
    sym = {"sptm_virt_diag_pa": 0x1000, "sptm_virt_config": 0x2000,
           "sptm_virt_gpu_ring_mib": 0x3000, "sptm_virt_gpu_pmp": 0x4000}
    tool.configure(proxy, sym, SimpleNamespace(diag_pa=0), b"")
    proxy.write32.assert_any_call(0x3000, 16)
    proxy.write32.assert_any_call(0x4000, 0)


def test_tail_console_does_not_overread_before_disconnect(monkeypatch, capsys):
    monkeypatch.syspath_prepend(str(REPO / "proxyclient"))
    path = REPO / "proxyclient/tools/run_guest_sptm.py"
    spec = importlib.util.spec_from_file_location("run_guest_sptm", path)
    tool = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(tool)

    line = b"SPTM-virt[gpu]: the deadline the host asked for: rebooting via watchdog\n"

    class FakeSerial:
        def __init__(self, data):
            self._buf = bytearray(data)
            self._closed = False

        @property
        def in_waiting(self):
            return len(self._buf)

        def read(self, size=1):
            # Model pyserial: requesting more bytes than remain before EOF raises and drops them.
            if size > len(self._buf):
                self._buf.clear()
                raise OSError("disconnected")
            out = bytes(self._buf[:size])
            del self._buf[:size]
            return out

        def close(self):
            self._closed = True

        def open(self):
            raise OSError("gone")

    monkeypatch.setattr(tool.time, "sleep", lambda _: None)
    tool.tail_console(SimpleNamespace(dev=FakeSerial(line)), secs=5, idle=1)
    out = capsys.readouterr().out
    assert "TTY> SPTM-virt[gpu]: the deadline the host asked for: rebooting via watchdog" in out
    assert "--- tail: device gone ---" in out


@pytest.mark.parametrize(("stash_off", "expect_write"), [
    (0x120, True),
    (0, True),
    (None, False),
])
def test_patch_sptm_handles_optional_ctrr_stash_off(stash_off, expect_write):
    runner = load_runner()
    proxy = MagicMock()
    proxy.read32.return_value = 0xB4FFFFC1
    sym = {
        "sptm_virt_flush": 0x1000,
        "sptm_virt_ctrr_stash_off": 0x2000,
    }
    sp = {
        "patches": [("APSTS poll", 0x10, 0xFFFFFFFF, 0xB4FFFFC1, 0xD503201F)],
        "mte": None,
        "ctrr_stash_off": stash_off,
    }
    runner.patch_sptm(proxy, sym, 0x80000000, sp)
    stash_writes = [c.args for c in proxy.write32.call_args_list if c.args[0] == 0x2000]
    if expect_write:
        assert stash_writes == [(0x2000, stash_off)]
    else:
        assert stash_writes == []


def test_vuart_port_for_proxy_finds_cdc_sibling_and_skips_non_usb(tmp_path):
    runner = load_runner()
    usb_dev = tmp_path / "devices" / "usb1" / "1-1"
    if0 = usb_dev / "1-1:1.0"
    if2_tty = usb_dev / "1-1:1.2" / "tty" / "ttyACM1"
    if0.mkdir(parents=True)
    if2_tty.mkdir(parents=True)
    sys_tty = tmp_path / "sys_class_tty"
    (sys_tty / "ttyACM0").mkdir(parents=True)
    (sys_tty / "ttyACM0" / "device").symlink_to(if0)

    # Non-USB UART has no USB interface suffix and returns None.
    uart_dev = tmp_path / "devices" / "fe201000.serial"
    uart_dev.mkdir(parents=True)
    (sys_tty / "ttyAMA0").mkdir(parents=True)
    (sys_tty / "ttyAMA0" / "device").symlink_to(uart_dev)

    # Symlink to proxy TTY resolves to the same sibling CDC Pipe 1 interface.
    dev_dir = tmp_path / "dev"
    dev_dir.mkdir()
    real_proxy = dev_dir / "ttyACM0"
    real_proxy.write_text("")
    link_proxy = dev_dir / "aura"
    link_proxy.symlink_to(real_proxy)

    assert runner.vuart_port_for_proxy(str(link_proxy), sys_tty_root=str(sys_tty), retries=0) == "/dev/ttyACM1"
    assert runner.vuart_port_for_proxy("/dev/ttyAMA0", sys_tty_root=str(sys_tty), retries=0) is None
    assert runner.vuart_port_for_proxy("/dev/ttyACM9", sys_tty_root=str(sys_tty), retries=0) is None


def test_cdc_vuart_notice_warns_only_on_unlogged_cdc_serial(tmp_path):
    runner = load_runner()
    usb_dev = tmp_path / "devices" / "usb1" / "1-1"
    (usb_dev / "1-1:1.0").mkdir(parents=True)
    (usb_dev / "1-1:1.2" / "tty" / "ttyACM1").mkdir(parents=True)
    sys_tty = tmp_path / "sys_class_tty"
    (sys_tty / "ttyACM0").mkdir(parents=True)
    (sys_tty / "ttyACM0" / "device").symlink_to(usb_dev / "1-1:1.0")

    cdc_iface = SimpleNamespace(devpath="/dev/ttyACM0", dev=SimpleNamespace(port="/dev/ttyACM0"), is_kis=False)
    kis_iface = SimpleNamespace(devpath="/dev/ttyACM0", dev=SimpleNamespace(port="/dev/ttyACM0"), is_kis=True)

    msg = runner.cdc_vuart_notice("uart0", None, cdc_iface, sys_tty_root=str(sys_tty))
    assert msg is not None
    assert "/dev/ttyACM1" in msg
    assert "--vuart-log" in msg
    assert runner.cdc_vuart_notice("uart0", "/tmp/v.log", cdc_iface, sys_tty_root=str(sys_tty)) is None
    assert runner.cdc_vuart_notice(None, None, cdc_iface, sys_tty_root=str(sys_tty)) is None
    assert runner.cdc_vuart_notice("uart0", None, kis_iface, sys_tty_root=str(sys_tty)) is None


def test_log_vuart_raises_dtr_writes_file_and_recovers(tmp_path):
    import threading
    runner = load_runner()
    stop = threading.Event()
    opened = []
    chunks = [b"panic(cpu 6 caller 0x1234): ", OSError("usb glitch"), b"test panic\n"]

    class FakeSerial:
        def __init__(self, port, baudrate, **kwargs):
            self.port = port
            self.baudrate = baudrate
            self.kwargs = kwargs
            self.dtr = False
            self.rts = False
            self.is_open = True
            self.closed = False
            opened.append(self)

        @property
        def in_waiting(self):
            return 16

        def read(self, _size=1):
            if not chunks:
                stop.set()
                return b""
            item = chunks.pop(0)
            if isinstance(item, BaseException):
                raise item
            return item

        def close(self):
            self.is_open = False
            self.closed = True

    out_path = tmp_path / "vuart.log"
    runner.log_vuart("/dev/ttyACM1", out_path, stop, serial_cls=FakeSerial, sleep_fn=lambda _: None)

    assert len(opened) == 2
    assert all(s.dtr is True and s.rts is True and s.closed is True for s in opened)
    assert out_path.read_bytes() == b"panic(cpu 6 caller 0x1234): test panic\n"


def test_log_vuart_stdout_prefixes_lines_and_flushes_tail():
    import threading
    runner = load_runner()
    stop = threading.Event()
    chunks = [b"line one\r\npartial", b" two"]
    lines = []

    class FakeSerial:
        def __init__(self, *_args, **_kwargs):
            self.dtr = False
            self.rts = False
            self.is_open = True

        @property
        def in_waiting(self):
            return 32

        def read(self, _size=1):
            if not chunks:
                stop.set()
                return b""
            return chunks.pop(0)

        def close(self):
            self.is_open = False

    runner.log_vuart("/dev/ttyACM1", "-", stop, serial_cls=FakeSerial, sleep_fn=lambda _: None,
                     out_fn=lambda msg, flush=False: lines.append(msg))
    assert lines == ["VUART> line one", "VUART> partial two"]
    assert "AURA_VUART_LOG" in runner.KNOWN_ENV
    assert "AURA_VUART_PORT" in runner.KNOWN_ENV


def test_start_vuart_capture_waits_for_dtr_ready_and_fails_on_initial_open_error(tmp_path):
    import threading
    runner = load_runner()
    gate = threading.Event()
    opened = []

    class DelayedSerial:
        def __init__(self, port, *_args, **_kwargs):
            gate.wait(timeout=2)
            self.port = port
            self.dtr = False
            self.rts = False
            self.is_open = True
            opened.append(self)

        @property
        def in_waiting(self):
            return 0

        def read(self, _size=1):
            return b""

        def close(self):
            self.is_open = False

    def release():
        gate.set()

    timer = threading.Timer(0.05, release)
    timer.start()
    try:
        stop, thread = runner.start_vuart_capture(
            "/dev/ttyACM1", tmp_path / "v.log", serial_cls=DelayedSerial, sleep_fn=lambda _: None
        )
        # Returning from start_vuart_capture guarantees open + DTR=1 already ran.
        assert len(opened) == 1
        assert opened[0].dtr is True and opened[0].rts is True
        stop.set()
        thread.join(timeout=2)
        assert not thread.is_alive()
    finally:
        timer.cancel()

    class FailingSerial:
        def __init__(self, *_args, **_kwargs):
            raise OSError("busy")

    with pytest.raises(SystemExit, match="failed to open CDC virtual UART"):
        runner.start_vuart_capture(
            "/dev/ttyACM1", tmp_path / "v2.log", serial_cls=FailingSerial, sleep_fn=lambda _: None
        )


def test_log_vuart_reconnect_follows_reenumerated_cdc_tty_and_respects_override(tmp_path):
    import threading
    runner = load_runner()
    usb_dev = tmp_path / "devices" / "usb1" / "1-1"
    if0 = usb_dev / "1-1:1.0"
    if2_tty = usb_dev / "1-1:1.2" / "tty"
    if0.mkdir(parents=True)
    (if2_tty / "ttyACM1").mkdir(parents=True)
    sys_tty = tmp_path / "sys_class_tty"
    (sys_tty / "ttyACM0").mkdir(parents=True)
    (sys_tty / "ttyACM0" / "device").symlink_to(if0)

    resolver = runner.make_vuart_port_resolver("/dev/ttyACM0", sys_tty_root=str(sys_tty))
    stop = threading.Event()
    ports_opened = []
    calls = {"n": 0}

    class ReenumSerial:
        def __init__(self, port, *_args, **_kwargs):
            ports_opened.append(port)
            self.dtr = False
            self.rts = False
            self.is_open = True

        @property
        def in_waiting(self):
            return 16

        def read(self, _size=1):
            calls["n"] += 1
            if calls["n"] == 1:
                # Simulate USB re-enumeration: old ttyACM0/ttyACM1 vanish, new ttyACM3 appears.
                (sys_tty / "ttyACM0" / "device").unlink()
                (if2_tty / "ttyACM1").rmdir()
                (if2_tty / "ttyACM3").mkdir()
                raise OSError("usb disconnect")
            stop.set()
            return b"after reenum\n"

        def close(self):
            self.is_open = False

    out_path = tmp_path / "reenum.log"
    runner.log_vuart("/dev/ttyACM1", out_path, stop, serial_cls=ReenumSerial,
                     sleep_fn=lambda _: None, port_resolver=resolver)
    assert ports_opened == ["/dev/ttyACM1", "/dev/ttyACM3"]
    assert out_path.read_bytes() == b"after reenum\n"

    # Explicit port override (port_resolver=None) must keep retrying the explicit path.
    stop2 = threading.Event()
    override_ports = []
    calls2 = {"n": 0}

    class OverrideSerial:
        def __init__(self, port, *_args, **_kwargs):
            override_ports.append(port)
            self.dtr = False
            self.rts = False
            self.is_open = True

        @property
        def in_waiting(self):
            return 8

        def read(self, _size=1):
            calls2["n"] += 1
            if calls2["n"] == 1:
                raise OSError("blip")
            stop2.set()
            return b"ok\n"

        def close(self):
            self.is_open = False

    runner.log_vuart("/dev/ttyUSB9", tmp_path / "override.log", stop2, serial_cls=OverrideSerial,
                     sleep_fn=lambda _: None, port_resolver=None)
    assert override_ports == ["/dev/ttyUSB9", "/dev/ttyUSB9"]


def test_enter_and_tail_guest_stops_vuart_on_flush_error_and_waits_when_tail_zero():
    import threading
    runner = load_runner()

    # 1. A failing post-entry flush must still stop and join the vuart worker.
    stop = threading.Event()
    worker = threading.Thread(target=lambda: stop.wait(timeout=5), daemon=True)
    worker.start()
    proxy = MagicMock()
    proxy.P_CALL = 1
    bad_dev = SimpleNamespace(port="/dev/ttyAMA0", flush=MagicMock(side_effect=OSError("flush failed")))
    iface = SimpleNamespace(devpath="/dev/ttyAMA0", dev=bad_dev, is_kis=False)

    with pytest.raises(OSError, match="flush failed"):
        runner.enter_and_tail_guest(proxy, {"sptm_virt_enter": 0x1000}, iface, secs=0, idle=10,
                                    vuart_stop=stop, vuart_thread=worker)
    assert stop.is_set()
    assert not worker.is_alive()

    # 2. With secs=0 and vuart_thread active, enter_and_tail_guest waits for capture rather than
    #    stopping immediately before the guest emits anything.
    stop2 = threading.Event()
    captured = []

    def short_worker():
        captured.append("started")
        stop2.wait(timeout=0.1)
        captured.append("done")

    worker2 = threading.Thread(target=short_worker, daemon=True)
    worker2.start()
    usb_iface = SimpleNamespace(devpath="/dev/ttyACM0", dev=SimpleNamespace(port="/dev/ttyACM0"),
                                is_kis=False)
    runner.enter_and_tail_guest(proxy, {"sptm_virt_enter": 0x1000}, usb_iface, secs=0, idle=10,
                                vuart_stop=stop2, vuart_thread=worker2)
    assert captured == ["started", "done"]
    assert stop2.is_set()
    assert not worker2.is_alive()


def test_vuart_port_resolver_stays_pinned_when_proxy_tty_reassigned_to_other_usb_device(tmp_path):
    runner = load_runner()
    # Original target USB device on port 1-1: ttyACM0 (if0) + ttyACM1 (if2).
    dev_a = tmp_path / "devices" / "usb1" / "1-1"
    a_if0 = dev_a / "1-1:1.0"
    a_if2_tty = dev_a / "1-1:1.2" / "tty"
    a_if0.mkdir(parents=True)
    (a_if2_tty / "ttyACM1").mkdir(parents=True)
    (dev_a / "idVendor").write_text("1209\n")
    (dev_a / "idProduct").write_text("316d\n")

    # Unrelated USB device on port 1-2 with its own CDC interfaces.
    dev_b = tmp_path / "devices" / "usb1" / "1-2"
    b_if0 = dev_b / "1-2:1.0"
    b_if2_tty = dev_b / "1-2:1.2" / "tty"
    b_if0.mkdir(parents=True)
    (b_if2_tty / "ttyACM4").mkdir(parents=True)
    (dev_b / "idVendor").write_text("dead\n")
    (dev_b / "idProduct").write_text("beef\n")

    sys_tty = tmp_path / "sys_class_tty"
    (sys_tty / "ttyACM0").mkdir(parents=True)
    (sys_tty / "ttyACM0" / "device").symlink_to(a_if0)

    resolver = runner.make_vuart_port_resolver("/dev/ttyACM0", sys_tty_root=str(sys_tty))
    assert resolver() == "/dev/ttyACM1"

    # Device A re-enumerates its sibling as ttyACM3 while Device B acquires ttyACM0 -> ttyACM4.
    (sys_tty / "ttyACM0" / "device").unlink()
    (sys_tty / "ttyACM0" / "device").symlink_to(b_if0)
    (a_if2_tty / "ttyACM1").rmdir()
    (a_if2_tty / "ttyACM3").mkdir()
    assert resolver() == "/dev/ttyACM3"

    # While Device A is absent mid-reconnect, resolver must return None rather than Device B's tty.
    (a_if2_tty / "ttyACM3").rmdir()
    assert resolver() is None

    # If a different USB device replaces Device A on port 1-1, identity check refuses it.
    (dev_a / "idProduct").write_text("9999\n")
    (a_if2_tty / "ttyACM5").mkdir()
    assert resolver() is None


def test_parse_tail_options_ignores_unused_idle_when_tail_secs_is_zero():
    runner = load_runner()
    assert runner.parse_tail_options({"AURA_TAIL_SECS": "0", "AURA_TAIL_IDLE": "not-a-number"}) == (0, None)
    assert runner.parse_tail_options({"AURA_TAIL_IDLE": "bogus"}) == (0, None)
    assert runner.parse_tail_options({"AURA_TAIL_SECS": "15"}) == (15, 10.0)
    assert runner.parse_tail_options({"AURA_TAIL_SECS": "15", "AURA_TAIL_IDLE": "2.5"}) == (15, 2.5)
    with pytest.raises(ValueError):
        runner.parse_tail_options({"AURA_TAIL_SECS": "15", "AURA_TAIL_IDLE": "not-a-number"})



