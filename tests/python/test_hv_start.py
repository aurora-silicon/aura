# SPDX-License-Identifier: MIT
import io
import sys
from contextlib import redirect_stdout
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "proxyclient"))

from aura import hv


class FakeADT(dict):
    def build(self):
        return b""


def test_entrypoint_visible_on_buffered_stdout_before_hv_start(monkeypatch):
    monkeypatch.setattr(hv, "signal", Mock())
    monkeypatch.setattr(hv, "set_sigquit_stackdump_handler", Mock())
    proxy = Mock()
    guest = hv.HV(Mock(), proxy, Mock())
    guest.iodev = hv.IODEV.DOCKCHANNEL_UART
    guest.map_essential = Mock()
    guest.pt_update = Mock()
    guest.adt = FakeADT(cpus=[SimpleNamespace(state="running", cpu_id=0, cluster_id=0)])
    guest.u.ba.devtree_size = 0x4000
    guest.adt_base = guest.guest_base = 0x10000
    guest.bootargs_off = 0x4000
    guest.entry = 0x18000
    guest.emulate_sprr = True

    raw = io.BytesIO()

    def check_output(entry, bootargs):
        # Inspect the bytes while the real proxy would be waiting for the guest.
        assert raw.getvalue().endswith(b"Jumping to entrypoint at 0x18000\n")

    proxy.hv_start.side_effect = check_output
    with io.TextIOWrapper(raw, encoding="utf-8", line_buffering=False) as stdout:
        with redirect_stdout(stdout):
            guest.start()
    proxy.hv_start.assert_called_once_with(0x18000, 0x14000)
