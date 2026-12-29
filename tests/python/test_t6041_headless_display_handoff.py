# SPDX-License-Identifier: MIT
"""Headless T6041 (J575c) internal DCP sleep-host handoff.

Verifies:
- A headless J575c DT without `apple,sleep-host-stop` keeps the existing external-only path
  (no internal handoff, display subsystem and disp0 DART enabled by aura) so older kernels
  continue to boot unchanged.
- A headless J575c DT with `apple,sleep-host-stop` hands off the internal DCP without a panel
  or /vram segment, skips iBoot's dummy boot framebuffer pages on disp0 SID 0, leaves the
  display subsystem and disp0 DART disabled for the kernel gate, adds the boot framebuffer
  memory-region to the display subsystem (preserving any DART-mapped heap segment), and shares
  `dcp-text@` with the external processors.
- A second call is a byte-for-byte no-op.
- Out-of-bounds disp0 pages (outside both firmware segments and /vram) or a zero-sized /vram
  refuse the internal handoff cleanly and fall back to external-only display enablement.
- Panel T6041 Macs (J616c) still refuse an ADT whose DCP segments omit /vram.
- A panel-less M4 Pro (J773s) whose live ADT has no /arm-io/dcp and no /arm-io/disp0, only the
  external processors, gets those handed over and the display subsystem enabled, while the display
  DART the ADT does not have stays disabled and no MMIO is written.
"""

import pytest
from test_t6041_display_handoff import build_host, run

REASONS = {
    "j575c-external-only": "no panel: the internal DCP is not handed over",
    "j575c-sleep-host": "no panel: display subsystem framebuffer added",
    "j575c-sleep-host-heap": "no panel: display subsystem framebuffer added",
    "j575c-sleep-host-repeat": "handoff already published",
    "j575c-sleep-host-bad-disp-pa": "outside the firmware segments",
    "j575c-sleep-host-zero-vram": "outside the firmware segments",
    "j616c-no-vram": "no dcp segment is /vram",
    "j773s-dcpext-only": "display subsystem enabled for the external processors",
    "j773s-dcpext-only-repeat": "display subsystem enabled for the external processors",
    "j773s-dcpext-only-27": "display subsystem enabled for the external processors",
    "j773s-dcpext-only-27-26b131": "display subsystem enabled for the external processors",
    "j773s-dcpext-only-27-dcpext1-only": "display subsystem enabled for the external processors",
    "j773s-dcpext-only-27-repeat": "display subsystem enabled for the external processors",
    "j773s-dcpext-only-27-wrong-uuid": "ADT image uuid is not",
    "j773s-dcpext-only-27-mixed-uuid": "display subsystem enabled for the external processors",
    "j773s-dcpext-only-wrong-os": "no qualified OS firmware for apple,t6041-dcp: nothing done",
}

STAGE1_REASONS = {
    "j773s-dcpext-only": "display subsystem enabled for the external processors",
    "j773s-dcpext-only-27": "display subsystem enabled for the external processors",
    "j773s-dcpext-only-27-stage1-refuse-26b131": "ADT image uuid is not",
}


@pytest.fixture(scope="module")
def host_headless(tmp_path_factory):
    return build_host(
        tmp_path_factory.mktemp("t6041-headless"),
        host_source="t6041_headless_display_host.c",
        defines=("ESP_STAGE2",),
    )


@pytest.fixture(scope="module")
def host_headless_stage1(tmp_path_factory):
    return build_host(
        tmp_path_factory.mktemp("t6041-headless-stage1"),
        host_source="t6041_headless_display_host.c",
    )


@pytest.mark.parametrize("scenario", list(REASONS))
def test_t6041_headless_display_handoff(host_headless, scenario):
    result = run(host_headless, scenario)
    assert result.returncode == 0, result.stdout + result.stderr
    assert REASONS[scenario] in result.stdout, result.stdout
    assert result.stdout.rstrip().endswith(f"{scenario}: pass"), result.stdout
    assert "FAIL" not in result.stdout, result.stdout


@pytest.mark.parametrize("scenario", list(STAGE1_REASONS))
def test_t6041_headless_stage1_display_handoff(host_headless_stage1, scenario):
    result = run(host_headless_stage1, scenario)
    assert result.returncode == 0, result.stdout + result.stderr
    assert STAGE1_REASONS[scenario] in result.stdout, result.stdout
    assert result.stdout.rstrip().endswith(f"{scenario}: pass"), result.stdout
    assert "FAIL" not in result.stdout, result.stdout
