"""The T6040 keeps the generic USB gadget; only the explicit CDC handoff selects usb_t6040_init()."""
from pathlib import Path
import re

REPO = Path(__file__).resolve().parents[2]


def function(source, name):
    match = re.search(r"^(?:static )?(?:bool|void|int|enum \w+) " + name + r"\([^;]*?\)\s*\{", source, re.M | re.S)
    assert match, name
    end, depth = match.end(), 1
    while depth:
        depth += (source[end] == "{") - (source[end] == "}")
        end += 1
    return source[match.start():end]


def test_t6040_not_deferred():
    usb = (REPO / "src/usb.c").read_text()
    deferred = function(usb, "usb_cdc_deferred_usb2")
    assert "atc-phy,t6050" in deferred
    # usb_init(), usb_iodev_init(), usb_phy_bringup() and usb_iodev_bringup() return early on a
    # deferred PHY, so a T6040 there would lose the generic gadget and proxy.
    assert "t6040" not in deferred
    for name in ("usb_init", "usb_iodev_init"):
        assert "usb_cdc_t6040_usb2" not in function(usb, name)


def test_explicit_handoff_selects_t6040():
    usb = (REPO / "src/usb.c").read_text()
    start = function(usb, "usb_cdc_link_start")
    assert "usb_cdc_t6040_usb2()" in start
    t6040 = start.index("dwc = usb_t6040_init(")
    assert start.index("iodev_get_opaque(IODEV_USB0)") < t6040
    cdc = (REPO / "src/usb_cdc.c").read_text()
    assert "usb_cdc_t6040_usb2()" in function(cdc, "usb2_target")


def test_full_speed_request_is_session_scoped():
    cdc = (REPO / "src/usb_cdc.c").read_text()
    for name in ("usb_cdc_cancel", "usb_cdc_cleanup"):
        assert "usb_dwc3_usb2_full_speed = false;" in function(cdc, name), name


def test_full_speed_request_consumed_by_the_explicit_start():
    cdc = (REPO / "src/usb_cdc.c").read_text()
    poll = function(cdc, "usb_cdc_poll")
    start = poll.index("usb_cdc_link_start(cdc_set_step, false)")
    clear = poll.index("usb_dwc3_usb2_full_speed = false;", start)
    # Cleared on success and on every failure exit, including a refused start (USB0 owned).
    assert clear < poll.index("goto usb2_failed", start)


def test_carrier_window_leaves_usb0_to_the_explicit_handoff():
    proxy = (REPO / "src/uartproxy.c").read_text()
    wait = function(proxy, "uartproxy_wait_stage1")
    # A T6040 window boot on the inherited DockChannel carrier must not bring the generic gadget
    # up on USB0: usb_cdc_link_start() refuses while it owns USB0 (J616s row 2026-11-30, 0x103).
    skip = wait.index("usb_cdc_t6040_usb2() && dockchannel_uart_host_seen()")
    assert skip < wait.index("usb_iodev_init();")
    branch = wait[skip:wait.index("} else {", skip)]
    assert "usb_init" not in branch and "usb_iodev_init" not in branch


def test_t6040_released_pipe_in_reset_is_retired():
    usb = (REPO / "src/usb.c").read_text()
    start = usb.index("static dwc3_dev_t *usb_t6040_init(")
    body = usb[start:usb.index("\n}\n", start)]
    # J616s row 2026-11-30 (0x203): the installed Stage 1 leaves mux 0x22 with the DWC3 in reset;
    # that state must be accepted before any DWC3 register read (a core in reset can't be read).
    held = body.index("!(aon & PIPEHANDLER_AON_GEN_DWC3_RESET_N) && mux == 0x22")
    assert held < body.index("read32(regs.dwc + DWC3_GCTL)")
    # A core out of reset must still prove it is stopped.
    assert "bool retired" in body[held:]
    # T6050 is unchanged (no row covers it).
    t6050 = usb[usb.index("static dwc3_dev_t *usb_t6050_init("):start]
    assert "already retired" not in t6050


def test_uartproxy_sees_the_build_config():
    # The carrier-window skip is under #ifdef DEBUGUSB_PROXY, which build_cfg.h defines. Without
    # the include the skip was compiled out of the debug build too (J616s row 2026-11-30, 0x103).
    proxy = (REPO / "src/uartproxy.c").read_text()
    include = proxy.index('#include "../build/build_cfg.h"')
    assert include < proxy.index("#ifdef DEBUGUSB_PROXY")


def test_full_speed_bulk_out_takes_one_packet_per_trb():
    # A 64-byte full-speed request is one full packet and Linux cdc_acm sends no ZLP after it, so
    # a 16 KiB OUT TRB never completes (J616s fs row 2026-11-30): one packet per TRB at full speed.
    impl = (REPO / "src/usb_dwc3_impl.inc").read_text()
    start = impl.index("static void usb_dwc3_cdc_start_bulk_out_xfer(")
    body = impl[start:impl.index("\n}\n", start)]
    assert "dev->bulk_mps == CDC_FS_BULK_PACKET_SIZE ? CDC_FS_BULK_PACKET_SIZE" in body
    start = impl.index("static bool usb_dwc3_cdc_copy_bulk_out_progress(")
    body = impl[start:impl.index("\n}\n", start)]
    usb2 = body[:body.index("#else")]
    assert "dev->endpoints[ep].transfer_length - remaining" in usb2
    assert "XFER_SIZE - remaining" not in usb2
