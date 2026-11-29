"""The T6040 keeps the generic USB gadget; only the explicit CDC handoff selects usb_t6040_init()."""
from pathlib import Path
import re

REPO = Path(__file__).resolve().parents[2]


def function(source, name):
    match = re.search(r"^(?:static )?(?:bool|void|int) " + name + r"\([^;]*?\)\s*\{", source, re.M | re.S)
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
