# SPDX-License-Identifier: MIT
"""Regression checks for the Windows DFU USB2 proxy control HVC ("AURAUSBP").

Verifies:
1. Capability bit layout keeps Deep WFI at BIT(0), Standby Wake at BIT(1),
   SoC Sleep at BIT(2), USB Proxy Ctl at BIT(3) and Standby Sleep at BIT(5), with separate query
   predicates in hv_fb_shadow.c and separate HVC handlers in hv_exc_sysreg.c
   plus NV2 passthrough in hv_nv2.c.
2. Compiling and executing the real production usb_proxy_ctl_request(),
   usb_proxy_ctl_service(), usb_dwc3_proxy_ctl(), and
   usb_dwc3_hs_service_reattach() functions against a minimal host stub:
   - On an unsupported PHY (usb_proxy_phy_supported() == false): DETACH and
     PAUSE return 0 before enqueueing, leave usb_proxy_pending_ctl unchanged,
     and leave a running HS controller un-halted even if a stale/direct
     pending request is present.
   - On a supported PHY (usb_proxy_phy_supported() == true): DETACH and PAUSE
     return 1, do not halt outside events_owner, halt cleanly when serviced
     under events_owner, and REATTACH + auto-reattach transitions work.
"""

from pathlib import Path
import re
import subprocess
import sys
import tempfile

sys.path.insert(0, str(Path(__file__).resolve().parent))
from host_compiler import host_cc

REPO = Path(__file__).resolve().parents[2]
SRC = REPO / "src"
WIN = SRC / "hv/windows"


def no_comments(text: str) -> str:
    text = re.sub(r"/\*.*?\*/", "", text, flags=re.S)
    return re.sub(r"//[^\n]*", "", text)


def extract_function(text: str, signature: str) -> str:
    idx = text.index(signature)
    brace = text.index("{", idx)
    depth = 0
    for i in range(brace, len(text)):
        c = text[i]
        if c == "{":
            depth += 1
        elif c == "}":
            depth -= 1
            if depth == 0:
                return text[idx:i + 1]
    raise AssertionError(f"unterminated function {signature}")


def define(text: str, name: str) -> str:
    m = re.search(rf"#define\s+{name}\s+(\S+)", text)
    assert m, name
    return m.group(1)


def test_capability_bits_and_dispatch():
    hv_h = (WIN / "hv.h").read_text()
    assert define(hv_h, "HV_AURA_CAP_DEEP_WFI") == "BIT(0)"
    assert define(hv_h, "HV_AURA_CAP_STANDBY_WAKE") == "BIT(1)"
    assert define(hv_h, "HV_AURA_CAP_SOC_SLEEP") == "BIT(2)"
    assert define(hv_h, "HV_AURA_CAP_USB_PROXY_CTL") == "BIT(3)"
    assert define(hv_h, "HV_AURA_CAP_STANDBY_SLEEP") == "BIT(5)"

    magic = int(define(hv_h, "HV_USB_PROXY_CTL_MAGIC").rstrip("ULul"), 16)
    assert magic.to_bytes(8, "big") == b"AURAUSBP"
    assert [
        define(hv_h, f"HV_USB_PROXY_CTL_{op}")
        for op in ("REATTACH", "REATTACH_IF_UNSEEN", "DETACH", "PAUSE")
    ] == ["1ULL", "2ULL", "3ULL", "4ULL"]

    fb = no_comments((WIN / "hv_fb_shadow.c").read_text())
    assert re.search(r"if\s*\(hv_sleep_supported\(\)\)\s*out_caps\s*\|=\s*HV_AURA_CAP_SOC_SLEEP;", fb)
    assert re.search(
        r"if\s*\(usb_proxy_phy_supported\(\)\)\s*out_caps\s*\|=\s*HV_AURA_CAP_USB_PROXY_CTL;", fb
    )
    assert re.search(
        r"if\s*\(hv_s2r_soc_can_commit\(\)\)\s*out_caps\s*\|=\s*HV_AURA_CAP_STANDBY_SLEEP;", fb
    )

    sysreg = no_comments((WIN / "hv_exc_sysreg.c").read_text())
    call = extract_function(sysreg, "bool hv_handle_aura_call(struct exc_info *ctx)")
    assert "HV_SLEEP_CTL_MAGIC" in call
    assert "HV_STANDBY_CTL_MAGIC" in call
    assert re.search(
        r"HV_USB_PROXY_CTL_MAGIC\)\s*\{\s*ctx->regs\[0\]\s*=\s*usb_proxy_ctl_request\(ctx->regs\[1\]\);",
        call,
    )

    nv2 = (WIN / "hv_nv2.c").read_text()
    assert "ctx->regs[0] == HV_USB_PROXY_CTL_MAGIC ||" in nv2


def test_dwc3_init_and_ep0_poll_scoped_to_hs_windows_proxy():
    inc = (SRC / "usb_dwc3_impl.inc").read_text()
    init_fn = extract_function(inc, "dwc3_dev_t *usb_dwc3_init(uintptr_t regs, dart_dev_t *dart)")
    assert "#elif defined(AURA_WINDOWS)" in init_fn
    assert "if (usb_proxy_phy_supported())" in init_fn
    # Ensure SuperSpeed keeps the unmodified SUSPHY-only writes without ENBLSLPM/DSBLCLKGTNG
    ss_block = init_fn[init_fn.index("#if USB_DWC3_SUPERSPEED"):init_fn.index("#elif defined(AURA_WINDOWS)")]
    assert "DWC3_GUSB2PHYCFG_ENBLSLPM" not in ss_block
    assert "DWC3_GCTL_DSBLCLKGTNG" not in ss_block

    ev_fn = extract_function(inc, "void usb_dwc3_handle_events(dwc3_dev_t *dev)")
    assert "#if !USB_DWC3_SUPERSPEED && defined(AURA_WINDOWS)" in ev_fn
    assert "usb_proxy_phy_supported()" in ev_fn


def test_proxy_ctl_runtime_behavior_compiled():
    cc = host_cc()

    usb_c = (SRC / "usb.c").read_text()
    inc = (SRC / "usb_dwc3_impl.inc").read_text()

    fn_supported = extract_function(usb_c, "bool usb_proxy_phy_supported(void)")
    fn_request = extract_function(usb_c, "u64 usb_proxy_ctl_request(u64 action)")
    fn_service = extract_function(usb_c, "void usb_proxy_ctl_service(iodev_id_t iodev)")
    fn_proxy_ctl = extract_function(inc, "void usb_dwc3_proxy_ctl(dwc3_dev_t *dev, u64 action)")
    fn_reattach = extract_function(inc, "static bool usb_dwc3_hs_service_reattach(dwc3_dev_t *dev)")

    harness = f"""
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

typedef uint8_t  u8;
typedef uint32_t u32;
typedef uint64_t u64;

#define IODEV_USB0 0
#define USB_IODEV_COUNT 4
typedef int iodev_id_t;

#define USB_DWC3_PROXY_CTL_REATTACH           1ULL
#define USB_DWC3_PROXY_CTL_REATTACH_IF_UNSEEN 2ULL
#define USB_DWC3_PROXY_CTL_DETACH             3ULL
#define USB_DWC3_PROXY_CTL_PAUSE              4ULL

#define USB_DWC3_EP0_STATE_IDLE         0
#define USB_DWC3_EP0_STATE_SETUP_HANDLE 1

#define DWC3_DCTL 0xC704u
#define DWC3_DCTL_RUN_STOP        (1u << 31)
#define DWC3_DCTL_CSFTRST         (1u << 30)
#define DWC3_DCTL_ULSTCHNGREQ_MASK (0xFu << 5)

enum hs_reattach_state {{
    HS_REATTACH_IDLE = 0,
    HS_REATTACH_DETACHED = 1,
    HS_REATTACH_PHY_OFF_WAIT = 2,
    HS_REATTACH_PHY_ON_WAIT = 3,
    HS_REATTACH_DWC3_RESET_WAIT = 4,
}};

#define HS_REATTACH_PHY_OFF_MS  30U
#define HS_REATTACH_PHY_ON_MS   10U
#define HS_REATTACH_RST_MAX_MS  500U
#define HS_REATTACH_AUTO_MS     2500U

typedef struct dwc3_dev {{
    uintptr_t regs;
    bool failed;
    bool shutting_down;
    int ep0_state;
    u32 pending_proxy_ctl;
    bool host_configured;
    bool reattach_requested;
    bool reattach_paused;
    u8 reattach_state;
    u64 reattach_ts_ms;
    u64 last_auto_reattach_ms;
    u64 last_usb_event_ms;
}} dwc3_dev_t;

static uintptr_t usb0_proxy_phy_base = 0;
static bool usb0_proxy_eusb2 = false;
static u32 usb_proxy_pending_ctl = 0;

static u64 fake_now_ms = 1000;
static u32 fake_dctl = DWC3_DCTL_RUN_STOP;
static unsigned halt_calls = 0;
static unsigned restart_calls = 0;
static unsigned phy_on_begin_calls = 0;
static unsigned phy_on_finish_calls = 0;
static dwc3_dev_t *active_dev = NULL;

static u64 get_ticks(void) {{ return fake_now_ms; }}
static u64 ticks_to_msecs(u64 t) {{ return t; }}
static u32 read32(uintptr_t addr) {{ (void)addr; return fake_dctl; }}
static void mask32(uintptr_t addr, u32 clear, u32 set) {{
    (void)addr;
    fake_dctl = (fake_dctl & ~clear) | set;
}}
#define usb_debug_printf(...) ((void)0)

static void *iodev_get_opaque(iodev_id_t id) {{
    return (id == IODEV_USB0) ? active_dev : NULL;
}}
static void usb_proxy_phy_power_on_begin(void) {{ phy_on_begin_calls++; }}
static void usb_proxy_phy_power_on_finish(void) {{ phy_on_finish_calls++; }}
static void usb_dwc3_hs_reattach_halt(dwc3_dev_t *dev) {{
    (void)dev;
    halt_calls++;
    fake_dctl &= ~DWC3_DCTL_RUN_STOP;
}}
static int usb_dwc3_hs_reattach_restart_dwc3(dwc3_dev_t *dev) {{
    (void)dev;
    restart_calls++;
    fake_dctl |= DWC3_DCTL_RUN_STOP;
    return 0;
}}

void usb_dwc3_proxy_ctl(dwc3_dev_t *dev, u64 action);

{fn_supported}
{fn_request}
{fn_service}
{fn_proxy_ctl}
{fn_reattach}

int main(void) {{
    dwc3_dev_t dev = {{0}};
    dev.ep0_state = USB_DWC3_EP0_STATE_IDLE;
    dev.reattach_state = HS_REATTACH_IDLE;
    dev.last_auto_reattach_ms = fake_now_ms;
    dev.last_usb_event_ms = fake_now_ms;
    active_dev = &dev;

    /* 1. Unsupported PHY: DETACH / PAUSE / REATTACH must return 0, leave queue
     *    unchanged, and leave a running HS controller completely untouched. */
    usb0_proxy_eusb2 = false;
    usb0_proxy_phy_base = 0;
    assert(!usb_proxy_phy_supported());

    assert(usb_proxy_ctl_request(USB_DWC3_PROXY_CTL_DETACH) == 0);
    assert(usb_proxy_pending_ctl == 0);
    assert(usb_proxy_ctl_request(USB_DWC3_PROXY_CTL_PAUSE) == 0);
    assert(usb_proxy_pending_ctl == 0);
    assert(usb_proxy_ctl_request(USB_DWC3_PROXY_CTL_REATTACH) == 0);
    assert(usb_proxy_pending_ctl == 0);
    assert(usb_proxy_ctl_request(USB_DWC3_PROXY_CTL_REATTACH_IF_UNSEEN) == 0);
    assert(usb_proxy_pending_ctl == 0);

    /* Even if pending queues were forced or usb_dwc3_proxy_ctl called directly,
     * an unsupported PHY must keep the controller running and never halt. */
    usb_proxy_pending_ctl = USB_DWC3_PROXY_CTL_DETACH;
    usb_proxy_ctl_service(IODEV_USB0);
    assert(usb_proxy_pending_ctl == USB_DWC3_PROXY_CTL_DETACH);
    assert(dev.pending_proxy_ctl == 0);
    usb_proxy_pending_ctl = 0;

    usb_dwc3_proxy_ctl(&dev, USB_DWC3_PROXY_CTL_DETACH);
    assert(dev.pending_proxy_ctl == 0);
    dev.pending_proxy_ctl = USB_DWC3_PROXY_CTL_DETACH;
    assert(usb_dwc3_hs_service_reattach(&dev) == false);
    assert(halt_calls == 0);
    assert((fake_dctl & DWC3_DCTL_RUN_STOP) != 0);
    assert(dev.reattach_state == HS_REATTACH_IDLE);
    assert(dev.reattach_paused == false);

    dev.pending_proxy_ctl = USB_DWC3_PROXY_CTL_PAUSE;
    assert(usb_dwc3_hs_service_reattach(&dev) == false);
    assert(halt_calls == 0);
    assert((fake_dctl & DWC3_DCTL_RUN_STOP) != 0);
    assert(dev.reattach_state == HS_REATTACH_IDLE);
    assert(dev.reattach_paused == false);

    /* Auto-reattach timer must also never fire on an unsupported PHY. */
    dev.pending_proxy_ctl = 0;
    fake_now_ms += HS_REATTACH_AUTO_MS + 1000;
    assert(usb_dwc3_hs_service_reattach(&dev) == false);
    assert(halt_calls == 0);
    assert((fake_dctl & DWC3_DCTL_RUN_STOP) != 0);

    /* 2. Supported PHY: requests enqueue atomically, never halt outside events_owner,
     *    and halt cleanly inside usb_dwc3_hs_service_reattach(). */
    usb0_proxy_eusb2 = true;
    usb0_proxy_phy_base = 0x1000;
    assert(usb_proxy_phy_supported());

    /* Invalid actions rejected without touching queue. */
    assert(usb_proxy_ctl_request(0) == 0 && usb_proxy_pending_ctl == 0);
    assert(usb_proxy_ctl_request(5) == 0 && usb_proxy_pending_ctl == 0);

    /* DETACH: enqueued via request -> service (no halt yet!) -> halted in service_reattach. */
    assert(usb_proxy_ctl_request(USB_DWC3_PROXY_CTL_DETACH) == 1);
    assert(usb_proxy_pending_ctl == USB_DWC3_PROXY_CTL_DETACH);
    usb_proxy_ctl_service(IODEV_USB0);
    assert(usb_proxy_pending_ctl == 0);
    assert(dev.pending_proxy_ctl == USB_DWC3_PROXY_CTL_DETACH);
    assert(halt_calls == 0);
    assert((fake_dctl & DWC3_DCTL_RUN_STOP) != 0);

    assert(usb_dwc3_hs_service_reattach(&dev) == true);
    assert(dev.pending_proxy_ctl == 0);
    assert(halt_calls == 1);
    assert((fake_dctl & DWC3_DCTL_RUN_STOP) == 0);
    assert(dev.reattach_state == HS_REATTACH_DETACHED);
    assert(dev.reattach_paused == true);

    /* PAUSE while already detached must not double-halt. */
    assert(usb_proxy_ctl_request(USB_DWC3_PROXY_CTL_PAUSE) == 1);
    usb_proxy_ctl_service(IODEV_USB0);
    assert(usb_dwc3_hs_service_reattach(&dev) == true);
    assert(halt_calls == 1);
    assert(dev.reattach_state == HS_REATTACH_DETACHED);

    /* REATTACH transitions out of DETACHED cleanly. */
    fake_now_ms += HS_REATTACH_PHY_OFF_MS + 5;
    assert(usb_proxy_ctl_request(USB_DWC3_PROXY_CTL_REATTACH) == 1);
    usb_proxy_ctl_service(IODEV_USB0);
    assert(usb_dwc3_hs_service_reattach(&dev) == true);
    assert(phy_on_begin_calls == 1);
    assert(dev.reattach_state == HS_REATTACH_PHY_ON_WAIT);

    /* Finish PHY on -> DWC3 soft reset -> restart back to IDLE. */
    fake_now_ms += HS_REATTACH_PHY_ON_MS + 5;
    assert(usb_dwc3_hs_service_reattach(&dev) == true);
    assert(phy_on_finish_calls == 1);
    assert(dev.reattach_state == HS_REATTACH_DWC3_RESET_WAIT);
    fake_dctl &= ~DWC3_DCTL_CSFTRST;
    assert(usb_dwc3_hs_service_reattach(&dev) == false);
    assert(restart_calls == 1);
    assert(dev.reattach_state == HS_REATTACH_IDLE);
    assert((fake_dctl & DWC3_DCTL_RUN_STOP) != 0);

    /* Auto-reattach still triggers on untethered boot when supported & unconfigured. */
    dev.host_configured = false;
    dev.reattach_paused = false;
    dev.last_auto_reattach_ms = fake_now_ms;
    dev.last_usb_event_ms = fake_now_ms;
    fake_now_ms += HS_REATTACH_AUTO_MS + 10;
    assert(usb_dwc3_hs_service_reattach(&dev) == true);
    assert(halt_calls == 2);
    assert(dev.reattach_state == HS_REATTACH_PHY_OFF_WAIT);

    printf("usb_proxy_ctl_host: all checks passed\\n");
    return 0;
}}
"""

    with tempfile.TemporaryDirectory() as tmp:
        src_path = Path(tmp) / "usb_proxy_ctl_test.c"
        bin_path = Path(tmp) / "usb_proxy_ctl_test"
        src_path.write_text(harness)
        subprocess.run(
            [*cc, "-std=c11", "-Wall", "-Wextra", "-Werror", str(src_path), "-o", str(bin_path)],
            check=True,
        )
        res = subprocess.run([str(bin_path)], check=True, capture_output=True, text=True)
        assert "all checks passed" in res.stdout
