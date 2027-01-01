# SPDX-License-Identifier: MIT
"""Fast UEFI boot, vUART lock-free discard, active tick rate, and FB tick pacing tests.

Failure modes verified:
1. T6030 quiesces the guest virtual timer on entry (matching T6031/T6032/T6034/T8122).
2. hv_vuart_try_fast_access() runs lock-free in hv_exc_sync() (guarded by
   !hv_rendezvous_requested() && !hv_nv2_cpu_in_vm()) without calling any DWC3
   or iodev accessors directly (G6 r3 lock discipline), accelerates polled
   UTRSTAT reads and UTXH writes when detached, and falls back to handle_vuart()
   whenever a CDC host attaches, capture turns on, UCON enables IRQs, or another
   register / non-ISV abort occurs.
3. hv_windows_active_tick_rate() lowers ECV + Fast-IPI lower_tick_when_fb_paused
   SoCs from 5000 Hz to 250 Hz (with BGRA shadow) or 100 Hz (native BGRA) both
   at hv_start() and on hv_fb_shadow_ctl(RESUME), without altering non-ECV or
   slow_primary_tick SoCs.
4. hv_fb_convert_tick() uses 320-line cached slices clamped at hv_fb_height so
   wrap-around never skips top scanlines, enforces <= 1/8 duty cycle and 60 FPS
   pacing, and keeps the 64-line NC fallback and slow_primary_tick paths intact.
"""

from pathlib import Path
import re
import subprocess
import sys

from host_compiler import host_cc

REPO = Path(__file__).resolve().parents[2]
WIN = REPO / "src/hv/windows"
sys.path.insert(0, str(Path(__file__).resolve().parent))

from test_windows_t8142_caps import caps_rows, field  # noqa: E402


def no_comments(text):
    text = re.sub(r"/\*.*?\*/", "", text, flags=re.S)
    return re.sub(r"//[^\n]*", "", text)


def extract_c_fn(text, signature):
    start = text.index(signature)
    brace = text.index("{", start)
    depth = 0
    for i in range(brace, len(text)):
        depth += {"{": 1, "}": -1}.get(text[i], 0)
        if depth == 0:
            return text[start:i + 1]
    raise AssertionError(f"unterminated body for {signature}")


def test_t6030_quiesces_vtimer_and_vuart_fast_path_respects_lock_discipline():
    rows = caps_rows((WIN / "hv_platform.c").read_text())
    t6030 = [r for r in rows if field(r, "chip_id") == "T6030"]
    assert t6030 and all(field(r, "quiesce_guest_vtimer") == "true" for r in t6030)

    vu_c = no_comments((REPO / "src/hv/hv_vuart.c").read_text())
    fast = extract_c_fn(vu_c, "bool hv_vuart_try_fast_access(struct exc_info *ctx, u64 esr, u64 ipa)")
    # G6 r3: unlocked fast path must never touch DWC3, iodev, UART0 MMIO, or AIC directly.
    for forbidden in (r"\busb_dwc3\w*", r"\biodev_\w*", r"\buart_\w*", r"\baic_\w*"):
        assert not re.search(forbidden, fast), forbidden
    assert "__atomic_load_n(&vuart_fast_discard, __ATOMIC_ACQUIRE)" in fast
    assert "(FIELD_GET(ESR_ISS_DABORT_DFSC, esr) & 0x3c) != 0x04" in fast
    assert "ESR_ISS_DABORT_EA" in fast

    upd_irq = extract_c_fn(vu_c, "static void update_irq(void)")
    # IRQ-driven guests must still re-assert AIC SW whenever want_irq is true.
    assert "if (force_poll || want_irq || want_irq != vuart_irq_asserted)" in upd_irq

    exc_c = no_comments((WIN / "hv_exc.c").read_text())
    sync = extract_c_fn(exc_c, "void hv_exc_sync(struct exc_info *ctx)")
    assert "!hv_rendezvous_requested() && !hv_nv2_cpu_in_vm()" in sync
    vu_idx = sync.index("hv_vuart_try_fast_access(ctx, esr, ipa)")
    assert vu_idx < sync.index("hv_get_context(ctx);")
    assert "hv_el2_cause(HV_EL2_SYNC);" in sync[vu_idx:vu_idx + 220]

    hv_c = no_comments((WIN / "hv.c").read_text())
    tick = extract_c_fn(hv_c, "void hv_tick(struct exc_info *ctx)")
    assert "hv_fb_convert_tick();" in tick
    assert "hv_fb_convert_slice(HV_FB_SLICE_TICK)" not in tick

    fb_c = no_comments((WIN / "hv_fb_shadow.c").read_text())
    ctl = extract_c_fn(fb_c, "u64 hv_fb_shadow_ctl(u64 action)")
    assert "hv_windows_active_tick_rate()" in ctl
    # Clearing hv_fb_tick_next_due must publish before clearing hv_fb_paused.
    assert ctl.index("__atomic_store_n(&hv_fb_tick_next_due, 0, __ATOMIC_RELEASE)") < ctl.index(
        "__atomic_exchange_n(&hv_fb_paused, 0, __ATOMIC_RELEASE)"
    )


def test_fast_boot_vuart_tick_and_fb_pacing_compiled(tmp_path):
    vu_c = (REPO / "src/hv/hv_vuart.c").read_text()
    hv_c = (WIN / "hv.c").read_text()
    fb_c = (WIN / "hv_fb_shadow.c").read_text()

    fn_vuart_fast = extract_c_fn(vu_c, "bool hv_vuart_try_fast_access(struct exc_info *ctx, u64 esr, u64 ipa)")
    fn_tick_rate = extract_c_fn(hv_c, "u64 hv_windows_active_tick_rate(void)")
    fn_fb_tick = extract_c_fn(fb_c, "void hv_fb_convert_tick(void)")

    harness = f"""
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef uint64_t u64;
typedef int64_t s64;

#define BIT(x) (1ULL << (x))
#define GENMASK(h, l) (((~0ULL) - (1ULL << (l)) + 1ULL) & (~0ULL >> (63 - (h))))
#define FIELD_PREP(mask, val) (((u64)(val) << __builtin_ctzll(mask)) & (mask))
#define FIELD_GET(mask, reg)  (((u64)(reg) & (mask)) >> __builtin_ctzll(mask))

/* vUART mocks */
#define ESR_ISS_DABORT_ISV   BIT(24)
#define ESR_ISS_DABORT_SRT   GENMASK(20, 16)
#define ESR_ISS_DABORT_FnV   BIT(10)
#define ESR_ISS_DABORT_EA    BIT(9)
#define ESR_ISS_DABORT_CM    BIT(8)
#define ESR_ISS_DABORT_S1PTR BIT(7)
#define ESR_ISS_DABORT_WnR   BIT(6)
#define ESR_ISS_DABORT_DFSC  GENMASK(5, 0)
#define UTRSTAT              0x010
#define UTXH                 0x020
#define UCON                 0x004
#define UTRSTAT_TXBE         BIT(1)
#define UTRSTAT_TXE          BIT(2)

struct exc_info {{ u64 regs[32]; }};

static bool vuart_fast_discard;
static u64 vuart_base_ipa = 0x235200000ULL;
static bool mock_capture_enabled;
static u64 diag_rd, diag_wr, diag_tx;
#define HV_GUEST_DIAG_INC(f) do {{ \
    if (strcmp(#f, "vuart_rd") == 0) diag_rd++; \
    else if (strcmp(#f, "vuart_wr") == 0) diag_wr++; \
    else if (strcmp(#f, "vuart_tx") == 0) diag_tx++; \
}} while (0)
static bool hv_windows_serial_capture_enabled(void) {{ return mock_capture_enabled; }}

{fn_vuart_fast}

/* Active tick rate mocks */
#define HV_TICK_RATE              5000
#define HV_WFI_WAKE_RATE          250
#define HV_WINDOWS_IDLE_TICK_RATE 100
#define HV_WINDOWS_FB_SHADOW      BIT(1)

struct hv_soc_caps {{
    bool allows_no_fast_ipi;
    bool lower_tick_when_fb_paused;
    bool slow_primary_tick;
}};
static struct hv_soc_caps mock_caps;
static const struct hv_soc_caps *hv_soc_caps_get(void) {{ return &mock_caps; }}
static bool mock_fast_ipi;
static bool hv_fast_ipi(void) {{ return mock_fast_ipi; }}
static bool hv_has_ecv;
static u64 hv_windows_flags;

{fn_tick_rate}

/* FB tick pacing mocks */
#define HV_FB_SLICE_TICK        64
#define HV_FB_SLICE_TICK_CACHED 320
#define HV_FB_TICK_FPS          60
#define HV_FB_TICK_DUTY_DIVISOR 8

static bool mock_fb_active = true;
static bool hv_fb_source_cached = true;
static u32 hv_fb_height = 1890;
static u64 hv_fb_cursor;
static u64 hv_fb_tick_next_due;
static u64 mock_counter;
static u64 mock_slice_cost;
static u64 mock_cntfrq = 24000000ULL;
static u32 last_slice_lines;
static u32 slice_calls;
static u8 line_hits[2048];

#define CNTFRQ_EL0 0
static u64 mrs(int r) {{ (void)r; return mock_cntfrq; }}
static u64 hv_host_counter(void) {{ return mock_counter; }}
static bool hv_fb_shadow_active(void) {{ return mock_fb_active; }}

static void hv_fb_convert_slice(u32 lines)
{{
    u32 y = (u32)(hv_fb_cursor % hv_fb_height);
    assert(y + lines <= hv_fb_height);
    for (u32 i = 0; i < lines; i++)
        line_hits[y + i]++;
    hv_fb_cursor = (y + lines) % hv_fb_height;
    last_slice_lines = lines;
    slice_calls++;
    mock_counter += mock_slice_cost;
}}

{fn_fb_tick}

int main(void)
{{
    /* 1. vUART lock-free fast path tests */
    struct exc_info ctx;
    memset(&ctx, 0, sizeof(ctx));
    u64 esr_s2_l3 = FIELD_PREP(ESR_ISS_DABORT_DFSC, 0x07);
    u64 esr_rd_x3 = ESR_ISS_DABORT_ISV | FIELD_PREP(ESR_ISS_DABORT_SRT, 3) | esr_s2_l3;
    u64 esr_wr_x0 = ESR_ISS_DABORT_ISV | ESR_ISS_DABORT_WnR | esr_s2_l3;

    /* Disabled when vuart_fast_discard == false */
    vuart_fast_discard = false;
    assert(!hv_vuart_try_fast_access(&ctx, esr_rd_x3, vuart_base_ipa + UTRSTAT));
    assert(!hv_vuart_try_fast_access(&ctx, esr_wr_x0, vuart_base_ipa + UTXH));

    /* Enabled: UTRSTAT read returns TXBE|TXE, UTXH write succeeds (all S2 translation levels 0x04..0x07) */
    vuart_fast_discard = true;
    assert(hv_vuart_try_fast_access(&ctx, esr_rd_x3, vuart_base_ipa + UTRSTAT));
    assert(ctx.regs[3] == (UTRSTAT_TXBE | UTRSTAT_TXE) && diag_rd == 1);
    assert(hv_vuart_try_fast_access(&ctx, esr_wr_x0, vuart_base_ipa + UTXH));
    assert(diag_wr == 1 && diag_tx == 1);
    for (u64 lvl = 0x04; lvl <= 0x07; lvl++) {{
        u64 esr_lvl = ESR_ISS_DABORT_ISV | FIELD_PREP(ESR_ISS_DABORT_SRT, 4) |
                      FIELD_PREP(ESR_ISS_DABORT_DFSC, lvl);
        ctx.regs[4] = 0;
        assert(hv_vuart_try_fast_access(&ctx, esr_lvl, vuart_base_ipa + UTRSTAT));
        assert(ctx.regs[4] == (UTRSTAT_TXBE | UTRSTAT_TXE));
    }}

    /* XZR (srt == 31) read must not clobber regs[31] */
    ctx.regs[31] = 0xdeadbeefULL;
    u64 esr_rd_xzr = ESR_ISS_DABORT_ISV | FIELD_PREP(ESR_ISS_DABORT_SRT, 31) | esr_s2_l3;
    assert(hv_vuart_try_fast_access(&ctx, esr_rd_xzr, vuart_base_ipa + UTRSTAT));
    assert(ctx.regs[31] == 0xdeadbeefULL);

    /* Rejects non-translation faults (SEA DFSC=0x10, addr-size DFSC=0x00, perm DFSC=0x0f, EA=1),
     * capture enabled, non-vUART IPA, non-ISV, S1PTR, FnV, other registers */
    u64 esr_sea = ESR_ISS_DABORT_ISV | FIELD_PREP(ESR_ISS_DABORT_SRT, 3) |
                  FIELD_PREP(ESR_ISS_DABORT_DFSC, 0x10);
    assert(!hv_vuart_try_fast_access(&ctx, esr_sea, vuart_base_ipa + UTRSTAT));
    assert(!hv_vuart_try_fast_access(&ctx, esr_sea | ESR_ISS_DABORT_WnR, vuart_base_ipa + UTXH));
    assert(!hv_vuart_try_fast_access(&ctx, esr_rd_x3 | ESR_ISS_DABORT_EA, vuart_base_ipa + UTRSTAT));
    assert(!hv_vuart_try_fast_access(&ctx, (esr_rd_x3 & ~ESR_ISS_DABORT_DFSC) | FIELD_PREP(ESR_ISS_DABORT_DFSC, 0x00),
                                     vuart_base_ipa + UTRSTAT));
    assert(!hv_vuart_try_fast_access(&ctx, (esr_rd_x3 & ~ESR_ISS_DABORT_DFSC) | FIELD_PREP(ESR_ISS_DABORT_DFSC, 0x0f),
                                     vuart_base_ipa + UTRSTAT));
    assert(!hv_vuart_try_fast_access(&ctx, esr_rd_x3 | ESR_ISS_DABORT_FnV, vuart_base_ipa + UTRSTAT));
    mock_capture_enabled = true;
    assert(!hv_vuart_try_fast_access(&ctx, esr_wr_x0, vuart_base_ipa + UTXH));
    mock_capture_enabled = false;
    assert(!hv_vuart_try_fast_access(&ctx, esr_rd_x3, vuart_base_ipa + 0x4000 + UTRSTAT));
    assert(!hv_vuart_try_fast_access(&ctx, esr_rd_x3 & ~ESR_ISS_DABORT_ISV, vuart_base_ipa + UTRSTAT));
    assert(!hv_vuart_try_fast_access(&ctx, esr_rd_x3 | ESR_ISS_DABORT_S1PTR, vuart_base_ipa + UTRSTAT));
    assert(!hv_vuart_try_fast_access(&ctx, esr_rd_x3, vuart_base_ipa + UCON));
    assert(!hv_vuart_try_fast_access(&ctx, esr_wr_x0, vuart_base_ipa + UTRSTAT));

    /* 2. Active tick rate tests */
    memset(&mock_caps, 0, sizeof(mock_caps));
    mock_caps.lower_tick_when_fb_paused = true;
    hv_has_ecv = true;
    mock_fast_ipi = true;
    hv_windows_flags = HV_WINDOWS_FB_SHADOW;
    assert(hv_windows_active_tick_rate() == 250);
    hv_windows_flags = 0;
    assert(hv_windows_active_tick_rate() == 100);
    hv_has_ecv = false;
    hv_windows_flags = HV_WINDOWS_FB_SHADOW;
    assert(hv_windows_active_tick_rate() == HV_TICK_RATE);
    mock_caps.allows_no_fast_ipi = true;
    mock_fast_ipi = false;
    assert(hv_windows_active_tick_rate() == 250);

    /* 3. FB convert tick: 320-line cached slices cover all 1890 rows in 6 ticks without skipping */
    memset(&mock_caps, 0, sizeof(mock_caps));
    mock_fb_active = true;
    hv_fb_source_cached = true;
    hv_fb_height = 1890;
    hv_fb_cursor = 0;
    hv_fb_tick_next_due = 0;
    mock_counter = 1000000ULL;
    mock_slice_cost = 9600ULL; /* 400 us at 24 MHz */
    memset(line_hits, 0, sizeof(line_hits));
    slice_calls = 0;

    u32 expected_slices[6] = {{ 320, 320, 320, 320, 320, 290 }};
    for (int i = 0; i < 6; i++) {{
        hv_fb_convert_tick();
        assert(slice_calls == (u32)(i + 1));
        assert(last_slice_lines == expected_slices[i]);
        /* Immediately re-calling before duty/FPS gap must skip */
        hv_fb_convert_tick();
        assert(slice_calls == (u32)(i + 1));
        /* Advance past 4 ms (250 Hz tick) */
        mock_counter += 96000ULL;
    }}
    assert(hv_fb_cursor == 0);
    for (u32 y = 0; y < hv_fb_height; y++)
        assert(line_hits[y] == 1);

    /* Duty cycle enforcement: 1 ms slice forces 7 ms cooldown (>= 7x elapsed) */
    mock_slice_cost = 24000ULL; /* 1 ms */
    u32 before = slice_calls;
    hv_fb_convert_tick();
    assert(slice_calls == before + 1);
    mock_counter += 24000ULL * 6ULL; /* only 6 ms elapsed -> must skip */
    hv_fb_convert_tick();
    assert(slice_calls == before + 1);
    mock_counter += 24000ULL; /* 7 ms elapsed -> runs */
    hv_fb_convert_tick();
    assert(slice_calls == before + 2);

    /* NC fallback uses 64-line slices */
    hv_fb_source_cached = false;
    hv_fb_tick_next_due = 0;
    hv_fb_cursor = 0;
    hv_fb_convert_tick();
    assert(last_slice_lines == HV_FB_SLICE_TICK);

    puts("PASS fast_uefi_boot_suite");
    return 0;
}}
"""
    src = tmp_path / "fast_uefi_boot_host.c"
    exe = tmp_path / "fast_uefi_boot_host"
    src.write_text(harness)
    subprocess.run(
        [*host_cc(), "-std=gnu11", "-O1", "-g", "-Wall", "-Wextra", "-Werror",
         "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
         str(src), "-o", str(exe)],
        check=True,
    )
    out = subprocess.run([str(exe)], check=True, capture_output=True, text=True).stdout
    assert "PASS fast_uefi_boot_suite" in out
