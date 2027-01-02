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
4. hv_fb_convert_tick() uses 256-line cached slices clamped at hv_fb_height so
   wrap-around never skips top scanlines, enforces <= 1/8 duty cycle and 32 FPS
   pacing, and keeps the 64-line NC fallback and slow_primary_tick paths intact.
5. hv_standalone_uart_try_fast_access() serves standalone UART0 UTRSTAT reads
   and UTXH writes lock-free in hv_exc_sync() with atomic ring updates, rejects
   non-translation faults and unconfigured bases, never calls hv_logstrip_visible()
   or hv_logstrip_guest_putc(), and hv_logstrip_snapshot() reconstructs guest
   lines on demand from standalone_uart_ring via hv_standalone_uart_tail() even
   across hidden/post-expiry periods so fatal logstrips always show fresh UART.
6. secboot_check_windows_image() publishes the cached Mu SHA-384 only after
   sep_csr_record_digest() succeeds; secboot_get_windows_mu_sha384() consumes
   and clears the cache on hit (one-shot); secboot_clear_windows_mu_sha384()
   invalidates it before every mu_file free in payload.c; and
   hv_windows_secboot_proxy_prepare() never consults the standalone cache.
7. hv_fb_shadow.c heap-allocates its per-row dirty cache, resets it before
   clearing hv_fb_paused on RESUME, pairs acquire/release atomics (including
   hv_fb_convert_idle()), avoids permanent logstrip burn-in once
   hv_logstrip_visible() flips false, and runs full CRC sweeps on
   slow_primary_tick SoCs; fb.c flushes only touched rows in fb_console_write();
   payload.c uses hv_soc_caps_get()->supports_t6031_boot_dvfs with an idempotent
   cpufreq_t6031_windows_boot() at winmu= entry before NVMe init.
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
    assert "#define HV_FB_SLICE_TICK_CACHED 256" in fb_c
    assert "#define HV_FB_TICK_FPS          32" in fb_c
    ctl = extract_c_fn(fb_c, "u64 hv_fb_shadow_ctl(u64 action)")
    assert "hv_windows_active_tick_rate()" in ctl
    # Dirty cache reset and hv_fb_tick_next_due clear must publish before clearing hv_fb_paused.
    assert ctl.index("hv_fb_reset_dirty_cache()") < ctl.index(
        "__atomic_exchange_n(&hv_fb_paused, 0, __ATOMIC_RELEASE)"
    )
    assert ctl.index("__atomic_store_n(&hv_fb_tick_next_due, 0, __ATOMIC_RELEASE)") < ctl.index(
        "__atomic_exchange_n(&hv_fb_paused, 0, __ATOMIC_RELEASE)"
    )
    slc = extract_c_fn(fb_c, "void hv_fb_convert_slice(u32 lines)")
    assert "__atomic_load_n(&hv_fb_paused, __ATOMIC_ACQUIRE)" in slc
    assert "hv_soc_caps_get()->slow_primary_tick" in slc
    idle = extract_c_fn(fb_c, "void hv_fb_convert_idle(void)")
    assert "__atomic_load_n(&hv_fb_paused, __ATOMIC_ACQUIRE)" in idle
    stamp = extract_c_fn(fb_c, "static void hv_fb_stamp_logstrip_scanout(void)\n{")
    assert "hv_fb_invalidate_rows(top, hv_fb_height);" in stamp
    alloc = extract_c_fn(fb_c, "static void hv_fb_alloc_dirty_cache(u32 height)\n{")
    assert "calloc(" in alloc

    payload_c = no_comments((REPO / "src/payload.c").read_text())
    assert "hv_soc_caps_get()->supports_t6031_boot_dvfs" in payload_c
    assert payload_c.index("cpufreq_t6031_windows_boot()") < payload_c.index("nvme_init()")
    # Every rust_free_image(mu_file, ...) in the winmu= block must be preceded by clearing the cache.
    winmu_start = payload_c.index("if (winmu_spec)")
    winmu_end = payload_c.index("return -1;\n    }\n#endif", winmu_start)
    winmu_blk = payload_c[winmu_start:winmu_end]
    free_positions = [m.start() for m in re.finditer(r"rust_free_image\(mu_file,", winmu_blk)]
    assert len(free_positions) >= 4, free_positions
    for pos in free_positions:
        window = winmu_blk[max(0, pos - 120):pos]
        assert "secboot_clear_windows_mu_sha384();" in window, window

    hv_sec_c = no_comments((WIN / "hv_secboot.c").read_text())
    prep = extract_c_fn(hv_sec_c, "int hv_windows_secboot_prepare(")
    proxy_prep = extract_c_fn(hv_sec_c, "uint64_t hv_windows_secboot_proxy_prepare(")
    common = extract_c_fn(hv_sec_c, "static int win_build_handoff_common(")
    assert "secboot_get_windows_mu_sha384(" in prep
    assert "secboot_get_windows_mu_sha384(" not in proxy_prep
    assert "secboot_get_windows_mu_sha384(" not in common
    assert "win_build_handoff_common((const void *)mu_pa, (size_t)mu_size, NULL," in proxy_prep

    sep_csr_c = no_comments((REPO / "src/sep_csr.c").read_text())
    rec_dig = extract_c_fn(sep_csr_c, "SEP_CSR_EXPORT int sep_csr_record_digest_to(")
    assert rec_dig.count("log->record_failed") == 2
    assert rec_dig.count("!component_sha384") == 2
    assert rec_dig.count("data_len > UINT32_MAX") == 2

    fb_core_c = no_comments((REPO / "src/fb.c").read_text())
    cw = extract_c_fn(fb_core_c, "ssize_t fb_console_write(const char *bfr, size_t len)")
    assert "fb_update_rows(" in cw
    assert "fb_update();" not in cw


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
#define HV_FB_SLICE_TICK_CACHED 256
#define HV_FB_TICK_FPS          32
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

    /* 3. FB convert tick: 256-line cached slices cover all 1890 rows in 8 ticks without skipping */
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

    u32 expected_slices[8] = {{ 256, 256, 256, 256, 256, 256, 256, 98 }};
    for (int i = 0; i < 8; i++) {{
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


def test_standalone_uart_fast_path_and_mu_sha384_cache_compiled(tmp_path):
    hv_c = (WIN / "hv.c").read_text()
    ls_c = (WIN / "hv_logstrip.c").read_text()
    sec_c = (REPO / "src/secboot.c").read_text()
    exc_c = no_comments((WIN / "hv_exc.c").read_text())

    sync = extract_c_fn(exc_c, "void hv_exc_sync(struct exc_info *ctx)")
    assert "hv_standalone_uart_try_fast_access(ctx, esr, ipa)" in sync

    fn_uart_fast = extract_c_fn(
        hv_c, "bool hv_standalone_uart_try_fast_access(struct exc_info *ctx, u64 esr, u64 ipa)"
    )
    fn_uart_tail = extract_c_fn(
        hv_c, "u32 hv_standalone_uart_tail(void (*emit)(void *ctx, u8 c), void *ctx)"
    )
    # Hot UTXH paths must never touch ls_lock or hv_logstrip_visible().
    assert "hv_logstrip_" not in fn_uart_fast
    fn_uart_slow = extract_c_fn(hv_c, "static bool handle_standalone_uart(")
    assert "hv_logstrip_" not in fn_uart_slow

    fn_ls_commit = extract_c_fn(ls_c, "static void ls_commit(struct ls_ring *r)")
    fn_ls_putc = extract_c_fn(ls_c, "static void ls_putc_locked(struct ls_ring *r, u8 c)")
    fn_ls_copy = extract_c_fn(ls_c, "static u32 ls_copy_ring(")
    fn_ls_emit = extract_c_fn(ls_c, "static void ls_guest_emit(void *ctx, u8 c)")
    fn_ls_snap = extract_c_fn(ls_c, "u32 hv_logstrip_snapshot(")

    fn_clear_sha = extract_c_fn(sec_c, "void secboot_clear_windows_mu_sha384(void)")
    fn_get_sha = extract_c_fn(
        sec_c, "bool secboot_get_windows_mu_sha384(const void *image, size_t size, u8 out[48])"
    )
    fn_check_win = extract_c_fn(
        sec_c,
        "int secboot_check_windows_image(void *image, size_t *size, enum secboot_verdict *out_verdict)",
    )
    assert "secboot_clear_windows_mu_sha384();" in fn_check_win
    # Must publish win_mu_sha384_valid = true only AFTER sep_csr_record_digest() succeeds.
    assert fn_check_win.index("sep_csr_record_digest(") < fn_check_win.index("win_mu_sha384_valid = true;")

    harness = f"""
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

typedef uint8_t u8;
typedef uint32_t u32;
typedef unsigned long u64;

#define BIT(x) (1ULL << (x))
#define GENMASK(h, l) (((~0ULL) - (1ULL << (l)) + 1ULL) & (~0ULL >> (63 - (h))))
#define FIELD_PREP(mask, val) (((u64)(val) << __builtin_ctzll(mask)) & (mask))
#define FIELD_GET(mask, reg)  (((u64)(reg) & (mask)) >> __builtin_ctzll(mask))

#define ESR_ISS_DABORT_ISV   BIT(24)
#define ESR_ISS_DABORT_SRT   GENMASK(20, 16)
#define ESR_ISS_DABORT_FnV   BIT(10)
#define ESR_ISS_DABORT_EA    BIT(9)
#define ESR_ISS_DABORT_CM    BIT(8)
#define ESR_ISS_DABORT_S1PTR BIT(7)
#define ESR_ISS_DABORT_WnR   BIT(6)
#define ESR_ISS_DABORT_DFSC  GENMASK(5, 0)

#define STANDALONE_UART_RING 64
#define SEP_CSR_DIGEST_LEN 48
#define HV_LOGSTRIP_SECONDS 300
#define HV_LOGSTRIP_GUEST_LINES 8
#define HV_LOGSTRIP_HOST_LINES 5
#define HV_LOGSTRIP_COLS 172

struct exc_info {{ u64 regs[32]; }};

static u64 standalone_uart_base;
static char standalone_uart_ring[STANDALONE_UART_RING];
static u32 standalone_uart_total;

{fn_uart_fast}

{fn_uart_tail}

static int ls_lock;
static void spin_lock(int *l) {{ (void)l; }}
static void spin_unlock(int *l) {{ (void)l; }}
static u64 ls_seconds(void) {{ return 420; }}
static u32 ls_window_seconds(void) {{ return HV_LOGSTRIP_SECONDS; }}

struct ls_ring {{
    char line[HV_LOGSTRIP_GUEST_LINES][HV_LOGSTRIP_COLS + 1];
    u32 lines;
    u32 head;
    u32 count;
    char cur[HV_LOGSTRIP_COLS + 1];
    u32 cur_len;
}};

static struct ls_ring ls_guest = {{.lines = HV_LOGSTRIP_GUEST_LINES}};
static struct ls_ring ls_host = {{.lines = HV_LOGSTRIP_HOST_LINES}};
static u64 ls_guest_bytes;

{fn_ls_commit}
{fn_ls_putc}
{fn_ls_copy}
{fn_ls_emit}
{fn_ls_snap}

static const void *win_mu_sha384_ptr;
static size_t win_mu_sha384_size;
static u8 win_mu_sha384_digest[SEP_CSR_DIGEST_LEN];
static bool win_mu_sha384_valid;

enum secboot_verdict {{ SECBOOT_UNSIGNED = 0, SECBOOT_MEASURED = 1, SECBOOT_BAD_FORMAT = 2 }};
struct measurement {{ enum secboot_verdict verdict; u8 sha256[32]; }};
static struct measurement mock_m;
static bool mock_csr_fail;
static bool mock_enforcing;
static bool all_verified = true;
static const char TRAILER_MAGIC[9] = "AURASIG!";
static const char SIG_TAG[5] = "SIG0";
#define SIG_TAG_LEN 4
#define AURORA_MBL_EVENT_UBOOT 1
static struct measurement *add(const char *n, enum secboot_verdict v)
{{
    (void)n;
    memset(&mock_m, 0, sizeof(mock_m));
    mock_m.verdict = v;
    return &mock_m;
}}
static void aura_sha256(const void *p, size_t n, u8 out[32]) {{ (void)p; (void)n; memset(out, 0x11, 32); }}
static int settle(struct measurement *m, const char *what) {{ (void)m; (void)what; return 0; }}
static void sep_sha384(const void *p, size_t n, u8 out[48])
{{
    const u8 *b = (const u8 *)p;
    memset(out, (n && b) ? b[0] : 0, 48);
}}
static int sep_csr_record_digest(u32 ev, u32 v, const char *c, size_t len, const u8 d[48])
{{
    (void)ev; (void)v; (void)c; (void)len; (void)d;
    return mock_csr_fail ? -1 : 0;
}}
static void sep_csr_record_failed(void) {{}}
static bool refuses_unverified(void) {{ return mock_enforcing; }}

{fn_clear_sha}
{fn_get_sha}
{fn_check_win}

int main(void)
{{
    struct exc_info ctx;
    memset(&ctx, 0, sizeof(ctx));
    u64 base = 0x39b200000ULL;
    u64 esr_s2 = FIELD_PREP(ESR_ISS_DABORT_DFSC, 0x07);
    u64 esr_rd = ESR_ISS_DABORT_ISV | FIELD_PREP(ESR_ISS_DABORT_SRT, 2) | esr_s2;
    u64 esr_wr = ESR_ISS_DABORT_ISV | ESR_ISS_DABORT_WnR | FIELD_PREP(ESR_ISS_DABORT_SRT, 1) | esr_s2;

    /* Unconfigured base must decline */
    assert(!hv_standalone_uart_try_fast_access(&ctx, esr_rd, base + 0x10));

    standalone_uart_base = base;
    /* UTRSTAT read returns 0x6 */
    assert(hv_standalone_uart_try_fast_access(&ctx, esr_rd, base + 0x10));
    assert(ctx.regs[2] == 0x6);
    /* XZR read does not touch regs[31] */
    ctx.regs[31] = 0xcafebabeULL;
    assert(hv_standalone_uart_try_fast_access(&ctx, ESR_ISS_DABORT_ISV | FIELD_PREP(ESR_ISS_DABORT_SRT, 31) | esr_s2, base + 0x10));
    assert(ctx.regs[31] == 0xcafebabeULL);

    /* UTXH writes go straight to standalone_uart_ring (lock-free), and hv_logstrip_snapshot()
     * reconstructs them on demand even after t > 300s (or when logstrip was hidden). */
    const char *msg = "line1\\npanic_here";
    for (size_t i = 0; msg[i]; i++) {{
        ctx.regs[1] = (u8)msg[i];
        assert(hv_standalone_uart_try_fast_access(&ctx, esr_wr, base + 0x20));
    }}
    assert(standalone_uart_total == strlen(msg));
    char rows[16][HV_LOGSTRIP_COLS + 1];
    u32 nrows = hv_logstrip_snapshot(rows, 16);
    assert(nrows == 3);
    assert(strstr(rows[0], "guest uart 16 bytes") != NULL);
    assert(strcmp(rows[1], "G line1") == 0);
    assert(strcmp(rows[2], "G>panic_here") == 0);

    /* Reject SEA, non-ISV, wrong page, other register offsets */
    assert(!hv_standalone_uart_try_fast_access(&ctx, esr_rd | ESR_ISS_DABORT_EA, base + 0x10));
    assert(!hv_standalone_uart_try_fast_access(&ctx, (esr_rd & ~ESR_ISS_DABORT_DFSC) | FIELD_PREP(ESR_ISS_DABORT_DFSC, 0x10), base + 0x10));
    assert(!hv_standalone_uart_try_fast_access(&ctx, esr_rd & ~ESR_ISS_DABORT_ISV, base + 0x10));
    assert(!hv_standalone_uart_try_fast_access(&ctx, esr_rd, base + 0x4010));
    assert(!hv_standalone_uart_try_fast_access(&ctx, esr_rd, base + 0x24));
    assert(!hv_standalone_uart_try_fast_access(&ctx, esr_wr, base + 0x10));

    /* Mu SHA-384 cache: failed sep_csr_record_digest() must NOT publish digest */
    u8 buf1[64], buf2[64], out[48];
    memset(buf1, 0x5a, sizeof(buf1));
    memset(buf2, 0xa5, sizeof(buf2));
    size_t sz = sizeof(buf1);
    enum secboot_verdict v;
    mock_csr_fail = true;
    mock_enforcing = true;
    assert(secboot_check_windows_image(buf1, &sz, &v) == -1);
    assert(!secboot_get_windows_mu_sha384(buf1, sizeof(buf1), out));
    mock_enforcing = false;
    assert(secboot_check_windows_image(buf1, &sz, &v) == 0);
    assert(!secboot_get_windows_mu_sha384(buf1, sizeof(buf1), out));

    /* On success: misses on wrong ptr/size/NULL, hits ONCE on exact match, then clears (one-shot) */
    mock_csr_fail = false;
    assert(secboot_check_windows_image(buf1, &sz, &v) == 0);
    assert(!secboot_get_windows_mu_sha384(buf2, sizeof(buf2), out));
    assert(!secboot_get_windows_mu_sha384(buf1, sizeof(buf1) - 1, out));
    assert(!secboot_get_windows_mu_sha384(NULL, sizeof(buf1), out));
    assert(secboot_get_windows_mu_sha384(buf1, sizeof(buf1), out));
    assert(out[0] == 0x5a && out[47] == 0x5a);
    /* Second read must miss (consumed on hit, preventing freed-pointer reuse aliasing) */
    assert(!secboot_get_windows_mu_sha384(buf1, sizeof(buf1), out));

    /* Explicit clear invalidates cached digest before buffer free */
    assert(secboot_check_windows_image(buf2, &sz, &v) == 0);
    secboot_clear_windows_mu_sha384();
    assert(!secboot_get_windows_mu_sha384(buf2, sizeof(buf2), out));

    puts("PASS standalone_uart_and_mu_sha384_suite");
    return 0;
}}
"""
    src = tmp_path / "winmu_fastboot_host.c"
    exe = tmp_path / "winmu_fastboot_host"
    src.write_text(harness)
    subprocess.run(
        [*host_cc(), "-std=gnu11", "-O1", "-g", "-Wall", "-Wextra", "-Werror",
         "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
         str(src), "-o", str(exe)],
        check=True,
    )
    out = subprocess.run([str(exe)], check=True, capture_output=True, text=True).stdout
    assert "PASS standalone_uart_and_mu_sha384_suite" in out


def test_fb_shadow_logstrip_burnin_and_slow_tick_compiled(tmp_path):
    """Compiled ASan+UBSan verification of hv_fb_convert_slice():
    1. When hv_logstrip_visible() flips true -> false without guest redraw, the next
       slice pass (even a non-full_sweep pass) restores every scanline in the logstrip
       band back to guest pixels (zero permanent burn-in).
    2. On slow_primary_tick SoCs (T8142/T6050/T6051), cold-row updates are detected
       immediately on pass 1 (full CRC sweep) while unchanged rows skip scanout writes.
    """
    fb_c = (WIN / "hv_fb_shadow.c").read_text()
    fn_reset = extract_c_fn(fb_c, "static void hv_fb_reset_dirty_cache(void)\n{")
    fn_inval = extract_c_fn(fb_c, "static void hv_fb_invalidate_rows(u32 from, u32 to)\n{")
    fn_slice = extract_c_fn(fb_c, "void hv_fb_convert_slice(u32 lines)\n{")

    harness = f"""
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef uint8_t u8;
typedef uint32_t u32;
typedef unsigned long u64;

#define RELEASE 1
#define HV_FB_COLD_SWEEP_PERIOD 6U
#define HV_FB_HOT_FRAMES        6U
#define HV_FB_HOT_MARGIN        4U
#define LOGSTRIP_TOP            24U
#define FB_W                    8U
#define FB_H                    32U

struct hv_soc_caps {{ bool slow_primary_tick; }};
static struct hv_soc_caps mock_caps;
static const struct hv_soc_caps *hv_soc_caps_get(void) {{ return &mock_caps; }}

static u32 bgra_buf[FB_H * FB_W];
static u32 scanout_buf[FB_H * FB_W];
static u32 *hv_fb_shadow = bgra_buf;
static const u32 *hv_fb_source = bgra_buf;
static u32 *hv_fb_scanout = scanout_buf;
static u32 hv_fb_stride_px = FB_W;
static u32 hv_fb_height = FB_H;
static bool hv_fb_source_cached = true;
static u32 hv_fb_paused;
static u64 hv_fb_cursor;
static bool hv_fb_banner_active;
static bool mock_logstrip_vis;

static u64 row_hash_arr[FB_H];
static u8 row_valid_arr[FB_H];
static u8 row_hot_arr[FB_H];
static u64 *hv_fb_row_hash = row_hash_arr;
static u8 *hv_fb_row_hash_valid = row_valid_arr;
static u8 *hv_fb_row_hot = row_hot_arr;
static u32 hv_fb_hash_rows = FB_H;

static void dc_civac_range(void *addr, size_t len) {{ (void)addr; (void)len; }}
static void sysop(const char *op) {{ (void)op; }}
static void hv_fb_stamp_banner_scanout(void) {{}}
static u32 hv_fb_logstrip_top(void) {{ return LOGSTRIP_TOP; }}
static bool hv_logstrip_visible(void) {{ return mock_logstrip_vis; }}

static u64 hv_fb_hash_row(const u32 *src, u32 width_px)
{{
    u64 h = 1469598103934665603ULL;
    for (u32 i = 0; i < width_px; i++) {{
        h ^= src[i];
        h *= 1099511628211ULL;
    }}
    return h;
}}

{fn_reset}
{fn_inval}

static void hv_fb_stamp_logstrip_scanout(void)
{{
    if (!hv_logstrip_visible())
        return;
    for (u32 y = LOGSTRIP_TOP; y < FB_H; y++)
        for (u32 x = 0; x < FB_W; x++)
            hv_fb_scanout[y * FB_W + x] = 0x04040140U;
    hv_fb_invalidate_rows(LOGSTRIP_TOP, FB_H);
}}

{fn_slice}

static u32 pack_bgra(u32 p)
{{
    return ((p & 0xff) << 2) | (((p >> 8) & 0xff) << 12) | (((p >> 16) & 0xff) << 22);
}}

int main(void)
{{
    /* Fill guest BGRA with recognizable per-row color */
    for (u32 y = 0; y < FB_H; y++)
        for (u32 x = 0; x < FB_W; x++)
            bgra_buf[y * FB_W + x] = 0x00102000U + (y << 16) + x;

    /* Pass 0 (full sweep) while logstrip is visible: top rows get guest pixels, bottom band gets logstrip */
    mock_caps.slow_primary_tick = false;
    mock_logstrip_vis = true;
    hv_fb_reset_dirty_cache();
    hv_fb_convert_slice(FB_H);
    for (u32 y = 0; y < LOGSTRIP_TOP; y++)
        assert(scanout_buf[y * FB_W] == pack_bgra(bgra_buf[y * FB_W]));
    for (u32 y = LOGSTRIP_TOP; y < FB_H; y++)
        assert(scanout_buf[y * FB_W] == 0x04040140U);

    /* Logstrip expires (true -> false) WITHOUT guest redrawing bgra_buf.
     * Pass 1 is NOT a full_sweep (pass % 6 == 1), yet all logstrip rows must be restored! */
    mock_logstrip_vis = false;
    hv_fb_convert_slice(FB_H);
    for (u32 y = 0; y < FB_H; y++)
        for (u32 x = 0; x < FB_W; x++)
            assert(scanout_buf[y * FB_W + x] == pack_bgra(bgra_buf[y * FB_W + x]));

    /* slow_primary_tick SoCs (T8142/T6050/T6051): even with row_hot == 0 and pass % 6 != 0,
     * a modified cold row must update immediately on the very next pass while untouched rows
     * skip scanout writes (sentinel stays untouched). */
    mock_caps.slow_primary_tick = true;
    memset(row_hot_arr, 0, sizeof(row_hot_arr));
    scanout_buf[0] = 0xdeadbeefU; /* sentinel on unchanged row 0 */
    bgra_buf[5 * FB_W] = 0x00abcdefU; /* modify cold row 5 */
    hv_fb_convert_slice(FB_H); /* pass 2 (2 % 6 != 0) */
    assert(scanout_buf[0] == 0xdeadbeefU); /* row 0 hash matched -> skipped scanout write */
    assert(scanout_buf[5 * FB_W] == pack_bgra(0x00abcdefU)); /* cold row 5 updated immediately */

    puts("PASS fb_shadow_burnin_and_slow_tick_suite");
    return 0;
}}
"""
    src = tmp_path / "fb_shadow_burnin_host.c"
    exe = tmp_path / "fb_shadow_burnin_host"
    src.write_text(harness)
    subprocess.run(
        [*host_cc(), "-std=gnu11", "-O1", "-g", "-Wall", "-Wextra", "-Werror",
         "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
         str(src), "-o", str(exe)],
        check=True,
    )
    out = subprocess.run([str(exe)], check=True, capture_output=True, text=True).stdout
    assert "PASS fb_shadow_burnin_and_slow_tick_suite" in out
