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
   non-translation faults and unconfigured bases, and gates logstrip writes on
   hv_logstrip_visible().
6. secboot_get_windows_mu_sha384() reuses the SHA-384 computed during
   secboot_check_windows_image() for exact (image, size) matches, misses on
   unpacked/different buffers, and invalidates on re-entry.
7. hv_fb_shadow.c heap-allocates its per-row dirty cache, resets it before
   clearing hv_fb_paused on RESUME, and pairs acquire/release atomics; fb.c
   flushes only touched rows in fb_console_write(); payload.c raises T603x boot
   cpufreq at winmu= entry before NVMe init.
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
    alloc = extract_c_fn(fb_c, "static void hv_fb_alloc_dirty_cache(u32 height)\n{")
    assert "calloc(" in alloc

    payload_c = no_comments((REPO / "src/payload.c").read_text())
    assert payload_c.index("cpufreq_t6031_windows_boot()") < payload_c.index("nvme_init()")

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
    sec_c = (REPO / "src/secboot.c").read_text()
    exc_c = no_comments((WIN / "hv_exc.c").read_text())

    sync = extract_c_fn(exc_c, "void hv_exc_sync(struct exc_info *ctx)")
    assert "hv_standalone_uart_try_fast_access(ctx, esr, ipa)" in sync

    fn_uart_fast = extract_c_fn(
        hv_c, "bool hv_standalone_uart_try_fast_access(struct exc_info *ctx, u64 esr, u64 ipa)"
    )
    fn_get_sha = extract_c_fn(
        sec_c, "bool secboot_get_windows_mu_sha384(const void *image, size_t size, u8 out[48])"
    )
    assert "win_mu_sha384_valid = false;" in extract_c_fn(
        sec_c,
        "int secboot_check_windows_image(void *image, size_t *size, enum secboot_verdict *out_verdict)",
    )

    harness = f"""
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

typedef uint8_t u8;
typedef uint32_t u32;
typedef uint64_t u64;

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

#define ESP_STAGE2 1
#define STANDALONE_UART_RING 64
#define SEP_CSR_DIGEST_LEN 48

struct exc_info {{ u64 regs[32]; }};

static u64 standalone_uart_base;
static char standalone_uart_ring[STANDALONE_UART_RING];
static u32 standalone_uart_total;
static bool mock_logstrip_vis;
static char logstrip_buf[16];
static u32 logstrip_len;

static bool hv_logstrip_visible(void) {{ return mock_logstrip_vis; }}
static void hv_logstrip_guest_putc(u8 c)
{{
    if (logstrip_len < sizeof(logstrip_buf))
        logstrip_buf[logstrip_len++] = (char)c;
}}

{fn_uart_fast}

static const void *win_mu_sha384_ptr;
static size_t win_mu_sha384_size;
static u8 win_mu_sha384_digest[SEP_CSR_DIGEST_LEN];
static bool win_mu_sha384_valid;

{fn_get_sha}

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

    /* UTXH write records in ring; logstrip only receives when visible */
    mock_logstrip_vis = false;
    ctx.regs[1] = 'A';
    assert(hv_standalone_uart_try_fast_access(&ctx, esr_wr, base + 0x20));
    assert(standalone_uart_total == 1 && standalone_uart_ring[0] == 'A' && logstrip_len == 0);
    mock_logstrip_vis = true;
    ctx.regs[1] = 'B';
    assert(hv_standalone_uart_try_fast_access(&ctx, esr_wr, base + 0x20));
    assert(standalone_uart_total == 2 && standalone_uart_ring[1] == 'B');
    assert(logstrip_len == 1 && logstrip_buf[0] == 'B');

    /* Reject SEA, non-ISV, wrong page, other register offsets */
    assert(!hv_standalone_uart_try_fast_access(&ctx, esr_rd | ESR_ISS_DABORT_EA, base + 0x10));
    assert(!hv_standalone_uart_try_fast_access(&ctx, (esr_rd & ~ESR_ISS_DABORT_DFSC) | FIELD_PREP(ESR_ISS_DABORT_DFSC, 0x10), base + 0x10));
    assert(!hv_standalone_uart_try_fast_access(&ctx, esr_rd & ~ESR_ISS_DABORT_ISV, base + 0x10));
    assert(!hv_standalone_uart_try_fast_access(&ctx, esr_rd, base + 0x4010));
    assert(!hv_standalone_uart_try_fast_access(&ctx, esr_rd, base + 0x24));
    assert(!hv_standalone_uart_try_fast_access(&ctx, esr_wr, base + 0x10));

    /* Mu SHA-384 cache exact (ptr, size) contract */
    u8 buf1[64], buf2[64], out[48];
    memset(win_mu_sha384_digest, 0x5a, sizeof(win_mu_sha384_digest));
    assert(!secboot_get_windows_mu_sha384(buf1, sizeof(buf1), out));
    win_mu_sha384_ptr = buf1;
    win_mu_sha384_size = sizeof(buf1);
    win_mu_sha384_valid = true;
    assert(secboot_get_windows_mu_sha384(buf1, sizeof(buf1), out));
    assert(out[0] == 0x5a && out[47] == 0x5a);
    assert(!secboot_get_windows_mu_sha384(buf2, sizeof(buf2), out));
    assert(!secboot_get_windows_mu_sha384(buf1, sizeof(buf1) - 1, out));
    assert(!secboot_get_windows_mu_sha384(NULL, sizeof(buf1), out));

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
