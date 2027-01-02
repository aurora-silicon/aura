# SPDX-License-Identifier: MIT
"""Host tests for SoC-agnostic Windows log strip controls (aura#1175).

Covers:
1. Stage 2 payload.c wiring for winlogstrip= under AURA_WINDOWS && ESP_STAGE2.
2. Compiled ASan+UBSan behavioral tests of hv_logstrip.c and hv_fb_logstrip_fatal()
   across build-time LOGSTRIP_WINDOW (default 300, 0, 45, 120) and runtime
   winlogstrip= (unset, 0/off, 1/on, invalid), including ring-buffer and fatal-path
   preservation.
3. Makefile LOGSTRIP_WINDOW validation and -DHV_LOGSTRIP_SECONDS injection.
"""

import os
from pathlib import Path
import re
import shutil
import subprocess

import pytest

REPO = Path(__file__).resolve().parents[2]
WIN = REPO / "src/hv/windows"


def _compiler() -> str:
    for cc in ("clang", "gcc"):
        path = shutil.which(cc)
        if path:
            return path
    pytest.skip("no host C compiler available")


def _extract_c_fn(src: str, signature_prefix: str) -> str:
    idx = src.index(signature_prefix)
    brace = src.index("{", idx)
    depth = 0
    for i in range(brace, len(src)):
        if src[i] == "{":
            depth += 1
        elif src[i] == "}":
            depth -= 1
            if depth == 0:
                return src[idx : i + 1]
    raise AssertionError(f"unclosed function: {signature_prefix}")


def _compile_and_run(tmp_path: Path, name: str, source: str, extra_flags=()) -> str:
    cc = _compiler()
    c_path = tmp_path / f"{name}.c"
    exe_path = tmp_path / name
    c_path.write_text(source)
    cmd = [
        cc,
        "-O1",
        "-g",
        "-Wall",
        "-Wextra",
        "-Werror",
        "-fsanitize=address,undefined",
        "-fno-omit-frame-pointer",
        *extra_flags,
        str(c_path),
        "-o",
        str(exe_path),
    ]
    subprocess.run(cmd, check=True)
    env = dict(os.environ)
    env["UBSAN_OPTIONS"] = "halt_on_error=1:print_stacktrace=1"
    env["ASAN_OPTIONS"] = "detect_leaks=1:abort_on_error=1"
    res = subprocess.run([str(exe_path)], check=True, capture_output=True, text=True, env=env)
    return res.stdout


def test_winlogstrip_is_an_esp_stage2_windows_var():
    payload = (REPO / "src/payload.c").read_text()
    names = payload[payload.index("static const char *const config_names[]") :]
    names = names[: names.index("};")]
    guarded = re.search(
        r"#if defined\(AURA_WINDOWS\) && defined\(ESP_STAGE2\)(.*?)#endif", names, re.S
    )
    assert guarded and '"winlogstrip="' in guarded.group(1)
    assert names.count('"winlogstrip="') == 1

    m = re.search(r'IS_VAR\("winlogstrip="\)\)\s*\{(.*?)\n\s*\}', payload, re.S)
    assert m and "hv_logstrip_set_mode(hv_logstrip_parse_mode(val));" in m.group(1)


def _build_logstrip_harness(extra_body: str) -> str:
    ls_h = (WIN / "hv_logstrip.h").read_text()
    ls_c = (WIN / "hv_logstrip.c").read_text()
    fb_c = (WIN / "hv_fb_shadow.c").read_text()

    # Strip aura-internal includes from hv_logstrip.h and hv_logstrip.c for host compilation.
    ls_h_clean = re.sub(r'^#include\s+"\.\./.*$', "", ls_h, flags=re.M)
    ls_c_clean = re.sub(r'^#include\s+"[^"]+"$', "", ls_c, flags=re.M)
    fatal_fn = _extract_c_fn(fb_c, "void hv_fb_logstrip_fatal(u32 seconds)")

    return f"""
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

typedef uint8_t u8;
typedef uint32_t u32;
typedef unsigned long u64;

#define DECLARE_SPINLOCK(name) int name = 0
static void spin_lock(int *l) {{ (void)l; }}
static void spin_unlock(int *l) {{ (void)l; }}

#define CNTFRQ_EL0 0
static u64 mock_counter;
static u64 mock_freq = 24000000UL;
static u64 hv_host_counter(void) {{ return mock_counter; }}
static u64 mrs(int r) {{ (void)r; return mock_freq; }}

static const char *mock_uart = "";
static u32 hv_standalone_uart_tail(void (*emit)(void *ctx, u8 c), void *ctx)
{{
    u32 n = (u32)strlen(mock_uart);
    if (emit) {{
        for (u32 i = 0; i < n; i++)
            emit(ctx, (u8)mock_uart[i]);
    }}
    return n;
}}

{ls_h_clean}
{ls_c_clean}

/* Mocks for production hv_fb_logstrip_fatal() */
struct hv_soc_caps {{
    bool standalone_hide_logstrip;
}};
static struct hv_soc_caps mock_caps;
static const struct hv_soc_caps *hv_soc_caps_get(void) {{ return &mock_caps; }}
static bool mock_standalone;
static bool hv_standalone_mu_active(void) {{ return mock_standalone; }}
static u32 mock_scanout_buf[4];
static u32 *hv_fb_scanout = mock_scanout_buf;
static int stamp_calls;
static int udelay_calls;
static void hv_fb_stamp_logstrip_scanout(void)
{{
    if (hv_logstrip_visible())
        stamp_calls++;
}}
static void sysop(const char *s) {{ (void)s; }}
static void udelay(u32 us) {{ (void)us; udelay_calls++; }}

{fatal_fn}

static void reset_logstrip(void)
{{
    memset(&ls_guest, 0, sizeof(ls_guest));
    memset(&ls_host, 0, sizeof(ls_host));
    ls_guest.lines = HV_LOGSTRIP_GUEST_LINES;
    ls_host.lines = HV_LOGSTRIP_HOST_LINES;
    ls_guest_bytes = 0;
    ls_start_counter = 0;
    ls_started = false;
    ls_forced = false;
    ls_clean_exit = false;
    ls_mode = HV_LOGSTRIP_DEFAULT;
    mock_counter = 0;
    mock_freq = 24000000UL;
    mock_uart = "";
    mock_caps.standalone_hide_logstrip = false;
    mock_standalone = true;
    hv_fb_scanout = mock_scanout_buf;
    stamp_calls = 0;
    udelay_calls = 0;
}}

int main(void)
{{
    (void)hv_logstrip_parse_mode;
{extra_body}
    puts("PASS");
    return 0;
}}
"""


def test_logstrip_default_window_and_runtime_modes_compiled(tmp_path):
    body = r"""
    /* Parser exact truth table */
    assert(hv_logstrip_parse_mode("0") == HV_LOGSTRIP_OFF);
    assert(hv_logstrip_parse_mode("0\n") == HV_LOGSTRIP_OFF);
    assert(hv_logstrip_parse_mode("off") == HV_LOGSTRIP_OFF);
    assert(hv_logstrip_parse_mode("off\n") == HV_LOGSTRIP_OFF);
    assert(hv_logstrip_parse_mode("1") == HV_LOGSTRIP_ON);
    assert(hv_logstrip_parse_mode("1\n") == HV_LOGSTRIP_ON);
    assert(hv_logstrip_parse_mode("on") == HV_LOGSTRIP_ON);
    assert(hv_logstrip_parse_mode("on\n") == HV_LOGSTRIP_ON);
    assert(hv_logstrip_parse_mode(NULL) == HV_LOGSTRIP_DEFAULT);
    assert(hv_logstrip_parse_mode("") == HV_LOGSTRIP_DEFAULT);
    assert(hv_logstrip_parse_mode("\n") == HV_LOGSTRIP_DEFAULT);
    assert(hv_logstrip_parse_mode("2") == HV_LOGSTRIP_DEFAULT);
    assert(hv_logstrip_parse_mode("00") == HV_LOGSTRIP_DEFAULT);
    assert(hv_logstrip_parse_mode("off1") == HV_LOGSTRIP_DEFAULT);
    assert(hv_logstrip_parse_mode("on1") == HV_LOGSTRIP_DEFAULT);
    assert(hv_logstrip_parse_mode("OFF") == HV_LOGSTRIP_DEFAULT);
    assert(hv_logstrip_parse_mode(" 0") == HV_LOGSTRIP_DEFAULT);

    /* 1. Default build (300 s), no winlogstrip= */
    reset_logstrip();
    assert(!hv_logstrip_normal_hidden(false));
    assert(hv_logstrip_normal_hidden(true));
    assert(!hv_logstrip_visible());
    mock_counter = 100UL * mock_freq;
    hv_logstrip_start();
    assert(!hv_logstrip_visible()); /* t+0s < 60s */
    mock_counter = 159UL * mock_freq;
    assert(!hv_logstrip_visible()); /* t+59s < 60s */
    mock_counter = 160UL * mock_freq;
    assert(hv_logstrip_visible());  /* t+60s */
    mock_counter = 399UL * mock_freq;
    assert(hv_logstrip_visible());  /* t+299s */
    mock_counter = 400UL * mock_freq;
    assert(!hv_logstrip_visible()); /* t+300s */

    /* 2. winlogstrip=0 / off hides normal window and clean exit on non-hidden SoCs (e.g. J704) */
    reset_logstrip();
    hv_logstrip_set_mode(hv_logstrip_parse_mode("0"));
    assert(hv_logstrip_normal_hidden(false));
    assert(hv_logstrip_normal_hidden(true));
    mock_counter = 500UL * mock_freq;
    /* Even if hv_logstrip_start() were called, visible() stays false in OFF mode */
    hv_logstrip_start();
    mock_counter = 600UL * mock_freq;
    assert(!hv_logstrip_visible());

    /* Ring buffers keep recording host + guest lines while hidden */
    hv_logstrip_host_write("HV: desktop running\n", 20);
    mock_uart = "mu: boot ok\n";

    /* Clean exit stays quiet under winlogstrip=0 */
    hv_logstrip_clean_exit();
    hv_fb_logstrip_fatal(60);
    assert(stamp_calls == 0 && udelay_calls == 0 && !hv_logstrip_visible());

    /* 3. Fatal crash under winlogstrip=0 ALWAYS forces, stamps, holds, and shows rings */
    reset_logstrip();
    hv_logstrip_set_mode(hv_logstrip_parse_mode("off"));
    mock_counter = 9000UL * mock_freq; /* hv_logstrip_start() skipped */
    hv_logstrip_host_write("PANIC: guest fault\n", 19);
    mock_uart = "winload: bugcheck\n";
    hv_fb_logstrip_fatal(2);
    assert(hv_logstrip_visible());
    assert(stamp_calls == 1 + 2 * 4);
    assert(udelay_calls == 2 * 4);
    char rows[16][HV_LOGSTRIP_COLS + 1];
    u32 n = hv_logstrip_snapshot(rows, 16);
    assert(n == 3);
    assert(strstr(rows[0], "t+0s (fatal only)") != NULL);
    assert(strcmp(rows[1], "H PANIC: guest fault") == 0);
    assert(strcmp(rows[2], "G winload: bugcheck") == 0);

    /* 4. winlogstrip=1 / on overrides soc_hide=true (e.g. T6030 debug boot) */
    reset_logstrip();
    mock_caps.standalone_hide_logstrip = true;
    hv_logstrip_set_mode(hv_logstrip_parse_mode("on"));
    assert(!hv_logstrip_normal_hidden(true));
    hv_logstrip_start();
    mock_counter = 60UL * mock_freq;
    assert(hv_logstrip_visible());
    hv_logstrip_clean_exit();
    hv_fb_logstrip_fatal(60);
    assert(stamp_calls == 1 && udelay_calls == 0);

    /* 5. Tethered proxy boot (!standalone_mu_active) is untouched by standalone_hide_logstrip */
    reset_logstrip();
    mock_standalone = false;
    mock_caps.standalone_hide_logstrip = true;
    hv_logstrip_clean_exit();
    hv_fb_logstrip_fatal(60);
    assert(stamp_calls == 1 && udelay_calls == 0);
"""
    out = _compile_and_run(tmp_path, "logstrip_default", _build_logstrip_harness(body))
    assert "PASS" in out


def test_logstrip_build_window_zero_and_runtime_override_compiled(tmp_path):
    body = r"""
    /* LOGSTRIP_WINDOW=0: hidden on all SoCs by default, fatal still forced */
    reset_logstrip();
    assert(HV_LOGSTRIP_SECONDS == 0);
    assert(hv_logstrip_normal_hidden(false));
    assert(hv_logstrip_normal_hidden(true));
    hv_logstrip_start();
    mock_counter = 100UL * mock_freq;
    assert(!hv_logstrip_visible());

    /* Clean exit stays hidden */
    hv_logstrip_clean_exit();
    hv_fb_logstrip_fatal(60);
    assert(stamp_calls == 0 && udelay_calls == 0);

    /* Fatal path still forces and reports (fatal only) with full rings */
    reset_logstrip();
    mock_counter = 5000UL * mock_freq;
    hv_logstrip_host_write("FATAL: nvme timeout\n", 20);
    mock_uart = "uart_tail\n";
    hv_fb_logstrip_fatal(1);
    assert(hv_logstrip_visible());
    assert(stamp_calls == 5 && udelay_calls == 4);
    char rows[16][HV_LOGSTRIP_COLS + 1];
    u32 n = hv_logstrip_snapshot(rows, 16);
    assert(n == 3);
    assert(strstr(rows[0], "t+0s (fatal only)") != NULL);
    assert(strcmp(rows[1], "H FATAL: nvme timeout") == 0);
    assert(strcmp(rows[2], "G uart_tail") == 0);

    /* Runtime winlogstrip=1 overrides LOGSTRIP_WINDOW=0 back to the 300 s default window */
    reset_logstrip();
    hv_logstrip_set_mode(hv_logstrip_parse_mode("1"));
    assert(!hv_logstrip_normal_hidden(false));
    assert(!hv_logstrip_normal_hidden(true));
    hv_logstrip_start();
    mock_counter = 59UL * mock_freq;
    assert(!hv_logstrip_visible());
    mock_counter = 60UL * mock_freq;
    assert(hv_logstrip_visible());
    n = hv_logstrip_snapshot(rows, 16);
    assert(n >= 1 && strstr(rows[0], "t+60s (hidden after 300s)") != NULL);
    mock_counter = 300UL * mock_freq;
    assert(!hv_logstrip_visible());
"""
    out = _compile_and_run(
        tmp_path,
        "logstrip_window_zero",
        _build_logstrip_harness(body),
        extra_flags=("-DHV_LOGSTRIP_SECONDS=0U",),
    )
    assert "PASS" in out


def test_logstrip_custom_windows_compiled(tmp_path):
    # Short window (45 s <= 60 s delay): visible immediately for [0, 45)
    body_short = r"""
    reset_logstrip();
    assert(!hv_logstrip_normal_hidden(false));
    hv_logstrip_start();
    assert(hv_logstrip_visible()); /* t+0s */
    mock_counter = 44UL * mock_freq;
    assert(hv_logstrip_visible());
    mock_counter = 45UL * mock_freq;
    assert(!hv_logstrip_visible());
    char rows[8][HV_LOGSTRIP_COLS + 1];
    u32 n = hv_logstrip_snapshot(rows, 8);
    assert(n == 1 && strstr(rows[0], "(hidden after 45s)") != NULL);
"""
    out = _compile_and_run(
        tmp_path,
        "logstrip_window_45",
        _build_logstrip_harness(body_short),
        extra_flags=("-DHV_LOGSTRIP_SECONDS=45U",),
    )
    assert "PASS" in out

    # Medium window (120 s > 60 s delay): visible for [60, 120)
    body_med = r"""
    reset_logstrip();
    assert(!hv_logstrip_normal_hidden(false));
    hv_logstrip_start();
    mock_counter = 59UL * mock_freq;
    assert(!hv_logstrip_visible());
    mock_counter = 60UL * mock_freq;
    assert(hv_logstrip_visible());
    mock_counter = 119UL * mock_freq;
    assert(hv_logstrip_visible());
    mock_counter = 120UL * mock_freq;
    assert(!hv_logstrip_visible());
    char rows[8][HV_LOGSTRIP_COLS + 1];
    u32 n = hv_logstrip_snapshot(rows, 8);
    assert(n == 1 && strstr(rows[0], "(hidden after 120s)") != NULL);
"""
    out = _compile_and_run(
        tmp_path,
        "logstrip_window_120",
        _build_logstrip_harness(body_med),
        extra_flags=("-DHV_LOGSTRIP_SECONDS=120U",),
    )
    assert "PASS" in out


def test_makefile_logstrip_window_validation():
    for val in ("0", "45", "300"):
        res = subprocess.run(
            ["make", "-n", "-B", "build/hv/windows/hv_logstrip.o", "WINDOWS=1", "USE_CLANG=1",
             f"LOGSTRIP_WINDOW={val}"],
            cwd=REPO,
            capture_output=True,
            text=True,
        )
        assert res.returncode == 0, res.stderr
        assert f"-DHV_LOGSTRIP_SECONDS={val}U" in res.stdout

    res_empty = subprocess.run(
        ["make", "-n", "-B", "build/hv/windows/hv_logstrip.o", "WINDOWS=1", "USE_CLANG=1",
         "LOGSTRIP_WINDOW="],
        cwd=REPO,
        capture_output=True,
        text=True,
    )
    assert res_empty.returncode == 0, res_empty.stderr
    assert "-DHV_LOGSTRIP_SECONDS=" not in res_empty.stdout

    for bad in ("-1", "abc", "0 1", "1000000000"):
        res = subprocess.run(
            ["make", "-n", "build/hv/windows/hv_logstrip.o", "WINDOWS=1", "USE_CLANG=1",
             f"LOGSTRIP_WINDOW={bad}"],
            cwd=REPO,
            capture_output=True,
            text=True,
        )
        assert res.returncode != 0, f"expected failure for LOGSTRIP_WINDOW={bad!r}"
        assert "LOGSTRIP_WINDOW must be a non-negative integer" in res.stderr
