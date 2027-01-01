# SPDX-License-Identifier: MIT
"""The trackpad AFE reset HVC must pass the unlocked dispatcher, or PSCI answers it as unknown."""
import pathlib
import re
import subprocess

SRC = pathlib.Path(__file__).resolve().parents[2] / "src/hv/windows"


def test_afe_reset_hvc_reaches_the_locked_dispatcher():
    text = (SRC / "hv_exc.c").read_text()
    allow = re.search(
        r"ctx->regs\[0\] == HV_WINDOWS_N1_READ_CALL(.*?)\)\)\s*break;", text, re.S
    )
    assert allow
    assert "AURA_WIN_AFE_RESET_HVC_CALL" in allow.group(1)
    assert "hv_windows_afe_reset_hvc(ctx->regs)" in text


HARNESS = r"""
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
typedef uint64_t u64;
typedef uint32_t u32;
#define AURA_WIN_AFE_RESET_HVC_CALL 0x4155524146450000ULL
#define AURA_WIN_AFE_RESET_HVC_ACK  0x415552414F4B0000ULL
struct smc_adt_function { u32 key, lo, hi; bool wide; };
typedef struct { int unused; } smc_dev_t;
static smc_dev_t dev;
static bool active, busy, dead;
static int get_rc, write_rc, writes, shutdowns, detaches;
static u32 level_seen;
static bool hv_standalone_mu_active(void) { return active; }
static int smc_adt_function_get(const char *n, const char *p, struct smc_adt_function *fn)
{ (void)n; (void)p; *fn = (struct smc_adt_function){0}; return get_rc; }
static smc_dev_t *smc_init_timed(u32 t) { assert(t); return busy || dead ? NULL : &dev; }
static smc_dev_t *smc_init_adopt_timed(u32 t) { assert(t); return dead ? NULL : &dev; }
static void smc_set_timeout(smc_dev_t *s, u32 t) { (void)s; assert(t); }
static int smc_adt_function_write(smc_dev_t *s, const struct smc_adt_function *fn, u32 level)
{ (void)s; (void)fn; writes++; level_seen = level; return write_rc; }
static void smc_detach(smc_dev_t *s) { (void)s; detaches++; }
static void smc_shutdown_timed(smc_dev_t *s, u32 t) { (void)s; (void)t; shutdowns++; }
@CODE@
static long call(u64 op)
{
    u64 r[4] = {AURA_WIN_AFE_RESET_HVC_CALL, op, 7, 7};
    writes = shutdowns = detaches = 0;
    assert(hv_windows_afe_reset_hvc(r) && r[0] == AURA_WIN_AFE_RESET_HVC_ACK);
    return (long)r[1];
}
int main(void)
{
    u64 other[4] = {1, 1, 0, 0};
    assert(!hv_windows_afe_reset_hvc(other) && other[0] == 1);
    assert(call(1) == -19 && !writes); /* not a standalone boot */
    active = true;
    get_rc = 1;
    assert(call(1) == -19 && !writes); /* no SMC function in the ADT */
    get_rc = 0;
    assert(call(2) == -22 && !writes);
    assert(call(1) == 0 && writes == 1 && level_seen == 1 && shutdowns == 1 && !detaches);
    assert(call(0) == 0 && writes == 1 && level_seen == 0 && shutdowns == 1 && !detaches);
    busy = true; /* a live session is used and left running */
    assert(call(0) == 0 && writes == 1 && detaches == 1 && !shutdowns);
    write_rc = -1;
    assert(call(1) == -5);
    dead = true;
    assert(call(1) == -5 && !writes);
    return 0;
}
"""


def test_afe_reset_hvc_drives_the_adt_function(tmp_path):
    text = (SRC / "hv.c").read_text()
    start = text.index("#define HV_AFE_RESET_NODE")
    end = text.index("\n}\n", text.index("bool hv_windows_afe_reset_hvc(")) + 3
    src = tmp_path / "afe.c"
    src.write_text(HARNESS.replace("@CODE@", text[start:end]))
    exe = tmp_path / "afe"
    subprocess.run(
        ["cc", "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-Wno-unused-function",
         str(src), "-o", str(exe)],
        check=True,
    )
    subprocess.run([str(exe)], check=True)
