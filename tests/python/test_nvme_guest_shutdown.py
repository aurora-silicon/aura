# SPDX-License-Identifier: MIT
"""nvme_guest_controller_shutdown() leaves the guest's controller shut down AND disabled.

The function is compiled from src/nvme.c and run against a small model of CC and CSTS: SHST follows
CC.SHN, RDY follows CC.EN, each after a number of reads or never.
"""
import re
import subprocess
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[2]

PROGRAM = r"""
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
typedef uint32_t u32; typedef uint64_t u64;
#define BIT(n) (1u << (n))
#define GENMASK(h, l) (((1u << ((h) - (l) + 1)) - 1) << (l))
#define FIELD_GET(m, v) (((v) & (m)) / ((m) & -(m)))
#define FIELD_PREP(m, v) (((v) * ((m) & -(m))) & (m))
@DEFINES@
static u32 cc, csts;
static int shn_after, rdy_after, now, power;
static void *adt;
static int adt_path_offset_trace(void *a, const char *p, int *t) { (void)a; (void)p; (void)t; return 1; }
static const void *adt_getprop(void *a, int n, const char *p, u32 *l) { (void)a; (void)n; (void)p; *l = 0; return "x"; }
static bool adt_is_compatible(void *a, int n, const char *p) { (void)a; (void)n; (void)p; return true; }
static int adt_get_reg(void *a, int *p, const char *r, int i, u64 *b, u64 *s)
{
    (void)a; (void)p; (void)r;
    *b = 0x1000; *s = 0x1000;
    return i == 9 ? 0 : -1;
}
static int pmgr_adt_is_powered(const char *p) { (void)p; return power; }
static int pmgr_name_is_powered(int d, const char *n) { (void)d; (void)n; return power; }
static u64 timeout_calculate(u32 usec) { (void)usec; return now + 100; }
static bool timeout_expired(u64 t) { return ++now > (int)t; }
static u32 read32(u64 a)
{
    if (a == 0x1000 + NVME_CC)
        return cc;
    if (a != 0x1000 + NVME_CSTS)
        abort();
    if (FIELD_GET(NVME_CC_SHN, cc) && shn_after >= 0 && !shn_after--)
        csts = (csts & ~NVME_CSTS_SHST) | FIELD_PREP(NVME_CSTS_SHST, NVME_CSTS_SHST_DONE);
    if (!(cc & NVME_CC_EN) && rdy_after >= 0 && !rdy_after--)
        csts &= ~NVME_CSTS_RDY;
    return csts;
}
static void write_cc(u64 a, u32 v)
{
    if (a != 0x1000 + NVME_CC)
        abort();
    /* Never disabled while a shutdown is still under way. */
    if ((cc & NVME_CC_EN) && !(v & NVME_CC_EN) && (csts & NVME_CSTS_RDY) &&
        FIELD_GET(NVME_CSTS_SHST, csts) != NVME_CSTS_SHST_DONE)
        abort();
    cc = v;
}
static void clear32(u64 a, u32 m) { write_cc(a, cc & ~m); }
static void mask32(u64 a, u32 m, u32 v) { write_cc(a, (cc & ~m) | v); }
@BODY@
int main(int argc, char **argv)
{
    if (argc != 6)
        return 2;
    cc = strtoul(argv[1], 0, 0); csts = strtoul(argv[2], 0, 0);
    shn_after = atoi(argv[3]); rdy_after = atoi(argv[4]); power = atoi(argv[5]);
    bool ok = nvme_guest_controller_shutdown();
    printf("RESULT %d en=%u rdy=%u shn=%u\n", ok, cc & NVME_CC_EN, csts & NVME_CSTS_RDY,
           (u32)FIELD_GET(NVME_CC_SHN, cc));
    return 0;
}
"""

EN, RDY, DONE, SHN = 1, 1, 2 << 2, 1 << 14


@pytest.fixture(scope="module")
def run(tmp_path_factory):
    source = (REPO / "src/nvme.c").read_text()
    body = re.search(r"^bool nvme_guest_controller_shutdown\(void\)\n\{.*?^\}\n", source, re.M | re.S)
    defines = re.findall(r"^#define NVME_(?:CC|CSTS|SHUTDOWN_TIMEOUT)\w*\s.*$", source, re.M)
    assert body and defines
    tmp = tmp_path_factory.mktemp("guest_shutdown")
    (tmp / "t.c").write_text(PROGRAM.replace("@DEFINES@", "\n".join(defines)).replace("@BODY@", body.group(0)))
    subprocess.run(["cc", "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-Wno-sign-compare", "-Wno-unused-function",
                    "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
                    str(tmp / "t.c"), "-o", str(tmp / "t")], check=True)

    def go(cc, csts, shn_after=3, rdy_after=3, power=1):
        out = subprocess.run([str(tmp / "t"), *map(str, (cc, csts, shn_after, rdy_after, power))],
                             check=True, capture_output=True, text=True).stdout
        return out.strip().splitlines()[-1].removeprefix("RESULT ")
    return go


def test_running_controller_is_shut_down_and_disabled(run):
    assert run(EN, RDY) == "1 en=0 rdy=0 shn=1"


def test_guest_did_the_shutdown_but_left_it_enabled(run):
    assert run(EN | SHN, RDY | DONE) == "1 en=0 rdy=0 shn=1"


def test_disabled_while_still_ready_waits(run):
    assert run(0, RDY | DONE) == "1 en=0 rdy=0 shn=0"
    assert run(0, RDY | DONE, rdy_after=-1).startswith("0 ")
    # the guest cleared EN without a shutdown: CC.SHN has no effect any more, RDY still has to fall
    assert run(0, RDY, shn_after=-1) == "1 en=0 rdy=0 shn=0"
    assert run(0, RDY, shn_after=-1, rdy_after=-1).startswith("0 ")


def test_enabled_but_not_ready_is_disabled_without_a_shutdown(run):
    assert run(EN, 0) == "1 en=0 rdy=0 shn=0"


def test_no_confirmation_is_reported(run):
    assert run(EN, RDY, shn_after=-1) == "0 en=1 rdy=1 shn=1"
    assert run(EN, RDY, rdy_after=-1) == "0 en=0 rdy=1 shn=1"


def test_nothing_to_do(run):
    assert run(0, 0) == "1 en=0 rdy=0 shn=0"
    assert run(0, DONE) == "1 en=0 rdy=0 shn=0"
    assert run(EN, RDY, power=0) == "1 en=1 rdy=1 shn=0"
