# SPDX-License-Identifier: MIT
"""The guest's time across a sleep of the SoC (src/hv/windows/hv_s2r_clock.h).

Each case is a sleep with counters that ran, stopped, reset or drifted, and a PMU clock that
answered or did not.  What has to hold is the guest's view: after the correction, each counter
moved forward, and by the sleep's length when that is known.  The cases follow the list of failures
in the header.
"""

from pathlib import Path
import subprocess

import pytest

from host_compiler import host_cc

REPO = Path(__file__).resolve().parents[2]
WIN = REPO / "src/hv/windows"

HARNESS = r"""
#include <assert.h>
#include <stdio.h>
#include "hv_s2r_clock.h"

#define HZ 1000000000ULL
#define S(x) ((uint64_t)(x) << 16)

static struct hv_s2r_clock k;

/* The guest's two clocks, before and after, as aura will set them. */
static void check(uint64_t c0, uint64_t t0, uint64_t c1, uint64_t t1, uint64_t clk0,
                  uint64_t clk1, int ok, uint64_t want_moved, uint32_t want_flags)
{
    struct hv_s2r_clock_mark b = {c0, t0}, a = {c1, t1};
    uint64_t clock[2] = {clk0, clk1};
    uint64_t stolen = 12345, offset = 777;
    uint64_t virt0 = c0 - stolen, phys0 = t0 + offset;

    hv_s2r_clock_judge(&k, &b, &a, clock, ok, HZ);
    stolen += k.virt_add;
    offset += k.ticks_add;
    uint64_t virt1 = c1 - stolen, phys1 = t1 + offset;

    if (k.flags != want_flags) {
        printf("flags %x want %x\n", k.flags, want_flags);
        assert(0);
    }
    /* never back, and by the sleep within 50 ms and 0.1 % */
    uint64_t tol = HZ / 20 + want_moved / 1000;
    assert((int64_t)(virt1 - virt0) >= 0 && (int64_t)(phys1 - phys0) >= 0);
    assert(virt1 - virt0 + tol >= want_moved && virt1 - virt0 <= want_moved + tol);
    assert(phys1 - phys0 + tol >= want_moved && phys1 - phys0 <= want_moved + tol);
}

int main(void)
{
    uint64_t up = 3600 * HZ; /* an hour since boot */

    /* 1: both ran, a 300 s sleep: nothing added, not even the noise */
    check(up, up, up + 300 * HZ + 3000000, up + 300 * HZ - 2000000, S(1000), S(1300), 1,
          300 * HZ, 0);
    assert(k.virt_add == 0 && k.ticks_add == 0 && k.slept == 300 * HZ);

    /* 2: the counter reset to near zero, the alias too */
    check(up, up, 5000, 1000, S(1000), S(1300), 1, 300 * HZ,
          HV_S2R_CLOCK_COUNTER_FIXED | HV_S2R_CLOCK_TICKS_FIXED);
    /* 2: stopped through the sleep */
    check(up, up, up + 1000, up + 1000, S(1000), S(1300), 1, 300 * HZ,
          HV_S2R_CLOCK_COUNTER_FIXED | HV_S2R_CLOCK_TICKS_FIXED);
    /* only the alias stopped: the guest's physical counter fixed, its timers' was right */
    check(up, up, up + 300 * HZ, up + 1000, S(1000), S(1300), 1, 300 * HZ,
          HV_S2R_CLOCK_TICKS_FIXED);
    /* only the architectural one */
    check(up, up, 77, up + 300 * HZ, S(1000), S(1300), 1, 300 * HZ,
          HV_S2R_CLOCK_COUNTER_FIXED);

    /* 3: ran for part of the sleep */
    check(up, up, up + 200 * HZ, up + 200 * HZ, S(1000), S(1300), 1, 300 * HZ,
          HV_S2R_CLOCK_COUNTER_FIXED | HV_S2R_CLOCK_TICKS_FIXED);
    /* or too fast */
    check(up, up, up + 400 * HZ, up + 300 * HZ, S(1000), S(1300), 1, 300 * HZ,
          HV_S2R_CLOCK_COUNTER_FIXED);
    /* a fraction of a second is part of the length */
    check(up, up, up + 10 * HZ + HZ / 2, up + 10 * HZ + HZ / 2, S(1000), S(1010) + 0x8000, 1,
          10 * HZ + HZ / 2, 0);

    /* 4: no second read: a counter that moved is left */
    check(up, up, up + 5 * HZ, up + 5 * HZ, S(1000), 0, 0, 5 * HZ, HV_S2R_CLOCK_NO_LENGTH);
    assert(k.virt_add == 0 && k.ticks_add == 0 && k.slept == 0);
    /* 4: and one that went back stands still instead */
    check(up, up, 9, 9, S(1000), 0, 0, 0,
          HV_S2R_CLOCK_NO_LENGTH | HV_S2R_CLOCK_COUNTER_FIXED | HV_S2R_CLOCK_TICKS_FIXED);
    /* 4: the PMU's clock went back */
    check(up, up, up + 5 * HZ, up + 5 * HZ, S(1000), S(999), 1, 5 * HZ, HV_S2R_CLOCK_NO_LENGTH);
    /* 4: longer than any alarm */
    check(up, up, up + 5 * HZ, up + 5 * HZ, S(1000), S(1000 + 4001), 1, 5 * HZ,
          HV_S2R_CLOCK_NO_LENGTH);

    /* 5: the longest sleep, counters near the top and wrapping */
    check(~0ULL - 10, ~0ULL - 20, 4000 * HZ - 11, 4000 * HZ - 21, S(0xffff0000ULL),
          S(0xffff0000ULL + 3999) + 0xffff, 1, 4000 * HZ, 0);
    check(~0ULL - 10, ~0ULL - 20, 3, 3, S(0xffff0000ULL), S(0xffff0000ULL + 4000), 1, 4000 * HZ,
          HV_S2R_CLOCK_COUNTER_FIXED | HV_S2R_CLOCK_TICKS_FIXED);
    /* 6: two sleeps with the counter stopped, then one it ran through: hv_timer_skew is what the
     * guest's physical counter is ahead by, so a compare value less it fires on time */
    {
        uint64_t cntpct = up, alias = up, offset = 0, skew = 0, clk = S(1000);
        static const struct { uint64_t slept, ran; } z[] = {{368, 0}, {60, 0}, {30, 30}};

        for (int i = 0; i < 3; i++) {
            struct hv_s2r_clock_mark b = {cntpct, alias + offset}, a;
            uint64_t clock[2] = {clk, clk + S(z[i].slept)};

            cntpct += z[i].ran * HZ;
            alias += z[i].ran * HZ;
            a = (struct hv_s2r_clock_mark){cntpct, alias + offset};
            hv_s2r_clock_judge(&k, &b, &a, clock, 1, HZ);
            offset += k.ticks_add;
            skew -= k.virt_add;
            clk = clock[1];
            assert(alias + offset - skew == cntpct);
        }
        assert(skew == 428 * HZ);
    }
    /* a faster counter */
    {
        struct hv_s2r_clock_mark b = {0, 0}, a = {0, 0};
        uint64_t clock[2] = {0, S(4000)};

        hv_s2r_clock_judge(&k, &b, &a, clock, 1, 24000000000ULL);
        assert(k.slept == 4000ULL * 24000000000ULL);
    }
    printf("ok\n");
    return 0;
}
"""


@pytest.fixture(scope="module")
def output(tmp_path_factory):
    tmp = tmp_path_factory.mktemp("s2r_clock")
    (tmp / "t.c").write_text(HARNESS)
    exe = tmp / "t"
    subprocess.run([*host_cc(), "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-g", f"-I{WIN}",
                    str(tmp / "t.c"), str(WIN / "hv_s2r_clock.c"), "-o", str(exe)],
                   check=True, stdin=subprocess.DEVNULL)
    run = subprocess.run([str(exe)], capture_output=True, text=True, stdin=subprocess.DEVNULL)
    assert run.returncode == 0, run.stdout + run.stderr
    return run.stdout


def test_guest_time_through_a_sleep(output):
    assert output.strip() == "ok"
