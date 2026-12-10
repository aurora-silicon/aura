# SPDX-License-Identifier: GPL-2.0-only
"""sptm_virt_park_others() returns once every live guest core has marked itself parked,
or reports which cores never parked when SPTM_VIRT_PARK_TIMEOUT_US expires."""

from pathlib import Path
import subprocess

import pytest

from host_compiler import host_cc


@pytest.fixture(scope="module")
def park_harness(tmp_path_factory):
    repo = Path(__file__).resolve().parents[2]
    source = (repo / "src/sptm_virt.c").read_text()

    start = source.index("#define SPTM_VIRT_PARK_TIMEOUT_US")
    end = source.index("void sptm_virt_usb_pump(", start)
    prod = source[start:end]

    harness = (
        r'''
#include <assert.h>
#include <setjmp.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef uint32_t u32;
typedef unsigned long u64;

#define MAX_CPUS 64

static u32 sptm_virt_cpu_entries[MAX_CPUS];
static int current_cpu;
static u64 fake_us;
static int delay_calls;
static int sev_calls;
static jmp_buf park_jmp;
static bool catch_wfe;

/* Optional callback invoked on udelay() to simulate other cores trapping and parking. */
static void (*on_delay)(void);

static int smp_id(void)
{
    return current_cpu;
}

static u64 timeout_calculate(u32 usec)
{
    return fake_us + usec;
}

static bool timeout_expired(u64 deadline)
{
    return fake_us > deadline;
}

static void udelay(u32 usec)
{
    fake_us += usec;
    delay_calls++;
    if (on_delay)
        on_delay();
}

static void fake_sysop(const char *op)
{
    if (!strcmp(op, "sev")) {
        sev_calls++;
    } else if (!strcmp(op, "wfe")) {
        assert(catch_wfe);
        longjmp(park_jmp, 1);
    }
}
#define sysop(op) fake_sysop(op)
'''
        + prod
        + r'''
static void reset_state(void)
{
    memset(sptm_virt_cpu_entries, 0, sizeof(sptm_virt_cpu_entries));
    sptm_virt_parking_cpu = -1;
    sptm_virt_parked_mask = 0;
    current_cpu = 0;
    fake_us = 1000;
    delay_calls = 0;
    sev_calls = 0;
    on_delay = NULL;
    catch_wfe = false;
}

static void run_park_check_on(int cpu, bool expect_park)
{
    int prev = current_cpu;
    current_cpu = cpu;
    catch_wfe = expect_park;
    if (setjmp(park_jmp) == 0) {
        sptm_virt_park_check();
        assert(!expect_park);
    } else {
        assert(expect_park);
    }
    catch_wfe = false;
    current_cpu = prev;
}

static void park_peers_step(void)
{
    if (delay_calls == 1)
        run_park_check_on(1, true);
    else if (delay_calls == 2)
        run_park_check_on(5, true);
    else if (delay_calls == 3)
        run_park_check_on(35, true);
}

static void park_loser_step(void)
{
    if (delay_calls == 1) {
        int prev = current_cpu;
        current_cpu = 4;
        catch_wfe = true;
        if (setjmp(park_jmp) == 0) {
            sptm_virt_park_others();
            assert(0 && "loser must park");
        }
        catch_wfe = false;
        current_cpu = prev;
    }
}

int main(int argc, char **argv)
{
    assert(argc == 2);
    const char *mode = argv[1];

    reset_state();

    if (!strcmp(mode, "single")) {
        sptm_virt_cpu_entries[0] = 1;
        current_cpu = 0;
        sptm_virt_park_others();
        assert(delay_calls == 0);
        assert(sptm_virt_parking_cpu == 0);
        return 0;
    }

    if (!strcmp(mode, "all-park")) {
        sptm_virt_cpu_entries[0] = 1;
        sptm_virt_cpu_entries[1] = 2;
        sptm_virt_cpu_entries[5] = 1;
        sptm_virt_cpu_entries[35] = 1;
        on_delay = park_peers_step;
        current_cpu = 0;
        sptm_virt_park_others();
        assert(delay_calls == 3);
        assert(sev_calls == 3);
        assert(sptm_virt_parked_mask == ((1ULL << 1) | (1ULL << 5) | (1ULL << 35)));
        return 0;
    }

    if (!strcmp(mode, "already-parked")) {
        sptm_virt_cpu_entries[0] = 1;
        sptm_virt_cpu_entries[2] = 1;
        sptm_virt_cpu_entries[9] = 1;
        sptm_virt_mark_parked(2);
        sptm_virt_mark_parked(9);
        current_cpu = 0;
        sptm_virt_park_others();
        assert(delay_calls == 0);
        return 0;
    }

    if (!strcmp(mode, "timeout")) {
        sptm_virt_cpu_entries[0] = 1;
        sptm_virt_cpu_entries[2] = 1;
        sptm_virt_cpu_entries[7] = 1;
        sptm_virt_cpu_entries[35] = 1;
        sptm_virt_mark_parked(7);
        current_cpu = 0;
        sptm_virt_park_others();
        assert(fake_us - 1000 > SPTM_VIRT_PARK_TIMEOUT_US);
        return 0;
    }

    if (!strcmp(mode, "loser-parks")) {
        sptm_virt_cpu_entries[0] = 1;
        sptm_virt_cpu_entries[4] = 1;
        on_delay = park_loser_step;
        current_cpu = 0;
        sptm_virt_park_others();
        assert(delay_calls == 1);
        assert(sptm_virt_parking_cpu == 0);
        assert(sptm_virt_parked_mask == (1ULL << 4));
        return 0;
    }

    if (!strcmp(mode, "reentrant")) {
        sptm_virt_cpu_entries[0] = 1;
        sptm_virt_cpu_entries[3] = 1;
        sptm_virt_mark_parked(3);
        current_cpu = 0;
        sptm_virt_park_others();
        sptm_virt_park_others();
        assert(delay_calls == 0);
        return 0;
    }

    if (!strcmp(mode, "winner-not-parked")) {
        sptm_virt_cpu_entries[0] = 1;
        sptm_virt_parking_cpu = 0;
        run_park_check_on(0, false);
        assert(sptm_virt_parked_mask == 0);
        return 0;
    }

    return 2;
}
'''
    )

    build = tmp_path_factory.mktemp("sptm-virt-park")
    binary = build / "sptm-virt-park"
    subprocess.run(
        [*host_cc(), "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-x", "c", "-", "-o", str(binary)],
        input=harness,
        text=True,
        check=True,
    )
    return binary


@pytest.mark.parametrize(
    "mode",
    ["single", "all-park", "already-parked", "loser-parks", "reentrant", "winner-not-parked"],
)
def test_sptm_virt_park_converges(park_harness, mode):
    res = subprocess.run([str(park_harness), mode], check=True, capture_output=True, text=True)
    assert "timed out" not in res.stdout


def test_sptm_virt_park_timeout_reports_unparked_cores(park_harness):
    res = subprocess.run([str(park_harness), "timeout"], check=True, capture_output=True, text=True)
    expected_mask = (1 << 2) | (1 << 35)
    assert f"timed out after 300000 us waiting for cores (mask {expected_mask:#x}): cpu2 cpu35" in res.stdout
    assert "cpu7" not in res.stdout
    assert "cpu0" not in res.stdout
