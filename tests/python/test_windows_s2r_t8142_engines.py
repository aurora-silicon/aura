# SPDX-License-Identifier: MIT
"""The M5's camera, neural and video engines at a sleep of the SoC
(src/hv/windows/hv_s2r_t8142_engines.h), simulated.

Behind the module's reads are the PMGR's power-state words; a write aborts, and so does a read of
one of the camera's three words that are only known to be safe while its parent is on.  The cases
follow the list of failures in the header.  Nothing here touches hardware.
"""

from pathlib import Path
import subprocess

from host_compiler import host_cc

REPO = Path(__file__).resolve().parents[2]
WIN = REPO / "src/hv/windows"

HARNESS = r"""
#include <assert.h>
#include <stdlib.h>
#include <string.h>
#include "hv_s2r_t8142_engines.h"

#define PS   0x380700000ULL
#define AUTO (1u << 28)

/* by the answer's bit */
static const uint32_t words[] = {
    0x2e8, 0x2f8, 0x310, 0x2a0, 0x298,                      /* ANE, ISP, AVD, JPG, VENC */
    0x4000, 0x4008, 0x4018, 0x4020, 0x4030, 0x4048, 0x4050, /* the camera's own */
};
#define N   (sizeof(words) / sizeof(words[0]))
#define ISP 1
_Static_assert(N == HV_S2R_T8142_ENGINES && N <= 16, "the detail word has 16 bits for them");

static uint32_t ps[0x4060 / 4];
static unsigned int reads;

static uint32_t r32(void *ctx, uint64_t pa)
{
    (void)ctx;
    for (unsigned int i = 0; i < N; i++) {
        if (pa != PS + words[i])
            continue;
        if (words[i] >= 0x4000 && words[i] < 0x4020) /* 4 */
            assert((ps[0x2f8 / 4] >> 4) & 0xf);
        reads++;
        return ps[words[i] / 4];
    }
    abort(); /* a word that is not one of these */
}

static void w32(void *ctx, uint64_t pa, uint32_t val)
{
    (void)ctx, (void)pa, (void)val;
    abort();
}

static uint64_t r64(void *ctx, uint64_t pa)
{
    (void)ctx, (void)pa;
    abort();
}

static void w64(void *ctx, uint64_t pa, uint64_t val)
{
    (void)ctx, (void)pa, (void)val;
    abort();
}

static void delay_us(void *ctx, uint32_t us)
{
    (void)ctx, (void)us;
    abort();
}

static const struct hv_s2r_t8142_io io = {r32, w32, r64, w64, delay_us, NULL};

int main(void)
{
    /* all off: only what is safe to read then is read */
    assert(hv_s2r_t8142_engines_on(&io) == 0 && reads == N - 3);

    /* 1, 2: each alone, partly on too; the camera's three only below a parent that is on */
    for (unsigned int i = 0; i < N; i++) {
        uint32_t with = words[i] >= 0x4000 && words[i] < 0x4020 ? 1u << ISP : 0;

        for (uint32_t actual = 1; actual < 16; actual++) {
            memset(ps, 0, sizeof(ps));
            if (with)
                ps[0x2f8 / 4] = 0xff;
            ps[words[i] / 4] = actual << 4;
            assert(hv_s2r_t8142_engines_on(&io) == (with | 1u << i));
        }
    }

    /* the camera as its Windows driver kept it: all eight */
    memset(ps, 0, sizeof(ps));
    ps[0x2f8 / 4] = 0xff;
    for (unsigned int i = 5; i < N; i++)
        ps[words[i] / 4] = AUTO | 0xff;
    assert(hv_s2r_t8142_engines_on(&io) == (0xfe0 | 1u << ISP));

    /* 3: idled by the hardware is off, whatever the target; written off and not there is on */
    memset(ps, 0, sizeof(ps));
    for (unsigned int i = 0; i < N; i++)
        ps[words[i] / 4] = AUTO | 3u << 8 | 0xf;
    assert(hv_s2r_t8142_engines_on(&io) == 0);
    ps[0x310 / 4] = 0xf0;
    assert(hv_s2r_t8142_engines_on(&io) == 1u << HV_S2R_T8142_ENGINE_AVD);
    return 0;
}
"""


def test_every_engine_that_is_on_is_named(tmp_path):
    (tmp_path / "t.c").write_text(HARNESS)
    exe = tmp_path / "t"
    subprocess.run([*host_cc(), "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-g", f"-I{WIN}",
                    str(tmp_path / "t.c"), str(WIN / "hv_s2r_t8142_engines.c"), "-o", str(exe)],
                   check=True, stdin=subprocess.DEVNULL)
    run = subprocess.run([str(exe)], capture_output=True, text=True, stdin=subprocess.DEVNULL)
    assert run.returncode == 0, run.stdout + run.stderr


def test_refused_before_anything_is_armed():
    """hv_s2r_soc.h, 28: with the radio's look, so there is nothing to undo; and it says which."""
    c = (WIN / "hv_s2r_soc.c").read_text()
    down = c[c.index("static u64 s2r_soc_down(void *arg)"):c.index("static void s2r_soc_early")]
    look = down.index("s->engines = hv_s2r_t8142_engines_on(io);")
    assert down.index("hv_windows_n1_quiet()") < look
    for armed in ("hv_s2r_smc_prepare(", "s2r_soc_clean(s)", "hv_s2r_cpu_boot_arm()",
                  "hv_s2r_t8142_prepare(", "hv_s2r_aic_save(", "hv_sep_soc_stop("):
        assert look < down.index(armed), armed
    refuse = down[look:down.index("return 0;", look)]
    assert "if (s->engines) {" in refuse and "s->refused = HV_S2R_SOC_ENGINES;" in refuse
    backs = c[c.index("static bool soc_backs_off"):c.index("static int soc_not(")]
    assert "v == HV_S2R_SOC_ENGINES" in backs
    tried = c[c.index("int hv_s2r_soc_try("):c.index("void hv_s2r_soc_cpus_back(")]
    named = tried[tried.index("soc->refused == HV_S2R_SOC_ENGINES"):]
    assert "soc_detail_pipes = soc->engines;" in named[:200]
    assert "soc_detail_stuck = HV_S2R_SOC_DETAIL_ENGINES;" in named[:200]


def test_built():
    assert "hv_s2r_t8142_engines.o" in (REPO / "Makefile").read_text()
