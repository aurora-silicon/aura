# SPDX-License-Identifier: MIT
"""HDMI HPD settle polling in dcp_hdmi_hpd_level()."""
from pathlib import Path
import re
import subprocess

SOURCE = Path(__file__).resolve().parents[2]


def function(text, signature):
    match = re.search(r"^" + re.escape(signature), text, re.M)
    assert match, signature
    start = match.start()
    end, depth = text.index("{", start) + 1, 1
    while depth:
        depth += (text[end] == "{") - (text[end] == "}")
        end += 1
    return text[start:end] + "\n"


HARNESS = r"""
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

typedef uint32_t u32;
typedef struct {
    uintptr_t reg;
} adt_gpio_pin_t;

typedef struct {
    adt_gpio_pin_t hpd_pin;
    bool hdmi_5v_was_on;
} dcp_dev_t;

static int samples[128];
static int sample_count;
static int sample_idx;
static int delay_calls;
static int total_delay_ms;

static void mdelay(u32 ms)
{
    delay_calls++;
    total_delay_ms += (int)ms;
}

static int adt_gpio_pin_sample(const adt_gpio_pin_t *pin, u32 *cfg)
{
    (void)pin;
    int val = sample_idx < sample_count ? samples[sample_idx++] : samples[sample_count - 1];
    *cfg = val > 0 ? 0x00074b81u : 0x00074b80u;
    return val;
}
"""

MAIN = r"""
static void reset_samples(const int *seq, int n)
{
    for (int i = 0; i < n; i++)
        samples[i] = seq[i];
    sample_count = n;
    sample_idx = 0;
    delay_calls = 0;
    total_delay_ms = 0;
}

int main(void)
{
    dcp_dev_t dcp = {.hpd_pin = {.reg = 0x1000}, .hdmi_5v_was_on = false};

    /* 5 V just enabled: sink raises HPD after three 20 ms polls -> asserted (1). */
    const int rises[] = {0, 0, 0, 1};
    reset_samples(rises, 4);
    assert(dcp_hdmi_hpd_level(&dcp, true) == 1);
    assert(delay_calls == 3 && total_delay_ms == 60);

    /* 5 V just enabled: HPD stays low through the 2 s window -> unknown (-1). */
    const int stays_low[] = {0};
    reset_samples(stays_low, 1);
    assert(dcp_hdmi_hpd_level(&dcp, true) == -1);
    assert(delay_calls == 100 && total_delay_ms == 2000);

    /* The same for a second display that is not needed -> no sink (0). */
    reset_samples(stays_low, 1);
    assert(dcp_hdmi_hpd_level(&dcp, false) == 0);
    assert(delay_calls == 100);

    /* 5 V just enabled: HPD already high -> returns immediately without polling. */
    const int already_high[] = {1};
    reset_samples(already_high, 1);
    assert(dcp_hdmi_hpd_level(&dcp, true) == 1);
    assert(delay_calls == 0);

    /* 5 V already on before this stage: low HPD returns 0 immediately (no polling). */
    dcp.hdmi_5v_was_on = true;
    reset_samples(stays_low, 1);
    assert(dcp_hdmi_hpd_level(&dcp, true) == 0);
    assert(delay_calls == 0);

    /* Unreadable pin mid-poll returns -1 without continuing. */
    dcp.hdmi_5v_was_on = false;
    const int fails_mid[] = {0, 0, -1};
    reset_samples(fails_mid, 3);
    assert(dcp_hdmi_hpd_level(&dcp, true) == -1);
    assert(delay_calls == 2);

    puts("ok");
    return 0;
}
"""


def test_dcp_hdmi_hpd_level_settle_poll(tmp_path):
    dcpc = (SOURCE / "src/dcp.c").read_text()
    source = HARNESS + function(dcpc, "int dcp_hdmi_hpd_level(") + MAIN
    exe = tmp_path / "hpd_level"
    subprocess.run(["cc", "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-x", "c", "-", "-o",
                    str(exe)], input=source, text=True, check=True)
    out = subprocess.run([str(exe)], capture_output=True, text=True, check=True).stdout
    assert out.count(": asserted, HDMI 5 V switched on by this stage") == 2
    assert out.count(": not asserted, HDMI 5 V switched on by this stage") == 2
    assert out.count(": not asserted, HDMI 5 V on before this stage") == 1
    assert out.endswith("ok\n")
