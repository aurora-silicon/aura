# SPDX-License-Identifier: MIT
"""Timing mode choice: converter-added modes (byte 0 bit 6) and the boot console.

Builds display_choose_timing_mode() and display_mode_fb_size() from src/display.c
with the dcp_timing_mode_t layout from dcp_iboot.h and runs them on mode lists
that real Macs reported:

- M2 Mac mini (J473) HDMI to a 1920x1080 sink: its HDMI converter marks every
  mode above 1024x768 with bit 6, the sink's own 1920x1080 included. The boot
  console (no config) must come up at 1920x1080, within the 8528 KiB /vram.
- J873g PS190 to a 2560x1440 EIZO, "max": the converter's own 3840x2160 shows
  no signal, so "max" takes the sink's 2560x1440.
- Equal sizes: the sink's own mode wins the tie.
"""
from pathlib import Path
import re
import subprocess

import pytest

from host_compiler import host_cc

ROOT = Path(__file__).resolve().parents[2]


def block(text, start):
    end, depth = text.index("{", start) + 1, 1
    while depth:
        depth += (text[end] == "{") - (text[end] == "}")
        end += 1
    return text[start:end]


def function(text, signature):
    match = re.search(r"^" + re.escape(signature), text, re.M)
    assert match, signature
    return block(text, match.start()) + "\n"


def define(text, name):
    match = re.search(r"^#define " + re.escape(name) + r"\b(?:.*\\\n)*.*$", text, re.M)
    assert match, name
    return match.group(0) + "\n"


def unit():
    disp = (ROOT / "src/display.c").read_text()
    iboot = (ROOT / "src/dcp_iboot.h").read_text()
    timing = re.search(r"typedef struct \{[^}]*\} PACKED dcp_timing_mode_t;", iboot)
    assert timing
    return (PREFIX + timing.group(0) + "\n" + define(disp, "COMPARE") +
            "static u64 fb_size;\nstatic bool display_mode_max;\n" +
            "#define abs(x) ((x) >= 0 ? (x) : -(x))\n" +
            function(disp, "u64 display_mode_fb_size(") +
            function(disp, "static void display_choose_timing_mode(") + CASES)


PREFIX = r'''
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
typedef uint8_t u8; typedef uint32_t u32; typedef unsigned long u64;
#define PACKED __attribute__((packed))
'''

CASES = r'''
#define HZ(x) ((u32)(x) << 16)
#define M(w, h, conv) {.valid = 1, .width = w, .height = h, .fps = HZ(60), .pad = {(conv) ? 0x40 : 0}}

static int check(const char *name, dcp_timing_mode_t *modes, int cnt, u32 w, u32 h, int conv)
{
    dcp_timing_mode_t best, want = {0};

    display_choose_timing_mode(modes, cnt, &best, &want);
    if (best.width != w || best.height != h || !!(best.pad[0] & 0x40) != conv) {
        printf("FAIL %s: got %ux%u conv=%d\n", name, best.width, best.height,
               !!(best.pad[0] & 0x40));
        return 1;
    }
    printf("PASS %s\n", name);
    return 0;
}

int main(int argc, char **argv)
{
    const char *c = argc > 1 ? argv[1] : "";

    if (!strcmp(c, "--list")) {
        puts("j473-hdmi-console j873g-ps190-max equal-size-prefers-sink");
        return 0;
    }
    if (!strcmp(c, "j473-hdmi-console")) {
        /* J473 HDMI, Acer 1920x1080 sink: the list Stage 2 logged on 2026-12-06. */
        dcp_timing_mode_t m[] = {
            M(640, 480, 0),   M(800, 600, 0),   M(1024, 768, 0),  M(1280, 720, 1),
            M(1280, 768, 1),  M(1280, 1024, 1), M(1400, 1050, 1), M(1680, 1050, 1),
            M(1600, 1200, 1), M(1920, 1080, 1), M(1920, 1200, 1), M(2048, 1536, 1),
            M(2560, 1440, 1), M(2560, 1600, 1), M(3840, 2160, 1), M(4096, 2160, 1),
            M(5120, 2160, 1),
        };
        display_mode_max = false;
        fb_size = 8528 * 1024;
        return check(c, m, sizeof(m) / sizeof(m[0]), 1920, 1080, 1);
    }
    if (!strcmp(c, "j873g-ps190-max")) {
        dcp_timing_mode_t m[] = {
            M(1920, 1080, 0), M(2560, 1440, 0), M(3840, 2160, 1),
        };
        display_mode_max = true;
        fb_size = 0;
        return check(c, m, sizeof(m) / sizeof(m[0]), 2560, 1440, 0);
    }
    if (!strcmp(c, "equal-size-prefers-sink")) {
        dcp_timing_mode_t m[] = {
            M(1920, 1080, 1), M(1920, 1080, 0), M(1280, 720, 0),
        };
        display_mode_max = false;
        fb_size = 1920 * 1200 * 4;
        return check(c, m, sizeof(m) / sizeof(m[0]), 1920, 1080, 0);
    }
    printf("unknown case %s\n", c);
    return 2;
}
'''

CASES_LIST = ("j473-hdmi-console", "j873g-ps190-max", "equal-size-prefers-sink")


@pytest.fixture(scope="module")
def binary(tmp_path_factory):
    work = tmp_path_factory.mktemp("display-timing-choice")
    code = work / "unit.c"
    code.write_text(unit())
    program = work / "unit"
    result = subprocess.run(host_cc() + ["-std=gnu11", "-O1", "-g", "-Wall", "-Wextra", "-Werror",
                                         "-Wno-unused-function", "-fsanitize=address,undefined",
                                         "-fno-sanitize-recover=undefined", str(code), "-o",
                                         str(program)],
                            capture_output=True, text=True)
    assert result.returncode == 0, result.stdout + result.stderr[-6000:]
    listed = subprocess.run([str(program), "--list"], capture_output=True, text=True, check=True)
    assert tuple(listed.stdout.split()) == CASES_LIST
    return program


@pytest.mark.parametrize("case", CASES_LIST)
def test_case(binary, case):
    result = subprocess.run([str(binary), case], capture_output=True, text=True, timeout=60)
    assert result.returncode == 0 and ("PASS " + case) in result.stdout, \
        result.stdout[-3000:] + result.stderr[-3000:]
