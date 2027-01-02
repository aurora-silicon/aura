# SPDX-License-Identifier: GPL-2.0-only
"""Which file Stage 1 boots: the table "Which Stage 2 boots" in docs/boot-options.md.

The production chainload_load() runs on files in memory. rust_load_image() is modelled by what it
returns: an image, "no image in this file" (-2) or an SSD error (-1). Its own tests, in
rust/src/chainload.rs, check on a FAT32 volume which of these a damaged file gives.
"""
import re
import subprocess
from pathlib import Path

import pytest

from host_compiler import host_cc
from test_chainload_macho import MAIN as MACHO
from test_chainload_run_base import _between, function, load_header

ROOT = Path(__file__).resolve().parents[2]
SOURCE = (ROOT / "src/chainload.c").read_text()

HARNESS = r'''
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define printf(...) fprintf(stderr, __VA_ARGS__) /* the log; stdout has the results */
typedef uint64_t u64;
typedef uint32_t u32;
typedef uint8_t u8;
#define SZ_16K 0x4000UL
#define SZ_1M  0x100000UL
#define min(a, b) ((a) < (b) ? (a) : (b))
#define max(a, b) ((a) > (b) ? (a) : (b))
#define T8152 0x8152
#define DCP_HANDOFF 3
#define CMDLINE_LENGTH_RV1 256
#define CMDLINE_LENGTH_RV2 608
#define CMDLINE_LENGTH_RV3 1024
static struct { int revision; struct { char cmdline[CMDLINE_LENGTH_RV3]; } rv3; } cur_boot_args =
    {.revision = 3};
static struct { void *entry; } next_stage;
static int chip_id;
static bool stage1_chained, in_trial, marker, window;
static bool aura_trial_enabled(void) { return in_trial; }
static void boot_options_set_trial(bool trial) { in_trial = trial; }
static bool boot_options_append(char *line, size_t capacity, const char *option)
{
    return snprintf(line, capacity, "%s", option) > 0;
}
static bool stage1_recovery_window(void) { return false; }
static bool stage1_proxy_request_window(void) { return false; }
static void stage1_log_handoff(char **vars, size_t *count, size_t capacity) {}
static char *display_afk_var(void) { return NULL; }
static int display_shutdown(int mode) { return 0; }
static void cpufreq_payload_boost(bool enable) {}
static char *nvme_sart_var(void) { return NULL; }
''' + load_header() + _between(SOURCE, "#define MH_MAGIC_64", "/*\n * A Mach-O aura") + \
    function(SOURCE, "chainload_macho") + _between(MACHO, "/* aura.ld's layout", "/* What the image sees") + r'''
#define FOOTPRINT 0x4000UL
#define PAYLOAD   0x100UL
#define ID_AT     28 /* unused in the vectors, reserved in a Mach-O header */

static u8 *make(const char *kind, char id, size_t *size)
{
    u8 *image;
    if (strstr(kind, "macho")) {
        image = make_macho(F_ALL);
        *size = !strcmp(kind, "cut-macho") ? M_FILE_END - 1 : M_SIZE;
    } else {
        struct chainload_header hdr = {CHAINLOAD_HDR_MAGIC, CHAINLOAD_HDR_VERSION, F_ALL, FOOTPRINT, 0};
        u32 first = 0xd2800609;
        *size = FOOTPRINT + PAYLOAD;
        image = calloc(1, *size);
        if (!strcmp(kind, "future")) {
            first = 0x14000200;
            hdr.version++;
            hdr.footprint = 1UL << 40;
        }
        if (strcmp(kind, "old"))
            memcpy(image + CHAINLOAD_HDR_OFFSET, &hdr, sizeof(hdr));
        memcpy(image, &first, sizeof(first));
        if (!strcmp(kind, "zeros"))
            memset(image, 0, *size);
        if (!strcmp(kind, "cut"))
            *size = FOOTPRINT - 1;
        if (!strcmp(kind, "short"))
            *size = CHAINLOAD_HDR_OFFSET + CHAINLOAD_HDR_SIZE - 1;
    }
    image[ID_AT] = id;
    /* A buffer of just this size, so that a sanitizer sees a read past it. */
    u8 *exact = malloc(*size);
    memcpy(exact, image, *size);
    free(image);
    return exact;
}

static const char *kinds[3]; /* configured, spare, trial */
static size_t sizes[3];
static char reads[16];
static int live, sessions;
static bool io_failed;
static bool nvme_io_failed(void) { return io_failed; }
static bool nvme_init(void) { io_failed = false; sessions++; return true; }
/* M4 and later: a controller with a lost command does not close, and stays until the reset. */
static bool post_m4;
static bool nvme_shutdown(void) { return !(post_m4 && io_failed); }

static int nr(char id) { return id == 'c' ? 0 : id == 's' ? 1 : 2; }
static int read_file(char id, void **image, size_t *size)
{
    const char *kind = kinds[nr(id)];
    if (io_failed)
        return -1;
    if (!strcmp(kind, "repaired") && !strchr(reads, id))
        kind = "none";
    reads[strlen(reads)] = id;
    if (!strcmp(kind, "timeout") && sessions == 1)
        io_failed = true;
    if (!strcmp(kind, "ssd") || io_failed)
        return -1;
    if (!strcmp(kind, "none"))
        return -2;
    *image = make(kind, id, size);
    sizes[nr(id)] = *size;
    live++;
    return 0;
}
static int rust_load_image(const char *spec, void **image, size_t *size, bool *proxy_request,
                           char *trial, size_t trial_capacity)
{
    if (proxy_request)
        *proxy_request = window;
    if (trial) {
        bool take = marker || trial[0];
        marker = false;
        trial[0] = 0;
        if (take && !read_file('t', image, size)) {
            strcpy(trial, "next.bin");
            return 0;
        }
    }
    size_t len = strlen(spec);
    return read_file(!strcmp(spec + len - 5, ".prev") ? 's' : 'c', image, size);
}
static void rust_free_image(void *image, size_t size) { free(image); live--; }

static int secboot_check_chainload(void *image, size_t *size, char **vars, size_t *count,
                                   size_t capacity)
{
    return strcmp(kinds[nr(((char *)image)[ID_AT])], "unsigned") ? 0 : -1;
}
static int chainload_image(void *image, size_t size, char **vars, size_t count)
{
    char id = ((char *)image)[ID_AT];
    assert(size == sizes[nr(id)]);
    if (id == 't' && !strcmp(kinds[2], "misfit"))
        return -1;
    next_stage.entry = image;
    putchar(id);
    for (size_t i = 0; i < count; i++)
        fprintf(stdout, " %s", vars[i]);
    putchar('\n');
    return 0;
}
''' + _between(SOURCE, "static char trial_path[128];", "#else\n\nint chainload_load(") + r'''
int main(int argc, char **argv)
{
    char *vars[4], spec[512];
    size_t count = 0, room = 4;
    const char *path = "aurora/stage2.bin";
    for (int i = 0; i < 3; i++)
        kinds[i] = argv[1 + i];
    marker = strcmp(kinds[2], "unarmed");
    for (int i = 4; i < argc; i++) {
        if (!strcmp(argv[i], "window"))
            window = true;
        else if (!strcmp(argv[i], "full"))
            room = 0;
        else if (!strcmp(argv[i], "post-m4"))
            post_m4 = true;
        else
            path = argv[i];
    }
    snprintf(spec, sizeof(spec), "5a1e0f2b-3c4d-4e5f-8a9b-0c1d2e3f4051;%s", path);
    int ret = chainload_load(spec, vars, &count, room);
    assert(!ret == !!next_stage.entry && !live);
    if (ret)
        puts("nothing");
    puts(reads);
    return 0;
}
'''

GOOD = ["whole", "old", "future", "macho"]
NO_IMAGE = ["none", "zeros", "short", "cut", "cut-macho"]
SPARE = "s chosen.aurora,stage2-spare=aurora/stage2.bin.prev"


@pytest.fixture(scope="module")
def boot(tmp_path_factory):
    binary = tmp_path_factory.mktemp("spare") / "stage1-spare"
    subprocess.run(
        [*host_cc(), "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-Wno-unused-parameter",
         "-Wno-unused-function", "-fsanitize=address,undefined", "-x", "c", "-", "-o", str(binary)],
        input=HARNESS, text=True, check=True)

    def run(configured, spare="none", trial="unarmed", *options):
        """What was booted and with which variables, and the files read: c, s and t"""
        out = subprocess.run([str(binary), configured, spare, trial, *options],
                             stdout=subprocess.PIPE, text=True, check=True)
        return tuple(out.stdout.splitlines())
    return run


@pytest.mark.parametrize("configured", GOOD)
def test_a_whole_configured_image_boots(boot, configured):
    for spare in ("whole", "none"):
        assert boot(configured, spare) == ("c", "c")


@pytest.mark.parametrize("configured", NO_IMAGE)
def test_the_spare_boots_if_the_configured_file_holds_no_image(boot, configured):
    for spare in GOOD:
        assert boot(configured, spare) == (SPARE, "cs")


@pytest.mark.parametrize("spare", NO_IMAGE + ["ssd"])
def test_without_a_whole_spare_nothing_changes(boot, spare):
    assert boot("none", spare) == ("nothing", "cs")
    # A file that could be read boots as it always did, although it looks damaged.
    assert boot("cut", spare) == ("c", "cs")


def test_only_a_file_without_an_image_leads_to_the_spare(boot):
    # An SSD error (or a name that fits two files), a signature that does not verify
    assert boot("ssd", "whole") == ("nothing", "c")
    assert boot("unsigned", "whole") == ("nothing", "c")
    # The spare has to pass the same check.
    assert boot("none", "unsigned") == ("nothing", "cs")


def test_a_timeout_restarts_the_ssd_once(boot):
    assert boot("timeout", "whole") == ("c", "cc")
    assert boot("none", "timeout") == (SPARE, "cscs")
    # M4 and later cannot: the reset brings the SSD back.
    assert boot("timeout", "whole", "unarmed", "post-m4") == ("nothing", "c")
    assert boot("none", "timeout", "unarmed", "post-m4") == ("nothing", "cs")


def test_c_and_rust_mean_the_same_file_without_an_image():
    rust = (ROOT / "rust/src/chainload.rs").read_text()
    c = re.search(r"^#define LOAD_NO_IMAGE \((-\d+)\)$", SOURCE, re.M)
    assert c[1] == re.search(r"^const NO_IMAGE: c_int = (-\d+);$", rust, re.M)[1]


def test_a_trial_goes_first_and_falls_back_to_the_configured_image(boot):
    trial = "t chosen.aurora,trial=next.bin"
    assert boot("whole", "whole", "whole") == (trial, "t")
    # Not judged: its marker is spent, so the next boot is a normal one.
    assert boot("whole", "whole", "cut") == (trial, "t")
    for damaged in ("none", "ssd"):
        assert boot("whole", "whole", damaged) == ("c", "tc")
        assert boot("none", "whole", damaged) == (SPARE, "tcs")
    for refused in ("misfit", "unsigned"):
        assert boot("whole", "whole", refused) == ("c", "tc")
        assert boot("none", "whole", refused) == (SPARE, "tcs")


def test_the_proxy_window_reads_the_spare_again(boot):
    assert boot("none", "whole", "unarmed", "window") == (SPARE, "cscs")
    # The host put a good image back meanwhile.
    assert boot("repaired", "whole", "unarmed", "window") == ("c", "csc")


def test_the_spare_boots_without_room_for_its_property(boot):
    assert boot("none", "whole", "unarmed", "full") == ("s", "cs")


def test_a_path_too_long_for_the_spare_name(boot):
    # Longer than any path in a configured Stage 1 (stage1_config.c: 191)
    path = "a" * 213
    assert boot("none", "whole", "unarmed", path) == (
        f"s chosen.aurora,stage2-spare={path}.prev", "cs")
    assert boot("none", "whole", "unarmed", path + "a") == ("nothing", "c")
