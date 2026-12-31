# SPDX-License-Identifier: GPL-2.0-only
"""The tree-less DAPF pass used at boot leaves the encoders' filters to the encoder handoff
(dt_set_ave_dapf(), which programs them only for the encoders the tree keeps), and programs every
other filter the ADT has. dapf_init_all() still programs every one."""
from pathlib import Path
import subprocess


def test_tree_less_pass_skips_encoder_filters(tmp_path):
    repo = Path(__file__).resolve().parents[2]
    text = (repo / "src/dapf.c").read_text()
    kboot = (repo / "src/kboot.c").read_text()
    # The boot pass of the SoCs without a handoff tree is the one that skips the encoders.
    assert ": dapf_init_all_but_encoders();" in kboot
    assert ": dapf_init_all();" not in kboot
    entries = text[text.index("struct entry {"):text.index("static int dapf_init_j713(")]
    passes = text[text.index("static int dapf_init_entries("):]
    harness = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
typedef uint32_t u32;
#define T8132 0x8132
#define T8140 0x8140
static int chip_id = 0x6050;
static void *adt;
static char programmed[512];
static int adt_path_offset(void *dt, const char *p) { (void)dt; (void)p; return 1; }
static bool adt_is_compatible(void *dt, int n, const char *c) { (void)dt; (void)n; (void)c; return false; }
static const void *adt_getprop(void *dt, int n, const char *p, void *len)
{ (void)dt; (void)n; (void)p; (void)len; return NULL; }
static int fdt_path_offset(const void *dt, const char *p) { (void)dt; (void)p; return -1; }
static const void *fdt_getprop(const void *dt, int n, const char *p, void *len)
{ (void)dt; (void)n; (void)p; (void)len; return NULL; }
static int dapf_init_j713(void *dt) { (void)dt; assert(0); return -1; }
static int dapf_init(const char *path, int index)
{
    (void)index;
    strcat(programmed, path);
    strcat(programmed, " ");
    return 0;
}
''' + entries + passes + r'''
int main(void)
{
    programmed[0] = 0;
    assert(dapf_init_all_but_encoders() == 7);
    assert(!strstr(programmed, "dart-ave0") && !strstr(programmed, "dart-ave1"));
    assert(strstr(programmed, "/arm-io/dart-mtp ") && strstr(programmed, "/arm-io/dart-isp0 "));
    assert(strstr(programmed, "/arm-io/dart-pmp0 ") && strstr(programmed, "/arm-io/dart-pmp1 "));
    assert(!dapf_programmed("/arm-io/dart-ave1") && !dapf_failed("/arm-io/dart-ave1"));
    assert(dapf_j614s_aop_ready() && dapf_j614s_isp_ready());

    programmed[0] = 0;
    assert(dapf_init_all() == 9);
    assert(strstr(programmed, "/arm-io/dart-ave0 ") && strstr(programmed, "/arm-io/dart-ave1 "));
    return 0;
}
'''
    source = tmp_path / "dapf-encoders.c"
    source.write_text(harness)
    binary = tmp_path / "dapf-encoders"
    subprocess.run(["cc", "-std=gnu11", "-Wall", "-Wextra", "-Werror",
                    "-Wno-unused-parameter", "-Wno-unused-function", str(source), "-o",
                    str(binary)], check=True)
    subprocess.run([str(binary)], check=True)
