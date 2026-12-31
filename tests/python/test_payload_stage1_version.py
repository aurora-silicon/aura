# SPDX-License-Identifier: MIT
"""Host ASan/UBSan tests for Stage 1 vs ESP Stage 2 stage1-version seeding in src/payload.c."""

from pathlib import Path
import subprocess
import sys

import pytest

from host_compiler import host_cc
from test_payload_bounds import STUB_HEADERS

ROOT = Path(__file__).resolve().parents[2]


EXTRA_STUB_HEADERS = {
    "bringup_t8152.h": """
#pragma once
void t8152_usb_reset_early(const void *fdt);
void t8152_usb_reset_early_wait(void);
""",
    "payload.h": """
#pragma once
#include "types.h"
bool payload_logo(void **custom_128, void **custom_256);
int payload_run(void);
int payload_boot_storage(const char *spec);
#ifndef STAGE1
bool payload_chosen_fits(size_t extra);
#endif
#ifdef ESP_STAGE2
const char *payload_esp(void);
#endif
""",
    "payload_profile.h": """
#pragma once
#include "types.h"
int payload_profile_rank(const void *fdt, bool is_26_6_2);
int payload_profile_rank_fw(const void *fdt, bool is_26_6_2, bool is_27_0);
""",
}


HARNESS_C = r"""
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "build/build_cfg.h"
#include "payload.h"
#include "firmware.h"
#include "secboot.h"
#include "chainload.h"
#ifndef STAGE1
#include "kboot.h"
#include "libfdt/libfdt.h"
#include "minilzlib/minlzma.h"
#include "tinf/tinf.h"
#endif

void *adt = (void *)1;
u8 _base[64];
u8 _payload_start[64];
int chip_id = 0;
int boot_cpu_idx = 0;
bool nvme_keep_running_for_linux = false;
struct next_stage_s next_stage = {0};

#ifdef STAGE1
static int chainload_calls;
static size_t captured_var_cnt;
static char captured_vars[8][128];

const char *stage1_config_target(void) { return "esp;m1n1/boot.bin"; }
const char *stage1_config_esp_uuid(void) { return "11111111-2222-3333-4444-555555555555"; }

int chainload_load(const char *s, char **v, size_t *c, size_t cap)
{
    (void)s;
    (void)cap;
    chainload_calls++;
    captured_var_cnt = *c;
    assert(captured_var_cnt <= 8);
    for (size_t i = 0; i < captured_var_cnt; i++) {
        snprintf(captured_vars[i], sizeof(captured_vars[i]), "%s", v[i]);
    }
    return 0;
}
#else
static struct kernel_header stub_kernel;
static u8 stub_fdt[64];
static size_t kboot_chosen_cnt;
static char kboot_chosen_names[8][128];
static char kboot_chosen_vals[8][128];

const char *stage1_config_target(void) { return NULL; }
const char *stage1_config_esp_uuid(void) { return NULL; }
int chainload_load(const char *s, char **v, size_t *c, size_t cap)
{ (void)s; (void)v; (void)c; (void)cap; return -1; }

int boot_storage_load(const char *s, struct kernel_header **k, void **f)
{
    (void)s;
    *k = &stub_kernel;
    *f = stub_fdt;
    return 0;
}
int boot_storage_load_direct(const char *s, struct kernel_header **k, void **f, bool *u,
                             const char **c)
{ (void)s; (void)k; (void)f; (void)u; (void)c; return -1; }
void cpufreq_init(void) {}
void cpufreq_payload_boost(bool on) { (void)on; }
void kboot_set_initrd(void *start, size_t size) { (void)start; (void)size; }
void kboot_request_hibernate_layout(bool on) { (void)on; }
void kboot_request_hibernate_resume_boot(bool on) { (void)on; }
void kboot_delete_chosen(const char *n) { (void)n; }
int kboot_set_chosen(const char *n, const char *v)
{
    assert(kboot_chosen_cnt < 8);
    snprintf(kboot_chosen_names[kboot_chosen_cnt], sizeof(kboot_chosen_names[0]), "%s", n);
    snprintf(kboot_chosen_vals[kboot_chosen_cnt], sizeof(kboot_chosen_vals[0]), "%s", v);
    kboot_chosen_cnt++;
    return 0;
}
size_t kboot_chosen_free(void) { return 16; }
void kboot_set_config_lost(void) {}
int kboot_prepare_dt(void *f) { (void)f; return 0; }
int kboot_boot(struct kernel_header *k) { (void)k; return 0; }
void mitigations_configure(const char *c) { (void)c; }
int mitigations_perform(void) { return 0; }
void boot_storage_log_checkpoint(const char *tag) { (void)tag; }
void boot_storage_clear_esp_log(void) {}
void boot_storage_log_payload_rejection(const char *uuid) { (void)uuid; }
int payload_profile_rank(const void *f, bool is_26_6_2) { (void)f; (void)is_26_6_2; return 1; }
int payload_profile_rank_fw(const void *f, bool is_26_6_2, bool is_27_0)
{ (void)f; (void)is_26_6_2; (void)is_27_0; return 1; }
void t8152_usb_reset_early(const void *f) { (void)f; }
void t8152_usb_reset_early_wait(void) {}
int fdt_check_header(const void *fdt) { (void)fdt; return 0; }
u32 fdt_totalsize(const void *fdt) { (void)fdt; return sizeof(stub_fdt); }
int fdt_node_check_compatible(const void *fdt, int off, const char *c)
{ (void)fdt; (void)off; (void)c; return 0; }
int tinf_gzip_uncompress(void *dest, unsigned int *dest_len,
                         const void *source, unsigned int *source_len)
{ (void)dest; (void)dest_len; (void)source; (void)source_len; return TINF_DATA_ERROR; }
bool XzDecode(uint8_t *in, uint32_t *in_size, uint8_t *out, uint32_t *out_size)
{ (void)in; (void)in_size; (void)out; (void)out_size; return false; }
#endif

void *heapblock_alloc_aligned(size_t size, size_t align)
{ (void)size; (void)align; return NULL; }
const char *adt_getprop(void *a, int node, const char *name, u32 *len)
{
    (void)a;
    (void)node;
    (void)len;
    if (!strcmp(name, "target-type"))
        return "J413";
    return NULL;
}
void display_configure(const char *c) { (void)c; }
void display_configure_second(const char *c) { (void)c; }
bool display_set_afk_live(const char *v) { (void)v; return true; }
int display_shutdown(int m) { (void)m; return 0; }
enum fw_version firmware_os_components(void) { return V26_6_2; }
bool nvme_set_sart_var(const char *v) { (void)v; return false; }
bool nvme_post_m4_passed_off(void) { return false; }
bool nvme_keep_for_kboot(bool keep) { (void)keep; return false; }
bool nvme_init(void) { return true; }
bool nvme_shutdown(void) { return true; }
int secboot_check_payloads(u8 *p, u8 **next) { *next = p; return 0; }
u8 *secboot_payload_next(u8 *p) { return p; }
enum secboot_verdict secboot_payload_verdict(const void *src, size_t len)
{ (void)src; (void)len; return SECBOOT_MEASURED; }
void secboot_note_chosen(const char *l) { (void)l; }
void secboot_measure(const char *c, const void *d, size_t l, enum secboot_verdict v)
{ (void)c; (void)d; (void)l; (void)v; }
int smp_start_secondaries(void) { return 0; }
bool smp_is_alive(int cpu) { (void)cpu; return false; }
int smp_call_sync0(int cpu, void (*fn)(void)) { (void)cpu; (void)fn; return 0; }
int smp_call_all_sync0(void *fn, int *errors) { (void)fn; (void)errors; return 0; }

#include PAYLOAD_C_PATH

int main(void)
{
#ifdef STAGE1
    /* Stage 1 must pre-seed aurora,aura-stage1-version with its own BUILD_TAG. */
    assert(chosen_cnt == 1);
    assert(!strcmp(chosen[0], "chosen.aurora,aura-stage1-version=host-stage-tag"));

    payload_scanned = true;
    assert(payload_run() == 0);
    assert(chainload_calls == 1);
    assert(captured_var_cnt == 2);
    assert(!strcmp(captured_vars[0], "chosen.aurora,aura-stage1-version=host-stage-tag"));
    assert(!strcmp(captured_vars[1],
                   "chosen.aurora,efi-system-partition=11111111-2222-3333-4444-555555555555"));
#else
    /*
     * ESP Stage 2 also compiles with CHAINLOADING=1 (for boot=/chainload=),
     * but must NOT seed aurora,aura-stage1-version with Stage 2's BUILD_TAG.
     */
    assert(chosen_cnt == 0);

    /* Case 1: legacy Stage 1 (e.g. Asahi m1n1 v1.4.14) passes only ESP UUID. */
    char legacy_esp[] =
        "chosen.asahi,efi-system-partition=11111111-2222-3333-4444-555555555555\n";
    size_t legacy_esp_len = strlen(legacy_esp);
    assert(load_one_payload(legacy_esp, legacy_esp_len) == legacy_esp + legacy_esp_len);
    assert(chosen_cnt == 1);
    assert(payload_esp() &&
           !strcmp(payload_esp(), "11111111-2222-3333-4444-555555555555"));

    payload_scanned = true;
    assert(payload_boot_storage("esp;boot") == 0);
    assert(kboot_chosen_cnt == 1);
    assert(!strcmp(kboot_chosen_names[0], "asahi,efi-system-partition"));
    for (size_t i = 0; i < kboot_chosen_cnt; i++) {
        assert(strcmp(kboot_chosen_names[i], "aurora,aura-stage1-version") != 0);
        assert(strcmp(kboot_chosen_names[i], "asahi,m1n1-stage1-version") != 0);
    }

    /* Case 2: Aura Stage 1 passes chosen.aurora,aura-stage1-version=<s1>; preserve it. */
    chosen_cnt = 0;
    kboot_chosen_cnt = 0;
    kernel = NULL;
    fdt = NULL;
    boot_spec = NULL;

    char s1_ver[] = "chosen.aurora,aura-stage1-version=1.0.0b23-stage1\n";
    size_t s1_ver_len = strlen(s1_ver);
    assert(load_one_payload(s1_ver, s1_ver_len) == s1_ver + s1_ver_len);
    assert(payload_boot_storage("esp;boot") == 0);
    assert(kboot_chosen_cnt == 1);
    assert(!strcmp(kboot_chosen_names[0], "aurora,aura-stage1-version"));
    assert(!strcmp(kboot_chosen_vals[0], "1.0.0b23-stage1"));
#endif
    return 0;
}
"""


@pytest.mark.parametrize(
    ("variant", "build_cfg"),
    [
        ("stage1", "#define CHAINLOADING 1\n#define STAGE1 1\n"),
        ("esp_stage2", "#define CHAINLOADING 1\n#define ESP_STAGE2 1\n"),
    ],
)
def test_payload_stage1_version_seeding(tmp_path, variant, build_cfg):
    inc_dir = tmp_path / "inc"
    headers = {
        **STUB_HEADERS,
        **EXTRA_STUB_HEADERS,
        "build/build_cfg.h": build_cfg,
        "build/build_tag.h": '#define BUILD_TAG "host-stage-tag"\n',
    }
    for rel, content in headers.items():
        hdr = inc_dir / rel
        hdr.parent.mkdir(parents=True, exist_ok=True)
        hdr.write_text(content)

    src_dir = tmp_path / "src"
    src_dir.mkdir()
    payload_src = (ROOT / "src" / "payload.c").read_text()
    if sys.platform == "darwin":
        payload_src = payload_src.replace(' __attribute__((section(".data")))', "")
    payload_c = src_dir / "payload.c"
    payload_c.write_text(payload_src)

    build_dir = tmp_path / "build"
    build_dir.mkdir()
    (build_dir / "build_cfg.h").write_text(build_cfg)
    (build_dir / "build_tag.h").write_text('#define BUILD_TAG "host-stage-tag"\n')

    harness = tmp_path / "harness.c"
    harness.write_text(HARNESS_C)
    exe = tmp_path / f"payload_stage1_version_{variant}"
    cmd = host_cc() + [
        "-std=gnu11",
        "-O1",
        "-g",
        "-Wall",
        "-Wextra",
        "-Werror",
        "-fsanitize=address,undefined",
        "-fno-sanitize-recover=all",
        f"-I{inc_dir}",
        f'-DPAYLOAD_C_PATH="{payload_c}"',
        str(harness),
        "-o",
        str(exe),
    ]
    subprocess.run(cmd, check=True)
    res = subprocess.run([str(exe)], capture_output=True, text=True, check=False)
    assert res.returncode == 0, f"{variant} failed ({res.returncode}):\n{res.stderr}"
