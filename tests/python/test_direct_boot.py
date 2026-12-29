# SPDX-License-Identifier: GPL-2.0-only
"""End-to-end host tests of payload.c's direct_boot= fast-path, fallback to embedded U-Boot,
cmdline override ordering, NVMe handoff, and enforcing secboot isolation."""

from pathlib import Path
import os
import subprocess
import sys

import pytest

ROOT = Path(__file__).resolve().parents[2]


def host_cc():
    return ["cc"]


STUB_HEADERS = {
    "adt.h": """
#pragma once
#include "types.h"
extern void *adt;
const char *adt_getprop(void *a, int node, const char *name, u32 *len);
""",
    "assert.h": """
#pragma once
#include_next <assert.h>
""",
    "boot_options.h": "",
    "boot_storage.h": """
#pragma once
#include "types.h"
struct kernel_header;
int boot_storage_load(const char *spec, struct kernel_header **kernel, void **fdt);
int boot_storage_load_direct(const char *spec, struct kernel_header **kernel, void **fdt,
                             bool *used_esp_dtb, const char **cmdline_out);
void boot_storage_log_checkpoint(const char *tag);
void boot_storage_clear_esp_log(void);
""",
    "chainload.h": """
#pragma once
#include "types.h"
struct next_stage_s { void *entry; };
extern struct next_stage_s next_stage;
int chainload_load(const char *spec, char **vars, size_t *var_cnt, size_t cap);
""",
    "cpufreq.h": """
#pragma once
#include "types.h"
void cpufreq_init(void);
void cpufreq_payload_boost(bool on);
""",
    "display.h": """
#pragma once
#include "types.h"
#define DCP_HANDOFF 0
void display_configure(const char *cfg);
void display_configure_second(const char *cfg);
bool display_set_afk_live(const char *val);
int display_shutdown(int mode);
""",
    "firmware.h": """
#pragma once
enum fw_version { V26_6_2 = 1, V27_0 = 2 };
enum fw_version firmware_os_components(void);
""",
    "heapblock.h": """
#pragma once
#include "types.h"
void *heapblock_alloc_aligned(size_t size, size_t align);
""",
    "kboot.h": """
#pragma once
#include "types.h"
struct kernel_header {
    u32 code[2];
    u64 text_offset;
    u64 image_size;
    u64 flags;
    u64 res2;
    u64 res3;
    u64 res4;
    u32 magic;
    u32 res5;
};
void kboot_set_initrd(void *start, size_t size);
void kboot_request_hibernate_layout(bool on);
void kboot_request_hibernate_resume_boot(bool on);
void kboot_delete_chosen(const char *name);
int kboot_set_chosen(const char *name, const char *value);
size_t kboot_chosen_free(void);
void kboot_set_config_lost(void);
int kboot_prepare_dt(void *fdt);
int kboot_boot(struct kernel_header *kernel);
""",
    "mitigations.h": """
#pragma once
void mitigations_configure(const char *cfg);
int mitigations_perform(void);
""",
    "nvme.h": """
#pragma once
#include "types.h"
extern bool nvme_keep_running_for_linux;
bool nvme_set_sart_var(const char *val);
bool nvme_post_m4_passed_off(void);
bool nvme_keep_for_kboot(bool keep);
bool nvme_init(void);
bool nvme_shutdown(void);
""",
    "payload.h": """
#pragma once
#include "types.h"
bool payload_logo(void **custom_128, void **custom_256);
int payload_run(void);
int payload_boot_storage(const char *spec);
bool payload_chosen_fits(size_t extra);
""",
    "payload_profile.h": """
#pragma once
#include "types.h"
int payload_profile_rank(const void *fdt, bool is_26_6_2);
""",
    "secboot.h": """
#pragma once
#include "types.h"
enum secboot_verdict { SECBOOT_VERIFIED = 0, SECBOOT_UNSIGNED = 5, SECBOOT_MEASURED = 6, SECBOOT_TEST_KEY = 7 };
int secboot_check_payloads(u8 *p, u8 **next);
u8 *secboot_payload_next(u8 *p);
enum secboot_verdict secboot_payload_verdict(const void *src, size_t len);
void secboot_note_chosen(const char *line);
void secboot_measure(const char *comp, const void *data, size_t len, enum secboot_verdict v);
""",
    "smp.h": """
#pragma once
#include "types.h"
#define MAX_CPUS 4
extern int boot_cpu_idx;
int smp_start_secondaries(void);
bool smp_is_alive(int cpu);
int smp_call_sync0(int cpu, void (*fn)(void));
int smp_call_all_sync0(void *fn, int *errors);
""",
    "stage1_config.h": """
#pragma once
const char *stage1_config_target(void);
const char *stage1_config_esp_uuid(void);
""",
    "string.h": "#pragma once\n#include <ctype.h>\n#include <stdio.h>\n#include <stdlib.h>\n#include_next <string.h>\n",
    "types.h": """
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef uint64_t u64;
""",
    "utils.h": """
#pragma once
#include "types.h"
#include <stdio.h>
#define UNUSED(x) ((void)(x))
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#define BIT(x) (1ULL << (x))
#define T8152 0x8152
extern u32 chip_id;
static inline u64 mrs_stub(void) { return 0; }
#define mrs(reg) mrs_stub()
#define msr(reg, val) ((void)(val))
#define ACTLR_EL1 0
""",
    "libfdt/libfdt.h": """
#pragma once
#include "types.h"
struct fdt_header { u32 magic; u32 totalsize; };
int fdt_check_header(const void *fdt);
uint32_t fdt_totalsize(const void *fdt);
int fdt_node_check_compatible(const void *fdt, int off, const char *compat);
""",
    "minilzlib/minlzma.h": """
#pragma once
#include "types.h"
bool XzDecode(uint8_t *in, uint32_t *in_size, uint8_t *out, uint32_t *out_size);
""",
    "tinf/tinf.h": """
#pragma once
#define TINF_OK 0
int tinf_gzip_uncompress(void *dest, unsigned int *destLen, const void *source, unsigned int *sourceLen);
""",
}


HARNESS_C = r"""
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "types.h"
#include "firmware.h"
#include "libfdt/libfdt.h"
#include "kboot.h"
#include "chainload.h"
#include "secboot.h"
#include "payload.h"

void *adt = (void *)1;
u32 chip_id = 0x6050;
int boot_cpu_idx = 0;
bool nvme_keep_running_for_linux = false;
struct next_stage_s next_stage;
u8 _base[1];
u8 _payload_start[4096] __attribute__((aligned(8)));

static u8 aligned_heap[65536] __attribute__((aligned(4096)));
static size_t aligned_heap_used;

void *heapblock_alloc_aligned(size_t size, size_t align)
{
    if (align > 4096)
        align = 4096;
    size_t pos = (aligned_heap_used + align - 1) & ~(align - 1);
    assert(pos + size <= sizeof(aligned_heap));
    aligned_heap_used = pos + size;
    return aligned_heap + pos;
}

static struct kernel_header direct_kernel = {.image_size = 0x2000, .magic = 0x644d5241};
static u8 direct_dtb_blob[64];

static int mock_direct_ret = -1;
static bool mock_direct_esp_dtb = false;
static const char *mock_direct_cmdline = NULL;
static bool mock_post_m4_live = false;
static char seen_direct_spec[256];
static int direct_calls;
static int nvme_shutdown_calls;
static struct kernel_header *booted_kernel;
static void *prepared_fdt;
static char chosen_bootargs[256];
/* kboot.c's table: names in the order they came */
#define MAX_CHOSEN_PARAMS 16
static char chosen_names[MAX_CHOSEN_PARAMS][64];
static int chosen_used, chosen_failed;
/* Let boot_storage.c's room check pass, so that setting bootargs fails instead. */
static bool mock_skip_room_check;
static int initrd_clears;
static int measure_cnt;
static char measure_comp[8][32];

const char *adt_getprop(void *a, int node, const char *name, u32 *len)
{
    (void)a; (void)node;
    if (!strcmp(name, "target-type")) {
        if (len) *len = 6;
        return "J716c";
    }
    return NULL;
}

int boot_storage_load(const char *s, struct kernel_header **k, void **f)
{ (void)s; (void)k; (void)f; return -1; }

int boot_storage_load_direct(const char *s, struct kernel_header **k, void **f,
                             bool *used_esp_dtb, const char **cmdline_out)
{
    direct_calls++;
    strncpy(seen_direct_spec, s, sizeof(seen_direct_spec) - 1);
    if (mock_direct_ret != 0)
        return -1;
    /* As boot_direct_load_conf() */
    if (mock_direct_cmdline && !payload_chosen_fits(0) && !mock_skip_room_check)
        return -1;
    *k = &direct_kernel;
    if (mock_direct_esp_dtb) {
        *f = direct_dtb_blob;
        *used_esp_dtb = true;
    } else {
        *used_esp_dtb = false;
    }
    *cmdline_out = mock_direct_cmdline;
    return 0;
}

void boot_storage_log_checkpoint(const char *tag) { (void)tag; }
void boot_storage_clear_esp_log(void) {}
int chainload_load(const char *s, char **v, size_t *c, size_t cap)
{ (void)s; (void)v; (void)c; (void)cap; return -1; }
void cpufreq_init(void) {}
void cpufreq_payload_boost(bool on) { (void)on; }
void display_configure(const char *c) { (void)c; }
void display_configure_second(const char *c) { (void)c; }
bool display_set_afk_live(const char *v) { (void)v; return true; }
int display_shutdown(int m) { (void)m; return 0; }
enum fw_version firmware_os_components(void) { return V27_0; }
void kboot_set_initrd(void *start, size_t size) { initrd_clears += !start && !size; }
void kboot_request_hibernate_layout(bool on) { (void)on; }
void kboot_request_hibernate_resume_boot(bool on) { (void)on; }
void kboot_delete_chosen(const char *n) { (void)n; }
int kboot_set_chosen(const char *n, const char *v)
{
    int i = 0;
    while (i < chosen_used && strcmp(chosen_names[i], n))
        i++;
    if (i == MAX_CHOSEN_PARAMS) {
        chosen_failed++;
        return -1;
    }
    if (i == chosen_used)
        strncpy(chosen_names[chosen_used++], n, sizeof(chosen_names[0]) - 1);
    if (!strcmp(n, "bootargs"))
        strncpy(chosen_bootargs, v, sizeof(chosen_bootargs) - 1);
    return i;
}
size_t kboot_chosen_free(void) { return MAX_CHOSEN_PARAMS - chosen_used; }
void kboot_set_config_lost(void) {}
int kboot_prepare_dt(void *f) { prepared_fdt = f; return 0; }
int kboot_boot(struct kernel_header *k) { booted_kernel = k; return 0; }
void mitigations_configure(const char *c) { (void)c; }
int mitigations_perform(void) { return 0; }
bool nvme_set_sart_var(const char *v) { (void)v; return false; }
bool nvme_post_m4_passed_off(void) { return false; }
bool nvme_keep_for_kboot(bool keep)
{
    nvme_keep_running_for_linux = keep && mock_post_m4_live;
    return nvme_keep_running_for_linux;
}
bool nvme_init(void) { return true; }
bool nvme_shutdown(void) { nvme_shutdown_calls++; return true; }
int payload_profile_rank(const void *f, bool is_26_6_2) { (void)f; (void)is_26_6_2; return 1; }
int secboot_check_payloads(u8 *p, u8 **next) { *next = p; return 0; }
u8 *secboot_payload_next(u8 *p) { return p; }
enum secboot_verdict secboot_payload_verdict(const void *src, size_t len)
{ (void)src; (void)len; return SECBOOT_VERIFIED; }
void secboot_note_chosen(const char *l) { (void)l; }
void secboot_measure(const char *c, const void *d, size_t l, enum secboot_verdict v)
{
    (void)d; (void)l; (void)v;
    assert(measure_cnt < 8);
    strncpy(measure_comp[measure_cnt++], c, sizeof(measure_comp[0]) - 1);
}
int smp_start_secondaries(void) { return 0; }
bool smp_is_alive(int cpu) { (void)cpu; return false; }
int smp_call_sync0(int cpu, void (*fn)(void)) { (void)cpu; (void)fn; return 0; }
int smp_call_all_sync0(void *fn, int *errors) { (void)fn; (void)errors; return 0; }
const char *stage1_config_target(void) { return NULL; }
const char *stage1_config_esp_uuid(void) { return NULL; }

int fdt_check_header(const void *fdt) { (void)fdt; return 0; }
uint32_t fdt_totalsize(const void *fdt)
{
    const u8 *b = fdt;
    return ((u32)b[4] << 24) | ((u32)b[5] << 16) | ((u32)b[6] << 8) | (u32)b[7];
}
int fdt_node_check_compatible(const void *fdt, int off, const char *compat)
{ (void)fdt; (void)off; (void)compat; return 0; }
bool XzDecode(uint8_t *in, uint32_t *in_size, uint8_t *out, uint32_t *out_size)
{ (void)in; (void)in_size; (void)out; (void)out_size; return false; }
int tinf_gzip_uncompress(void *dest, unsigned int *destLen, const void *source, unsigned int *sourceLen)
{ (void)dest; (void)destLen; (void)source; (void)sourceLen; return -1; }

#include PAYLOAD_C_PATH

static void write_embedded_payload(const char *extra_vars)
{
    memset(_payload_start, 0, sizeof(_payload_start));
    u8 *p = _payload_start;
    /* Minimal FDT (64 bytes) */
    p[0] = 0xd0; p[1] = 0x0d; p[2] = 0xfe; p[3] = 0xed;
    p[7] = 64;
    p += 64;
    /* Config lines, plus an alignment var so the inline kernel starts 8-byte aligned for UBSan. */
    size_t vlen = strlen(extra_vars);
    memcpy(p, extra_vars, vlen);
    p += vlen;
    memcpy(p, "pad=", 4);
    p += 4;
    while (((uintptr_t)(p + 1) & 7) != 0)
        *p++ = 'x';
    *p++ = '\n';
    assert(((uintptr_t)p & 7) == 0);
    /* Embedded U-Boot kernel (last inline payload). */
    struct kernel_header hdr;
    memset(&hdr, 0, sizeof(hdr));
    hdr.image_size = 128;
    hdr.magic = 0x644d5241;
    memcpy(p, &hdr, sizeof(hdr));
}

#define DIRECT_LINE "direct_boot=11111111-2222-3333-4444-555555555555;/aurora/direct.conf\n"

/* A payload with count chosen lines of different names, then more. */
static void write_chosen_lines(int count, const char *more)
{
    static char lines[2048];
    size_t len = 0;
    for (int i = 0; i < count; i++)
        len += snprintf(lines + len, sizeof(lines) - len, "chosen.aurora,line%d=1\n", i);
    snprintf(lines + len, sizeof(lines) - len, "%s" DIRECT_LINE, more);
    write_embedded_payload(lines);
}

int main(int argc, char **argv)
{
    assert(argc == 2);
    const char *mode = argv[1];

    write_embedded_payload(
        "chosen.bootargs=payload-default-args\n"
        "direct_boot=11111111-2222-3333-4444-555555555555;/aurora/direct.conf\n");

    if (!strcmp(mode, "direct_embedded_dtb")) {
        mock_direct_ret = 0;
        mock_direct_esp_dtb = false;
        mock_direct_cmdline = "direct-cmdline-args";
        assert(payload_run() == 0);
        assert(direct_calls == 1);
        assert(!strcmp(seen_direct_spec,
                       "11111111-2222-3333-4444-555555555555;/aurora/direct.conf"));
        assert(booted_kernel == &direct_kernel);
        assert(prepared_fdt == _payload_start);
        assert(!strcmp(chosen_bootargs, "direct-cmdline-args"));
        assert(nvme_keep_running_for_linux && nvme_shutdown_calls == 0);
        /* Only embedded DTB is measured by payload.c; esp-kernel was measured by boot_storage.c */
        assert(measure_cnt == 1 && !strcmp(measure_comp[0], "dtb"));
    } else if (!strcmp(mode, "direct_esp_dtb")) {
        mock_direct_ret = 0;
        mock_direct_esp_dtb = true;
        mock_direct_cmdline = NULL;
        assert(payload_run() == 0);
        assert(booted_kernel == &direct_kernel);
        assert(prepared_fdt == direct_dtb_blob);
        assert(!strcmp(chosen_bootargs, "payload-default-args"));
        assert(measure_cnt == 0);
    } else if (!strcmp(mode, "fallback_post_m4")) {
        mock_direct_ret = -1;
        mock_post_m4_live = true;
        assert(payload_run() == 0);
        assert(direct_calls == 1);
        assert(booted_kernel != &direct_kernel && booted_kernel != NULL);
        assert(prepared_fdt == _payload_start);
        assert(!strcmp(chosen_bootargs, "payload-default-args"));
        assert(nvme_keep_running_for_linux && nvme_shutdown_calls == 0);
        assert(measure_cnt == 2 && !strcmp(measure_comp[0], "dtb") &&
               !strcmp(measure_comp[1], "kernel"));
    } else if (!strcmp(mode, "fallback_m1_m3")) {
        mock_direct_ret = -1;
        mock_post_m4_live = false;
        assert(payload_run() == 0);
        assert(direct_calls == 1);
        assert(booted_kernel != &direct_kernel && booted_kernel != NULL);
        assert(prepared_fdt == _payload_start);
        assert(!nvme_keep_running_for_linux && nvme_shutdown_calls == 1);
        assert(measure_cnt == 2);
    } else if (!strcmp(mode, "bootargs_no_room")) {
        /* 16 lines fill kboot's table: U-Boot starts with all of them, and nothing was lost. */
        write_chosen_lines(16, "");
        mock_direct_ret = 0;
        mock_direct_cmdline = "direct-cmdline-args";
        mock_post_m4_live = true;
        assert(payload_run() == 0);
        assert(direct_calls == 1);
        assert(booted_kernel != &direct_kernel && booted_kernel != NULL);
        assert(prepared_fdt == _payload_start);
        assert(chosen_used == 16 && !chosen_failed && !chosen_bootargs[0]);
        assert(measure_cnt == 2 && !strcmp(measure_comp[1], "kernel"));
    } else if (!strcmp(mode, "bootargs_last_slot")) {
        /* bootargs takes the last slot. A name given twice, and its own line, need no other. */
        write_chosen_lines(14, "chosen.aurora,line3=2\nchosen.bootargs=payload-default-args\n");
        mock_direct_ret = 0;
        mock_direct_cmdline = "direct-cmdline-args";
        assert(payload_run() == 0);
        assert(booted_kernel == &direct_kernel);
        assert(chosen_used == 15 && !chosen_failed);
        assert(!strcmp(chosen_bootargs, "direct-cmdline-args"));
    } else if (!strcmp(mode, "bootargs_with_tso")) {
        /* apple,tso is a 16th name beside 15 lines, and bootargs would be the 17th. */
        write_chosen_lines(15, "tso=1\n");
        mock_direct_ret = 0;
        mock_direct_cmdline = "direct-cmdline-args";
        mock_post_m4_live = true;
        assert(payload_run() == 0);
        assert(booted_kernel != &direct_kernel && booted_kernel != NULL);
        assert(chosen_used == 16 && !chosen_failed && !chosen_bootargs[0]);
    } else if (!strcmp(mode, "bootargs_fail_closed")) {
        /* Should setting them fail all the same, Linux does not start without them. */
        write_chosen_lines(16, "");
        mock_direct_ret = 0;
        mock_direct_cmdline = "direct-cmdline-args";
        mock_skip_room_check = true;
        assert(payload_run() == -1);
        assert(!booted_kernel && !prepared_fdt && chosen_failed == 1);
        assert(!measure_cnt && initrd_clears == 1 && nvme_shutdown_calls == 1);
    } else {
        return 2;
    }
    return 0;
}
"""


def _build_payload_direct_bin(tmp_path):
    inc_dir = tmp_path / "inc"
    for rel, content in STUB_HEADERS.items():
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

    (tmp_path / "build").mkdir()
    (tmp_path / "build" / "build_cfg.h").write_text("")
    (tmp_path / "build" / "build_tag.h").write_text('#define BUILD_TAG "host-test"\n')

    harness = tmp_path / "harness.c"
    harness.write_text(HARNESS_C)
    exe = tmp_path / "direct_boot_payload_test"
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
    return exe


def test_payload_direct_boot_and_fallback(tmp_path):
    exe = _build_payload_direct_bin(tmp_path)
    for mode in ("direct_embedded_dtb", "direct_esp_dtb", "fallback_post_m4", "fallback_m1_m3",
                 "bootargs_no_room", "bootargs_last_slot", "bootargs_with_tso",
                 "bootargs_fail_closed"):
        res = subprocess.run([str(exe), mode], capture_output=True, text=True, check=False)
        assert res.returncode == 0, f"{mode} failed ({res.returncode}):\n{res.stderr}"


def test_secboot_payload_next_ignores_unsigned_direct_boot():
    secboot = (ROOT / "src" / "secboot.c").read_text()
    block = secboot[secboot.index("static const char *const loader_lines[]"):]
    block = block[:block.index("};")]
    assert '"direct_boot="' not in block
    assert '"boot="' not in block


def test_stage1_excludes_direct_boot():
    payload = (ROOT / "src" / "payload.c").read_text()
    cfg = payload[payload.index("static const char *const config_names[]"):]
    cfg = cfg[:cfg.index("};")]
    assert '#ifndef STAGE1\n    "direct_boot=",\n#endif' in cfg


def test_kboot_chosen_free_counts_unused_entries():
    kboot = (ROOT / "src" / "kboot.c").read_text()
    body = kboot[kboot.index("size_t kboot_chosen_free(void)"):]
    body = body[:body.index("\n}\n")]
    # The same end-of-table test as kboot_set_chosen(), so the two agree on what fits.
    assert "used < MAX_CHOSEN_PARAMS && chosen_params[used][0]" in body
    assert "return MAX_CHOSEN_PARAMS - used;" in body


def test_boot_storage_direct_loader():
    """The loader itself (src/boot_storage.c, src/boot_spec.c) under ASan and UBSan."""
    subprocess.run(["sh", str(ROOT / "tests" / "run-direct-boot.sh")], check=True)


@pytest.mark.skipif(sys.platform == "darwin", reason="the crate's host tests link on Linux only")
def test_rust_direct_boot(tmp_path):
    """The ESP side (rust/src/chainload.rs): file limits and the direct-skip and direct-once
    markers, on a disk image."""
    env = {k: v for k, v in os.environ.items() if k not in ("RUSTFLAGS", "CARGO_ENCODED_RUSTFLAGS")}
    # As the Makefile does: the crate uses unstable features.
    env["RUSTC_BOOTSTRAP"] = "1"
    out = subprocess.run(["cargo", "test", "--locked", "--lib", "--features", "direct_boot",
                          "--manifest-path", str(ROOT / "rust" / "Cargo.toml"),
                          "--target-dir", str(tmp_path)],
                         env=env, stdout=subprocess.PIPE, text=True)
    assert out.returncode == 0, out.stdout
    assert "direct_once_is_spent_only_when_its_path_fits ... ok" in out.stdout
