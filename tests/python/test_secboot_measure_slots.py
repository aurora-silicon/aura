# SPDX-License-Identifier: MIT
"""End-to-end ASan/UBSan host tests for Stage 2 measurement slot reservation,
fail-closed enforcement export, and malformed/truncated marker handling.

Exercises real src/payload.c, real src/secboot.c, real kboot chosen storage
from src/kboot.c, real libfdt, real tinf, and U-Boot's apple_boot_enforced()
check over the resulting FDT.
"""

import gzip
from pathlib import Path
import re
import shutil
import struct
import subprocess
import sys

import pytest

from host_compiler import host_cc

ROOT = Path(__file__).resolve().parents[2]
VALID_SHA = "a" * 64
VALID_KID = "0123456789abcdef"


def _measure_line(n=0, stage="stage1", policy="enforce", comp="next-stage",
                  verdict="verified", kid=VALID_KID, secver=1, sha=VALID_SHA):
    return f"chosen.aurora,measure-{n}={stage};{policy};{comp};{verdict};{kid};{secver};{sha}\n".encode()


def _make_fdt(compat="apple,j313"):
    strings = b"compatible\x00"
    cval = compat.encode() + b"\x00"
    props = struct.pack(">III", 3, len(cval), 0) + cval
    while len(props) % 4:
        props += b"\x00"
    # Root node with empty /chosen subnode so dt_set_chosen works cleanly.
    chosen_name = b"chosen\x00"
    while len(chosen_name) % 4:
        chosen_name += b"\x00"
    struct_blk = (
        struct.pack(">II", 1, 0)
        + props
        + struct.pack(">I", 1) + chosen_name
        + struct.pack(">I", 2)
        + struct.pack(">II", 2, 9)
    )
    off_rsv = 40
    rsv = b"\x00" * 16
    off_struct = off_rsv + len(rsv)
    off_strings = off_struct + len(struct_blk)
    total = off_strings + len(strings)
    pad = (-total) & 7
    strings += b"\x00" * pad
    total += pad
    hdr = struct.pack(
        ">IIIIIIIIII", 0xd00dfeed, total, off_struct, off_strings, off_rsv,
        17, 16, 0, len(strings), len(struct_blk),
    )
    return hdr + rsv + struct_blk + strings


def _make_kernel_gz(image_size=0x200):
    buf = bytearray(image_size)
    struct.pack_into("<Q", buf, 16, image_size)
    buf[0x38:0x3c] = b"ARM\x64"
    return gzip.compress(bytes(buf), mtime=0)


def _function(source, signature):
    start = source.index(signature)
    end = source.index("\n}\n", start) + 3
    return source[start:end]


def _host_source(text):
    if sys.platform == "darwin":
        text = text.replace('section(".data.stage1_config")', 'section("__DATA,stage1_config")')
        text = text.replace(' __attribute__((section(".data")))', "")
        text = text.replace('__attribute__((section(".data")))', "")
    return text


STUB_HEADERS = {
    "types.h": r"""
#pragma once
#include <limits.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <sys/types.h>
typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef uint64_t u64;
typedef int8_t s8;
typedef int16_t s16;
typedef int32_t s32;
typedef int64_t s64;
#define UNUSED(x) ((void)(x))
""",
    "adt.h": r"""
#pragma once
#include "types.h"
extern void *adt;
struct adt_property { char name[32]; u32 size; u8 value[]; };
int adt_path_offset(const void *adt, const char *path);
const void *adt_getprop(const void *adt, int node, const char *name, u32 *len);
#define ADT_FOREACH_PROPERTY(adt, node, prop) \
    for (const struct adt_property *prop = NULL; prop; prop = NULL)
""",
    "assert.h": "#pragma once\n#include_next <assert.h>\n",
    "boot_options.h": "#pragma once\n",
    "boot_storage.h": r"""
#pragma once
#include "types.h"
struct kernel_header;
int boot_storage_load(const char *spec, struct kernel_header **kernel, void **fdt);
int boot_storage_load_direct(const char *spec, struct kernel_header **kernel, void **fdt,
                             bool *used_esp_dtb, const char **cmdline_out);
void boot_storage_log_checkpoint(const char *tag);
void boot_storage_clear_esp_log(void);
void boot_storage_log_payload_rejection(const char *uuid);
""",
    "bringup_t8152.h": r"""
#pragma once
void t8152_usb_reset_early(const void *fdt);
void t8152_usb_reset_early_wait(void);
""",
    "chainload.h": r"""
#pragma once
#include "types.h"
struct next_stage_s { void *entry; };
extern struct next_stage_s next_stage;
int chainload_load(const char *spec, char **vars, size_t *var_cnt, size_t cap);
""",
    "cpufreq.h": r"""
#pragma once
#include "types.h"
void cpufreq_init(void);
void cpufreq_payload_boost(bool on);
""",
    "display.h": r"""
#pragma once
#include "types.h"
#define DCP_HANDOFF 0
void display_configure(const char *cfg);
void display_configure_second(const char *cfg);
bool display_set_afk_live(const char *val);
int display_shutdown(int mode);
""",
    "firmware.h": r"""
#pragma once
enum fw_version { V26_6_2 = 1, V27_0 = 2 };
enum fw_version firmware_os_components(void);
""",
    "heapblock.h": r"""
#pragma once
#include "types.h"
void *heapblock_alloc_aligned(size_t size, size_t align);
""",
    "kboot.h": r"""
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
    "mitigations.h": r"""
#pragma once
void mitigations_configure(const char *cfg);
int mitigations_perform(void);
""",
    "nvme.h": r"""
#pragma once
#include "types.h"
extern bool nvme_keep_running_for_linux;
bool nvme_set_sart_var(const char *val);
bool nvme_post_m4_passed_off(void);
bool nvme_keep_for_kboot(bool keep);
bool nvme_init(void);
bool nvme_shutdown(void);
""",
    "payload_profile.h": r"""
#pragma once
#include "types.h"
int payload_profile_rank(const void *fdt, bool is_26_6_2);
int payload_profile_rank_fw(const void *fdt, bool is_26_6_2, bool is_27_0);
""",
    "smp.h": r"""
#pragma once
#include "types.h"
#define MAX_CPUS 4
extern int boot_cpu_idx;
int smp_start_secondaries(void);
bool smp_is_alive(int cpu);
int smp_call_sync0(int cpu, void (*fn)(void));
int smp_call_all_sync0(void *fn, int *errors);
""",
    "stage1_config.h": r"""
#pragma once
const char *stage1_config_target(void);
const char *stage1_config_esp_uuid(void);
""",
    "string.h": "#pragma once\n#include <ctype.h>\n#include <stdio.h>\n#include <stdlib.h>\n#include_next <string.h>\n",
    "utils.h": r"""
#pragma once
#include "types.h"
#include <stdio.h>
#include <stdlib.h>
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#define BIT(x) (1UL << (x))
#define min(a, b) ((a) < (b) ? (a) : (b))
#define T8152 0x8152
#define ACTLR_EL1 0
extern u8 _base[];
extern u8 _payload_start[];
extern int chip_id;
static inline u64 mrs(int reg) { UNUSED(reg); return 0; }
static inline void msr(int reg, u64 val) { UNUSED(reg); UNUSED(val); }
""",
    "minilzlib/minlzma.h": r"""
#pragma once
#include "types.h"
bool XzDecode(uint8_t *in, uint32_t *in_size, uint8_t *out, uint32_t *out_size);
""",
}


def _make_harness_c(kboot_src, has_measure_slots, export_returns_int):
    set_chosen = _function(kboot_src, "int kboot_set_chosen(const char *name, const char *value)\n{")
    del_chosen = _function(kboot_src, "void kboot_delete_chosen(const char *name)\n{")
    free_chosen = _function(kboot_src, "size_t kboot_chosen_free(void)\n{")

    measure_decls = ""
    measure_dt_loop = ""
    if has_measure_slots:
        measure_decls = (
            "#define MAX_CHOSEN_MEASURE_PARAMS 10\n"
            "static char *chosen_measure_params[MAX_CHOSEN_MEASURE_PARAMS][2];\n"
        )
        measure_dt_loop = r"""
    for (int i = 0; i < MAX_CHOSEN_MEASURE_PARAMS; i++) {
        if (!chosen_measure_params[i][0])
            break;
        const char *name = chosen_measure_params[i][0];
        const char *value = chosen_measure_params[i][1];
        if (fdt_setprop(prepared_dt, node, name, value, (int)strlen(value) + 1) < 0)
            return -1;
    }
"""

    export_call = (
        "if (secboot_export_fdt(prepared_dt)) return -1;"
        if export_returns_int
        else "secboot_export_fdt(prepared_dt);"
    )

    return r"""
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "payload.h"
#include "secboot.h"
#include "kboot.h"
#include "chainload.h"
#include "firmware.h"
#include "libfdt/libfdt.h"
#include "minilzlib/minlzma.h"
#include "tinf/tinf.h"

void *adt = (void *)1;
u8 _base[64];
u8 _payload_start[64];
int chip_id = 0;
int boot_cpu_idx = 0;
bool nvme_keep_running_for_linux = false;
struct next_stage_s next_stage = {0};
extern u64 relocated_from;

static u8 aligned_heap[4 << 20] __attribute__((aligned(2 << 20)));
static size_t heap_off;

void *heapblock_alloc_aligned(size_t size, size_t align)
{
    size_t pos = (heap_off + align - 1) & ~(align - 1);
    assert(pos + size <= sizeof(aligned_heap));
    heap_off = pos + size;
    return aligned_heap + pos;
}

int adt_path_offset(const void *a, const char *path) { (void)a; (void)path; return -1; }
const void *adt_getprop(const void *a, int node, const char *name, u32 *len)
{
    (void)a; (void)node;
    if (!strcmp(name, "target-type")) {
        if (len)
            *len = 5;
        return "J313";
    }
    return NULL;
}

int boot_storage_load(const char *s, struct kernel_header **k, void **f)
{ (void)s; (void)k; (void)f; return -1; }
int boot_storage_load_direct(const char *s, struct kernel_header **k, void **f,
                             bool *u, const char **c)
{ (void)s; (void)k; (void)f; (void)u; (void)c; return -1; }
void boot_storage_log_checkpoint(const char *t) { (void)t; }
void boot_storage_clear_esp_log(void) {}
void boot_storage_log_payload_rejection(const char *u) { (void)u; }
int chainload_load(const char *s, char **v, size_t *c, size_t cap)
{ (void)s; (void)v; (void)c; (void)cap; return -1; }
void cpufreq_init(void) {}
void cpufreq_payload_boost(bool on) { (void)on; }
void display_configure(const char *c) { (void)c; }
void display_configure_second(const char *c) { (void)c; }
bool display_set_afk_live(const char *v) { (void)v; return true; }
int display_shutdown(int m) { (void)m; return 0; }
enum fw_version firmware_os_components(void) { return V26_6_2; }
void kboot_set_initrd(void *s, size_t sz) { (void)s; (void)sz; }
void kboot_request_hibernate_layout(bool on) { (void)on; }
void kboot_request_hibernate_resume_boot(bool on) { (void)on; }
void mitigations_configure(const char *c) { (void)c; }
int mitigations_perform(void) { return 0; }
bool nvme_set_sart_var(const char *v) { (void)v; return false; }
bool nvme_post_m4_passed_off(void) { return false; }
bool nvme_keep_for_kboot(bool k) { (void)k; return false; }
bool nvme_init(void) { return true; }
bool nvme_shutdown(void) { return true; }
int payload_profile_rank(const void *f, bool a) { (void)f; (void)a; return 1; }
int payload_profile_rank_fw(const void *f, bool a, bool b) { (void)f; (void)a; (void)b; return 1; }
int smp_start_secondaries(void) { return 0; }
bool smp_is_alive(int c) { (void)c; return false; }
int smp_call_sync0(int c, void (*fn)(void)) { (void)c; (void)fn; return 0; }
int smp_call_all_sync0(void *fn, int *e) { (void)fn; (void)e; return 0; }
const char *stage1_config_target(void) { return NULL; }
const char *stage1_config_esp_uuid(void) { return NULL; }
void t8152_usb_reset_early(const void *f) { (void)f; }
void t8152_usb_reset_early_wait(void) {}
bool XzDecode(uint8_t *i, uint32_t *is, uint8_t *o, uint32_t *os)
{ (void)i; (void)is; (void)o; (void)os; return false; }

extern void sha256(const void *data, size_t len, u8 out[32]);
void aura_sha256(const void *data, size_t size, u8 digest[32]) { sha256(data, size, digest); }
u32 aura_secboot_verify(const u8 *body, size_t body_len, const u8 *covered, size_t covered_len,
                        const u8 *pubkey, u32 min_secver, u32 form, u8 *digest,
                        u32 *secver, u8 *key_id)
{
    (void)body; (void)body_len; (void)pubkey; (void)min_secver; (void)form;
    aura_sha256(covered, covered_len, digest);
    *secver = 1;
    memset(key_id, 0x11, 8);
    return 0;
}

#ifdef ESP_STAGE2
static int sep_failed_cnt;
void sep_csr_record_failed(void) { sep_failed_cnt++; }
u32 sep_csr_event_type_for_component(const char *c) { (void)c; return 0; }
int sep_csr_record(u32 t, u32 v, const char *n, const void *d, size_t l)
{ (void)t; (void)v; (void)n; (void)d; (void)l; return 0; }
#endif

/* Fault-injectable calloc for kboot_set_chosen(). */
static int fail_measure_calloc;
static bool in_measure_set;
static void *test_calloc(size_t n, size_t sz)
{
    if (in_measure_set && fail_measure_calloc) {
        fail_measure_calloc = 0;
        return NULL;
    }
    return calloc(n, sz);
}

#define MAX_CHOSEN_PARAMS 16
static char *chosen_params[MAX_CHOSEN_PARAMS][2];
static bool chosen_is_default[MAX_CHOSEN_PARAMS];
static bool chosen_lost;
""" + measure_decls + r"""
void kboot_set_config_lost(void) { chosen_lost = true; }

#define calloc test_calloc
static int real_kboot_set_chosen(const char *name, const char *value);
""" + set_chosen.replace("int kboot_set_chosen(", "static int real_kboot_set_chosen(") + r"""
#undef calloc

int kboot_set_chosen(const char *name, const char *value)
{
    in_measure_set = (name && !strncmp(name, "aurora,measure-", 15));
    int rc = real_kboot_set_chosen(name, value);
    in_measure_set = false;
    return rc;
}
""" + del_chosen + "\n" + free_chosen + r"""

static u8 prepared_dt[32768];
static size_t prepared_dt_cap = sizeof(prepared_dt);
static bool drop_chosen_node;
static bool boot_called;

int kboot_prepare_dt(void *fdt)
{
    if (fdt_open_into(fdt, prepared_dt, (int)prepared_dt_cap) < 0)
        return -1;
    int node = fdt_path_offset(prepared_dt, "/chosen");
    if (drop_chosen_node && node >= 0) {
        fdt_del_node(prepared_dt, node);
        node = -1;
    }
    if (!drop_chosen_node) {
        if (node < 0)
            return -1;
        for (int i = 0; i < MAX_CHOSEN_PARAMS; i++) {
            if (!chosen_params[i][0])
                break;
            const char *name = chosen_params[i][0];
            const char *value = chosen_params[i][1];
            if (fdt_setprop(prepared_dt, node, name, value, (int)strlen(value) + 1) < 0)
                return -1;
        }
""" + measure_dt_loop + r"""
    }
    """ + export_call + r"""
    return 0;
}

int kboot_boot(struct kernel_header *k)
{
    (void)k;
    boot_called = true;
    return 0;
}

/* Exact U-Boot arch/arm/mach-apple/board.c apple_boot_enforced() logic. */
static bool uboot_apple_boot_enforced(const void *fdt)
{
    int node = fdt_path_offset(fdt, "/chosen/aurora,boot-security");
    if (node < 0)
        return false;
    int len = 0;
    const char *val = fdt_getprop(fdt, node, "policy", &len);
    if (val && len > 0 && val[len - 1] == '\0' && !strcmp(val, "enforce"))
        return true;
    val = fdt_getprop(fdt, node, "state", &len);
    if (val && len > 0 && val[len - 1] == '\0' && !strcmp(val, "verified"))
        return true;
    int sub = 0;
    fdt_for_each_subnode(sub, fdt, node) {
        val = fdt_getprop(fdt, sub, "policy", &len);
        if (val && len > 0 && val[len - 1] == '\0' && !strcmp(val, "enforce"))
            return true;
    }
    return false;
}

int main(int argc, char **argv)
{
    if (argc == 3 && !strcmp(argv[1], "note-only")) {
        secboot_note_chosen(argv[2]);
        printf("refuses=%d\n", secboot_refuses_unverified() ? 1 : 0);
        return 0;
    }
    assert(argc >= 2);
    bool exact_alloc = false;
    for (int i = 2; i < argc; i++) {
        if (!strcmp(argv[i], "--fail-measure-calloc"))
            fail_measure_calloc = 1;
        else if (!strncmp(argv[i], "--dt-cap=", 9))
            prepared_dt_cap = (size_t)strtoul(argv[i] + 9, NULL, 10);
        else if (!strcmp(argv[i], "--drop-chosen"))
            drop_chosen_node = true;
        else if (!strcmp(argv[i], "--exact-alloc"))
            exact_alloc = true;
    }

    FILE *f = fopen(argv[1], "rb");
    assert(f);
    assert(fseek(f, 0, SEEK_END) == 0);
    long sz = ftell(f);
    assert(sz >= 0);
    rewind(f);

    /*
     * Exact-sized heap allocation under --exact-alloc proves the tail scan never
     * reads past the 4th NUL / sentinel / cap. Normal runs include 64 zero bytes
     * (mirroring chainload_image()'s 16 KiB-aligned zeroed tail) for load_one_payload's
     * pre-existing p + 0x38 kernel magic probe at the end sentinel.
     */
    size_t alloc_sz = exact_alloc ? (size_t)sz : (size_t)sz + 64;
    u8 *buf = calloc(1, alloc_sz ? alloc_sz : 1);
    assert(buf);
    if (sz > 0)
        assert(fread(buf, 1, (size_t)sz, f) == (size_t)sz);
    fclose(f);

    relocated_from = (u64)(uintptr_t)buf - (u64)(_payload_start - _base);
    int rc = payload_run();

    int enforced = 0;
    int meas_count = 0;
    int leftover_m0 = 0;
    const char *policy = "none";
    if (fdt_check_header(prepared_dt) == 0) {
        enforced = uboot_apple_boot_enforced(prepared_dt) ? 1 : 0;
        int chosen = fdt_path_offset(prepared_dt, "/chosen");
        if (chosen >= 0 && fdt_getprop(prepared_dt, chosen, "aurora,measure-0", NULL))
            leftover_m0 = 1;
        int bs = fdt_path_offset(prepared_dt, "/chosen/aurora,boot-security");
        if (bs >= 0) {
            const char *p = fdt_getprop(prepared_dt, bs, "policy", NULL);
            if (p)
                policy = p;
            int sub = 0;
            fdt_for_each_subnode(sub, prepared_dt, bs)
                meas_count++;
        }
    }

    printf("rc=%d boot=%d refuses=%d uboot_enforced=%d policy=%s meas=%d chosen_lost=%d leftover_m0=%d\n",
           rc, boot_called ? 1 : 0, secboot_refuses_unverified() ? 1 : 0, enforced, policy,
           meas_count, chosen_lost ? 1 : 0, leftover_m0);

    free(buf);
    return 0;
}
"""


def _build_runner(build_root, name, defines):
    src = build_root / name / "src"
    stubs = build_root / name / "stubs"
    src.mkdir(parents=True)
    (stubs / "minilzlib").mkdir(parents=True)
    (src.parent / "build").mkdir()

    for fname in ("secboot.h", "sep_csr.h", "payload.h"):
        shutil.copy(ROOT / "src" / fname, src / fname)
    (src / "secboot.c").write_text(_host_source((ROOT / "src/secboot.c").read_text()))
    (src / "payload.c").write_text(_host_source((ROOT / "src/payload.c").read_text()))
    for rel, text in STUB_HEADERS.items():
        (stubs / rel).write_text(text)

    (src.parent / "build/build_cfg.h").write_text("".join(f"#define {d} 1\n" for d in defines))
    (src.parent / "build/build_tag.h").write_text('#define BUILD_TAG "host-s2"\n')
    pub = ROOT / "data/secboot/test-ed25519.pub"
    made = subprocess.run(
        ["python3", "-I", str(ROOT / "tools/secboot_sign.py"), "c-header", str(pub),
         "--test-pub", str(pub)],
        capture_output=True, text=True, check=True,
    )
    (src.parent / "build/secboot_key.h").write_text(made.stdout)

    kboot_src = (ROOT / "src/kboot.c").read_text()
    secboot_h = (ROOT / "src/secboot.h").read_text()
    has_measure_slots = "MAX_CHOSEN_MEASURE_PARAMS" in kboot_src
    export_returns_int = "int secboot_export_fdt(" in secboot_h
    (src / "harness.c").write_text(_make_harness_c(kboot_src, has_measure_slots, export_returns_int))

    binary = src.parent / name
    sources = [
        str(src / "payload.c"),
        str(src / "secboot.c"),
        str(ROOT / "src/sha256.c"),
        str(ROOT / "src/tinf/tinfgzip.c"),
        str(ROOT / "src/tinf/tinflate.c"),
        str(ROOT / "src/tinf/crc32.c"),
        str(ROOT / "src/libfdt/fdt.c"),
        str(ROOT / "src/libfdt/fdt_ro.c"),
        str(ROOT / "src/libfdt/fdt_rw.c"),
        str(ROOT / "src/libfdt/fdt_wip.c"),
        str(ROOT / "src/libfdt/fdt_sw.c"),
        str(src / "harness.c"),
    ]
    cmd = host_cc() + [
        "-std=gnu11",
        "-O1",
        "-g",
        "-fno-omit-frame-pointer",
        "-fsanitize=address,undefined",
        "-fno-sanitize-recover=all",
        "-w",
        "-I", str(src),
        "-I", str(stubs),
        "-I", str(ROOT / "src"),
        *sources,
        "-o", str(binary),
    ]
    subprocess.run(cmd, check=True)
    return binary


def _parse_kv(stdout):
    out = {}
    for line in stdout.splitlines():
        if line.startswith("rc=") or line.startswith("refuses="):
            for tok in line.split():
                k, v = tok.split("=", 1)
                out[k] = v
    return out


@pytest.fixture(scope="module")
def runners(tmp_path_factory):
    root = tmp_path_factory.mktemp("secboot_measure_slots")
    return {
        "esp_off": _build_runner(root, "esp_off", ["CHAINLOADING", "ESP_STAGE2"]),
        "esp_audit": _build_runner(root, "esp_audit", ["CHAINLOADING", "ESP_STAGE2", "SECBOOT_AUDIT"]),
        "esp_enforce": _build_runner(root, "esp_enforce", ["CHAINLOADING", "ESP_STAGE2", "SECBOOT_ENFORCE"]),
        "plain_off": _build_runner(root, "plain_off", ["CHAINLOADING"]),
        "standalone_off": _build_runner(root, "standalone_off", []),
    }


def _run_payload(runner, tmp_path, name, tail_bytes, extra_args=(), end=b"\x00\x00\x00\x00"):
    blob = _make_fdt() + _make_kernel_gz() + tail_bytes + end
    path = tmp_path / name
    path.write_bytes(blob)
    r = subprocess.run([str(runner), str(path), *extra_args], capture_output=True, text=True)
    assert r.returncode == 0, f"binary crashed ({r.returncode}):\n{r.stdout}\n{r.stderr}"
    kv = _parse_kv(r.stdout)
    assert kv, f"missing result line:\n{r.stdout}\n{r.stderr}"
    return kv


def test_kboot_prepare_dt_checks_secboot_export_fdt():
    assert "int secboot_export_fdt(void *dt);" in (ROOT / "src/secboot.h").read_text()
    kboot = (ROOT / "src/kboot.c").read_text()
    body = _function(kboot, "int kboot_prepare_dt(void *fdt)\n{")
    assert re.search(r"if\s*\(\s*secboot_export_fdt\(dt\)\s*\)\s*\n\s*return\s+-1;", body)


@pytest.mark.parametrize("flavour", ["esp_off", "esp_audit", "plain_off"])
@pytest.mark.parametrize("owner_count", [15, 16, 18])
def test_measure_survives_chosen_slot_pressure_and_trial(runners, tmp_path, flavour, owner_count):
    lines = b"".join(f"chosen.aurora,opt-{i}=1\n".encode() for i in range(owner_count))
    lines += b"chosen.aurora,trial=1\n"
    lines += _measure_line(0, policy="enforce")
    kv = _run_payload(runners[flavour], tmp_path, f"slot_{flavour}_{owner_count}.bin", lines)
    assert kv["rc"] == "0"
    assert kv["boot"] == "1"
    assert kv["refuses"] == "1"
    assert kv["uboot_enforced"] == "1"
    assert kv["leftover_m0"] == "0"
    # Stage 2 must not fabricate its own policy property when built off/audit.
    assert kv["policy"] == ("audit" if flavour == "esp_audit" else "off")


def test_all_ten_reserved_measure_slots_fit_with_full_owner_chosen(runners, tmp_path):
    lines = b"".join(f"chosen.aurora,opt-{i}=1\n".encode() for i in range(17))
    for i in range(10):
        pol = "enforce" if i == 9 else "audit"
        lines += _measure_line(i, policy=pol)
    kv = _run_payload(runners["esp_off"], tmp_path, "ten_measures.bin", lines)
    assert kv["rc"] == "0"
    assert kv["boot"] == "1"
    assert kv["refuses"] == "1"
    assert kv["uboot_enforced"] == "1"
    # 10 previous measurements + dtb + kernel = 12
    assert int(kv["meas"]) == 12


def test_eleventh_enforcing_measure_overflow_fails_closed(runners, tmp_path):
    lines = b"".join(_measure_line(i, policy="audit") for i in range(10))
    lines += _measure_line(10, policy="enforce")
    kv = _run_payload(runners["esp_off"], tmp_path, "eleven_measures.bin", lines)
    assert kv["refuses"] == "1"
    assert kv["rc"] == "-1"
    assert kv["boot"] == "0"


def test_policy_monotonicity_audit_never_loosens_enforce(runners, tmp_path):
    # Distinct slots: enforce then audit -> U-Boot still enforces.
    lines = _measure_line(0, policy="enforce") + _measure_line(1, policy="audit")
    kv = _run_payload(runners["esp_off"], tmp_path, "enf_then_aud_distinct.bin", lines)
    assert kv["rc"] == "0" and kv["boot"] == "1"
    assert kv["refuses"] == "1" and kv["uboot_enforced"] == "1"

    # Distinct slots: audit then enforce -> U-Boot enforces.
    lines = _measure_line(0, policy="audit") + _measure_line(1, policy="enforce")
    kv = _run_payload(runners["esp_off"], tmp_path, "aud_then_enf_distinct.bin", lines)
    assert kv["rc"] == "0" and kv["boot"] == "1"
    assert kv["refuses"] == "1" and kv["uboot_enforced"] == "1"

    # Same slot: audit then enforce -> overwrites with enforce, boots enforcing.
    lines = _measure_line(0, policy="audit") + _measure_line(0, policy="enforce")
    kv = _run_payload(runners["esp_off"], tmp_path, "aud_then_enf_same.bin", lines)
    assert kv["rc"] == "0" and kv["boot"] == "1"
    assert kv["refuses"] == "1" and kv["uboot_enforced"] == "1"

    # Same slot: enforce then audit -> latch stays enforce, exported entry is audit -> fail closed.
    lines = _measure_line(0, policy="enforce") + _measure_line(0, policy="audit")
    kv = _run_payload(runners["esp_off"], tmp_path, "enf_then_aud_same.bin", lines)
    assert kv["refuses"] == "1"
    assert kv["rc"] == "-1"
    assert kv["boot"] == "0"

    # Duplicate identical enforce -> uses 1 slot, boots enforcing.
    lines = _measure_line(0, policy="enforce") + _measure_line(0, policy="enforce")
    kv = _run_payload(runners["esp_off"], tmp_path, "dup_enf.bin", lines)
    assert kv["rc"] == "0" and kv["boot"] == "1"
    assert kv["refuses"] == "1" and kv["uboot_enforced"] == "1"


@pytest.mark.parametrize("flavour", ["esp_off", "esp_audit", "plain_off"])
@pytest.mark.parametrize("case,tail", [
    ("swallowed_newline", b"junk_without_equals\n" + _measure_line(0, policy="enforce")),
    ("glued_on_bootargs", b"chosen.bootargs=quiet" + _measure_line(0, policy="enforce")),
    ("glued_on_mitigations", b"mitigations=auto" + _measure_line(0, policy="enforce")),
    ("overlong_name", b"a" * 80 + b"=1\n" + _measure_line(0, policy="enforce")),
    ("overlong_value", b"chosen.bootargs=" + b"x" * 1100 + b"\n" + _measure_line(0, policy="enforce")),
    ("unterminated_overlong_value", b"chosen.bootargs=" + b"x" * 1100 + _measure_line(0, policy="enforce")),
    ("second_unterminated_overlong",
     b"chosen.bootargs=" + b"x" * 1100 + b"\n"
     + b"chosen.bootargs=" + b"y" * 1100 + _measure_line(0, policy="enforce")),
    ("unterminated_overlong_name", b"chosen." + b"a" * 80 + b"=1" + _measure_line(0, policy="enforce")),
    ("config_nul_before_marker", b"chosen.bootargs=foo\x00" + _measure_line(0, policy="enforce")),
    ("overlong_measure_line", _measure_line(0, policy="enforce").rstrip(b"\n") + b";" + b"x" * 1100 + b"\n"),
    ("single_nul_before_marker", b"badline\x00" + _measure_line(0, policy="enforce")),
    ("cutoff_no_newline_full", _measure_line(0, policy="enforce").rstrip(b"\n")),
    ("cutoff_after_enforce", b"chosen.aurora,measure-0=stage1;enforce"),
    ("cutoff_after_semicolon", b"chosen.aurora,measure-0=stage1;enforce;next-stage"),
    ("malformed_measure_value", b"chosen.aurora,measure-0=stage1;enforce;bad-fields\n"),
])
def test_malformed_or_cutoff_enforcing_marker_fails_closed(runners, tmp_path, flavour, case, tail):
    kv = _run_payload(runners[flavour], tmp_path, f"bad_{flavour}_{case}.bin", tail)
    assert kv["refuses"] == "1", f"{flavour}/{case} failed to latch chain_enforces: {kv}"
    if kv["rc"] == "-1":
        assert kv["boot"] == "0"
    else:
        assert kv["rc"] == "0" and kv["boot"] == "1" and kv["uboot_enforced"] == "1", (
            f"{flavour}/{case} booted without exported enforcement: {kv}"
        )


def test_binary_payload_after_config_lost_not_scanned_for_markers(runners, tmp_path):
    # Even when config_lost is already set and payload size <= 64 KiB, FDT and gzip payloads
    # whose raw bytes contain a marker string must never be scanned as skipped config lines.
    decoy_fdt = _make_fdt("apple,other;chosen.aurora,measure-0=stage1;enforce")
    decoy_gz = gzip.compress(decoy_fdt, compresslevel=0, mtime=0)
    assert b"chosen.aurora,measure-0=stage1;enforce" in decoy_fdt
    assert b"chosen.aurora,measure-0=stage1;enforce" in decoy_gz
    tail = b"aura.config-lost=1\n" + decoy_fdt + decoy_gz
    kv = _run_payload(runners["esp_off"], tmp_path, "decoy_binary_after_lost.bin", tail)
    assert kv["rc"] == "0" and kv["boot"] == "1"
    assert kv["refuses"] == "0" and kv["uboot_enforced"] == "0"
    assert kv["chosen_lost"] == "1"


def test_secboot_note_chosen_is_line_bounded(runners):
    r = subprocess.run(
        [str(runners["esp_off"]), "note-only", "chosen.aurora,measure-0=stage1;audit\nfoo=x;enforce;"],
        capture_output=True, text=True, check=True,
    )
    assert _parse_kv(r.stdout)["refuses"] == "0"

    r2 = subprocess.run(
        [str(runners["esp_off"]), "note-only", "chosen.aurora,measure-0=stage1;enforce"],
        capture_output=True, text=True, check=True,
    )
    assert _parse_kv(r2.stdout)["refuses"] == "1"


def test_kboot_set_chosen_allocation_failure_fails_closed_when_enforcing(runners, tmp_path):
    tail = _measure_line(0, policy="enforce")
    kv = _run_payload(runners["esp_off"], tmp_path, "oom_enforce.bin", tail,
                      extra_args=("--fail-measure-calloc",))
    assert kv["refuses"] == "1"
    assert kv["rc"] == "-1"
    assert kv["boot"] == "0"

    # Non-enforcing audit marker still boots cleanly on allocation failure.
    tail_aud = _measure_line(0, policy="audit")
    kv_aud = _run_payload(runners["esp_off"], tmp_path, "oom_audit.bin", tail_aud,
                          extra_args=("--fail-measure-calloc",))
    assert kv_aud["refuses"] == "0"
    assert kv_aud["rc"] == "0"
    assert kv_aud["boot"] == "1"
    assert kv_aud["uboot_enforced"] == "0"


def test_fdt_export_failure_fails_closed_when_enforcing(runners, tmp_path):
    # Tiny FDT buffer (384 B): enough for /chosen + dt_set_chosen, too small for boot-security.
    tail = _measure_line(0, policy="enforce")
    kv = _run_payload(runners["esp_off"], tmp_path, "tiny_fdt_chain.bin", tail,
                      extra_args=("--dt-cap=384",))
    assert kv["refuses"] == "1"
    assert kv["rc"] == "-1"
    assert kv["boot"] == "0"

    # Missing /chosen when enforcing -> fails closed.
    kv_noc = _run_payload(runners["esp_off"], tmp_path, "no_chosen_chain.bin", tail,
                          extra_args=("--drop-chosen",))
    assert kv_noc["refuses"] == "1"
    assert kv_noc["rc"] == "-1"
    assert kv_noc["boot"] == "0"

    # Stage 2 itself enforcing: FDT overflow must also fail closed.
    kv_self = _run_payload(runners["esp_enforce"], tmp_path, "tiny_fdt_self.bin", b"",
                           extra_args=("--dt-cap=384",))
    assert kv_self["refuses"] == "1"
    assert kv_self["rc"] == "-1"
    assert kv_self["boot"] == "0"


def test_non_enforcing_boots_remain_unchanged(runners, tmp_path):
    # Full 16 owner chosen slots + overflow + audit marker -> boots non-enforcing across
    # ESP_STAGE2 off/audit, plain CHAINLOADING off, and standalone (no CHAINLOADING, no SECBOOT).
    for flavour in ("esp_off", "esp_audit", "plain_off", "standalone_off"):
        lines = b"".join(f"chosen.aurora,opt-{i}=1\n".encode() for i in range(18))
        lines += _measure_line(0, policy="audit")
        kv = _run_payload(runners[flavour], tmp_path, f"non_enf_full_{flavour}.bin", lines)
        assert kv["rc"] == "0" and kv["boot"] == "1"
        assert kv["refuses"] == "0" and kv["uboot_enforced"] == "0"
        assert kv["chosen_lost"] == "1"

        # Malformed line + audit marker -> boots non-enforcing with config_lost.
        bad_aud = b"junk_without_equals\n" + _measure_line(0, policy="audit")
        kv2 = _run_payload(runners[flavour], tmp_path, f"non_enf_bad_{flavour}.bin", bad_aud)
        assert kv2["rc"] == "0" and kv2["boot"] == "1"
        assert kv2["refuses"] == "0" and kv2["uboot_enforced"] == "0"
        assert kv2["chosen_lost"] == "1"

    # Normal enforcing chain with few chosen lines boots enforcing unchanged.
    normal = b"chosen.bootargs=quiet\n" + _measure_line(0, policy="enforce")
    kv3 = _run_payload(runners["esp_off"], tmp_path, "normal_enf.bin", normal)
    assert kv3["rc"] == "0" and kv3["boot"] == "1"
    assert kv3["refuses"] == "1" and kv3["uboot_enforced"] == "1"
    assert kv3["chosen_lost"] == "0"


@pytest.mark.parametrize("name,end", [
    ("four_zeros", b"\x00\x00\x00\x00"),
    ("prelink_xml", b"<?xml "),
    ("img4_sepfw", b"\x30\x83\x00\x10\x00\x16\x04IMG4"),
])
def test_tail_scan_bounds_exact_heap_sentinels(runners, tmp_path, name, end):
    # Exact malloc(size) with ONLY the sentinel at the end: 1 byte OOB fails under ASan.
    tail = b"bad_overlong_" + b"x" * 90 + b"=1\nchosen.aurora,measure-0=stage1;enforce"
    kv = _run_payload(runners["esp_off"], tmp_path, f"bound_{name}.bin", tail,
                      extra_args=("--exact-alloc",), end=end)
    assert kv["refuses"] == "1"
    assert kv["rc"] == "-1"
    assert kv["boot"] == "0"


def test_tail_scan_stops_at_64k_cap_without_oob(runners, tmp_path):
    # Exact 64 KiB of non-zero junk with no sentinel at all: must not read byte 65536 (ASan).
    tail = b"bad_no_eq_" + b"Z" * (65536 - 10)
    kv = _run_payload(runners["esp_off"], tmp_path, "bound_64k.bin", tail,
                      extra_args=("--exact-alloc",), end=b"")
    assert kv["rc"] == "0"
    assert kv["boot"] == "1"
    assert kv["refuses"] == "0"
    assert kv["chosen_lost"] == "1"
