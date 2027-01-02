# SPDX-License-Identifier: MIT
"""Differential tests between the Stage 2 checks in tools/secboot_sign.py and src/payload.c.

Feeds the same payload streams and config lines to both the Python validator used by
tools/compose_stage2.py and tools/secboot_sign.py and a host ASan/UBSan harness compiled
from real src/payload.c (CHAINLOADING=1 ESP_STAGE2=1), so the signer and Stage 2 parser
cannot drift.
"""

import gzip
import importlib.util
import lzma
import shutil
import struct
import subprocess
import sys
from pathlib import Path

import pytest

from host_compiler import host_cc

ROOT = Path(__file__).resolve().parents[2]
KEY = ROOT / "data/secboot/test-ed25519.key"
PUB = ROOT / "data/secboot/test-ed25519.pub"
TOOL_SIGN = [sys.executable, "-I", str(ROOT / "tools/secboot_sign.py")]

STAGE1_FORWARDED = (
    b"chosen.aurora,aura-stage1-version=1.0.0-s1\n"
    b"chosen.aurora,efi-system-partition=12345678-1234-1234-1234-123456789abc\n"
    b"chosen.aurora,stage1-flavour=secure\n"
    b"chosen.aurora,stage1-log=0x900000000\n"
    b"chosen.aurora,trial=aurora/boot.bin.next\n"
)
STAGE1_ENFORCE = (
    b"chosen.aurora,measure-0=stage1;enforce;next-stage;verified;1111111111111111;1;"
    + b"a" * 64 + b"\n"
)


def _valid_dtb():
    tree = struct.pack(">I", 1) + bytes(4) + struct.pack(">II", 2, 9)
    return (
        struct.pack(">10I", 0xD00DFEED, 56 + len(tree), 56, 56 + len(tree),
                    40, 17, 16, 0, 0, len(tree))
        + bytes(16)
        + tree
    )


def _valid_uboot_gz():
    raw = bytearray(0x200)
    struct.pack_into("<Q", raw, 16, len(raw))
    raw[0x38:0x3C] = b"ARM\x64"
    return gzip.compress(bytes(raw), compresslevel=9, mtime=0)


def _valid_uboot_xz():
    raw = bytearray(0x200)
    struct.pack_into("<Q", raw, 16, len(raw))
    raw[0x38:0x3C] = b"ARM\x64"
    return lzma.compress(bytes(raw), format=lzma.FORMAT_XZ)


def _aura_stage2_head(footprint=0x20000):
    head = bytearray(footprint)
    head[0x808:0x810] = b"AURALOAD"
    struct.pack_into("<IIQ", head, 0x810, 1, 1, footprint)
    fmt = b"chosen.aurora,measure-%d=%s;%s;%s;%s;%s;%u;%s\0"
    head[0x9000:0x9000 + len(fmt)] = fmt
    head[-8:] = b"STACKBOT"
    return bytes(head)


def _host_source(src):
    if sys.platform == "darwin":
        src = src.replace('section(".data.stage1_config")', 'section("__DATA,stage1_config")')
    return src.replace(' __attribute__((section(".data")))', "")


STUB_HEADERS = {
    "adt.h": r"""
#pragma once
#include "types.h"
extern void *adt;
struct adt_property { char name[32]; u32 size; u8 value[]; };
int adt_path_offset(const void *adt, const char *path);
const void *adt_getprop(const void *adt, int offset, const char *name, u32 *lenp);
#define ADT_FOREACH_PROPERTY(adt, node, prop) \
    for (const struct adt_property *prop = NULL; prop; prop = NULL)
""",
    "assert.h": "#include_next <assert.h>\n",
    "boot_options.h": """
#ifndef __BOOT_OPTIONS_H__
#define __BOOT_OPTIONS_H__
#include "types.h"
static inline bool aura_trial_enabled(void) { return false; }
#endif
""",
    "boot_storage.h": """
#ifndef __BOOT_STORAGE_H__
#define __BOOT_STORAGE_H__
#include "types.h"
struct kernel_header;
int boot_storage_load(const char *s, struct kernel_header **k, void **f);
int boot_storage_load_direct(const char *s, struct kernel_header **k, void **f,
                             bool *u, const char **c);
void boot_storage_log_checkpoint(const char *t);
void boot_storage_clear_esp_log(void);
void boot_storage_log_payload_rejection(const char *u);
#endif
""",
    "bringup_t8152.h": """
#ifndef __BRINGUP_T8152_H__
#define __BRINGUP_T8152_H__
void t8152_usb_reset_early(const void *fdt);
void t8152_usb_reset_early_wait(void);
#endif
""",
    "chainload.h": """
#ifndef __CHAINLOAD_H__
#define __CHAINLOAD_H__
#include "types.h"
int chainload_load(const char *spec, char **vars, size_t *var_cnt, size_t var_capacity);
#endif
""",
    "cpufreq.h": """
#ifndef __CPUFREQ_H__
#define __CPUFREQ_H__
#include "types.h"
void cpufreq_init(void);
void cpufreq_payload_boost(bool on);
#endif
""",
    "display.h": """
#ifndef __DISPLAY_H__
#define __DISPLAY_H__
#include "types.h"
#define DCP_QUIESCE_NO_POWER_OFF 0
#define DCP_HANDOFF 0
void display_configure(const char *c);
void display_configure_second(const char *c);
bool display_set_afk_live(const char *v);
int display_shutdown(int m);
#endif
""",
    "firmware.h": """
#ifndef __FIRMWARE_H__
#define __FIRMWARE_H__
enum fw_version { V_OTHER = 0, V26_6_2 = 1, V27_0 = 2 };
enum fw_version firmware_os_components(void);
#endif
""",
    "heapblock.h": """
#ifndef __HEAPBLOCK_H__
#define __HEAPBLOCK_H__
#include "types.h"
void *heapblock_alloc_aligned(size_t size, size_t align);
#endif
""",
    "kboot.h": """
#ifndef __KBOOT_H__
#define __KBOOT_H__
#include "types.h"
struct kernel_header {
    u32 code0, code1;
    u64 text_offset, image_size, flags;
    u64 res2, res3, res4;
    u32 magic, res5;
};
void kboot_set_initrd(void *s, size_t sz);
void kboot_request_hibernate_layout(bool on);
void kboot_request_hibernate_resume_boot(bool on);
void kboot_delete_chosen(const char *n);
int kboot_set_chosen(const char *n, const char *v);
size_t kboot_chosen_free(void);
void kboot_set_config_lost(void);
int kboot_prepare_dt(void *f);
int kboot_boot(struct kernel_header *k);
#endif
""",
    "mitigations.h": """
#ifndef __MITIGATIONS_H__
#define __MITIGATIONS_H__
void mitigations_configure(const char *c);
int mitigations_perform(void);
#endif
""",
    "nvme.h": """
#ifndef __NVME_H__
#define __NVME_H__
#include "types.h"
extern bool nvme_keep_running_for_linux;
bool nvme_set_sart_var(const char *v);
bool nvme_post_m4_passed_off(void);
bool nvme_keep_for_kboot(bool k);
bool nvme_init(void);
bool nvme_shutdown(void);
#endif
""",
    "payload_profile.h": """
#ifndef __PAYLOAD_PROFILE_H__
#define __PAYLOAD_PROFILE_H__
#include "types.h"
int payload_profile_rank(const void *f, bool a);
int payload_profile_rank_fw(const void *f, bool a, bool b);
#endif
""",
    "sha256.h": """
#ifndef __SHA256_H__
#define __SHA256_H__
#include "types.h"
void aura_sha256(const void *data, size_t size, u8 digest[32]);
#endif
""",
    "smp.h": """
#ifndef __SMP_H__
#define __SMP_H__
#include "types.h"
#define MAX_CPUS 4
extern int boot_cpu_idx;
int smp_start_secondaries(void);
bool smp_is_alive(int cpu);
int smp_call_sync0(int cpu, void (*fn)(void));
int smp_call_all_sync0(void *fn, int *errors);
#endif
""",
    "stage1_config.h": """
#ifndef __STAGE1_CONFIG_H__
#define __STAGE1_CONFIG_H__
static inline const char *stage1_config_target(void) { return NULL; }
static inline const char *stage1_config_esp_uuid(void) { return NULL; }
#endif
""",
    "string.h": "#include_next <string.h>\n#include <ctype.h>\n",
    "types.h": """
#ifndef __TYPES_H__
#define __TYPES_H__
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef uint64_t u64;
typedef int32_t s32;
typedef int64_t s64;
#define UNUSED(x) ((void)(x))
#define ARRAY_SIZE(x) (sizeof(x) / sizeof((x)[0]))
#define BIT(x) (1ULL << (x))
#define ALIGN_UP(x, a) (((x) + ((a) - 1)) & ~((a) - 1))
#endif
""",
    "utils.h": """
#ifndef __UTILS_H__
#define __UTILS_H__
#include <stdio.h>
#include <stdlib.h>
#include "types.h"
#define ACTLR_EL1 0
#define mrs(r) (0ULL)
#define msr(r, v) ((void)(v))
#define T8140 0x8140
#define T8152 0x8152
#define min(a, b) ((a) < (b) ? (a) : (b))
extern u32 chip_id;
struct next_stage { void *entry; u64 args[5]; bool restore_logo; };
extern struct next_stage next_stage;
extern u8 _base[1];
extern u8 _payload_start[1];
extern u64 relocated_from;
#endif
""",
}

HARNESS = r"""
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "firmware.h"
#include "payload.h"
#include "secboot.h"
#include "kboot.h"
#include "utils.h"

u32 chip_id = 0x8122;
bool nvme_keep_running_for_linux = false;
int boot_cpu_idx = 0;
struct next_stage next_stage;
u8 _base[1];
u8 _payload_start[1];
void *adt = (void *)0x1;

int adt_path_offset(const void *a, const char *path)
{
    (void)a; (void)path;
    return -1;
}

static u8 heap_arena[1 << 20] __attribute__((aligned(4096)));
static size_t heap_pos;

void *heapblock_alloc_aligned(size_t size, size_t align)
{
    if (align > 4096)
        align = 4096;
    if (align < 1)
        align = 1;
    size_t p = (heap_pos + align - 1) & ~(align - 1);
    assert(p + size <= sizeof(heap_arena));
    if (size)
        heap_pos = p + size;
    return heap_arena + p;
}

const void *adt_getprop(const void *a, int off, const char *name, u32 *lenp)
{
    (void)a; (void)off; (void)lenp;
    if (!strcmp(name, "target-type"))
        return "J413";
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
void kboot_delete_chosen(const char *n) { (void)n; }
int kboot_set_chosen(const char *n, const char *v) { (void)n; (void)v; return 0; }
size_t kboot_chosen_free(void) { return 16; }
void kboot_set_config_lost(void) {}
int kboot_prepare_dt(void *f) { (void)f; return 0; }
int kboot_boot(struct kernel_header *k) { (void)k; return 0; }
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
void t8152_usb_reset_early(const void *f) { (void)f; }
void t8152_usb_reset_early_wait(void) {}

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

void sep_csr_record_failed(void) {}
u32 sep_csr_event_type_for_component(const char *c) { (void)c; return 0; }
int sep_csr_record(u32 t, u32 v, const char *n, const void *d, size_t l)
{ (void)t; (void)v; (void)n; (void)d; (void)l; return 0; }
int debug_printf(const char *fmt, ...) { (void)fmt; return 0; }

extern bool test_probe_config_lost(void);
extern size_t test_probe_chosen_cnt(void);
extern size_t test_probe_measure_cnt(void);
extern bool test_probe_end_reached(void);
extern const u8 *test_probe_last_stop(void);

int main(int argc, char **argv)
{
    assert(argc == 2);
    FILE *f = fopen(argv[1], "rb");
    assert(f);
    assert(fseek(f, 0, SEEK_END) == 0);
    long sz = ftell(f);
    assert(sz >= 0);
    rewind(f);
    /* Mirror chainload_image() trailing zeroes after the payload bytes. */
    u8 *buf = calloc(1, (size_t)sz + 64);
    assert(buf);
    if (sz > 0)
        assert(fread(buf, 1, (size_t)sz, f) == (size_t)sz);
    fclose(f);

    relocated_from = (u64)(uintptr_t)buf - (u64)(_payload_start - _base);
    int rc = payload_scan();
    const u8 *stop = test_probe_last_stop();
    long consumed = stop ? (long)(stop - buf) : -1;
    printf("RESULT rc=%d config_lost=%d chosen_cnt=%zu measure_cnt=%zu end_reached=%d refuses=%d consumed=%ld total=%ld\n",
           rc, test_probe_config_lost() ? 1 : 0, test_probe_chosen_cnt(),
           test_probe_measure_cnt(), test_probe_end_reached() ? 1 : 0,
           secboot_refuses_unverified() ? 1 : 0, consumed, sz);
    free(buf);
    return 0;
}
"""

PROBE_FOOTER = r"""
static const u8 *test_last_stop;
bool test_probe_config_lost(void) { return config_lost; }
size_t test_probe_chosen_cnt(void) { return chosen_cnt; }
size_t test_probe_measure_cnt(void) { return measure_chosen_cnt; }
bool test_probe_end_reached(void) { return payload_end_reached; }
const u8 *test_probe_last_stop(void) { return test_last_stop; }
"""


@pytest.fixture(scope="module")
def c_oracle(tmp_path_factory):
    root = tmp_path_factory.mktemp("stage2_config_oracle")
    src = root / "src"
    stubs = root / "stubs"
    src.mkdir()
    stubs.mkdir()
    (root / "build").mkdir()

    for fname in ("secboot.h", "sep_csr.h", "payload.h"):
        shutil.copy(ROOT / "src" / fname, src / fname)
    (src / "secboot.c").write_text(_host_source((ROOT / "src/secboot.c").read_text()))

    payload_src = _host_source((ROOT / "src/payload.c").read_text())
    payload_src = payload_src.replace(
        "int payload_scan(void)",
        "static const u8 *test_last_stop;\nint payload_scan(void)",
    )
    payload_src = payload_src.replace(
        "if (stopped_at && !payload_end_reached)",
        "test_last_stop = stopped_at;\n    if (stopped_at && !payload_end_reached)",
    )
    payload_src = payload_src + PROBE_FOOTER.replace(
        "static const u8 *test_last_stop;\n", ""
    )
    (src / "payload.c").write_text(payload_src)

    for rel, text in STUB_HEADERS.items():
        (stubs / rel).write_text(text)

    (root / "build/build_cfg.h").write_text("#define CHAINLOADING 1\n#define ESP_STAGE2 1\n")
    (root / "build/build_tag.h").write_text('#define BUILD_TAG "oracle"\n')
    made = subprocess.run(
        ["python3", "-I", str(ROOT / "tools/secboot_sign.py"), "c-header", str(PUB),
         "--test-pub", str(PUB)],
        capture_output=True, text=True, check=True,
    )
    (root / "build/secboot_key.h").write_text(made.stdout)
    (src / "harness.c").write_text(HARNESS)

    binary = root / "oracle"
    common = [
        "-std=gnu11",
        "-O1",
        "-g",
        "-fno-omit-frame-pointer",
        "-fsanitize=address,undefined",
        "-fno-sanitize-recover=all",
        "-w",
        "-I", str(src),
        "-I", str(stubs),
        "-I", str(root / "build"),
        "-I", str(ROOT / "src"),
    ]
    # Third-party minilzlib does unaligned uint32_t loads internally; keep full ASan+UBSan
    # (including alignment) on all aura sources and relax only alignment on minilzlib.
    minilz_objs = []
    for rel in (
        "src/minilzlib/lzma2dec.c",
        "src/minilzlib/lzmadec.c",
        "src/minilzlib/xzstream.c",
        "src/minilzlib/inputbuf.c",
        "src/minilzlib/dictbuf.c",
        "src/minilzlib/rangedec.c",
    ):
        obj = root / (Path(rel).stem + ".o")
        subprocess.run(
            host_cc() + common + ["-fno-sanitize=alignment", "-c", str(ROOT / rel), "-o", str(obj)],
            check=True,
        )
        minilz_objs.append(str(obj))

    cmd = host_cc() + common + [
        str(src / "payload.c"),
        str(src / "secboot.c"),
        str(ROOT / "src/sha256.c"),
        str(ROOT / "src/tinf/tinfgzip.c"),
        str(ROOT / "src/tinf/tinflate.c"),
        str(ROOT / "src/tinf/crc32.c"),
        *minilz_objs,
        str(ROOT / "src/libfdt/fdt.c"),
        str(ROOT / "src/libfdt/fdt_ro.c"),
        str(ROOT / "src/libfdt/fdt_rw.c"),
        str(ROOT / "src/libfdt/fdt_wip.c"),
        str(ROOT / "src/libfdt/fdt_sw.c"),
        str(src / "harness.c"),
        "-o", str(binary),
    ]
    subprocess.run(cmd, check=True)
    return binary


def _run_c(oracle, tmp_path, name, blob):
    p = tmp_path / name
    p.write_bytes(blob)
    r = subprocess.run([str(oracle), str(p)], capture_output=True, text=True)
    assert r.returncode == 0, f"oracle failed ({r.returncode}):\n{r.stdout}\n{r.stderr}"
    for line in r.stdout.splitlines():
        if line.startswith("RESULT "):
            return {k: int(v) for k, v in (tok.split("=", 1) for tok in line.split()[1:])}
    raise AssertionError(f"no RESULT line:\n{r.stdout}\n{r.stderr}")


def _load_checker():
    from tools import secboot_sign
    return secboot_sign


def _c_clean(kv):
    return (
        kv["rc"] == 0
        and kv["config_lost"] == 0
        and kv["end_reached"] == 1
        and kv["consumed"] == kv["total"]
    )


def test_differential_valid_variables_and_boundaries(c_oracle, tmp_path):
    chk = _load_checker()
    max_name_line = (b"chosen." + b"n" * (chk.MAX_VAR_NAME - 7)) + b"=v\n"
    max_val_line = b"chosen.bootargs=" + b"v" * chk.MAX_VAR_SIZE + b"\n"
    assert len(max_name_line.split(b"=", 1)[0]) == 64
    assert len(max_val_line.split(b"=", 1)[1].rstrip(b"\n")) == 1024

    # Raw parser limit (15 owner chosen lines when Stage 1 appends nothing).
    fifteen = b"".join(f"chosen.k{i}=1\n".encode() for i in range(15))
    sixteen = b"".join(f"chosen.k{i}=1\n".encode() for i in range(16))

    for label, blob, max_c, append_s1 in [
        ("empty", b"", chk.STAGE2_MAX_OWNER_CHOSEN, True),
        ("max_name_64", max_name_line, chk.STAGE2_MAX_OWNER_CHOSEN, True),
        ("max_val_1024", max_val_line, chk.STAGE2_MAX_OWNER_CHOSEN, True),
        ("ten_chosen_with_s1", b"".join(f"chosen.k{i}=1\n".encode() for i in range(10)),
         chk.STAGE2_MAX_OWNER_CHOSEN, True),
        ("ten_dup_chosen_with_s1", b"chosen.bootargs=a\n" * 10,
         chk.STAGE2_MAX_OWNER_CHOSEN, True),
        ("many_non_chosen", b"mitigations=auto\ntso=1\nhib=0\n" * 8 + b"chosen.bootargs=ok\n",
         chk.STAGE2_MAX_OWNER_CHOSEN, True),
        ("fifteen_raw", fifteen, chk.RAW_STAGE2_MAX_CHOSEN, False),
    ]:
        chk.validate_stage2_variables(blob, max_chosen=max_c)
        c_blob = blob + (STAGE1_FORWARDED + STAGE1_ENFORCE if append_s1 else b"")
        kv = _run_c(c_oracle, tmp_path, f"ok_{label}.bin", c_blob)
        assert _c_clean(kv), f"C disagreed on valid {label}: {kv}"
        if append_s1:
            assert kv["refuses"] == 1 and kv["measure_cnt"] == 1

    # 16 chosen lines overflows raw Stage 2 chosen[]; 11 overflows with Stage 1's 5 lines.
    with pytest.raises(ValueError, match="chosen"):
        chk.validate_stage2_variables(sixteen, max_chosen=chk.RAW_STAGE2_MAX_CHOSEN)
    kv16 = _run_c(c_oracle, tmp_path, "over16_raw.bin", sixteen)
    assert kv16["config_lost"] == 1

    eleven = b"".join(f"chosen.k{i}=1\n".encode() for i in range(11))
    with pytest.raises(ValueError, match="chosen"):
        chk.validate_stage2_variables(eleven)
    kv11 = _run_c(c_oracle, tmp_path, "over11_s1.bin", eleven + STAGE1_FORWARDED + STAGE1_ENFORCE)
    assert kv11["config_lost"] == 1


@pytest.mark.parametrize("label,bad_vars", [
    ("name_65", b"chosen." + b"n" * 58 + b"=1\n"),
    ("val_1025", b"chosen.bootargs=" + b"v" * 1025 + b"\n"),
    ("missing_eq", b"chosen.broken\n"),
    ("empty_line", b"\nchosen.ok=1\n"),
    ("missing_nl", b"chosen.ok=1"),
    ("embedded_nul", b"chosen.ok=1\x00\n"),
    ("empty_sentinel", b"chosen.ok=1\n\x00\x00\x00\x00"),
    ("xml_sentinel", b"<?xml =1\n"),
    ("img4_sentinel", b"0\x83\x00\x00\x00\x16\x04IMG4=1\n"),
    ("cpio_magic", b"070701=1\n"),
])
def test_differential_malformed_variables_rejected_by_both(c_oracle, tmp_path, label, bad_vars):
    chk = _load_checker()
    with pytest.raises(ValueError):
        chk.validate_stage2_variables(bad_vars)

    # Check both right before Stage 1's enforcing marker (as when Stage 1 appends directly
    # after Stage 2's variables) and alone.
    kv_s1 = _run_c(c_oracle, tmp_path, f"bad_s1_{label}.bin", bad_vars + STAGE1_ENFORCE)
    kv_alone = _run_c(c_oracle, tmp_path, f"bad_alone_{label}.bin", bad_vars)
    # Every malformed line causes C to lose config, stop early, or drop Stage 1's marker.
    assert (not _c_clean(kv_s1) or kv_s1["measure_cnt"] == 0 or not _c_clean(kv_alone)), (
        f"C unexpectedly accepted {label}: s1={kv_s1} alone={kv_alone}"
    )


def test_config_lines_colliding_with_binary_record_magic_refused():
    chk = _load_checker()
    for bad in [
        b"chosen.bootargs=" + b"A" * (0x38 - 16) + b"ARM\x64=1\n",
        b"aura_sig=1\n",
        b"m1n1_sig=1\n",
        b"aura_initramfs=1\n",
        b"m1n1_initramfs=1\n",
        b"aura_logo_256128=1\n",
        b"m1n1_logo_256128=1\n",
    ]:
        with pytest.raises(ValueError):
            chk.validate_stage2_variables(bad)
        with pytest.raises(ValueError):
            chk.validate_stage2_payloads(bad)


def test_differential_payload_streams_agree_with_c(c_oracle, tmp_path):
    chk = _load_checker()
    dtb = _valid_dtb()
    gz = _valid_uboot_gz()
    xz = _valid_uboot_xz()
    initrd = b"aura_initramfs" + struct.pack("<I", 6) + b"070701"
    good_vars = b"chosen.bootargs=quiet\nmitigations=auto\n"

    for label, stream in [
        ("dtb_gz_vars", dtb + gz + good_vars),
        ("dtb_xz_initrd_vars", dtb + xz + initrd + good_vars),
        ("bare_empty", b""),
    ]:
        chk.validate_stage2_payloads(stream)
        kv = _run_c(c_oracle, tmp_path, f"p_ok_{label}.bin",
                    stream + STAGE1_FORWARDED + STAGE1_ENFORCE)
        assert _c_clean(kv) and kv["refuses"] == 1, f"C disagreed on {label}: {kv}"

    bad_dtb = bytearray(dtb)
    struct.pack_into(">I", bad_dtb, 8, 999999)  # off_dt_struct > totalsize
    oversized_dtb = bytearray(dtb)
    struct.pack_into(">I", oversized_dtb, 4, 999999)  # totalsize > remaining bytes
    raw_kernel = bytearray(0x200)
    struct.pack_into("<Q", raw_kernel, 16, len(raw_kernel))
    raw_kernel[0x38:0x3C] = b"ARM\x64"
    sig_rec = b"aura_sig" + struct.pack("<I", 0x100) + bytes(0x100 - 12)
    embedded_trailer = sig_rec + struct.pack("<Q", 0) + b"AURSIGT1"

    # A leading FORM_PAYLOADS signature record skips cleanly in both Python and C.
    chk.validate_stage2_payloads(sig_rec + dtb + gz + good_vars)
    kv_sig = _run_c(c_oracle, tmp_path, "p_ok_sig.bin",
                    sig_rec + dtb + gz + good_vars + STAGE1_FORWARDED + STAGE1_ENFORCE)
    assert _c_clean(kv_sig) and kv_sig["refuses"] == 1

    # An embedded AURSIGT1 trailer inside unsigned input is refused by Python.
    with pytest.raises(ValueError, match="trailer"):
        chk.validate_stage2_payloads(dtb + embedded_trailer + good_vars)

    bad_streams = [
        ("bad_dtb", bytes(bad_dtb) + gz + good_vars),
        ("oversized_dtb", bytes(oversized_dtb) + gz + good_vars),
        ("truncated_gz", dtb + gz[:-8] + good_vars),
        ("truncated_xz", dtb + xz[:-8] + good_vars),
        ("raw_inline_kernel", dtb + bytes(raw_kernel) + good_vars),
        ("zero_initramfs", dtb + b"aura_initramfs" + struct.pack("<I", 0) + good_vars),
        ("truncated_initramfs", dtb + b"aura_initramfs" + struct.pack("<I", 100) + b"short"),
        ("embedded_end_nul", dtb + gz + b"\x00\x00\x00\x00" + good_vars),
        ("embedded_xml", dtb + gz + b"<?xml version='1.0'?>" + good_vars),
        ("bad_trailing_var", dtb + gz + b"chosen.unterminated=1"),
    ]
    for label, stream in bad_streams:
        with pytest.raises(ValueError):
            chk.validate_stage2_payloads(stream)
        if label in ("oversized_dtb", "truncated_initramfs"):
            # An out-of-bounds totalsize / initrd_size in an unbounded inline stream would jump
            # past the buffer in C; Python refuses it before signing.
            continue
        kv = _run_c(c_oracle, tmp_path, f"p_bad_{label}.bin",
                    stream + STAGE1_ENFORCE)
        assert not _c_clean(kv) or kv["measure_cnt"] == 0 or kv["refuses"] == 0, (
            f"C unexpectedly accepted {label}: {kv}"
        )


def test_stricter_signer_hygiene_rules():
    chk = _load_checker()
    for bad in [
        b"=value\n",
        b"chosen.x=\xff\n",
        b"chosen.x=bad\rcr\n",
        b"chosen.aurora,measure-0=stage1;audit;next-stage;verified;;0;" + b"0" * 64 + b"\n",
        b"chosen.bootargs=foo chosen.aurora,measure-0=bar\n",
    ]:
        with pytest.raises(ValueError):
            chk.validate_stage2_variables(bad)


def test_compose_stage2_and_secboot_sign_use_shared_validator(tmp_path):
    from tools import compose_stage2

    aura = tmp_path / "aura.bin"
    aura.write_bytes(_aura_stage2_head())
    dtb = tmp_path / "board.dtb"
    dtb.write_bytes(_valid_dtb())
    uboot = tmp_path / "u-boot-nodtb.bin"
    uboot.write_bytes(bytes(56) + b"ARM\x64" + bytes(64))

    # compose_stage2 refuses overlong name/value, too many chosen lines, measure lines.
    for bad in [
        b"chosen." + b"n" * 58 + b"=1\n",
        b"chosen.bootargs=" + b"v" * 1025 + b"\n",
        b"".join(f"chosen.k{i}=1\n".encode() for i in range(11)),
        b"chosen.aurora,measure-0=stage1;audit;x;verified;;0;" + b"0" * 64 + b"\n",
        b"<?xml =1\n",
    ]:
        with pytest.raises(ValueError):
            compose_stage2.compose(aura, [dtb], uboot, "a" * 40, bad)

    # Valid composition signs and verifies cleanly with secboot_sign.py (isolated -I mode).
    good_img, _ = compose_stage2.compose(aura, [dtb], uboot, "a" * 40, b"chosen.bootargs=quiet\n")
    good_path = tmp_path / "good.bin"
    good_path.write_bytes(good_img)
    out_img = tmp_path / "good-signed.bin"
    r = subprocess.run(TOOL_SIGN + ["sign-image", "--key", str(KEY), str(good_path), str(out_img)],
                       capture_output=True, text=True)
    assert r.returncode == 0, r.stderr
    assert subprocess.run(TOOL_SIGN + ["verify", "--pub", str(PUB), str(out_img)],
                          capture_output=True, text=True).returncode == 0

    # secboot_sign.py sign-image and sign-payloads refuse malformed appended lines / payloads.
    head = _aura_stage2_head()
    for label, bad_tail in [
        ("missing_nl", _valid_dtb() + _valid_uboot_gz() + b"chosen.bootargs=quiet"),
        ("val_1025", _valid_dtb() + _valid_uboot_gz() + b"chosen.bootargs=" + b"x" * 1025 + b"\n"),
        ("eleven_chosen", _valid_dtb() + _valid_uboot_gz() +
         b"".join(f"chosen.k{i}=1\n".encode() for i in range(11))),
        ("bad_dtb", b"\xd0\x0d\xfe\xed" + bytes(60) + _valid_uboot_gz()),
        ("raw_kernel", _valid_dtb() + bytes(56) + b"ARM\x64" + bytes(64) + b"chosen.a=1\n"),
    ]:
        bad_path = tmp_path / f"bad_{label}.bin"
        bad_path.write_bytes(head + bad_tail)
        r_img = subprocess.run(
            TOOL_SIGN + ["sign-image", "--key", str(KEY), str(bad_path), str(tmp_path / f"o1_{label}.bin")],
            capture_output=True, text=True,
        )
        assert r_img.returncode != 0, f"sign-image accepted {label}"
        r_pl = subprocess.run(
            TOOL_SIGN + ["sign-payloads", "--key", str(KEY), "--head-len", hex(len(head)),
                         str(bad_path), str(tmp_path / f"o2_{label}.bin")],
            capture_output=True, text=True,
        )
        assert r_pl.returncode != 0, f"sign-payloads accepted {label}"

    # Dynamic spec_from_file_location import (the exact way aurora-secboot loads secboot_sign.py).
    spec = importlib.util.spec_from_file_location("aura_secboot_sign_dyn", ROOT / "tools/secboot_sign.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    mod.validate_stage2_image(good_img)
    with pytest.raises(ValueError):
        mod.validate_stage2_image(head + _valid_dtb() + _valid_uboot_gz() + b"chosen.unterminated=1")
