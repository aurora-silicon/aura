# SPDX-License-Identifier: MIT
"""ASan/UBSan host tests for Commit 2: early policy-check ordering in src/main.c
and src/payload.c.

Verifies:
1. Non-ESP_STAGE2 dev/audit builds with aura-proxy, a configured Stage 1 window,
   or EARLY_PROXY_TIMEOUT scan payloads before deciding whether to open a USB
   proxy, so an enforcing earlier stage blocks the proxy while non-enforcing
   dev/audit boots still offer it.
2. Shipped ESP_STAGE2 (and non-ESP_STAGE2) unrequested proxy fallbacks scan
   payloads before secboot_unrequested_proxy_allowed(), closing the missing
   ADT target-type early-return path in payload_run().
3. A normal shipped ESP_STAGE2 boot (aura_proxy_enabled() == false,
   stage1_config_window_ms() == 0, no EARLY_PROXY_TIMEOUT) preserves today's
   exact call order and does NOT run payload_scan() / decompression before
   payload_run().
"""

import gzip
from pathlib import Path
import shutil
import struct
import subprocess
import sys

import pytest

from host_compiler import host_cc

ROOT = Path(__file__).resolve().parents[2]
VALID_SHA = "b" * 64
VALID_KID = "0123456789abcdef"


def _measure_line(policy="enforce"):
    return f"chosen.aurora,measure-0=stage1;{policy};next-stage;verified;{VALID_KID};1;{VALID_SHA}\n".encode()


def _make_fdt(compat="apple,j313"):
    strings = b"compatible\x00"
    cval = compat.encode() + b"\x00"
    props = struct.pack(">III", 3, len(cval), 0) + cval
    while len(props) % 4:
        props += b"\x00"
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
#define ADT_GETPROP(a, n, p, val) adt_getprop_u64(a, n, p, val)
int adt_getprop_u64(const void *adt, int node, const char *name, u64 *val);
#define ADT_FOREACH_PROPERTY(adt, node, prop) \
    for (const struct adt_property *prop = NULL; prop; prop = NULL)
""",
    "assert.h": "#pragma once\n#include_next <assert.h>\n",
    "boot_options.h": r"""
#pragma once
#include <stdbool.h>
#include <stddef.h>
void boot_options_init(const char *line, size_t capacity);
void boot_options_set_stage1(bool stage1);
bool aura_debug_enabled(void);
bool aura_console_enabled(void);
bool aura_proxy_enabled(void);
bool aura_trial_enabled(void);
""",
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
#include "types.h"
#define STAGE1_PROXY_REQUEST_MS 15000
#define STAGE1_RECOVERY_WINDOW_MS 10000
u32 stage1_config_window_ms(void);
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
#define T8140 0x8140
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


def _main_slice():
    src = (ROOT / "src/main.c").read_text()
    start = src.index("/* Stage 1 runs at most one proxy window per boot")
    end = src.index("void aura_main(void)")
    return src[start:end]


HARNESS_TEMPLATE = r"""
#include <assert.h>
#include <setjmp.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "build_cfg.h"
#include "adt.h"
#include "boot_options.h"
#include "chainload.h"
#include "firmware.h"
#include "kboot.h"
#include "payload.h"
#include "secboot.h"
#include "stage1_config.h"
#include "utils.h"
#include "stage1_proxy.c"
#include "libfdt/libfdt.h"
#include "tinf/tinf.h"

void *adt = (void *)1;
u8 _base[64];
u8 _payload_start[64];
int chip_id = 0x8122;
u32 board_id = 0x24;
int boot_cpu_idx = 0;
bool nvme_keep_running_for_linux = false;
struct next_stage_s next_stage = {0};
extern u64 relocated_from;
extern bool stage1_chained;

#define WDT_BOOT_SECONDS 178
#define panic(...) do { fprintf(stderr, "PANIC\n"); longjmp(out, 2); } while (0)

/* Early proxy timeout stubs */
typedef int iodev_id_t;
#define IODEV_USB0 0
#define IODEV_USB_VUART 99
#define USB_IODEV_COUNT 1
#define USAGE_UARTPROXY 1
static struct { struct { u64 display; } video; } cur_boot_args;

static char trace_buf[512];
static void trace_add(const char *ev)
{
    if (trace_buf[0])
        strncat(trace_buf, ",", sizeof(trace_buf) - strlen(trace_buf) - 1);
    strncat(trace_buf, ev, sizeof(trace_buf) - strlen(trace_buf) - 1);
}

static bool have_target_type = true;
static u64 fake_lp_sip0 = 0;
static u32 cfg_window_ms = 0;
static int window_opened;
static int early_proxy_opened;
static int fallback_proxy_opened;
static int reboots;
static int boots;
static int boost_calls;
static jmp_buf out;

static u8 aligned_heap[4 << 20] __attribute__((aligned(2 << 20)));
static size_t heap_off;

void *heapblock_alloc_aligned(size_t size, size_t align)
{
    size_t pos = (heap_off + align - 1) & ~(align - 1);
    assert(pos + size <= sizeof(aligned_heap));
    heap_off = pos + size;
    return aligned_heap + pos;
}

int adt_path_offset(const void *a, const char *path)
{
    (void)a;
    if (!strcmp(path, "/chosen/asmb"))
        return 1;
    return -1;
}

int adt_getprop_u64(const void *a, int node, const char *name, u64 *val)
{
    (void)a; (void)node;
    if (!strcmp(name, "lp-sip0")) {
        *val = fake_lp_sip0;
        return 0;
    }
    return -1;
}

const void *adt_getprop(const void *a, int node, const char *name, u32 *len)
{
    (void)a; (void)node;
    if (!strcmp(name, "target-type")) {
        if (!have_target_type)
            return NULL;
        if (len)
            *len = 5;
        return "J313";
    }
    if (!strcmp(name, "model")) {
        if (len)
            *len = 7;
        return "Mac18,5";
    }
    return NULL;
}

u32 stage1_config_window_ms(void)
{
#ifdef ESP_STAGE2
    return 0;
#else
    return cfg_window_ms;
#endif
}
const char *stage1_config_target(void) { return NULL; }
const char *stage1_config_esp_uuid(void) { return NULL; }

static void fb_set_active(bool on) { (void)on; }
static void mdelay(int ms) { (void)ms; }
static void usb_init(void) {}
static void usb_iodev_init(void) {}
static bool usb_cdc_ready(void) { return true; }
static bool usb_cdc_owns_carrier(void) { return true; }
static int pmu_read_boot_record(u8 *c, u8 *s) { *c = 0; *s = 0; return 0; }
static bool wdt_boot_watchdog_armed(void) { return true; }
static void mmu_init(void) {}
static void watchdog_init(void) {}
static int smp_init(void) { return 0; }
static int pmgr_init(void) { return 0; }
static void t8152_usb_prep(void) {}
static void t8152_n1_power(void) {}
static void t8152_sdreader_power(void) {}
static void t8152_pcie_prep(void) {}
static void debugport_powerup(void) {}
static void debugport_check(void) {}
static bool proxy_fallback(const char *why) { (void)why; return false; }
static int iodev_get_usage(iodev_id_t id) { (void)id; return USAGE_UARTPROXY; }
static void usb_iodev_vuart_setup(iodev_id_t id) { (void)id; }
static void iodev_handle_events(iodev_id_t id) { (void)id; }
static bool iodev_can_write(iodev_id_t id) { (void)id; return true; }

static enum stage1_proxy_result uartproxy_wait_stage1(u32 ms)
{
    (void)ms;
    window_opened++;
    trace_add("window");
    return STAGE1_PROXY_CDC;
}

static void uartproxy_run_presynced(void)
{
    trace_add("proxy_presynced");
    longjmp(out, 1);
}

static int uartproxy_run(void *start)
{
    (void)start;
    if (!window_opened)
        fallback_proxy_opened++;
    early_proxy_opened++;
    trace_add("uartproxy_run");
    longjmp(out, 1);
}

static _Noreturn void flush_and_reboot(void)
{
    reboots++;
    trace_add("reboot");
    longjmp(out, 1);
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
void cpufreq_payload_boost(bool on)
{
    if (on) {
        boost_calls++;
        trace_add("scan_boost_on");
    }
}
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
int kboot_prepare_dt(void *f) { (void)f; trace_add("kboot_prepare_dt"); return 0; }
int kboot_boot(struct kernel_header *k) { (void)k; boots++; trace_add("kboot_boot"); return 0; }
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
void sep_csr_record_failed(void) {}
u32 sep_csr_event_type_for_component(const char *c) { (void)c; return 0; }
int sep_csr_record(u32 t, u32 v, const char *n, const void *d, size_t l)
{ (void)t; (void)v; (void)n; (void)d; (void)l; return 0; }
#endif

/* Wrap payload_run() so the trace records exact ordering vs scan_boost_on. */
int real_payload_run(void);
static int traced_payload_run(void)
{
    trace_add("payload_run_enter");
    return real_payload_run();
}
#define payload_run traced_payload_run

MAIN_SLICE

#undef payload_run

int main(int argc, char **argv)
{
    assert(argc >= 3);
    const char *entry = argv[1];
    const char *img_path = argv[2];
    const char *cmdline = "";

    for (int i = 3; i < argc; i++) {
        if (!strncmp(argv[i], "--cmdline=", 10))
            cmdline = argv[i] + 10;
        else if (!strncmp(argv[i], "--window=", 9))
            cfg_window_ms = (u32)strtoul(argv[i] + 9, NULL, 10);
        else if (!strcmp(argv[i], "--early-sip0"))
            fake_lp_sip0 = 127;
        else if (!strcmp(argv[i], "--no-target-type"))
            have_target_type = false;
    }

    boot_options_init(cmdline, strlen(cmdline) + 1);
#ifdef ESP_STAGE2
    boot_options_set_stage1(false);
#endif

    FILE *f = fopen(img_path, "rb");
    assert(f);
    assert(fseek(f, 0, SEEK_END) == 0);
    long sz = ftell(f);
    assert(sz >= 0);
    rewind(f);
    u8 *buf = calloc(1, (size_t)sz + 64);
    assert(buf);
    if (sz > 0)
        assert(fread(buf, 1, (size_t)sz, f) == (size_t)sz);
    fclose(f);

    relocated_from = (u64)(uintptr_t)buf - (u64)(_payload_start - _base);

    if (!setjmp(out)) {
        if (!strcmp(entry, "t8152"))
            t8152_run_proxy();
        else
            run_actions();
    }

    printf("RESULT window=%d proxy=%d reboot=%d boot=%d refuses=%d boosts=%d trace=%s\n",
           window_opened, early_proxy_opened, reboots, boots,
           secboot_refuses_unverified() ? 1 : 0, boost_calls,
           trace_buf[0] ? trace_buf : "none");
    free(buf);
    return 0;
}
"""


def _build_runner(root, name, defines):
    src = root / name / "src"
    stubs = root / name / "stubs"
    src.mkdir(parents=True)
    (stubs / "minilzlib").mkdir(parents=True)
    (src.parent / "build").mkdir()

    for fname in ("secboot.h", "sep_csr.h", "payload.h"):
        shutil.copy(ROOT / "src" / fname, src / fname)
    (src / "secboot.c").write_text(_host_source((ROOT / "src/secboot.c").read_text()))
    payload_src = _host_source((ROOT / "src/payload.c").read_text())
    payload_src = payload_src.replace("int payload_run(void)", "int real_payload_run(void)")
    payload_src = payload_src.replace("return payload_run();", "return real_payload_run();")
    (src / "payload.c").write_text(payload_src)
    (src / "boot_options.c").write_text((ROOT / "src/boot_options.c").read_text())
    for rel, text in STUB_HEADERS.items():
        (stubs / rel).write_text(text)

    (src.parent / "build/build_cfg.h").write_text("".join(f"#define {d} 1\n" for d in defines))
    (src.parent / "build/build_tag.h").write_text('#define BUILD_TAG "host-order"\n')
    pub = ROOT / "data/secboot/test-ed25519.pub"
    made = subprocess.run(
        ["python3", "-I", str(ROOT / "tools/secboot_sign.py"), "c-header", str(pub),
         "--test-pub", str(pub)],
        capture_output=True, text=True, check=True,
    )
    (src.parent / "build/secboot_key.h").write_text(made.stdout)

    harness = HARNESS_TEMPLATE.replace("MAIN_SLICE", _main_slice())
    (src / "harness.c").write_text(harness)

    binary = src.parent / name
    sources = [
        str(src / "payload.c"),
        str(src / "secboot.c"),
        str(src / "boot_options.c"),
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
        "-DSTAGE1_PROXY_HOST_TEST",
        "-w",
        "-I", str(src),
        "-I", str(stubs),
        "-I", str(src.parent / "build"),
        "-I", str(ROOT / "src"),
        *sources,
        "-o", str(binary),
    ]
    subprocess.run(cmd, check=True)
    return binary


@pytest.fixture(scope="module")
def runners(tmp_path_factory):
    root = tmp_path_factory.mktemp("secboot_early_ordering")
    return {
        "esp_release": _build_runner(root, "esp_release", ["CHAINLOADING", "ESP_STAGE2"]),
        "esp_audit": _build_runner(root, "esp_audit", ["CHAINLOADING", "ESP_STAGE2", "SECBOOT_AUDIT"]),
        "esp_enforce": _build_runner(root, "esp_enforce", ["CHAINLOADING", "ESP_STAGE2", "SECBOOT_ENFORCE"]),
        "plain_dev": _build_runner(root, "plain_dev", ["CHAINLOADING"]),
        "plain_lab": _build_runner(root, "plain_lab", ["CHAINLOADING", "LAB_PROXY"]),
        "plain_audit": _build_runner(root, "plain_audit", ["CHAINLOADING", "SECBOOT_AUDIT"]),
        "plain_secure": _build_runner(root, "plain_secure", ["CHAINLOADING", "SECBOOT_AUDIT", "SECBOOT_SECURE_FLAVOUR"]),
        "standalone": _build_runner(root, "standalone", []),
        "early_timeout": _build_runner(root, "early_timeout", ["CHAINLOADING", "ESP_STAGE2", "EARLY_PROXY_TIMEOUT"]),
    }


def _run(runner, tmp_path, name, entry, tail, extra=()):
    blob = _make_fdt() + _make_kernel_gz() + tail + b"\x00\x00\x00\x00"
    p = tmp_path / name
    p.write_bytes(blob)
    r = subprocess.run([str(runner), entry, str(p), *extra], capture_output=True, text=True)
    assert r.returncode == 0, f"crashed ({r.returncode}):\n{r.stdout}\n{r.stderr}"
    for line in r.stdout.splitlines():
        if line.startswith("RESULT "):
            return dict(tok.split("=", 1) for tok in line.split()[1:])
    raise AssertionError(f"no RESULT line:\n{r.stdout}\n{r.stderr}")


@pytest.mark.parametrize("flavour", ["plain_dev", "plain_audit"])
@pytest.mark.parametrize("entry", ["run_actions", "t8152"])
def test_non_esp_stage2_aura_proxy_blocked_under_enforcing_stage1(runners, tmp_path, flavour, entry):
    kv = _run(runners[flavour], tmp_path, f"ap_enf_{flavour}_{entry}.bin", entry,
              _measure_line("enforce"), ("--cmdline=aura-proxy",))
    assert kv["window"] == "0"
    assert kv["proxy"] == "0"
    assert kv["boot"] == "1"
    assert kv["refuses"] == "1"
    # Payload scan runs once (idempotent), never decompresses twice.
    assert kv["boosts"] == "1"


@pytest.mark.parametrize("flavour", ["plain_dev", "plain_audit"])
@pytest.mark.parametrize("entry", ["run_actions", "t8152"])
def test_non_esp_stage2_aura_proxy_still_allowed_without_enforce(runners, tmp_path, flavour, entry):
    for label, tail in (("none", b""), ("audit", _measure_line("audit"))):
        kv = _run(runners[flavour], tmp_path, f"ap_ok_{flavour}_{entry}_{label}.bin", entry,
                  tail, ("--cmdline=aura-proxy",))
        assert kv["refuses"] == "0"
        if entry == "run_actions":
            assert kv["window"] == "1"
        else:
            assert kv["proxy"] == "1"


def test_configured_window_blocked_under_enforcing_stage1_and_kept_in_dev(runners, tmp_path):
    kv_enf = _run(runners["plain_dev"], tmp_path, "win_enf.bin", "run_actions",
                  _measure_line("enforce"), ("--window=5000",))
    assert kv_enf["window"] == "0" and kv_enf["boot"] == "1" and kv_enf["refuses"] == "1"
    assert kv_enf["boosts"] == "1"

    kv_dev = _run(runners["plain_dev"], tmp_path, "win_dev.bin", "run_actions",
                  _measure_line("audit"), ("--window=5000",))
    assert kv_dev["window"] == "1" and kv_dev["refuses"] == "0"


def test_early_proxy_timeout_blocked_under_enforcing_stage1_and_kept_in_dev(runners, tmp_path):
    kv_enf = _run(runners["early_timeout"], tmp_path, "ept_enf.bin", "run_actions",
                  _measure_line("enforce"), ("--early-sip0",))
    assert kv_enf["proxy"] == "0" and kv_enf["boot"] == "1" and kv_enf["refuses"] == "1"
    assert kv_enf["boosts"] == "1"

    kv_dev = _run(runners["early_timeout"], tmp_path, "ept_dev.bin", "run_actions",
                  _measure_line("audit"), ("--early-sip0",))
    assert kv_dev["proxy"] == "1" and kv_dev["refuses"] == "0"

    # When sip0 != 127 (EARLY_PROXY_TIMEOUT condition false), scan is NOT run early.
    kv_norm = _run(runners["early_timeout"], tmp_path, "ept_norm.bin", "run_actions",
                   _measure_line("enforce"))
    assert kv_norm["boot"] == "1"
    events = kv_norm["trace"].split(",")
    assert events.index("payload_run_enter") < events.index("scan_boost_on")


@pytest.mark.parametrize("flavour", ["esp_release", "esp_audit", "plain_lab", "standalone"])
@pytest.mark.parametrize("entry", ["run_actions", "t8152"])
def test_missing_target_type_fallback_reboots_under_enforcing_stage1(runners, tmp_path, flavour, entry):
    kv_enf = _run(runners[flavour], tmp_path, f"notgt_enf_{flavour}_{entry}.bin", entry,
                  _measure_line("enforce"), ("--no-target-type",))
    assert kv_enf["refuses"] == "1"
    assert kv_enf["proxy"] == "0"
    assert kv_enf["reboot"] == "1"
    assert kv_enf["boot"] == "0"

    # Without enforcing marker (audit or none), dev fallback still reaches proxy.
    kv_aud = _run(runners[flavour], tmp_path, f"notgt_aud_{flavour}_{entry}.bin", entry,
                  _measure_line("audit"), ("--no-target-type",))
    assert kv_aud["refuses"] == "0"
    assert kv_aud["proxy"] == "1"
    assert kv_aud["reboot"] == "0"


@pytest.mark.parametrize("flavour", ["plain_dev", "esp_enforce"])
@pytest.mark.parametrize("entry", ["run_actions", "t8152"])
def test_unrequested_proxy_denied_at_compile_time_skips_extra_scan(runners, tmp_path, flavour, entry):
    # CHAINLOADING without ESP_STAGE2/LAB_PROXY and SECBOOT_ENFORCE already return false from
    # secboot_unrequested_proxy_allowed() at compile time, so they reboot without rescanning.
    kv = _run(runners[flavour], tmp_path, f"ct_notgt_{flavour}_{entry}.bin", entry,
              _measure_line("enforce"), ("--no-target-type",))
    assert kv["proxy"] == "0"
    assert kv["reboot"] == "1"
    assert kv["boosts"] == "0"


@pytest.mark.parametrize("flavour", ["esp_release", "esp_audit"])
@pytest.mark.parametrize("entry", ["run_actions", "t8152"])
def test_normal_shipped_esp_stage2_keeps_original_call_order(runners, tmp_path, flavour, entry):
    # Even if aura-proxy is in boot-args, ESP_STAGE2 sets is_stage1=false so aura_proxy_enabled()
    # is false and payload_scan() must NOT run before payload_run().
    kv = _run(runners[flavour], tmp_path, f"norm_{flavour}_{entry}.bin", entry,
              _measure_line("enforce"), ("--cmdline=aura-proxy",))
    assert kv["window"] == "0"
    assert kv["proxy"] == "0"
    assert kv["reboot"] == "0"
    assert kv["boot"] == "1"
    assert kv["refuses"] == "1"
    assert kv["boosts"] == "1"
    events = kv["trace"].split(",")
    assert events.index("payload_run_enter") < events.index("scan_boost_on"), (
        f"normal shipped ESP_STAGE2 ran scan early: {kv['trace']}"
    )


@pytest.mark.parametrize("entry", ["run_actions", "t8152"])
def test_normal_non_esp_and_secure_flavour_keep_original_call_order(runners, tmp_path, entry):
    # Plain dev without aura-proxy or configured window keeps original order.
    kv_dev = _run(runners["plain_dev"], tmp_path, f"norm_plain_{entry}.bin", entry,
                  _measure_line("enforce"))
    assert kv_dev["boot"] == "1" and kv_dev["boosts"] == "1"
    events = kv_dev["trace"].split(",")
    assert events.index("payload_run_enter") < events.index("scan_boost_on")

    # Secure flavour already forbids host proxy at compile time, so aura-proxy/window never
    # triggers an early scan before payload_run().
    extra = ("--cmdline=aura-proxy", "--window=5000") if entry == "run_actions" else ("--cmdline=aura-proxy",)
    kv_sec = _run(runners["plain_secure"], tmp_path, f"norm_sec_{entry}.bin", entry,
                  _measure_line("audit"), extra)
    assert kv_sec["window"] == "0" and kv_sec["proxy"] == "0" and kv_sec["boot"] == "1"
    events = kv_sec["trace"].split(",")
    assert events.index("payload_run_enter") < events.index("scan_boost_on")
