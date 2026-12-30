# SPDX-License-Identifier: MIT
"""Host ASan/UBSan tests for bounded payload scanning and validation in src/payload.c."""

from pathlib import Path
import subprocess
import sys

import pytest

from host_compiler import host_cc

ROOT = Path(__file__).resolve().parents[2]


STUB_HEADERS = {
    "build/build_cfg.h": "",
    "build/build_tag.h": '#define BUILD_TAG "host-test"\n',
    "types.h": """
#ifndef _STUB_TYPES_H
#define _STUB_TYPES_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef uint64_t u64;
typedef int64_t s64;
#endif
""",
    "adt.h": """
#include "types.h"
extern void *adt;
const char *adt_getprop(void *adt, int node, const char *name, u32 *len);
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
void boot_storage_log_payload_rejection(const char *uuid);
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
""",
    "payload_profile.h": """
#pragma once
#include "types.h"
int payload_profile_rank(const void *fdt, bool is_26_6_2);
""",
    "secboot.h": """
#pragma once
#include "types.h"
enum secboot_verdict { SECBOOT_VERIFIED = 0, SECBOOT_MEASURED = 6, SECBOOT_TEST_KEY = 7 };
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
    "string.h": """
#pragma once
#include <ctype.h>
#include <stdio.h>
#include_next <string.h>
""",
    "utils.h": """
#pragma once
#include "types.h"
#include <stdio.h>
#include <stdlib.h>
#define UNUSED(x) ((void)(x))
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#define BIT(x) (1UL << (x))
#define T8152 0x8152
#define ACTLR_EL1 0
extern u8 _base[];
extern u8 _payload_start[];
extern int chip_id;
static inline u64 mrs(int reg) { UNUSED(reg); return 0; }
static inline void msr(int reg, u64 val) { UNUSED(reg); UNUSED(val); }
""",
    "libfdt/libfdt.h": """
#pragma once
#include "types.h"
struct fdt_header {
    u32 magic;
    u32 totalsize;
    u32 off_dt_struct;
    u32 off_dt_strings;
    u32 off_mem_rsvmap;
    u32 version;
    u32 last_comp_version;
    u32 boot_cpuid_phys;
    u32 size_dt_strings;
    u32 size_dt_struct;
};
int fdt_check_header(const void *fdt);
u32 fdt_totalsize(const void *fdt);
int fdt_node_check_compatible(const void *fdt, int offset, const char *compat);
""",
    "minilzlib/minlzma.h": """
#pragma once
#include "types.h"
bool XzDecode(uint8_t *in, uint32_t *in_size, uint8_t *out, uint32_t *out_size);
""",
    "tinf/tinf.h": """
#pragma once
#define TINF_OK 0
#define TINF_DATA_ERROR -3
int tinf_gzip_uncompress(void *dest, unsigned int *dest_len,
                         const void *source, unsigned int *source_len);
""",
}


HARNESS_C = r"""
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "payload.h"
#include "firmware.h"
#include "secboot.h"
#include "kboot.h"
#include "chainload.h"
#include "libfdt/libfdt.h"
#include "minilzlib/minlzma.h"
#include "tinf/tinf.h"

void *adt = NULL;
u8 _base[64];
u8 _payload_start[64];
int chip_id = 0;
int boot_cpu_idx = 0;
bool nvme_keep_running_for_linux = false;
struct next_stage_s next_stage = {0};

static int gz_calls;
static unsigned int gz_last_source_len;
static int xz_calls;
static uint32_t xz_last_source_len;
static int initrd_calls;
static void *initrd_last_start;
static size_t initrd_last_size;
static int fdt_check_calls;

static u8 aligned_heap[4 << 20] __attribute__((aligned(2 << 20)));
static size_t heap_off;

void *heapblock_alloc_aligned(size_t size, size_t align)
{
    size_t pos = (heap_off + align - 1) & ~(align - 1);
    assert(pos + size <= sizeof(aligned_heap));
    heap_off = pos + size;
    return aligned_heap + pos;
}

const char *adt_getprop(void *a, int node, const char *name, u32 *len)
{ (void)a; (void)node; (void)name; (void)len; return NULL; }
int boot_storage_load(const char *s, struct kernel_header **k, void **f)
{ (void)s; (void)k; (void)f; return -1; }
int boot_storage_load_direct(const char *s, struct kernel_header **k, void **f, bool *u,
                             const char **c)
{ (void)s; (void)k; (void)f; (void)u; (void)c; return -1; }
int chainload_load(const char *s, char **v, size_t *c, size_t cap)
{ (void)s; (void)v; (void)c; (void)cap; return -1; }
void cpufreq_init(void) {}
void cpufreq_payload_boost(bool on) { (void)on; }
void display_configure(const char *c) { (void)c; }
void display_configure_second(const char *c) { (void)c; }
bool display_set_afk_live(const char *v) { (void)v; return true; }
int display_shutdown(int m) { (void)m; return 0; }
enum fw_version firmware_os_components(void) { return V26_6_2; }
void kboot_set_initrd(void *start, size_t size)
{
    initrd_calls++;
    initrd_last_start = start;
    initrd_last_size = size;
}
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
bool nvme_keep_for_kboot(bool keep) { (void)keep; return false; }
bool nvme_init(void) { return true; }
bool nvme_shutdown(void) { return true; }
void boot_storage_log_checkpoint(const char *tag) { (void)tag; }
void boot_storage_clear_esp_log(void) {}
void boot_storage_log_payload_rejection(const char *uuid) { (void)uuid; }
int payload_profile_rank(const void *f, bool is_26_6_2) { (void)f; (void)is_26_6_2; return 1; }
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
const char *stage1_config_target(void) { return NULL; }
const char *stage1_config_esp_uuid(void) { return NULL; }

int fdt_check_header(const void *fdt)
{
    /* Touch the full 40-byte struct fdt_header as real libfdt does. */
    struct fdt_header hdr;
    fdt_check_calls++;
    memcpy(&hdr, fdt, sizeof(hdr));
    return hdr.magic == 0xedfe0dd0U ? 0 : -1;
}

u32 fdt_totalsize(const void *fdt)
{
    struct fdt_header hdr;
    memcpy(&hdr, fdt, sizeof(hdr));
    return __builtin_bswap32(hdr.totalsize);
}

int fdt_node_check_compatible(const void *fdt, int off, const char *c)
{ (void)fdt; (void)off; (void)c; return 1; }

int tinf_gzip_uncompress(void *dest, unsigned int *dest_len,
                         const void *source, unsigned int *source_len)
{
    (void)dest;
    (void)dest_len;
    (void)source;
    gz_calls++;
    gz_last_source_len = *source_len;
    return TINF_DATA_ERROR;
}

bool XzDecode(uint8_t *in, uint32_t *in_size, uint8_t *out, uint32_t *out_size)
{
    (void)in;
    (void)out;
    (void)out_size;
    xz_calls++;
    xz_last_source_len = *in_size;
    return false;
}

#include PAYLOAD_C_PATH

static void reset_state(void)
{
    kernel = NULL;
    kernel_payload_size = 0;
    fdt = NULL;
    fdt_rank = 0;
    fdt_verdict = SECBOOT_MEASURED;
    kernel_verdict = SECBOOT_MEASURED;
    stream_verdict = SECBOOT_MEASURED;
    decompress_depth = 0;
    config_lost = false;
    config_seen = false;
    gz_calls = 0;
    gz_last_source_len = 0;
    xz_calls = 0;
    xz_last_source_len = 0;
    initrd_calls = 0;
    initrd_last_start = NULL;
    initrd_last_size = 0;
    fdt_check_calls = 0;
    heap_off = 0;
}

static int test_short_sized_payload_no_oob(void)
{
    const size_t sizes[] = {1, 3, 10, 16, 60};
    for (size_t i = 0; i < ARRAY_SIZE(sizes); i++) {
        reset_state();
        u8 *buf = malloc(sizes[i]);
        assert(buf);
        memset(buf, 'A', sizes[i]);
        if (sizes[i] == 60)
            memcpy(buf + 0x38, "ARM\x64", 4);
        void *next = load_one_payload(buf, sizes[i]);
        if (next != NULL || kernel != NULL) {
            fprintf(stderr, "short buffer len=%zu returned next=%p kernel=%p\n",
                    sizes[i], next, (void *)kernel);
            free(buf);
            return 1;
        }
        free(buf);
    }
    return 0;
}

/* An unreadable line of m1n1's, at every size up to its end and past it */
static int test_unreadable_line_sized_no_oob(void)
{
    static const char next_line[] = "tso=1\n";
    const size_t line = 7 + MAX_VAR_NAME + 8;
    for (size_t size = 1; size <= line + sizeof(next_line) - 1; size++) {
        reset_state();
        u8 *buf = malloc(size);
        assert(buf);
        memset(buf, 'n', size);
        memcpy(buf, "chosen.", size < 7 ? size : 7);
        if (size >= line)
            buf[line - 1] = '\n';
        if (size > line)
            memcpy(buf + line, next_line, size - line);
        void *next = load_one_payload(buf, size);
        void *want = size > line + 3 ? buf + line : NULL;
        if (next != want || config_lost != (size >= 7)) {
            fprintf(stderr, "size %zu returned %p, expected %p, lost=%d\n", size, next, want,
                    config_lost);
            free(buf);
            return 1;
        }
        free(buf);
    }
    return 0;
}

static int test_short_fdt_sized_no_oob(void)
{
    reset_state();
    u8 *buf = malloc(4);
    assert(buf);
    memcpy(buf, fdt_magic, 4);
    void *next = load_one_payload(buf, 4);
    if (next != NULL || fdt_check_calls != 0) {
        fprintf(stderr, "short fdt not rejected before fdt_check_header: next=%p calls=%d\n",
                next, fdt_check_calls);
        free(buf);
        return 1;
    }
    free(buf);
    return 0;
}

static int test_kernel_invalid_header(void)
{
    /* 1. Compressed kernel with image_size < size must not assert/abort. */
    reset_state();
    u8 *buf = aligned_alloc(KERNEL_ALIGN, KERNEL_ALIGN);
    assert(buf);
    memset(buf, 0, KERNEL_ALIGN);
    struct kernel_header *hdr = (struct kernel_header *)buf;
    hdr->image_size = 64;
    memcpy(buf + 0x38, "ARM\x64", 4);
    void *next = load_one_payload(buf, 128);
    if (next != NULL || kernel != NULL) {
        fprintf(stderr, "kernel(image_size<size) accepted: next=%p kernel=%p\n",
                next, (void *)kernel);
        free(buf);
        return 1;
    }

    /* 2. Compressed kernel with image_size == 0 must be rejected. */
    reset_state();
    hdr->image_size = 0;
    next = load_one_payload(buf, 128);
    if (next != NULL || kernel != NULL) {
        fprintf(stderr, "kernel(image_size==0) accepted: next=%p kernel=%p\n",
                next, (void *)kernel);
        free(buf);
        return 1;
    }

    /* 3. Inline kernel (size == 0) with image_size < sizeof(struct kernel_header). */
    reset_state();
    config_seen = true;
    hdr->image_size = 32;
    next = load_one_payload(buf, 0);
    if (next != NULL || kernel != NULL || !config_lost) {
        fprintf(stderr, "inline kernel(image_size=32) accepted: next=%p kernel=%p lost=%d\n",
                next, (void *)kernel, config_lost);
        free(buf);
        return 1;
    }

    /* 4. Huge image_size that would wrap pointer addition. */
    reset_state();
    hdr->image_size = UINT64_MAX;
    next = load_one_payload(buf, 128);
    if (next != NULL || kernel != NULL) {
        fprintf(stderr, "kernel(image_size=UINT64_MAX) accepted: next=%p kernel=%p\n",
                next, (void *)kernel);
        free(buf);
        return 1;
    }

    /* 5. Direct short sized call to load_kernel() must not read hdr->image_size (ASan). */
    reset_state();
    u8 *short_k = malloc(16);
    assert(short_k);
    memset(short_k, 0xaa, 16);
    next = load_kernel(short_k, 16);
    if (next != NULL || kernel != NULL) {
        fprintf(stderr, "short load_kernel(16) accepted: next=%p kernel=%p\n",
                next, (void *)kernel);
        free(short_k);
        free(buf);
        return 1;
    }
    free(short_k);

    /* 6. Valid aligned compressed kernel succeeds and returns p + image_size. */
    reset_state();
    hdr->image_size = 4096;
    next = load_one_payload(buf, 128);
    if (next != buf + 4096 || kernel != hdr || kernel_payload_size != 128) {
        fprintf(stderr, "valid kernel rejected: next=%p kernel=%p payload_size=%zu\n",
                next, (void *)kernel, kernel_payload_size);
        free(buf);
        return 1;
    }

    free(buf);
    return 0;
}

static int test_decompress_size_truncation(void)
{
    size_t huge = (size_t)UINT32_MAX + 1;

    /* gzip: size == 2^32 would truncate to 0 (unbounded) */
    reset_state();
    u8 gz[18] = {0x1f, 0x8b};
    void *next = load_one_payload(gz, huge);
    if (next != NULL || gz_calls != 0) {
        fprintf(stderr, "gz huge size not rejected: next=%p calls=%d source_len=%u\n",
                next, gz_calls, gz_last_source_len);
        return 1;
    }

    /* xz: size == 2^32 would truncate to 0 (unbounded) */
    reset_state();
    u8 xz[18] = {0xfd, '7', 'z', 'X', 'Z', 0x00};
    next = load_one_payload(xz, huge);
    if (next != NULL || xz_calls != 0) {
        fprintf(stderr, "xz huge size not rejected: next=%p calls=%d source_len=%u\n",
                next, xz_calls, xz_last_source_len);
        return 1;
    }

    return 0;
}

static int test_sig_initramfs_logo_and_var_bounds(void)
{
    /* 1. Inline aura_sig with sig_size == 0 must not return p (infinite loop) and sets config_lost. */
    reset_state();
    config_seen = true;
    u8 sig[64] = {0};
    memcpy(sig, "aura_sig", 8);
    u32 rec_size = 0;
    memcpy(sig + 8, &rec_size, 4);
    void *next = load_one_payload(sig, 0);
    if (next != NULL || !config_lost) {
        fprintf(stderr, "sig(size=0) returned %p lost=%d instead of NULL/1\n", next, config_lost);
        return 1;
    }

    /* 2. Inline aura_sig with sig_size == 8 (< 12) must fail and set config_lost. */
    reset_state();
    config_seen = true;
    rec_size = 8;
    memcpy(sig + 8, &rec_size, 4);
    next = load_one_payload(sig, 0);
    if (next != NULL || !config_lost) {
        fprintf(stderr, "sig(size=8) returned %p lost=%d instead of NULL/1\n", next, config_lost);
        return 1;
    }

    /* 3. Valid inline aura_sig skips rec_size bytes. */
    reset_state();
    rec_size = 24;
    memcpy(sig + 8, &rec_size, 4);
    next = load_one_payload(sig, 0);
    if (next != sig + 24) {
        fprintf(stderr, "valid inline sig returned %p, expected %p\n", next, (void *)(sig + 24));
        return 1;
    }

    /* 3b. Sized aura_sig skips valid record without OOB trailer probe and rejects oversized/zero. */
    reset_state();
    u8 *sized_sig = malloc(24);
    assert(sized_sig);
    memset(sized_sig, 0, 24);
    memcpy(sized_sig, "aura_sig", 8);
    rec_size = 24;
    memcpy(sized_sig + 8, &rec_size, 4);
    next = load_one_payload(sized_sig, 24);
    if (next != sized_sig + 24) {
        fprintf(stderr, "valid sized sig returned %p, expected %p\n",
                next, (void *)(sized_sig + 24));
        free(sized_sig);
        return 1;
    }
    reset_state();
    config_seen = true;
    rec_size = 32;
    memcpy(sized_sig + 8, &rec_size, 4);
    next = load_one_payload(sized_sig, 24);
    if (next != NULL || !config_lost) {
        fprintf(stderr, "oversized sized sig accepted: next=%p lost=%d\n", next, config_lost);
        free(sized_sig);
        return 1;
    }
    free(sized_sig);

    /* 4. Sized aura_initramfs claiming more bytes than remain must be rejected. */
    reset_state();
    u8 *initrd_bad = malloc(32);
    assert(initrd_bad);
    memset(initrd_bad, 0, 32);
    memcpy(initrd_bad, "aura_initramfs", 14);
    u32 bad_len = 0x1000;
    memcpy(initrd_bad + 14, &bad_len, 4);
    next = load_one_payload(initrd_bad, 32);
    if (next != NULL || initrd_calls != 0) {
        fprintf(stderr, "truncated initramfs accepted: next=%p calls=%d size=%zu\n",
                next, initrd_calls, initrd_last_size);
        free(initrd_bad);
        return 1;
    }
    free(initrd_bad);

    /* 5. Valid sized aura_initramfs succeeds. */
    reset_state();
    u8 *initrd_ok = malloc(32);
    assert(initrd_ok);
    memset(initrd_ok, 0, 32);
    memcpy(initrd_ok, "aura_initramfs", 14);
    u32 ok_len = 14;
    memcpy(initrd_ok + 14, &ok_len, 4);
    next = load_one_payload(initrd_ok, 32);
    if (next != initrd_ok + 32 || initrd_calls != 1 || initrd_last_size != 14) {
        fprintf(stderr, "valid initramfs failed: next=%p calls=%d size=%zu\n",
                next, initrd_calls, initrd_last_size);
        free(initrd_ok);
        return 1;
    }
    free(initrd_ok);

    /* 6. Sized aura_logo_256128 shorter than header + CUSTOM_LOGO_SIZE must be rejected. */
    reset_state();
    u8 *logo_bad = malloc(32);
    assert(logo_bad);
    memset(logo_bad, 0, 32);
    memcpy(logo_bad, "aura_logo_256128", 16);
    next = load_one_payload(logo_bad, 32);
    if (next != NULL) {
        fprintf(stderr, "truncated custom logo accepted: next=%p\n", next);
        free(logo_bad);
        return 1;
    }
    free(logo_bad);

    /* 7. Sized unterminated config var in exact heap allocation must not read OOB. */
    reset_state();
    const char *raw = "chosen.foo=bar";
    size_t raw_len = strlen(raw);
    u8 *var_buf = malloc(raw_len);
    assert(var_buf);
    memcpy(var_buf, raw, raw_len);
    next = load_one_payload(var_buf, raw_len);
    if (next != NULL || !config_lost) {
        fprintf(stderr, "unterminated sized var failed: next=%p lost=%d\n", next, config_lost);
        free(var_buf);
        return 1;
    }
    free(var_buf);

    return 0;
}

int main(int argc, char **argv)
{
    if (argc != 2)
        return 2;
    if (!strcmp(argv[1], "short_sized_payload_no_oob"))
        return test_short_sized_payload_no_oob();
    if (!strcmp(argv[1], "short_fdt_sized_no_oob"))
        return test_short_fdt_sized_no_oob();
    if (!strcmp(argv[1], "unreadable_line_sized_no_oob"))
        return test_unreadable_line_sized_no_oob();
    if (!strcmp(argv[1], "kernel_invalid_header"))
        return test_kernel_invalid_header();
    if (!strcmp(argv[1], "decompress_size_truncation"))
        return test_decompress_size_truncation();
    if (!strcmp(argv[1], "sig_initramfs_logo_and_var_bounds"))
        return test_sig_initramfs_logo_and_var_bounds();
    return 2;
}
"""


@pytest.fixture(scope="module")
def payload_bounds_bin(tmp_path_factory):
    build_dir = tmp_path_factory.mktemp("payload_bounds")
    inc_dir = build_dir / "inc"
    for rel, content in STUB_HEADERS.items():
        hdr = inc_dir / rel
        hdr.parent.mkdir(parents=True, exist_ok=True)
        hdr.write_text(content)

    # Mirror src/payload.c layout (and drop ELF-only .data section on macOS host CI)
    src_dir = build_dir / "src"
    src_dir.mkdir()
    payload_src = (ROOT / "src" / "payload.c").read_text()
    if sys.platform == "darwin":
        payload_src = payload_src.replace(' __attribute__((section(".data")))', "")
    payload_c = src_dir / "payload.c"
    payload_c.write_text(payload_src)

    # build/build_cfg.h & build/build_tag.h are included via "../build/..." from payload.c
    (build_dir / "build").mkdir()
    (build_dir / "build" / "build_cfg.h").write_text("")
    (build_dir / "build" / "build_tag.h").write_text('#define BUILD_TAG "host-test"\n')

    harness = build_dir / "harness.c"
    harness.write_text(HARNESS_C)
    exe = build_dir / "payload_bounds_test"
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


@pytest.mark.parametrize(
    "case",
    [
        "short_sized_payload_no_oob",
        "short_fdt_sized_no_oob",
        "unreadable_line_sized_no_oob",
        "kernel_invalid_header",
        "decompress_size_truncation",
        "sig_initramfs_logo_and_var_bounds",
    ],
)
def test_payload_bounds(payload_bounds_bin, case):
    res = subprocess.run(
        [str(payload_bounds_bin), case],
        capture_output=True,
        text=True,
        check=False,
    )
    assert res.returncode == 0, f"{case} failed ({res.returncode}):\n{res.stderr}"
