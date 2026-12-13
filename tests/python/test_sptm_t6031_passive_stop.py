# SPDX-License-Identifier: MIT
"""Host runtime test for T6031 passive PRECOMMIT STOP, setup flag stripping and wake reads.

Extracts the production s2r_hook(), s2r_passive_setup() and sptm_virt_s2r_wake_trap() from
src/sptm_virt_s2r.c and exercises them on the host with stubs.
"""
from pathlib import Path
import subprocess

from host_compiler import host_cc

REPO = Path(__file__).resolve().parents[2]


def _extract_fn(source, sig):
    start = source.index(sig)
    brace = source.index("{", start)
    end, depth = brace + 1, 1
    while depth:
        depth += (source[end] == "{") - (source[end] == "}")
        end += 1
    return source[start:end]


def test_t6031_passive_stop_setup_and_wake(tmp_path):
    s2r_src = (REPO / "src/sptm_virt_s2r.c").read_text()
    soc_hdr = (REPO / "src/sptm_virt_s2r_soc.h").read_text().replace('#include "types.h"', "")
    bodies = "\n\n".join([
        _extract_fn(s2r_src, "static bool s2r_hook("),
        _extract_fn(s2r_src, "static void s2r_passive_setup("),
        _extract_fn(s2r_src, "void sptm_virt_s2r_wake_trap("),
    ])

    harness = r'''
#include <assert.h>
#include <setjmp.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

/* As on the target: macOS makes uint64_t unsigned long long, which the
 * tracer's %lx formats reject under -Werror. */
typedef unsigned long u64;
typedef long s64;
typedef uint32_t u32;
typedef uint16_t u16;
typedef uint8_t u8;

#define BIT(n)        (1ULL << (n))
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#define UNUSED(x)     ((void)(x))
#define min(a, b)     (((a) < (b)) ? (a) : (b))

#define SPTM_VIRT_S2R          BIT(0)
#define SPTM_VIRT_S2R_GO       BIT(1)
#define SPTM_VIRT_S2R_FULL     BIT(2)
#define SPTM_VIRT_S2R_COPROC   BIT(3)
#define SPTM_VIRT_S2R_DROP_USB BIT(4)
#define SPTM_VIRT_S2R_MEM      BIT(8)

#define S2R_RING_BYTES_BIG (64UL << 20)
#define S2R_ARM_AFTER_S    45U

''' + soc_hdr + r'''

struct exc_info {
    u64 elr;
};

struct aic_stub {
    u64 base;
    struct {
        u64 mask_set;
    } regs;
};

static struct aic_stub *aic = NULL;

static u64 sptm_virt_flags, sptm_virt_s2r_nrec;
static volatile u64 sptm_virt_s2r_head;
static void *sptm_virt_s2r_ring;
static u32 sptm_virt_s2r_pages, s2r_n_cp_pages;
static u32 sptm_virt_s2r_go_count, sptm_virt_s2r_crumbs, sptm_virt_s2r_live;
static u32 sptm_virt_s2r_wake_s;
static u64 sptm_virt_s2r_probe_at, sptm_virt_s2r_probe[4];
static bool sptm_virt_s2r_quiet = true;
static void *sptm_smp_crumbs;

static struct s2r_soc s2r_soc_adt;
static const struct s2r_soc *s2r_soc;
static bool s2r_go, s2r_keep_always, s2r_keep_released;
static u64 s2r_arm_at, s2r_twi_mask, s2r_commit_head, s2r_first_commit_head;
static volatile int s2r_timer_cpu = -1;
static volatile u64 s2r_wake_t, s2r_wake_head;
static volatile int s2r_wake_cpu = 0;
static volatile u32 s2r_wake_count = 1, s2r_wake_traps = 0, s2r_wake_mmio = 0;
static volatile bool s2r_wake_banner_done;
static bool s2r_wakerec_printed;
static u32 s2r_crumb_commits;

static u64 s2r_keep[4] = {0x292800448UL};
static u32 s2r_keep_shadow[4];
static bool s2r_keep_low[4], s2r_keep_told[4];
static int s2r_nkeep = 1;
static u64 fake_cntpct = 1000000;
static u64 fake_keep_hw = 0xff;
static u32 fake_wake_words[16];
static int wake_reads_count;
static u64 wake_read_addrs[32];
static int markers_wakesrc;
static u64 wakesrc_args[16];

static int stop_calls, commit_calls, core_sleeps_calls, keep_setup_calls;
static int coproc_calls, coproc_mem_true_calls;
static int mmio_writes, wd2_stop_calls, capture_calls;
static u64 last_stop_addr, last_stop_val;
static jmp_buf stop_jmp;

static u64 mrs_val(int which) { return which ? 24000000ULL : fake_cntpct; }
#define CNTPCT_EL0   0
#define CNTFRQ_EL0   1
#define CNTP_CTL_EL0 2
#define CNTV_CTL_EL0 3
#define mrs(r)       mrs_val(r)
#define msr(r, v)    do { (void)(r); (void)(v); } while (0)
#define sysop(x)     do { (void)(x); } while (0)

static int smp_id(void) { return 0; }
static int s2r_keep_idx(u64 a) { return (s2r_nkeep && (a & ~3UL) == s2r_keep[0]) ? 0 : -1; }
static bool s2r_report_off(u64 a) { UNUSED(a); return false; }
static bool s2r_armed(void) { return s2r_arm_at && fake_cntpct >= s2r_arm_at; }
static bool s2r_take(volatile u32 *n) { UNUSED(n); return false; }
static bool s2r_is_mbox(const char *w) { UNUSED(w); return false; }
static void s2r_clean(const volatile void *p, size_t n) { UNUSED(p); UNUSED(n); }
static void s2r_crumb(u32 v) { UNUSED(v); }
static void s2r_crumb_at(int slot, u32 v) { UNUSED(slot); UNUSED(v); }
static void s2r_aic_dump(const char *w) { UNUSED(w); }
static void s2r_regs_snapshot(const char *tag) { UNUSED(tag); }
static void s2r_dcp_watch(u64 a, u64 *v, int w) { UNUSED(a); UNUSED(v); UNUSED(w); }
static void s2r_probe_one(u64 a) { UNUSED(a); }
static void s2r_cpustart_watch(struct exc_info *ctx, u64 a, u64 v) {
    UNUSED(ctx); UNUSED(a); UNUSED(v);
}
static void s2r_wakerec_fallback(void) {}
static void s2r_wakerec_pump(void) {}
static void s2r_rw128(u64 a, u64 *v, bool w) { UNUSED(a); UNUSED(v); UNUSED(w); }
static void sptm_virt_rg_disarm(void) {}
static void s2r_rtc_arm(void) {}
static void iodev_console_flush(void) {}
static void write32(u64 a, u32 v) { UNUSED(a); UNUSED(v); }

static u32 read32(u64 a) {
    if (a == s2r_keep[0])
        return (u32)fake_keep_hw;
    if (s2r_soc && s2r_soc->nub_wake_status &&
        a >= s2r_soc->nub_wake_status && a < s2r_soc->nub_wake_status + 64) {
        u32 idx = (u32)((a - s2r_soc->nub_wake_status) / 4);
        if (wake_reads_count < 32)
            wake_read_addrs[wake_reads_count++] = a;
        return fake_wake_words[idx];
    }
    return 0;
}

static void sptm_virt_s2r_note(struct exc_info *ctx, u64 a, u64 v, bool w, int wi) {
    UNUSED(ctx); UNUSED(a); UNUSED(v); UNUSED(w); UNUSED(wi);
}

static void s2r_marker(const char *tag, u64 arg) {
    if (!strcmp(tag, "WAKESRC") && markers_wakesrc < 16)
        wakesrc_args[markers_wakesrc++] = arg;
}

static void sptm_virt_rg_stop_wd2(void) { wd2_stop_calls++; }

static void __attribute__((noreturn)) s2r_stop_before_timer(struct exc_info *ctx, u64 a, u64 v) {
    UNUSED(ctx);
    stop_calls++;
    last_stop_addr = a;
    last_stop_val = v;
    longjmp(stop_jmp, 1);
}

static void s2r_commit(void) { commit_calls++; }
static void s2r_core_sleeps(void) { core_sleeps_calls++; }

static void sptm_virt_mmio_rw(u64 a, u64 *v, bool w, int wi) {
    UNUSED(a); UNUSED(v); UNUSED(wi);
    if (w)
        mmio_writes++;
}

static const char *s2r_page_name(u64 page, bool *first) {
    *first = false;
    if (page == 0x2a05c4000UL)
        return "s2r-timer";
    if (page == 0x2a05cc000UL)
        return "pmgr-aon-pst";
    if (page == 0x292888000UL)
        return "pmgr-soc-misc";
    if (page == 0x292818000UL)
        return "pmgr-cluster-ctl";
    return "other";
}

static bool s2r_ring_alloc(u64 bytes) {
    sptm_virt_s2r_nrec = bytes / 32;
    sptm_virt_s2r_ring = (void *)0x900000000UL;
    return true;
}

static bool s2r_hook_capture(const struct s2r_trace_blk *b) {
    capture_calls++;
    sptm_virt_s2r_pages += (u32)(b->size / 0x4000);
    return true;
}

static void s2r_t6050_coproc(bool mem) {
    coproc_calls++;
    if (mem)
        coproc_mem_true_calls++;
}

static void s2r_keep_setup(void) { keep_setup_calls++; }

''' + bodies + r'''

int main(void)
{
    memset(&s2r_soc_adt, 0, sizeof(s2r_soc_adt));
    s2r_soc_adt.passive = true;
    s2r_soc_adt.stop_timer = 0x2a05c4000UL;
    s2r_soc_adt.aon_pst = (struct s2r_blk){0x2a05c0000UL, 0x14000};
    s2r_soc_adt.nub_wake_status = 0x2a0004030UL;
    s2r_soc_adt.nub_wake_words = 9;
    s2r_soc_adt.n_trace = 2;
    s2r_soc_adt.trace[0] = (struct s2r_trace_blk){0x292800000UL, 0x4000, 0x4000, "pmgr-ps"};
    s2r_soc_adt.trace[1] = (struct s2r_trace_blk){0x2a05c4000UL, 0x4000, 0x4000, "s2r-timer"};
    s2r_soc = &s2r_soc_adt;

    /* 1. Passive setup strips GO, DROP_USB and MEM, never calls s2r_t6050_coproc(true),
     *    arms s2r_arm_at on s2r-timer, and keeps CDC debug-link domains. */
    u64 all_flags = SPTM_VIRT_S2R | SPTM_VIRT_S2R_FULL | SPTM_VIRT_S2R_COPROC |
                    SPTM_VIRT_S2R_GO | SPTM_VIRT_S2R_DROP_USB | SPTM_VIRT_S2R_MEM;
    sptm_virt_flags = all_flags;
    s2r_passive_setup(true, all_flags);
    assert((sptm_virt_flags & (SPTM_VIRT_S2R_GO | SPTM_VIRT_S2R_DROP_USB | SPTM_VIRT_S2R_MEM)) == 0);
    assert((sptm_virt_flags & (SPTM_VIRT_S2R | SPTM_VIRT_S2R_FULL | SPTM_VIRT_S2R_COPROC)) ==
           (SPTM_VIRT_S2R | SPTM_VIRT_S2R_FULL | SPTM_VIRT_S2R_COPROC));
    assert(coproc_calls == 1 && coproc_mem_true_calls == 0);
    assert(keep_setup_calls == 1 && s2r_keep_always);
    assert(capture_calls == 2 && s2r_arm_at != 0);

    /* Advance past the arming delay. */
    struct exc_info ctx = {.elr = 0x1000};
    fake_cntpct = s2r_arm_at + 100;
    assert(s2r_armed());

    /* 2. Armed 32-bit write of 1 to 0x2a05c4000 stops before commit (PRECOMMIT STOP). */
    u64 v = 1;
    if (setjmp(stop_jmp) == 0) {
        s2r_hook(&ctx, 0x2a05c4000UL, &v, true, 2);
        assert(0 && "expected s2r_stop_before_timer");
    }
    assert(stop_calls == 1 && wd2_stop_calls == 1);
    assert(last_stop_addr == 0x2a05c4000UL && last_stop_val == 1);
    assert(mmio_writes == 0 && commit_calls == 0 && core_sleeps_calls == 0);

    /* 3. Same 32-bit write of 1 to 0x2a05cc000 (alias mod 0x8000) and 64-bit write of 1 to
     *    0x2a05c4000 are performed with no stop. */
    v = 1;
    assert(s2r_hook(&ctx, 0x2a05cc000UL, &v, true, 2));
    v = 1;
    assert(s2r_hook(&ctx, 0x2a05c4000UL, &v, true, 3));
    assert(stop_calls == 1 && mmio_writes == 2);
    assert(commit_calls == 0 && core_sleeps_calls == 0);

    /* 4. Writes to pmgr-soc-misc and pmgr-cluster-ctl never trigger s2r_core_sleeps or
     *    s2r_commit on passive, even if armed under those block names. */
    v = 1;
    assert(s2r_hook(&ctx, 0x292888000UL, &v, true, 2));
    v = 0;
    assert(s2r_hook(&ctx, 0x292818000UL, &v, true, 2));
    assert(mmio_writes == 4 && stop_calls == 1);
    assert(commit_calls == 0 && core_sleeps_calls == 0);

    /* 5. Wake trap reads each of the 9 T6031 wake-status words (+0x30..+0x50) exactly once. */
    memset(fake_wake_words, 0, sizeof(fake_wake_words));
    fake_wake_words[0] = 0x1;
    fake_wake_words[8] = 0x2000;
    s2r_wake_t = 100;
    s2r_wake_banner_done = false;
    wake_reads_count = markers_wakesrc = 0;
    sptm_virt_s2r_wake_trap(0, 0, false);
    assert(wake_reads_count == 9);
    for (int i = 0; i < 9; i++)
        assert(wake_read_addrs[i] == 0x2a0004030UL + 4UL * (u64)i);
    assert(markers_wakesrc == 2);
    assert(wakesrc_args[0] == ((0ULL << 32) | 0x1ULL));
    assert(wakesrc_args[1] == ((8ULL << 32) | 0x2000ULL));

    /* 6. Sibling 8-word wake trap reads each of its 8 words (+0x28..+0x44) exactly once. */
    s2r_soc_adt.nub_wake_status = 0x308004028UL;
    s2r_soc_adt.nub_wake_words = 8;
    s2r_wake_banner_done = false;
    wake_reads_count = markers_wakesrc = 0;
    sptm_virt_s2r_wake_trap(0, 0, false);
    assert(wake_reads_count == 8);
    assert(wake_read_addrs[0] == 0x308004028UL && wake_read_addrs[7] == 0x308004044UL);
    assert(markers_wakesrc == 1);

    return 0;
}
'''

    exe = tmp_path / "t6031_passive_stop"
    subprocess.run(
        [*host_cc(), "-std=gnu11", "-Wall", "-Wextra", "-Werror",
         "-Wno-unused-parameter", "-Wno-unused-function", "-x", "c", "-", "-o", str(exe)],
        input=harness, text=True, check=True,
    )
    subprocess.run([str(exe)], check=True)
