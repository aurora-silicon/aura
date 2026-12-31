# SPDX-License-Identifier: GPL-2.0-only
"""Exercise the post-M4 live ANS handoff state machine across stages.

Covers storage-gated post-M4 SoCs (T6050, T8142) alongside T6040, T8132, T8140, and T8152
(nvme-secure-reg-layout):
- Stage 1 -> Stage 2 -> U-Boot (embedded payload: Stage 2 skips nvme_init(), reserves live SART)
- Stage 1 -> Stage 2 (boot=) -> Linux (Stage 2 adopts live, keeps running for Linux)
- Stage 1 -> Stage 2 adopted controller setup failure (disable, enable, CREATE_CQ, CREATE_SQ) ->
  single storage-gate recovery cycle; a second failure, a failed power off and T6040 (no start
  from off) keep the queues and need a reboot
- Older Stage 1 (nvme.sart=, ANS off) -> Stage 2: single pcie_ans_power_on() and
  nvme_session_from_off guard on stage-to-stage handoff vs U-Boot/Linux keep-running
- Stage 1 aura-proxy window timeout -> same-stage live re-adoption
- Quiesce handoff (nvme_quiesce_for_next) and non-live SoCs (T8132, T8140, T8142, T8152); T8142
  still adopts a session that an older stage handed on live
"""

import os
from pathlib import Path
import subprocess

from host_compiler import host_cc


def _extract_nvme(source: str) -> tuple[str, str]:
    declarations = source[source.index("#define NVME_TIMEOUT"):source.index(
        "static u64 nvme_read64_lo_hi")]
    for decl in (
        "static bool nvme_multi_enabled",
        "static bool nvme_multi_verified",
        "static u64 *nvme_prp_list",
        "static u8 *nvme_verify_bounce",
    ):
        assert declarations.count(decl) == 1
        declarations = declarations.replace(
            decl, decl.replace("static ", "static __attribute__((unused)) ", 1))
    qregs = source[source.index("static u64 nvme_qreg(u32 reg)"):source.index(
        "static void nvme_log_entry_state")]
    qregs += source[source.index("/* Empty, as a controller that was just enabled"):source.index(
        "static bool alloc_queue(")]
    power = source[source.index("/* The ADT describes a post-M4 ANS"):source.index(
        "/* A write or flush, timed:")]
    init = source[source.index("/* Nothing at all arrives in ANS's mailbox"):source.index(
        "void nvme_ensure_shutdown(void)")]
    sleep_reset = source[source.index("static bool nvme_ans_sleep_and_reset(void)"):source.index(
        "static bool nvme_exec_command(")]
    handoff = source[source.index("/*\n * Post-M4: an earlier stage powered ANS off"):source.index(
        "bool nvme_flush(")]
    return declarations + "\n" + qregs, sleep_reset + "\n" + power + "\n" + init + "\n" + handoff


HARNESS = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef uint64_t u64;
typedef int asc_dev_t;
typedef int rtkit_dev_t;
typedef int sart_dev_t;
struct sart_entry {
    u8 index, flags;
    u64 paddr, size;
};
struct asc_message {
    u64 msg0;
    u32 msg1;
};

#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#define min(a, b) ((a) < (b) ? (a) : (b))
#define static_assert _Static_assert
#define BIT(n) (1ULL << (n))
#define GENMASK(h, l) ((BIT((h) + 1) - 1) & ~(BIT(l) - 1))
#define FIELD_GET(mask, value) (((value) & (mask)) >> __builtin_ctzll(mask))
#define FIELD_PREP(mask, value) (((u64)(value) << __builtin_ctzll(mask)) & (mask))
#define PMGR_DIE_ID GENMASK(31, 28)
#define USEC_PER_SEC 1000000
#define ADT_GETPROP(...) (-1)

#define T8132 0x8132
#define T8140 0x8140
#define T8142 0x8142
#define T8152 0x8152
#define T6040 0x6040
#define T6041 0x6041
#define T6050 0x6050

static u32 chip_id = T6050;
static void *adt;
static u64 get_ticks(void) { return 0; }
static u64 ticks_to_msecs(u64 ticks) { return ticks; }

/* Persistent hardware model surviving across simulated Aura stage transitions. */
static bool hw_ans_powered = true;
static bool hw_cpu_running = true;
/* ANS's gate: forced on by iBoot, automatic after a power cycle or pcie_ans_power_auto(). */
static bool hw_ans_auto = false;
static bool hw_secure_reg_layout = false;
static u32 hw_cc = 0;
static u32 hw_csts = 0;
static u32 hw_boot_status = 0xde71ce55;
static u64 hw_nvmmu_asq_base = 0;
static u32 hw_max_pend_cmds = 0;
static u64 hw_ioq_cmds = 0;
static u64 hw_ioq_cqes = 0;
static struct sart_entry hw_sart[4];
static int hw_sart_cnt = 2;

/* Per-test counters and fault injection. */
enum setup_step { STEP_NONE, STEP_DISABLE, STEP_ENABLE, STEP_CREATE_CQ, STEP_CREATE_SQ, STEP_CNT };
static enum setup_step fail_step;
static int fail_times;
static bool fail_with_status, fail_power_off;
static bool step_fails(enum setup_step step)
{
    if (fail_step != step || !fail_times)
        return false;
    fail_times--;
    return true;
}
static int boots, warm_boots, power_offs, power_ons, suspends, ctrl_shutdowns, quiesces,
    queue_frees, ioq_clears, delete_sq_cmds, delete_cq_cmds;
static int asc_obj, rtkit_obj, sart_obj;
static void *allocs[64];
static unsigned alloc_cnt;

static void hw_reset(u32 chip)
{
    chip_id = chip;
    hw_ans_powered = true;
    hw_cpu_running = true;
    hw_ans_auto = false;
    hw_secure_reg_layout = (chip == T8152);
    hw_cc = 0;
    hw_csts = 0;
    hw_boot_status = 0xde71ce55;
    hw_nvmmu_asq_base = 0;
    hw_max_pend_cmds = 0;
    hw_ioq_cmds = 0;
    hw_ioq_cqes = 0;
    hw_sart_cnt = 2;
    hw_sart[0] = (struct sart_entry){.index = 0, .flags = 0xff, .paddr = 0x801000000ULL, .size = 0x40000};
    hw_sart[1] = (struct sart_entry){.index = 1, .flags = 0xff, .paddr = 0x801040000ULL, .size = 0x10000};
    fail_step = STEP_NONE;
    fail_times = 0;
    fail_with_status = fail_power_off = false;
    boots = warm_boots = power_offs = power_ons = suspends = ctrl_shutdowns = quiesces = 0;
    queue_frees = ioq_clears = delete_sq_cmds = delete_cq_cmds = 0;
}

static void free_all_allocs(void)
{
    for (unsigned i = 0; i < alloc_cnt; i++)
        free(allocs[i]);
    alloc_cnt = 0;
}

@DECLS@

static int adt_path_offset(void *a, const char *p) { (void)a; (void)p; return 1; }
static int adt_path_offset_trace(void *a, const char *p, int *trace)
{
    (void)a;
    (void)p;
    trace[0] = 1;
    trace[1] = 0;
    return 1;
}
static const void *adt_getprop(void *a, int n, const char *p, u32 *len)
{
    (void)a;
    (void)n;
    if (!strcmp(p, "nvme-secure-bar")) {
        if (len)
            *len = 0;
        return hw_secure_reg_layout ? NULL : &asc_obj;
    }
    if (len)
        *len = 0;
    return NULL;
}
static const void *adt_get_property(void *a, int n, const char *p)
{
    (void)a;
    (void)n;
    if (!strcmp(p, "nvme-secure-bar"))
        return hw_secure_reg_layout ? NULL : &asc_obj;
    if (!strcmp(p, "nvme-secure-reg-layout"))
        return hw_secure_reg_layout ? &asc_obj : NULL;
    return NULL;
}
static bool adt_is_compatible(void *a, int n, const char *p)
{
    (void)a;
    (void)n;
    (void)p;
    return true;
}
static int adt_get_reg(void *a, int *path, const char *p, int i, u64 *base, u64 *size)
{
    (void)a;
    (void)path;
    (void)p;
    if (chip_id == T6050) {
        *base = i == 3 ? 0x508cc0000ULL : 0x548cc0000ULL;
        if (size)
            *size = i == 3 ? 0x60000 : 0x10000;
    } else if (chip_id == T8142) {
        *base = i == 3 ? 0x485cc0000ULL : 0x4c5cc0000ULL;
        if (size)
            *size = i == 3 ? 0x60000 : 0x10000;
    } else if (chip_id == T8140) {
        *base = i == 3 ? 0x38dcc0000ULL : 0x3cdcc0000ULL;
        if (size)
            *size = i == 3 ? 0x60000 : 0x10000;
    } else if (chip_id == T8152) {
        *base = 0x385cc0000ULL;
        if (size)
            *size = 0x60000;
    } else {
        *base = i == 3 ? 0x485cc0000ULL : 0x4c5cc0000ULL;
        if (size)
            *size = i == 3 ? 0x60000 : 0x10000;
    }
    return 0;
}

static asc_dev_t *asc_init(const char *path) { (void)path; return &asc_obj; }
static void asc_free(asc_dev_t *a) { (void)a; }
static bool asc_cpu_running(asc_dev_t *a) { (void)a; assert(hw_ans_powered); return hw_cpu_running; }
static u32 asc_cpu_status(asc_dev_t *a) { (void)a; return 0x6a; }
static void asc_cpu_stop(asc_dev_t *a) { (void)a; hw_cpu_running = false; }
static void asc_i2a_enable(asc_dev_t *a, bool on) { (void)a; (void)on; }
static bool asc_recv(asc_dev_t *a, struct asc_message *m) { (void)a; (void)m; return false; }

static sart_dev_t *sart_init(const char *path)
{
    (void)path;
    assert(hw_ans_powered && "sart_init touched SART while ANS is powered off");
    return &sart_obj;
}
static void sart_free(sart_dev_t *s) { (void)s; }
static void sart_release(sart_dev_t *s) { (void)s; }
static int sart_get_entries(sart_dev_t *s, struct sart_entry *e, int max)
{
    (void)s;
    assert(hw_ans_powered);
    int n = min(max, hw_sart_cnt);
    memcpy(e, hw_sart, (size_t)n * sizeof(*e));
    return n;
}
static bool sart_set_entries(sart_dev_t *s, const struct sart_entry *e, int n)
{
    (void)s;
    assert(hw_ans_powered);
    hw_sart_cnt = min(n, (int)ARRAY_SIZE(hw_sart));
    memcpy(hw_sart, e, (size_t)hw_sart_cnt * sizeof(*e));
    return true;
}

static rtkit_dev_t *rtkit_init(const char *name, asc_dev_t *a, void *d, void *i,
                               sart_dev_t *s, bool sram)
{
    (void)name;
    (void)a;
    (void)d;
    (void)i;
    (void)s;
    (void)sram;
    return &rtkit_obj;
}
static void rtkit_free(rtkit_dev_t *r) { (void)r; }
static bool rtkit_boot(rtkit_dev_t *r) { (void)r; boots++; hw_cpu_running = true; return true; }
static bool rtkit_boot_bounded(rtkit_dev_t *r, u32 t) { assert(t); return rtkit_boot(r); }
static bool rtkit_boot_timed(rtkit_dev_t *r, u32 t) { (void)r; (void)t; assert(0); return false; }
static bool rtkit_boot_warm(rtkit_dev_t *r, u32 mask)
{
    (void)mask;
    assert(r && hw_ans_powered);
    warm_boots++;
    hw_cpu_running = true;
    hw_boot_status = 0xde71ce55;
    return true;
}
static bool rtkit_idle(rtkit_dev_t *r) { assert(r); hw_cpu_running = false; return true; }
static bool rtkit_idle_late(rtkit_dev_t *r) { (void)r; return false; }
static bool rtkit_idle_wait(rtkit_dev_t *r, u32 t) { (void)r; (void)t; return false; }
static bool rtkit_quiesce_timed(rtkit_dev_t *r, u32 us) { assert(r && us); quiesces++; return true; }
static bool rtkit_sleep(rtkit_dev_t *r) { (void)r; hw_cpu_running = false; return true; }
static void rtkit_stop(rtkit_dev_t *r) { (void)r; hw_cpu_running = false; }
static bool rtkit_has_owned_buffers(const rtkit_dev_t *r) { (void)r; return false; }
static bool rtkit_no_hello(const rtkit_dev_t *r) { (void)r; return false; }
static bool rtkit_silent_after_power_wait(rtkit_dev_t *r) { (void)r; return false; }
static bool rtkit_crashed_in_warm_start(const rtkit_dev_t *r) { (void)r; return false; }
static bool rtkit_can_recv(rtkit_dev_t *r) { (void)r; return false; }

static int pmgr_power_is_on(int die, const char *name)
{
    (void)die;
    /* Under automatic power management ANS is idle, so not actually on, whenever it is asked. */
    if (!strcmp(name, "ANS"))
        return hw_ans_powered && !hw_ans_auto;
    return -1;
}
static int pmgr_power_is_requested(int die, const char *name)
{
    (void)die;
    return !strcmp(name, "ANS") ? hw_ans_powered : -1;
}
static void pmgr_reset(u8 die, const char *name) { (void)die; (void)name; }
static int pmgr_reset_held(int die, const char *name) { (void)die; (void)name; return 0; }

static int pcie_ans_power_off(void)
{
    power_offs++;
    if (fail_power_off)
        return -1;
    hw_ans_powered = false;
    hw_cpu_running = false;
    hw_cc = 0;
    hw_csts = 0;
    hw_boot_status = 0;
    hw_nvmmu_asq_base = 0;
    hw_max_pend_cmds = 0;
    hw_sart_cnt = 0;
    return 0;
}
static int pcie_ans_power_on(void)
{
    power_ons++;
    hw_ans_powered = true;
    hw_ans_auto = true;
    return 0;
}
static int pcie_ans_power_auto(void)
{
    assert(chip_id == T6050 || chip_id == T8142);
    assert(hw_ans_powered && hw_cpu_running && (hw_csts & NVME_CSTS_RDY));
    hw_ans_auto = true;
    return 0;
}

static u64 timeout_calculate(u32 usec) { (void)usec; return 0; }
static bool timeout_expired(u64 t) { (void)t; return true; }
static int poll32(u64 a, u32 mask, u32 value, unsigned timeout)
{
    (void)a;
    (void)mask;
    (void)value;
    (void)timeout;
    return 0;
}

static void nvme_log_entry_state(bool running) { (void)running; }
static void nvme_poll_syslog(void) {}

static bool alloc_queue(struct nvme_queue *q)
{
    memset(q, 0, sizeof(*q));
    q->tcbs = allocs[alloc_cnt++] = calloc(NVME_QUEUE_SIZE, sizeof(*q->tcbs));
    q->cmds = allocs[alloc_cnt++] = calloc(NVME_QUEUE_SIZE, sizeof(*q->cmds));
    q->cqes = allocs[alloc_cnt++] = calloc(NVME_QUEUE_SIZE, sizeof(*q->cqes));
    reset_queue(q);
    return true;
}
static void free_queue(struct nvme_queue *q) { (void)q; queue_frees++; }

static u32 read32(u64 addr)
{
    assert(hw_ans_powered);
    if (addr == nvme_base + NVME_BOOT_STATUS)
        return hw_boot_status;
    if (addr == nvme_base + NVME_CC)
        return hw_cc;
    if (addr == nvme_base + NVME_CSTS)
        return hw_csts;
    if (addr == nvme_qreg(NVME_MAX_PEND_CMDS_CTRL))
        return hw_max_pend_cmds;
    return 0;
}
static u64 nvme_read64_lo_hi(u64 addr)
{
    assert(hw_ans_powered);
    if (addr == nvmmu_base + NVMMU_ASQ_BASE)
        return hw_nvmmu_asq_base;
    if (addr == nvme_base + NVME_CAP)
        return 0;
    return 0;
}
static void write32(u64 addr, u32 value)
{
    assert(hw_ans_powered);
    if (addr == nvme_qreg(NVME_MAX_PEND_CMDS_CTRL))
        hw_max_pend_cmds = value;
}
static void set32(u64 addr, u32 value) { (void)addr; (void)value; assert(hw_ans_powered); }
static void mask32(u64 addr, u32 clear, u32 set)
{
    assert(hw_ans_powered);
    if (addr == nvme_base + NVME_CC)
        hw_cc = (hw_cc & ~clear) | set;
}
static void write64_lo_hi(u64 addr, u64 value)
{
    assert(hw_ans_powered);
    if (addr == nvmmu_base + NVMMU_ASQ_BASE)
        hw_nvmmu_asq_base = value;
    else if (addr == nvme_qreg(NVME_IOQ_CMDS)) {
        hw_ioq_cmds = value;
        if (!value)
            ioq_clears++;
    } else if (addr == nvme_qreg(NVME_IOQ_CQES)) {
        hw_ioq_cqes = value;
        if (!value)
            ioq_clears++;
    }
}
static bool nvme_ctrl_disable(void)
{
    hw_cc &= ~NVME_CC_EN;
    if (step_fails(STEP_DISABLE))
        return false;
    hw_csts &= ~NVME_CSTS_RDY;
    return true;
}
static bool nvme_ctrl_enable(void)
{
    hw_cc |= NVME_CC_EN;
    if (step_fails(STEP_ENABLE))
        return false;
    hw_csts |= NVME_CSTS_RDY;
    return true;
}
static bool nvme_ctrl_shutdown(void)
{
    ctrl_shutdowns++;
    return true;
}
static bool nvme_ctrl_suspend(void)
{
    suspends++;
    return true;
}
static bool nvme_exec_command(struct nvme_queue *q, struct nvme_command *cmd, u64 *result)
{
    (void)result;
    if (q->failed)
        return false;
    if (cmd->opcode == NVME_ADMIN_CMD_CREATE_CQ) {
        /* The controller was just enabled: it completes into entry 0 with phase 1. */
        assert(q == &adminq && !q->cq_head && q->cq_phase == 1);
        for (int i = 0; i < NVME_QUEUE_SIZE; i++)
            assert(!q->cqes[i].status && !q->cmds[i].opcode);
    }
    if ((cmd->opcode == NVME_ADMIN_CMD_CREATE_CQ && step_fails(STEP_CREATE_CQ)) ||
        (cmd->opcode == NVME_ADMIN_CMD_CREATE_SQ && step_fails(STEP_CREATE_SQ))) {
        /* Rejected with a status, or never answered: that queue takes no more commands. */
        q->cmds[0] = *cmd;
        if (fail_with_status)
            q->cqes[q->cq_head++].status = 2 << 1 | q->cq_phase;
        else
            q->failed = true;
        return false;
    }
    if (cmd->opcode == NVME_ADMIN_CMD_CREATE_CQ)
        q->cqes[q->cq_head++].status = q->cq_phase;
    if (cmd->opcode == NVME_ADMIN_CMD_DELETE_SQ)
        delete_sq_cmds++;
    else if (cmd->opcode == NVME_ADMIN_CMD_DELETE_CQ)
        delete_cq_cmds++;
    return true;
}

bool nvme_io_failed(void) { return nvme_reboot_required || ioq.failed || adminq.failed; }

@FUNCS@

/* Simulate entering a freshly chainloaded Aura stage (clean .bss, optional nvme.sart=). */
static void enter_next_stage(const char *sart_var)
{
    nvme_initialized = false;
    nvme_secure_regs = false;
    nvme_reboot_required = false;
    nvme_sart_saved_cnt = 0;
    memset(nvme_sart_saved, 0, sizeof(nvme_sart_saved));
    nvme_wrote = false;
    nvme_keep_running_for_linux = false;
    nvme_quiesce_for_next = false;
    nvme_session_from_off = false;
    nvme_handed_on_live = false;
    nvme_asc = NULL;
    nvme_rtkit = NULL;
    nvme_sart = NULL;
    nvme_base = nvmmu_base = nvme_lsq_base = 0;
    memset(&adminq, 0, sizeof(adminq));
    memset(&ioq, 0, sizeof(ioq));
    if (sart_var) {
        assert(!strncmp(sart_var, "nvme.sart=", 10));
        assert(nvme_set_sart_var(sart_var + 10));
    }
}

/* 1. Stage 1 -> Stage 2 -> U-Boot (embedded payload, no boot=) on storage-gated SoCs. */
static void test_stage1_stage2_uboot(u32 chip)
{
    hw_reset(chip);
    enter_next_stage(NULL);

    /* Stage 1: iBoot left ANS running, no Aura queue setup yet. */
    assert(nvme_init());
    assert(boots == 1 && warm_boots == 0 && power_offs == 0 && power_ons == 0);
    assert(!nvme_session_from_off);

    /* chainload_load() asks nvme_sart_var() BEFORE nvme_shutdown(): must NOT emit nvme.sart=. */
    assert(nvme_sart_var() == NULL);
    struct sart_entry e[4];
    bool off = true;
    assert(nvme_sart_entries(e, 4, &off) == 0 && !off);

    /* Stage 1 nvme_shutdown(): deletes I/O queues, clears IOQ regs, hands ANS on LIVE. */
    assert(nvme_shutdown());
    assert(!nvme_initialized && nvme_handed_on_live && !nvme_reboot_required);
    assert(delete_sq_cmds == 1 && delete_cq_cmds == 1 && ioq_clears == 2);
    assert(power_offs == 0 && suspends == 0 && ctrl_shutdowns == 0 && queue_frees == 0);
    assert(hw_ans_powered && hw_cpu_running && (hw_cc & NVME_CC_EN) && (hw_csts & NVME_CSTS_RDY));
    assert(hw_nvmmu_asq_base != 0 && hw_ioq_cmds == 0 && hw_ioq_cqes == 0);
    assert(nvme_sart_var() == NULL);
    /* This stage may be the last to look at ANS, so its gate is already automatic. */
    assert(hw_ans_auto);

    /* Stage 2 (embedded U-Boot): no nvme.sart= arrived -> skips nvme_init() completely! */
    enter_next_stage(NULL);
    assert(!nvme_post_m4_passed_off());
    assert(nvme_shutdown()); /* no-op */
    /* kboot_prepare_dt() reserves live SART entries with ans_off == false (no apple,sart-entries). */
    off = true;
    assert(nvme_sart_entries(e, 4, &off) == 2 && !off);
    assert(e[0].paddr == 0x801000000ULL && e[1].paddr == 0x801040000ULL);
    /* Hardware stays untouched and ready for U-Boot adoption + pcie_t6050_init() storage_check(). */
    assert(hw_ans_powered && hw_cpu_running && hw_boot_status == NVME_BOOT_STATUS_OK);
    assert((hw_cc & NVME_CC_EN) && (hw_csts & NVME_CSTS_RDY));
    assert(power_offs == 0 && power_ons == 0 && warm_boots == 0);
    free_all_allocs();
}

/* A stage that hands its session on live. T8142's only did so before it went back to powering off. */
static void stage_hands_on_live(u32 chip)
{
    chip_id = chip == T8142 ? T6050 : chip;
    assert(nvme_init());
    assert(nvme_shutdown());
    assert(nvme_handed_on_live && hw_ans_powered);
    chip_id = chip;
}

/* 2. Stage 1 -> Stage 2 (boot=) -> Linux on storage-gated SoCs. */
static void test_stage1_stage2_boot_linux(u32 chip)
{
    hw_reset(chip);
    enter_next_stage(NULL);

    /* Stage 1 takes iBoot's session and hands it on live. */
    assert(nvme_init());
    char *sart_var = nvme_sart_var();
    assert(sart_var == NULL);
    assert(nvme_shutdown());
    assert(power_offs == 0 && power_ons == 0);

    /* Stage 2 (boot=): adopts the live session with zero power cycles and zero RTKit boots. A
     * Stage 1 that left ANS's gate forced on, as iBoot does, is put right here. */
    enter_next_stage(NULL);
    hw_ans_auto = false;
    assert(nvme_init());
    assert(hw_ans_auto);
    assert(boots == 1 && warm_boots == 0 && power_offs == 0 && power_ons == 0);
    assert(nvme_rtkit == NULL && !nvme_session_from_off);
    assert(hw_ioq_cmds != 0 && hw_ioq_cqes != 0);

    /* payload_run() sets nvme_keep_running_for_linux = true before kboot_prepare_dt(). */
    nvme_keep_running_for_linux = true;
    assert(nvme_keeping_for_linux());
    struct sart_entry e[4];
    bool off = true;
    /* kboot_prepare_dt() gets live SART entries with off == false (reserves them, no apple,sart-entries). */
    assert(nvme_sart_entries(e, 4, &off) == 2 && !off);

    /* main() nvme_shutdown(): leaves controller and RTKit running for Linux adoption. */
    assert(nvme_shutdown());
    assert(!nvme_initialized && !nvme_keep_running_for_linux && !nvme_handed_on_live);
    assert(power_offs == 0 && queue_frees == 0 && delete_sq_cmds == 1 && delete_cq_cmds == 1);
    assert(hw_ans_powered && hw_cpu_running && (hw_cc & NVME_CC_EN) && (hw_csts & NVME_CSTS_RDY));
    free_all_allocs();
}

/* 3. Stage 2's setup of an adopted controller fails -> single storage-gate recovery cycle. */
static void test_adopted_recovery_and_from_off_guard(u32 chip, enum setup_step step, bool status)
{
    for (int to_linux = 0; to_linux < 2; to_linux++) {
        hw_reset(chip);
        enter_next_stage(NULL);

        /* Stage 1 hands ANS on live. */
        stage_hands_on_live(chip);

        /* Stage 2 adopts, but one step of its setup fails once -> cycles off & warm-boots. */
        enter_next_stage(NULL);
        fail_step = step;
        fail_times = 1;
        fail_with_status = status;
        assert(nvme_init());
        assert(!fail_times && nvme_initialized && !nvme_reboot_required);
        assert(power_offs == 1 && power_ons == 1 && warm_boots == 1);
        /* A controller that is still enabled is shut down before the power off. */
        int stops = step != STEP_DISABLE;
        assert(suspends == (chip == T6050 ? stops : 0));
        assert(ctrl_shutdowns == (chip == T6050 ? 0 : stops));
        assert(nvme_session_from_off && !nvme_io_failed());
        assert(queue_frees == 0 && delete_cq_cmds == 1);
        assert(hw_ioq_cmds == (u64)ioq.cmds && hw_ioq_cqes == (u64)ioq.cqes);

        if (to_linux) {
            /* Linux / U-Boot handoff still leaves the recovered session running. */
            nvme_keep_running_for_linux = true;
            struct sart_entry e[4];
            bool off = true;
            assert(nvme_sart_entries(e, 4, &off) == 2 && !off);
            assert(nvme_shutdown());
            assert(power_offs == 1 && hw_ans_powered && hw_cpu_running);
        } else {
            /* Stage-to-stage handoff of a from-off session goes on powered off with nvme.sart=. */
            char *sart_var = nvme_sart_var();
            assert(sart_var != NULL);
            char saved[512];
            snprintf(saved, sizeof(saved), "%s", sart_var);
            assert(nvme_shutdown());
            assert(power_offs == 2 && !hw_ans_powered && queue_frees == 2);
            /* Next stage starts from off with a SINGLE pcie_ans_power_on() (no duplicate 70ms delay). */
            enter_next_stage(saved);
            assert(nvme_post_m4_passed_off());
            assert(nvme_init());
            assert(power_ons == 2 && warm_boots == 2 && nvme_session_from_off);
            assert(nvme_shutdown());
            assert(power_offs == 3 && !hw_ans_powered);
        }
        free_all_allocs();
    }
}

/* 3b. A setup failure that can't be recovered keeps the queues and refuses a handoff. */
static void test_adopted_setup_failure_preserved(u32 chip, enum setup_step step)
{
    /* 0: the restarted session fails too; 1: ANS doesn't power off; 2: T6040, never cycled. */
    for (int kind = 0; kind < 3; kind++) {
        hw_reset(kind == 2 ? T6040 : chip);
        enter_next_stage(NULL);
        stage_hands_on_live(chip_id);

        enter_next_stage(NULL);
        fail_step = step;
        fail_times = kind == 0 ? 2 : 1;
        fail_power_off = kind == 1;
        assert(!nvme_init());
        assert(!fail_times && !nvme_initialized && nvme_reboot_required && nvme_io_failed());
        assert(power_offs == (kind == 2 ? 0 : 1) && power_ons == (kind == 0));
        assert(warm_boots == (kind == 0) && queue_frees == 0);
        /* Nothing is tried again, and no other stage gets this one's queues. */
        assert(!nvme_init() && !nvme_shutdown());
        assert(power_offs == (kind == 2 ? 0 : 1) && queue_frees == 0);
        free_all_allocs();
    }
}

/* 4. Older Stage 1 (powered ANS off + nvme.sart=) -> new Stage 2: single power-on + origin guard. */
static void test_older_stage1_passed_off(u32 chip)
{
    hw_reset(chip);
    /* Simulate older Stage 1 having powered ANS off and passed nvme.sart= with 2 entries. */
    char sart_var[256];
    snprintf(sart_var, sizeof(sart_var), "nvme.sart=%016lx%016lx%016lx%016lx%016lx%016lx",
             (u64)0 << 8 | 0xff, 0x801000000ULL, 0x40000ULL,
             (u64)1 << 8 | 0xff, 0x801040000ULL, 0x10000ULL);
    pcie_ans_power_off();
    power_offs = 0;

    enter_next_stage(sart_var);
    assert(nvme_post_m4_passed_off());
    assert(nvme_init());
    /* Exactly ONE pcie_ans_power_on() call (entry check already powered ANS on). */
    assert(power_ons == 1 && warm_boots == 1 && boots == 0);
    assert(nvme_session_from_off);
    assert(!nvme_post_m4_passed_off());

    /* Chaining another Aura stage must NOT hand a from-off session on live. */
    assert(nvme_sart_var() != NULL);
    assert(nvme_shutdown());
    assert(power_offs == 1 && !hw_ans_powered && queue_frees == 2);
    free_all_allocs();
}

/* 4b. A live T8142 session from an older stage: adopted, then left to Linux or powered off. */
static void test_older_live_stage_t8142(void)
{
    for (int to_linux = 0; to_linux < 2; to_linux++) {
        hw_reset(T8142);
        enter_next_stage(NULL);
        stage_hands_on_live(T8142);

        enter_next_stage(NULL);
        hw_ans_auto = false;
        assert(nvme_init());
        assert(hw_ans_auto && !nvme_session_from_off && !power_offs && !power_ons && boots == 1);
        nvme_keep_running_for_linux = to_linux;
        char *sart_var = nvme_sart_var();
        assert((sart_var == NULL) == to_linux);
        assert(nvme_shutdown());
        assert(!nvme_handed_on_live && !nvme_reboot_required);
        assert(power_offs == !to_linux && hw_ans_powered == to_linux);
        free_all_allocs();
    }
}

/* 5. Stage 1 aura-proxy window timeout: live shutdown -> re-init adopts live -> live to Stage 2. */
static void test_stage1_aura_proxy_reinit(u32 chip)
{
    hw_reset(chip);
    enter_next_stage(NULL);

    assert(nvme_init());
    assert(boots == 1 && power_offs == 0);
    assert(nvme_shutdown());
    assert(nvme_handed_on_live && power_offs == 0 && hw_ans_powered);

    /* Proxy window ends with no host: Stage 1 calls nvme_init() again in the same stage. */
    assert(nvme_init());
    assert(!nvme_handed_on_live && !nvme_session_from_off);
    assert(boots == 1 && warm_boots == 0 && power_offs == 0 && power_ons == 0);
    assert(nvme_sart_var() == NULL);
    assert(nvme_shutdown());
    assert(nvme_handed_on_live && power_offs == 0 && hw_ans_powered);
    free_all_allocs();
}

/* 6. Quiesce request (nvme_quiesce_for_next) overrides live handoff on storage-gated SoCs. */
static void test_quiesce_overrides_live_handoff(u32 chip)
{
    hw_reset(chip);
    enter_next_stage(NULL);

    stage_hands_on_live(chip);
    enter_next_stage(NULL);
    assert(nvme_init());
    assert(nvme_rtkit == NULL);

    nvme_quiesce_for_next = true;
    assert(nvme_shutdown());
    assert(quiesces == 1 && power_offs == 0 && !nvme_handed_on_live && !nvme_initialized);
    assert(!(hw_cc & NVME_CC_EN));
    free_all_allocs();
}

/* 7. Non-live post-M4 SoCs (T8132, T8140, T8142) keep power-off; T8152 keeps quiesce. */
static void test_non_live_socs_unchanged(void)
{
    const u32 power_off_chips[] = {T8132, T8140, T8142};
    for (size_t i = 0; i < ARRAY_SIZE(power_off_chips); i++) {
        hw_reset(power_off_chips[i]);
        enter_next_stage(NULL);
        assert(nvme_init());
        char *sart_var = nvme_sart_var();
        assert(sart_var != NULL);
        assert(nvme_shutdown());
        assert(power_offs == 1 && !hw_ans_powered && !nvme_handed_on_live && queue_frees == 2);
        free_all_allocs();
    }

    /* T8152 (nvme-secure-reg-layout): stays quiesced, never hands on live or powers off. */
    hw_reset(T8152);
    enter_next_stage(NULL);
    assert(nvme_init());
    assert(nvme_secure_regs);
    assert(nvme_sart_var() == NULL);
    assert(nvme_shutdown());
    assert(quiesces == 1 && power_offs == 0 && !nvme_handed_on_live);
    free_all_allocs();
}

int main(void)
{
    const u32 storage_gated[] = {T6050, T8142};
    test_stage1_stage2_uboot(T6050);
    test_stage1_stage2_boot_linux(T6050);
    test_stage1_aura_proxy_reinit(T6050);
    for (size_t i = 0; i < ARRAY_SIZE(storage_gated); i++) {
        for (enum setup_step step = STEP_DISABLE; step < STEP_CNT; step++) {
            test_adopted_recovery_and_from_off_guard(storage_gated[i], step, false);
            if (step >= STEP_CREATE_CQ)
                test_adopted_recovery_and_from_off_guard(storage_gated[i], step, true);
            test_adopted_setup_failure_preserved(storage_gated[i], step);
        }
        test_older_stage1_passed_off(storage_gated[i]);
        test_quiesce_overrides_live_handoff(storage_gated[i]);
    }
    test_older_live_stage_t8142();
    test_non_live_socs_unchanged();
    return 0;
}
'''


def test_storage_gated_live_handoff_state_machine(tmp_path):
    source = Path(
        os.environ.get("NVME_SOURCE", Path(__file__).resolve().parents[2] / "src/nvme.c")
    ).read_text()
    decls, funcs = _extract_nvme(source)
    c = tmp_path / "nvme_live_handoff_host.c"
    c.write_text(HARNESS.replace("@DECLS@", decls).replace("@FUNCS@", funcs))
    exe = tmp_path / "nvme_live_handoff_host"
    subprocess.run(
        [
            *host_cc(),
            "-std=gnu11",
            "-Wall",
            "-Wextra",
            "-Werror",
            "-Wno-unused-function",
            "-Wno-unused-parameter",
            "-Wno-unused-variable",
            "-Wno-format",
            "-o",
            str(exe),
            str(c),
        ],
        check=True,
    )
    subprocess.run([str(exe)], check=True)
