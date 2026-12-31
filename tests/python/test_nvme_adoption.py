# SPDX-License-Identifier: GPL-2.0-only
"""Exercise queue lifetime on failures in the production ANS adoption path."""

from pathlib import Path
import os
import subprocess

from host_compiler import host_cc


def test_adopted_queue_lifetime(tmp_path):
    source = Path(os.environ.get("NVME_SOURCE", Path(__file__).resolve().parents[2] / "src/nvme.c")).read_text()
    declarations = source[source.index("#define NVME_TIMEOUT"):source.index("static u64 nvme_read64_lo_hi")]
    # nvme_init resets this data-path state, but the read path is outside this lifetime fixture.
    for declaration in ("static bool nvme_multi_enabled", "static bool nvme_multi_verified",
                        "static u64 *nvme_prp_list", "static u8 *nvme_verify_bounce"):
        assert declarations.count(declaration) == 1
        declarations = declarations.replace(declaration, declaration.replace(
            "static ", "static __attribute__((unused)) ", 1))
    # The queue register helpers, which place the registers for the secure layout too.
    qregs = source[source.index("static u64 nvme_qreg(u32 reg)"):source.index("static void nvme_log_entry_state")]
    # What a queue looks like to a controller that was just enabled.
    reset_queue = source[source.index("/* Empty, as a controller that was just enabled"):source.index("static bool alloc_queue(")]
    # The post-M4 power off and power on around a stage's use of ANS.
    power = source[source.index("/* The ADT describes a post-M4 ANS"):source.index("/* A write or flush, timed:")]
    # nvme_init(), with the handshake with an ANS running from iBoot just before it.
    init = source[source.index("/* Nothing at all arrives in ANS's mailbox"):source.index("void nvme_ensure_shutdown(void)")]
    # The M1-M3 sleep-and-reset helper that every legacy power-down goes through.
    sleep_reset = source[source.index("static bool nvme_ans_sleep_and_reset(void)"):
                         source.index("static bool nvme_exec_command(")]
    # The handoff and the SART entries it reports to the next stage.
    shutdown = source[source.index("bool nvme_keep_for_kboot(bool keep)"):
                      source.index("bool nvme_set_sart_var(")]
    harness = r'''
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
struct sart_entry { u8 index, flags; u64 paddr, size; };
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
#define T8140 0x8140
#define T8132 0x8132
#define T6040 0x6040
#define T6041 0x6041
#define T6050 0x6050
#define T8142 0x8142
static u32 chip_id = T8140;
static void *adt;
static u64 get_ticks(void) { return 0; }
static u64 ticks_to_msecs(u64 ticks) { return ticks; }
''' + declarations + reset_queue + r'''
static int failure, queue_frees, asc_frees, publications, commands;
static int shutdown_fault, disable_calls, shutdown_calls, cleared_ioq;
static void *allocations[12];
static unsigned allocated;
static int asc, rtkit, sart, resets, boots;
static bool started;
static bool alloc_queue(struct nvme_queue *q)
{
    q->tcbs = allocations[allocated++] = calloc(NVME_QUEUE_SIZE, sizeof(*q->tcbs));
    q->cmds = allocations[allocated++] = calloc(NVME_QUEUE_SIZE, sizeof(*q->cmds));
    q->cqes = allocations[allocated++] = calloc(NVME_QUEUE_SIZE, sizeof(*q->cqes));
    reset_queue(q);
    return true;
}
static void free_queue(struct nvme_queue *q) { queue_frees++; }
static int adt_path_offset_trace(void *a, const char *p, int *trace) { return 1; }
static const void *adt_getprop(void *a, int n, const char *p, u32 *len)
{
    *len = 0;
    return failure == 7 ? NULL : &asc;
}
static bool adt_is_compatible(void *a, int n, const char *p) { return true; }
/* No secure register layout: the T8152 path is not under test here. */
static const void *adt_get_property(void *a, int n, const char *p) { return NULL; }
static int adt_get_reg(void *a, int *path, const char *p, int i, u64 *base, u64 *size)
{
    *base = i == 3 ? 0x10000000 : 0x20000000;
    *size = failure == 6 && i == 9 ? NVME_BOOT_STATUS + 4 : 0x100000;
    if (failure >= 10) {
        *base = i == 3 ? 0x38dcc0000 : 0x3cdcc0000;
        *size = i == 3 ? 0x60000 : 0x10000;
        if (failure == 12 && i == 9)
            *base += 0x10000;
        if (failure == 13 && i == 9)
            *size = 0x8000;
        if (failure == 14 && i == 3)
            *size = NVMMU_TCB_STAT;
        /* 23-27: the J713 (T8132) split BAR. */
        if (failure >= 23) {
            *base = i == 3 ? 0x485cc0000 : 0x4c5cc0000;
            if (failure == 24 && i == 9)
                *base += 0x10000;
            if (failure == 25 && i == 9)
                *size = 0x8000;
        }
    }
    return 0;
}
static asc_dev_t *asc_init(const char *path) { return &asc; }
/* 30-32 (T8142) model ANS's power: its CPU is stopped from the power off to a warm boot. */
static bool model_power, cpu_off, earlier_session, enable_fails_once;
static int ans_offs, ans_ons, warm_boots, quiesces;
static bool asc_cpu_running(asc_dev_t *a)
{
    if (model_power && cpu_off)
        return false;
    return started || (failure != 1 && failure != 27);
}
static void asc_free(asc_dev_t *a) { asc_frees++; }
static u32 read32(u64 addr)
{
    if (addr == nvme_base + NVME_BOOT_STATUS)
        return NVME_BOOT_STATUS_OK;
    if (addr == nvme_base + NVME_CC)
        return NVME_CC_EN;
    return addr == nvme_base + NVME_CSTS ? NVME_CSTS_RDY : 0;
}
static void write32(u64 addr, u32 value) {}
static void set32(u64 addr, u32 value) {}
/* nvme_init() sets CC.MPS to 4 KiB pages; nothing else in this model is masked. */
static void mask32(u64 addr, u32 clear, u32 set) { assert(addr == nvme_base + NVME_CC); }
static void write64_lo_hi(u64 addr, u64 value)
{
    publications++;
    if (!value && (addr == nvme_base + NVME_IOQ_CMDS || addr == nvme_base + NVME_IOQ_CQES))
        cleared_ioq++;
}
static void nvme_log_entry_state(bool running) {}
/* No earlier aura stage's queue setup, unless one is modelled: a running session is iBoot's. */
static u64 nvme_read64_lo_hi(u64 addr) { return earlier_session && addr == nvmmu_base + NVMMU_ASQ_BASE; }
static int adt_path_offset(void *a, const char *p) { return 1; }
static int pcie_init(void) { return 0; }
/* The power steps succeed; T6050's controller suspend isn't modelled (nvme_ctrl_suspend()). */
static int pcie_ans_power_on(void) { assert(chip_id != T6050); ans_ons++; return pcie_init(); }
static int pcie_ans_power_auto(void) { return 0; }
/* Shutdown faults 3 and 4: ANS doesn't power off. */
static int pcie_ans_power_off(void)
{
    if (shutdown_fault == 3 || shutdown_fault == 4)
        return -1;
    ans_offs++;
    cpu_off = true;
    return 0;
}
static bool rtkit_idle(rtkit_dev_t *r) { return true; }
static bool rtkit_idle_late(rtkit_dev_t *r) { return true; }
static bool rtkit_idle_wait(rtkit_dev_t *r, u32 timeout_usec) { return true; }
static bool rtkit_boot_warm(rtkit_dev_t *r, u32 mask)
{
    assert(r);
    warm_boots++;
    cpu_off = false;
    return true;
}
static int sart_get_entries(sart_dev_t *s, struct sart_entry *e, int max) { return 1; }
static bool sart_set_entries(sart_dev_t *s, const struct sart_entry *e, int n) { return true; }
static sart_dev_t *sart_init(const char *path) { return &sart; }
static void sart_free(sart_dev_t *s) {}
static void sart_release(sart_dev_t *s) {}
static rtkit_dev_t *rtkit_init(const char *name, asc_dev_t *a, void *d, void *i,
                              sart_dev_t *s, bool sram) { return &rtkit; }
static bool rtkit_boot(rtkit_dev_t *r) { boots++; started = failure != 8; return failure != 8; }
/* Post-M4 iBoot sessions: failure 8 is a firmware that answered and then failed, never restarted. */
static bool rtkit_boot_bounded(rtkit_dev_t *r, u32 t) { assert(t); return rtkit_boot(r); }
/* M1-M3 power-down order, one letter per step: S sleep acked, F sleep failed, X stop, R reset. */
static char events[64];
static bool sleep_fails;
static void event(char c) { size_t n = strlen(events); if (n + 1 < sizeof(events)) events[n] = c; }
static bool rtkit_sleep(rtkit_dev_t *r) { event(sleep_fails ? 'F' : 'S'); return !sleep_fails; }
static void rtkit_stop(rtkit_dev_t *r) { event('X'); }
static void asc_cpu_stop(asc_dev_t *a) { event('X'); }
/* An empty receive mailbox (nothing stale to drop before the run bit), CPU in its reset state. */
struct asc_message { u64 msg0; u32 msg1; };
static void asc_i2a_enable(asc_dev_t *a, bool on) {}
static bool asc_recv(asc_dev_t *a, struct asc_message *m) { return false; }
static u32 asc_cpu_status(asc_dev_t *a) { return 0x6a; }
static bool rtkit_quiesce_timed(rtkit_dev_t *r, u32 us) { assert(r && us); quiesces++; return true; }
static void rtkit_free(rtkit_dev_t *r) {}
static void pmgr_reset(u8 die, const char *name) { resets++; event('R'); }
static int pmgr_power_is_requested(int die, const char *name) { return 1; }
/* The post-M4 start from off always works here (rtkit_boot_warm()), so it is never retried. */
static bool rtkit_has_owned_buffers(const rtkit_dev_t *r) { return false; }
static int pmgr_reset_held(u8 die, const char *name) { assert(0); return -1; }
static bool rtkit_boot_timed(rtkit_dev_t *r, u32 t) { assert(0); return false; }
static bool rtkit_no_hello(const rtkit_dev_t *r) { assert(failure == 8); return false; }
static bool rtkit_silent_after_power_wait(rtkit_dev_t *r) { assert(failure == 8); return false; }
/* No warm start crashes here (the crash case is test_rtkit_boot_firmware.py's). */
static bool rtkit_crashed_in_warm_start(const rtkit_dev_t *r) { return false; }
static bool rtkit_can_recv(rtkit_dev_t *r) { assert(0); return false; }
/* Only the grace before a reset of a running ANS waits on time, and no case here reaches it. */
static u64 timeout_calculate(u32 usec) { assert(0); return 0; }
static bool timeout_expired(u64 t) { assert(0); return true; }
static int poll32(u64 a, u32 mask, u32 value, unsigned timeout) { return 0; }
static bool nvme_ctrl_disable(void)
{ disable_calls++; return failure != 2 && !(shutdown_fault == 4 && disable_calls == 2); }
static bool nvme_ctrl_enable(void)
{
    if (enable_fails_once) {
        enable_fails_once = false;
        return false;
    }
    return failure != 3;
}
static bool nvme_ctrl_shutdown(void) { shutdown_calls++; return shutdown_fault != 3; }
/* The T6050 controller suspend protocol is outside this queue-lifetime model. */
static bool nvme_ctrl_suspend(void) { abort(); }
static void nvme_poll_syslog(void) {}
static bool nvme_exec_command(struct nvme_queue *q, struct nvme_command *cmd, void *result)
{
    commands++;
    if ((shutdown_fault == 1 && commands == 3) || (shutdown_fault == 2 && commands == 4)) {
        q->failed = true;
        return false;
    }
    return !((failure == 4 && commands == 1) || (failure == 5 && commands == 2));
}
''' + qregs + sleep_reset + power + init + shutdown + r'''
int main(int argc, char **argv)
{
    assert(argc == 2);
    failure = atoi(argv[1]);
    if (failure >= 37) {
        /*
         * Proxy kboot Linux handoff on T8132 (37: prepare_dt -> Linux branch -> flag cleared;
         * 38: prepare_dt aborted before chainload -> stage-to-stage power-off branch).
         */
        bool aborted = failure == 38;
        chip_id = T8132;
        model_power = true;
        nvme_sart_saved_cnt = 1;
        cpu_off = true;
        failure = 0;
        assert(nvme_init());
        assert(nvme_keep_for_kboot(true));
        struct sart_entry e[4];
        bool off = true;
        assert(nvme_sart_entries(e, 4, &off) > 0 && !off);
        if (aborted) {
            assert(!nvme_keep_for_kboot(false));
            assert(nvme_sart_entries(e, 4, &off) > 0 && off);
            assert(nvme_shutdown());
            assert(ans_offs == 1 && cpu_off && queue_frees == 2);
        } else {
            assert(nvme_shutdown());
            assert(!nvme_initialized && !nvme_keep_running_for_linux);
            assert(ans_offs == 0 && !cpu_off && queue_frees == 0);
            /* Next stage init/shutdown without keep_for_kboot takes the normal power-off path. */
            assert(nvme_init());
            assert(nvme_shutdown());
            assert(ans_offs == 1 && cpu_off);
        }
        for (unsigned i = 0; i < allocated; i++)
            free(allocations[i]);
        return 0;
    }
    if (failure >= 33) {
        /*
         * Post-M4 handoffs, modelled with ANS's power.
         * 33 (T8132): the earlier stage powered ANS off and passed its SART entries (nvme.sart=, a
         * 1.0.0b11 to 1.0.0b13.1 Stage 1), so this stage starts it from off, warm, and hands it
         * on powered off again with its entries kept.
         * 34 (T8132): an earlier stage handed its session on live (a stage built with #305). T8132
         * no longer hands a live session to another aura stage: the next stage's PCIe init
         * faults on a live ANS (J713, aura#406 console), so the session is cycled from off and
         * goes on powered off, never live.
         * 35 (T6040): an adopted live session is handed on live, and the SART entries this stage
         * reports never say "off" for it, even with stale entries from an earlier power-off
         * (J713: nvme.sart= beside a live session faulted the next stage's ANS power-on).
         * 36 (T6040): as 35, asked before the handoff, the way chainload_load() builds nvme.sart=
         * after nvme_init() and before nvme_shutdown(): no entries and not "off" there either.
         */
        bool t6040 = failure == 35 || failure == 36;
        bool asked_before = failure == 36;
        chip_id = t6040 ? T6040 : T8132;
        model_power = true;
        bool arrived_off = failure == 33;
        earlier_session = !arrived_off;
        failure = 0;
        if (arrived_off) {
            nvme_sart_saved_cnt = 1;
            cpu_off = true;
        }
        assert(nvme_init());
        if (arrived_off)
            assert(boots == 0 && warm_boots == 1 && !ans_offs && !cpu_off);
        else if (t6040)
            assert(boots == 0 && !warm_boots && !ans_offs && !nvme_rtkit);
        else
            /* Not adopted: the earlier stage's session is stopped and started from off. */
            assert(boots == 0 && ans_offs == 1 && warm_boots == 1 && !cpu_off);
        if (t6040)
            nvme_sart_saved_cnt = 1;
        if (asked_before) {
            struct sart_entry e[4];
            bool off = true;
            assert(nvme_sart_entries(e, 4, &off) == 0 && !off);
            assert(nvme_sart_var() == NULL);
        }
        assert(nvme_shutdown());
        assert(!nvme_initialized && !nvme_reboot_required);
        if (t6040) {
            assert(!ans_offs && !cpu_off && queue_frees == 0 && cleared_ioq == 2);
            struct sart_entry e[4];
            bool off = true;
            assert(nvme_sart_entries(e, 4, &off) == 0 && !off);
            assert(nvme_sart_var() == NULL);
        } else {
            /* Powered off at the handoff: once here, after the cycle at nvme_init() for 34. */
            int offs = arrived_off ? 1 : 2;
            assert(ans_offs == offs && cpu_off && queue_frees == 2);
            /*
             * Each power off follows a normal shutdown, though this stage only read: without it
             * the firmware's idle can find commands still open and crash (J773g, 1.0.0b13).
             */
            assert(shutdown_calls == offs);
            /* The next owner starts it from off again with the entries kept. */
            assert(nvme_init());
            assert(boots == 0 && !cpu_off);
            assert(nvme_shutdown());
            assert(ans_offs == offs + 1 && cpu_off && shutdown_calls == offs + 1);
        }
        for (unsigned i = 0; i < allocated; i++)
            free(allocations[i]);
        return 0;
    }
    if (failure >= 30) {
        /*
         * T8142 (storage-gated ANS): iBoot and adopted sessions go on live between stages;
         * a session started from off (32: after a failed enable recovery cycle) goes on off.
         */
        chip_id = T8142;
        model_power = true;
        earlier_session = failure >= 31;
        enable_fails_once = failure == 32;
        failure = 0;
        assert(nvme_init());
        if (!earlier_session) {
            /* iBoot's session: this stage's handshake, handed on live without powering off. */
            assert(boots == 1 && !warm_boots && !ans_offs && !ans_ons);
            struct sart_entry e[4];
            bool off = true;
            assert(nvme_sart_entries(e, 4, &off) == 0 && !off);
            assert(nvme_sart_var() == NULL);
            assert(nvme_shutdown());
            assert(!nvme_initialized && !nvme_reboot_required && !cpu_off);
            assert(ans_offs == 0 && shutdown_calls == 0 && queue_frees == 0 && cleared_ioq == 2);
            /* The next stage adopts the live session without powering off or warm-booting. */
            earlier_session = true;
            assert(nvme_init());
            assert(boots == 1 && !warm_boots && !ans_offs && !ans_ons && !nvme_rtkit);
            assert(nvme_shutdown());
            assert(!nvme_initialized && !nvme_reboot_required && !cpu_off);
            assert(ans_offs == 0 && shutdown_calls == 0 && queue_frees == 0 && cleared_ioq == 4);
            for (unsigned i = 0; i < allocated; i++)
                free(allocations[i]);
            return 0;
        } else if (!enable_fails_once && ans_offs) {
            /* An adopted session that didn't come ready: off and started again, warm. */
            assert(boots == 0 && ans_offs == 1 && ans_ons == 1 && warm_boots == 1);
        } else {
            /* A healthy adopted session, taken as it is, without an RTKit instance yet. */
            assert(boots == 0 && !ans_offs && !nvme_rtkit);
            nvme_quiesce_for_next = true;
            /* A next stage that doesn't service the mailbox: quiesced through an own instance. */
            assert(nvme_shutdown());
            assert(quiesces == 1 && !ans_offs && !nvme_initialized && !nvme_reboot_required);
            /* Quiesce on a read-only stage stays unchanged (no normal shutdown). */
            assert(shutdown_calls == 0);
            for (unsigned i = 0; i < allocated; i++)
                free(allocations[i]);
            return 0;
        }
        /* Recovery started ANS from off: goes on off with a normal shutdown and saved entries. */
        int saved_shutdowns = shutdown_calls, saved_offs = ans_offs;
        assert(nvme_shutdown());
        assert(shutdown_calls == saved_shutdowns + 1 && ans_offs == saved_offs + 1);
        assert(!nvme_initialized && !nvme_reboot_required && cpu_off);
        /* The next owner powers ANS on once (no redundant second power-on) and warm-boots. */
        int saved_boots = boots, saved_warm = warm_boots, saved_ons = ans_ons;
        assert(nvme_init());
        assert(boots == saved_boots && warm_boots == saved_warm + 1 && ans_ons == saved_ons + 1 &&
               !cpu_off);
        assert(nvme_shutdown());
        for (unsigned i = 0; i < allocated; i++)
            free(allocations[i]);
        return 0;
    }
    if (failure == 28 || failure == 29) {
        /*
         * M1-M3 handoff from a stage that only read. The firmware does its shutdown work
         * either way, so the normal shutdown still runs. A sleep that is never acknowledged
         * must stop the CPU before the reset, never reset under a running ANS.
         */
        sleep_fails = failure == 29;
        failure = 7;
        assert(nvme_init());
        assert(!nvme_wrote);
        assert(nvme_shutdown());
        assert(shutdown_calls == 1 && disable_calls == 2);
        assert(!strcmp(events, sleep_fails ? "FXRR" : "SRR"));
        assert(!nvme_initialized && !nvme_reboot_required && queue_frees == 2);
        /* The next owner gets a stopped, reset ANS and can boot it again. */
        sleep_fails = false;
        memset(events, 0, sizeof(events));
        assert(nvme_init());
        assert(nvme_shutdown());
        assert(!strcmp(events, "SRR"));
        for (unsigned i = 0; i < allocated; i++)
            free(allocations[i]);
        return 0;
    }
    if (failure >= 15 && failure <= 22) {
        shutdown_fault = failure - 14;
        failure = 0;
        assert(nvme_init());
        if (shutdown_fault == 5 || shutdown_fault == 7)
            adminq.failed = true;
        if (shutdown_fault == 6 || shutdown_fault == 8)
            ioq.failed = true;
        nvme_keep_running_for_linux = shutdown_fault >= 7;
        int saved_publications = publications;
        assert(!nvme_shutdown());
        assert(nvme_reboot_required);
        assert(nvme_initialized);
        assert(!queue_frees && !asc_frees && !resets);
        /* Faults 3 and 4 fail the power off, after the I/O queue registers were cleared. */
        int cleared = shutdown_fault == 3 || shutdown_fault == 4 ? 2 : 0;
        assert(cleared_ioq == cleared && publications == saved_publications + cleared);
        assert(commands == (shutdown_fault == 1 ? 3 : shutdown_fault <= 4 ? 4 : 2));
        /* A stage that only read still shuts the controller down normally before the power off. */
        assert(shutdown_calls == (shutdown_fault == 3 || shutdown_fault == 4));
        assert(disable_calls == 1 + (shutdown_fault == 3 || shutdown_fault == 4));
        int saved_commands = commands, saved_disable = disable_calls;
        shutdown_fault = 0;
        adminq.failed = ioq.failed = false;
        nvme_keep_running_for_linux = !nvme_keep_running_for_linux;
        assert(!nvme_init() && !nvme_shutdown());
        assert(commands == saved_commands && disable_calls == saved_disable);
        assert(!queue_frees && !asc_frees && !resets);
        for (unsigned i = 0; i < allocated; i++)
            free(allocations[i]);
        return 0;
    }
    if (failure == 11 || failure >= 23)
        chip_id = T8132;
    nvme_keep_running_for_linux = failure == 9;
    assert(nvme_shutdown());
    assert(nvme_init() == (failure == 0 || failure == 7 || failure == 9 || failure == 10 ||
                           failure == 23 || failure == 26));
    /* A running session from iBoot gets the handshake; ANS off with no entries is refused. */
    if (failure == 26)
        assert(boots == 1);
    if (failure == 27)
        assert(boots == 0);
    if (failure == 1 || failure == 6 || (failure >= 11 && failure <= 14) || failure == 24 ||
        failure == 25 || failure == 27) {
        /* Rejection before publication does not poison a later attempt. */
        assert(publications == 0);
        assert(queue_frees == (failure == 1 || failure == 27 ? 2 : 0));
        assert(nvme_shutdown());
        failure = 0;
        chip_id = T8140;
        assert(nvme_init());
        assert(nvme_shutdown());
    } else if ((failure >= 2 && failure <= 5) || failure == 8) {
        assert(queue_frees == 0 && asc_frees == 0 && resets == 0);
        assert(!nvme_initialized);
        unsigned saved_allocated = allocated;
        int saved_publications = publications, saved_commands = commands;
        /* Clearing the mock fault or changing handoff policy cannot recover DMA. */
        failure = 0;
        nvme_keep_running_for_linux = true;
        assert(!nvme_shutdown());
        assert(!nvme_init());
        assert(!nvme_shutdown());
        assert(allocated == saved_allocated && publications == saved_publications);
        assert(commands == saved_commands && queue_frees == 0 && asc_frees == 0);
        assert(adminq.tcbs == allocations[0] && ioq.tcbs == allocations[3]);
        assert(nvme_asc && nvme_base && nvmmu_base);
    } else {
        bool legacy = failure == 7;
        assert(nvme_initialized);
        assert(nvme_shutdown());
        assert(!nvme_initialized);
        /*
         * Powered off, post-M4 frees its queues too, T8132 (23, 26) included. Only Linux's live
         * handoff keeps them.
         */
        assert(queue_frees == (failure == 9 ? 0 : 2));
        assert(resets == (legacy ? 2 : 0));
        /* A healthy shutdown still allows reinitialization. */
        assert(nvme_init());
        assert(nvme_shutdown());
    }
    /* The host mock owns these allocations; no real DMA is running. */
    for (unsigned i = 0; i < allocated; i++)
        free(allocations[i]);
    return 0;
}
'''
    binary = tmp_path / "nvme-adoption"
    subprocess.run(
        [*host_cc(), "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-Wno-unused-parameter",
         "-Wno-unused-variable", "-Wno-format", "-x", "c", "-", "-o", str(binary)],
        input=harness, text=True, check=True,
    )
    for failure in range(39):
        subprocess.run([str(binary), str(failure)], check=True)
