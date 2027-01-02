/* SPDX-License-Identifier: MIT */

/*
 * GPU bring-up trace under the virtualized SPTM (SPTM_VIRT_GPU): pass-through stage-2 hooks on
 * the AGX register window (/arm-io/sgx reg 0, which holds the GPU's PMGR, its start control and
 * both ASC coprocessors) and, unless the host says not to, on the PMP's dashboard and mailbox.
 * Every access XNU makes there is performed for real and recorded in a ring in aura's carve-out;
 * writes, the first read of each register and everything in the KSM block are also printed.
 * After a host-set delay from the first GPU access the core that next touches the GPU parks in
 * aura's proxy, so the host can read the ring (sptm_virt_gpu_ring, _head, _nrec, _keep) and the
 * queue configurations (_configs).
 */

#include "sptm_virt.h"
#include "adt.h"
#include "dapf.h"
#include "exception.h"
#include "hv.h"
#include "iodev.h"
#include "malloc.h"
#include "memory.h"
#include "sptm_virt_priv.h"
#include "string.h"
#include "uart.h"
#include "uartproxy.h"
#include "utils.h"
#include "wdt.h"

#define GPU_RING_BYTES_MIN (16UL << 20) /* if the heap has no room for the asked size */
#define GPU_RING_KEEP      16384
#define GPU_SEEN_MAX       2048
#define GPU_MAX_RANGES     10

struct gpu_rec {
    u64 t;    /* CNTPCT_EL0 */
    u64 meta; /* pa [47:0] | width [50:48] | write [51] | cpu [55:52] */
    u64 val;  /* value written, or read */
    u64 pc;   /* guest PC */
};

/*
 * After the park, read min(head, nrec) little-endian 32-byte records at *ring. head is the
 * number written. Read the first min(keep, head) in place, then the records numbered
 * max(keep, head - (nrec - keep)) through head - 1 in slot keep + (i - keep) % (nrec - keep).
 */
struct gpu_rec *sptm_virt_gpu_ring;
u64 sptm_virt_gpu_nrec;
volatile u64 sptm_virt_gpu_head;
u64 sptm_virt_gpu_keep = GPU_RING_KEEP;

/*
 * Set by the host before entry (run_guest_sptm.py). An ESP boot has no host, so a trace build
 * sets them instead (-DSPTM_VIRT_GPU_STOP_SECS=... and so on).
 */
#ifndef SPTM_VIRT_GPU_STOP_SECS
#define SPTM_VIRT_GPU_STOP_SECS 0
#endif
#ifndef SPTM_VIRT_GPU_STOP_BOOT_SECS
#define SPTM_VIRT_GPU_STOP_BOOT_SECS 0
#endif
#ifndef SPTM_VIRT_GPU_STOP_MSG
#define SPTM_VIRT_GPU_STOP_MSG 0
#endif
#ifndef SPTM_VIRT_GPU_PARK_KICKS
#define SPTM_VIRT_GPU_PARK_KICKS 0
#endif
#ifndef SPTM_VIRT_GPU_PARK_ARM_SECS
#define SPTM_VIRT_GPU_PARK_ARM_SECS 0
#endif
#ifndef SPTM_VIRT_GPU_PARK_BURST
#define SPTM_VIRT_GPU_PARK_BURST 0
#endif
#ifndef SPTM_VIRT_GPU_PARK_BIG
#define SPTM_VIRT_GPU_PARK_BIG 100
#endif
#ifndef SPTM_VIRT_GPU_PARK_GAP_MS
#define SPTM_VIRT_GPU_PARK_GAP_MS 1500
#endif
#ifndef SPTM_VIRT_GPU_PRINT_MAX
#define SPTM_VIRT_GPU_PRINT_MAX 20000
#endif
#ifndef SPTM_VIRT_GPU_RING_MIB
#define SPTM_VIRT_GPU_RING_MIB 64 /* a steady stream of kicks fills 16 MiB in seconds */
#endif
#if defined(SPTM_VIRT_GPU_ASC_PAGE) && !defined(SPTM_VIRT_GPU_HOP_PAGES)
#error "SPTM_VIRT_GPU_ASC_PAGE requires SPTM_VIRT_GPU_HOP_PAGES"
#endif
#if SPTM_VIRT_GPU_PARK_KICKS && !defined(SPTM_VIRT_GPU_HOST_PORT)
#error "Kick parking requires the T6050 tag offset in SPTM_VIRT_GPU_HOST_PORT"
#endif
#if SPTM_VIRT_GPU_PARK_KICKS && !SPTM_VIRT_GPU_PARK_ARM_SECS
#error "Kick parking requires SPTM_VIRT_GPU_PARK_ARM_SECS"
#endif
#if SPTM_VIRT_GPU_PARK_BURST && SPTM_VIRT_GPU_PARK_KICKS < SPTM_VIRT_GPU_PARK_BIG
#error "A burst must have reached SPTM_VIRT_GPU_PARK_BIG before it can trigger a park"
#endif
#ifndef SPTM_VIRT_GPU_PMP
#ifdef SPTM_VIRT_GPU_HOP_PAGES
#define SPTM_VIRT_GPU_PMP 0 /* the hop pages alone */
#else
#define SPTM_VIRT_GPU_PMP 1
#endif
#endif
/* Park this long after the first GPU access; 0 = never. */
u32 sptm_virt_gpu_stop_secs = SPTM_VIRT_GPU_STOP_SECS;
/* Park this long after the guest's entry, GPU or not; 0 = never. */
u32 sptm_virt_gpu_stop_boot_secs = SPTM_VIRT_GPU_STOP_BOOT_SECS;
u32 sptm_virt_gpu_stop_reboot; /* reboot via watchdog on park instead of entering the proxy */
/* Park after a write of this value (a mailbox message); 0 = never. */
u64 sptm_virt_gpu_stop_msg = SPTM_VIRT_GPU_STOP_MSG;
/*
 * Park at the Nth kick publication on an app's queue rings, so the park lands inside that app's
 * own GPU burst while its descriptors are still in the shared pool; 0 = never. An app's rings are
 * the ones configured ARM_SECS or more after the first GPU access: the system configures its
 * rings during boot, and the ring ids differ from boot to boot. Both must be set.
 */
u32 sptm_virt_gpu_park_kicks = SPTM_VIRT_GPU_PARK_KICKS;
u32 sptm_virt_gpu_park_arm_secs = SPTM_VIRT_GPU_PARK_ARM_SECS;
/*
 * An app's GPU work comes in bursts (one per benchmark workload) with quiet gaps between them. A
 * gap of GAP_MS ends a burst, and only bursts of BIG kicks or more count. With BURST = n, the park
 * comes at kick PARK_KICKS of the n-th big burst; 0 = off (PARK_KICKS counts every app kick).
 */
u32 sptm_virt_gpu_park_burst = SPTM_VIRT_GPU_PARK_BURST;
u32 sptm_virt_gpu_park_big = SPTM_VIRT_GPU_PARK_BIG;
u32 sptm_virt_gpu_park_gap_ms = SPTM_VIRT_GPU_PARK_GAP_MS;
volatile u32 sptm_virt_gpu_app_kicks; /* kicks counted on app rings */
u32 sptm_virt_gpu_park_ring;          /* the ring of the latest of them */
u32 sptm_virt_gpu_bursts_done;        /* big app bursts completed */
u32 sptm_virt_gpu_burst_kicks;        /* kicks in the current app burst */
u32 sptm_virt_gpu_print_max = SPTM_VIRT_GPU_PRINT_MAX;
u32 sptm_virt_gpu_ring_mib = SPTM_VIRT_GPU_RING_MIB;
u32 sptm_virt_gpu_pmp = SPTM_VIRT_GPU_PMP; /* also hook the PMP's dashboard and mailbox */

static struct {
    u64 base, size;
    u64 offset; /* offsets print relative to the start of the ADT reg */
    const char *what;
} gpu_ranges[GPU_MAX_RANGES];
static int gpu_nranges;
static u64 gpu_sgx; /* sgx reg 0: offsets print relative to it */

/*
 * T6050 encoding, enabled only for an explicitly named host port. Read nconfigs little-endian
 * 24-byte entries at *configs in first-seen order (counter, tag, payload). Unlike the ring this
 * table stops at GPU_CONFIG_MAX distinct pairs. Keep it off the boot stacks' .bss budget.
 */
#ifndef GPU_CONFIG_MAX
#define GPU_CONFIG_MAX 768
#endif
struct gpu_config {
    u64 t, tag, payload;
};
struct gpu_config *sptm_virt_gpu_configs;
volatile u32 sptm_virt_gpu_nconfigs;
static u64 gpu_port;
static DECLARE_SPINLOCK(gpu_port_lock);
static u64 gpu_port_tag;
static bool gpu_port_tag_valid;
static u64 gpu_ring_cfg_t[128]; /* CNTPCT of each ring's latest configuration */
static u64 gpu_last_app_t;

/* On the heap with the ring: as .bss its 16 KiB pushed the stacks past the next 64 KiB step. */
static u64 *gpu_seen;
static u32 gpu_nseen;
static u64 gpu_first_t, gpu_stop_t;
static volatile u32 gpu_printed;
static volatile bool gpu_parked;
static u64 gpu_boot_stop_t;

static const char *gpu_range_name(u64 addr, u64 *off)
{
    for (int i = 0; i < gpu_nranges; i++)
        if (addr >= gpu_ranges[i].base && addr < gpu_ranges[i].base + gpu_ranges[i].size) {
            *off = addr - gpu_ranges[i].base + gpu_ranges[i].offset;
            return gpu_ranges[i].what;
        }
    *off = addr;
    return "?";
}

/* The first read of an address (a small open table, full = never first again). */
static bool gpu_first_read(u64 addr)
{
    if (!gpu_seen)
        return false;
    u32 h = (u32)((addr >> 2) * 2654435761u) & (GPU_SEEN_MAX - 1);
    for (u32 i = 0; i < GPU_SEEN_MAX; i++) {
        u64 *s = &gpu_seen[(h + i) & (GPU_SEEN_MAX - 1)];
        if (*s == addr)
            return false;
        if (!*s) {
            if (gpu_nseen >= GPU_SEEN_MAX * 3 / 4)
                return false;
            *s = addr;
            gpu_nseen++;
            return true;
        }
    }
    return false;
}

static void gpu_note(struct exc_info *ctx, u64 addr, u64 val, bool write, int width)
{
    if (!sptm_virt_gpu_ring)
        return;
    u64 i = __atomic_fetch_add(&sptm_virt_gpu_head, 1, __ATOMIC_RELAXED);
    u64 keep = sptm_virt_gpu_keep;
    u64 slot = i < keep ? i : keep + (i - keep) % (sptm_virt_gpu_nrec - keep);
    struct gpu_rec *r = &sptm_virt_gpu_ring[slot];
    r->t = mrs(CNTPCT_EL0);
    r->meta = (addr & GENMASK(47, 0)) | ((u64)(width & 7) << 48) | ((u64) !!write << 51) |
              ((u64)(smp_id() & 15) << 52);
    r->val = val;
    r->pc = ctx ? ctx->elr : 0;
}

static void gpu_note_config(u64 val, u64 now)
{
    u64 engine = val >> 60;
    if (engine < 1 || engine > 4)
        return;
    gpu_ring_cfg_t[(gpu_port_tag >> 44) & 0x7f] = now;
    u32 n = sptm_virt_gpu_nconfigs;
    for (u32 k = 0; k < n; k++)
        if (sptm_virt_gpu_configs[k].tag == gpu_port_tag && sptm_virt_gpu_configs[k].payload == val)
            return;
    if (n >= GPU_CONFIG_MAX)
        return;
    sptm_virt_gpu_configs[n].t = now;
    sptm_virt_gpu_configs[n].tag = gpu_port_tag;
    sptm_virt_gpu_configs[n].payload = val;
    sptm_virt_gpu_nconfigs = n + 1;
}

/*
 * A kick publication on an app's ring: tag (ring << 44) | ... | 0x18, then payload 1.
 */
static bool gpu_note_kick(u64 val, u64 now)
{
    if (val != 1 || (gpu_port_tag & 0xff) != 0x18 || !sptm_virt_gpu_park_kicks ||
        !sptm_virt_gpu_park_arm_secs)
        return false;
    u32 ring = (gpu_port_tag >> 44) & 0x7f;
    u64 frq = mrs(CNTFRQ_EL0);
    if (gpu_ring_cfg_t[ring] < gpu_first_t + (u64)sptm_virt_gpu_park_arm_secs * frq)
        return false;
    sptm_virt_gpu_park_ring = ring;
    u32 total = ++sptm_virt_gpu_app_kicks;
    if (gpu_last_app_t && now - gpu_last_app_t >= (u64)sptm_virt_gpu_park_gap_ms * frq / 1000) {
        if (sptm_virt_gpu_burst_kicks >= sptm_virt_gpu_park_big)
            sptm_virt_gpu_bursts_done++;
        sptm_virt_gpu_burst_kicks = 0;
    }
    sptm_virt_gpu_burst_kicks++;
    gpu_last_app_t = now;
    if (sptm_virt_gpu_park_burst)
        return sptm_virt_gpu_bursts_done + 1 == sptm_virt_gpu_park_burst &&
               sptm_virt_gpu_burst_kicks == sptm_virt_gpu_park_kicks;
    return total == sptm_virt_gpu_park_kicks;
}

/* The host port accepts either two 64-bit writes or a single STP. Consume each tag once. */
static bool gpu_port_write(u64 addr, const u64 *val, int width, u64 now)
{
    if (addr == gpu_port) {
        gpu_port_tag = val[0];
        gpu_port_tag_valid = true;
        if (width == 3)
            return false;
        val++;
    }
    if (!gpu_port_tag_valid)
        return false;
    gpu_port_tag_valid = false;
    gpu_note_config(*val, now);
    return gpu_note_kick(*val, now);
}

static void gpu_park(struct exc_info *ctx, const char *why)
{
    /* First: of several cores that reach here at once, one owns the console and the proxy. */
    sptm_virt_park_others();
    gpu_parked = true;
    if (gpu_port && sptm_virt_gpu_park_kicks)
        printf(
            "SPTM-virt[gpu]: T6050 app kick %u, ring %u; big bursts done %u, kick %u of this one\n",
            sptm_virt_gpu_app_kicks, sptm_virt_gpu_park_ring, sptm_virt_gpu_bursts_done,
            sptm_virt_gpu_burst_kicks);
    if (sptm_virt_gpu_stop_reboot) {
        printf("SPTM-virt[gpu]: %s: rebooting via watchdog from cpu%d at XNU pc 0x%lx\n", why,
               smp_id(), ctx->elr);
        iodev_console_flush();
        uart_flush();
        wdt_reboot();
        while (1)
            sysop("wfe");
    }
    printf("SPTM-virt[gpu]: %s: parking cpu%d in the proxy at XNU pc "
           "0x%lx; ring 0x%lx, %lu records of %lu written (head 0x%lx at 0x%lx); cores held "
           "0x%lx\n",
           why, smp_id(), ctx->elr, (u64)sptm_virt_gpu_ring,
           sptm_virt_gpu_head < sptm_virt_gpu_nrec ? sptm_virt_gpu_head : sptm_virt_gpu_nrec,
           sptm_virt_gpu_head, sptm_virt_gpu_head, (u64)&sptm_virt_gpu_head,
           __atomic_load_n(&sptm_virt_parked_mask, __ATOMIC_ACQUIRE));
    iodev_console_flush();
    struct uartproxy_msg_start start = {
        .reason = START_HV,
        .code = 0x47505521, /* 'GPU!' */
        .info = ctx,
    };
    uartproxy_run(&start);
    while (1)
        sysop("wfe");
}

/*
 * A deadline the host can rely on. The park lives in the GPU hook, so a guest that brings the
 * GPU up and then leaves it alone -- which is every boot that does not reach WindowServer --
 * would never hand the ring back. Any other trapped access can offer the check instead; the
 * reset guard's watchdog writes arrive regularly.
 */
/* Park on demand, for a caller that has found something worth stopping the world for. */
void sptm_virt_gpu_park_now(struct exc_info *ctx, const char *why)
{
    if (gpu_parked)
        return;
    gpu_park(ctx, why);
}

/* Cheap enough to ask on every trap, before building a context to park with. */
bool sptm_virt_gpu_deadline_due(void)
{
    return !gpu_parked && gpu_boot_stop_t && mrs(CNTPCT_EL0) >= gpu_boot_stop_t;
}

void sptm_virt_gpu_deadline(struct exc_info *ctx)
{
    if (gpu_parked || !gpu_boot_stop_t || mrs(CNTPCT_EL0) < gpu_boot_stop_t)
        return;
    gpu_park(ctx, "the deadline the host asked for");
}

static bool gpu_hook(struct exc_info *ctx, u64 addr, u64 *val, bool write, int width)
{
    if ((sptm_virt_flags & SPTM_VIRT_ANE_TRACE) && sptm_virt_gpu_head + 2 >= sptm_virt_gpu_nrec)
        gpu_park(ctx, "the bounded ANE trace ring is full");
    u64 now = mrs(CNTPCT_EL0);
    bool kick_park = false;

    if (!gpu_first_t) {
        gpu_first_t = now;
        if (sptm_virt_gpu_stop_secs)
            gpu_stop_t = now + (u64)sptm_virt_gpu_stop_secs * mrs(CNTFRQ_EL0);
        printf("SPTM-virt[gpu]: first GPU access, %s 0x%lx pc 0x%lx\n", write ? "wr" : "rd", addr,
               ctx->elr);
    }

    /* Keep the decoder in MMIO order, including across cores. Never park with the lock held. */
    bool port_write =
        write && gpu_port &&
        ((width == 3 && addr == gpu_port + 8) || ((width == 3 || width == 4) && addr == gpu_port));
    if (port_write)
        spin_lock(&gpu_port_lock);
    if (width == 4) {
        /* A trapped LDP/STP pair (the ASC mailboxes take their messages so). */
        if (write)
            __asm__ volatile("stp %0, %1, [%2]" ::"r"(val[0]), "r"(val[1]), "r"(addr) : "memory");
        else
            __asm__ volatile("ldp %0, %1, [%2]"
                             : "=r"(val[0]), "=r"(val[1])
                             : "r"(addr)
                             : "memory");
        gpu_note(ctx, addr, val[0], write, 3);
        gpu_note(ctx, addr + 8, val[1], write, 3);
    } else if (width > 4) {
        printf("SPTM-virt[gpu]: %u-byte access at 0x%lx (pc 0x%lx) not supported\n", 1u << width,
               addr, ctx->elr);
        return false;
    } else {
        sptm_virt_mmio_rw(addr, val, write, width);
        gpu_note(ctx, addr, *val, write, width);
    }
    if (port_write) {
        kick_park = gpu_port_write(addr, val, width, mrs(CNTPCT_EL0));
        spin_unlock(&gpu_port_lock);
    }

    u64 off;
    const char *what = gpu_range_name(addr, &off);
    bool ksm = gpu_sgx && addr >= gpu_sgx + 0x21000 && addr < gpu_sgx + 0x22000;
    if ((write || ksm || gpu_first_read(addr)) && gpu_printed < sptm_virt_gpu_print_max) {
        gpu_printed++;
        printf("GPU %s c%d %s+0x%lx %s%u 0x%lx pc 0x%lx t %lu\n", write ? "W" : "R", smp_id(), what,
               off, width == 4 ? "x" : "", width == 4 ? 128 : 8u << width,
               width == 4 ? val[0] : *val, ctx->elr, now - gpu_first_t);
        if (width == 4)
            printf("GPU %s c%d %s+0x%lx hi 0x%lx\n", write ? "W" : "R", smp_id(), what, off + 8,
                   val[1]);
        if (gpu_printed == sptm_virt_gpu_print_max)
            printf("SPTM-virt[gpu]: print budget used up; the ring keeps recording\n");
    }

    if (gpu_parked)
        return true;
    if (gpu_boot_stop_t && now >= gpu_boot_stop_t)
        gpu_park(ctx, "the deadline the host asked for");
    /* A message the host names is a repeatable park point; the seconds are not (the guest's own
     * timing varies from boot to boot by more than the whole bring-up lasts). */
    if (sptm_virt_gpu_stop_msg && write && (width == 4 ? val[0] : *val) == sptm_virt_gpu_stop_msg)
        gpu_park(ctx, "the write the host asked for");
    else if (gpu_stop_t && now >= gpu_stop_t)
        gpu_park(ctx, "the time the host asked for");
    else if (kick_park)
        gpu_park(ctx, "the app kick the host asked for");
    return true;
}

/* A zero size asks for the whole ADT window. Otherwise hook exactly one named 16 KiB page. */
static void gpu_hook_adt(const char *path, int idx, const char *what, u64 off, u64 size)
{
    int p[8];
    u64 pa, sz;

    if (adt_path_offset_trace(adt, path, p) < 0 || adt_get_reg(adt, p, "reg", idx, &pa, &sz) < 0) {
        printf("SPTM-virt[gpu]: no %s reg[%d]; %s not traced\n", path, idx, what);
        return;
    }
    if (!pa || !sz || pa + sz < pa || (size && ((pa | off) & (SZ_16K - 1))) || off > sz ||
        size > sz - off) {
        printf("SPTM-virt[gpu]: invalid %s reg[%d] offset 0x%lx size 0x%lx\n", path, idx, off,
               size);
        return;
    }
    if (gpu_nranges >= GPU_MAX_RANGES)
        panic("SPTM-virt[gpu]: more than %d trace ranges\n", GPU_MAX_RANGES);
    /* Round both ends for the mapping, but identify and decode only the requested ADT span. */
    u64 span = size ? size : sz - off;
    u64 base = ALIGN_DOWN(pa + off, SZ_16K);
    u64 end = ALIGN_UP(pa + off + span, SZ_16K);
    if (end <= base || hv_map_hook(base, gpu_hook, end - base) < 0) {
        printf("SPTM-virt[gpu]: cannot hook %s 0x%lx+0x%lx\n", what, pa + off, span);
        return;
    }
    gpu_ranges[gpu_nranges].base = pa + off;
    gpu_ranges[gpu_nranges].offset = off;
    gpu_ranges[gpu_nranges].size = span;
    gpu_ranges[gpu_nranges++].what = what;
    printf("SPTM-virt[gpu]: hooked %s 0x%lx+0x%lx\n", what, base, end - base);
    if (!strcmp(what, "sgx"))
        gpu_sgx = pa;
#ifdef SPTM_VIRT_GPU_HOST_PORT
    /* The tag and its following payload must both be inside this successfully hooked window. */
    u64 port = SPTM_VIRT_GPU_HOST_PORT;
    if (!strcmp(what, "sgx") && span >= 16 && port >= off && port - off <= span - 16 &&
        !((pa + port) & 7))
        gpu_port = pa + port;
#endif
}

/*
 * The ANE trace: every register window the ADT gives the Neural Engine (/arm-io/ane) and its DART
 * (/arm-io/dart-ane), the interrupt controller's (/arm-io/aic reg[0]), and each slice of the
 * DART's dapf-instance-N properties, at the filter's four-byte granularity. A window inside
 * another is traced through the larger one. A missing node, an empty window or a malformed DAPF
 * property refuses the trace before any hook; nothing the ADT does not name is hooked.
 */
#define ANE_TRACE_MAX_REGS  16
#define ANE_TRACE_DAPF_INST 8

static void ane_trace_setup(void)
{
    static const struct {
        const char *path, *what;
        int max;
    } nodes[] = {
        {"/arm-io/ane", "ane", ANE_TRACE_MAX_REGS},
        {"/arm-io/dart-ane", "dart-ane", ANE_TRACE_MAX_REGS},
        {"/arm-io/aic", "aic", 1},
    };
    static struct {
        u64 base, size;
        const char *what;
    } w[2 * ANE_TRACE_MAX_REGS + 1 + 2 * DAPF_T8110_MAX_SLICES];
    int n = 0;

    sptm_virt_gpu_print_max = 0; /* export the ring; no per-access console timing noise */
    if (sptm_virt_flags & ~SPTM_VIRT_ANE_TRACE)
        panic("ANE trace: conflicting capture modes\n");
    for (size_t i = 0; i < ARRAY_SIZE(nodes); i++) {
        int p[8], idx;
        if (adt_path_offset_trace(adt, nodes[i].path, p) < 0)
            panic("ANE trace: no %s in the ADT\n", nodes[i].path);
        for (idx = 0; idx < nodes[i].max; idx++) {
            u64 a, sz;
            if (adt_get_reg(adt, p, "reg", idx, &a, &sz) < 0)
                break;
            if (!a || !sz || a + sz < a)
                panic("ANE trace: %s reg[%d] is empty\n", nodes[i].path, idx);
            w[n].base = a;
            w[n].size = sz;
            w[n++].what = nodes[i].what;
        }
        if (!idx)
            panic("ANE trace: %s has no reg\n", nodes[i].path);
    }
    /* The words the ANE DART's filter admits: every slice of every dapf-instance-N it has. */
    int dart = adt_path_offset(adt, "/arm-io/dart-ane");
    int nslices = 0;
    for (u32 inst = 0; dart >= 0 && inst < ANE_TRACE_DAPF_INST; inst++) {
        struct dapf_window s[DAPF_T8110_MAX_SLICES];
        char prop[32];
        u32 len;

        snprintf(prop, sizeof(prop), "dapf-instance-%u", inst);
        if (!adt_getprop(adt, dart, prop, &len))
            continue;
        int count = dapf_t8110_ranges("/arm-io/dart-ane", inst, s, ARRAY_SIZE(s));
        if (count <= 0)
            panic("ANE trace: /arm-io/dart-ane %s is malformed\n", prop);
        if (nslices + count > 2 * DAPF_T8110_MAX_SLICES)
            panic("ANE trace: /arm-io/dart-ane has more than %d DAPF slices\n",
                  2 * DAPF_T8110_MAX_SLICES);
        for (int k = 0; k < count; k++) {
            /* Inclusive ends; the filter compares whole words. */
            if (!s[k].start || (s[k].start & 3) || ((s[k].end + 1) & 3) ||
                s[k].end + 1 <= s[k].start)
                panic("ANE trace: /arm-io/dart-ane %s slice %d is malformed\n", prop, k);
            w[n].base = s[k].start;
            w[n].size = s[k].end + 1 - s[k].start;
            w[n++].what = "ane-dapf";
        }
        nslices += count;
    }
    if (!nslices)
        printf("ANE trace: /arm-io/dart-ane has no DAPF slices\n");
    static bool inside[ARRAY_SIZE(w)];
    int keep = 0;
    for (int i = 0; i < n; i++) {
        inside[i] = false;
        for (int j = 0; j < n && !inside[i]; j++)
            inside[i] = j != i && w[j].base <= w[i].base &&
                        w[i].base + w[i].size <= w[j].base + w[j].size &&
                        (w[j].size != w[i].size || j < i);
    }
    for (int i = 0; i < n; i++)
        if (!inside[i])
            w[keep++] = w[i];
    if (gpu_nranges + keep > GPU_MAX_RANGES)
        panic("ANE trace: %d windows, more than %d\n", keep, GPU_MAX_RANGES);
    for (int i = 0; i < keep; i++) {
        gpu_ranges[gpu_nranges].base = w[i].base;
        gpu_ranges[gpu_nranges].size = w[i].size;
        gpu_ranges[gpu_nranges++].what = w[i].what;
        if (hv_map_hook(w[i].base, gpu_hook, w[i].size) < 0)
            panic("ANE trace: cannot hook %s 0x%lx+0x%lx\n", w[i].what, w[i].base, w[i].size);
        printf("ANE trace: hooked %s 0x%lx+0x%lx\n", w[i].what, w[i].base, w[i].size);
    }
    printf("ANE trace: %d windows from the ADT, ring at 0x%lx; export before reset\n", gpu_nranges,
           (u64)sptm_virt_gpu_ring);
}

void sptm_virt_gpu_setup(void)
{
    /* The deadline park is offered from every GL trap (sptm_virt_gl_sync), GPU trace or not. */
    if (sptm_virt_gpu_stop_boot_secs) {
        gpu_boot_stop_t = mrs(CNTPCT_EL0) + (u64)sptm_virt_gpu_stop_boot_secs * mrs(CNTFRQ_EL0);
        printf("SPTM-virt[park]: the guest %s at its first GL trap after %u s\n",
               sptm_virt_gpu_stop_reboot ? "reboots via watchdog" : "parks in the proxy",
               sptm_virt_gpu_stop_boot_secs);
    }
    if (!(sptm_virt_flags & (SPTM_VIRT_GPU | SPTM_VIRT_ANE_TRACE)))
        return;
    bool ane = sptm_virt_flags & SPTM_VIRT_ANE_TRACE;
    u64 bytes = ane ? GPU_RING_BYTES_MIN : (u64)sptm_virt_gpu_ring_mib << 20;
    sptm_virt_gpu_ring = bytes ? memalign(0x4000, bytes) : NULL;
    if (!sptm_virt_gpu_ring) {
        bytes = GPU_RING_BYTES_MIN;
        sptm_virt_gpu_ring = memalign(0x4000, bytes);
    }
    if (!sptm_virt_gpu_ring) {
        printf("SPTM-virt[gpu]: no memory for the ring; GPU trace off\n");
        return;
    }
    memset(sptm_virt_gpu_ring, 0, bytes);
    gpu_seen = calloc(GPU_SEEN_MAX, sizeof(*gpu_seen));
    if (!gpu_seen)
        printf("SPTM-virt[gpu]: no memory for the first-read table; reads do not print\n");
    sptm_virt_bss_canary = 0xa5a5c0ffee5a5a5aUL; /* read back while the guest runs */
    dc_cvac_range((void *)&sptm_virt_bss_canary, sizeof(sptm_virt_bss_canary));
    sptm_virt_gpu_nrec = bytes / sizeof(struct gpu_rec);
    if (ane || sptm_virt_gpu_keep >= sptm_virt_gpu_nrec)
        sptm_virt_gpu_keep = 0;
    sptm_virt_gpu_head = 0;

    if (ane) {
        ane_trace_setup();
        return;
    }

#ifdef SPTM_VIRT_GPU_HOP_PAGES
    /* Trapping the whole sgx window may also trap SPTM's own DART setup during boot. */
    static const u64 sgx_pages[] = {SPTM_VIRT_GPU_HOP_PAGES};
    for (unsigned int i = 0; i < ARRAY_SIZE(sgx_pages); i++)
        gpu_hook_adt("/arm-io/sgx", 0, "sgx", sgx_pages[i], SZ_16K);
#ifdef SPTM_VIRT_GPU_ASC_PAGE
    gpu_hook_adt("/arm-io/gfx-asc", 0, "gfx-asc", SPTM_VIRT_GPU_ASC_PAGE, SZ_16K);
    gpu_hook_adt("/arm-io/gfx1-asc", 0, "gfx1-asc", SPTM_VIRT_GPU_ASC_PAGE, SZ_16K);
#endif
#else
    /* sgx reg 0 holds the GPU's PMGR (+0xe80000), its start control and both ASCs. */
    gpu_hook_adt("/arm-io/sgx", 0, "sgx", 0, 0);
    /* Both GPU coprocessors' ASC windows: the mailboxes the driver and firmware talk over. */
    gpu_hook_adt("/arm-io/gfx-asc", 0, "gfx-asc", 0, 0);
    gpu_hook_adt("/arm-io/gfx1-asc", 0, "gfx1-asc", 0, 0);
#endif
#ifdef SPTM_VIRT_GPU_HOST_PORT
    if (!gpu_port)
        panic("SPTM-virt[gpu]: the named T6050 host port is outside the hooked sgx pages\n");
    sptm_virt_gpu_configs = calloc(GPU_CONFIG_MAX, sizeof(*sptm_virt_gpu_configs));
    if (!sptm_virt_gpu_configs)
        panic("SPTM-virt[gpu]: no memory for the T6050 configuration table\n");
#endif
    /* The PMP dashboard (PTD records, update words) and the PMP's mailbox. */
    if (sptm_virt_gpu_pmp) {
        gpu_hook_adt("/arm-io/mcc", 8, "pmp-ptd", 0, 0);
        gpu_hook_adt("/arm-io/mcc", 9, "pmp-ptd-upd", 0, 0);
        gpu_hook_adt("/arm-io/pmp", 0, "pmp-asc", 0, 0);
    }
    printf("SPTM-virt[gpu]: ring 0x%lx (%lu records, the first %lu kept, head at 0x%lx), stop "
           "after %u s or a write of 0x%lx, print budget %u\n",
           (u64)sptm_virt_gpu_ring, sptm_virt_gpu_nrec, sptm_virt_gpu_keep,
           (u64)&sptm_virt_gpu_head, sptm_virt_gpu_stop_secs, sptm_virt_gpu_stop_msg,
           sptm_virt_gpu_print_max);
}
