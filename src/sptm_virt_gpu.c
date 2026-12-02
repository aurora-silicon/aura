/* SPDX-License-Identifier: MIT */

/*
 * GPU bring-up trace under the virtualized SPTM (SPTM_VIRT_GPU): pass-through stage-2 hooks on
 * the AGX register window (/arm-io/sgx reg 0, which holds the GPU's PMGR, its start control and
 * both ASC coprocessors) and on the PMP's dashboard and mailbox. Every access XNU makes there is
 * performed for real and recorded in a ring in aura's carve-out; writes, the first read of each
 * register and everything in the KSM block are also printed. After a host-set delay from the
 * first GPU access the core that next touches the GPU parks in aura's proxy, so the host can read
 * the ring (sptm_virt_gpu_ring, _head, _nrec).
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

#define GPU_RING_BYTES (16UL << 20)
#define GPU_SEEN_MAX   2048
#define GPU_MAX_RANGES 10

struct gpu_rec {
    u64 t;    /* CNTPCT_EL0 */
    u64 meta; /* pa [47:0] | width [50:48] | write [51] | cpu [55:52] */
    u64 val;  /* value written, or read */
    u64 pc;   /* guest PC */
};

/* For the host, after the park. */
struct gpu_rec *sptm_virt_gpu_ring;
u64 sptm_virt_gpu_nrec;
volatile u64 sptm_virt_gpu_head;

/* Set by the host before entry (run_guest_sptm.py). */
u32 sptm_virt_gpu_stop_secs;      /* park this long after the first GPU access; 0 = never */
u32 sptm_virt_gpu_stop_boot_secs; /* park this long after the guest's entry, GPU or not; 0 = never
                                   */
u32 sptm_virt_gpu_stop_reboot;    /* reboot via watchdog on park instead of entering the proxy */
u64 sptm_virt_gpu_stop_msg; /* park after a write of this value (a mailbox message); 0 = never */
/* With stop_msg: compare only these bits of the written value (0 = all of them), and on a 128-bit
 * mailbox write only a message to endpoint stop_ep - 1 (the second word; 0 = any endpoint). An
 * InitData doorbell carries an address the host cannot know before the boot. */
u64 sptm_virt_gpu_stop_msg_mask;
u32 sptm_virt_gpu_stop_ep;
u32 sptm_virt_gpu_print_max = 20000;

static struct {
    u64 base, size;
    const char *what;
} gpu_ranges[GPU_MAX_RANGES];
static int gpu_nranges;
static u64 gpu_sgx; /* sgx reg 0: offsets print relative to it */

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
            *off = addr - gpu_ranges[i].base;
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
    struct gpu_rec *r = &sptm_virt_gpu_ring[i % sptm_virt_gpu_nrec];
    r->t = mrs(CNTPCT_EL0);
    r->meta = (addr & GENMASK(47, 0)) | ((u64)(width & 7) << 48) | ((u64) !!write << 51) |
              ((u64)(smp_id() & 15) << 52);
    r->val = val;
    r->pc = ctx ? ctx->elr : 0;
}

static void gpu_park(struct exc_info *ctx, const char *why)
{
    /* First: of several cores that reach here at once, one owns the console and the proxy. */
    sptm_virt_park_others();
    gpu_parked = true;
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
           "0x%lx; ring 0x%lx, %lu records of %lu written (head 0x%lx at 0x%lx)\n",
           why, smp_id(), ctx->elr, (u64)sptm_virt_gpu_ring,
           sptm_virt_gpu_head < sptm_virt_gpu_nrec ? sptm_virt_gpu_head : sptm_virt_gpu_nrec,
           sptm_virt_gpu_head, sptm_virt_gpu_head, (u64)&sptm_virt_gpu_head);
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

/* The GPU's own ASCs (gfx-asc, gfx1-asc): an endpoint's message is a mailbox write to one of them.
 */
static struct {
    u64 pa, size;
} gpu_asc[2];

static bool gpu_stop_msg_hit(u64 addr, const u64 *pair, u64 v, int width)
{
    u64 mask = sptm_virt_gpu_stop_msg_mask ? sptm_virt_gpu_stop_msg_mask : ~0UL;

    if ((v & mask) != sptm_virt_gpu_stop_msg)
        return false;
    if (!sptm_virt_gpu_stop_ep)
        return true;
    if (width != 4 || !pair || (pair[1] & 0xff) != sptm_virt_gpu_stop_ep - 1)
        return false;
    /* Not the PMP's ASC, also hooked: only a message to the GPU firmware parks. */
    for (unsigned i = 0; i < ARRAY_SIZE(gpu_asc); i++)
        if (gpu_asc[i].size && addr >= gpu_asc[i].pa && addr < gpu_asc[i].pa + gpu_asc[i].size)
            return true;
    return false;
}

static bool gpu_hook(struct exc_info *ctx, u64 addr, u64 *val, bool write, int width)
{
    if ((sptm_virt_flags & SPTM_VIRT_ANE_TRACE) && sptm_virt_gpu_head + 2 >= sptm_virt_gpu_nrec)
        gpu_park(ctx, "the bounded ANE trace ring is full");
    /* lab M2-ANE-272: a page s2r owns (the debug-link PMGR page) keeps its s2r handling. */
    if ((sptm_virt_flags & SPTM_VIRT_ANE_TRACE) && width < 4 &&
        sptm_virt_s2r_owns_page(addr & ~0x3fffUL)) {
        if (!sptm_virt_s2r_hook(ctx, addr, val, write, width))
            return false;
        gpu_note(ctx, addr, *val, write, width);
        return true;
    }
    u64 now = mrs(CNTPCT_EL0);

    if (!gpu_first_t) {
        gpu_first_t = now;
        if (sptm_virt_gpu_stop_secs)
            gpu_stop_t = now + (u64)sptm_virt_gpu_stop_secs * mrs(CNTFRQ_EL0);
        printf("SPTM-virt[gpu]: first GPU access, %s 0x%lx pc 0x%lx\n", write ? "wr" : "rd", addr,
               ctx->elr);
    }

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
    if (sptm_virt_gpu_stop_msg && write &&
        gpu_stop_msg_hit(addr, width == 4 ? val : NULL, *val, width))
        gpu_park(ctx, "the write the host asked for");
    else if (gpu_stop_t && now >= gpu_stop_t)
        gpu_park(ctx, "the time the host asked for");
    return true;
}

static void gpu_hook_range(const char *what, u64 base, u64 size)
{
    if (gpu_nranges >= GPU_MAX_RANGES || !size)
        return;
    base &= ~0x3fffUL;
    size = ALIGN_UP(size, 0x4000);
    gpu_ranges[gpu_nranges].base = base;
    gpu_ranges[gpu_nranges].size = size;
    gpu_ranges[gpu_nranges].what = what;
    gpu_nranges++;
    if (hv_map_hook(base, gpu_hook, size) < 0)
        printf("SPTM-virt[gpu]: cannot hook %s 0x%lx+0x%lx\n", what, base, size);
    else
        printf("SPTM-virt[gpu]: hooked %s 0x%lx+0x%lx\n", what, base, size);
}

static void gpu_hook_adt(const char *path, int idx, const char *what, u64 off, u64 size)
{
    int p[8];
    u64 pa, sz;

    if (adt_path_offset_trace(adt, path, p) < 0 || adt_get_reg(adt, p, "reg", idx, &pa, &sz) < 0) {
        printf("SPTM-virt[gpu]: no %s reg[%d]; %s not traced\n", path, idx, what);
        return;
    }
    if (!strcmp(what, "sgx"))
        gpu_sgx = pa;
    if (!strcmp(what, "gfx-asc") || !strcmp(what, "gfx1-asc")) {
        gpu_asc[what[3] == '1'].pa = pa;
        gpu_asc[what[3] == '1'].size = sz;
    }
    gpu_hook_range(what, pa + off, size ? size : sz);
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
        /* lab M2-ANE-272: no AIC, its per-interrupt reads would fill the ring during boot. */
    };
    static struct {
        u64 base, size;
        const char *what;
    } w[2 * ANE_TRACE_MAX_REGS + 1 + 2 * DAPF_T8110_MAX_SLICES];
    int n = 0;

    sptm_virt_gpu_print_max = 0; /* export the ring; no per-access console timing noise */
    /* lab M2-ANE-272: auractl's DCC transport is not a capture mode. */
    if (sptm_virt_flags & ~(SPTM_VIRT_ANE_TRACE | BIT(10)))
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
    sptm_virt_gpu_ring = memalign(0x4000, GPU_RING_BYTES);
    if (!sptm_virt_gpu_ring) {
        printf("SPTM-virt[gpu]: no memory for the ring; GPU trace off\n");
        return;
    }
    memset(sptm_virt_gpu_ring, 0, GPU_RING_BYTES);
    gpu_seen = calloc(GPU_SEEN_MAX, sizeof(*gpu_seen));
    if (!gpu_seen)
        printf("SPTM-virt[gpu]: no memory for the first-read table; reads do not print\n");
    sptm_virt_bss_canary = 0xa5a5c0ffee5a5a5aUL; /* read back while the guest runs */
    dc_cvac_range((void *)&sptm_virt_bss_canary, sizeof(sptm_virt_bss_canary));
    sptm_virt_gpu_nrec = GPU_RING_BYTES / sizeof(struct gpu_rec);
    sptm_virt_gpu_head = 0;

    if (sptm_virt_flags & SPTM_VIRT_ANE_TRACE) {
        ane_trace_setup();
        return;
    }

    /* sgx reg 0 holds the GPU's PMGR (+0xe80000), its start control and both ASCs. */
    gpu_hook_adt("/arm-io/sgx", 0, "sgx", 0, 0);
    /* Both GPU coprocessors' ASC windows: the mailboxes the driver and firmware talk over. */
    gpu_hook_adt("/arm-io/gfx-asc", 0, "gfx-asc", 0, 0);
    gpu_hook_adt("/arm-io/gfx1-asc", 0, "gfx1-asc", 0, 0);
    /* The PMP dashboard (PTD records, update words) and the PMP's mailbox. */
    gpu_hook_adt("/arm-io/mcc", 8, "pmp-ptd", 0, 0);
    gpu_hook_adt("/arm-io/mcc", 9, "pmp-ptd-upd", 0, 0);
    gpu_hook_adt("/arm-io/pmp", 0, "pmp-asc", 0, 0);
    printf("SPTM-virt[gpu]: ring 0x%lx (%lu records, head at 0x%lx), stop after %u s or a write of "
           "0x%lx (mask 0x%lx, endpoint %d), print budget %u\n",
           (u64)sptm_virt_gpu_ring, sptm_virt_gpu_nrec, (u64)&sptm_virt_gpu_head,
           sptm_virt_gpu_stop_secs, sptm_virt_gpu_stop_msg, sptm_virt_gpu_stop_msg_mask,
           (int)sptm_virt_gpu_stop_ep - 1, sptm_virt_gpu_print_max);
}
