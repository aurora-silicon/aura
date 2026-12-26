/* SPDX-License-Identifier: MIT */

/*
 * TPM_GUEST: aura's Stage 2 stays at EL2 and runs the next stage as a FEAT_NV2 guest at virtual
 * EL2 under a stage 2, with a TPM 2.0 on the TCG TIS memory-mapped interface (EAC-SEP phase P1;
 * docs/tpm-guest.md describes the design and limitations).
 *
 * The hand-off is aura's usual one up to the last instruction: kboot prepares the device tree and
 * the payload, main.c shuts the devices down and calls next_stage.entry. The linker wraps
 * (Makefile) turn that call into tpmg_boot_entry(), which
 *   - copies the device tree and adds the TPM, its event log, PSCI and aura's own reservations,
 *   - measures the Stage 2 (as Stage 1 reported it), the payload and that tree,
 *   - from then on allocates only from a carve-out above the guest's RAM,
 *   - starts the TPM, extends PCR0/PCR1 and writes the TCG event log the guest's firmware goes on
 *     with,
 *   - builds the stage 2: everything identity-mapped except aura's image and carve-out (absent),
 *     the TIS window (emulated) and the CPU entry registers (filtered),
 *   - parks the secondaries in aura for PSCI and enters the guest on the boot CPU.
 */

#include "../build/build_cfg.h"

#include "tpm_guest.h"
#include "adt.h"
#include "aic.h"
#include "arm_cpu_regs.h"
#include "attest_dart_guard.h"
#include "attest_dma_guard.h"
#include "attest_engine.h"
#include "attest_monitor.h"
#include "attest_sep_gate.h"
#include "cpu_regs.h"
#include "dockchannel_uart.h"
#include "exception.h"
#include "hv.h"
#include "iodev.h"
#include "malloc.h"
#include "mcc.h"
#include "memory.h"
#include "nv2.h"
#include "secboot.h"
#include "smp.h"
#include "string.h"
#include "tpm_guest_backend.h"
#include "tpm_guest_log.h"
#include "utils.h"
#include "vsprintf.h"
#include "wdt.h"
#include "xnuboot.h"

#ifndef SYS_CPACR_EL12
#define SYS_CPACR_EL12 sys_reg(3, 5, 1, 0, 2)
#endif

#include "libfdt/libfdt.h"

void aura_sha256(const void *data, size_t size, u8 digest[32]);
void exc_sync(u64 *regs);
void exc_irq(u64 *regs);
void exc_fiq(u64 *regs);
void exc_serr(u64 *regs);
extern const struct iodev_ops iodev_log_ops; /* kboot.c: the aura_stage2.log ring */
extern const char *const aura_version;
extern uint64_t vaddr_bits; /* hv_vm.c */

/* aura's memory after the hand-off: stage-2 tables, NV pages, anything allocated from then on.
 * Taken from the top of RAM before the device tree's /memory is written, so the guest never has
 * it as RAM, and unmapped from its stage 2. */
#define TPMG_CARVE_SIZE   (16UL << 20)
#define TPMG_LOG_SIZE     (64UL << 10)
#define TPMG_MAX_IMPL     16
#define TPMG_MAX_DMA_DEVS 128

enum tpmg_dma_kind {
    TPMG_DMA_NONE = 0,
    TPMG_DMA_DART_T8110,
    TPMG_DMA_DART_T8020,
    TPMG_DMA_SART,
    TPMG_DMA_UAT,
};

enum tpmg_attest_stage {
    TPMG_ATTEST_IDLE = 0,
    TPMG_ATTEST_REFKEY_WAIT,
    TPMG_ATTEST_OSKA_WAIT,
};

struct tpmg_dma_dev {
    u64 base;
    u64 size;
    enum tpmg_dma_kind kind;
    void *guard;
};

volatile bool tpmg_live;
/* TPMG_TRAP_SW: the guest's data-cache set/way operations trap to aura (tpmg_sw_op). */
#ifdef TPMG_TRAP_SW
#define TPMG_HCR_SW HCR_TSW
#else
#define TPMG_HCR_SW 0
#endif
/* TPMG_TRAP_SERR: physical SErrors from the guest come to aura (HCR.AMO), which dumps the guest
 * and the core's error registers before anything else runs. */
#ifdef TPMG_TRAP_SERR
#define TPMG_HCR_SERR HCR_AMO
#else
#define TPMG_HCR_SERR 0
#endif
/* HCR.TWI: trap WFI so Apple cpuidle deep-sleep (CYC_OVRD WFI_MODE=3) cannot power-gate
 * the core and wipe EL2 state under aura's monitor. */
#define TPMG_HCR_FIXED (HCR_TWI | TPMG_HCR_SW | TPMG_HCR_SERR)
u64 tpmg_guest_hcr_extra = TPMG_HCR_FIXED;
#ifdef TPMG_TRAP_SW
static u64 tpmg_sw_ops, tpmg_sw_flushes;
#endif
u64 tpmg_guest_timer_cval;
/* After a TPMG_SAMPLE tear-down: aura prints into its ring only (its heap was the guest's). */
static volatile bool tpmg_ring_only;
#ifdef TPMG_DC_CONSOLE
static void tpmg_kis_flush(void);
#endif

/* printf() formats into 512 bytes: a long report goes out line by line, in 400-byte pieces. */
__attribute__((unused)) static void tpmg_print_text(const char *prefix, const char *text)
{
    while (*text) {
        const char *nl = strchr(text, '\n');
        size_t len = nl ? (size_t)(nl - text) : strlen(text);
        size_t piece = min(len, (size_t)400);
        printf("%s%.*s%s\n", prefix, (int)piece, text, piece < len ? " ..." : "");
        text += piece;
        if (piece == len && nl)
            text++;
    }
#ifdef TPMG_DC_CONSOLE
    tpmg_kis_flush();
#endif
}

#ifdef TPMG_UB_MAP
/*
 * One U-Boot build's map (gen_ub_map.py in the J413 kit): function families by source object and
 * the branch sites the U-Boot smoke turns into HVCs. Offsets from the image start.
 */
enum { UB_CALL = 1, UB_RELOC, UB_CACHES, UB_END, UB_VEC, UB_HANG };
#include TPMG_UB_MAP_FILE

/* The family (0-7) of an offset into the U-Boot image; 7 (other) outside every range. */
static int tpmg_ub_family(u64 off)
{
    int lo = 0, hi = TPMG_UB_NFAM - 1;
    while (lo <= hi) {
        int mid = (lo + hi) / 2;
        if (off < TPMG_UB_FAM[mid].start)
            hi = mid - 1;
        else if (off >= TPMG_UB_FAM[mid].end)
            lo = mid + 1;
        else
            return TPMG_UB_FAM[mid].fam;
    }
    return 7;
}

/* Number of the map's site words this image does not have (0: it is the map's build). */
static int tpmg_ub_mismatches(const u8 *img, u64 size)
{
    int bad = 0;
    for (int i = 0; i < TPMG_UB_NSITES; i++) {
        u32 w;
        if (TPMG_UB_SITES[i].off + 4 > size) {
            bad++;
            continue;
        }
        memcpy(&w, img + TPMG_UB_SITES[i].off, 4);
        bad += w != TPMG_UB_SITES[i].word;
    }
    return bad;
}
#endif

static struct {
    u64 carve_base, carve_pos, carve_end; /* carve_end: the arena's end (below the crumbs) */
    bool arena;                           /* allocations come from the carve-out */
    bool handoff; /* kboot_boot() succeeded and next_stage.entry is tpmg_boot_entry */
    generic_func *os_entry;
    void *os_dt;
    const void *payload; /* the kernel payload as payload.c measured it, and its size */
    u64 payload_size;
    u8 seed[32];
    bool seeded;
    /* what the guest gets */
    void *dt;
    u8 *log;
    u8 *attest_bounce; /* 16 KiB guest-owned coherent bounce page ("AAT1") */
    u64 tis_base;      /* Active TIS MMIO window (TPM_GUEST_TIS_BASE or free fallback on M4+) */
    struct attest_monitor *attest_mon;
    struct attest_engine *attest_eng;
    struct attest_engine_tx *attest_tx;
    u8 *attest_dev_buf;
    u8 *attest_refkey;
    u8 *attest_ool_scratch;
    enum tpmg_attest_stage attest_stage;
    u32 attest_rk_handle;
    u32 attest_rk_src_handle;
    u32 attest_rk_env_ver;
    bool attest_rk_tried_src;
    struct attest_sep_gate *sep_gate;
    struct attest_dart_guard *sep_dart_guard;
    struct tpmg_dma_dev *dma_devs;
    u32 n_dma_devs;
    u64 *dma_scratch[3];
    bool dma_isolated;
    u8 attest_tx_nonce[ATTEST_NONCE_LEN];
    bool attest_tx_active;
    u64 sep_mbox, sep_dart;
    u32 sep_sid;
    bool sep_sid_valid;
    int sep_i2a_irq;
    bool sep_i2a_irq_valid;
    bool sep_i2a_sw_asserted;
    u64 sep_latched_msg0;
    bool sep_msg0_valid;
    u8 *sep_shadow;
    u8 *sep_shadow_out;
    u64 pcr_gen;
    u64 impl[TPMG_MAX_IMPL];
    int n_impl;
    u8 startup_locality;
    bool backend_ok;
    u64 vtcr, vttbr; /* the stage 2, as built */
#ifdef TPMG_SMOKE
    u8 *smoke_buf;
#ifdef TPMG_SMOKE_UBOOT
    u8 *ub_buf; /* the U-Boot smoke's copy of U-Boot (guest RAM) */
    u64 ub_size;
#endif
#endif
#ifdef TPMG_SAMPLE
    void *handoff_dt;
    u32 handoff_dt_size;
#endif
#ifdef TPMG_DRYRUN
    void *dryrun_dt;
    u32 dryrun_dt_size;
#endif
} tpmg;

static DECLARE_SPINLOCK(tpmg_tis_lock);
static DECLARE_SPINLOCK(tpmg_con_lock);
static DECLARE_SPINLOCK(tpmg_psci_lock);
static DECLARE_SPINLOCK(tpmg_attest_lock);
static DECLARE_SPINLOCK(tpmg_sep_lock);
static DECLARE_SPINLOCK(tpmg_dart_lock);
static DECLARE_SPINLOCK(tpmg_dma_lock);

/* ---- breadcrumbs (bring-up builds) ----
 * TPMG_CRUMB_PA=<pa>: a 512-byte record at a fixed physical address inside the carve-out, cleaned
 * to DRAM at every step, so a boot that dies (and is reset by the trial watchdog) leaves where it
 * got. The kit puts it at the tail of the production Stage 2's own log ring (aura_stage2.log, an
 * MTD phram the production Linux exposes read-only), which production's log does not reach.
 * TPMG_STOP_AT=<n>: reset the SoC on reaching checkpoint n, to time it from outside.
 */
#ifndef TPMG_CRUMB_PA
#define TPMG_CRUMB_PA 0UL
#endif
#ifndef TPMG_STOP_AT
#define TPMG_STOP_AT 0
#endif
#define TPMG_CRUMB_MAGIC 0x31425243474d5054UL /* "TPMGCRB1" */
#define TPMG_CRUMB_SIZE  512

enum tpmg_checkpoint {
    CP_PREPARE_DT = 1, /* kboot_prepare_dt wrapper, carve-out taken */
    CP_KBOOT_BOOT,     /* kboot_boot succeeded, hand-off hijacked */
    CP_BOOT_ENTRY,     /* tpmg_boot_entry */
    CP_TIS_FREE,       /* ADT walk: TIS window free */
    CP_DT_READY,       /* device tree copied and edited */
    CP_MEASURED,
    CP_TPM_STARTED, /* back end init, extends, log written */
    CP_STAGE2,      /* stage-2 tables built */
    CP_NV2_PAGES,
    CP_PARKED,       /* secondaries in tpmg_cpu_park */
    CP_ENTER,        /* boot CPU: ERET into the guest (DRYRUN: EL2 jump) */
    CP_FIRST_TRAP,   /* first exception from the guest */
    CP_FIRST_TIS,    /* first TIS access */
    CP_FIRST_PSCI,   /* first SMC */
    CP_FIRST_CPU_ON, /* a secondary entered the guest */
    CP_MAX,
};

struct tpmg_crumbs {
    u64 magic;
    u64 cntfrq;
    u32 checkpoint, cpu_on_count;
    u64 cp_time[CP_MAX]; /* CNTPCT at each checkpoint, 0 if not reached */
    u64 n_sync, n_unhandled, n_psci, n_tis, n_s2abort, n_aura_fault;
    u64 last_esr, last_elr, last_far, last_spsr; /* the latest slow-path trap from the guest */
    u64 unh_esr, unh_elr;                        /* the latest unhandled one */
    u64 fault_esr, fault_elr, fault_far;         /* aura's own latest fault at EL2 */
    char tag[32];
    char msg[TPMG_CRUMB_SIZE - 8 * 2 - 4 * 2 - 8 * CP_MAX - 8 * 6 - 8 * 4 - 8 * 2 - 8 * 3 - 32];
};
_Static_assert(sizeof(struct tpmg_crumbs) == TPMG_CRUMB_SIZE, "crumb record size");

static struct tpmg_crumbs *tpmg_cr;
static void tpmg_fail(const char *why) __attribute__((noreturn));
static void tpmg_dump_guest(const u64 *regs, const char *why);
#ifdef TPMG_SAMPLE
static void tpmg_sample_stop(u64 *regs, const char *why) __attribute__((noreturn));
static void tpmg_sample_trap(u64 esr, u64 elr);
static bool tpmg_sample_fiq(u64 *regs);
static void tpmg_sample_serr(u64 *regs);
#endif
static bool tpmg_in_carve(u64 a);

static void tpmg_crumb_flush(void)
{
    if (!tpmg_cr)
        return;
    dc_civac_range(tpmg_cr, TPMG_CRUMB_SIZE);
    sysop("dsb sy");
}

static void tpmg_crumb_init(void)
{
    u64 pa = TPMG_CRUMB_PA;
    if (!pa || pa & 63 || !tpmg_in_carve(pa) || !tpmg_in_carve(pa + TPMG_CRUMB_SIZE - 1)) {
        if (pa)
            printf("TPMG: crumbs at 0x%lx not inside the carve-out: off\n", pa);
        return;
    }
    tpmg.carve_end = ALIGN_DOWN(pa, SZ_16K); /* the arena stays below the record's page */
    tpmg_cr = (struct tpmg_crumbs *)pa;
    memset(tpmg_cr, 0, TPMG_CRUMB_SIZE);
    tpmg_cr->magic = TPMG_CRUMB_MAGIC;
    tpmg_cr->cntfrq = mrs(CNTFRQ_EL0);
    strncpy(tpmg_cr->tag, aura_version, sizeof(tpmg_cr->tag) - 1);
    tpmg_crumb_flush();
    printf("TPMG: crumbs at 0x%lx (stop at checkpoint %d)\n", pa, TPMG_STOP_AT);
}

static void tpmg_crumb(enum tpmg_checkpoint cp)
{
    if (tpmg_cr) {
        if (!tpmg_cr->cp_time[cp])
            tpmg_cr->cp_time[cp] = mrs(CNTPCT_EL0);
        if (cp > tpmg_cr->checkpoint)
            tpmg_cr->checkpoint = cp;
        tpmg_crumb_flush();
    }
    if (TPMG_STOP_AT && (int)cp == TPMG_STOP_AT) {
        printf("TPMG: STOP_AT %d reached: resetting the SoC\n", cp);
        tpmg_crumb_flush();
        reboot();
    }
}

/* ---- smoke run (TPMG_SMOKE builds) ----
 * A round trip that needs no console: a small guest (tpm_guest_asm.S, copied into guest RAM) runs
 * at virtual EL2 under the same EL2 state as the real guest entry, replays U-Boot's first steps one
 * at a time and reports each with hvc #0x100+n; aura records every step, every trap in it, a guest
 * exception (its vectors report with hvc #0x1fe), an EL2-timer timeout per step and trap storms,
 * then tears the guest down and hands off as TPMG_DRYRUN does, with the step log in
 * /chosen/aurora,tpmg-smoke. TPMG_SMOKE_S2 runs it under aura's stage 2.
 */
#ifdef TPMG_SMOKE
#define SMOKE_STEPS      32
#define SMOKE_BUF        (128UL << 10)
#define SMOKE_TIMEOUT_MS 500
#define SMOKE_STORM      100000
#define SMOKE_MAX_FAULTS 16

static const char *const smoke_names[SMOKE_STEPS + 1] = {
    "-",
    "CurrentEL",
    "SCTLR_EL2 rmw",
    "ic iallu",
    "HCR_EL2",
    "VBAR_EL1",
    "CPACR+FP",
    "DAIF SError",
    "MIDR/MPIDR",
    "ID regs (TID3)",
    "counter",
    "TLBI alle2/vmalle1",
    "DC civac",
    "page tables",
    "MMU A U-Boot TCR (EL2 names)",
    "MMU B S1 TCR (IPS40,TG1 0)",
    "MMU C B+TG1 4K",
    "MMU D B+IPS 36",
    "MMU E A by EL1 names",
    "MMU F 16K granule",
    "MMU E with NV|NV2 off",
    "MMU E under stage 2",
    "MMU 4K T0SZ 16 (L0 start)",
    "MMU E NV off + stage 2",
    "MMU on (F 16K), stays on",
    "memory (MMU on)",
    "device read",
    "TIS read",
    "MMU off",
    "EL1 timer+CNTHCTL",
    "SMC PSCI_VERSION",
    "ERET to EL2h",
    "BRK -> own vector",
};

/* Steps whose failure is a finding, not a failed smoke (the TCR experiments). */
#define SMOKE_DIAG(n) ((n) >= 14 && (n) <= 23) /* the MMU-on experiments */

static struct {
    bool active;
    int step; /* the step running (the guest's x27) */
    u32 faults;
    u64 t0, traps_step;
    struct {
        bool done;
        u32 traps;
        u64 x[4];
        u64 last_esr, last_elr, us;
        const char *fault; /* how it failed, aura resumed the guest at its x28 */
        u64 f_esr, f_far, f_elr;
        /* at an abort: the hardware EL1 translation registers, HCR/VTCR/aura's own TCR_EL2, and
         * AT S1E1R of the faulting address as is, with NV|NV2 cleared, and with VM set */
        u64 tcr, ttbr0, sctlr, mair, hcr, vtcr, tcr2, par, par_nonv, par_vm;
    } rec[SMOKE_STEPS + 2];
    const char *end;
    u64 end_esr, end_elr, end_far, end_spsr, unh_esr, unh_elr;
    u8 *buf;
} sm;

#ifdef TPMG_SMOKE_UBOOT
static char sm_text[16384];
#else
static char sm_text[8192];
#endif
static u32 sm_len;

static void smoke_line(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
static void smoke_line(const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(sm_text + sm_len, sizeof(sm_text) - sm_len, fmt, ap);
    va_end(ap);
    if (n > 0)
        sm_len = min(sm_len + n, (u32)sizeof(sm_text) - 1);
}

static void smoke_timer_arm(void)
{
    /* At EL2 with E2H the EL0 timer names are the EL2 physical timer; with HCR.FMO its FIQ
     * reaches EL2 from the guest whatever the guest masks. */
    msr(CNTP_CVAL_EL0, mrs(CNTPCT_EL0) + mrs(CNTFRQ_EL0) / 1000 * SMOKE_TIMEOUT_MS);
    msr(CNTP_CTL_EL0, 1);
    sysop("isb");
}

static void smoke_end(const char *why)
{
    sm.end = why;
    sm.active = false;
    msr(CNTP_CTL_EL0, 0);
    /* Back to nv2_probe_call's caller (nv2_probe_ret), at EL2h with DAIF masked. */
    msr(ELR_EL2, (u64)nv2_probe_ret);
    msr(SPSR_EL2, 0x3c9);
}

static int smoke_cur(u64 *regs)
{
    return regs[27] >= 1 && regs[27] <= SMOKE_STEPS ? (int)regs[27] : sm.step;
}

/*
 * The guest's step failed (an abort that reached aura, its own vector, a timeout): note it, turn
 * the guest's MMU off and resume it where the step said (x28). Without one, or after too many,
 * end the run.
 */
static u64 smoke_at(u64 va)
{
    u64 save = mrs(PAR_EL1), par;
    __asm__ volatile("at s1e1r, %0" ::"r"(va) : "memory");
    sysop("isb");
    par = mrs(PAR_EL1);
    msr(PAR_EL1, save);
    return par;
}

/* The state the hardware translated the guest's fetch with, and what the walker says about it. */
static void smoke_dump(int n, u64 far)
{
    typeof(sm.rec[0]) *r = &sm.rec[n];
    u64 hcr = mrs(HCR_EL2);

    r->tcr = mrs(SYS_TCR_EL12);
    r->ttbr0 = mrs(SYS_TTBR0_EL12);
    r->sctlr = mrs(SYS_SCTLR_EL12);
    r->mair = mrs(sys_reg(3, 5, 10, 2, 0)); /* MAIR_EL12 */
    r->hcr = hcr;
    r->vtcr = mrs(VTCR_EL2);
    r->tcr2 = mrs(sys_reg(3, 4, 2, 0, 2)); /* aura's own TCR_EL2 */
    r->par = smoke_at(far);
    msr(HCR_EL2, hcr & ~(HCR_NV | HCR_NV2));
    sysop("isb");
    r->par_nonv = smoke_at(far);
    msr(HCR_EL2, hcr);
    sysop("isb");
    if (tpmg.vttbr && !(hcr & HCR_VM)) {
        u64 vttbr = mrs(VTTBR_EL2), vtcr = mrs(VTCR_EL2);
        msr(VTCR_EL2, tpmg.vtcr);
        msr(VTTBR_EL2, tpmg.vttbr);
        msr(HCR_EL2, hcr | HCR_VM);
        sysop("isb");
        r->par_vm = smoke_at(far);
        msr(HCR_EL2, hcr);
        msr(VTTBR_EL2, vttbr);
        msr(VTCR_EL2, vtcr);
        sysop("isb");
    }
    printf("TPMG-SMOKE: step %2d regs: TCR_EL1 0x%lx TTBR0 0x%lx SCTLR 0x%lx MAIR 0x%lx HCR 0x%lx "
           "VTCR 0x%lx TCR_EL2 0x%lx; AT 0x%lx, NV off 0x%lx, VM on 0x%lx\n",
           n, r->tcr, r->ttbr0, r->sctlr, r->mair, r->hcr, r->vtcr, r->tcr2, r->par, r->par_nonv,
           r->par_vm);
}

static void smoke_recover(u64 *regs, const char *how, u64 esr, u64 far, u64 elr)
{
    int n = smoke_cur(regs);
    if (!sm.rec[n].fault && (esr >> 26) >= ESR_EC_IABORT_LOWER && (esr >> 26) <= 0x25)
        smoke_dump(n, far);
    sm.rec[n].fault = how;
    sm.rec[n].f_esr = esr;
    sm.rec[n].f_far = far;
    sm.rec[n].f_elr = elr;
    printf("TPMG-SMOKE: step %2d %-28s FAULT %s esr 0x%lx far 0x%lx elr 0x%lx\n", n, smoke_names[n],
           how, esr, far, elr);
    if (!regs[28] || ++sm.faults > SMOKE_MAX_FAULTS) {
        sm.end_esr = esr;
        sm.end_elr = elr;
        sm.end_far = far;
        smoke_end(how);
        return;
    }
    msr(SYS_SCTLR_EL12, mrs(SYS_SCTLR_EL12) & ~(SCTLR_M | SCTLR_C));
    sysop("isb");
    __asm__ volatile("tlbi vmalls12e1" ::: "memory");
    sysop("dsb nsh");
    msr(ELR_EL2, regs[28]);
    sm.traps_step = 0;
    smoke_timer_arm();
}

#ifdef TPMG_SMOKE_UBOOT

/*
 * The U-Boot smoke (TPMG_SMOKE_UBOOT): the guest is a copy of the real U-Boot (the map's build),
 * entered as the real guest entry enters it, with every call site of its start path, board_init_f,
 * relocation, board_init_r up to its device scan and the cache/MMU set-up turned into an HVC. aura
 * notes each site with its time and the traps since the one before and does the branch itself; its
 * exception vectors, hang() and panic() end the run, as do a step without a site for
 * TPMG_UB_STEP_MS (then aura samples it 8 times 100 ms apart: stuck or moving), an abort that
 * reaches aura, a trap storm, an SError or TPMG_UB_MAX_MS in all. Then the DRYRUN hand-off.
 */
#ifndef TPMG_UB_STEP_MS
#define TPMG_UB_STEP_MS 5000
#endif
#ifndef TPMG_UB_MAX_MS
#define TPMG_UB_MAX_MS 30000
#endif
#define UB_HITS    200
#define UB_PRINTS  12
#define UB_TRAPS   16
#define UB_SAMPLES 8
#define UB_STORM   2000000
#define UB_HVC     0xd4003c02U /* hvc #0x1e0 */

static struct {
    bool ok; /* the copy is the map's build and is patched */
    int mismatches;
    u64 base, reloc_off; /* the copy; U-Boot's relocation offset once it relocates */
    bool relocated;
    u32 nhits, lost;
    struct {
        u16 site;
        u8 phase; /* 0 = in the copy, 1 = relocated */
        u32 us, traps;
    } hit[UB_HITS];
    u64 traps, traps_since, trap_ring[UB_TRAPS][2];
    u32 trap_head;
    u32 nprints;
    struct {
        u16 site;
        u64 x1;
        char s[72];
    } print[UB_PRINTS];
    /* the end */
    const char *why;
    int end_site;
    u64 e_esr, e_elr, e_far, e_spsr, e_x30, e_ipa;
    u64 el1_esr, el1_elr, el1_far, el1_spsr, sctlr1, tcr1, ttbr0, mair1, vbar1;
    u64 at_reloc[4]; /* x0 (relocaddr), x9 (reloc_off), sp, SCTLR_EL1 at the relocation */
    u64 gd_reloc[10], gd_end[10]; /* U-Boot's gd (x18) fields: see ub_gd() */
    u64 x18_reloc, x18_end;
    u64 sctlr_after_sbp; /* SCTLR_EL1 (hardware) after save_boot_params: its I-cache bit */
    int nsamples;
    u64 spc[UB_SAMPLES + 1], shash[UB_SAMPLES + 1];
    u32 code[32];
    u64 code_pa;
} ub;

static u64 ub_now_us(void)
{
    return (mrs(CNTPCT_EL0) - sm.t0) / (mrs(CNTFRQ_EL0) / 1000000);
}

static void ub_timer_arm(u64 ms)
{
    u64 left_ms = TPMG_UB_MAX_MS - min(ub_now_us() / 1000, (u64)TPMG_UB_MAX_MS);
    if (ms > left_ms)
        ms = left_ms ? left_ms : 1;
    msr(CNTP_CVAL_EL0, mrs(CNTPCT_EL0) + mrs(CNTFRQ_EL0) / 1000 * ms);
    msr(CNTP_CTL_EL0, 1);
    sysop("isb");
}

/* A guest virtual address to a physical one (its stage 1 and aura's stage 2), or 0. */
static u64 ub_pa(u64 va)
{
    u64 save = mrs(PAR_EL1), par;
    __asm__ volatile("at s12e1r, %0" ::"r"(va) : "memory");
    sysop("isb");
    par = mrs(PAR_EL1);
    msr(PAR_EL1, save);
    if (par & 1)
        return 0;
    return (par & GENMASK(47, 12)) | (va & 0xfff);
}

static bool ub_readable(u64 pa, u64 len)
{
    return pa && pa + len > pa && !tpmg_in_carve(pa) && !tpmg_in_carve(pa + len - 1) &&
           hv_pt_is_ram(pa) && hv_pt_is_ram(pa + len - 1);
}

static u64 ub_hash(const u64 *regs)
{
    u64 h = mrs(ELR_EL2) ^ mrs(SP_EL1);
    for (int i = 0; i < 31; i++)
        h = h * 0x100000001b3UL ^ regs[i];
    return h;
}

static void ub_gd(u64 x18, u64 out[10]);
static void ub_end(u64 *regs, const char *why, int site)
{
    if (site >= 0 && TPMG_UB_SITES[site].kind == UB_VEC)
        tpmg_dump_guest(regs, TPMG_UB_SITES[site].name); /* the registers it took it with */
    ub.why = why;
    ub.x18_end = regs[18];
    ub_gd(regs[18], ub.gd_end);
    ub.end_site = site;
    ub.e_esr = mrs(ESR_EL2);
    ub.e_elr = mrs(ELR_EL2);
    ub.e_far = mrs(FAR_EL2);
    ub.e_spsr = mrs(SPSR_EL2);
    ub.e_x30 = regs[30];
    ub.e_ipa = (mrs(HPFAR_EL2) & GENMASK(43, 4)) << 8;
    ub.el1_esr = mrs(SYS_ESR_EL12);
    ub.el1_elr = mrs(SYS_ELR_EL12);
    ub.el1_far = mrs(SYS_FAR_EL12);
    ub.el1_spsr = mrs(sys_reg(3, 5, 4, 0, 0)); /* SPSR_EL12 */
    ub.sctlr1 = mrs(SYS_SCTLR_EL12);
    ub.tcr1 = mrs(SYS_TCR_EL12);
    ub.ttbr0 = mrs(SYS_TTBR0_EL12);
    ub.mair1 = mrs(sys_reg(3, 5, 10, 2, 0)); /* MAIR_EL12 */
    ub.vbar1 = mrs(SYS_VBAR_EL12);
#ifdef TPMG_DC_CONSOLE
    /* At a vector site the EL2 ESR/ELR are those of the site's own HVC; the exception U-Boot took
     * is in the EL1 registers (vector 3/7/11/15 = SError). */
    printf("UB end after %lu us: %s%s%s; el2 esr 0x%lx elr 0x%lx far 0x%lx; el1 esr 0x%lx elr "
           "0x%lx far 0x%lx spsr 0x%lx\n",
           ub_now_us(), why, site >= 0 ? " at " : "", site >= 0 ? TPMG_UB_SITES[site].name : "",
           ub.e_esr, ub.e_elr, ub.e_far, ub.el1_esr, ub.el1_elr, ub.el1_far, ub.el1_spsr);
    tpmg_kis_flush();
#endif
    /* The code around where it was (or where its exception came from). */
    u64 pc = site >= 0 && TPMG_UB_SITES[site].kind == UB_VEC ? ub.el1_elr : ub.e_elr;
    u64 pa = ub_pa(ALIGN_DOWN(pc, 4) - 64);
    if (pa && ub_readable(pa, 128)) {
        ub.code_pa = pa;
        for (int i = 0; i < 32; i++)
            ub.code[i] = read32(pa + 4 * i);
    }
    smoke_end(why);
}

/*
 * U-Boot 1ee10f7e's global_data (x18) fields (pahole of its ELF): new_gd 8, fdt_blob 16, ram_size
 * 48, ram_top 56, flags 64, ram_base 88, relocaddr 96, start_addr_sp 112, reloc_off 120, mon_len
 * 136.
 */
static const u16 ub_gd_off[10] = {8, 16, 48, 56, 64, 88, 96, 112, 120, 136};
static const char *const ub_gd_name[10] = {"new_gd",    "fdt_blob", "ram_size",  "ram_top",
                                           "flags",     "ram_base", "relocaddr", "start_sp",
                                           "reloc_off", "mon_len"};
static void ub_gd(u64 x18, u64 out[10])
{
    u64 pa = ub_pa(x18);
    for (int i = 0; i < 10; i++)
        out[i] = pa && ub_readable(pa, 0x90) ? read64(pa + ub_gd_off[i]) : ~0UL;
    if (pa && ub_readable(pa, 0x90))
        out[9] &= 0xffffffff;
}

static void ub_gd_line(const char *when, u64 x18, const u64 gd[10])
{
    smoke_line("gd %s: x18 %lx", when, x18);
    for (int i = 0; i < 10; i++)
        smoke_line(" %s %lx", ub_gd_name[i], gd[i]);
    smoke_line("\n");
}

/* Where a site address is in the map (index), or -1; *phase = 0 copy, 1 relocated. */
static int ub_site(u64 addr, u8 *phase)
{
    for (int p = 0; p < 2; p++) {
        if (p && !ub.relocated)
            break;
        u64 base = ub.base + (p ? ub.reloc_off : 0);
        if (addr < base || addr >= base + tpmg.ub_size)
            continue;
        u64 off = addr - base;
        for (int i = 0; i < TPMG_UB_NSITES; i++)
            if (TPMG_UB_SITES[i].off == off) {
                *phase = p;
                return i;
            }
    }
    return -1;
}

static void ub_print(int site, const u64 *regs)
{
    if (ub.nprints >= UB_PRINTS)
        return;
    typeof(ub.print[0]) *p = &ub.print[ub.nprints++];
    p->site = site;
    p->x1 = regs[1];
    u64 pa = ub_pa(regs[0]);
    u32 n = 0;
    if (pa && ub_readable(pa, sizeof(p->s))) {
        for (; n < sizeof(p->s) - 1; n++) {
            char c = read8(pa + n);
            if (!c)
                break;
            p->s[n] = (c >= 0x20 && c < 0x7f && c != '"') ? c : '.';
        }
    }
    p->s[n] = 0;
}

static void ub_timeout(u64 *regs)
{
    msr(CNTP_CTL_EL0, 0);
    if (ub_now_us() / 1000 >= TPMG_UB_MAX_MS && !ub.nsamples) {
        ub_end(regs, "the time cap (TPMG_UB_MAX_MS) ended", -1);
        return;
    }
    ub.spc[ub.nsamples] = mrs(ELR_EL2);
    ub.shash[ub.nsamples] = ub_hash(regs);
    if (ub.nsamples++ < UB_SAMPLES) {
        ub_timer_arm(100);
        return;
    }
    bool same = true;
    for (int i = 1; i < ub.nsamples; i++)
        same &= ub.shash[i] == ub.shash[0];
    ub_end(regs,
           same
               ? "stuck: no site for TPMG_UB_STEP_MS, then 8 samples with the same pc and registers"
               : "no site for TPMG_UB_STEP_MS, still moving (slow, or looping)",
           -1);
}

/* Every synchronous trap from the U-Boot smoke guest. */
static bool ub_sync(u64 *regs)
{
    u64 esr = mrs(ESR_EL2), elr = mrs(ELR_EL2);
    u32 ec = esr >> 26;

    if (ec == 0x16 && (esr & 0xffff) == 0x1e0) {
        u8 phase = 0;
        u64 at = elr - 4;
        int i = ub_site(at, &phase);
        if (i < 0) {
            ub_end(regs, "an HVC at no site of the map", -1);
            return true;
        }
        u32 word = TPMG_UB_SITES[i].word, kind = TPMG_UB_SITES[i].kind;
        if (ub.nhits < UB_HITS) {
            ub.hit[ub.nhits].site = i;
            ub.hit[ub.nhits].phase = phase;
            ub.hit[ub.nhits].us = ub_now_us();
            ub.hit[ub.nhits].traps = ub.traps_since;
            ub.nhits++;
        } else {
            ub.lost++;
        }
#ifdef TPMG_DC_CONSOLE
        printf("UB %u %s%s +%lu\n", (u32)ub_now_us(), phase ? "R " : "", TPMG_UB_SITES[i].name,
               ub.traps_since);
#endif
        ub.traps_since = 0;
        ub.nsamples = 0;
        if (TPMG_UB_SITES[i].print)
            ub_print(i, regs);
        if (TPMG_UB_SITES[i].off == 0x7760 && !ub.sctlr_after_sbp)
            ub.sctlr_after_sbp = mrs(SYS_SCTLR_EL12) | BIT(63);
        if (kind == UB_VEC) {
            ub_end(regs, "U-Boot took an exception (its vector)", i);
            return true;
        }
        if (kind == UB_HANG) {
            ub_end(regs, "U-Boot called hang()/panic()", i);
            return true;
        }
        if (kind == UB_END) {
            ub_end(regs, "reached board_init_r's device scan: PASS", i);
            return true;
        }
#ifdef TPMG_UB_END_EARLY
        if (kind == UB_CACHES) {
            ub_end(regs, "reached board_init_r's enable_caches: PASS (TPMG_UB_END_EARLY)", i);
            return true;
        }
#endif
        if (kind == UB_RELOC) {
            ub.at_reloc[0] = regs[0];
            ub.at_reloc[1] = regs[9];
            ub.at_reloc[2] = mrs(SP_EL1);
            ub.at_reloc[3] = mrs(SYS_SCTLR_EL12);
            ub.reloc_off = regs[9];
            ub.relocated = true;
            ub.x18_reloc = regs[18];
            ub_gd(regs[18], ub.gd_reloc);
#ifdef TPMG_DC_CONSOLE
            printf("UB relocate_code: relocaddr 0x%lx reloc_off 0x%lx x18 0x%lx ram_base 0x%lx "
                   "ram_size "
                   "0x%lx ram_top 0x%lx new_gd 0x%lx start_sp 0x%lx\n",
                   regs[0], regs[9], regs[18], ub.gd_reloc[5], ub.gd_reloc[2], ub.gd_reloc[3],
                   ub.gd_reloc[0], ub.gd_reloc[7]);
#endif
        }
        /* The branch the HVC replaced: B or BL, imm26. */
        s64 imm = (s64)((u64)(word & 0x3ffffff) << 38) >> 36;
        if ((word & 0x7c000000) != 0x14000000) {
            ub_end(regs, "a site word that is not B/BL", i);
            return true;
        }
        if (word & 0x80000000)
            regs[30] = at + 4;
        msr(ELR_EL2, at + imm);
        if (ub_now_us() / 1000 >= TPMG_UB_MAX_MS) {
            ub_end(regs, "the time cap (TPMG_UB_MAX_MS) ended", i);
            return true;
        }
        ub_timer_arm(TPMG_UB_STEP_MS);
        return true;
    }
    if (ec == 0x16 && (esr & 0xffff) == 1) {
        ub_end(regs, "hvc #1", -1);
        return true;
    }
    if (ec == ESR_EC_IABORT_LOWER || ec == ESR_EC_DABORT_LOWER) {
        u64 ipa = (mrs(HPFAR_EL2) & GENMASK(43, 4)) << 8;
        if (ec == ESR_EC_IABORT_LOWER || !(mrs(HCR_EL2) & HCR_VM) || !hv_pt_walk(ipa)) {
            ub_end(regs,
                   ec == ESR_EC_IABORT_LOWER ? "instruction abort at EL2" : "data abort at EL2",
                   -1);
            return true;
        }
    }
    ub.traps++;
    ub.traps_since++;
    ub.trap_ring[ub.trap_head % UB_TRAPS][0] = esr;
    ub.trap_ring[ub.trap_head % UB_TRAPS][1] = elr;
    ub.trap_head++;
    if (ub.traps_since > UB_STORM) {
        ub_end(regs, "trap storm", -1);
        return true;
    }
    return false; /* nv2 handles it */
}

static void ub_report(bool s2)
{
    u64 base = ub.base;
    smoke_line("ubsmoke %s aura %s map %s: copy at %lx size %lx, tree %p, reloc_off %lx%s\n",
               s2 ? "S2 (stage 2 on)" : "S1 (stage 2 off)", aura_version, TPMG_UB_MAP_NAME, base,
               tpmg.ub_size, tpmg.dt, ub.reloc_off, ub.ok ? "" : " NOT RUN");
    if (!ub.ok) {
        smoke_line("map mismatch: %d site words differ (or no buffer)\nUBSMOKE FAIL\n",
                   ub.mismatches);
        return;
    }
    smoke_line("sites (us:+traps:name, R = relocated):");
    for (u32 i = 0; i < ub.nhits; i++)
        smoke_line(" %u:+%u:%s%s", ub.hit[i].us, ub.hit[i].traps, ub.hit[i].phase ? "R " : "",
                   TPMG_UB_SITES[ub.hit[i].site].name);
    smoke_line("\n");
    if (ub.lost)
        smoke_line("(%u more sites not kept)\n", ub.lost);
    if (ub.sctlr_after_sbp)
        smoke_line("SCTLR_EL1 (hardware) after save_boot_params %lx (I-cache %s)\n",
                   ub.sctlr_after_sbp & ~BIT(63), (ub.sctlr_after_sbp & BIT(12)) ? "on" : "OFF");
    if (ub.relocated) {
        smoke_line("at relocate_code: relocaddr %lx reloc_off %lx sp %lx SCTLR_EL1 %lx\n",
                   ub.at_reloc[0], ub.at_reloc[1], ub.at_reloc[2], ub.at_reloc[3]);
        ub_gd_line("at relocate_code", ub.x18_reloc, ub.gd_reloc);
    }
    ub_gd_line("at the end", ub.x18_end, ub.gd_end);
    for (u32 i = 0; i < ub.nprints; i++)
        smoke_line("print at %s: \"%s\" x1 %lx\n", TPMG_UB_SITES[ub.print[i].site].name,
                   ub.print[i].s, ub.print[i].x1);
    smoke_line("end: %s%s%s after %lu us\n",
               ub.why   ? ub.why
               : sm.end ? sm.end
                        : "?",
               ub.end_site >= 0 ? " at " : "",
               ub.end_site >= 0 ? TPMG_UB_SITES[ub.end_site].name : "", ub_now_us());
    u64 epc = ub.e_elr;
    const char *where = "outside U-Boot";
    u64 off = 0;
    if (epc >= base && epc < base + tpmg.ub_size) {
        where = "copy";
        off = epc - base;
    } else if (ub.relocated && epc >= base + ub.reloc_off &&
               epc < base + ub.reloc_off + tpmg.ub_size) {
        where = "relocated";
        off = epc - base - ub.reloc_off;
    }
    smoke_line("el2: esr %lx elr %lx (%s +%lx, family %s) far %lx ipa %lx spsr %lx x30 %lx\n",
               ub.e_esr, epc, where, off,
               strcmp(where, "outside U-Boot") ? TPMG_UB_FAM_NAMES[tpmg_ub_family(off)] : "-",
               ub.e_far, ub.e_ipa, ub.e_spsr, ub.e_x30);
    smoke_line("el1: esr %lx elr %lx far %lx spsr %lx sctlr %lx tcr %lx ttbr0 %lx mair %lx vbar "
               "%lx\n",
               ub.el1_esr, ub.el1_elr, ub.el1_far, ub.el1_spsr, ub.sctlr1, ub.tcr1, ub.ttbr0,
               ub.mair1, ub.vbar1);
    if (ub.nsamples) {
        smoke_line("samples (pc/hash):");
        for (int i = 0; i < ub.nsamples && i <= UB_SAMPLES; i++)
            smoke_line(" %lx/%lx", ub.spc[i], ub.shash[i] & 0xffffffff);
        smoke_line("\n");
    }
    if (ub.code_pa) {
        smoke_line("code at pa %lx:", ub.code_pa);
        for (int i = 0; i < 32; i++)
            smoke_line(" %08x", ub.code[i]);
        smoke_line("\n");
    }
    smoke_line("traps %lu; newest first (esr@elr):", ub.traps);
    for (u32 i = 0; i < UB_TRAPS && i < ub.trap_head; i++) {
        u32 k = (ub.trap_head - 1 - i) % UB_TRAPS;
        smoke_line(" %lx@%lx", ub.trap_ring[k][0], ub.trap_ring[k][1]);
    }
    smoke_line("\n");
#ifdef TPMG_TRAP_SW
    smoke_line("set/way ops trapped %lu, full flushes %lu\n", tpmg_sw_ops, tpmg_sw_flushes);
#endif
    bool pass = ub.why && !strncmp(ub.why, "reached", 7);
    smoke_line("UBSMOKE %s\n", pass ? "PASS" : "FAIL");
    tpmg_print_text("TPMG-SMOKE: ", sm_text);
}

/* Copy U-Boot into its buffer and turn the map's sites into HVCs; false if it is not the map's. */
#ifdef TPMG_UB_INPLACE
static u8 *ub_pristine;
/* After an in-place run: the payload U-Boot as it was, for the production hand-off. */
static void ub_restore(void)
{
    if (!ub_pristine)
        return;
    memcpy((void *)tpmg.os_entry, ub_pristine, tpmg.ub_size);
    dc_civac_range((void *)tpmg.os_entry, tpmg.ub_size);
    sysop("dsb sy");
    sysop("ic ialluis");
    sysop("dsb sy");
    sysop("isb");
    printf("TPMG-SMOKE: payload U-Boot restored (0x%lx bytes at %p)\n", tpmg.ub_size,
           tpmg.os_entry);
}
#endif

static bool ub_prepare(void)
{
    memset(&ub, 0, sizeof(ub));
    ub.end_site = -1;
#ifdef TPMG_UB_INPLACE
    /*
     * TPMG_UB_INPLACE: the payload U-Boot itself, where kboot put it (as the real guest runs it:
     * same address, same CTXR window), patched in place; a pristine copy in the carve-out puts it
     * back before the hand-off.
     */
    if (!tpmg.payload || !tpmg.payload_size || !tpmg.ub_size || tpmg.payload_size > tpmg.ub_size) {
        ub.mismatches = -1;
        return false;
    }
    tpmg.ub_buf = (u8 *)tpmg.os_entry;
    ub_pristine = memalign(SZ_16K, tpmg.ub_size);
    if (!ub_pristine) {
        ub.mismatches = -1;
        return false;
    }
    memcpy(ub_pristine, tpmg.ub_buf, tpmg.ub_size);
    ub.base = (u64)tpmg.ub_buf;
#else
    if (!tpmg.ub_buf || !tpmg.payload || !tpmg.payload_size || tpmg.payload_size > tpmg.ub_size) {
        ub.mismatches = -1;
        return false;
    }
    ub.base = (u64)tpmg.ub_buf;
    memset(tpmg.ub_buf, 0, tpmg.ub_size);
    memcpy(tpmg.ub_buf, tpmg.os_entry, tpmg.payload_size);
#endif
    ub.mismatches = tpmg_ub_mismatches(tpmg.ub_buf, tpmg.payload_size);
    if (ub.mismatches)
        return false;
    for (int i = 0; i < TPMG_UB_NSITES; i++)
        write32(ub.base + TPMG_UB_SITES[i].off, UB_HVC);
    dc_civac_range(tpmg.ub_buf, tpmg.ub_size);
    sysop("dsb sy");
    sysop("ic ialluis");
    sysop("dsb sy");
    sysop("isb");
    ub.ok = true;
    return true;
}
#endif

/* A synchronous trap from the smoke guest: true if it was the smoke's own. */
static bool smoke_sync(u64 *regs)
{
#ifdef TPMG_SMOKE_UBOOT
    return ub_sync(regs);
#endif
    u64 esr = mrs(ESR_EL2), elr = mrs(ELR_EL2);
    u32 imm = esr & 0xffff, ec = esr >> 26;

    if (ec == 0x16 && imm > 0x100 && imm <= 0x100 + SMOKE_STEPS) {
        int n = imm - 0x100;
        sm.rec[n].done = true;
        sm.rec[n].traps = sm.traps_step;
        memcpy(sm.rec[n].x, regs, sizeof(sm.rec[n].x));
        sm.rec[n].us = (mrs(CNTPCT_EL0) - sm.t0) / (mrs(CNTFRQ_EL0) / 1000000);
        printf("TPMG-SMOKE: step %2d %-28s ok, %u traps, x0 0x%lx x1 0x%lx x2 0x%lx\n", n,
               smoke_names[n], sm.rec[n].traps, regs[0], regs[1], regs[2]);
        sm.step = n + 1;
        sm.traps_step = 0;
        smoke_timer_arm();
        return true;
    }
    if (ec == 0x16 && imm >= 0x1f0 && imm <= 0x1f3) {
        /* Experiment switches: NV|NV2 off/on, aura's identity stage 2 on/off. */
        u64 hcr = mrs(HCR_EL2);
        if (imm == 0x1f0)
            hcr &= ~(HCR_NV | HCR_NV2);
        else if (imm == 0x1f1)
            hcr |= HCR_NV | HCR_NV2;
        else if (imm == 0x1f2 && tpmg.vttbr) {
            msr(VTCR_EL2, tpmg.vtcr);
            msr(VTTBR_EL2, tpmg.vttbr);
            hcr |= HCR_VM;
        } else if (imm == 0x1f3) {
            hcr &= ~HCR_VM;
        }
        msr(HCR_EL2, hcr);
        sysop("isb");
        __asm__ volatile("tlbi vmalls12e1" ::: "memory");
        sysop("dsb nsh");
        sysop("isb");
        return true;
    }
    if (ec == 0x16 && imm == 0x1fe) {
        /* Its own vector: x0-x3 = its ESR, ELR, FAR, SPSR. The last step ends here on purpose. */
        if (smoke_cur(regs) == SMOKE_STEPS && (regs[0] >> 26) == 0x3c)
            sm.rec[SMOKE_STEPS].done = true;
        if (smoke_cur(regs) == SMOKE_STEPS || !regs[28]) {
            sm.end_esr = regs[0];
            sm.end_elr = regs[1];
            sm.end_far = regs[2];
            sm.end_spsr = regs[3];
            smoke_end("the guest's own vector");
        } else {
            smoke_recover(regs, "own vector", regs[0], regs[2], regs[1]);
        }
        return true;
    }
    if (ec == 0x16 && imm == 1) {
        smoke_end("hvc #1");
        return true;
    }
    if (ec == ESR_EC_IABORT_LOWER || ec == ESR_EC_DABORT_LOWER) {
        /* An abort that reached aura (stage 1 of a guest at virtual EL2 should go to its own
         * vector; S1 on J413 saw it here). A data abort on a page the stage 2 maps or hooks (the
         * TIS window) goes on to nv2_handle_sync, which emulates it. */
        u64 ipa = (mrs(HPFAR_EL2) & GENMASK(43, 4)) << 8;
        if (ec == ESR_EC_IABORT_LOWER || !(mrs(HCR_EL2) & HCR_VM) || !hv_pt_walk(ipa)) {
            sm.rec[smoke_cur(regs)].last_esr = esr;
            sm.rec[smoke_cur(regs)].last_elr = elr;
            smoke_recover(
                regs, ec == ESR_EC_IABORT_LOWER ? "instruction abort at EL2" : "data abort at EL2",
                esr, mrs(FAR_EL2), elr);
            return true;
        }
    }
    sm.traps_step++;
    sm.rec[smoke_cur(regs)].last_esr = esr;
    sm.rec[smoke_cur(regs)].last_elr = elr;
    if (sm.traps_step > SMOKE_STORM) {
        smoke_recover(regs, "trap storm", esr, mrs(FAR_EL2), elr);
        return true;
    }
    return false;
}

__attribute__((unused)) static void smoke_report(bool s2)
{
    bool pass = true;

    smoke_line("smoke %s aura %s\n", s2 ? "S2 (stage 2 on)" : "S1 (stage 2 off)", aura_version);
    for (int n = 1; n <= SMOKE_STEPS; n++) {
        if (sm.rec[n].done)
            smoke_line("%2d %s: ok %luus traps %u x0 %lx x1 %lx x2 %lx last %lx@%lx\n", n,
                       smoke_names[n], sm.rec[n].us, sm.rec[n].traps, sm.rec[n].x[0],
                       sm.rec[n].x[1], sm.rec[n].x[2], sm.rec[n].last_esr, sm.rec[n].last_elr);
        else if (sm.rec[n].fault)
            smoke_line("%2d %s: FAULT %s esr %lx far %lx elr %lx\n", n, smoke_names[n],
                       sm.rec[n].fault, sm.rec[n].f_esr, sm.rec[n].f_far, sm.rec[n].f_elr);
        if (sm.rec[n].fault && sm.rec[n].hcr)
            smoke_line(
                "   tcr %lx ttbr0 %lx sctlr %lx hcr %lx vtcr %lx tcr_el2 %lx; AT %lx nv-off %lx "
                "vm-on %lx\n",
                sm.rec[n].tcr, sm.rec[n].ttbr0, sm.rec[n].sctlr, sm.rec[n].hcr, sm.rec[n].vtcr,
                sm.rec[n].tcr2, sm.rec[n].par, sm.rec[n].par_nonv, sm.rec[n].par_vm);
        else
            smoke_line("%2d %s: not reached/skipped (last esr %lx elr %lx)\n", n, smoke_names[n],
                       sm.rec[n].last_esr, sm.rec[n].last_elr);
        if (!sm.rec[n].done && !SMOKE_DIAG(n) && n != SMOKE_STEPS)
            pass = false;
    }
    pass =
        pass && sm.end && !strcmp(sm.end, "the guest's own vector") && (sm.end_esr >> 26) == 0x3c;
    smoke_line("end: %s; esr %lx elr %lx far %lx spsr %lx; unhandled esr %lx elr %lx\n",
               sm.end ? sm.end : "?", sm.end_esr, sm.end_elr, sm.end_far, sm.end_spsr, sm.unh_esr,
               sm.unh_elr);
    smoke_line("SMOKE %s\n", pass ? "PASS" : "FAIL");
    printf("TPMG-SMOKE: %s", sm_text);
}

static void tpmg_smoke_run(bool s2)
{
    /* What the guest entry changes at EL2, put back afterwards for the production hand-off. */
    u64 hcr = mrs(HCR_EL2), cptr = mrs(SYS_CPTR_EL2), cnthctl = mrs(CNTHCTL_EL2),
        cntvoff = mrs(CNTVOFF_EL2), mdcr = mrs(MDCR_EL2), hacr = mrs(HACR_EL2),
        hstr = mrs(HSTR_EL2), vpidr = mrs(VPIDR_EL2), vmpidr = mrs(VMPIDR_EL2),
        hfgr = mrs(SYS_HFGRTR_EL2), hfgw = mrs(SYS_HFGWTR_EL2), hfgi = mrs(SYS_HFGITR_EL2),
        hdfgr = mrs(SYS_HDFGRTR_EL2), hdfgw = mrs(SYS_HDFGWTR_EL2), vttbr = mrs(VTTBR_EL2),
        vtcr = mrs(VTCR_EL2), vbar = mrs(VBAR_EL2), sctlr12 = mrs(SYS_SCTLR_EL12),
        cpacr12 = mrs(SYS_CPACR_EL12), vbar12 = mrs(SYS_VBAR_EL12);
    static u64 ctx[24] ALIGNED(64);
    int path[8];
    u64 mmio = 0;

    memset(&sm, 0, sizeof(sm));
    sm_len = 0;
#ifdef TPMG_SMOKE_UBOOT
    if (!ub_prepare()) {
        ub_report(s2);
        return;
    }
    sm.buf = tpmg.ub_buf;
#else
    sm.buf = tpmg.smoke_buf;
#endif
    if (!sm.buf) {
        smoke_line("smoke: no guest buffer\nSMOKE FAIL\n");
        return;
    }
    if (adt_path_offset_trace(adt, "/arm-io/aic", path) >= 0 &&
        adt_get_reg(adt, path, "reg", 0, &mmio, NULL) >= 0)
        mmio += 4;                        /* AIC_INFO: a read with no side effect */
    u8 *pages = memalign(SZ_16K, SZ_16K); /* VNCR + AVNCR, aura's (carve-out) */
    if (!pages || !mmio) {
        smoke_line("smoke: no NV pages or no AIC\nSMOKE FAIL\n");
        return;
    }
    memset(pages, 0, SZ_16K);
    ((u64 *)pages)[0x78 / 8] = HCR_RW | HCR_E2H; /* its HCR_EL2 view, as at the guest entry */

#ifndef TPMG_SMOKE_UBOOT
    memset(sm.buf, 0, SMOKE_BUF);
    memcpy(sm.buf, tpmg_smoke_stub_start, tpmg_smoke_stub_end - tpmg_smoke_stub_start);
    ((u64 *)(sm.buf + 0x7f00))[0] = mmio;
    ((u64 *)(sm.buf + 0x7f00))[1] = s2 ? (tpmg.tis_base ? tpmg.tis_base : TPM_GUEST_TIS_BASE) : 0;
    dc_civac_range(sm.buf, SMOKE_BUF);
    sysop("dsb sy");
    sysop("ic ialluis");
    sysop("dsb sy");
    sysop("isb");
#endif

    nv2_tpmg_el2_setup();
#ifdef TPMG_SMOKE_UBOOT
    /* As nv2_enter_os enters the real guest (IRQs stay the guest's), plus FMO for the step timer.
     */
    u64 ghcr = (mrs(HCR_EL2) & ~(HCR_TGE | HCR_NV1 | HCR_TTLB)) | HCR_NV | HCR_NV2 | HCR_AT |
               HCR_TID3 | HCR_TSC | HCR_FMO | TPMG_HCR_FIXED;
#else
    u64 ghcr = (mrs(HCR_EL2) & ~(HCR_TGE | HCR_NV1 | HCR_TTLB)) | HCR_NV | HCR_NV2 | HCR_AT |
               HCR_TID3 | HCR_TSC | HCR_IMO | HCR_FMO;
#endif
    if (s2) {
        msr(VTCR_EL2, tpmg.vtcr);
        msr(VTTBR_EL2, tpmg.vttbr);
        ghcr |= HCR_VM;
    }
    msr(SYS_SCTLR_EL12, TPMG_SCTLR_EL1_MMU_OFF);
    msr(VBAR_EL2, tpmg_vectors);
    sysop("isb");
    __asm__ volatile("tlbi vmalls12e1" ::: "memory");
    sysop("dsb nsh");

    memset(ctx, 0, sizeof(ctx));
#ifdef TPMG_SMOKE_UBOOT
    /* Entered as nv2_enter_os enters U-Boot: x0 = the tree, its vector base 0, MMU off. */
    msr(SYS_VBAR_EL12, 0);
    sysop("isb");
    ctx[0] = (u64)sm.buf;                /* entry: the image start */
    ctx[1] = (u64)sm.buf + tpmg.ub_size; /* SP_EL1 (U-Boot sets its own) */
#else
    ctx[0] = (u64)sm.buf + (tpmg_smoke_stub_entry - tpmg_smoke_stub_start); /* entry */
    ctx[1] = (u64)sm.buf + SMOKE_BUF;                                       /* SP_EL1 */
#endif
    ctx[2] = (u64)pages;         /* VNCR */
    ctx[3] = (u64)pages + SZ_4K; /* AVNCR */
    ctx[4] = ghcr;               /* HCR set */
    ctx[5] = ~0UL;               /* HCR clear */
#ifdef TPMG_SMOKE_UBOOT
    ctx[6] = (u64)tpmg.dt; /* x0 */
    ctx[7] = 0;            /* VBAR_EL1: left at 0 (set above) */
#else
    ctx[6] = (u64)sm.buf; /* x0 */
    ctx[7] = (u64)sm.buf; /* VBAR_EL1 */
#endif
    ctx[14] = CNTHCTL_EL1PCTEN | CNTHCTL_EL1PTEN;
    ctx[15] = BIT(18) | BIT(28) | BIT(42); /* HFGITR: TLBI VMALLE1{,IS,OS} */
    ctx[16] = 3;
    nv2_probe_arm(ctx[2], ctx[3], ghcr);

    printf("TPMG-SMOKE: %s: guest at %p, entry 0x%lx, HCR 0x%lx\n", s2 ? "S2" : "S1", sm.buf,
           ctx[0], ghcr);
    if (cpu_features && cpu_features->apple_sysregs_unlocked) {
        u64 l2s = mrs(SYS_IMP_APL_L2C_ERR_STS);
        printf("TPMG-SMOKE: pre-entry ISR 0x%lx L2C_ERR_STS 0x%lx ADR 0x%lx INF 0x%lx\n",
               mrs(sys_reg(3, 0, 12, 1, 0)), l2s, mrs(SYS_IMP_APL_L2C_ERR_ADR),
               mrs(SYS_IMP_APL_L2C_ERR_INF));
        if (l2s)
            msr(SYS_IMP_APL_L2C_ERR_STS, l2s);
    }
    dcsw_op_all(DCSW_OP_DCCISW); /* the guest's MMU is off: what aura wrote must be in DRAM */
    sm.step = 1;
    sm.t0 = mrs(CNTPCT_EL0);
    sm.active = true;
#ifdef TPMG_SMOKE_UBOOT
    ub_timer_arm(TPMG_UB_STEP_MS);
#else
    smoke_timer_arm();
#endif
    nv2_probe_call(ctx); /* back here through smoke_end */
    sm.active = false;
    msr(CNTP_CTL_EL0, 0);
    nv2_probe_disarm();
    nv2_active = false;

    msr(VBAR_EL2, vbar);
    msr(SYS_SCTLR_EL12, sctlr12);
    msr(SYS_CPACR_EL12, cpacr12);
    msr(SYS_VBAR_EL12, vbar12);
    msr(SYS_TTBR0_EL12, 0);
    msr(VTTBR_EL2, vttbr);
    msr(VTCR_EL2, vtcr);
    msr(HCR_EL2, hcr);
    msr(SYS_CPTR_EL2, cptr);
    msr(CNTHCTL_EL2, cnthctl);
    msr(CNTVOFF_EL2, cntvoff);
    msr(MDCR_EL2, mdcr);
    msr(HACR_EL2, hacr);
    msr(HSTR_EL2, hstr);
    msr(VPIDR_EL2, vpidr);
    msr(VMPIDR_EL2, vmpidr);
    msr(SYS_HFGRTR_EL2, hfgr);
    msr(SYS_HFGWTR_EL2, hfgw);
    msr(SYS_HFGITR_EL2, hfgi);
    msr(SYS_HDFGRTR_EL2, hdfgr);
    msr(SYS_HDFGWTR_EL2, hdfgw);
    sysop("isb");
    __asm__ volatile("tlbi vmalls12e1" ::: "memory");
    sysop("dsb nsh");
    sysop("isb");
#ifdef TPMG_SMOKE_UBOOT
    ub_report(s2);
#ifdef TPMG_UB_INPLACE
    ub_restore();
#endif
#else
    smoke_report(s2);
#endif
}
#endif

/* ---- allocation ----
 * Once the guest owns the RAM aura's heap lies in, nothing aura uses may live there: the guest
 * could rewrite a stage-2 table or a function pointer. From the switch on, every allocation comes
 * from the carve-out, a bump allocator that never frees; frees of earlier heap blocks are dropped
 * (dlmalloc would write its metadata into the guest's memory).
 */
void *__real_malloc(size_t size);
void *__real_calloc(size_t n, size_t size);
void *__real_memalign(size_t align, size_t size);
void *__real_realloc(void *p, size_t size);
void __real_free(void *p);
int __real_posix_memalign(void **out, size_t align, size_t size);

static bool tpmg_in_carve(u64 a)
{
    return tpmg.carve_base && a >= tpmg.carve_base && a < tpmg.carve_base + TPMG_CARVE_SIZE;
}

static void *tpmg_alloc(size_t size, size_t align)
{
    if (align < 16)
        align = 16;
    u64 p = ALIGN_UP(tpmg.carve_pos, align);
    if (!size || p + size > tpmg.carve_end || p + size < p) {
        printf("TPMG: carve-out exhausted (0x%lx bytes, align 0x%lx)\n", size, align);
        return NULL;
    }
    tpmg.carve_pos = p + size;
    return (void *)p;
}

void *__wrap_malloc(size_t size)
{
    return tpmg.arena ? tpmg_alloc(size, 16) : __real_malloc(size);
}

void *__wrap_memalign(size_t align, size_t size)
{
    return tpmg.arena ? tpmg_alloc(size, align) : __real_memalign(align, size);
}

void *__wrap_calloc(size_t n, size_t size)
{
    if (!tpmg.arena)
        return __real_calloc(n, size);
    if (size && n > ~(size_t)0 / size)
        return NULL;
    void *p = tpmg_alloc(n * size, 16);
    if (p)
        memset(p, 0, n * size);
    return p;
}

int __wrap_posix_memalign(void **out, size_t align, size_t size)
{
    if (!tpmg.arena)
        return __real_posix_memalign(out, align, size);
    *out = tpmg_alloc(size, align);
    return *out ? 0 : -1;
}

void *__wrap_realloc(void *p, size_t size)
{
    if (!tpmg.arena)
        return __real_realloc(p, size);
    if (p && !tpmg_in_carve((u64)p)) {
        printf("TPMG: realloc of a pre-hand-off block %p refused\n", p);
        return NULL;
    }
    void *n = tpmg_alloc(size, 16);
    if (n && p) {
        u64 room = tpmg.carve_base + TPMG_CARVE_SIZE - (u64)p;
        memcpy(n, p, size < room ? size : room);
    }
    return n;
}

void *__real_realloc_in_place(void *p, size_t size);
void *__wrap_realloc_in_place(void *p, size_t size)
{
    /* NULL: the caller (Rust's allocator) then allocates and copies. */
    return tpmg.arena ? NULL : __real_realloc_in_place(p, size);
}

void __wrap_free(void *p)
{
    if (!tpmg.arena)
        __real_free(p);
}

/* ---- console ----
 * After the hand-off the UART, the framebuffer and every heap-held iodev are the guest's. aura's
 * own lines go only into its log ring (kboot.c's aura_stage2.log, which Linux reads as an MTD).
 */
void __real_iodev_console_write(const void *buf, size_t length);

/* TPMG's own lines, kept for the crumbs and (DRYRUN) for the device tree */
static char tpmg_cap[6144];
static u32 tpmg_cap_len;
static bool tpmg_capture;

static void tpmg_console_note(const char *buf, size_t length)
{
    /* debug_printf puts "[  s.uuuuuu] " before each line: skip it */
    const char *line = buf;
    for (size_t i = 0; i + 1 < length && i < 24; i++)
        if (buf[i] == ']' && buf[i + 1] == ' ') {
            line = buf + i + 2;
            break;
        }
    if ((size_t)(line - buf) + 5 <= length && !memcmp(line, "TPMG", 4)) {
        if (tpmg_cr) {
            size_t n = min(length, sizeof(tpmg_cr->msg) - 1);
            memcpy(tpmg_cr->msg, buf, n);
            tpmg_cr->msg[n] = 0;
            tpmg_crumb_flush();
        }
        if (tpmg_capture) {
            size_t n = min(length, sizeof(tpmg_cap) - 1 - tpmg_cap_len);
            memcpy(tpmg_cap + tpmg_cap_len, buf, n);
            tpmg_cap_len += n;
        }
    }
}

#ifdef TPMG_DC_CONSOLE
/*
 * The KIS console of TPMG_DC_CONSOLE builds: its own DockChannel channel (TPMG_KIS_CH, 0 by
 * default: on the J413 the channel Linux uses for ttyDC0, which row K0 proved end to end through
 * kisd, and which nothing writes before Linux). Not aura's usual channel 1: Stage 1 fills that FIFO
 * before any DebugUSB host can attach (DebugUSB comes up about 7 s after a reset, Stage 1 has
 * written 2048 bytes by about 4 s), and rows K1b and ub9-s2-kis saw channel 1 deliver that one
 * FIFO-full and then nothing for the rest of the boot. This writer never overfills the FIFO: it
 * writes only as many bytes as the channel reports free, rechecks before every chunk (no latch),
 * drops what does not fit while no host is known, and waits at most 50 ms for room once a host
 * has drained it.
 */
#ifndef TPMG_KIS_CH
#define TPMG_KIS_CH 0
#endif
#define KIS_CFG_TX_THRESH 0x0
#define KIS_CFG_RX_THRESH 0x4
#define KIS_DATA          0x4000
#define KIS_DATA_TX8      0x4004
#define KIS_DATA_TX_FREE  0x4014
#define KIS_DATA_RX8      0x401c
#define KIS_DATA_RX_COUNT 0x402c
#ifndef TPMG_KIS_HOLD_S
#define TPMG_KIS_HOLD_S 30
#endif
#define KIS_FIFO 0x800
static u64 kis_base;
static u32 kis_free_mask = 0xfff; /* the ADT's dock-wstat-mask when it has one */
static bool kis_host;
static u64 kis_last_flush;

/* Free bytes in the channel's TX FIFO: the count bits only, never more than the FIFO. */
static u32 kis_free(void)
{
    return min(read32(kis_base + KIS_DATA_TX_FREE) & kis_free_mask, (u32)KIS_FIFO);
}
static u64 kis_sent, kis_dropped;

static void tpmg_kis_write(const void *buf, size_t n)
{
    const u8 *b = buf;
    u64 deadline = 0;

    if (!kis_base)
        return;
    while (n) {
        u32 room = kis_free();
        if (!room) {
            u64 now = mrs(CNTPCT_EL0);
            if (!kis_host)
                break;
            if (!deadline)
                deadline = now + mrs(CNTFRQ_EL0) / 20;
            else if ((s64)(now - deadline) >= 0)
                break;
            continue;
        }
        deadline = 0;
        u32 k = min((u64)room, (u64)n);
        for (u32 i = 0; i < k; i++)
            write32(kis_base + KIS_DATA_TX8, b[i]);
        b += k;
        n -= k;
        kis_sent += k;
    }
    kis_dropped += n;
}

/*
 * The KIS host (DebugUSB PPM) takes a channel's data when its FIFO fills: rows K1b/ub10 saw a
 * 150-byte marker sit for 60 s and data arrive only in FIFO-full bursts. To get the tail of the
 * output out, fill the FIFO with NUL bytes (strip them on the host: tr -d '\000'), then, with a
 * host, wait up to 200 ms for it to drain.
 */
static void tpmg_kis_flush(void)
{
    if (!kis_base)
        return;
    u32 room = kis_free();
    if (room == KIS_FIFO)
        return;
    while (room) {
        for (u32 i = 0; i < room; i++)
            write32(kis_base + KIS_DATA_TX8, 0);
        room = kis_free();
    }
    kis_last_flush = mrs(CNTPCT_EL0);
    if (!kis_host)
        return;
    u64 end = kis_last_flush + mrs(CNTFRQ_EL0) / 5;
    while (kis_free() != KIS_FIFO && (s64)(mrs(CNTPCT_EL0) - end) < 0)
        ;
}

/* Console text: written, then flushed when the last flush is more than 300 ms old. */
static void tpmg_kis_console(const void *buf, size_t n)
{
    tpmg_kis_write(buf, n);
    if (kis_host && mrs(CNTPCT_EL0) - kis_last_flush > mrs(CNTFRQ_EL0) * 3 / 10)
        tpmg_kis_flush();
}

static void tpmg_kis_puts(const char *s)
{
    tpmg_kis_write(s, strlen(s));
}

/* A printf line, then a flush now: for the points a hang may follow. */
#define kis_mark(...)                                                                              \
    do {                                                                                           \
        printf(__VA_ARGS__);                                                                       \
        tpmg_kis_flush();                                                                          \
    } while (0)

/* aura's log ring (kboot.c): replayed onto the KIS console once a host is there. */
extern struct {
    void *buffer;
    size_t wp;
} logbuf;
#define KIS_LOGBUF_SIZE SZ_16K

/*
 * At the monitor entry, before any TPMG output: set the channel up as Linux does (TX threshold the
 * FIFO size, RX threshold 1), write a marker, and hold the boot up to 60 s until a host drains it.
 * Then replay aura's log ring (this boot's Stage 2 log so far) and go on; the run that follows
 * is on the console from its first line.
 */
static void tpmg_wait_kis_host(void)
{
    int path[8];
    u64 reg0;
    char line[160];

    if (adt_path_offset_trace(adt, "/arm-io/dockchannel-uart", path) < 0 ||
        adt_get_reg(adt, path, "reg", 0, &reg0, NULL) < 0)
        return;
    kis_base = reg0 + TPMG_KIS_CH * 0x10000UL;
    u32 wmask = 0;
    int node = adt_path_offset(adt, "/arm-io/dockchannel-uart");
    if (node >= 0 && ADT_GETPROP(adt, node, "dock-wstat-mask", &wmask) >= 0 && wmask)
        kis_free_mask = wmask;
    write32(kis_base + KIS_CFG_RX_THRESH, 1);
    write32(kis_base + KIS_CFG_TX_THRESH, KIS_FIFO);
    u32 raw0 = read32(kis_base + KIS_DATA_TX_FREE), free0 = kis_free();
    snprintf(
        line, sizeof(line),
        "\r\nTPMG-KIS: aura %s on DockChannel channel %d (0x%lx, tx free 0x%x raw 0x%x mask 0x%x): "
        "holding %d s for the host (a byte from it ends the hold)\r\n",
        aura_version, TPMG_KIS_CH, kis_base + KIS_DATA, free0, raw0, kis_free_mask,
        TPMG_KIS_HOLD_S);
    tpmg_kis_puts(line);
    /*
     * A FIFO that drains does not prove a reader: row a1v11 saw channel 0 drain with kisd not yet
     * attached (the DebugUSB block keeps pushing from an earlier session), and the replay went
     * nowhere. So hold a fixed time (TPMG_KIS_HOLD_S, long enough for the VDM reboot + arm loop +
     * kisd open: DebugUSB is up about 7 s after the reset, this point is about 6 s into Stage 2),
     * ended early by a byte from the host (kisrow-eacsep.sh types one into the pty every second).
     */
    tpmg_kis_flush();
    u64 t0 = mrs(CNTPCT_EL0), f = mrs(CNTFRQ_EL0);
    bool typed = false;
    while (mrs(CNTPCT_EL0) - t0 < TPMG_KIS_HOLD_S * f) {
        if (read32(kis_base + KIS_DATA_RX_COUNT)) {
            while (read32(kis_base + KIS_DATA_RX_COUNT))
                read32(kis_base + KIS_DATA_RX8);
            typed = true;
            break;
        }
    }
    kis_host = true; /* from here on: wait up to 50 ms for room, flush periodically */
    u64 ms = (mrs(CNTPCT_EL0) - t0) / (f / 1000);
    printf("TPMG-KIS: channel %d at 0x%lx: tx free 0x%x (raw 0x%x, mask 0x%x) at start; hold ended "
           "after %lu ms (%s)\n",
           TPMG_KIS_CH, kis_base + KIS_DATA, free0, raw0, kis_free_mask, ms,
           typed ? "a byte from the host" : "time");
    /* This boot's Stage 2 log so far, oldest first. */
    tpmg_kis_puts("---- aura_stage2.log ring (this boot, oldest first) ----\r\n");
    if (logbuf.buffer) {
        const char *r = logbuf.buffer;
        size_t wp = logbuf.wp % KIS_LOGBUF_SIZE;
        for (size_t i = 0; i < KIS_LOGBUF_SIZE; i++) {
            char c = r[(wp + i) % KIS_LOGBUF_SIZE];
            if (c)
                tpmg_kis_write(&c, 1);
        }
    }
    tpmg_kis_puts("\r\n---- end of ring; live from here ----\r\n");
    tpmg_kis_flush();
}

/* The DockChannel UART node of a tree (the channel the KIS console uses), as a path, or NULL. */
static const char *tpmg_kis_node_path(void *dt, char *buf, int len)
{
    int node = fdt_node_offset_by_compatible(dt, -1, "apple,dockchannel-uart");
    if (node < 0 || fdt_get_path(dt, node, buf, len))
        return NULL;
    return buf;
}

/*
 * KIS builds: point a tree's /chosen/stdout-path at the DockChannel UART, so U-Boot (after its
 * relocation) and Linux print on the KIS console channel as well.
 */
static void tpmg_kis_stdout(void *dt, const char *which)
{
    char path[128];
    int chosen = fdt_path_offset(dt, "/chosen");
    if (!kis_host || chosen < 0 || !tpmg_kis_node_path(dt, path, sizeof(path)))
        return;
    int ret = fdt_setprop_string(dt, chosen, "stdout-path", path);
    printf("TPMG-KIS: %s tree: stdout-path = %s (%s)\n", which, path, ret ? "FAILED" : "set");
}
#endif

#ifdef TPMG_DC_CONSOLE
#define HANDOFF_MARK(...) kis_mark(__VA_ARGS__)
#else
#define HANDOFF_MARK(...) printf(__VA_ARGS__)
#endif

void __wrap_iodev_console_write(const void *buf, size_t length)
{
    tpmg_console_note(buf, length);
    if (!tpmg_live && !tpmg_ring_only) {
        __real_iodev_console_write(buf, length);
#ifdef TPMG_DC_CONSOLE
        if (kis_base) {
            /* No lock with the MMU off (the hand-off): exclusives need cacheable memory. */
            bool lock = mmu_active();
            if (lock)
                spin_lock(&tpmg_con_lock);
            tpmg_kis_console(buf, length);
            if (lock)
                spin_unlock(&tpmg_con_lock);
        }
#endif
        return;
    }
    /*
     * No lock with the MMU off: spin_lock() uses load/store exclusives, which need cacheable
     * memory (iodev_console_write() skips its lock then for the same reason). A TPMG_SAMPLE stop
     * prints with tpmg_ring_only set through __real_mmu_shutdown(), whose second line comes after
     * the MMU is off: with the lock that line hung the boot core, so the production hand-off
     * after every sampled stop died (rows T0v8/T4v8).
     */
    bool lock = mmu_active();
    if (lock)
        spin_lock(&tpmg_con_lock);
    iodev_log_ops.write(NULL, buf, length);
#ifdef TPMG_DC_CONSOLE
    tpmg_kis_console(buf, length); /* the KIS console (above) */
#endif
    if (lock)
        spin_unlock(&tpmg_con_lock);
}

/* ---- deep sleep: not with a monitor (P1) ---- */
bool __wrap_smp_resets_return_here(void)
{
    /* The S2R mailbox would send a waking core back to the OS at EL2. */
    return false;
}

const char *__wrap_smp_s2r_why(void)
{
    return "aura TPM monitor resident (TPM_GUEST P1): no S2R yet";
}

/* ---- the hand-off ---- */
/*
 * The TPM's entropy root. aura must not talk to the SEP mailbox on M2 and later (kboot.c: it breaks
 * iBoot's warm registration and with it Touch ID), so take the last 32 bytes of iBoot's own random
 * seed (ADT /chosen/random-seed, from the SEP's TRNG) and clear them there before kboot hands the
 * rest to the OS as rng-seed: neither the guest's tree nor the ADT it can read keeps them. Mixed
 * with the counter. P1 only: iBoot's seed is the best secret aura has before it owns the SEP; P2
 * takes entropy from the SEP through the monitor's own channel.
 */
static void tpmg_take_seed(void)
{
    int node = adt_path_offset(adt, "/chosen");
    u32 len = 0;
    u8 *seed = node >= 0 ? (u8 *)adt_getprop(adt, node, "random-seed", &len) : NULL;
    struct {
        u8 bytes[32];
        u64 cntpct;
    } in;

    if (!seed || len < 96) {
        printf("TPMG: no usable /chosen/random-seed in the ADT (%u bytes): TPM not seeded\n", len);
        return;
    }
    memcpy(in.bytes, seed + len - 32, 32);
    memset(seed + len - 32, 0, 32);
    in.cntpct = mrs(CNTPCT_EL0);
    aura_sha256(&in, sizeof(in), tpmg.seed);
    memset(&in, 0, sizeof(in));
    tpmg.seeded = true;
    printf("TPMG: TPM seed from the last 32 of %u bytes of the ADT random-seed (cleared there)\n",
           len);
}

int __real_kboot_prepare_dt(void *fdt);
int __wrap_kboot_prepare_dt(void *fdt)
{
    /* Before /memory is written: the carve-out is never the guest's RAM. */
    if (!tpmg.carve_base) {
        tpmg.carve_base = top_of_memory_alloc(TPMG_CARVE_SIZE);
        tpmg.carve_pos = tpmg.carve_base;
        tpmg.carve_end = tpmg.carve_base + TPMG_CARVE_SIZE;
        printf("TPMG: carve-out [0x%lx, 0x%lx)\n", tpmg.carve_base,
               tpmg.carve_base + TPMG_CARVE_SIZE);
        tpmg_crumb_init();
    }
    tpmg_crumb(CP_PREPARE_DT);
    if (!tpmg.seeded)
        tpmg_take_seed();
    return __real_kboot_prepare_dt(fdt);
}

/* payload.c measures the kernel payload with its true size (a decompressed one's exact length):
 * keep both for PCR0. */
void __real_secboot_measure(const char *component, const void *data, size_t size,
                            enum secboot_verdict verdict);
void __wrap_secboot_measure(const char *component, const void *data, size_t size,
                            enum secboot_verdict verdict)
{
    if (!strcmp(component, "kernel")) {
        tpmg.payload = data;
        tpmg.payload_size = size;
    }
    __real_secboot_measure(component, data, size, verdict);
}

static u64 tpmg_boot_entry(u64 a0, u64 a1, u64 a2, u64 a3, u64 a4);

/* A lab guest may fall back to direct boot. The enforcing secure profile
 * requires a resident TPM and a complete measured hand-off. */
#if defined(SECBOOT_ENFORCE) && defined(SECBOOT_SECURE_FLAVOUR)
#define TPMG_REQUIRED 1
#else
#define TPMG_REQUIRED 0
#endif

int __real_kboot_boot(void *kernel);
int __wrap_kboot_boot(void *kernel)
{
    int ret = __real_kboot_boot(kernel);
    if (ret || !next_stage.entry)
        return ret;
    if (!tpmg.carve_base || !in_el2() ||
        FIELD_GET(ID_AA64MMFR2_NV, mrs(SYS_ID_AA64MMFR2_EL1)) < 2) {
        if (TPMG_REQUIRED) {
            next_stage.entry = NULL;
            printf("TPMG: secure guest requires a carve-out, EL2 and FEAT_NV2\n");
            return -1;
        }
        printf("TPMG: no carve-out, not at EL2 or no FEAT_NV2: booting without the monitor\n");
        return ret;
    }
    tpmg.os_entry = next_stage.entry;
    tpmg.os_dt = (void *)next_stage.args[0];
    next_stage.entry = tpmg_boot_entry;
    tpmg.handoff = true;
    tpmg_crumb(CP_KBOOT_BOOT);
    printf("TPMG: the next stage at %p runs under the monitor\n", tpmg.os_entry);
    return 0;
}

void __real_mmu_shutdown(void);
void __wrap_mmu_shutdown(void)
{
    if (!tpmg.handoff) {
        __real_mmu_shutdown();
        return;
    }
    /* NV2 redirects through the EL2 regime: aura's MMU stays on, and the secondaries turn theirs
     * on from these tables. */
    printf("TPMG: keeping the EL2 MMU on; cleaning caches\n");
    mmu_publish_secondary();
    dcsw_op_all(DCSW_OP_DCCISW);
}

/* A reset of the boot core while the guest runs: the guest asked for (or caused) a reset that
 * did not go through PSCI. Re-running aura_main would restart the TPM with the guest's state
 * around it; reset the whole SoC instead (D3 2.2's TPM reset rule). */
void __real_aura_main(void);
void __wrap_aura_main(void)
{
    if (tpmg_live) {
        printf("TPMG: boot core reset under the guest; resetting the SoC\n");
        reboot();
    }
    __real_aura_main();
}

static void tpmg_cpu_park(int cpu) __attribute__((noreturn));

/* A secondary reset under the guest (power-down, or a stray CPU start) parks here, off. */
void __real_smp_secondary_entry(void);
void __wrap_smp_secondary_entry(void)
{
    if (!tpmg_live) {
        __real_smp_secondary_entry();
        return;
    }
    int cpu = smp_index_for_mpidr(mrs(MPIDR_EL1));
    if (cpu < 0)
        while (1)
            sysop("wfe");
    msr(TPIDR_EL2, cpu);
    mmu_init_secondary_local();
    printf("TPMG: cpu%d came back through reset; parked off\n", cpu);
    tpmg_cpu_park(cpu);
}

/* ---- the device tree the guest gets ---- */
static int tpmg_dt_reserve(void *dt, const char *name, u64 base, u64 size, u32 *phandle)
{
    int resv = fdt_path_offset(dt, "/reserved-memory");
    if (resv < 0)
        return resv;
    int node = fdt_add_subnode(dt, resv, name);
    if (node < 0)
        return node;
    fdt64_t reg[2] = {cpu_to_fdt64(base), cpu_to_fdt64(size)};
    int ret = fdt_setprop(dt, node, "reg", reg, sizeof(reg));
    if (!ret)
        ret = fdt_setprop_empty(dt, node, "no-map");
    if (!ret && phandle) {
        ret = fdt_generate_phandle(dt, phandle);
        if (!ret)
            ret = fdt_setprop_u32(dt, node, "phandle", *phandle);
    }
    return ret;
}

static int tpmg_dt_psci(void *dt)
{
    int node = fdt_path_offset(dt, "/psci");
    if (node < 0)
        node = fdt_add_subnode(dt, 0, "psci");
    if (node < 0)
        return node;
    int ret = fdt_setprop_string(dt, node, "compatible", "arm,psci-1.0");
    if (!ret)
        ret = fdt_appendprop_string(dt, node, "compatible", "arm,psci-0.2");
    if (!ret)
        ret = fdt_setprop_string(dt, node, "method", "smc");
    if (!ret)
        ret = fdt_setprop_string(dt, node, "status", "okay");
    if (ret)
        return ret;

    /* Every CPU, the boot one included (cpuidle-psci wants them all), enters by PSCI. */
    int cpus = fdt_path_offset(dt, "/cpus");
    if (cpus < 0)
        return cpus;
    int cpu;
    fdt_for_each_subnode(cpu, dt, cpus)
    {
        const char *type = fdt_getprop(dt, cpu, "device_type", NULL);
        if (!type || strcmp(type, "cpu"))
            continue;
        fdt_delprop(dt, cpu, "cpu-release-addr");
        ret = fdt_setprop_string(dt, cpu, "enable-method", "psci");
        if (ret)
            return ret;
    }
    return 0;
}

__attribute__((unused)) static int tpmg_dt_tpm(void *dt, u64 log, u32 log_phandle)
{
    u64 tis = tpmg.tis_base ? tpmg.tis_base : TPM_GUEST_TIS_BASE;
    char name[32];
    snprintf(name, sizeof(name), "tpm@%lx", tis);
    int node = fdt_add_subnode(dt, 0, name);
    if (node < 0)
        return node;
    fdt64_t reg[2] = {cpu_to_fdt64(tis), cpu_to_fdt64(TPMG_TIS_SIZE)};
    int ret = fdt_setprop_string(dt, node, "compatible", "tcg,tpm-tis-mmio");
    if (!ret)
        ret = fdt_setprop(dt, node, "reg", reg, sizeof(reg));
    /* Linux reads the log through memory-region (devm_memremap: no-map is fine). U-Boot's
     * tcg2_platform_get_log() takes tpm_event_log_addr/_size first, then memory-region. */
    if (!ret)
        ret = fdt_setprop_u32(dt, node, "memory-region", log_phandle);
    if (!ret)
        ret = fdt_setprop_u64(dt, node, "tpm_event_log_addr", log);
    if (!ret)
        ret = fdt_setprop_u32(dt, node, "tpm_event_log_size", TPMG_LOG_SIZE);
    if (!ret)
        ret = fdt_setprop_string(dt, node, "status", "okay");
    return ret;
}

__attribute__((unused)) static int tpmg_dt_attest(void *dt, u32 bounce_phandle)
{
    int node = fdt_add_subnode(dt, 0, "aurora-attest");
    if (node < 0)
        return node;
    int ret = fdt_setprop_string(dt, node, "compatible", "aurora,monitor-attest-v1");
    if (!ret)
        ret = fdt_setprop_u32(dt, node, "memory-region", bounce_phandle);
    if (!ret)
        ret = fdt_setprop_string(dt, node, "status", "okay");
    return ret;
}

static void *tpmg_prepare_dt(void *src)
{
    int size = fdt_totalsize(src) + SZ_16K * 4;
    void *dt = memalign(SZ_16K, size);
    u32 log_phandle, attest_phandle;
    char name[48];

    if (!dt || fdt_open_into(src, dt, size))
        return NULL;
    tpmg.log = memalign(SZ_16K, TPMG_LOG_SIZE);
    if (!tpmg.log)
        return NULL;
    memset(tpmg.log, 0, TPMG_LOG_SIZE);
    tpmg.attest_bounce = memalign(SZ_16K, ATTEST_PAGE_SIZE);
    if (!tpmg.attest_bounce)
        return NULL;
    memset(tpmg.attest_bounce, 0, ATTEST_PAGE_SIZE);

    snprintf(name, sizeof(name), "tpm-event-log@%lx", (u64)tpmg.log);
    if (tpmg_dt_reserve(dt, name, (u64)tpmg.log, TPMG_LOG_SIZE, &log_phandle))
        return NULL;
    snprintf(name, sizeof(name), "aurora-attest-bounce@%lx", (u64)tpmg.attest_bounce);
    if (tpmg_dt_reserve(dt, name, (u64)tpmg.attest_bounce, ATTEST_PAGE_SIZE, &attest_phandle))
        return NULL;
    /* Unmapped from the guest's stage 2: keep it out of Linux's linear map (hibernation,
     * /dev/mem) as well as out of its allocator, which kboot's memreserve already does. */
    u64 img = ALIGN_DOWN((u64)_base, SZ_16K), img_end = ALIGN_UP((u64)_end, SZ_16K);
    snprintf(name, sizeof(name), "aura-monitor@%lx", img);
    if (tpmg_dt_reserve(dt, name, img, img_end - img, NULL))
        return NULL;
    if (tpmg_dt_psci(dt))
        return NULL;
#ifndef TPMG_NO_STAGE2
    /* Only with the stage 2 is anything behind the window. */
    if (tpmg_dt_tpm(dt, (u64)tpmg.log, log_phandle))
        return NULL;
    if (tpmg_dt_attest(dt, attest_phandle))
        return NULL;
#endif
#ifdef TPMG_SMOKE
#ifdef TPMG_SMOKE_UBOOT
    {
        /* U-Boot's image size (its Linux-style header), stack included: where it runs from. */
        const u8 *ub_img = (const u8 *)tpmg.os_entry;
        u64 isz = 0;
        if (!memcmp(ub_img + 0x38, "ARM\x64", 4))
            memcpy(&isz, ub_img + 0x10, sizeof(isz));
        if (isz && isz <= (16UL << 20)) {
#ifdef TPMG_UB_INPLACE
            tpmg.ub_size = isz; /* runs where it is: see ub_prepare() */
#else
            tpmg.ub_size = ALIGN_UP(isz, 0x10000UL);
            tpmg.ub_buf = memalign(0x10000UL, tpmg.ub_size);
#endif
        }
    }
#else
    tpmg.smoke_buf = memalign(SMOKE_BUF, SMOKE_BUF); /* the smoke guest's RAM: the guest's */
#endif
#endif
#ifdef TPMG_SAMPLE
    /* Where a sampled stop writes the production tree (from the carve-out copy). */
    tpmg.handoff_dt_size = fdt_totalsize(src) + SZ_16K * 2;
    tpmg.handoff_dt = memalign(SZ_16K, tpmg.handoff_dt_size);
#endif
#ifdef TPMG_DRYRUN
    /* The tree a DRYRUN hands on: the original, plus the TPMG lines. Allocated now, in the
     * guest's RAM, before the allocator switch. */
    tpmg.dryrun_dt_size = fdt_totalsize(src) + sizeof(tpmg_cap) + SZ_16K;
#ifdef TPMG_SMOKE
    tpmg.dryrun_dt_size += sizeof(sm_text);
#endif
    tpmg.dryrun_dt = memalign(SZ_16K, tpmg.dryrun_dt_size);
#endif

    int chosen = fdt_path_offset(dt, "/chosen");
    if (chosen >= 0) {
        u64 tis = tpmg.tis_base ? tpmg.tis_base : TPM_GUEST_TIS_BASE;
        char what[64];
        snprintf(what, sizeof(what), "p1 %s tis@%lx", tpmg_backend_name(), tis);
        /* The measured tree includes alignment padding. Inserting this property before
         * rng-seed can leave seed bytes there after the seed itself is zeroed for PCR 1. */
        void *data;
        size_t len = strlen(what) + 1;
        if (fdt_setprop_placeholder(dt, chosen, "aurora,tpm-guest", len, &data))
            return NULL;
        memcpy(data, what, len);
        memset((u8 *)data + len, 0, ALIGN_UP(len, 4) - len);
        fdt_delprop(dt, fdt_path_offset(dt, "/chosen"), "aurora,s2r-mailbox");
    }
#if defined(TPMG_DC_CONSOLE) && defined(TPMG_KIS_GUEST_STDOUT)
    tpmg_kis_stdout(dt, "guest");
#endif
    if (fdt_pack(dt))
        return NULL;
    return dt;
}

/* ---- measurements ---- */
static void tpmg_hex(char *out, const u8 *in, size_t n)
{
    static const char digits[] = "0123456789abcdef";
    for (size_t i = 0; i < n; i++) {
        out[2 * i] = digits[in[i] >> 4];
        out[2 * i + 1] = digits[in[i] & 15];
    }
    out[2 * n] = 0;
}

/* The Stage 2 file as the stage that loaded it measured it (secboot_check_chainload, passed on
 * as chosen.aurora,measure-N and copied by secboot_export_fdt into the hand-off tree). */
static bool tpmg_stage2_digest(void *dt, u8 digest[32], const char **verdict)
{
    int bs = fdt_path_offset(dt, "/chosen/aurora,boot-security");
    int m;

    if (bs < 0)
        return false;
    fdt_for_each_subnode(m, dt, bs)
    {
        const char *stage = fdt_getprop(dt, m, "stage", NULL);
        const char *comp = fdt_getprop(dt, m, "component", NULL);
        int len;
        const u8 *sha = fdt_getprop(dt, m, "sha256", &len);
        if (stage && comp && sha && len == 32 && !strcmp(stage, "stage1") &&
            !strcmp(comp, "next-stage")) {
            memcpy(digest, sha, 32);
            *verdict = fdt_getprop(dt, m, "verdict", NULL);
            return true;
        }
    }
    return false;
}

/* The tree as handed over, with this boot's random seeds zeroed: the same configuration measures
 * the same on every boot. */
static void tpmg_dt_digest(void *dt, u8 digest[32])
{
    u32 size = fdt_totalsize(dt);
    void *copy = malloc(size);
    if (!copy) {
        aura_sha256(dt, size, digest);
        return;
    }
    memcpy(copy, dt, size);
    int chosen = fdt_path_offset(copy, "/chosen");
    static const char *const seeds[] = {"kaslr-seed", "rng-seed"};
    for (unsigned i = 0; chosen >= 0 && i < ARRAY_SIZE(seeds); i++) {
        int len;
        void *p = (void *)fdt_getprop(copy, chosen, seeds[i], &len);
        if (p && len > 0)
            memset(p, 0, len);
    }
    aura_sha256(copy, size, digest);
    free(copy);
}

struct tpmg_event {
    u32 pcr, type;
    u8 digest[32];
    char text[160];
    bool blob;
    u64 base, length;
};

#define TPMG_MAX_EVENTS 6
static struct tpmg_event tpmg_events[TPMG_MAX_EVENTS];
static int tpmg_nevents;

static struct tpmg_event *tpmg_event(u32 pcr, u32 type)
{
    if (tpmg_nevents >= TPMG_MAX_EVENTS)
        return NULL;
    struct tpmg_event *e = &tpmg_events[tpmg_nevents++];
    memset(e, 0, sizeof(*e));
    e->pcr = pcr;
    e->type = type;
    return e;
}

static void tpmg_measure(void *dt)
{
    struct tpmg_event *e;
    char hex[97];

    /* PCR0: who started the chain. iBoot ran our Stage 1 because its manifest hash is the
     * LocalPolicy's coih, which iBoot put in the ADT. */
    int asmb = adt_path_offset(adt, "/chosen/asmb");
    u32 len = 0;
    const u8 *coih = asmb >= 0 ? adt_getprop(adt, asmb, "lp-coih", &len) : NULL;
    if (TPMG_REQUIRED && (!coih || !len || len > 48))
        tpmg_fail("missing Stage 1 measurement");
    if (coih && len && len <= 48 && (e = tpmg_event(0, TPMG_EV_S_CRTM_CONTENTS))) {
        aura_sha256(coih, len, e->digest);
        tpmg_hex(hex, coih, len);
        snprintf(e->text, sizeof(e->text), "apple,lp-coih %s", hex);
    }

    /* PCR0: the layer that runs the TPM, this Stage 2. */
    if ((e = tpmg_event(0, TPMG_EV_S_CRTM_CONTENTS))) {
        const char *verdict = NULL;
        if (tpmg_stage2_digest(dt, e->digest, &verdict)) {
            if (TPMG_REQUIRED && (!verdict || strcmp(verdict, "verified")))
                tpmg_fail("Stage 2 verification record required");
            snprintf(e->text, sizeof(e->text), "aura-stage2 %s tpm-monitor (stage1: %s)",
                     aura_version, verdict ? verdict : "?");
        } else {
            if (TPMG_REQUIRED)
                tpmg_fail("missing Stage 2 measurement");
            aura_sha256(aura_version, strlen(aura_version), e->digest);
            snprintf(e->text, sizeof(e->text),
                     "aura-stage2 %s tpm-monitor (UNMEASURED: no Stage 1 record; digest of the "
                     "version string)",
                     aura_version);
        }
    }

    /* PCR0: the payload (U-Boot): the length payload.c measured it with. An uncompressed
     * payload appended to the image has no length of its own, so that is its Image header's
     * image_size, which counts its .bss: the file then ends where the chainloading Stage 1's
     * configuration lines begin, which follow the Stage 2 file in memory. */
    if ((e = tpmg_event(0, TPMG_EV_EFI_PLATFORM_FIRMWARE_BLOB2))) {
        static const char cfg[] = "chosen.asahi,m1n1-stage1-version=";
        const u8 *img = (const u8 *)tpmg.os_entry;
        u64 size = 0, image_size = 0;
        if (!memcmp(img + 0x38, "ARM\x64", 4))
            memcpy(&image_size, img + 0x10, sizeof(image_size));
        if (TPMG_REQUIRED && (tpmg.payload != img || !tpmg.payload_size))
            tpmg_fail("missing measured U-Boot payload");
        if (tpmg.payload == img && tpmg.payload_size)
            size = tpmg.payload_size;
        else if (image_size <= (256UL << 20))
            size = image_size;
        for (u64 off = 0x40; size == image_size && off + sizeof(cfg) - 1 <= size; off++)
            if (img[off] == 'c' && !memcmp(img + off, cfg, sizeof(cfg) - 1)) {
                size = off;
                break;
            }
        if (TPMG_REQUIRED && size != tpmg.payload_size)
            tpmg_fail("ambiguous measured U-Boot length");
        e->blob = true;
        e->base = (u64)img;
        e->length = size;
        aura_sha256(img, size, e->digest);
        snprintf(e->text, sizeof(e->text), "%s",
                 !size                ? "payload-unmeasured"
                 : size != image_size ? "u-boot"
                                      : "u-boot+bss");
    }

    /* PCR1: the device tree handed over. */
    if ((e = tpmg_event(1, TPMG_EV_PLATFORM_CONFIG_FLAGS))) {
        tpmg_dt_digest(dt, e->digest);
        snprintf(e->text, sizeof(e->text),
                 "aura hand-off devicetree, %u bytes, kaslr-seed/rng-seed zeroed",
                 fdt_totalsize(dt));
    }

    for (int i = 0; i < tpmg_nevents; i++) {
        tpmg_hex(hex, tpmg_events[i].digest, 32);
        printf("TPMG: PCR%u type 0x%x %s  %s\n", tpmg_events[i].pcr, tpmg_events[i].type, hex,
               tpmg_events[i].text);
    }
}

static void tpmg_start_tpm(void)
{
    struct tpmg_log log;
    u8 loc = 0;

    tpmg.backend_ok = tpmg.seeded && !tpmg_backend_init(tpmg.seed, &loc);
    memset(tpmg.seed, 0, sizeof(tpmg.seed));
    tpmg.startup_locality = loc;
    printf("TPMG: TPM back end '%s' %s (startup locality %u)\n", tpmg_backend_name(),
           tpmg.backend_ok ? "up" : (tpmg.seeded ? "FAILED" : "FAILED: no entropy"), loc);

    if (TPMG_REQUIRED && (!tpmg.backend_ok || loc != 3 || tpmg_nevents != 4))
        tpmg_fail("secure TPM startup or measurement count");
    if (tpmg_log_init(&log, tpmg.log, TPMG_LOG_SIZE)) {
        if (TPMG_REQUIRED)
            tpmg_fail("cannot initialize event log");
        return;
    }
    if (loc && tpmg_log_startup_locality(&log, loc) && TPMG_REQUIRED)
        tpmg_fail("cannot record startup locality");
    for (int i = 0; i < tpmg_nevents; i++) {
        struct tpmg_event *e = &tpmg_events[i];
        int ret = e->blob ? tpmg_log_blob2(&log, e->pcr, e->digest, e->text, e->base, e->length)
                          : tpmg_log_event(&log, e->pcr, e->type, e->digest, e->text,
                                           strlen(e->text) + 1);
        if (ret) {
            if (TPMG_REQUIRED)
                tpmg_fail("cannot record a measured event");
            printf("TPMG: event log full at event %d\n", i);
        }
        if (tpmg.backend_ok && tpmg_backend_extend(e->pcr, e->digest)) {
            if (TPMG_REQUIRED)
                tpmg_fail("cannot extend a measured event");
            printf("TPMG: PCR%u extend %d FAILED\n", e->pcr, i);
        }
    }
    dc_cvac_range(tpmg.log, TPMG_LOG_SIZE);
    printf("TPMG: event log at %p, %u bytes used\n", tpmg.log, log.pos);
}

/* ---- the stage 2 ---- */
static void tpmg_mmio_rw(u64 addr, u64 *val, bool write, int width)
{
    if (write) {
        switch (width) {
            case 3:
                write64(addr, *val);
                break;
            case 2:
                write32(addr, *val);
                break;
            case 1:
                write16(addr, *val);
                break;
            default:
                write8(addr, *val);
                break;
        }
    } else {
        switch (width) {
            case 3:
                *val = read64(addr);
                break;
            case 2:
                *val = read32(addr);
                break;
            case 1:
                *val = read16(addr);
                break;
            default:
                *val = read8(addr);
                break;
        }
    }
}

#ifdef TPMG_LINUX_DIAG
static volatile u64 tpmg_diag_linux_t0, tpmg_diag_traps, tpmg_diag_el0, tpmg_diag_eret_slow;
static volatile u64 tpmg_diag_s2, tpmg_diag_tis;
static volatile u64 tpmg_diag_last_esr, tpmg_diag_last_elr;
static volatile int tpmg_diag_last_cpu;
static volatile u64 tpmg_diag_cpu_traps[MAX_CPUS], tpmg_diag_cpu_t[MAX_CPUS];
static volatile u64 tpmg_diag_cpu_esr[MAX_CPUS], tpmg_diag_cpu_elr[MAX_CPUS];
static volatile u64 tpmg_diag_cpu_spsr[MAX_CPUS];
static struct {
    u64 ts, esr, elr, spsr, far;
    int cpu;
} tpmg_diag_ring[16];
static volatile u32 tpmg_diag_ring_head;
static u64 tpmg_diag_wdt_base;

static bool tpmg_wdt_hook(struct exc_info *ctx, u64 addr, u64 *val, bool write, int width)
{
    static u32 wdt_logged;
    tpmg_mmio_rw(addr, val, write, width);
    if (wdt_logged < 24) {
        wdt_logged++;
        printf("TPMG-WDT #%u c%d %s +0x%lx/%u val=0x%lx pc=0x%lx\n", wdt_logged, smp_id(),
               write ? "W" : "R", addr - tpmg_diag_wdt_base, 1U << width, *val, ctx->elr);
    }
    return true;
}
#endif

static bool tpmg_tis_hook(struct exc_info *ctx, u64 addr, u64 *val, bool write, int width)
{
    static bool seen;
    u32 off = (u32)(addr - (tpmg.tis_base ? tpmg.tis_base : TPM_GUEST_TIS_BASE));
    unsigned size = 1 << width;

    UNUSED(ctx);
    spin_lock(&tpmg_tis_lock);
    if (tpmg_cr)
        tpmg_cr->n_tis++;
    if (!seen) {
        seen = true;
        tpmg_crumb(CP_FIRST_TIS);
        printf("TPMG: first TIS access from the guest: %s +0x%x/%u on cpu%d\n",
               write ? "write" : "read", off, size, smp_id());
    }
    /* Localities 1-4 are the monitor's: absent to the guest, as an unimplemented locality. A
     * back end that did not start is absent altogether. */
    if (!tpmg.backend_ok || off >= 0x1000 || off + size > 0x1000) {
        if (!write)
            *val = ~0UL >> (64 - 8 * size);
    } else if (write) {
        tpmg_backend_tis_write(off, size, *val);
        /* Bump pcr_gen on TPM_STS.tpmGo (offset 0x18, bit 5) so routine TIS status reads/writes
         * do not spuriously abort an in-flight attestation transaction with STATE_CHANGED (-7). */
        if ((off & 0xfffU) == 0x18U && (*val & 0x20U))
            tpmg.pcr_gen++;
    } else {
        *val = tpmg_backend_tis_read(off, size);
    }
#ifdef TPMG_LINUX_DIAG
    __atomic_add_fetch(&tpmg_diag_tis, 1, __ATOMIC_RELAXED);
    if (!tpmg_diag_linux_t0)
        tpmg_diag_linux_t0 = mrs(CNTPCT_EL0);
#endif
    spin_unlock(&tpmg_tis_lock);
    return true;
}

/*
 * The page holding each core's RVBAR (its ADT cpu-impl-reg, +0): reads go to the hardware, a write
 * to RVBAR is dropped. A7 to M3 leave RVBAR writable, so without this the guest could point a
 * core's reset at its own code and reset it into EL2. With RVBAR kept, a core the guest stops or
 * starts through PMGR only ever resets into aura (it parks off), so the PMGR CPU start block stays
 * the guest's.
 */
static bool tpmg_entry_hook(struct exc_info *ctx, u64 addr, u64 *val, bool write, int width)
{
    static u32 refused;

    if (write) {
        bool deny = false;
        for (int i = 0; i < tpmg.n_impl && !deny; i++)
            deny = addr >= tpmg.impl[i] && addr < tpmg.impl[i] + 8;
        if (deny) {
            if (refused++ < 8)
                printf("TPMG: guest write 0x%lx -> 0x%lx (RVBAR) refused, pc 0x%lx\n", *val, addr,
                       ctx->elr);
            return true;
        }
    }
    tpmg_mmio_rw(addr, val, write, width);
#ifdef TPMG_LINUX_DIAG
    {
        static u32 rv_logged;
        if (rv_logged < 16) {
            rv_logged++;
            printf("TPMG-RVBAR #%u c%d %s 0x%lx/%u val=0x%lx pc=0x%lx\n", rv_logged, smp_id(),
                   write ? "W" : "R", addr, 1U << width, *val, ctx->elr);
#ifdef TPMG_DC_CONSOLE
            tpmg_kis_flush();
#endif
        }
    }
#endif
    return true;
}

/* No ADT node may claim the TIS window on this Mac. */
static bool tpmg_tis_window_free_walk(int *path, int depth, u64 tis_base)
{
    int node = path[depth - 1];
    for (int i = 0; i < 16; i++) {
        u64 a, s;
        if (adt_get_reg(adt, path, "reg", i, &a, &s) < 0)
            break;
        if (a < tis_base + TPMG_TIS_SIZE && tis_base < a + (s ? s : 1))
            return false;
    }
    if (depth >= 7)
        return true;
    int child = node;
    ADT_FOREACH_CHILD(adt, child)
    {
        path[depth] = child;
        path[depth + 1] = 0;
        if (!tpmg_tis_window_free_walk(path, depth + 1, tis_base))
            return false;
    }
    path[depth] = 0;
    return true;
}

static bool tpmg_tis_window_free_at(u64 tis_base)
{
    static const char *const roots[] = {"/arm-io", "/arm-io-die1", "/arm-io-die2", "/arm-io-die3"};
    bool found_root = false;
    for (size_t r = 0; r < ARRAY_SIZE(roots); r++) {
        int path[8] = {0};
        path[0] = adt_path_offset(adt, roots[r]);
        if (path[0] < 0)
            continue;
        found_root = true;
        int node = path[0];
        ADT_FOREACH_CHILD(adt, node)
        {
            path[1] = node;
            path[2] = 0;
            if (!tpmg_tis_window_free_walk(path, 2, tis_base))
                return false;
        }
    }
    return found_root;
}

static bool tpmg_select_tis_base(void)
{
    /*
     * Prefer TPM_GUEST_TIS_BASE (0x250000000, M1-M3 default); on SoCs where an
     * ADT node occupies 0x250000000 (e.g. T6040 error-handler), fall back to
     * free 16 KiB-aligned addresses inside the same 0x2_0000_0000..0x3_0000_0000
     * MMIO window.
     */
    static const u64 candidates[] = {
        TPM_GUEST_TIS_BASE,
        0x252000000UL,
        0x24e000000UL,
        0x2f0000000UL,
    };
    for (size_t i = 0; i < ARRAY_SIZE(candidates); i++) {
        if (tpmg_tis_window_free_at(candidates[i])) {
            tpmg.tis_base = candidates[i];
            if (candidates[i] != TPM_GUEST_TIS_BASE)
                printf("TPMG: TIS window 0x%lx occupied; placed at 0x%lx\n", TPM_GUEST_TIS_BASE,
                       tpmg.tis_base);
            return true;
        }
    }
    return false;
}

/* Each core's cpu-impl-reg from the ADT, as smp.c reads it (RVBAR at +0). */
static void tpmg_find_rvbars(void)
{
    int cpus = adt_path_offset(adt, "/cpus");
    int node = cpus;

    tpmg.n_impl = 0;
    if (cpus < 0)
        return;
    ADT_FOREACH_CHILD(adt, node)
    {
        u64 impl[2];
        if (tpmg.n_impl < TPMG_MAX_IMPL &&
            ADT_GETPROP_ARRAY(adt, node, "cpu-impl-reg", impl) >= 0 && impl[0])
            tpmg.impl[tpmg.n_impl++] = impl[0];
    }
}

/* ---- SEP mailbox mediation gate (aurora-platform#89 exclusive origin) ----
 *
 * Traps guest writes to the SEP ASC mailbox (A2I_SEND0) via Stage-2 hook,
 * snapshots SKS inbound OOL payloads through dart-sep live tables into an
 * EL2-private shadow page in the unmapped carve-out (rejecting any dart-sep
 * mapping overlapping aura's image or carve-out), and blocks direct guest
 * oska(DAK=9), osko system-key mutations, and malformed SKS DER fail-closed.
 */
#define TPMG_ASC_MBOX_OFF      0x8000UL
#define TPMG_A2I_SEND0         0x800UL
#define TPMG_A2I_SEND1         0x808UL
#define TPMG_T8110_TCR         0x1000UL
#define TPMG_T8110_TCR_REMAP   BIT(7)
#define TPMG_T8110_TCR_REMAP_S 8U
#define TPMG_T8110_TCR_REMAP_M 0xfU
#define TPMG_T8110_TTBR        0x1400UL

/* Checks that [pa, pa + size) is inside guest DRAM, outside EL2-private RAM, and outside TZ. */
static bool tpmg_ram_pa_safe(u64 pa, u64 size)
{
    if (!size || !ram_base || !mem_size_actual)
        return false;
    if (pa > UINT64_MAX - size)
        return false;
    u64 ram_end = ram_base + mem_size_actual;
    if (pa < ram_base || pa + size > ram_end)
        return false;
    if (!attest_sep_gate_dart_pa_allowed(tpmg.sep_gate, pa, size))
        return false;
    u64 end = pa + size;
    for (size_t i = 0; i < mcc_carveout_count; i++) {
        u64 cb = ALIGN_DOWN(mcc_carveouts[i].base, SZ_16K);
        u64 ce = ALIGN_UP(mcc_carveouts[i].base + mcc_carveouts[i].size, SZ_16K);
        if (ce > cb && end > cb && pa < ce)
            return false;
    }
    return true;
}

static bool tpmg_range_overlaps(u64 a, u64 a_end, u64 b, u64 b_size)
{
    if (!b || !b_size || b > UINT64_MAX - b_size)
        return false;
    return a_end > b && a < b + b_size;
}

/*
 * Checks whether [pa, pa + size) is a safe DMA leaf target for general DARTs, SART, or GPU UAT:
 * forbids EL2 image, EL2 carve-out, TZ carveouts, and all EL2-guarded control/MMIO pages
 * (SEP mailbox, dart-sep, TIS, CPU RVBAR pages, and guarded DART/SART/UAT windows), while
 * allowing legitimate non-guarded peripheral MMIO (< ram_base) mapped by ANE/GPU/DCP/PCIe.
 */
static bool tpmg_dma_pa_safe_inner(u64 pa, u64 size, bool allow_uat_regions)
{
    if (!size || !ram_base || !mem_size_actual)
        return false;
    if (pa > UINT64_MAX - size)
        return false;
    u64 end = pa + size;
    u64 pa_limit = 1ULL << min(vaddr_bits, 44UL);
    if (end > pa_limit)
        return false;
    if (!attest_sep_gate_dart_pa_allowed(tpmg.sep_gate, pa, size))
        return false;
    for (size_t i = 0; i < mcc_carveout_count; i++) {
        u64 cb = ALIGN_DOWN(mcc_carveouts[i].base, SZ_16K);
        u64 ce = ALIGN_UP(mcc_carveouts[i].base + mcc_carveouts[i].size, SZ_16K);
        if (ce > cb && end > cb && pa < ce)
            return false;
    }
    if (tpmg_range_overlaps(pa, end, tpmg.sep_mbox, SZ_16K) ||
        tpmg_range_overlaps(pa, end, tpmg.sep_dart, SZ_16K))
        return false;
    u64 tis_base = tpmg.tis_base ? tpmg.tis_base : TPM_GUEST_TIS_BASE;
    if (tpmg_range_overlaps(pa, end, tis_base, ALIGN_UP(TPMG_TIS_SIZE, SZ_16K)))
        return false;
    for (int i = 0; i < tpmg.n_impl; i++) {
        if (tpmg_range_overlaps(pa, end, ALIGN_DOWN(tpmg.impl[i], SZ_16K), SZ_16K))
            return false;
    }
    for (u32 i = 0; i < tpmg.n_dma_devs; i++) {
        if (allow_uat_regions && tpmg.dma_devs[i].kind == TPMG_DMA_UAT)
            continue;
        if (tpmg_range_overlaps(pa, end, tpmg.dma_devs[i].base, tpmg.dma_devs[i].size))
            return false;
    }
    return true;
}

static u64 tpmg_sep_dart_translate(u64 iova)
{
    if (!tpmg.sep_dart_guard)
        return 0;
    /* Lock order: tpmg_sep_lock -> tpmg_dart_lock. Walk EL2's validated shadow tables. */
    spin_lock(&tpmg_dart_lock);
    u64 pa = attest_dart_guard_translate(tpmg.sep_dart_guard, iova);
    if (!pa) {
        if (attest_dart_guard_sync_shadow(tpmg.sep_dart_guard) == 0)
            write32(tpmg.sep_dart + DART_G_TLB_CMD,
                    (DART_G_TLB_CMD_OP_SID << DART_G_TLB_CMD_OP_SHIFT) |
                        (tpmg.sep_sid & DART_G_TLB_CMD_STREAM));
        pa = attest_dart_guard_translate(tpmg.sep_dart_guard, iova);
    }
    spin_unlock(&tpmg_dart_lock);
    return pa;
}

static bool tpmg_sep_read_guest(void *ctx, u64 guest_iova, u8 *dst, size_t len)
{
    UNUSED(ctx);
    if (len > UINT64_MAX - guest_iova)
        return false;
    size_t done = 0;
    while (done < len) {
        u64 cur_iova = guest_iova + done;
        u64 pa = tpmg_sep_dart_translate(cur_iova);
        if (!pa)
            return false;
        size_t page_rem = SZ_16K - (cur_iova & (SZ_16K - 1));
        size_t chunk = (len - done) < page_rem ? (len - done) : page_rem;
        sysop("dsb ish");
        memcpy(dst + done, (const void *)pa, chunk);
        done += chunk;
    }
    return true;
}

static bool tpmg_sep_write_guest(void *ctx, u64 guest_iova, const u8 *src, size_t len)
{
    UNUSED(ctx);
    if (len > UINT64_MAX - guest_iova)
        return false;
    size_t done = 0;
    while (done < len) {
        u64 cur_iova = guest_iova + done;
        u64 pa = tpmg_sep_dart_translate(cur_iova);
        if (!pa)
            return false;
        size_t page_rem = SZ_16K - (cur_iova & (SZ_16K - 1));
        size_t chunk = (len - done) < page_rem ? (len - done) : page_rem;
        if (!tpmg_ram_pa_safe(pa, chunk))
            return false;
        memcpy((void *)pa, src + done, chunk);
        dc_cvac_range((void *)pa, chunk);
        done += chunk;
    }
    sysop("dsb sy");
    return true;
}

static u64 tpmg_sep_hw_now_ticks(void *ctx)
{
    UNUSED(ctx);
    return mrs(CNTPCT_EL0);
}

static u32 tpmg_sep_hw_read32(void *ctx, u32 off)
{
    UNUSED(ctx);
    return read32(tpmg.sep_mbox + off);
}

static u64 tpmg_sep_hw_read64(void *ctx, u32 off)
{
    UNUSED(ctx);
    return read64(tpmg.sep_mbox + off);
}

static void tpmg_sep_hw_write64(void *ctx, u32 off, u64 val)
{
    UNUSED(ctx);
    write64(tpmg.sep_mbox + off, val);
}

static void tpmg_sep_hw_clean(void *ctx, const void *buf, size_t len)
{
    UNUSED(ctx);
    dc_cvac_range((void *)buf, len);
    sysop("dsb sy");
}

static void tpmg_sep_hw_inval(void *ctx, void *buf, size_t len)
{
    UNUSED(ctx);
    dc_civac_range(buf, len);
    sysop("dsb sy");
}

static struct attest_sep_hw_ops tpmg_sep_hw_ops = {
    .read32 = tpmg_sep_hw_read32,
    .read64 = tpmg_sep_hw_read64,
    .write64 = tpmg_sep_hw_write64,
    .clean_buf = tpmg_sep_hw_clean,
    .inval_buf = tpmg_sep_hw_inval,
    .now_ticks = tpmg_sep_hw_now_ticks,
    .timeout_ticks = 0,
    .max_polls = 2000000U,
};

/* Keeps AIC software-pending bit synchronized with buffered guest_rx replies. */
static void tpmg_sep_sync_rx_irq(void)
{
    if (!tpmg.sep_i2a_irq_valid || !aic || !tpmg.sep_gate)
        return;
    bool want = tpmg.sep_gate->guest_rx_count > 0;
    if (want != tpmg.sep_i2a_sw_asserted) {
        aic_set_sw(tpmg.sep_i2a_irq, want);
        tpmg.sep_i2a_sw_asserted = want;
    }
}

static bool tpmg_sep_mbox_hook(struct exc_info *ctx, u64 addr, u64 *val, bool write, int width)
{
    static u32 denied_logged;
    u64 off = addr - tpmg.sep_mbox;
    u64 access_size = width <= 4 ? (1ULL << width) : 0ULL;

    /*
     * Mediated receive path (I2A_CTRL, I2A_RECV0, I2A_RECV1):
     * drains EL2's interleaved guest_rx FIFO ring before hardware so EL2-originated
     * SEP calls never lose Touch ID, xART, FileVault, or HWRNG replies.
     */
    if (!write && tpmg.sep_gate &&
        (off == ATTEST_SEP_MBOX_I2A_CTRL || off == ATTEST_SEP_MBOX_I2A_RECV0 ||
         off == ATTEST_SEP_MBOX_I2A_RECV1)) {
        spin_lock(&tpmg_sep_lock);
        bool handled =
            attest_sep_gate_mbox_recv(tpmg.sep_gate, (u32)off, val, width, &tpmg_sep_hw_ops, NULL);
        tpmg_sep_sync_rx_irq();
        spin_unlock(&tpmg_sep_lock);
        if (handled)
            return true;
    }

    /*
     * Mediated send window [A2I_SEND0, A2I_SEND1 + 8):
     * - Reject any sub-64-bit or unaligned write fail-closed.
     * - Latch A2I_SEND0 in EL2 software state (never written to HW alone).
     * - Inspect and atomically commit SEND0+SEND1 on A2I_SEND1 (or 16B stp).
     */
    if (write && tpmg.sep_gate && off < TPMG_A2I_SEND1 + 8 && off + access_size > TPMG_A2I_SEND0) {
        spin_lock(&tpmg_sep_lock);
        if (off == TPMG_A2I_SEND0 && width == 3) {
            tpmg.sep_latched_msg0 = val[0];
            tpmg.sep_msg0_valid = true;
            spin_unlock(&tpmg_sep_lock);
            return true;
        }
        if ((off == TPMG_A2I_SEND1 && width == 3) || (off == TPMG_A2I_SEND0 && width == 4)) {
            u64 msg0, msg1;
            if (width == 4) {
                msg0 = val[0];
                msg1 = val[1];
                tpmg.sep_msg0_valid = false;
            } else {
                if (!tpmg.sep_msg0_valid) {
                    spin_unlock(&tpmg_sep_lock);
                    if (denied_logged++ < 16)
                        printf("TPMG-SEP: bad send1 pc=0x%lx\n", ctx->elr);
                    return true;
                }
                msg0 = tpmg.sep_latched_msg0;
                msg1 = val[0];
                tpmg.sep_msg0_valid = false;
            }
            bool held = false;
            enum attest_sep_verdict v = attest_sep_gate_mbox_commit(
                tpmg.sep_gate, msg0, msg1, &tpmg_sep_hw_ops, NULL, &held);
            tpmg_sep_sync_rx_irq();
            if (v != ATTEST_SEP_ALLOW) {
                if (denied_logged++ < 16)
                    printf("TPMG-SEP: denied msg0=0x%lx v=%u pc=0x%lx\n", msg0, (unsigned)v,
                           ctx->elr);
            }
            spin_unlock(&tpmg_sep_lock);
            return true;
        }
        /* Any sub-64-bit or unaligned write into [A2I_SEND0, A2I_SEND1+8) is refused. */
        tpmg.sep_msg0_valid = false;
        spin_unlock(&tpmg_sep_lock);
        if (denied_logged++ < 16)
            printf("TPMG-SEP: bad send off=0x%lx w=%d\n", off, width);
        return true;
    }

    if (width == 4) {
        if (write)
            __asm__ volatile("stp %0, %1, [%2]" ::"r"(val[0]), "r"(val[1]), "r"(addr) : "memory");
        else
            __asm__ volatile("ldp %0, %1, [%2]"
                             : "=r"(val[0]), "=r"(val[1])
                             : "r"(addr)
                             : "memory");
    } else if (width > 4) {
        return false;
    } else {
        tpmg_mmio_rw(addr, val, write, width);
    }
    return true;
}

/* Resolves SEP's hardware DART SID from ADT /arm-io/sep iommu-parent -> dart-sep mapper reg. */
static bool tpmg_sep_find_sid(int sep_node, int dart_node, u32 *sid_out)
{
    u32 parent = 0;
    if (ADT_GETPROP(adt, sep_node, "iommu-parent", &parent) != sizeof(parent))
        return false;
    int child = dart_node;
    ADT_FOREACH_CHILD(adt, child)
    {
        u32 ph = 0, reg = 0;
        if (ADT_GETPROP(adt, child, "AAPL,phandle", &ph) == sizeof(ph) && ph == parent &&
            ADT_GETPROP(adt, child, "reg", &reg) == sizeof(reg) && reg < DART_G_MAX_SIDS) {
            *sid_out = reg;
            return true;
        }
    }
    return false;
}

static bool tpmg_sep_pa_safe_cb(void *ctx, u64 pa, u64 size)
{
    UNUSED(ctx);
    return tpmg_ram_pa_safe(pa, size);
}

static bool tpmg_dma_pa_safe_cb(void *ctx, u64 pa, u64 size)
{
    UNUSED(ctx);
    return tpmg_dma_pa_safe_inner(pa, size, false);
}

static bool tpmg_uat_pa_safe_cb(void *ctx, u64 pa, u64 size)
{
    UNUSED(ctx);
    return tpmg_dma_pa_safe_inner(pa, size, true);
}

static bool tpmg_dart_read_page_cb(void *ctx, u64 pa, u64 dst[DART_G_PTE_COUNT])
{
    UNUSED(ctx);
    /* Page tables must always reside in safe guest DRAM (never read MMIO). */
    if (!tpmg_ram_pa_safe(pa, SZ_16K))
        return false;
    sysop("dsb ish");
    memcpy(dst, (const void *)pa, SZ_16K);
    return true;
}

static u32 tpmg_dart_hw_read32_cb(void *ctx, u32 off)
{
    u64 base = *(const u64 *)ctx;
    return read32(base + off);
}

static void tpmg_dart_hw_write32_cb(void *ctx, u32 off, u32 val)
{
    u64 base = *(const u64 *)ctx;
    write32(base + off, val);
}

static void tpmg_dart_clean_pt_cb(void *ctx, const void *va, size_t len)
{
    UNUSED(ctx);
    dc_cvac_range((void *)va, len);
    sysop("dsb sy");
}

static void tpmg_dart_log_bypass_cb(void *ctx, u32 sid, u32 wval)
{
    static u32 bypass_logged;
    u64 base = *(const u64 *)ctx;
    if (bypass_logged++ < 16)
        printf("TPMG-DART: dropped bypass TCR base=0x%lx sid=%u val=0x%x\n", base, sid, wval);
}

static const struct dart_guard_ops tpmg_sep_dart_ops = {
    .pa_safe = tpmg_sep_pa_safe_cb,
    .read_page = tpmg_dart_read_page_cb,
    .hw_read32 = tpmg_dart_hw_read32_cb,
    .hw_write32 = tpmg_dart_hw_write32_cb,
    .clean_pt = tpmg_dart_clean_pt_cb,
    .log_bypass = tpmg_dart_log_bypass_cb,
};

static const struct dart_guard_ops tpmg_dart_ops = {
    .pa_safe = tpmg_dma_pa_safe_cb,
    .read_page = tpmg_dart_read_page_cb,
    .hw_read32 = tpmg_dart_hw_read32_cb,
    .hw_write32 = tpmg_dart_hw_write32_cb,
    .clean_pt = tpmg_dart_clean_pt_cb,
    .log_bypass = tpmg_dart_log_bypass_cb,
};

static bool tpmg_sep_dart_hook(struct exc_info *ctx, u64 addr, u64 *val, bool write, int width)
{
    UNUSED(ctx);
    if (!tpmg.sep_dart_guard)
        return false;
    u32 off = (u32)(addr - tpmg.sep_dart);
    spin_lock(&tpmg_dart_lock);
    bool ok = attest_dart_guard_mmio(tpmg.sep_dart_guard, off, val, write, width);
    spin_unlock(&tpmg_dart_lock);
    return ok;
}

static void tpmg_sep_gate_setup(u64 img_base, u64 img_size)
{
    int p[8];
    u64 sep_pa = 0, sep_sz = 0, dart_pa = 0, dart_sz = 0;

    int snode = adt_path_offset_trace(adt, "/arm-io/sep", p);
    if (snode < 0 || adt_get_reg(adt, p, "reg", 0, &sep_pa, &sep_sz) < 0 || !sep_pa)
        return;
    int dnode = adt_path_offset_trace(adt, "/arm-io/dart-sep", p);
    if (dnode < 0 || adt_get_reg(adt, p, "reg", 0, &dart_pa, &dart_sz) < 0 ||
        !adt_is_compatible(adt, dnode, "dart,t8110"))
        return;
    u32 sid = 0;
    if (!tpmg_sep_find_sid(snode, dnode, &sid))
        return;

    tpmg.sep_gate = calloc(1, sizeof(*tpmg.sep_gate));
    tpmg.sep_shadow = memalign(SZ_16K, 2 * SZ_16K);
    if (!tpmg.sep_gate || !tpmg.sep_shadow) {
        tpmg.sep_gate = NULL;
        return;
    }
    tpmg.sep_shadow_out = tpmg.sep_shadow + SZ_16K;
    memset(tpmg.sep_shadow, 0, 2 * SZ_16K);
    dc_cvac_range(tpmg.sep_shadow, 2 * SZ_16K);
    tpmg.sep_mbox = sep_pa + TPMG_ASC_MBOX_OFF;
    tpmg.sep_dart = dart_pa;
    tpmg.sep_sid = sid;
    tpmg.sep_sid_valid = true;

    /* Initialize SEP gate priv ranges before syncing shadow tables (pa_safe uses sep_gate). */
    attest_sep_gate_init(tpmg.sep_gate, img_base, img_size, 0, tpmg.sep_shadow, SZ_16K,
                         tpmg_sep_read_guest, NULL);
    attest_sep_gate_add_priv_range(tpmg.sep_gate, tpmg.carve_base, TPMG_CARVE_SIZE);

    /* Allocate 3 scratch pages + 2 double-buffered shadow banks (L0 + L1 + L1_aux + 16 L2 each).
     */
    if (read32(dart_pa + DART_G_PROTECT_START) & 1) {
        tpmg.sep_gate = NULL;
        return;
    }
    const size_t bank_pages = 3U + DART_G_SHADOW_L2_POOL;
    struct attest_dart_guard *dg = calloc(1, sizeof(*dg));
    u8 *slab = memalign(SZ_16K, (3U + 2U * bank_pages) * SZ_16K);
    u64 *sl2_vas[2][DART_G_SHADOW_L2_POOL];
    u64 sl2_pas[2][DART_G_SHADOW_L2_POOL];
    if (!dg || !slab) {
        tpmg.sep_gate = NULL;
        return;
    }
    u64 *scratch = (u64 *)slab;
    u64 *scratch_l2 = (u64 *)(slab + SZ_16K);
    u64 *scratch_l3 = (u64 *)(slab + 2 * SZ_16K);
    struct attest_dart_shadow_cfg bank_cfg[2];
    struct attest_dart_shadow_l0_cfg l0_cfg[2];
    for (u32 b = 0; b < 2; b++) {
        u8 *base = slab + (3U + (size_t)b * bank_pages) * SZ_16K;
        u64 *sl0 = (u64 *)base;
        u64 *sl1 = (u64 *)(base + SZ_16K);
        u64 *sl1_aux = (u64 *)(base + 2 * SZ_16K);
        for (u32 i = 0; i < DART_G_SHADOW_L2_POOL; i++) {
            sl2_vas[b][i] = (u64 *)(base + (3U + i) * SZ_16K);
            sl2_pas[b][i] = (u64)sl2_vas[b][i];
        }
        bank_cfg[b].l1 = sl1;
        bank_cfg[b].l1_pa = (u64)sl1;
        bank_cfg[b].l2_vas = sl2_vas[b];
        bank_cfg[b].l2_pas = sl2_pas[b];
        bank_cfg[b].l2_count = DART_G_SHADOW_L2_POOL;
        l0_cfg[b].l0 = sl0;
        l0_cfg[b].l0_pa = (u64)sl0;
        l0_cfg[b].l1_aux = sl1_aux;
        l0_cfg[b].l1_aux_pa = (u64)sl1_aux;
    }

    u32 l0_idx = 0x10U; /* Default BIT(40) window (0x100_0000_0000) for 4-level M4+ dart-sep */
    u64 vm_base = 0;
    if (ADT_GETPROP(adt, dnode, "vm-base", &vm_base) == sizeof(vm_base) && vm_base >= (1ULL << 36))
        l0_idx = (u32)((vm_base >> 36) & 0x7ffULL);

    if (attest_dart_guard_init(dg, true, sid, bank_cfg, DART_G_SHADOW_IOVA, (u64)tpmg.sep_shadow,
                               scratch, scratch_l2, &tpmg_sep_dart_ops, &tpmg.sep_dart) != 0) {
        tpmg.sep_gate = NULL;
        return;
    }
    attest_dart_guard_set_scratch_l3(dg, scratch_l3);
    if (attest_dart_guard_set_shadow_l0(dg, l0_cfg, l0_idx) != 0 ||
        attest_dart_guard_set_shadow_out(dg, DART_G_SHADOW_OUT_IOVA, (u64)tpmg.sep_shadow_out) !=
            0 ||
        hv_map_hook(tpmg.sep_dart, tpmg_sep_dart_hook, SZ_16K) != 0 ||
        hv_map_hook(tpmg.sep_mbox, tpmg_sep_mbox_hook, SZ_16K) != 0) {
        tpmg.sep_gate = NULL;
        return;
    }
    tpmg.sep_dart_guard = dg;
    tpmg.sep_gate->shadow_iova = DART_G_SHADOW_IOVA;
    tpmg.sep_gate->shadow_out_iova = DART_G_SHADOW_OUT_IOVA;
    tpmg.sep_gate->shadow_out_buf = tpmg.sep_shadow_out;
    tpmg.sep_gate->shadow_out_cap = SZ_16K;
    tpmg.sep_gate->write_guest = tpmg_sep_write_guest;
    /* Wall-clock 5 s SKS reply deadline (live oska/create_refkey takes 130..1000 ms). */
    tpmg_sep_hw_ops.timeout_ticks = 5ULL * mrs(CNTFRQ_EL0);

    /* Resolve SEP mailbox recv-not-empty AIC IRQ from the Linux FDT for guest_rx wakeup. */
    if (tpmg.dt && aic) {
        int node = -1;
        while ((node = fdt_next_node(tpmg.dt, node, NULL)) >= 0) {
            int rlen = 0, ilen = 0;
            const fdt32_t *reg = fdt_getprop(tpmg.dt, node, "reg", &rlen);
            if (!reg || rlen < 16)
                continue;
            u64 base = ((u64)fdt32_to_cpu(reg[0]) << 32) | fdt32_to_cpu(reg[1]);
            if (base != tpmg.sep_mbox)
                continue;
            const fdt32_t *irqs = fdt_getprop(tpmg.dt, node, "interrupts", &ilen);
            if (!irqs)
                break;
            if (ilen == 4 * 3 * 4) {
                /* 3-cell <AIC_IRQ num flags>, entry 3 = recv-not-empty. */
                tpmg.sep_i2a_irq = (int)fdt32_to_cpu(irqs[3 * 3 + 1]);
                tpmg.sep_i2a_irq_valid = true;
            } else if (ilen == 4 * 4 * 4) {
                /* 4-cell <AIC_IRQ die num flags>, entry 3 = recv-not-empty. */
                u32 die = fdt32_to_cpu(irqs[3 * 4 + 1]);
                u32 num = fdt32_to_cpu(irqs[3 * 4 + 2]);
                tpmg.sep_i2a_irq = (int)(die * aic->max_irq + num);
                tpmg.sep_i2a_irq_valid = true;
            }
            break;
        }
    }
    printf("TPMG-SEP: mbox=0x%lx dart=0x%lx sid=%u 4lvl=%d l0=%u i2a_irq=%d\n", tpmg.sep_mbox,
           tpmg.sep_dart, tpmg.sep_sid, dg->guest_four_level[sid] ? 1 : 0, l0_idx,
           tpmg.sep_i2a_irq_valid ? tpmg.sep_i2a_irq : -1);
}

static u64 tpmg_uat_read64_cb(void *ctx, u32 off)
{
    u64 base = *(const u64 *)ctx;
    return read64(base + off);
}

static void tpmg_uat_write64_cb(void *ctx, u32 off, u64 val)
{
    u64 base = *(const u64 *)ctx;
    write64(base + off, val);
    dc_cvac_range((void *)(base + off), sizeof(u64));
    sysop("dsb sy");
}

static const struct uat_guard_ops tpmg_uat_ops = {
    .pa_safe = tpmg_uat_pa_safe_cb,
    .read_page = tpmg_dart_read_page_cb,
    .hw_read64 = tpmg_uat_read64_cb,
    .hw_write64 = tpmg_uat_write64_cb,
};

static bool tpmg_dma_mmio_hook(struct exc_info *ctx, u64 addr, u64 *val, bool write, int width)
{
    UNUSED(ctx);
    spin_lock(&tpmg_dma_lock);
    bool handled = false;
    for (u32 i = 0; i < tpmg.n_dma_devs; i++) {
        u64 base = tpmg.dma_devs[i].base;
        u64 size = tpmg.dma_devs[i].size;
        if (addr < base || addr >= base + size)
            continue;
        u32 off = (u32)(addr - base);
        switch (tpmg.dma_devs[i].kind) {
            case TPMG_DMA_DART_T8110:
                handled = attest_dart_guard_mmio((struct attest_dart_guard *)tpmg.dma_devs[i].guard,
                                                 off, val, write, width);
                break;
            case TPMG_DMA_DART_T8020:
                handled = attest_dart_t8020_guard_mmio(
                    (struct attest_dart_t8020_guard *)tpmg.dma_devs[i].guard, off, val, write,
                    width);
                break;
            case TPMG_DMA_SART:
                handled = attest_sart_guard_mmio((struct attest_sart_guard *)tpmg.dma_devs[i].guard,
                                                 off, val, write, width);
                break;
            case TPMG_DMA_UAT:
                handled = attest_uat_guard_mmio((struct attest_uat_guard *)tpmg.dma_devs[i].guard,
                                                off, val, write, width);
                break;
            default:
                break;
        }
        break;
    }
    spin_unlock(&tpmg_dma_lock);
    return handled;
}

static bool tpmg_dma_range_registered(u64 base, u64 size)
{
    if (!size || base > UINT64_MAX - size)
        return true;
    u64 end = base + size;
    if (tpmg.sep_dart && end > tpmg.sep_dart && base < tpmg.sep_dart + SZ_16K)
        return true;
    for (u32 i = 0; i < tpmg.n_dma_devs; i++) {
        u64 db = tpmg.dma_devs[i].base;
        u64 de = db + tpmg.dma_devs[i].size;
        if (end > db && base < de)
            return true;
    }
    return false;
}

static bool tpmg_dma_register(u64 pa, u64 size, enum tpmg_dma_kind kind, void *guard)
{
    if (!guard || !size || (pa & (SZ_16K - 1)) || (size & (SZ_16K - 1)) ||
        tpmg.n_dma_devs >= TPMG_MAX_DMA_DEVS || hv_map_hook(pa, tpmg_dma_mmio_hook, size) != 0)
        return false;
    struct tpmg_dma_dev *slot = &tpmg.dma_devs[tpmg.n_dma_devs++];
    slot->base = pa;
    slot->size = size;
    slot->kind = kind;
    slot->guard = guard;
    return true;
}

static void tpmg_dma_hook_uat_region(int sgx, const char *base_prop, const char *size_prop,
                                     enum attest_uat_role role, bool required, u32 *unguarded)
{
    u64 upa = 0, usz = SZ_16K;
    int blen = ADT_GETPROP(adt, sgx, base_prop, &upa);
    if (blen < 0) {
        if (required)
            (*unguarded)++;
        return;
    }
    if (blen != sizeof(upa) || !upa || (upa & (SZ_16K - 1))) {
        (*unguarded)++;
        return;
    }
    u64 prop_sz = 0;
    if (size_prop && ADT_GETPROP(adt, sgx, size_prop, &prop_sz) == sizeof(prop_sz)) {
        if (!prop_sz || prop_sz > (16UL << 20)) {
            (*unguarded)++;
            return;
        }
        usz = ALIGN_UP(prop_sz, SZ_16K);
    }
    if (tpmg_dma_range_registered(upa, usz))
        return;
    struct attest_uat_guard *ug =
        tpmg.n_dma_devs < TPMG_MAX_DMA_DEVS ? calloc(1, sizeof(*ug)) : NULL;
    if (ug && attest_uat_guard_init(ug, role, (u32)usz, tpmg.dma_scratch[0], tpmg.dma_scratch[1],
                                    tpmg.dma_scratch[2], &tpmg_uat_ops,
                                    &tpmg.dma_devs[tpmg.n_dma_devs].base) != 0)
        ug = NULL;
    if (!tpmg_dma_register(upa, usz, TPMG_DMA_UAT, ug))
        (*unguarded)++;
}

static bool tpmg_adt_compat_prefix(int node, const char *prefix)
{
    u32 len = 0;
    const char *comp = adt_getprop(adt, node, "compatible", &len);
    size_t plen = strlen(prefix);
    if (!comp || !len)
        return false;
    u32 off = 0;
    while (off < len) {
        const char *s = comp + off;
        size_t slen = strnlen(s, len - off);
        if (slen >= plen && !memcmp(s, prefix, plen))
            return true;
        off += (u32)slen + 1U;
    }
    return false;
}

static void tpmg_dma_walk_adt(int *cpath, int depth, u32 *unguarded)
{
    int parent = cpath[depth - 1];
    int child = parent;
    ADT_FOREACH_CHILD(adt, child)
    {
        cpath[depth] = child;
        cpath[depth + 1] = 0;

        bool is_t8110 = adt_is_compatible(adt, child, "dart,t8110");
        bool is_t8020 = adt_is_compatible(adt, child, "dart,t8020");
        bool is_t6000 = adt_is_compatible(adt, child, "dart,t6000");
        bool is_gen3 = adt_is_compatible(adt, child, "dart,gen3");
        const u32 *sart_ver_prop = adt_getprop(adt, child, "sart-version", NULL);
        bool is_sart = (sart_ver_prop != NULL) || adt_is_compatible(adt, child, "sart,t8015");
        bool is_unknown_iommu =
            !is_t8110 && !is_t8020 && !is_t6000 && !is_gen3 && !is_sart &&
            (tpmg_adt_compat_prefix(child, "dart,") || tpmg_adt_compat_prefix(child, "sart,"));

        if (is_gen3 || is_unknown_iommu) {
            (*unguarded)++;
        } else if (is_t8110 || is_t8020 || is_t6000 || is_sart) {
            /*
             * Multi-instance DART nodes (e.g. dart-usb*, dart-ane, dart-isp, dart-ave) list
             * multiple DART blocks in "reg" tagged "TRAD" in the ADT "instance" property,
             * followed by auxiliary DAPF/PMGR regs. Guard every DART instance.
             */
            u32 inst_len = 0;
            const char *inst = adt_getprop(adt, child, "instance", &inst_len);
            bool have_inst = !is_sart && inst && inst_len >= 16 && !(inst_len % 16);
            u32 n_regs = have_inst ? (inst_len / 16U) : (is_t8110 ? 8U : 1U);
            u32 hooked_here = 0;

            for (u32 ri = 0; ri < n_regs; ri++) {
                if (have_inst && memcmp(inst + ri * 16U, "TRAD", 4) != 0)
                    continue;
                u64 pa = 0, sz = 0;
                if (adt_get_reg(adt, cpath, "reg", (int)ri, &pa, &sz) < 0) {
                    if (ri == 0 || have_inst)
                        (*unguarded)++;
                    break;
                }
                if (!have_inst && is_t8110 && ri > 0 && sz < 0xc000)
                    continue;
                if (!pa || (pa & (SZ_16K - 1))) {
                    (*unguarded)++;
                    continue;
                }
                hooked_here++;
                if (tpmg_dma_range_registered(pa, SZ_16K))
                    continue;

                void *guard = NULL;
                enum tpmg_dma_kind kind = TPMG_DMA_NONE;
                u64 *base_ptr = tpmg.n_dma_devs < TPMG_MAX_DMA_DEVS
                                    ? &tpmg.dma_devs[tpmg.n_dma_devs].base
                                    : NULL;
                if (base_ptr) {
                    if (is_t8110) {
                        struct attest_dart_guard *dg = calloc(1, sizeof(*dg));
                        if (dg && attest_dart_guard_init(dg, false, 0, NULL, 0, 0,
                                                         tpmg.dma_scratch[0], tpmg.dma_scratch[1],
                                                         &tpmg_dart_ops, base_ptr) == 0) {
                            attest_dart_guard_set_scratch_l3(dg, tpmg.dma_scratch[2]);
                            guard = dg;
                            kind = TPMG_DMA_DART_T8110;
                        }
                    } else if (is_t8020 || is_t6000) {
                        struct attest_dart_t8020_guard *dg = calloc(1, sizeof(*dg));
                        if (dg && attest_dart_t8020_guard_init(dg, is_t6000, tpmg.dma_scratch[0],
                                                               tpmg.dma_scratch[1], &tpmg_dart_ops,
                                                               base_ptr) == 0) {
                            guard = dg;
                            kind = TPMG_DMA_DART_T8020;
                        }
                    } else {
                        struct attest_sart_guard *sg = calloc(1, sizeof(*sg));
                        if (sg && attest_sart_guard_init(sg, sart_ver_prop ? *sart_ver_prop : 0U,
                                                         &tpmg_dart_ops, base_ptr) == 0) {
                            guard = sg;
                            kind = TPMG_DMA_SART;
                        }
                    }
                }
                if (!tpmg_dma_register(pa, SZ_16K, kind, guard))
                    (*unguarded)++;
            }
            if (have_inst && hooked_here == 0)
                (*unguarded)++;
        }

        const char *name = adt_get_name(adt, child);
        if (name && !strcmp(name, "sgx")) {
            tpmg_dma_hook_uat_region(child, "gpu-region-base", "gpu-region-size", ATTEST_UAT_TTBAT,
                                     true, unguarded);
            tpmg_dma_hook_uat_region(child, "gfx-shared-region-base", "gfx-shared-region-size",
                                     ATTEST_UAT_L1_ROOT, true, unguarded);
            tpmg_dma_hook_uat_region(child, "gfx-shared-l2-region-base",
                                     "gfx-shared-l2-region-size", ATTEST_UAT_L2_TABLE, false,
                                     unguarded);
        }

        if (depth < 6)
            tpmg_dma_walk_adt(cpath, depth + 1, unguarded);
    }
    cpath[depth] = 0;
}

static void tpmg_dma_guards_setup(void)
{
    tpmg.dma_isolated = false;
    if (!tpmg.sep_gate)
        return;

    tpmg.dma_devs = calloc(TPMG_MAX_DMA_DEVS, sizeof(*tpmg.dma_devs));
    u8 *scratch_slab = memalign(SZ_16K, 3 * SZ_16K);
    if (!tpmg.dma_devs || !scratch_slab)
        return;
    for (u32 i = 0; i < 3; i++)
        tpmg.dma_scratch[i] = (u64 *)(scratch_slab + i * SZ_16K);

    static const char *const roots[] = {"/arm-io", "/arm-io-die1", "/arm-io-die2", "/arm-io-die3"};
    u32 unguarded = 0;
    bool found_root = false;
    for (size_t r = 0; r < ARRAY_SIZE(roots); r++) {
        int cpath[8] = {0};
        int armio = adt_path_offset_trace(adt, roots[r], cpath);
        if (armio < 0)
            continue;
        found_root = true;
        int depth = 0;
        while (depth < 6 && cpath[depth])
            depth++;
        if (depth > 0 && depth < 6)
            tpmg_dma_walk_adt(cpath, depth, &unguarded);
    }
    if (!found_root)
        return;

    tpmg.dma_isolated = (tpmg.sep_dart_guard != NULL) && (unguarded == 0);
    printf("TPMG-DMA: devs=%u unguarded=%u iso=%d\n", tpmg.n_dma_devs, unguarded,
           tpmg.dma_isolated ? 1 : 0);
}

static int tpmg_eng_tpm_exec(void *ctx, u8 locality, const u8 *cmd, size_t cmd_len, u8 *rsp_out,
                             size_t rsp_cap, size_t *rsp_len_out)
{
    UNUSED(ctx);
    /* Lock order: tpmg_attest_lock -> tpmg_tis_lock. */
    spin_lock(&tpmg_tis_lock);
    int rc = tpmg_backend_exec(locality, cmd, cmd_len, rsp_out, rsp_cap, rsp_len_out);
    spin_unlock(&tpmg_tis_lock);
    return rc;
}

static int tpmg_eng_sep_oska_exec(void *ctx, const u8 *ool_in, size_t ool_len, u8 *dev_out,
                                  size_t dev_cap, size_t *dev_len_out)
{
    UNUSED(ctx);
    if (!tpmg.sep_gate || !tpmg.sep_mbox)
        return -1;
    /* Lock order: tpmg_attest_lock -> tpmg_sep_lock. */
    spin_lock(&tpmg_sep_lock);
    int rc = attest_sep_channel_oska_exec(tpmg.sep_gate, &tpmg_sep_hw_ops, NULL, ool_in, ool_len,
                                          dev_out, dev_cap, dev_len_out);
    tpmg_sep_sync_rx_irq();
    spin_unlock(&tpmg_sep_lock);
    return rc;
}

static u64 tpmg_eng_now_us(void *ctx)
{
    UNUSED(ctx);
    u64 hz = mrs(CNTFRQ_EL0);
    u64 per_us = hz / 1000000ULL;
    return per_us ? (mrs(CNTPCT_EL0) / per_us) : mrs(CNTPCT_EL0);
}

static const struct attest_engine_ops tpmg_eng_ops = {
    .tpm_exec = tpmg_eng_tpm_exec,
    .sep_oska_exec = tpmg_eng_sep_oska_exec,
    .now_us = tpmg_eng_now_us,
};

static u64 tpmg_attest_now(void *ctx)
{
    UNUSED(ctx);
    return mrs(CNTPCT_EL0);
}

static s64 tpmg_attest_start_refkey(u32 handle, u32 env_ver)
{
    size_t ool_len = 0;
    if (attest_engine_build_create_refkey_ool_for_eng(tpmg.attest_eng, handle, env_ver,
                                                      tpmg.attest_ool_scratch, 4096U,
                                                      &ool_len) != 0)
        return ATTEST_ST_INTERNAL;

    spin_lock(&tpmg_sep_lock);
    s64 st = attest_sep_channel_start(tpmg.sep_gate, &tpmg_sep_hw_ops, NULL,
                                      tpmg.attest_ool_scratch, ool_len, tpmg.attest_refkey, 2048U);
    tpmg_sep_sync_rx_irq();
    spin_unlock(&tpmg_sep_lock);
    attest_memzero_explicit(tpmg.attest_ool_scratch, 4096U);
    if (st == ATTEST_ST_PENDING)
        tpmg.attest_stage = TPMG_ATTEST_REFKEY_WAIT;
    return st;
}

static s64 tpmg_attest_start_oska(void)
{
    spin_lock(&tpmg_sep_lock);
    attest_sep_channel_pump(tpmg.sep_gate, &tpmg_sep_hw_ops, NULL);
    tpmg_sep_sync_rx_irq();
    bool busy = attest_sep_channel_is_busy(tpmg.sep_gate);
    spin_unlock(&tpmg_sep_lock);
    if (busy)
        return ATTEST_ST_BUSY;

    size_t ool_len = 0;
    s64 pst = attest_engine_prepare_oska(tpmg.attest_eng, tpmg.attest_tx_nonce, tpmg.attest_tx,
                                         tpmg.attest_ool_scratch, 4096U, &ool_len);
    if (pst != ATTEST_ST_OK) {
        attest_memzero_explicit(tpmg.attest_ool_scratch, 4096U);
        return pst;
    }

    spin_lock(&tpmg_sep_lock);
    s64 st = attest_sep_channel_start(tpmg.sep_gate, &tpmg_sep_hw_ops, NULL,
                                      tpmg.attest_ool_scratch, ool_len, tpmg.attest_dev_buf,
                                      ATTEST_DEVICE_MAX);
    tpmg_sep_sync_rx_irq();
    spin_unlock(&tpmg_sep_lock);
    attest_memzero_explicit(tpmg.attest_ool_scratch, 4096U);
    if (st == ATTEST_ST_PENDING)
        tpmg.attest_stage = TPMG_ATTEST_OSKA_WAIT;
    else
        attest_memzero_explicit(tpmg.attest_tx, sizeof(*tpmg.attest_tx));
    return st;
}

static void tpmg_attest_get_state(void *ctx, struct attest_state_snapshot *out)
{
    UNUSED(ctx);
    bool sep_capable = false;
    if (tpmg.sep_gate) {
        spin_lock(&tpmg_sep_lock);
        sep_capable = tpmg.sep_gate->guest_sks_designated_seen &&
                      tpmg.sep_gate->guest_sks_out_iova != 0 &&
                      tpmg.sep_gate->guest_sks_out_size != 0;
        spin_unlock(&tpmg_sep_lock);
    }
    /* Fixed lock order: tpmg_attest_lock -> tpmg_tis_lock. */
    spin_lock(&tpmg_tis_lock);
    out->boot_epoch = 1;
    out->key_gen = 1;
    out->pcr_gen = tpmg.pcr_gen;
    /* Fail closed unless full DMA isolation, SEP gate, dart-sep shadow, AK, and SEP bag hold. */
    out->prereqs_met = tpmg_eng_ops.sep_oska_exec != NULL && tpmg.dma_isolated &&
                       tpmg.sep_gate != NULL && tpmg.sep_dart_guard != NULL &&
                       tpmg.attest_eng != NULL && tpmg.attest_eng->ak_ready &&
                       (tpmg.attest_eng->sep_ready || sep_capable);
    spin_unlock(&tpmg_tis_lock);
}

static s64 tpmg_attest_begin_collect(void *ctx, u64 tx_id, const u8 nonce[ATTEST_NONCE_LEN],
                                     const struct attest_state_snapshot *snap)
{
    UNUSED(ctx);
    UNUSED(tx_id);
    if (!tpmg_eng_ops.sep_oska_exec || !snap || !snap->prereqs_met || !tpmg.attest_eng ||
        !tpmg.sep_gate || !tpmg.attest_tx || !tpmg.attest_dev_buf)
        return ATTEST_ST_PREREQ;
    spin_lock(&tpmg_sep_lock);
    attest_sep_channel_pump(tpmg.sep_gate, &tpmg_sep_hw_ops, NULL);
    tpmg_sep_sync_rx_irq();
    bool busy = attest_sep_channel_is_busy(tpmg.sep_gate);
    spin_unlock(&tpmg_sep_lock);
    if (busy)
        return ATTEST_ST_BUSY;
    memcpy(tpmg.attest_tx_nonce, nonce, ATTEST_NONCE_LEN);
    tpmg.attest_stage = TPMG_ATTEST_IDLE;
    tpmg.attest_rk_tried_src = false;
    tpmg.attest_tx_active = true;
    return ATTEST_ST_OK;
}

static s64 tpmg_attest_poll_collect(void *ctx, u64 tx_id, u8 *bundle_out, u32 bundle_cap,
                                    u32 *bundle_len_out)
{
    static u32 fail_logged;
    UNUSED(ctx);
    UNUSED(tx_id);
    if (!tpmg_eng_ops.sep_oska_exec || !tpmg.attest_tx_active || !tpmg.attest_eng ||
        !tpmg.sep_gate || !tpmg.attest_tx || !tpmg.attest_dev_buf)
        return ATTEST_ST_PREREQ;

    if (tpmg.attest_stage == TPMG_ATTEST_IDLE) {
        if (!tpmg.attest_eng->sep_ready) {
            u32 handle = 0, src_handle = 0, env_ver = 0;
            bool ready = false;
            spin_lock(&tpmg_sep_lock);
            attest_sep_channel_pump(tpmg.sep_gate, &tpmg_sep_hw_ops, NULL);
            tpmg_sep_sync_rx_irq();
            if (tpmg.sep_gate->guest_sks_designated_seen &&
                tpmg.sep_gate->guest_sks_out_iova != 0 &&
                tpmg.sep_gate->guest_sks_out_size != 0) {
                handle = tpmg.sep_gate->guest_sks_keybag_handle;
                src_handle = tpmg.sep_gate->guest_sks_source_handle;
                env_ver = tpmg.sep_gate->guest_sks_envelope_ver;
                ready = true;
            }
            spin_unlock(&tpmg_sep_lock);
            if (!ready)
                return ATTEST_ST_PREREQ;
            tpmg.attest_rk_handle = handle;
            tpmg.attest_rk_src_handle = src_handle;
            tpmg.attest_rk_env_ver = env_ver;
            tpmg.attest_rk_tried_src = false;
            return tpmg_attest_start_refkey(handle, env_ver);
        }
        return tpmg_attest_start_oska();
    }

    if (tpmg.attest_stage == TPMG_ATTEST_REFKEY_WAIT) {
        size_t rk_len = 0;
        spin_lock(&tpmg_sep_lock);
        s64 pst = attest_sep_channel_poll(tpmg.sep_gate, &tpmg_sep_hw_ops, NULL, &rk_len);
        tpmg_sep_sync_rx_irq();
        spin_unlock(&tpmg_sep_lock);
        if (pst == ATTEST_ST_PENDING)
            return ATTEST_ST_PENDING;
        if (pst == ATTEST_ST_OK &&
            attest_engine_finish_provision_refkey(tpmg.attest_eng, tpmg.attest_rk_handle,
                                                  tpmg.attest_rk_env_ver, tpmg.attest_refkey, 2048U,
                                                  rk_len) == 0) {
            printf("TPMG-ATTEST: sep refkey provisioned handle=%d env=%u len=%zu\n",
                   (s32)tpmg.attest_rk_handle, tpmg.attest_rk_env_ver,
                   tpmg.attest_eng->el2_refkey_len);
            tpmg.attest_stage = TPMG_ATTEST_IDLE;
            return tpmg_attest_start_oska();
        }
        attest_memzero_explicit(tpmg.attest_refkey, 2048U);
        tpmg.attest_stage = TPMG_ATTEST_IDLE;
        if (!tpmg.attest_rk_tried_src && tpmg.attest_rk_src_handle != 0 &&
            tpmg.attest_rk_src_handle != tpmg.attest_rk_handle) {
            tpmg.attest_rk_tried_src = true;
            tpmg.attest_rk_handle = tpmg.attest_rk_src_handle;
            return tpmg_attest_start_refkey(tpmg.attest_rk_handle, tpmg.attest_rk_env_ver);
        }
        if (fail_logged++ < 8)
            printf("TPMG-ATTEST: sep refkey provision failed handle=%d env=%u st=%lld err=%u "
                   "sks_st=%u\n",
                   (s32)tpmg.attest_rk_handle, tpmg.attest_rk_env_ver, (long long)pst,
                   (unsigned)tpmg.sep_gate->last_el2_err, (unsigned)tpmg.sep_gate->last_el2_status);
        return ATTEST_ST_PREREQ;
    }

    if (tpmg.attest_stage == TPMG_ATTEST_OSKA_WAIT) {
        size_t dev_len = 0;
        spin_lock(&tpmg_sep_lock);
        s64 pst = attest_sep_channel_poll(tpmg.sep_gate, &tpmg_sep_hw_ops, NULL, &dev_len);
        tpmg_sep_sync_rx_irq();
        spin_unlock(&tpmg_sep_lock);
        if (pst == ATTEST_ST_PENDING)
            return ATTEST_ST_PENDING;
        tpmg.attest_stage = TPMG_ATTEST_IDLE;
        if (pst != ATTEST_ST_OK) {
            attest_memzero_explicit(tpmg.attest_tx, sizeof(*tpmg.attest_tx));
            attest_memzero_explicit(tpmg.attest_dev_buf, ATTEST_DEVICE_MAX);
            return ATTEST_ST_INTERNAL;
        }
        s64 bst = attest_engine_finish_bundle(tpmg.attest_tx, tpmg.attest_dev_buf, dev_len,
                                              bundle_out, bundle_cap, bundle_len_out);
        attest_memzero_explicit(tpmg.attest_tx, sizeof(*tpmg.attest_tx));
        attest_memzero_explicit(tpmg.attest_dev_buf, ATTEST_DEVICE_MAX);
        return bst;
    }

    return ATTEST_ST_INTERNAL;
}

static void tpmg_attest_close_tx(void *ctx, u64 tx_id)
{
    UNUSED(ctx);
    UNUSED(tx_id);
    if (tpmg.sep_gate && tpmg.attest_stage != TPMG_ATTEST_IDLE) {
        spin_lock(&tpmg_sep_lock);
        attest_sep_channel_cancel(tpmg.sep_gate, &tpmg_sep_hw_ops, NULL);
        tpmg_sep_sync_rx_irq();
        spin_unlock(&tpmg_sep_lock);
    }
    if (tpmg.attest_stage == TPMG_ATTEST_REFKEY_WAIT && tpmg.attest_eng &&
        !tpmg.attest_eng->sep_ready && tpmg.attest_refkey)
        attest_memzero_explicit(tpmg.attest_refkey, 2048U);
    if (tpmg.attest_tx)
        attest_memzero_explicit(tpmg.attest_tx, sizeof(*tpmg.attest_tx));
    if (tpmg.attest_dev_buf)
        attest_memzero_explicit(tpmg.attest_dev_buf, ATTEST_DEVICE_MAX);
    attest_memzero_explicit(tpmg.attest_tx_nonce, sizeof(tpmg.attest_tx_nonce));
    tpmg.attest_stage = TPMG_ATTEST_IDLE;
    tpmg.attest_tx_active = false;
}

static const struct attest_monitor_ops tpmg_attest_ops = {
    .now_ticks = tpmg_attest_now,
    .get_state = tpmg_attest_get_state,
    .begin_collect = tpmg_attest_begin_collect,
    .poll_collect = tpmg_attest_poll_collect,
    .close_tx = tpmg_attest_close_tx,
};

static void tpmg_attest_setup(void)
{
    if (!tpmg.attest_bounce)
        return;
    tpmg.attest_mon = calloc(1, sizeof(*tpmg.attest_mon));
    tpmg.attest_eng = calloc(1, sizeof(*tpmg.attest_eng));
    tpmg.attest_tx = calloc(1, sizeof(*tpmg.attest_tx));
    tpmg.attest_dev_buf = calloc(1, ATTEST_DEVICE_MAX);
    tpmg.attest_refkey = calloc(1, 2048U);
    tpmg.attest_ool_scratch = calloc(1, 4096U);
    if (!tpmg.attest_mon || !tpmg.attest_eng || !tpmg.attest_tx || !tpmg.attest_dev_buf ||
        !tpmg.attest_refkey || !tpmg.attest_ool_scratch) {
        tpmg.attest_mon = NULL;
        tpmg.attest_eng = NULL;
        tpmg.attest_tx = NULL;
        tpmg.attest_dev_buf = NULL;
        tpmg.attest_refkey = NULL;
        tpmg.attest_ool_scratch = NULL;
        return;
    }
    /* Provision Locality-3 P-256 AK once an EL2 SEP channel is attached; fail closed otherwise. */
    if (tpmg_eng_ops.sep_oska_exec &&
        attest_engine_init(tpmg.attest_eng, &tpmg_eng_ops, NULL, tpmg.backend_ok) != 0)
        attest_engine_init(tpmg.attest_eng, &tpmg_eng_ops, NULL, false);
    tpmg.attest_eng->ool_scratch = tpmg.attest_ool_scratch;
    tpmg.attest_eng->ool_scratch_cap = 4096U;
    if (tpmg.attest_eng->ak_ready)
        tpmg_backend_protect_handle(tpmg.attest_eng->ak_handle);

    u64 seed = mrs(CNTPCT_EL0) ^ ((u64)tpmg.seed[0] << 32) ^ ((u64)tpmg.seed[1] << 40);
    if (attest_monitor_init(tpmg.attest_mon, (u64)tpmg.attest_bounce, tpmg.attest_bounce,
                            mrs(CNTFRQ_EL0), seed, &tpmg_attest_ops, NULL)) {
        tpmg.attest_mon = NULL;
        return;
    }
    printf("TPMG-ATTEST: v1 bounce=0x%lx ak=%d sep=%d\n", (u64)tpmg.attest_bounce,
           tpmg.attest_eng->ak_ready ? 1 : 0, tpmg.attest_eng->sep_ready ? 1 : 0);
    if (tpmg.attest_eng->ak_ready) {
        printf("TPMG-ATTEST: ak_handle=0x%x ak_spki=", tpmg.attest_eng->ak_handle);
        for (size_t i = 0; i < ATTEST_AK_SPKI_LEN; i++)
            printf("%02x", tpmg.attest_eng->ak_spki[i]);
        printf("\n");
    }
}

static int tpmg_build_stage2(void)
{
    hv_pt_init(); /* this CPU's VTCR/VTTBR; tables from the carve-out */
    u64 ipa_end = 1UL << min(vaddr_bits, 41UL);
    if (hv_map_hw(0, 0, ipa_end))
        return -1;

    /* Unmap undecoded low space (< arm-io 0x200000000), space above RAM, and MCC/TZ carveouts:
     * with Stage-1 MMU off + I-cache on, leaving TZ0/TZ2 or empty physical space mapped as
     * Normal memory lets speculative fetches hit them and trigger L2C SErrors (row ub13:
     * L2C_ERR_STS 0x802 ADR 0x3804001fc10b600). */
    if (ram_base >= 0x200000000UL && hv_unmap(0, 0x200000000UL))
        return -1;
    if (ram_base && mem_size_actual) {
        u64 ram_end = ALIGN_UP(ram_base + mem_size_actual, SZ_16K);
        if (ram_end < ipa_end && hv_unmap(ram_end, ipa_end - ram_end))
            return -1;
    }
    for (size_t i = 0; i < mcc_carveout_count; i++) {
        u64 b = ALIGN_DOWN(mcc_carveouts[i].base, SZ_16K);
        u64 e = ALIGN_UP(mcc_carveouts[i].base + mcc_carveouts[i].size, SZ_16K);
        if (e > b && hv_unmap(b, e - b))
            return -1;
        printf("TPMG: stage 2 unmapped TZ carveout [0x%lx, 0x%lx)\n", b, e);
    }

    u64 img = ALIGN_DOWN((u64)_base, SZ_16K), img_end = ALIGN_UP((u64)_end, SZ_16K);
    if (hv_unmap(img, img_end - img) ||
        hv_unmap(tpmg.carve_base, TPMG_CARVE_SIZE)) /* tables are allocated as this runs */
        return -1;

    u64 tis_base = tpmg.tis_base ? tpmg.tis_base : TPM_GUEST_TIS_BASE;
    if (hv_map_hook(tis_base, tpmg_tis_hook, ALIGN_UP(TPMG_TIS_SIZE, SZ_16K)))
        return -1;

#ifdef TPMG_LINUX_DIAG
    {
        int wpath[8];
        u64 wbase = 0;
        if (adt_path_offset_trace(adt, "/arm-io/wdt", wpath) >= 0 &&
            adt_get_reg(adt, wpath, "reg", 0, &wbase, NULL) == 0 && wbase) {
            tpmg_diag_wdt_base = ALIGN_DOWN(wbase, SZ_16K);
            if (!hv_map_hook(tpmg_diag_wdt_base, tpmg_wdt_hook, SZ_16K))
                printf("TPMG-DIAG: hooked WDT page 0x%lx (reg 0x%lx)\n", tpmg_diag_wdt_base, wbase);
        }
    }
#endif

    tpmg_find_rvbars();
    u64 pages[TPMG_MAX_IMPL];
    int npages = 0;
    for (int i = 0; i < tpmg.n_impl; i++) {
        u64 page = ALIGN_DOWN(tpmg.impl[i], SZ_16K);
        bool dup = false;
        for (int j = 0; j < npages; j++)
            dup |= pages[j] == page;
        if (dup)
            continue;
        pages[npages++] = page;
        if (hv_map_hook(page, tpmg_entry_hook, SZ_16K))
            return -1;
    }
    printf("TPMG: stage 2 identity [0, 0x%lx) less aura [0x%lx, 0x%lx) and [0x%lx, 0x%lx); TIS "
           "at 0x%lx; %d RVBAR pages filtered\n",
           ipa_end, img, img_end, tpmg.carve_base, tpmg.carve_base + TPMG_CARVE_SIZE, tis_base,
           npages);
    tpmg_sep_gate_setup(img, img_end - img);
    tpmg_dma_guards_setup();

#ifdef TPMG_DC_CONSOLE
    /* The KIS console channel stays mapped to the guest: on the J413 it is Linux's ttyDC0
     * (channel 0), and an abort on that probe would kill the guest's boot. */
    dockchannel_uart_set_tx_timeout(2);
#endif
    printf("TPMG: carve-out use 0x%lx of 0x%lx bytes\n", tpmg.carve_pos - tpmg.carve_base,
           TPMG_CARVE_SIZE);
#ifdef TPMG_NO_STAGE2
    /* Bisect build: the tables are built (as above) but never installed. */
    printf("TPMG: NO_STAGE2 build: stage 2 built, NOT installed; no TPM node\n");
#else
    /* Each core installs it at its guest entry (nv2_enter_os). */
    nv2_set_l1_stage2_deferred(mrs(VTCR_EL2), mrs(VTTBR_EL2));
    tpmg.vtcr = mrs(VTCR_EL2);
    tpmg.vttbr = mrs(VTTBR_EL2);
#endif
    msr(VTTBR_EL2, 0);
    sysop("isb");
    return 0;
}

/* A stage-2 abort from the guest (nv2_handle_sync). */
static void tpmg_fill_ctx(struct exc_info *ctx, u64 *regs)
{
    memset(ctx, 0, sizeof(*ctx));
    memcpy(ctx->regs, regs, 31 * sizeof(u64));
    ctx->spsr = mrs(SPSR_EL2);
    ctx->elr = mrs(ELR_EL2);
    ctx->esr = mrs(ESR_EL2);
    ctx->far = mrs(FAR_EL2);
    ctx->afsr1 = mrs(AFSR1_EL2);
    ctx->cpu_id = smp_id();
    ctx->mpidr = mrs(MPIDR_EL1);
}

/* The guest's whole register state, for the first abort aura cannot handle. */
static void tpmg_dump_guest(const u64 *regs, const char *why)
{
    printf("TPMG-DUMP: %s: elr2 0x%lx spsr2 0x%lx esr2 0x%lx far2 0x%lx hpfar 0x%lx\n", why,
           mrs(ELR_EL2), mrs(SPSR_EL2), mrs(ESR_EL2), mrs(FAR_EL2), mrs(HPFAR_EL2));
    for (int i = 0; i < 31; i += 4) {
        printf("TPMG-DUMP: x%-2d %016lx", i, regs[i]);
        for (int k = 1; k < 4 && i + k < 31; k++)
            printf(" x%-2d %016lx", i + k, regs[i + k]);
        printf("\n");
    }
    printf("TPMG-DUMP: sp_el1 0x%lx elr1 0x%lx esr1 0x%lx far1 0x%lx spsr1 0x%lx vbar1 0x%lx "
           "sctlr1 0x%lx isr 0x%lx\n",
           mrs(SP_EL1), mrs(SYS_ELR_EL12), mrs(SYS_ESR_EL12), mrs(SYS_FAR_EL12),
           mrs(sys_reg(3, 5, 4, 0, 0)), mrs(SYS_VBAR_EL12), mrs(SYS_SCTLR_EL12),
           mrs(sys_reg(3, 0, 12, 1, 0)) /* ISR_EL1: pending A/I/F */);
    /* The core's error syndrome (as exception.c prints it): L2C_ERR_ADR is the physical address
     * of a failed access behind an SError. Read and cleared, so the next one is fresh. */
    if (cpu_features && cpu_features->apple_sysregs_unlocked) {
        u64 l2s = mrs(SYS_IMP_APL_L2C_ERR_STS);
        printf("TPMG-DUMP: L2C_ERR_STS 0x%lx ADR 0x%lx INF 0x%lx %sLSU_ERR_STS 0x%lx FED_ERR_STS "
               "0x%lx MMU_ERR_STS 0x%lx\n",
               l2s, mrs(SYS_IMP_APL_L2C_ERR_ADR), mrs(SYS_IMP_APL_L2C_ERR_INF),
               is_ecore() ? "E_" : "",
               is_ecore() ? mrs(SYS_IMP_APL_E_LSU_ERR_STS) : mrs(SYS_IMP_APL_LSU_ERR_STS),
               is_ecore() ? mrs(SYS_IMP_APL_E_FED_ERR_STS) : mrs(SYS_IMP_APL_FED_ERR_STS),
               cpu_features->fast_ipi
                   ? (is_ecore() ? mrs(SYS_IMP_APL_E_MMU_ERR_STS) : mrs(SYS_IMP_APL_MMU_ERR_STS))
                   : 0UL);
        msr(SYS_IMP_APL_L2C_ERR_STS, l2s);
    } else {
        printf("TPMG-DUMP: Apple error registers locked\n");
    }
#ifdef TPMG_DC_CONSOLE
    tpmg_kis_flush();
#endif
}

bool tpmg_s2_abort(u64 *regs, bool instruction)
{
    u64 esr = mrs(ESR_EL2), far = mrs(FAR_EL2), elr = mrs(ELR_EL2);
    u64 ipa = ((mrs(HPFAR_EL2) & GENMASK(43, 4)) << 8) | (far & 0x3fff);
    u64 img = ALIGN_DOWN((u64)_base, SZ_16K), img_end = ALIGN_UP((u64)_end, SZ_16K);
    bool aura = (ipa >= img && ipa < img_end) || tpmg_in_carve(ipa);
    static u32 reports;

    if (tpmg_cr)
        tpmg_cr->n_s2abort++;
#ifdef TPMG_LINUX_DIAG
    __atomic_add_fetch(&tpmg_diag_s2, 1, __ATOMIC_RELAXED);
#endif

    if (!instruction && !aura) {
        /*
         * Guest cache maintenance (DC CVAC / DC CIVAC / DC CVAU) on a Stage-2 hooked page
         * (e.g. GPU UAT TTBAT / pagetables) sets ESR.CM=1 with WnR=1 and is not a load/store.
         * Clean+invalidate the cache line safely on hooked guest RAM and advance ELR.
         */
        if (esr & ESR_ISS_DABORT_CM) {
            u64 pte = hv_pt_walk(ipa);
            if (pte && !(pte & PTE_VALID)) {
                if (ram_base && mem_size_actual && ipa >= ram_base &&
                    ipa < ram_base + mem_size_actual) {
                    dc_civac_range((void *)ALIGN_DOWN(ipa, 64), 64);
                    sysop("dsb sy");
                }
                msr(ELR_EL2, elr + 4);
                return true;
            }
        }
        struct exc_info ctx;
        tpmg_fill_ctx(&ctx, regs);
        if (hv_handle_dabort(&ctx)) {
            memcpy(regs, ctx.regs, 31 * sizeof(u64));
            msr(ELR_EL2, ctx.elr + 4);
            return true;
        }
        /* A valid block the walk still refuses (a range register that does not take a block
         * over it, as CTRR does on later SoCs): map that block with pages, once, and retry. */
        static u64 split[16];
        static u32 nsplit;
        u64 blk = ALIGN_DOWN(ipa, SZ_32M);
        bool done = false;
        for (u32 i = 0; i < nsplit; i++)
            done |= split[i] == blk;
        if (hv_pt_is_ram(ipa) && !done && nsplit < ARRAY_SIZE(split)) {
            split[nsplit++] = blk;
            hv_pt_split_block(blk);
            __asm__ volatile("tlbi vmalls12e1is" ::: "memory");
            sysop("dsb ish");
            sysop("isb");
            printf("TPMG: block 0x%lx remapped with pages after a refused walk\n", blk);
            return true;
        }
    }

    if (!reports)
        tpmg_dump_guest(regs, "first unhandled guest abort");
    if (reports++ < 16) {
        printf("TPMG: guest %s abort at ipa 0x%lx (%s) pc 0x%lx esr 0x%lx: external abort to the "
               "guest\n",
               instruction ? "instruction" : "data", ipa, aura ? "aura's memory" : "unhandled", elr,
               esr);
#ifdef TPMG_DC_CONSOLE
        tpmg_kis_flush();
#endif
    }
    /*
     * An abort storm: the same access faulting again and again (row a1v11: 102k times in 50 s, its
     * own exception handler faulting on the same load). End it: with the sampler, stop the guest
     * and hand off with the record; without it, reset after a dump.
     */
    static u64 storm_elr, storm_far;
    static u32 storm_n;
    if (elr == storm_elr && far == storm_far) {
        if (++storm_n == 64) {
            tpmg_dump_guest(regs, "abort storm (64 x the same access)");
#ifdef TPMG_SAMPLE
            tpmg_sample_stop(regs, "abort storm (64 x the same guest access)");
#else
            tpmg_fail("abort storm in the guest");
#endif
        }
    } else {
        storm_elr = elr;
        storm_far = far;
        storm_n = 0;
    }
    /* What the hardware does for a bus error: a synchronous external abort at the guest's EL. */
    if ((mrs(SPSR_EL2) & 0xc) == 0)
        return false; /* from its EL0: nv2_handle_sync hands those to the OS before this */
    u64 iss = instruction ? 0x10 : (0x10 | (esr & ESR_ISS_DABORT_WnR));
    u64 ec = instruction ? 0x21 : 0x25; /* abort taken without a change of EL */
    nv2_inject_guest((ec << 26) | ESR_IL | iss, far);
    return true;
}

/* ---- exceptions from the guest (tpm_guest_asm.S) ---- */
#ifdef TPMG_TRAP_SW
/*
 * A trapped DC ISW/CSW/CISW from the guest (HCR.TSW). By set/way at EL1 an invalidate would drop
 * aura's own dirty lines too (the hardware upgrades it to clean+invalidate only under conditions
 * the guest does not control), so, as KVM does, aura does one clean+invalidate of everything at
 * the first operation of a burst and treats the rest of the burst as done.
 */
static bool tpmg_sw_op(u64 esr)
{
    u32 iss = esr & 0x3ffc1f; /* Op0, Op2, Op1, CRn, CRm, direction (not Rt) */
    if (iss != 0x141c0c && iss != 0x141c14 && iss != 0x141c1c)
        return false;
    static u64 last;
    u64 now = mrs(CNTPCT_EL0);
    if (!tpmg_sw_ops++ || now - last > mrs(CNTFRQ_EL0) / 1000) {
        dcsw_op_all(DCSW_OP_DCCISW);
        tpmg_sw_flushes++;
    }
    last = now;
    return true;
}
#endif

void tpmg_exc_lower_sync(u64 *regs)
{
    u64 esr = mrs(ESR_EL2), elr = mrs(ELR_EL2), spsr = mrs(SPSR_EL2);

#ifdef TPMG_TRAP_SW
    if ((esr >> 26) == 0x18 && tpmg_sw_op(esr)) {
        msr(ELR_EL2, elr + 4);
        return;
    }
#endif

#ifdef TPMG_SMOKE
    if (sm.active && smoke_sync(regs))
        return;
#endif
#ifdef TPMG_SAMPLE
    tpmg_sample_trap(esr, elr);
#endif
    if (tpmg_cr) {
        if (!tpmg_cr->n_sync++)
            tpmg_crumb(CP_FIRST_TRAP);
        tpmg_cr->last_esr = esr;
        tpmg_cr->last_elr = elr;
        tpmg_cr->last_far = mrs(FAR_EL2);
        tpmg_cr->last_spsr = spsr;
        tpmg_crumb_flush();
    }
#ifdef TPMG_DC_CONSOLE
    static u32 traced;
    if (traced < 400 && (spsr & 0xc) && (esr >> 26) != 0x16) {
        traced++;
        printf("TPMG-TRAP %u c%d esr 0x%lx elr 0x%lx far 0x%lx\n", traced, smp_id(), esr, elr,
               mrs(FAR_EL2));
    }
#ifdef TPMG_LINUX_DIAG
    {
        int cid = smp_id();
        u32 idx = __atomic_fetch_add(&tpmg_diag_ring_head, 1, __ATOMIC_RELAXED) & 15;
        tpmg_diag_ring[idx].ts = mrs(CNTPCT_EL0);
        tpmg_diag_ring[idx].esr = esr;
        tpmg_diag_ring[idx].elr = elr;
        tpmg_diag_ring[idx].spsr = spsr;
        tpmg_diag_ring[idx].far = mrs(FAR_EL2);
        tpmg_diag_ring[idx].cpu = cid;
        __atomic_add_fetch(&tpmg_diag_traps, 1, __ATOMIC_RELAXED);
        tpmg_diag_last_esr = esr;
        tpmg_diag_last_elr = elr;
        tpmg_diag_last_cpu = cid;
        if (cid >= 0 && cid < MAX_CPUS) {
            tpmg_diag_cpu_traps[cid]++;
            tpmg_diag_cpu_t[cid] = mrs(CNTPCT_EL0);
            tpmg_diag_cpu_esr[cid] = esr;
            tpmg_diag_cpu_elr[cid] = elr;
            tpmg_diag_cpu_spsr[cid] = spsr;
        }
        if ((spsr & 0xc) == 0) {
            u64 n = __atomic_add_fetch(&tpmg_diag_el0, 1, __ATOMIC_RELAXED);
            if (!tpmg_diag_linux_t0)
                tpmg_diag_linux_t0 = mrs(CNTPCT_EL0);
            if (n <= 16) {
                printf("TPMG-EL0 #%lu c%d esr=0x%lx elr=0x%lx far=0x%lx spsr=0x%lx\n", n, cid, esr,
                       elr, mrs(FAR_EL2), spsr);
            }
        }
        if ((esr >> 26) == 0x1a) {
            u64 ern = __atomic_add_fetch(&tpmg_diag_eret_slow, 1, __ATOMIC_RELAXED);
            if (ern <= 16)
                printf("TPMG-ERET-SLOW #%lu c%d esr=0x%lx elr=0x%lx spsr12=0x%lx elr12=0x%lx\n",
                       ern, cid, esr, elr, mrs(SYS_SPSR_EL12), mrs(SYS_ELR_EL12));
        }
    }
#endif
#endif
    if (nv2_handle_sync(regs))
        return;
    static u32 reports;
    if (tpmg_cr) {
        tpmg_cr->n_unhandled++;
        tpmg_cr->unh_esr = esr;
        tpmg_cr->unh_elr = elr;
        tpmg_crumb_flush();
    }
#ifdef TPMG_SMOKE
    if (sm.active) {
        sm.unh_esr = esr;
        sm.unh_elr = elr;
    }
#endif
    if (reports++ < 16) {
        printf("TPMG: unhandled trap from the guest esr 0x%lx elr 0x%lx spsr 0x%lx: UNDEF to the "
               "guest\n",
               esr, elr, spsr);
#ifdef TPMG_DC_CONSOLE
        tpmg_kis_flush();
#endif
    }
    if ((spsr & 0xc) == 0) {
        exc_sync(regs); /* nothing better to do with its EL0 */
        return;
    }
    nv2_inject_guest(ESR_IL, 0);
}

/* aura's own synchronous exception or SError at EL2 while the guest runs: note it, then the usual
 * report (exc_sync / exc_serr). */
void tpmg_exc_cur_sync(u64 *regs)
{
    if (tpmg_cr) {
        tpmg_cr->n_aura_fault++;
        tpmg_cr->fault_esr = mrs(ESR_EL2);
        tpmg_cr->fault_elr = mrs(ELR_EL2);
        tpmg_cr->fault_far = mrs(FAR_EL2);
        tpmg_crumb_flush();
    }
    printf("TPMG: aura EL2 sync fault esr 0x%lx elr 0x%lx far 0x%lx\n", mrs(ESR_EL2), mrs(ELR_EL2),
           mrs(FAR_EL2));
#ifdef TPMG_DC_CONSOLE
    tpmg_kis_flush();
#endif
    exc_sync(regs);
}

void tpmg_exc_cur_serr(u64 *regs)
{
    if (tpmg_cr) {
        tpmg_cr->n_aura_fault++;
        tpmg_cr->fault_esr = 0xe5e5e5e5;
        tpmg_cr->fault_elr = mrs(ELR_EL2);
        tpmg_crumb_flush();
    }
    printf("TPMG: aura EL2 SError esr 0x%lx elr 0x%lx\n", mrs(ESR_EL2), mrs(ELR_EL2));
#ifdef TPMG_DC_CONSOLE
    tpmg_kis_flush();
#endif
    exc_serr(regs);
}

void tpmg_exc_lower_irq(u64 *regs)
{
    if (!nv2_handle_async(regs, 1))
        exc_irq(regs);
}

void tpmg_exc_lower_fiq(u64 *regs)
{
#ifdef TPMG_SAMPLE
    if (tpmg_sample_fiq(regs))
        return;
#endif
#ifdef TPMG_SMOKE
    if (sm.active && (mrs(CNTP_CTL_EL0) & 4)) {
#ifdef TPMG_SMOKE_UBOOT
        ub_timeout(regs);
#else
        smoke_recover(regs, "timed out", 0, 0, mrs(ELR_EL2));
#endif
        return;
    }
#endif
    if (!nv2_handle_async(regs, 2))
        exc_fiq(regs);
}

void tpmg_exc_lower_serr(u64 *regs)
{
#ifdef TPMG_SMOKE
    if (sm.active) {
        sm.end_esr = mrs(ESR_EL2);
        sm.end_elr = mrs(ELR_EL2);
#ifdef TPMG_SMOKE_UBOOT
        tpmg_dump_guest(regs, "SError from the guest (HCR.AMO)");
        ub_end(regs, "SError (taken to aura)", -1);
#else
        smoke_end("SError");
#endif
        return;
    }
#endif
#ifdef TPMG_SAMPLE
    tpmg_sample_serr(regs);
#endif
#ifdef TPMG_TRAP_SERR
    tpmg_dump_guest(regs, "SError from the guest (HCR.AMO)");
#endif
    if (!nv2_handle_async(regs, 3))
        exc_serr(regs);
}

/* ---- PSCI ----
 * The guest's CPUs come and go through PSCI over SMC (HCR.TSC), never spin-table: a release
 * address would be aura's own memory, and a core started by the guest would start in aura anyway.
 * Secondaries wait in tpmg_cpu_park() at EL2 with aura's MMU on.
 */
#define PSCI_VERSION         0x84000000
#define PSCI_CPU_SUSPEND     0x84000001
#define PSCI_CPU_SUSPEND64   0xc4000001
#define PSCI_CPU_OFF         0x84000002
#define PSCI_CPU_ON          0x84000003
#define PSCI_CPU_ON64        0xc4000003
#define PSCI_AFFINITY_INFO   0x84000004
#define PSCI_AFFINITY_INFO64 0xc4000004
#define PSCI_MIGRATE_INFO    0x84000006
#define PSCI_SYSTEM_OFF      0x84000008
#define PSCI_SYSTEM_RESET    0x84000009
#define PSCI_FEATURES        0x8400000a
#define SMCCC_VERSION        0x80000000
#define SMCCC_ARCH_FEATURES  0x80000001

#define PSCI_SUCCESS          0
#define PSCI_NOT_SUPPORTED    (-1)
#define PSCI_INVALID_PARAMS   (-2)
#define PSCI_ALREADY_ON       (-4)
#define PSCI_ON_PENDING       (-5)
#define PSCI_INVALID_ADDRESS  (-9)
#define PSCI_INTERNAL_FAILURE (-6)

enum { CPU_OFF = 0, CPU_ON = 1, CPU_ON_PENDING = 2, CPU_IN_AURA = 3 };

static struct {
    volatile u32 state;
    volatile u64 entry, ctx;
} ALIGNED(64) tpmg_cpus[MAX_CPUS];

static u8 tpmg_boot_park_stack[SZ_16K] ALIGNED(64);

static void tpmg_enter_cpu(u64 entry, u64 ctx) __attribute__((noreturn));
static void tpmg_enter_cpu(u64 entry, u64 ctx)
{
    msr(VBAR_EL2, tpmg_vectors);
    sysop("isb");
    nv2_enter_os(entry, ctx, 0, 0);
}

static void tpmg_cpu_park(int cpu)
{
    tpmg_cpus[cpu].state = CPU_OFF;
    sysop("dsb sy");
    while (1) {
#ifdef TPMG_LINUX_DIAG
        u64 next_hb = 0;
        u32 hb_n = 0;
        while (tpmg_cpus[cpu].state != CPU_ON_PENDING) {
            if (cpu == 7 && tpmg_live && tpmg_diag_linux_t0 && hb_n < 16) {
                u64 now = mrs(CNTPCT_EL0), freq = mrs(CNTFRQ_EL0);
                if (!next_hb)
                    next_hb = now + 2 * freq;
                if ((s64)(now - next_hb) >= 0) {
                    next_hb = now + 2 * freq;
                    hb_n++;
#ifdef TPMG_DC_CONSOLE
                    /* Flush any buffered Linux ttyDC0 output before our heartbeat! */
                    tpmg_kis_flush();
#endif
                    u64 ms = (now - tpmg_diag_linux_t0) / (freq / 1000);
                    u64 wb = tpmg_diag_wdt_base;
                    u32 wc = wb ? read32(wb + 0x10) : 0;
                    u32 wa = wb ? read32(wb + 0x14) : 0;
                    u32 wctl = wb ? read32(wb + 0x1c) : 0;
                    u32 w2c = wb ? read32(wb + 0x20) : 0;
                    u32 w2ctl = wb ? read32(wb + 0x2c) : 0;
                    printf("\nTPMG-WATCH #%u +%lums traps=%lu el0=%lu erets=%lu s2=%lu tis=%lu "
                           "wdt=%x/%x/%x wd2=%x/%x\n",
                           hb_n, ms, tpmg_diag_traps, tpmg_diag_el0, tpmg_diag_eret_slow,
                           tpmg_diag_s2, tpmg_diag_tis, wc, wa, wctl, w2c, w2ctl);
                    for (int i = 0; i < 7; i++) {
                        u64 dt_ms = tpmg_diag_cpu_t[i] > tpmg_diag_linux_t0
                                        ? (tpmg_diag_cpu_t[i] - tpmg_diag_linux_t0) / (freq / 1000)
                                        : 0;
                        printf("  c%d: n=%lu +%lums esr=%lx elr=%lx spsr=%lx\n", i,
                               tpmg_diag_cpu_traps[i], dt_ms, tpmg_diag_cpu_esr[i],
                               tpmg_diag_cpu_elr[i], tpmg_diag_cpu_spsr[i]);
                    }
                    if (hb_n == 3 || hb_n == 6) {
                        u32 h = tpmg_diag_ring_head;
                        for (u32 k = 0; k < 16; k++) {
                            u32 idx = (h - 16 + k) & 15;
                            u64 rms =
                                tpmg_diag_ring[idx].ts >= tpmg_diag_linux_t0
                                    ? (tpmg_diag_ring[idx].ts - tpmg_diag_linux_t0) / (freq / 1000)
                                    : 0;
                            printf("  RING[%u] +%lums c%d esr=%lx elr=%lx spsr=%lx far=%lx\n", k,
                                   rms, tpmg_diag_ring[idx].cpu, tpmg_diag_ring[idx].esr,
                                   tpmg_diag_ring[idx].elr, tpmg_diag_ring[idx].spsr,
                                   tpmg_diag_ring[idx].far);
                        }
                    }
#ifdef TPMG_DC_CONSOLE
                    tpmg_kis_flush();
#endif
                }
            } else {
                sysop("wfe");
            }
        }
#else
        while (tpmg_cpus[cpu].state != CPU_ON_PENDING)
            sysop("wfe");
#endif
        sysop("dmb sy");
        u64 entry = tpmg_cpus[cpu].entry, ctx = tpmg_cpus[cpu].ctx;
        tpmg_cpus[cpu].state = CPU_ON;
        sysop("dsb sy");
        if (tpmg_cr) {
            __atomic_add_fetch(&tpmg_cr->cpu_on_count, 1, __ATOMIC_RELAXED);
            tpmg_crumb(CP_FIRST_CPU_ON);
        }
        tpmg_enter_cpu(entry, ctx);
    }
}

static void tpmg_cpu_park_fn(int cpu)
{
    tpmg_cpu_park(cpu);
}

/* First parking, from aura's own secondary loop (smp_call4), MMU still off. */
static u64 tpmg_secondary_first_park(u64 a, u64 b, u64 c, u64 d)
{
    UNUSED(a);
    UNUSED(b);
    UNUSED(c);
    UNUSED(d);
    mmu_init_secondary_local();
    tpmg_cpu_park(smp_id());
}

static int tpmg_cpu_for_mpidr(u64 mpidr)
{
    mpidr &= 0xffffff;
    for (int i = 0; i < MAX_CPUS; i++)
        if ((smp_is_alive(i) || i == boot_cpu_idx) && (smp_get_mpidr(i) & 0xffffff) == mpidr)
            return i;
    return -1;
}

static bool tpmg_guest_addr(u64 a)
{
    u64 img = ALIGN_DOWN((u64)_base, SZ_16K), img_end = ALIGN_UP((u64)_end, SZ_16K);
    return a && !(a >= img && a < img_end) && !tpmg_in_carve(a);
}

#ifdef TPMG_SAMPLE
static void tpmg_sample_linux_reached(void);
/* A core TPMG_SAMPLE left in aura's own secondary loop (smp_call4), started by PSCI CPU_ON. */
static u64 tpmg_cpu_on_from_aura(u64 entry, u64 ctx, u64 c, u64 d)
{
    UNUSED(c);
    UNUSED(d);
    mmu_init_secondary_local();
    tpmg_cpus[smp_id()].state = CPU_ON;
    sysop("dsb sy");
    tpmg_enter_cpu(entry, ctx);
}
#endif

static s64 tpmg_psci_cpu_on(u64 mpidr, u64 entry, u64 ctx)
{
    int cpu = tpmg_cpu_for_mpidr(mpidr);
    s64 ret;

    if (cpu < 0)
        return PSCI_INVALID_PARAMS;
    if (!tpmg_guest_addr(entry))
        return PSCI_INVALID_ADDRESS;
    spin_lock(&tpmg_psci_lock);
    switch (tpmg_cpus[cpu].state) {
        case CPU_ON:
            ret = PSCI_ALREADY_ON;
            break;
        case CPU_ON_PENDING:
            ret = PSCI_ON_PENDING;
            break;
#ifdef TPMG_SAMPLE
        case CPU_IN_AURA:
            tpmg_sample_linux_reached();
            tpmg_cpus[cpu].state = CPU_ON_PENDING;
            ret = smp_call4(cpu, tpmg_cpu_on_from_aura, entry, ctx, 0, 0) ? PSCI_INTERNAL_FAILURE
                                                                          : PSCI_SUCCESS;
            break;
#endif
        default:
            tpmg_cpus[cpu].entry = entry;
            tpmg_cpus[cpu].ctx = ctx;
            sysop("dmb sy");
            tpmg_cpus[cpu].state = CPU_ON_PENDING;
            sysop("dsb sy");
            sysop("sev");
            ret = PSCI_SUCCESS;
            break;
    }
    spin_unlock(&tpmg_psci_lock);
    return ret;
}

static s64 tpmg_psci_features(u64 fn)
{
    switch (fn) {
        case PSCI_VERSION:
        case PSCI_CPU_SUSPEND:
        case PSCI_CPU_SUSPEND64:
        case PSCI_CPU_OFF:
        case PSCI_CPU_ON:
        case PSCI_CPU_ON64:
        case PSCI_AFFINITY_INFO:
        case PSCI_AFFINITY_INFO64:
        case PSCI_MIGRATE_INFO:
        case PSCI_SYSTEM_OFF:
        case PSCI_SYSTEM_RESET:
        case PSCI_FEATURES:
        case SMCCC_VERSION:
            return PSCI_SUCCESS;
        default:
            return PSCI_NOT_SUPPORTED;
    }
}

extern void tpmg_wfi_el2(u64 hcr_wfi, u64 hcr_orig);

static void tpmg_safe_wfi(void)
{
    if (cpu_features && cpu_features->apple_sysregs_unlocked)
        reg_mask(SYS_IMP_APL_CYC_OVRD,
                 CYC_OVRD_FIQ_MODE_MASK | CYC_OVRD_IRQ_MODE_MASK | CYC_OVRD_WFI_MODE_MASK |
                     CYC_OVRD_DISABLE_WFI_RET,
                 CYC_OVRD_FIQ_MODE(0) | CYC_OVRD_IRQ_MODE(0) | CYC_OVRD_WFI_MODE(2));
    /* Route IRQ/FIQ to EL2 (masked by PSTATE.IF) across M4+ GPR-clearing WFI via EL2 stack. */
    u64 hcr = mrs(HCR_EL2);
    tpmg_wfi_el2(hcr | HCR_IMO | HCR_FMO, hcr);
}

bool tpmg_handle_wfi(void)
{
    tpmg_safe_wfi();
    msr(ELR_EL2, mrs(ELR_EL2) + 4);
    return true;
}

bool tpmg_psci_smc(u64 *regs)
{
    u64 fn = regs[0] & 0xffffffff;
    static u32 ons;

    if (tpmg_cr && !tpmg_cr->n_psci++)
        tpmg_crumb(CP_FIRST_PSCI);

    /* An SMC32 call passes 32-bit arguments; the upper halves are not the caller's. */
    if (!(fn & BIT(30))) {
        regs[1] = (u32)regs[1];
        regs[2] = (u32)regs[2];
        regs[3] = (u32)regs[3];
    }
    msr(ELR_EL2, mrs(ELR_EL2) + 4);

    if (regs[0] >= ATTEST_SMC_INFO && regs[0] <= ATTEST_SMC_CLOSE) {
        spin_lock(&tpmg_attest_lock);
        if (tpmg.attest_mon) {
            if (tpmg.attest_bounce) {
                dc_civac_range(tpmg.attest_bounce, ATTEST_PAGE_SIZE);
                sysop("dsb sy");
            }
            attest_monitor_call(tpmg.attest_mon, regs);
            if (tpmg.attest_bounce) {
                dc_civac_range(tpmg.attest_bounce, ATTEST_PAGE_SIZE);
                sysop("dsb sy");
            }
        } else {
            regs[0] = (u64)ATTEST_ST_PREREQ;
            regs[1] = regs[2] = regs[3] = 0;
        }
        spin_unlock(&tpmg_attest_lock);
        return true;
    }

    switch (fn) {
        case PSCI_VERSION:
            regs[0] = (1 << 16) | 1; /* 1.1 */
            break;
        case SMCCC_VERSION:
            regs[0] = (1 << 16) | 1; /* 1.1 */
            break;
        case PSCI_FEATURES:
            regs[0] = tpmg_psci_features(regs[1] & 0xffffffff);
            break;
        case PSCI_MIGRATE_INFO:
            regs[0] = 2; /* no trusted OS */
            break;
        case PSCI_CPU_ON:
        case PSCI_CPU_ON64:
#ifdef TPMG_LINUX_DIAG
            if (!tpmg_diag_linux_t0)
                tpmg_diag_linux_t0 = mrs(CNTPCT_EL0);
#endif
            regs[0] = tpmg_psci_cpu_on(regs[1], regs[2], regs[3]);
            if (ons++ < 32)
                printf("TPMG: PSCI CPU_ON 0x%lx -> %ld\n", regs[1], (s64)regs[0]);
            break;
        case PSCI_AFFINITY_INFO:
        case PSCI_AFFINITY_INFO64: {
            int cpu = tpmg_cpu_for_mpidr(regs[1]);
            if (regs[2] || cpu < 0)
                regs[0] = PSCI_INVALID_PARAMS;
            else
                regs[0] = tpmg_cpus[cpu].state == CPU_ON           ? 0
                          : tpmg_cpus[cpu].state == CPU_ON_PENDING ? 2
                                                                   : 1;
            break;
        }
        case PSCI_CPU_SUSPEND:
        case PSCI_CPU_SUSPEND64:
#ifdef TPMG_LINUX_DIAG
        {
            static u32 susp_logged;
            if (susp_logged < 8) {
                susp_logged++;
                printf("TPMG-PSCI: CPU_SUSPEND #%u c%d state=0x%lx\n", susp_logged, smp_id(),
                       regs[1]);
#ifdef TPMG_DC_CONSOLE
                tpmg_kis_flush();
#endif
            }
        }
#endif
            /* Every state is a standby: a pending interrupt for the guest ends the WFI. */
            tpmg_safe_wfi();
            regs[0] = PSCI_SUCCESS;
            break;
        case PSCI_CPU_OFF: {
            int cpu = smp_id();
            printf("TPMG: PSCI CPU_OFF cpu%d\n", cpu);
            u64 sp = cpu == boot_cpu_idx ? (u64)tpmg_boot_park_stack + sizeof(tpmg_boot_park_stack)
                                         : (u64)smp_secondary_stack(cpu) + SECONDARY_STACK_SIZE;
            tpmg_switch_stack(sp, tpmg_cpu_park_fn, cpu);
        }
        case PSCI_SYSTEM_OFF:
        case PSCI_SYSTEM_RESET:
            /* No power-off path in P1: a reset is the safe end of both (Linux powers off through
             * the SMC driver, which runs before PSCI's handler). */
            printf("TPMG: PSCI system %s: resetting the SoC\n",
                   fn == PSCI_SYSTEM_OFF ? "off" : "reset");
#ifdef TPMG_DC_CONSOLE
            tpmg_kis_flush();
#endif
            reboot();
        default:
            regs[0] = PSCI_NOT_SUPPORTED;
            break;
    }
    return true;
}

/* ---- time-boxed real guest (TPMG_SAMPLE builds) ----
 * The real guest (U-Boot, stage 2 on) runs under aura's EL2 timer (HCR.FMO for it): every second
 * aura samples where it is; when it has not moved for a second, or after TPMG_SAMPLE_MAX_S, aura
 * stops it, puts EL2 back as production had it, copies pristine U-Boot and its tree back from the
 * carve-out and hands off at EL2 as production does, with the record in /chosen/aurora,tpmg-sample
 * (and its ring). The first PSCI CPU_ON (Linux bringing CPUs up) ends the sampling instead: the
 * boot then goes on under the monitor.
 */
#ifdef TPMG_SAMPLE
#ifndef TPMG_SAMPLE_MAX_S
#define TPMG_SAMPLE_MAX_S 8
#endif
/* The first sample (ms after the entry); with TPMG_SAMPLE_BUDGET_MS the first sample at or past
 * the budget stops the guest whatever it is doing. */
#ifndef TPMG_SAMPLE_FIRST_MS
#define TPMG_SAMPLE_FIRST_MS 1000
#endif
#ifndef TPMG_SAMPLE_BUDGET_MS
#define TPMG_SAMPLE_BUDGET_MS 0
#endif
/*
 * Out-of-band result: at the stop aura first re-arms the watchdog with a fuse whose length says
 * where the guest was. If the production hand-off then fails, the Mac resets after that fuse
 * instead of the trial watchdog's 178 s, and the time until it is back on production tells the
 * bucket: pre-relocation U-Boot 75 s, relocated U-Boot 110 s, anything else 145 s; a sampler that
 * never fired leaves the 178 s trial watchdog. A production boot that reaches Linux takes the
 * watchdog over.
 */
#ifdef TPMG_UB_MAP
/*
 * With the map of the U-Boot build (TPMG_UB_MAP) the fuse is finer: 60 + 10 k s, k = the function
 * family of the pc in pre-relocation U-Boot (0-7, TPMG_UB_FAM_NAMES), 8 = relocated U-Boot,
 * 9 = outside U-Boot; 165 s = this U-Boot is not the map's build (no position).
 */
#define SAMPLE_FUSE_BASE_S     60
#define SAMPLE_FUSE_STEP_S     10
#define SAMPLE_FUSE_MISMATCH_S 165
#endif
#define SAMPLE_FUSE_EARLY_S 75
#define SAMPLE_FUSE_UBOOT_S 110
#define SAMPLE_FUSE_OTHER_S 145
#define SAMPLE_TRAPS        64

void __real_mmu_shutdown(void);

static struct {
    bool active;
    int n;
    u64 t0, prev_pc, prev_hash;
    int ub_mismatches; /* TPMG_UB_MAP: site words of the map this U-Boot does not have */
    u64 trap_ring[SAMPLE_TRAPS][2];
    u32 trap_head;
    u64 traps, serrors, aborts, smcs;
    struct {
        u64 ms, pc, spsr, elr1, esr1, far1, sctlr1, ttbr0, tcr1, vbar1, x30, traps;
    } s[TPMG_SAMPLE_MAX_S + 1];
    u8 *uboot;
    u64 uboot_size;
    void *dt;
    /* EL2 as production had it before the guest entry */
    u64 hcr, cptr, cnthctl, cntvoff, mdcr, hacr, hstr, vpidr, vmpidr, hfgr, hfgw, hfgi, hdfgr,
        hdfgw, vtcr, vbar, sctlr12, cpacr12, vbar12;
} sp;

static char sp_text[8192];
static u32 sp_len;

static void sample_line(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
static void sample_line(const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(sp_text + sp_len, sizeof(sp_text) - sp_len, fmt, ap);
    va_end(ap);
    if (n > 0)
        sp_len = min(sp_len + n, (u32)sizeof(sp_text) - 1);
}

static void tpmg_sample_prepare(void)
{
    const u8 *img = (const u8 *)tpmg.os_entry;
    u64 image_size = 0;

    if (!memcmp(img + 0x38, "ARM\x64", 4))
        memcpy(&image_size, img + 0x10, sizeof(image_size));
    if (!image_size || image_size > (64UL << 20))
        image_size = tpmg.payload_size;
    sp.uboot_size = image_size;
    sp.uboot = memalign(SZ_16K, image_size); /* the carve-out: the guest cannot touch it */
    sp.dt = memalign(SZ_16K, fdt_totalsize(tpmg.os_dt));
    if (sp.uboot)
        memcpy(sp.uboot, img, image_size);
#ifdef TPMG_UB_MAP
    sp.ub_mismatches =
        sp.uboot ? tpmg_ub_mismatches(sp.uboot, min(image_size, (u64)TPMG_UB_TEXT_END)) : -1;
#endif
    if (sp.dt)
        memcpy(sp.dt, tpmg.os_dt, fdt_totalsize(tpmg.os_dt));
    sp.hcr = mrs(HCR_EL2);
    sp.cptr = mrs(SYS_CPTR_EL2);
    sp.cnthctl = mrs(CNTHCTL_EL2);
    sp.cntvoff = mrs(CNTVOFF_EL2);
    sp.mdcr = mrs(MDCR_EL2);
    sp.hacr = mrs(HACR_EL2);
    sp.hstr = mrs(HSTR_EL2);
    sp.vpidr = mrs(VPIDR_EL2);
    sp.vmpidr = mrs(VMPIDR_EL2);
    sp.hfgr = mrs(SYS_HFGRTR_EL2);
    sp.hfgw = mrs(SYS_HFGWTR_EL2);
    sp.hfgi = mrs(SYS_HFGITR_EL2);
    sp.hdfgr = mrs(SYS_HDFGRTR_EL2);
    sp.hdfgw = mrs(SYS_HDFGWTR_EL2);
    sp.vtcr = mrs(VTCR_EL2);
    sp.vbar = mrs(VBAR_EL2);
    sp.sctlr12 = mrs(SYS_SCTLR_EL12);
    sp.cpacr12 = mrs(SYS_CPACR_EL12);
    sp.vbar12 = mrs(SYS_VBAR_EL12);
    printf("TPMG-SAMPLE: U-Boot copy 0x%lx bytes at %p, tree copy at %p, hand-off tree at %p; "
           "sampling every 1 s up to %d s\n",
           image_size, sp.uboot, sp.dt, tpmg.handoff_dt, TPMG_SAMPLE_MAX_S);
}

static void sample_timer_arm(void)
{
    msr(CNTP_CVAL_EL0, mrs(CNTPCT_EL0) + mrs(CNTFRQ_EL0));
    msr(CNTP_CTL_EL0, 1);
    sysop("isb");
}

static void tpmg_sample_arm(void)
{
    if (!sp.uboot || !sp.dt || !tpmg.handoff_dt) {
        printf("TPMG-SAMPLE: no copies: running without sampling\n");
        return;
    }
    tpmg_guest_hcr_extra = TPMG_HCR_FIXED | HCR_FMO; /* the EL2 timer's FIQ comes to aura */
    sp.t0 = mrs(CNTPCT_EL0);
    sp.active = true;
    /* Armed by nv2_enter_os after it clears the EL2 timer (TPMG_SAMPLE row T1v6 never sampled). */
    tpmg_guest_timer_cval = sp.t0 + mrs(CNTFRQ_EL0) / 1000 * TPMG_SAMPLE_FIRST_MS;
}

static void tpmg_sample_trap(u64 esr, u64 elr)
{
    if (!sp.active)
        return;
    sp.traps++;
    sp.trap_ring[sp.trap_head % SAMPLE_TRAPS][0] = esr;
    sp.trap_ring[sp.trap_head % SAMPLE_TRAPS][1] = elr;
    sp.trap_head++;
    u32 ec = esr >> 26;
    if (ec == ESR_EC_DABORT_LOWER || ec == ESR_EC_IABORT_LOWER)
        sp.aborts++;
    if (ec == ESR_EC_SMC)
        sp.smcs++;
}

static void tpmg_sample_serr(u64 *regs)
{
    if (!sp.active)
        return;
    sp.serrors++;
#ifdef TPMG_TRAP_SERR
    tpmg_dump_guest(regs, "SError from the guest (HCR.AMO)");
    tpmg_sample_stop(regs, "SError from the guest (HCR.AMO)");
#else
    UNUSED(regs);
#endif
}

/* Linux asked for its first secondary: the boot got past U-Boot; stop sampling and run on. */
static void tpmg_sample_linux_reached(void)
{
    if (!sp.active)
        return;
    sp.active = false;
    msr(CNTP_CTL_EL0, 0);
    tpmg_guest_hcr_extra = TPMG_HCR_FIXED;
    nv2_hcr_update(0, HCR_FMO);
    sysop("isb");
    printf("TPMG-SAMPLE: PSCI CPU_ON after %lu ms: Linux is up; sampling off\n",
           (mrs(CNTPCT_EL0) - sp.t0) / (mrs(CNTFRQ_EL0) / 1000));
}

static void sample_code_window(u64 va)
{
    u64 save = mrs(PAR_EL1), par;
    __asm__ volatile("at s12e1r, %0" ::"r"(va & ~0x3fUL) : "memory");
    sysop("isb");
    par = mrs(PAR_EL1);
    msr(PAR_EL1, save);
    if (par & 1) {
        sample_line("code at pc: not mapped (PAR %lx)\n", par);
        return;
    }
    u64 pa = (par & GENMASK(47, 12)) | (va & 0xfc0);
    sample_line("code at pc&~0x3f-0x40 (pa %lx):", pa - 0x40);
    for (int i = -16; i < 16; i++)
        sample_line(" %08x", read32(pa + 4 * i));
    sample_line("\n");
}

static void tpmg_sample_stop(u64 *regs, const char *why) __attribute__((noreturn));
static void tpmg_sample_stop(u64 *regs, const char *why)
{
    u64 pc = mrs(ELR_EL2), vbar1 = mrs(SYS_VBAR_EL12), entry = (u64)tpmg.os_entry;

    /* First the fuse: whatever happens next, the Mac resets after it (see SAMPLE_FUSE_*). */
    unsigned fuse = SAMPLE_FUSE_OTHER_S;
    const char *where = "outside U-Boot";
    if (pc >= entry && pc < entry + sp.uboot_size) {
        fuse = SAMPLE_FUSE_EARLY_S;
        where = "U-Boot before relocation";
    } else if (vbar1 >= 0x2000 && pc >= vbar1 - 0x2000 && pc < vbar1 - 0x2000 + sp.uboot_size) {
        fuse = SAMPLE_FUSE_UBOOT_S;
        where = "relocated U-Boot";
    }
#ifdef TPMG_UB_MAP
    int fam = -1;
    if (sp.ub_mismatches) {
        fuse = SAMPLE_FUSE_MISMATCH_S;
    } else if (pc >= entry && pc < entry + sp.uboot_size) {
        fam = tpmg_ub_family(pc - entry);
        fuse = SAMPLE_FUSE_BASE_S + SAMPLE_FUSE_STEP_S * fam;
    } else if (fuse == SAMPLE_FUSE_UBOOT_S) {
        fuse = SAMPLE_FUSE_BASE_S + SAMPLE_FUSE_STEP_S * 8;
    } else {
        fuse = SAMPLE_FUSE_BASE_S + SAMPLE_FUSE_STEP_S * 9;
    }
#endif
    wdt_arm_seconds(fuse);

    sp.active = false;
    msr(CNTP_CTL_EL0, 0);
    sample_line("sample aura %s: %s after %d samples; pc in %s, watchdog fuse %u s\n", aura_version,
                why, sp.n, where, fuse);
#ifdef TPMG_UB_MAP
    sample_line("map %s: %d site words differ; family %d (%s)\n", TPMG_UB_MAP_NAME,
                sp.ub_mismatches, fam, fam >= 0 ? TPMG_UB_FAM_NAMES[fam] : "-");
#endif
    for (int i = 0; i < sp.n; i++)
        sample_line("%2d %5lums pc %lx spsr %lx elr1 %lx esr1 %lx far1 %lx sctlr1 %lx ttbr0 %lx "
                    "tcr1 %lx vbar1 %lx x30 %lx traps %lu\n",
                    i, sp.s[i].ms, sp.s[i].pc, sp.s[i].spsr, sp.s[i].elr1, sp.s[i].esr1,
                    sp.s[i].far1, sp.s[i].sctlr1, sp.s[i].ttbr0, sp.s[i].tcr1, sp.s[i].vbar1,
                    sp.s[i].x30, sp.s[i].traps);
    sample_line("regs");
    for (int i = 0; i < 31; i++)
        sample_line(" x%d %lx", i, regs[i]);
    sample_line(" sp_el1 %lx elr1 %lx esr1 %lx far1 %lx\n", mrs(SP_EL1), mrs(SYS_ELR_EL12),
                mrs(SYS_ESR_EL12), mrs(SYS_FAR_EL12));
    sample_code_window(pc);
    sample_line("traps %lu, aborts %lu, SMCs %lu, SErrors %lu; newest first (esr@elr):", sp.traps,
                sp.aborts, sp.smcs, sp.serrors);
    for (u32 i = 0; i < SAMPLE_TRAPS && i < sp.trap_head; i++) {
        u32 k = (sp.trap_head - 1 - i) % SAMPLE_TRAPS;
        sample_line(" %lx@%lx", sp.trap_ring[k][0], sp.trap_ring[k][1]);
    }
    sample_line("\n");
    tpmg_print_text("TPMG-SAMPLE: ", sp_text);

    /* Production's EL2, back as it was before the guest entry. */
    tpmg_ring_only = true;
    tpmg_live = false;
    nv2_active = false;
    tpmg_guest_hcr_extra = TPMG_HCR_FIXED;
    msr(HCR_EL2, sp.hcr);
    sysop("isb");
    msr(VTTBR_EL2, 0);
    msr(VTCR_EL2, sp.vtcr);
    msr(SYS_CPTR_EL2, sp.cptr);
    msr(CNTHCTL_EL2, sp.cnthctl);
    msr(CNTVOFF_EL2, sp.cntvoff);
    msr(MDCR_EL2, sp.mdcr);
    msr(HACR_EL2, sp.hacr);
    msr(HSTR_EL2, sp.hstr);
    msr(VPIDR_EL2, sp.vpidr);
    msr(VMPIDR_EL2, sp.vmpidr);
    msr(SYS_HFGRTR_EL2, sp.hfgr);
    msr(SYS_HFGWTR_EL2, sp.hfgw);
    msr(SYS_HFGITR_EL2, sp.hfgi);
    msr(SYS_HDFGRTR_EL2, sp.hdfgr);
    msr(SYS_HDFGWTR_EL2, sp.hdfgw);
    msr(SYS_SCTLR_EL12, TPMG_SCTLR_EL1_MMU_OFF);
    msr(SYS_TTBR0_EL12, 0);
    msr(SYS_CPACR_EL12, sp.cpacr12);
    msr(SYS_VBAR_EL12, sp.vbar12);
    msr(CNTP_CTL_EL02, 0);
    msr(CNTV_CTL_EL02, 0);
    msr(VBAR_EL2, sp.vbar);
    sysop("isb");
    __asm__ volatile("tlbi vmalls12e1" ::: "memory");
    sysop("dsb ish");

    /* Pristine U-Boot and tree, the record added to the tree. */
    void *dt = NULL;
    memcpy((void *)tpmg.os_entry, sp.uboot, sp.uboot_size);
    if (!fdt_open_into(sp.dt, tpmg.handoff_dt, tpmg.handoff_dt_size)) {
        int chosen = fdt_path_offset(tpmg.handoff_dt, "/chosen");
        tpmg_cap[min(tpmg_cap_len, (u32)sizeof(tpmg_cap) - 1)] = 0;
        if (chosen >= 0 &&
            !fdt_setprop_string(tpmg.handoff_dt, chosen, "aurora,tpmg-sample", sp_text) &&
            !fdt_setprop_string(tpmg.handoff_dt, fdt_path_offset(tpmg.handoff_dt, "/chosen"),
                                "aurora,tpmg-log", tpmg_cap)) {
#ifdef TPMG_DC_CONSOLE
            tpmg_kis_stdout(tpmg.handoff_dt, "hand-off");
#endif
            if (!fdt_pack(tpmg.handoff_dt))
                dt = tpmg.handoff_dt;
        }
    }
    if (!dt) {
        memcpy(tpmg.handoff_dt, sp.dt, fdt_totalsize(sp.dt));
        dt = tpmg.handoff_dt;
    }
    HANDOFF_MARK(
        "TPMG-SAMPLE: handing off to pristine U-Boot at %p, tree %p, at EL2 as production\n",
        tpmg.os_entry, dt);
    __real_mmu_shutdown(); /* cleans the caches: the copies reach DRAM */
    HANDOFF_MARK("TPMG-SAMPLE: MMU off, caches clean; jumping to U-Boot at %p\n", tpmg.os_entry);
    sysop("ic iallu");
    sysop("dsb sy");
    sysop("isb");
    tpmg.os_entry((u64)dt, 0, 0, 0, 0);
    while (1)
        sysop("wfe");
}

/* aura's sampling timer (true), or another FIQ (false). */
static bool tpmg_sample_fiq(u64 *regs)
{
    if (!sp.active || !(mrs(CNTP_CTL_EL0) & 4))
        return false;
    u64 pc = mrs(ELR_EL2), ms = (mrs(CNTPCT_EL0) - sp.t0) / (mrs(CNTFRQ_EL0) / 1000);
    if (sp.n <= TPMG_SAMPLE_MAX_S) {
        typeof(sp.s[0]) *r = &sp.s[sp.n++];
        r->ms = ms;
        r->pc = pc;
        r->spsr = mrs(SPSR_EL2);
        r->elr1 = mrs(SYS_ELR_EL12);
        r->esr1 = mrs(SYS_ESR_EL12);
        r->far1 = mrs(SYS_FAR_EL12);
        r->sctlr1 = mrs(SYS_SCTLR_EL12);
        r->ttbr0 = mrs(SYS_TTBR0_EL12);
        r->tcr1 = mrs(sys_reg(3, 5, 2, 0, 2));
        r->vbar1 = mrs(SYS_VBAR_EL12);
        r->x30 = regs[30];
        r->traps = sp.traps;
    }
    if (TPMG_SAMPLE_BUDGET_MS && ms >= TPMG_SAMPLE_BUDGET_MS)
        tpmg_sample_stop(regs, "the time budget ended");
    /* Stuck = the same pc AND the same registers a second apart (a loop round one slow uncached
     * load shows the same pc in most samples, but its registers move). */
    u64 hash = pc ^ mrs(SP_EL1);
    for (int i = 0; i < 31; i++)
        hash = hash * 0x100000001b3UL ^ regs[i];
    if (sp.n >= 2 && pc == sp.prev_pc && hash == sp.prev_hash)
        tpmg_sample_stop(regs, "the guest's pc and registers did not change for 1 s");
    sp.prev_hash = hash;
    if (sp.n > TPMG_SAMPLE_MAX_S)
        tpmg_sample_stop(regs, "time box ended");
    sp.prev_pc = pc;
    sample_timer_arm();
    return true;
}
#endif

/* ---- entering the guest ---- */
static void tpmg_fail(const char *why) __attribute__((noreturn));
static void tpmg_fail(const char *why)
{
    printf("TPMG: hand-off failed: %s. Resetting.\n", why);
#ifdef TPMG_DC_CONSOLE
    tpmg_kis_flush();
#endif
    iodev_console_flush();
    mdelay(2000);
    reboot();
}

#ifdef TPMG_DRYRUN
/*
 * Bisect build: everything above ran; now hand the ORIGINAL tree (no TPM node, no PSCI, the
 * production spin-table CPUs) to the next stage at EL2 exactly as production does, with the TPMG
 * lines in /chosen/aurora,tpmg-log. The carve-out stays out of /memory; nothing of aura stays.
 */
void __real_mmu_shutdown(void);
static void tpmg_dryrun_handoff(void) __attribute__((noreturn));
static void tpmg_dryrun_handoff(void)
{
    void *dt = tpmg.os_dt;

    printf("TPMG: DRYRUN: setup done; handing off at EL2 as production (carve-out use 0x%lx)\n",
           tpmg.carve_pos - tpmg.carve_base);
    tpmg_capture = false;
    tpmg_cap[tpmg_cap_len] = 0;
    if (tpmg.dryrun_dt && !fdt_open_into(tpmg.os_dt, tpmg.dryrun_dt, tpmg.dryrun_dt_size)) {
        int chosen = fdt_path_offset(tpmg.dryrun_dt, "/chosen");
        if (chosen >= 0 &&
            !fdt_setprop_string(tpmg.dryrun_dt, chosen, "aurora,tpmg-log", tpmg_cap) &&
            !fdt_setprop_string(tpmg.dryrun_dt, fdt_path_offset(tpmg.dryrun_dt, "/chosen"),
                                "aurora,tpmg-dryrun", aura_version)
#ifdef TPMG_SMOKE
            && !fdt_setprop_string(tpmg.dryrun_dt, fdt_path_offset(tpmg.dryrun_dt, "/chosen"),
                                   "aurora,tpmg-smoke", sm_text)
#endif
        ) {
#ifdef TPMG_DC_CONSOLE
            tpmg_kis_stdout(tpmg.dryrun_dt, "hand-off");
#endif
            if (!fdt_pack(tpmg.dryrun_dt))
                dt = tpmg.dryrun_dt;
        }
    }
    if (dt == tpmg.os_dt)
        printf("TPMG: DRYRUN: could not add aurora,tpmg-log; handing the original tree on\n");
    tpmg_crumb(CP_ENTER);
    tpmg.handoff = false;
    tpmg.arena = false;
    HANDOFF_MARK(
        "TPMG: DRYRUN: tree %p (%u bytes), U-Boot %p; HCR 0x%lx SCTLR_EL2 0x%lx DAIF 0x%lx; "
        "MMU off next\n",
        dt, fdt_totalsize(dt), tpmg.os_entry, mrs(HCR_EL2), mrs(SCTLR_EL1), mrs(DAIF));
    __real_mmu_shutdown();
    HANDOFF_MARK("TPMG: DRYRUN: MMU off, caches clean; jumping to U-Boot at %p\n", tpmg.os_entry);
    tpmg.os_entry((u64)dt, 0, 0, 0, 0);
    while (1)
        sysop("wfe");
}
#endif

static u64 tpmg_boot_entry(u64 a0, u64 a1, u64 a2, u64 a3, u64 a4)
{
    UNUSED(a0);
    UNUSED(a1);
    UNUSED(a2);
    UNUSED(a3);
    UNUSED(a4);

    tpmg_capture = true;
    tpmg_crumb(CP_BOOT_ENTRY);
#ifdef TPMG_DC_CONSOLE
    tpmg_wait_kis_host();
#endif
    printf("TPMG: aura %s stays at EL2; next stage %p, tree %p\n", aura_version, tpmg.os_entry,
           tpmg.os_dt);
    if (!tpmg_select_tis_base())
        tpmg_fail("the TIS window is not free on this Mac");
    tpmg_crumb(CP_TIS_FREE);

    /* In the guest's RAM, from aura's heap, before the switch. */
    tpmg.dt = tpmg_prepare_dt(tpmg.os_dt);
    if (!tpmg.dt)
        tpmg_fail("could not prepare the device tree");
    tpmg_crumb(CP_DT_READY);
    tpmg_measure(tpmg.dt);
    tpmg_crumb(CP_MEASURED);
    /*
     * The guest starts with its MMU off: its loads go to DRAM, not to the cache. This tree was
     * written after the hand-off clean (__wrap_mmu_shutdown), so without this the guest read a
     * stale tree (rows T*, ub*: U-Boot stopped before relocation, ub10 took an SError in
     * dm_init_and_scan). Everything else aura writes for the guest is cleaned by the full clean
     * at the guest entry below.
     */
    dc_civac_range(tpmg.dt, fdt_totalsize(tpmg.dt));

    /* From here on aura's allocations come from the carve-out. */
    tpmg.arena = true;
    sysop("dsb sy");
    if (mmu_relocate_pagetables())
        tpmg_fail("could not relocate EL2 page tables");

    tpmg_start_tpm();
    tpmg_crumb(CP_TPM_STARTED);
    tpmg_attest_setup();
    if (tpmg_build_stage2())
        tpmg_fail("could not build the stage 2");
    tpmg_crumb(CP_STAGE2);
    nv2_prepare();
    tpmg_crumb(CP_NV2_PAGES);
#ifdef TPMG_SMOKE
#ifdef TPMG_SMOKE_S2
    tpmg_smoke_run(true);
#else
    tpmg_smoke_run(false);
#endif
#endif
#ifdef TPMG_DRYRUN
    tpmg_dryrun_handoff();
#endif

#ifdef TPMG_SAMPLE
    /* Secondaries stay in aura's own loop: CPU_ON reaches them by smp_call4, and the production
     * hand-off after a sampled stop releases them by spin-table as usual. */
    for (int i = 0; i < MAX_CPUS; i++)
        if (i != boot_cpu_idx && smp_is_alive(i))
            tpmg_cpus[i].state = CPU_IN_AURA;
    tpmg_sample_prepare();
#else
    /* Secondaries wait for PSCI CPU_ON in aura. */
    for (int i = 0; i < MAX_CPUS; i++) {
        if (i == boot_cpu_idx || !smp_is_alive(i))
            continue;
        tpmg_cpus[i].state = CPU_OFF;
        if (smp_call4(i, tpmg_secondary_first_park, 0, 0, 0, 0))
            printf("TPMG: cpu%d did not take the park call\n", i);
    }
#endif
    tpmg_cpus[boot_cpu_idx].state = CPU_ON;
    tpmg_crumb(CP_PARKED);

    printf("TPMG: entering the guest at %p (virtual EL2, stage 2 on); aura prints only to "
           "aura_stage2.log from here\n",
           tpmg.os_entry);
    iodev_console_flush();
    nv2_active = true;
    tpmg_live = true;
    dc_cvac_range((void *)&tpmg_live, sizeof(tpmg_live));
    dc_cvac_range(&nv2_active, sizeof(nv2_active));
    dc_cvac_range(tpmg_cpus, sizeof(tpmg_cpus));
    sysop("dsb sy");
    tpmg_capture = false;
    tpmg_crumb(CP_ENTER);
#ifdef TPMG_SAMPLE
    tpmg_sample_arm();
#endif
    dcsw_op_all(DCSW_OP_DCCISW); /* everything aura wrote reaches DRAM: the guest's MMU is off */
    tpmg_enter_cpu((u64)tpmg.os_entry, (u64)tpmg.dt);
}
