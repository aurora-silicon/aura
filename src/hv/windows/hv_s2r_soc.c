/* SPDX-License-Identifier: MIT */
/*
 * winsleep=5: the SoC's sleep under Modern Standby.  hv_s2r_soc.h has the ways it can go wrong;
 * the numbers in the comments are those.
 */

#include "hv_s2r_soc.h"
#include "adt.h"
#include "aic.h"
#include "asc.h"
#include "cpu_regs.h"
#include "dapf.h"
#include "dart.h"
#include "exception.h"
#include "hv.h"
#include "hv_exc_internal.h"
#include "hv_exit_record.h"
#include "hv_s2r.h"
#include "hv_s2r_aic.h"
#include "hv_s2r_ans.h"
#include "hv_s2r_clock.h"
#include "hv_s2r_cpu.h"
#include "hv_s2r_pmp.h"
#include "hv_s2r_smc.h"
#include "hv_s2r_t8142.h"
#include "hv_s2r_t8142_commit.h"
#include "hv_s2r_t8142_dispext.h"
#include "hv_s2r_t8142_engines.h"
#include "hv_s2r_t8142_gpu.h"
#include "hv_s2r_t8142_pcie.h"
#include "hv_s2r_t8142_usb.h"
#include "hv_s2r_test.h"
#include "hv_sep_j804.h"
#include "hv_sleep.h"
#include "hv_soc_sleep.h"
#include "malloc.h"
#include "memory.h"
#include "mtp_handoff.h"
#include "pmgr.h"
#include "pmu_counter.h"
#include "soc.h"
#include "string.h"
#include "tunables.h"
#include "utils.h"
#include "wdt.h"
#include "windows_compat.h"
#include "windows_n1.h"

#define S2R_SOC_MAGIC 0x50454c53434f5341ULL /* "ASOCSLEP" */

#define S2R_SOC_WATCHDOG_S   30
#define S2R_SOC_BOOT_WFI_US  3000 /* the Linux driver's boot_wfi_delay_ms */
#define S2R_SOC_TAKE_MAX     64
#define S2R_SOC_TIMER_MASKED BIT(1)
#define S2R_SOC_UPMCR0_IMODE GENMASK(18, 16)

/* AP GPIO pin controller (Linux sleep.c sleep_pins_save / apple_sleep_restore_pins). */
#define S2R_SOC_PIN_MAX       256
#define S2R_SOC_PIN_REG(n)    (4u * (n))
#define S2R_SOC_PIN_DATA      BIT(0)
#define S2R_SOC_PIN_MODE      GENMASK(3, 1)
#define S2R_SOC_PIN_MODE_HI   BIT(4)
#define S2R_SOC_PIN_MODE_OUT  (1u << 1)
#define S2R_SOC_PIN_LOCK      BIT(21)
#define S2R_SOC_PIN_CTL       0xc48
#define S2R_SOC_PIN_IRQ(g, w) (0x800u + 0x40u * (g) + 4u * (w))

enum s2r_soc_stage {
    S2R_SOC_IDLE = 0,
    S2R_SOC_COMMITTED,
};

extern char _data_start[], _bss_end[];

/* Everything the way down and the way back use: cleaned to memory before the commit (8). */
struct s2r_soc {
    u64 magic;
    u32 stage;
    u32 seconds;                     /* the alarm */
    enum hv_s2r_soc_verdict refused; /* down()'s, when it did not commit */
    enum hv_s2r_soc_failure failure; /* up()'s */
    u64 others;
    u64 cpus_off; /* of those, what the power manager had as off (hv_s2r_cpu_off()) */
    struct hv_s2r_clock_mark before, after;
    struct hv_s2r_clock k;
    struct hv_s2r_t8142 s;
    struct hv_s2r_t8142_commit c;
    struct hv_s2r_t8142_pcie p;
    struct hv_s2r_aic aic;
    struct hv_s2r_smc smc; /* 18 */
    struct hv_s2r_ans ans; /* 22 */
    enum hv_s2r_ans_check ans_refused;
    struct hv_s2r_pmp pmp; /* 23 */
    enum hv_s2r_pmp_check pmp_refused;
    bool pmp_guest_running;
    struct hv_s2r_t8142_dispext x; /* 24 */
    struct hv_s2r_t8142_gpu g;     /* 25 */
    u32 engines;                   /* 28: those that were on when it refused */
    bool pins_saved_valid;
    u32 pins_saved[S2R_SOC_PIN_MAX];
    struct hv_s2r_t8142_usb u; /* 30 */
    u32 usb_faults;
} ALIGNED(128);

static struct s2r_soc *soc;
static u32 *soc_cfg;
static u32 soc_cfg_words;
static struct hv_s2r_aic_layout soc_aic;

static bool soc_ready, soc_stopped;
static u32 soc_allowed;
static u64 soc_not_before;
static u32 soc_sleeps, soc_verdict, soc_failure, soc_clock_flags;
/* the last sleep, for hv_s2r_soc_slept() */
static u64 soc_timer_ms; /* the guest's nearest timer at the last look */
static u32 soc_slept_s, soc_alarm_s, soc_woke_by, soc_late_word = HV_EXIT_SLEPT_NONE;
static u64 soc_generation;    /* 16 */
static u64 soc_boot_tag;      /* 17 */
static u32 soc_dispext_ports; /* 24: the external display ports the commit may lower */
static struct hv_s2r_t8142_usb_port soc_usb_ports[HV_S2R_T8142_USB_PORTS]; /* 30 */
static u32 soc_tries[HV_S2R_SOC_VERDICTS];
static struct hv_s2r_soc_soon soc_soon;        /* 5 */
static u32 soc_detail_pipes, soc_detail_stuck; /* 24, 28: hv_s2r_soc_detail_word() */
static struct hv_s2r_soc_soon soc_detail_soon;

/* 18: the SMC's mailbox and SRAM window from the ADT, the guest's session buffer from op 7 */
static asc_dev_t *soc_smc_asc;
static u64 soc_smc_base, soc_smc_size;
static bool soc_smc_ready;
static u64 soc_smc_shmem;
static u64 soc_smc_last = HV_S2R_SMC_WORD_ACCEPTED;
/* 18: AURASTBY op 12's word and the record behind it, and what the ADT calls its bits */
static u64 soc_wake_last = HV_S2R_SMC_WAKE_VALID, soc_wake_raw;
static struct hv_s2r_smc_wake_bits soc_wake_bits;
static bool soc_smc_owed; /* 19 */

/* AP GPIO pin controller state (Linux sleep.c). */
static u64 soc_pins_base;
static u32 soc_pins_npins, soc_pins_ngroups;
static u64 soc_pins_skip[S2R_SOC_PIN_MAX / 64];
static int soc_pins_perst = -1;
static bool soc_pins_perst_high;

static u32 soc_r32(void *ctx, u64 pa)
{
    (void)ctx;
    return read32(pa);
}

static void soc_w32(void *ctx, u64 pa, u32 val)
{
    (void)ctx;
    write32(pa, val);
}

static u64 soc_r64(void *ctx, u64 pa)
{
    (void)ctx;
    return read64(pa);
}

static void soc_w64(void *ctx, u64 pa, u64 val)
{
    (void)ctx;
    write64(pa, val);
}

static void soc_delay(void *ctx, u32 us)
{
    (void)ctx;
    udelay(us);
}

static const struct hv_s2r_t8142_io soc_io = {
    .r32 = soc_r32,
    .w32 = soc_w32,
    .r64 = soc_r64,
    .w64 = soc_w64,
    .delay_us = soc_delay,
};

/* 18: the SMC's mailbox through asc.c; its SRAM is device memory, so a word at a time. */
static bool soc_smc_can_send(void *ctx)
{
    return asc_can_send(ctx);
}

static bool soc_smc_can_recv(void *ctx)
{
    return asc_can_recv(ctx);
}

static bool soc_smc_send(void *ctx, uint64_t msg0, uint32_t ep)
{
    struct asc_message m = {.msg0 = msg0, .msg1 = ep};

    return asc_send(ctx, &m);
}

static bool soc_smc_recv(void *ctx, uint64_t *msg0, uint32_t *ep)
{
    struct asc_message m;

    if (!asc_recv(ctx, &m))
        return false;
    *msg0 = m.msg0;
    *ep = m.msg1 & 0xff;
    return true;
}

static u32 soc_smc_r32(u64 pa)
{
    return read32(pa);
}

static void soc_smc_w32(u64 pa, u32 val)
{
    write32(pa, val);
}

/* @pa is 4-aligned (hv_s2r_smc_buffer_ok()) */
static void soc_smc_sram_write(void *ctx, uint64_t pa, const void *buf, size_t size)
{
    (void)ctx;
    hv_s2r_smc_sram_out(pa, buf, size, soc_smc_r32, soc_smc_w32);
}

static void soc_smc_sram_read(void *ctx, uint64_t pa, void *buf, size_t size)
{
    (void)ctx;
    hv_s2r_smc_sram_in(pa, buf, size, soc_smc_r32);
}

static void soc_smc_udelay(void *ctx, uint32_t us)
{
    (void)ctx;
    udelay(us);
}

static struct hv_s2r_smc_io soc_smc_io = {
    .can_send = soc_smc_can_send,
    .can_recv = soc_smc_can_recv,
    .send = soc_smc_send,
    .recv = soc_smc_recv,
    .sram_write = soc_smc_sram_write,
    .sram_read = soc_smc_sram_read,
    .udelay = soc_smc_udelay,
};

/* 22: the SSD's NVMe registers (reg[9] of T8142's split BAR, as nvme.c reads them), its CPU's
 * (reg[0]) and its mailbox; register faults are counted, as the SEP's are. */
struct soc_ans_hw {
    u64 nvme;
    u64 cpu;
    asc_dev_t *asc;
};

static struct soc_ans_hw soc_ans_hw;
static bool soc_ans_have;
static int soc_ans_exc;

static int soc_ans_is_powered(void)
{
    int p = pmgr_adt_is_powered("/arm-io/ans");
    if (p < 0)
        p = pmgr_name_is_powered(0, "ANS2");
    if (p < 0)
        p = pmgr_name_is_powered(0, "ANS");
    return p;
}

static bool soc_ans_powered(void *ctx)
{
    (void)ctx;
    return soc_ans_is_powered() == 1;
}

static uint32_t soc_ans_nvme_r32(void *ctx, uint32_t off)
{
    return read32(((struct soc_ans_hw *)ctx)->nvme + off);
}

static uint32_t soc_ans_cpu_r32(void *ctx, uint32_t off)
{
    return read32(((struct soc_ans_hw *)ctx)->cpu + off);
}

static void soc_ans_cpu_w32(void *ctx, uint32_t off, uint32_t val)
{
    write32(((struct soc_ans_hw *)ctx)->cpu + off, val);
}

static bool soc_ans_can_send(void *ctx)
{
    return asc_can_send(((struct soc_ans_hw *)ctx)->asc);
}

static bool soc_ans_can_recv(void *ctx)
{
    return asc_can_recv(((struct soc_ans_hw *)ctx)->asc);
}

static bool soc_ans_send(void *ctx, uint64_t msg0, uint32_t ep)
{
    struct asc_message m = {.msg0 = msg0, .msg1 = ep};

    return asc_send(((struct soc_ans_hw *)ctx)->asc, &m);
}

static bool soc_ans_recv(void *ctx, uint64_t *msg0, uint32_t *ep)
{
    struct asc_message m;

    if (!asc_recv(((struct soc_ans_hw *)ctx)->asc, &m))
        return false;
    *msg0 = m.msg0;
    *ep = m.msg1 & 0xff;
    return true;
}

static void soc_ans_recv_enable(void *ctx, bool on)
{
    asc_i2a_enable(((struct soc_ans_hw *)ctx)->asc, on);
}

static bool soc_ans_faulted(void *ctx)
{
    (void)ctx;
    sysop("dsb sy"); /* a write's fault too */
    return exc_count != soc_ans_exc;
}

static const struct hv_s2r_ans_io soc_ans_io = {
    .ctx = &soc_ans_hw,
    .powered = soc_ans_powered,
    .nvme_r32 = soc_ans_nvme_r32,
    .cpu_r32 = soc_ans_cpu_r32,
    .cpu_w32 = soc_ans_cpu_w32,
    .can_send = soc_ans_can_send,
    .can_recv = soc_ans_can_recv,
    .send = soc_ans_send,
    .recv = soc_ans_recv,
    .recv_enable = soc_ans_recv_enable,
    .faulted = soc_ans_faulted,
    .delay_us = soc_delay,
    .oslog_echo = true, /* Linux's T8142 default (rtkit.c) */
};

/* 22: the windows hv_s2r_ans.c reads, from the ADT */
static bool soc_ans_init(void)
{
    int path[8];
    int node = adt_path_offset_trace(adt, "/arm-io/ans", path);
    u32 secure_len = 0;
    u64 nvme = 0, nvme_size = 0, cpu = 0, cpu_size = 0;

    if (node < 0 || !adt_getprop(adt, node, "nvme-secure-bar", &secure_len) || secure_len ||
        !adt_is_compatible(adt, node, "iop,ascwrap-v6")) {
        printf("HV: s2r: soc: ANS is not the split-BAR ascwrap-v6 one nvme.c knows\n");
        return false;
    }
    if (adt_get_reg(adt, path, "reg", 9, &nvme, &nvme_size) < 0 || !nvme ||
        nvme_size < HV_S2R_ANS_CSTS + sizeof(u32) ||
        adt_get_reg(adt, path, "reg", 0, &cpu, &cpu_size) < 0 || !cpu ||
        cpu_size < HV_S2R_ANS_CPU_STATUS + sizeof(u32)) {
        printf("HV: s2r: soc: no ANS NVMe or CPU window in the ADT\n");
        return false;
    }
    /* 2: the boot disk is on now; a power state that cannot be read would refuse every sleep */
    int powered = soc_ans_is_powered();
    if (powered != 1) {
        printf("HV: s2r: soc: the ANS power state reads %d, not on\n", powered);
        return false;
    }
    soc_ans_hw.asc = asc_init("/arm-io/ans");
    if (!soc_ans_hw.asc || asc_is_v8(soc_ans_hw.asc)) {
        printf("HV: s2r: soc: no ANS mailbox aura can drive\n");
        return false;
    }
    soc_ans_hw.nvme = nvme;
    soc_ans_hw.cpu = cpu;
    soc_ans_have = true;
    return true;
}

/* 22: reads only.  An OK of the second call is what lets the stop run. */
static bool hv_s2r_soc_ans_check(struct s2r_soc *s)
{
    enum exc_guard_t saved = exc_guard;

    exc_guard = GUARD_MARK | GUARD_SILENT;
    soc_ans_exc = exc_count;
    enum hv_s2r_ans_check r = hv_s2r_ans_check(&s->ans, &soc_ans_io, soc_ans_have);
    exc_guard = saved;
    if (r == HV_S2R_ANS_OK)
        return true;
    s->refused = HV_S2R_SOC_ANS;
    s->ans_refused = r;
    printf("HV: s2r: soc: no sleep: the SSD is not shut down for one (%u: CC 0x%x CSTS 0x%x CPU "
           "control 0x%x status 0x%x, other messages %u, last 0x%lx on 0x%x)\n",
           r, s->ans.cc, s->ans.csts, s->ans.control, s->ans.status, s->ans.other, s->ans.other_msg,
           s->ans.other_ep);
    return false;
}

/*
 * 23: Guest-owned PMP (Windows ApplePmp.sys) across SoC S2R.
 * Aura never boots or fences PMP; it only discovers its ADT windows passively so that
 * when ApplePmp.sys has PMP running during Modern Standby, winsleep=5 stops it cleanly
 * before PS_PMP lowers and warm-restarts it on wake before returning to the guest.
 */
#define SOC_PMP_PATH          "/arm-io/pmp"
#define SOC_PMP_NUB_PATH      "/arm-io/pmp/iop-pmp-nub"
#define SOC_PMP_DART_PATH     "/arm-io/dart-pmp"
#define SOC_PMP_DART_MAP_PATH "/arm-io/dart-pmp/mapper-pmp"
#define SOC_PMP_BOOTARGS_OFF  0x20u
#define SOC_PMP_BOOTARGS_SIZE 0x24u
#define SOC_PMP_EP_COREANALYT 7u
#define SOC_PMP_CA_TYPE_SHIFT 48u
#define SOC_PMP_CA_TYPE_MASK  0xffULL
#define SOC_PMP_CA_EVENT      3u
#define SOC_PMP_CA_EVENT_ACK  4u
#define SOC_PMP_CA_EVENT_ID   0xffffffffULL
#define SOC_PMP_DEV_REC_SIZE  0x7cu
#define SOC_PMP_DEV_DVFS_OFF  0x2cu
#define SOC_PMP_DEV_NAME_OFF  0x74u

static struct soc_ans_hw soc_pmp_hw;
static u64 soc_pmp_dart_base, soc_pmp_dart_size;
static u32 soc_pmp_sid;
static u64 soc_pmp_sram_base, soc_pmp_sram_size;
static bool soc_pmp_have, soc_pmp_given_up;
static int soc_pmp_agx_bit = -1, soc_pmp_agx_dvfs = -1;
static int soc_pmp_disp_bit = -1, soc_pmp_disp_dvfs = -1;

static bool soc_pmp_powered(void *ctx)
{
    (void)ctx;
    int p = pmgr_adt_is_powered(SOC_PMP_PATH);
    if (p < 0)
        p = pmgr_name_is_powered(0, "PMP");
    return p == 1;
}

static u64 soc_pmp_fnv(u64 h, u64 v)
{
    for (int i = 0; i < 8; i++) {
        h ^= (v >> (i * 8)) & 0xff;
        h *= 0x100000001b3ULL;
    }
    return h;
}

static u32 soc_pmp_sig_failures;

static uint64_t soc_pmp_dart_sig(void *ctx)
{
    (void)ctx;
    u32 regs[3] = {0};
    u64 h = 0xcbf29ce484222325ULL;

    if (!soc_pmp_dart_base ||
        dart_t8110_stream_regs(soc_pmp_dart_base, soc_pmp_dart_size, soc_pmp_sid, regs) < 0)
        return ~(u64)++soc_pmp_sig_failures;
    h = soc_pmp_fnv(h, regs[0]);
    h = soc_pmp_fnv(h, regs[1]);
    h = soc_pmp_fnv(h, regs[2]);
    return h;
}

static uint64_t soc_pmp_sram_sig(void *ctx)
{
    (void)ctx;
    u64 h = 0xcbf29ce484222325ULL;
    u32 off = read32(soc_pmp_sram_base + SOC_PMP_BOOTARGS_OFF);
    u32 sz = read32(soc_pmp_sram_base + SOC_PMP_BOOTARGS_SIZE);

    h = soc_pmp_fnv(h, off);
    h = soc_pmp_fnv(h, sz);
    if (!sz || off > soc_pmp_sram_size || sz > soc_pmp_sram_size - off || sz > 4096)
        return h;
    for (u32 i = 0; i < sz; i++)
        h = soc_pmp_fnv(h, read8(soc_pmp_sram_base + off + i));
    return h;
}

static bool soc_pmp_dapf_replay(void *ctx)
{
    (void)ctx;
    return dapf_init(SOC_PMP_DART_PATH, 1) >= 0;
}

/* Read-only T8110 DART walk to log PMP firmware crashlog ASCII strings. */
static void soc_pmp_dump_crashlog(u64 msg)
{
    u32 type = HV_S2R_ANS_TYPE(msg);
    u32 pages = (u32)((msg >> 44) & 0xffu);
    u64 dva = msg & 0x00000fffffffffffULL;

    printf("HV: s2r: soc: guest PMP EP 1 crashlog msg=0x%lx (type %u, pages %u, dva 0x%lx)\n", msg,
           type, pages, dva);
    if (!soc_pmp_dart_base || !dva)
        return;
    u32 tcr = read32(soc_pmp_dart_base + 0x1000u + 4u * soc_pmp_sid);
    u32 ttbr = read32(soc_pmp_dart_base + 0x1400u + 4u * soc_pmp_sid);
    if (soc_ans_faulted(NULL) || !(tcr & 1u) || !(ttbr & 1u)) {
        printf("HV: s2r: soc: guest PMP crashlog: dart tcr=0x%x ttbr=0x%x\n", tcr, ttbr);
        return;
    }
    u64 pa = (u64)(ttbr & 0x3ffffffcu) << 12;
    if (tcr & BIT(3)) {
        u64 pte = read64(pa + (((dva >> 36) & 0x3fu) * 8u));
        if (soc_ans_faulted(NULL) || !(pte & 1u))
            return;
        pa = ((pte & 0x000000fffffffc00ULL) >> 10) << 14;
    }
    u64 l1 = read64(pa + (((dva >> 25) & 0x7ffu) * 8u));
    if (soc_ans_faulted(NULL) || !(l1 & 1u))
        return;
    u64 l2_base = ((l1 & 0x000000fffffffc00ULL) >> 10) << 14;
    u64 l2 = read64(l2_base + (((dva >> 14) & 0x7ffu) * 8u));
    if (soc_ans_faulted(NULL) || !(l2 & 1u))
        return;
    u64 buf_pa = (((l2 & 0x000000fffffffc00ULL) >> 10) << 14) + (dva & 0x3fffu);
    u32 max_len = 0x4000u - (u32)(dva & 0x3fffu);
    if (max_len > 4096u)
        max_len = 4096u;
    if (buf_pa < 0x800000000ULL || max_len < 16u)
        return;
    dc_ivac_range((void *)buf_pa, max_len);
    u32 h0 = read32(buf_pa), h1 = read32(buf_pa + 4), h2 = read32(buf_pa + 8),
        h3 = read32(buf_pa + 12);
    if (soc_ans_faulted(NULL))
        return;

    char out[384];
    u32 out_n = 0;
    u32 run_start = 0, run_len = 0;
    for (u32 i = 0; i <= max_len && out_n + 4 < sizeof(out); i++) {
        u8 c = (i < max_len) ? read8(buf_pa + i) : 0;
        if (c >= 0x20 && c <= 0x7e) {
            if (!run_len)
                run_start = i;
            run_len++;
        } else {
            if (run_len >= 4) {
                if (out_n && out_n + 3 < sizeof(out)) {
                    out[out_n++] = ' ';
                    out[out_n++] = '|';
                    out[out_n++] = ' ';
                }
                for (u32 k = 0; k < run_len && out_n + 1 < sizeof(out); k++)
                    out[out_n++] = (char)read8(buf_pa + run_start + k);
            }
            run_len = 0;
        }
    }
    out[out_n] = '\0';
    printf("HV: s2r: soc: guest PMP crashlog @ pa=0x%lx hdr=[0x%x 0x%x 0x%x 0x%x]: %s\n", buf_pa,
           h0, h1, h2, h3, out_n ? out : "(no ascii)");
}

static bool soc_pmp_handle(void *ctx, uint64_t msg, uint32_t ep)
{
    struct soc_ans_hw *hw = ctx;

    if (ep == HV_S2R_PMP_EP_CRASHLOG) {
        /* For guest-owned PMP (buffers already set up at boot), any EP 1 message is a crash. */
        soc_pmp_dump_crashlog(msg);
        return false;
    }
    if (ep == HV_S2R_ANS_EP_SYSLOG) {
        if (HV_S2R_ANS_TYPE(msg) == HV_S2R_ANS_SYSLOG_LOG) {
            struct asc_message m = {.msg0 = msg, .msg1 = ep};
            (void)asc_send(hw->asc, &m);
        }
        return true;
    }
    if (ep == HV_S2R_ANS_EP_IOREPORT) {
        u32 type = HV_S2R_ANS_TYPE(msg);
        if (type == HV_S2R_ANS_IOREPORT_NOTE1 || type == HV_S2R_ANS_IOREPORT_NOTE2) {
            struct asc_message m = {.msg0 = msg, .msg1 = ep};
            (void)asc_send(hw->asc, &m);
        }
        return true;
    }
    if (ep == HV_S2R_ANS_EP_OSLOG) {
        u32 type = HV_S2R_ANS_OSLOG_TYPE(msg);
        if (type == 1 || type == 3 || type == 4 || type == 5) {
            struct asc_message m = {.msg0 = msg, .msg1 = ep};
            (void)asc_send(hw->asc, &m);
        }
        return true;
    }
    if (ep == SOC_PMP_EP_COREANALYT) {
        u64 ca_type = (msg >> SOC_PMP_CA_TYPE_SHIFT) & SOC_PMP_CA_TYPE_MASK;
        if (ca_type == SOC_PMP_CA_EVENT) {
            struct asc_message m = {
                .msg0 = ((u64)SOC_PMP_CA_EVENT_ACK << SOC_PMP_CA_TYPE_SHIFT) |
                        (msg & SOC_PMP_CA_EVENT_ID),
                .msg1 = ep,
            };
            (void)asc_send(hw->asc, &m);
        }
        return true;
    }
    return true;
}

static const struct hv_s2r_ans_io soc_pmp_rtkit_io = {
    .ctx = &soc_pmp_hw,
    .powered = soc_pmp_powered,
    .cpu_r32 = soc_ans_cpu_r32,
    .cpu_w32 = soc_ans_cpu_w32,
    .can_send = soc_ans_can_send,
    .can_recv = soc_ans_can_recv,
    .send = soc_ans_send,
    .recv = soc_ans_recv,
    .recv_enable = soc_ans_recv_enable,
    .faulted = soc_ans_faulted,
    .delay_us = soc_delay,
    .oslog_echo = true,
};

/* hv_s2r_pmp.h, 17-20: the PMP's request table: 16-byte read entries, 8-byte write entries one
 * window further on (Linux pmp-report.c, Glass ApplePmpReport.c) */
#define SOC_PMP_PTD_WRITE       0x10000u
#define SOC_PMP_PTD_READ_ENTRY  16u
#define SOC_PMP_PTD_WRITE_ENTRY 8u
#define SOC_PMP_PTD_RECORD      32u /* ADT ptd-range: id, first entry, entries, 0, name */
#define SOC_PMP_PTD_STATUS      2u
#define SOC_PMP_PTD_PS_REQ      10u
#define SOC_PMP_PTD_PS_ACK      11u
#define SOC_PMP_PTD_PERF        12u

static u64 soc_pmp_ptd;

static uint64_t soc_pmp_ptd_read(void *ctx, uint32_t entry)
{
    (void)ctx;
    return read64(soc_pmp_ptd + entry * SOC_PMP_PTD_READ_ENTRY);
}

static void soc_pmp_ptd_write(void *ctx, uint32_t entry, uint64_t val)
{
    (void)ctx;
    write64(soc_pmp_ptd + SOC_PMP_PTD_WRITE + entry * SOC_PMP_PTD_WRITE_ENTRY, val);
}

static bool soc_pmp_dev_name_eq(const u8 *rec_name, const char *lit)
{
    size_t n = strlen(lit);
    if (n > 8u || memcmp(rec_name, lit, n) != 0)
        return false;
    for (size_t i = n; i < 8u; i++)
        if (rec_name[i] != 0)
            return false;
    return true;
}

static bool soc_gpu_have;

static uint64_t soc_pmp_wake_off_devices(void *ctx, uint32_t *perf_skip_mask)
{
    (void)ctx;
    uint64_t skip = 0;
    uint32_t pskip = 0;

    if (soc_pmp_agx_bit >= 0 && soc_pmp_agx_bit < 64) {
        bool gpu_off = soc_gpu_have ? (((read32(HV_S2R_T8142_GPU_PS) >> 4) & 0xfu) == 0)
                                    : (pmgr_adt_is_powered("/arm-io/sgx") == 0);
        if (gpu_off) {
            skip |= BIT(soc_pmp_agx_bit);
            if (soc_pmp_agx_dvfs >= 0 && soc_pmp_agx_dvfs < 32)
                pskip |= (1u << soc_pmp_agx_dvfs);
        }
    }
    if (soc_pmp_disp_bit >= 0 && soc_pmp_disp_bit < 64) {
        int dp = pmgr_adt_is_powered("/arm-io/dcp");
        if (dp < 0)
            dp = pmgr_name_is_powered(0, "DISP0_CPU0");
        if (dp == 0) {
            skip |= BIT(soc_pmp_disp_bit);
            if (soc_pmp_disp_dvfs >= 0 && soc_pmp_disp_dvfs < 32)
                pskip |= (1u << soc_pmp_disp_dvfs);
        }
    }
    if (perf_skip_mask)
        *perf_skip_mask = pskip;
    return skip;
}

static struct hv_s2r_pmp_requests soc_pmp_requests = {
    .read = soc_pmp_ptd_read,
    .write = soc_pmp_ptd_write,
    .wake_off_devices = soc_pmp_wake_off_devices,
};

static struct hv_s2r_pmp_io soc_pmp_io = {
    .rtkit = &soc_pmp_rtkit_io,
    .dart_sig = soc_pmp_dart_sig,
    .sram_sig = soc_pmp_sram_sig,
    .dapf_replay = soc_pmp_dapf_replay,
    .handle = soc_pmp_handle,
};

/* Everything from the ADT, or no table at all (hv_s2r_pmp.h, 20). */
static bool soc_pmp_ptd_init(int *path, int pmp, int nub)
{
    struct hv_s2r_pmp_requests *q = &soc_pmp_requests;
    u32 idx, len = 0, first[3], found = 0;
    u64 upd = 0, upd_size = 0;

    soc_pmp_io.requests = NULL;
    q->status = 0;
    soc_pmp_agx_bit = soc_pmp_agx_dvfs = -1;
    soc_pmp_disp_bit = soc_pmp_disp_dvfs = -1;
    if (ADT_GETPROP(adt, pmp, "ptd-update-reg-index", &idx) < 0 || idx > 15 ||
        adt_get_reg(adt, path, "reg", idx, &upd, &upd_size) < 0 || upd < SOC_PMP_PTD_WRITE ||
        ADT_GETPROP(adt, nub, "soc-device-ps-group", &q->devices) < 0 || !q->devices)
        return false;

    const u8 *table = adt_getprop(adt, nub, "ptd-range", &len);
    if (!table || len % SOC_PMP_PTD_RECORD)
        return false;
    for (u32 pos = 0; pos < len; pos += SOC_PMP_PTD_RECORD) {
        u32 r[3]; /* id, first entry, entries */

        memcpy(r, table + pos, sizeof(r));
        if (r[0] == SOC_PMP_PTD_STATUS && r[2] >= 1 && r[1] < SOC_PMP_PTD_WRITE &&
            (u64)(r[1] + 1u) * SOC_PMP_PTD_READ_ENTRY <= SOC_PMP_PTD_WRITE) {
            q->status = r[1];
            continue;
        }
        if (r[0] < SOC_PMP_PTD_PS_REQ || r[0] > SOC_PMP_PTD_PERF)
            continue;
        u32 i = r[0] - SOC_PMP_PTD_PS_REQ;
        if ((found & BIT(i)) || !r[2] || r[2] > HV_S2R_PMP_PERF_MAX || r[1] >= SOC_PMP_PTD_WRITE ||
            (u64)(r[1] + r[2]) * SOC_PMP_PTD_READ_ENTRY > SOC_PMP_PTD_WRITE ||
            (u64)(r[1] + r[2]) * SOC_PMP_PTD_WRITE_ENTRY > upd_size)
            return false;
        found |= BIT(i);
        first[i] = r[1];
        if (r[0] == SOC_PMP_PTD_PERF)
            q->perf_n = r[2];
    }
    if (found != 7)
        return false;
    q->request = first[0];
    q->ack = first[1];
    q->perf = first[2];
    soc_pmp_ptd = upd - SOC_PMP_PTD_WRITE;

    u32 dev_len = 0;
    const u8 *devs = adt_getprop(adt, nub, "soc-device", &dev_len);
    if (devs && dev_len >= SOC_PMP_DEV_REC_SIZE) {
        u32 cnt = dev_len / SOC_PMP_DEV_REC_SIZE;
        u32 dvfs_ord = 0;
        for (u32 i = 0; i < cnt; i++) {
            const u8 *rec = devs + i * SOC_PMP_DEV_REC_SIZE;
            u32 dvfs_sel = 0;
            memcpy(&dvfs_sel, rec + SOC_PMP_DEV_DVFS_OFF, sizeof(dvfs_sel));
            const u8 *nm = rec + SOC_PMP_DEV_NAME_OFF;
            if (soc_pmp_agx_bit < 0 &&
                (soc_pmp_dev_name_eq(nm, "AGX") || soc_pmp_dev_name_eq(nm, "GFX_"))) {
                soc_pmp_agx_bit = (int)i;
                if (dvfs_sel != 0 && dvfs_ord < q->perf_n)
                    soc_pmp_agx_dvfs = (int)dvfs_ord;
            }
            if (soc_pmp_disp_bit < 0 &&
                (soc_pmp_dev_name_eq(nm, "DISPINT") || soc_pmp_dev_name_eq(nm, "DISP") ||
                 soc_pmp_dev_name_eq(nm, "DISP0"))) {
                soc_pmp_disp_bit = (int)i;
                if (dvfs_sel != 0 && dvfs_ord < q->perf_n)
                    soc_pmp_disp_dvfs = (int)dvfs_ord;
            }
            if (dvfs_sel != 0)
                dvfs_ord++;
        }
    }

    soc_pmp_io.requests = q;
    return true;
}

static void soc_pmp_init(void)
{
    int path[8];
    u64 cpu = 0, cpu_size = 0, dbase = 0, dsize = 0, sbase = 0, ssize = 0;
    u32 sid = 0;

    soc_pmp_have = false;
    soc_pmp_given_up = false;
    if (adt_path_offset_trace(adt, SOC_PMP_PATH, path) < 0 ||
        adt_get_reg(adt, path, "reg", 0, &cpu, &cpu_size) < 0 || !cpu ||
        cpu_size < HV_S2R_ANS_CPU_STATUS + sizeof(u32))
        return;
    if (adt_path_offset_trace(adt, SOC_PMP_DART_PATH, path) < 0 ||
        adt_get_reg(adt, path, "reg", 0, &dbase, &dsize) < 0 || !dbase || dsize < 0x4000)
        return;
    int map = adt_path_offset(adt, SOC_PMP_DART_MAP_PATH);
    if (map >= 0)
        (void)ADT_GETPROP(adt, map, "reg", &sid);
    int nub = adt_path_offset(adt, SOC_PMP_NUB_PATH);
    if (nub < 0 || ADT_GETPROP(adt, nub, "region-base", &sbase) < 0 ||
        ADT_GETPROP(adt, nub, "region-size", &ssize) < 0 || !sbase || ssize < 0x100)
        return;
    asc_dev_t *asc = asc_init(SOC_PMP_PATH);
    if (!asc || asc_is_v8(asc))
        return;
    int pmp = adt_path_offset_trace(adt, SOC_PMP_PATH, path);
    bool table = pmp >= 0 && soc_pmp_ptd_init(path, pmp, nub);

    soc_pmp_hw.cpu = cpu;
    soc_pmp_hw.asc = asc;
    soc_pmp_dart_base = dbase;
    soc_pmp_dart_size = dsize;
    soc_pmp_sid = sid;
    soc_pmp_sram_base = sbase;
    soc_pmp_sram_size = ssize;
    soc_pmp_have = true;
    printf("HV: s2r: soc: passive PMP S2R ready (cpu 0x%lx, dart 0x%lx sid %u, sram 0x%lx/0x%lx, "
           "requests %s)\n",
           cpu, dbase, sid, sbase, ssize, table ? "found" : "not found");
}

int hv_s2r_soc_pmp_ready(void)
{
    return hv_s2r_soc_can_commit() && soc_pmp_have && !soc_pmp_given_up;
}

/* 23: reads only; handles guest-owned PMP running under ApplePmp.sys or already stopped. */
static bool soc_pmp_check(struct s2r_soc *s, bool first)
{
    if (!soc_pmp_have || soc_pmp_given_up) {
        s->pmp_guest_running = false;
        return true;
    }

    enum exc_guard_t saved = exc_guard;
    exc_guard = GUARD_MARK | GUARD_SILENT;
    soc_ans_exc = exc_count;

    bool powered = soc_pmp_powered(NULL);
    u32 ctrl = powered ? read32(soc_pmp_hw.cpu + HV_S2R_ANS_CPU_CONTROL) : 0;
    bool faulted = soc_ans_faulted(NULL);
    if (faulted) {
        exc_guard = saved;
        s->pmp_guest_running = false;
        s->refused = HV_S2R_SOC_PMP;
        s->pmp_refused = HV_S2R_PMP_FAULT;
        return false;
    }
    if (!powered || !(ctrl & HV_S2R_ANS_CPU_CONTROL_RUN)) {
        /* Guest never started PMP or already stopped it cleanly: nothing to stop. */
        exc_guard = saved;
        s->pmp_guest_running = false;
        s->pmp.rtkit.checked = false;
        s->pmp.rtkit.stopped = false;
        return true;
    }

    s->pmp_guest_running = true;
    enum hv_s2r_pmp_check r = hv_s2r_pmp_check(&s->pmp, &soc_pmp_io, true, false, first);
    exc_guard = saved;
    if (r == HV_S2R_PMP_OK || r == HV_S2R_PMP_GIVEN_UP)
        return true;
    s->refused = HV_S2R_SOC_PMP;
    s->pmp_refused = r;
    printf("HV: s2r: soc: no sleep: guest PMP cannot be stopped for one (%u: CPU 0x%x, other "
           "messages %u, last 0x%lx on 0x%x)\n",
           r, s->pmp.control, s->pmp.rtkit.other, s->pmp.rtkit.other_msg, s->pmp.rtkit.other_ep);
    return false;
}

static void soc_pmp_withdraw(struct s2r_soc *s)
{
    if (!s->pmp_guest_running)
        return;
    enum exc_guard_t saved = exc_guard;
    exc_guard = GUARD_MARK | GUARD_SILENT;
    soc_ans_exc = exc_count;
    hv_s2r_pmp_withdraw(&s->pmp, &soc_pmp_io);
    exc_guard = saved;
}

static void soc_pmp_restore_requests(struct s2r_soc *s)
{
    if (!s->pmp_guest_running)
        return;
    enum exc_guard_t saved = exc_guard;
    exc_guard = GUARD_MARK | GUARD_SILENT;
    soc_ans_exc = exc_count;
    bool back = hv_s2r_pmp_restore_requests(&s->pmp, &soc_pmp_io, true);
    exc_guard = saved;
    if (!back)
        printf("HV: s2r: soc: the PMP did not take its requests back (crashed %d, requests "
               "0x%lx)\n",
               s->pmp.restore_crashed, s->pmp.restored_request);
}

static void soc_pmp_stop(struct s2r_soc *s)
{
    if (!s->pmp_guest_running)
        return;
    enum exc_guard_t saved = exc_guard;
    exc_guard = GUARD_MARK | GUARD_SILENT;
    soc_ans_exc = exc_count;
    hv_s2r_pmp_stop(&s->pmp, &soc_pmp_io);
    exc_guard = saved;
}

static void soc_pmp_woke(struct s2r_soc *s)
{
    if (!s->pmp_guest_running)
        return;
    enum exc_guard_t saved = exc_guard;
    exc_guard = GUARD_MARK | GUARD_SILENT;
    soc_ans_exc = exc_count;
    (void)pmgr_adt_power_enable(SOC_PMP_DART_PATH);
    (void)pmgr_adt_power_enable(SOC_PMP_PATH);
    enum hv_s2r_pmp_wake w = hv_s2r_pmp_woke(&s->pmp, &soc_pmp_io);
    exc_guard = saved;
    if (w != HV_S2R_PMP_WOKE)
        soc_pmp_given_up = true;
    printf("HV: s2r: soc: guest PMP wake %u (hello %d v%u, map %u, IOP 0x%x AP 0x%x, %u us, "
           "%u read, %u handled)\n",
           w, s->pmp.hello, s->pmp.version, s->pmp.epmap_parts, s->pmp.iop_state, s->pmp.ap_state,
           s->pmp.wake_us, s->pmp.seen, s->pmp.handled);
    const struct hv_s2r_ans *r = &s->pmp.rtkit;
    printf("HV: s2r: soc: guest PMP stop %u (AP 0x%x IOP 0x%x CPU 0x%x of 0x%x, %u us; %u read, %u "
           "echoed, %u other, last 0x%lx on 0x%x%s)\n",
           r->stop_error, r->ap_state, r->iop_state, r->status, s->pmp.control, r->stop_us, r->seen,
           r->echoed, r->other, r->other_msg, r->other_ep, r->faulted ? ", faulted" : "");
    if (soc_pmp_io.requests)
        printf(
            "HV: s2r: soc: guest PMP requests 0x%lx -> 0x%lx, status 0x%lx (%u us), taken 0x%lx, "
            "0x%lx after %u us without, 0x%lx after %u us with them again%s\n",
            s->pmp.request, s->pmp.restored_request, s->pmp.status_wake, s->pmp.status_us,
            s->pmp.ack_before, s->pmp.ack_down, s->pmp.down_us, s->pmp.ack_up, s->pmp.up_us,
            s->pmp.restore_crashed ? " (crashed)" : "");
}

/* AP GPIO pin controller save/restore across deep sleep (Linux sleep.c). */
static void soc_pins_init(void)
{
    int path[8];
    u64 base = 0, size = 0;
    u32 npins = 0, ngroups = 0;

    soc_pins_base = 0;
    soc_pins_npins = 0;
    soc_pins_ngroups = 0;
    memset(soc_pins_skip, 0, sizeof(soc_pins_skip));
    soc_pins_perst = -1;
    soc_pins_perst_high = false;

    int node = adt_path_offset_trace(adt, "/arm-io/gpio0", path);
    if (node < 0 || adt_get_reg(adt, path, "reg", 0, &base, &size) < 0 || !base || size < 0x1000)
        return;
    if (ADT_GETPROP(adt, node, "#gpio-pins", &npins) < 0 || !npins || npins > S2R_SOC_PIN_MAX ||
        ADT_GETPROP(adt, node, "#gpio-int-groups", &ngroups) < 0 || !ngroups || ngroups > 16)
        return;

    u32 skip_len = 0;
    const u32 *skip = adt_getprop(adt, node, "no-restore-gpio-pins", &skip_len);
    if (skip && skip_len >= sizeof(u32)) {
        for (u32 i = 0; i < skip_len / sizeof(u32); i++) {
            u32 pin = skip[i];
            if (pin < npins)
                soc_pins_skip[pin / 64] |= BIT(pin % 64);
        }
    }

    int bridge = adt_path_offset(adt, "/arm-io/apcie/pci-bridge0");
    u32 fn[4];
    u32 fn_len = 0;
    const u8 *fnp = bridge >= 0 ? adt_getprop(adt, bridge, "function-perst", &fn_len) : NULL;
    if (fnp && fn_len == sizeof(fn)) {
        memcpy(fn, fnp, sizeof(fn));
        if (fn[1] == 0x4750494fU && fn[2] < npins) {
            soc_pins_perst = (int)fn[2];
            soc_pins_perst_high = (fn[3] != 0);
        }
    }

    soc_pins_base = base;
    soc_pins_npins = npins;
    soc_pins_ngroups = ngroups;
    printf("HV: s2r: soc: AP gpio0 at 0x%lx (%u pins, %u groups, perst %d)\n", base, npins, ngroups,
           soc_pins_perst);
}

static bool soc_pin_skipped(u32 pin)
{
    return (soc_pins_skip[pin / 64] & BIT(pin % 64)) != 0;
}

static void soc_pins_save(struct s2r_soc *s)
{
    s->pins_saved_valid = false;
    if (!soc_pins_base)
        return;
    for (u32 pin = 0; pin < soc_pins_npins; pin++) {
        if (!soc_pin_skipped(pin))
            s->pins_saved[pin] = read32(soc_pins_base + S2R_SOC_PIN_REG(pin));
    }
    s->pins_saved_valid = true;
}

static void soc_pins_restore(struct s2r_soc *s)
{
    if (!soc_pins_base || !s->pins_saved_valid)
        return;
    s->pins_saved_valid = false;

    write32(soc_pins_base + S2R_SOC_PIN_CTL, 1);
    u32 words = (soc_pins_npins + 31u) / 32u;
    for (u32 grp = 0; grp < soc_pins_ngroups; grp++) {
        for (u32 w = 0; w < words; w++)
            write32(soc_pins_base + S2R_SOC_PIN_IRQ(grp, w), 0xffffffffU);
    }
    for (u32 pin = 0; pin < soc_pins_npins; pin++) {
        if (soc_pin_skipped(pin))
            continue;
        u64 reg = soc_pins_base + S2R_SOC_PIN_REG(pin);
        u32 want = s->pins_saved[pin];
        if ((int)pin == soc_pins_perst)
            want = (want & ~(S2R_SOC_PIN_MODE | S2R_SOC_PIN_MODE_HI | S2R_SOC_PIN_DATA)) |
                   S2R_SOC_PIN_MODE_OUT | (soc_pins_perst_high ? S2R_SOC_PIN_DATA : 0);
        u32 cur = read32(reg);
        write32(reg, cur);
        if (want & S2R_SOC_PIN_LOCK)
            write32(reg, want & ~S2R_SOC_PIN_LOCK);
        write32(reg, want);
    }
}

/* 30: after every refusal; never calls the sleep off */
static void soc_usb_save(struct s2r_soc *s)
{
    enum exc_guard_t saved = exc_guard;
    u32 faults = exc_count;

    exc_guard = GUARD_MARK | GUARD_SILENT;
    hv_s2r_t8142_usb_save(&s->u, &soc_io, soc_usb_ports);
    sysop("dsb sy");
    exc_guard = saved;
    s->usb_faults = exc_count - faults;
}

/* 30: under the watchdog, every domain back, before any core runs the guest */
static void soc_usb_restore(struct s2r_soc *s)
{
    enum exc_guard_t saved = exc_guard;
    u32 faults = exc_count;

    exc_guard = GUARD_MARK | GUARD_SILENT;
    (void)hv_s2r_t8142_usb_restore(&s->u, &soc_io, soc_usb_ports);
    sysop("dsb sy");
    exc_guard = saved;
    s->usb_faults += exc_count - faults;
}

/* 22: after every refusal; never calls the sleep off */
static void soc_ans_stop(struct s2r_soc *s)
{
    enum exc_guard_t saved = exc_guard;

    exc_guard = GUARD_MARK | GUARD_SILENT;
    soc_ans_exc = exc_count;
    hv_s2r_ans_stop(&s->ans, &soc_ans_io);
    exc_guard = saved;
}

/* 25: each role's CPU and mailbox, through the SSD's plain accessors above */
static struct soc_ans_hw soc_gpu_hw[HV_S2R_T8142_GPU_ROLES];

/* clang-format off */
#define SOC_GPU_IO(n)                                                                              \
    {                                                                                              \
        .ctx = &soc_gpu_hw[n], .cpu_r32 = soc_ans_cpu_r32, .cpu_w32 = soc_ans_cpu_w32,             \
        .can_send = soc_ans_can_send, .can_recv = soc_ans_can_recv, .send = soc_ans_send,          \
        .recv = soc_ans_recv, .recv_enable = soc_ans_recv_enable, .faulted = soc_ans_faulted,      \
        .delay_us = soc_delay, .oslog_echo = false, /* as Linux for the GPU */                     \
    }
/* clang-format on */
static const struct hv_s2r_ans_io soc_gpu_io[HV_S2R_T8142_GPU_ROLES] = {SOC_GPU_IO(0),
                                                                        SOC_GPU_IO(1)};

/* 25: after every refusal; never calls the sleep off */
static void soc_gpu_stop(struct s2r_soc *s)
{
    static const struct hv_s2r_ans_io *const asc[HV_S2R_T8142_GPU_ROLES] = {&soc_gpu_io[0],
                                                                            &soc_gpu_io[1]};
    enum exc_guard_t saved = exc_guard;

    s->g.ran = false;
    if (!soc_gpu_have)
        return; /* the query found its power word off */
    exc_guard = GUARD_MARK | GUARD_SILENT;
    soc_ans_exc = exc_count;
    hv_s2r_t8142_gpu_stop(&s->g, &soc_io, asc);
    exc_guard = saved;
}

/* The first power word that did not come back, whichever part of the way back it was. */
static u64 soc_late_pa(const struct s2r_soc *s)
{
    return s->s.late_pa ? s->s.late_pa : s->x.late_pa ? s->x.late_pa : s->c.late_pa;
}

static u32 soc_late(const struct s2r_soc *s)
{
    u64 pa = soc_late_pa(s);
    int aon;
    u32 off = hv_s2r_t8142_ps_offset(pa, &aon);

    return pa ? hv_exit_slept_word(aon, off) : HV_EXIT_SLEPT_NONE;
}

/* 11, 12: what the steps of a sleep found, for its first ones and for one that is not whole */
static void soc_report(const struct s2r_soc *s)
{
    if (soc_sleeps >= 3 && s->failure == HV_S2R_SOC_WHOLE)
        return;
    printf("HV: s2r: soc: down: still on 0x%x + %u, PCIe %s, raise late 0x%x, unanswered 0x%x, "
           "still on 0x%x, alarm %d in %u s for a timer in %ld ms\n",
           s->s.still_on, s->c.still_on, s->p.fabric ? "stopped" : "only lowered", s->p.raise_late,
           s->p.unanswered, s->p.still_on, s->c.alarm_ret, s->seconds, (s64)soc_timer_ms);
    printf("HV: s2r: soc: up: slept %lu ticks, woken by", s->k.slept);
    for (unsigned int i = 0; i < HV_S2R_T8142_WAKE_WORDS; i++)
        if (s->c.woke[i])
            printf(" %u:0x%x", i, s->c.woke[i]);
    printf("; late: clusters 0x%x, words %u of %u, dcpext %u, others %u (first 0x%lx, now 0x%x), "
           "PCIe 0x%x; memory lost 0x%x, RTC %d, clock %d flags 0x%x; slow %u (first 0x%lx)\n",
           s->s.cluster_late, s->s.ps_late, s->s.ps_rewoken, s->x.late, s->c.late, soc_late_pa(s),
           soc_late_pa(s) ? read32(soc_late_pa(s)) : 0, s->p.late, s->s.cfg_lost, s->c.rtc_ret,
           s->c.clock_ret, s->k.flags, s->c.slow, s->c.slow_pa);
}

static void soc_gpu_report(const struct hv_s2r_t8142_gpu *g)
{
    if (!g->ran)
        return;
    printf("HV: s2r: soc: GPU word 0x%x%s, stopped 0x%x, now 0x%x%s\n", g->entry,
           g->raise_late ? " did not come on" : "", g->stopped, g->lowered,
           g->lower_late ? " did not go off" : "");
    for (unsigned int i = 0; i < HV_S2R_T8142_GPU_ROLES; i++) {
        const struct hv_s2r_ans *r = &g->role[i];

        if (g->stopped & BIT(i))
            printf("HV: s2r: soc: GPU %s stop %u (AP 0x%x IOP 0x%x CPU 0x%x, %u us; %u read, %u "
                   "echoed, %u other%s)\n",
                   i ? "GFX1" : "GFX", r->stop_error, r->ap_state, r->iop_state, r->status,
                   r->stop_us, r->seen, r->echoed, r->other, r->faulted ? ", faulted" : "");
    }
}

static void soc_usb_look(const char *when, const struct hv_s2r_t8142_usb_look *l)
{
    printf("; %s AON 0x%x mux 0x%x NSO 0x%x PHY 0x%x 0x%x DART 0x%x 0x%x 0x%x xHCI 0x%x 0x%x", when,
           l->aon, l->mux, l->nso, l->usbctl, l->ctl, l->ttbr, l->tcr, l->streams, l->cmd, l->sts);
}

/* 30: for the first sleeps and for one that cost a port */
static void soc_usb_report(const struct s2r_soc *s)
{
    const struct hv_s2r_t8142_usb *u = &s->u;

    for (unsigned int i = 0; i < HV_S2R_T8142_USB_PORTS; i++) {
        const struct hv_s2r_t8142_usb_state *p = &u->port[i];

        if (!soc_usb_ports[i].dwc || (soc_sleeps >= 3 && !u->failed[i] && !s->usb_faults))
            continue;
        printf("HV: s2r: soc: USB port %u: ", i);
        if (u->unpowered & BIT(i))
            printf("not powered before the sleep");
        else if (u->failed[i])
            printf("NOT set up again, step %u", u->failed[i]);
        else if (u->restored & BIT(i))
            printf("set up again, registers different 0x%x", u->differs[i]);
        else if (u->kept & BIT(i))
            printf("lost nothing");
        else
            printf("not the guest's");
        printf("; faults %u; power", s->usb_faults);
        for (u32 w = 0; w < soc_usb_ports[i].ps_n; w++)
            printf(" 0x%x", p->ps[w]);
        soc_usb_look("before", &p->slept);
        if ((u->kept | u->restored) & BIT(i) || u->failed[i])
            soc_usb_look("woke", &p->woke);
        if (u->restored & BIT(i) || u->failed[i])
            soc_usb_look("now", &p->now);
        printf("\n");
    }
}

/* 22: under the watchdog, once the PCIe block is back */
static void soc_ans_woke(struct s2r_soc *s)
{
    enum exc_guard_t saved = exc_guard;
    struct hv_s2r_ans *a = &s->ans;

    exc_guard = GUARD_MARK | GUARD_SILENT;
    soc_ans_exc = exc_count;
    hv_s2r_ans_woke(a, &soc_ans_io);
    exc_guard = saved;
    printf("HV: s2r: soc: ANS stop %u (AP 0x%x IOP 0x%x CPU 0x%x, %u us; %u read, %u echoed, %u "
           "other, %u dropped%s)%s\n",
           a->stop_error, a->ap_state, a->iop_state, a->status, a->stop_us, a->seen, a->echoed,
           a->other, a->echoes_dropped, a->faulted ? ", faulted" : "",
           a->woke_off ? "; its domain read off, its mailbox left as it was" : "");
}

/* 1 */
static bool soc_windows_ok(const struct hv_s2r_t8142_window *w, size_t n, const char *what)
{
    for (size_t i = 0; i < n; i++) {
        int path[8];
        u64 base = 0, size = 0;

        if (adt_path_offset_trace(adt, w[i].node, path) < 0 ||
            adt_get_reg(adt, path, "reg", w[i].idx, &base, &size) < 0 ||
            !hv_s2r_soc_window_ok(w[i].reg_base, w[i].offset, w[i].size, base, size)) {
            printf("HV: s2r: soc: %s window %s[%d] at 0x%lx+0x%x (0x%x) is not this machine's "
                   "(ADT 0x%lx, 0x%lx)\n",
                   what, w[i].node, w[i].idx, (u64)w[i].reg_base, w[i].offset, w[i].size, base,
                   size);
            return false;
        }
    }
    return true;
}

/* 7, 14: the AIC as hv_s2r_aic.h reads it, from aura's own. */
static bool soc_aic_layout(void)
{
    if (!aic || aic->version != 3 || aic->nr_die > HV_S2R_AIC_MAX_DIES ||
        aic->extintrcfg_stride != aic->intmaskset_stride ||
        aic->intmaskset_stride != aic->intmaskclear_stride)
        return false;
    soc_aic = (struct hv_s2r_aic_layout){
        .base = aic->base,
        .version = aic->version,
        .nr_die = aic->nr_die,
        .nr_irq = aic->nr_irq,
        .max_irq = aic->max_irq,
        .die_stride = aic->extintrcfg_stride,
        .event = aic->regs.event,
        .irq_cfg = aic->regs.config,
        .sw_set = aic->regs.sw_set,
        .sw_clr = aic->regs.sw_clr,
        .mask_set = aic->regs.mask_set,
        .mask_clr = aic->regs.mask_clr,
    };
    soc_cfg_words = soc_aic.nr_die * soc_aic.nr_irq;
    soc_cfg = memalign(64, soc_cfg_words * sizeof(*soc_cfg));
    return soc_cfg != NULL;
}

/*
 * 18: the SMC nub's region-base and region-size, and where they lie against /arm-io's ranges.
 * That they are the SMC's SRAM is not settled (hv_s2r_smc.h, 2): only a window aura maps as
 * device memory is taken, and every M5 boot says which it was.
 */
static enum hv_s2r_smc_window soc_smc_window(u64 *base, u64 *size)
{
    int nub = adt_path_offset(adt, "/arm-io/smc/iop-smc-nub");
    int io = adt_path_offset(adt, "/arm-io");
    u32 len = 0;
    const u32 *ranges = io < 0 ? NULL : adt_getprop(adt, io, "ranges", &len);
    bool have = nub >= 0 && ADT_GETPROP(adt, nub, "region-base", base) >= 0 &&
                ADT_GETPROP(adt, nub, "region-size", size) >= 0;
    enum hv_s2r_smc_window w =
        have ? hv_s2r_smc_window(ranges, ranges ? len : 0, *base, *size) : HV_S2R_SMC_WINDOW_NONE;
    static const char *const says[] = {
        [HV_S2R_SMC_WINDOW_NONE] = "in no /arm-io range",
        [HV_S2R_SMC_WINDOW_DEVICE] = "inside /arm-io's device ranges",
        [HV_S2R_SMC_WINDOW_BUS] = "a bus address of /arm-io's, not taken",
    };

    if (!have)
        printf("HV: s2r: soc: SMC nub: no region-base or region-size\n");
    else
        printf("HV: s2r: soc: SMC nub: region-base 0x%lx region-size 0x%lx: %s\n", *base, *size,
               says[w]);
    return have ? w : HV_S2R_SMC_WINDOW_NONE;
}

/* 18: which bits of the SMC's wake record are the button and the lid (hv_s2r_smc.h, 4) */
static void soc_smc_wake_names(void)
{
    int pmu = adt_path_offset(adt, "/arm-io/smc/iop-smc-nub/smc-pmu");
    char prop[24];

    memset(&soc_wake_bits, 0, sizeof(soc_wake_bits));
    for (unsigned int bit = 0; pmu >= 0 && bit < 64; bit++) {
        u32 len = 0;

        snprintf(prop, sizeof(prop), "event_name-bit%u", bit);

        const void *name = adt_getprop(adt, pmu, prop, &len);

        hv_s2r_smc_wake_name(&soc_wake_bits, bit, name, len);
    }
    printf("HV: s2r: soc: SMC wake record: button 0x%lx, lid 0x%lx\n", soc_wake_bits.button,
           soc_wake_bits.lid);
}

/* 18 */
static bool soc_smc_init(void)
{
    u64 base = 0, size = 0;

    if (soc_smc_window(&base, &size) != HV_S2R_SMC_WINDOW_DEVICE)
        return false;
    soc_smc_asc = asc_init("/arm-io/smc");
    if (!soc_smc_asc) {
        printf("HV: s2r: soc: no SMC mailbox in the ADT\n");
        return false;
    }
    soc_smc_io.ctx = soc_smc_asc;
    soc_smc_base = base;
    soc_smc_size = size;
    soc_smc_wake_names();
    __atomic_store_n(&soc_smc_ready, true, __ATOMIC_RELEASE);
    return true;
}

/*
 * 24: a port is lowered only with its ASC where the ADT has it, and its CPU word the one the
 * query reads for it (hv_soc_sleep.h 12).
 */
static void soc_dispext_init(void)
{
    static const unsigned int coproc[HV_S2R_T8142_DISPEXT_PORTS] = {
        HV_SOC_SLEEP_COPROC_DCPEXT0,
        HV_SOC_SLEEP_COPROC_DCPEXT1,
    };

    soc_dispext_ports = 0;
    for (unsigned int j = 0; j < HV_S2R_T8142_DISPEXT_PORTS; j++) {
        unsigned long long word = 0, more = 0;
        u64 want = hv_s2r_t8142_dispext_cpu_word(j);

        if (!soc_windows_ok(&hv_s2r_t8142_dispext_windows[j], 1, "dispext"))
            continue;
        if (hv_soc_sleep_gate_word(coproc[j], 0, &word) || word != want ||
            !hv_soc_sleep_gate_word(coproc[j], 1, &more)) {
            printf("HV: s2r: soc: dcpext%u's CPU words are 0x%llx and 0x%llx, not 0x%lx alone; it "
                   "is not lowered\n",
                   j, word, more, want);
            continue;
        }
        soc_dispext_ports |= BIT(j);
    }
    printf("HV: s2r: soc: external display ports the commit lowers: 0x%x; their firmwares' domains "
           "on now: 0x%x\n",
           soc_dispext_ports, hv_s2r_t8142_dispext_pipes(&soc_io));
}

/*
 * 25: the GPU is stopped only with both its ASCs where the ADT has them, a mailbox aura can drive,
 * and its power word the only one the query reads for it (hv_soc_sleep.h 15).  Reads no register
 * of the GPU.
 */
static void soc_gpu_init(void)
{
    unsigned long long word = 0, more = 0;

    soc_gpu_have = false;
    if (!soc_windows_ok(hv_s2r_t8142_gpu_windows, HV_S2R_T8142_GPU_ROLES, "gpu"))
        return;
    if (hv_soc_sleep_gate_word(HV_SOC_SLEEP_COPROC_GPU, 0, &word) || word != HV_S2R_T8142_GPU_PS ||
        !hv_soc_sleep_gate_word(HV_SOC_SLEEP_COPROC_GPU, 1, &more)) {
        printf("HV: s2r: soc: the GPU's power words are 0x%llx and 0x%llx, not 0x%llx alone; it is "
               "not stopped\n",
               word, more, HV_S2R_T8142_GPU_PS);
        return;
    }
    for (unsigned int i = 0; i < HV_S2R_T8142_GPU_ROLES; i++) {
        const struct hv_s2r_t8142_window *w = &hv_s2r_t8142_gpu_windows[i];

        soc_gpu_hw[i].cpu = w->reg_base;
        soc_gpu_hw[i].asc = asc_init(w->node);
        if (!soc_gpu_hw[i].asc || asc_is_v8(soc_gpu_hw[i].asc)) {
            printf("HV: s2r: soc: no %s mailbox aura can drive; the GPU is not stopped\n", w->node);
            return;
        }
    }
    soc_gpu_have = true;
    printf("HV: s2r: soc: the commit stops the GPU\n");
}

/* 30: one block of a port; false when it is not in the ADT, or too small for what is used of it */
static bool soc_usb_block(const char *node, const char *compatible, int idx, u64 need, u64 *base)
{
    int path[8];
    u64 size = 0;
    int offset = adt_path_offset_trace(adt, node, path);

    return offset >= 0 && adt_is_compatible(adt, offset, compatible) &&
           adt_get_reg(adt, path, "reg", idx, base, &size) >= 0 && *base && size >= need;
}

/* 30: the settings the firmware gives a DART once, 24 bytes each */
static bool soc_usb_dart_regs(struct hv_s2r_t8142_usb_port *p, const char *node, const char *prop,
                              u64 base)
{
    int ret = tunables_validate_local(node, prop, HV_S2R_T8142_USB_DART_SIZE);
    u32 len = 0;

    if (ret)
        return ret > 0; /* a DART without any */

    const u8 *raw = adt_getprop(adt, adt_path_offset(adt, node), prop, &len);

    for (; len >= 24; raw += 24, len -= 24) {
        u32 at[2];
        u64 bits[2];

        memcpy(at, raw, sizeof(at));
        memcpy(bits, raw + sizeof(at), sizeof(bits));
        if (at[1] != 4 || p->dart_regs_n == HV_S2R_T8142_USB_DART_REGS)
            return false;
        p->dart_regs[p->dart_regs_n++] =
            (struct hv_s2r_t8142_usb_reg){base + at[0], (u32)bits[0], (u32)bits[1]};
    }
    return true;
}

/* 30: a controller's settings, 12 bytes each; one that the ADT does not have is not missed */
static bool soc_usb_settings(struct hv_s2r_t8142_usb_port *p, const char *node, const char *prop,
                             u64 base, u64 span)
{
    int offset = adt_path_offset(adt, node);
    u32 len = 0;
    const u8 *raw = offset < 0 ? NULL : adt_getprop(adt, offset, prop, &len);

    if (!raw)
        return true;
    if (tunables_validate_compact(node, prop, span))
        return false;
    for (; len >= 12; raw += 12, len -= 12) {
        u32 r[3];

        memcpy(r, raw, sizeof(r));
        if (p->settings_n == HV_S2R_T8142_USB_SETTINGS)
            return false;
        p->settings[p->settings_n++] =
            (struct hv_s2r_t8142_usb_reg){base + (r[0] & 0xffffff), r[1], r[2]};
    }
    return true;
}

static bool soc_usb_port(struct hv_s2r_t8142_usb_port *p, unsigned int n)
{
    char drd[32], phy[32], dart[32];
    u64 dwc = 0, cfg = 0;

    snprintf(drd, sizeof(drd), "/arm-io/usb-drd%u", n);
    snprintf(phy, sizeof(phy), "/arm-io/atc-phy%u", n);
    snprintf(dart, sizeof(dart), "/arm-io/dart-usb%u", n);
    if (!soc_usb_block(drd, "usb-drd,t8142", 0, HV_S2R_T8142_USB_DWC_SIZE, &dwc) ||
        !soc_usb_block(drd, "usb-drd,t8142", 1, HV_S2R_T8142_USB_CFG_SIZE, &cfg) ||
        !soc_usb_block(drd, "usb-drd,t8142", 3, HV_S2R_T8142_USB_PIPE_SIZE, &p->pipe) ||
        !soc_usb_block(phy, "atc-phy,t8142", 0, HV_S2R_T8142_USB_PHY_SIZE, &p->phy) ||
        !soc_usb_block(phy, "atc-phy,t8142", 1, HV_S2R_T8142_USB_EVT_SIZE, &p->evt) ||
        !soc_usb_block(dart, "dart,t8110", 0, HV_S2R_T8142_USB_DART_SIZE, &p->dart[0]) ||
        !soc_usb_block(dart, "dart,t8110", 1, HV_S2R_T8142_USB_DART_SIZE, &p->dart[1]))
        return false;

    if (ADT_GETPROP(adt, adt_path_offset(adt, dart), "sid-count", &p->sids) < 0 || !p->sids ||
        p->sids > HV_S2R_T8142_USB_SIDS ||
        !soc_usb_dart_regs(p, dart, "dart-tunables-instance-0", p->dart[0]) ||
        !soc_usb_dart_regs(p, dart, "dart-tunables-instance-1", p->dart[1]))
        return false;

    /* The UEFI firmware's order for a host */
    if (!soc_usb_settings(p, drd, "tunable_DRD_USB31_GBL_DEFAULT", dwc + 0xc100, 0x600) ||
        !soc_usb_settings(p, drd, "tunable_DRD_USB31_GBL_HOST", dwc + 0xc100, 0x600) ||
        !soc_usb_settings(p, drd, "tunable_LINK_REGS_DEFAULT", dwc + 0xd000, 0x800) ||
        !soc_usb_settings(p, drd, "tunable_DRD_USB31_DBG_DEFAULT", dwc + 0xd800, 0x800) ||
        !soc_usb_settings(p, drd, "tunable_PIPE_HANDLER_DEFAULT", p->pipe,
                          HV_S2R_T8142_USB_PIPE_SIZE) ||
        !soc_usb_settings(p, drd, "tunable_DRD_USB31_CFG_HOST", cfg, HV_S2R_T8142_USB_CFG_SIZE))
        return false;

    /* One more than fits, so that a longer list is not taken for a whole one */
    u64 ps[HV_S2R_T8142_USB_WORDS + 1];
    int words = pmgr_adt_collect_psregs(drd, ps, NULL, ARRAY_SIZE(ps));

    if (words <= 0 || words > HV_S2R_T8142_USB_WORDS)
        return false;
    memcpy(p->ps, ps, words * sizeof(ps[0]));
    p->ps_n = words;
    p->dwc = dwc; /* last: this is what says the port is there */
    return true;
}

static void soc_usb_init(void)
{
    u32 have = 0;

    for (unsigned int i = 0; i < HV_S2R_T8142_USB_PORTS; i++) {
        char drd[32];

        memset(&soc_usb_ports[i], 0, sizeof(soc_usb_ports[i]));
        snprintf(drd, sizeof(drd), "/arm-io/usb-drd%u", i);
        if (adt_path_offset(adt, drd) < 0)
            continue;
        if (soc_usb_port(&soc_usb_ports[i], i))
            have |= BIT(i);
        else
            printf("HV: s2r: soc: USB port %u is not as expected in the ADT; a sleep costs it\n",
                   i);
    }
    printf("HV: s2r: soc: USB ports set up again after a sleep: 0x%x\n", have);
}

int hv_s2r_soc_gpu_stops(void)
{
    return hv_s2r_soc_can_commit() && soc_gpu_have;
}

unsigned int hv_s2r_soc_dispext_ports(void)
{
    return hv_s2r_soc_can_commit() ? soc_dispext_ports : 0;
}

void hv_s2r_soc_init(void)
{
    if (chip_id != T8142) {
        printf("HV: s2r: soc: the sleep steps are the M5's (T8142) only; winsleep=5 stays off\n");
        return;
    }
    if (!soc_windows_ok(hv_s2r_t8142_windows, hv_s2r_t8142_window_count, "t8142") ||
        !soc_windows_ok(hv_s2r_t8142_commit_windows, hv_s2r_t8142_commit_window_count, "commit") ||
        !soc_windows_ok(hv_s2r_t8142_pcie_windows, hv_s2r_t8142_pcie_window_count, "pcie")) {
        printf("HV: s2r: soc: winsleep=5 stays off\n");
        return;
    }
    soc_dispext_init(); /* 24: a port that is not this machine's is only left out */
    soc_gpu_init();     /* 25: the same for the GPU */
    soc_pmp_init();     /* 23: passive discovery for guest-owned ApplePmp.sys */
    soc_pins_init();    /* AP GPIO pin save/restore across deep sleep */
    soc_usb_init();     /* 30: the same as 24 */
    if (!soc_aic_layout()) {
        printf("HV: s2r: soc: the AIC is not laid out as the save expects; winsleep=5 stays off\n");
        return;
    }
    if (!soc_smc_init()) {
        printf("HV: s2r: soc: the SMC cannot be told of the sleep; winsleep=5 stays off\n");
        return;
    }
    if (!soc_ans_init()) {
        printf("HV: s2r: soc: the SSD's coprocessor cannot be stopped; winsleep=5 stays off\n");
        return;
    }
    soc = memalign(__alignof__(*soc), sizeof(*soc));
    if (!soc || hv_s2r_cpu_boot_init()) {
        printf("HV: s2r: soc: no memory for the boot core's context; winsleep=5 stays off\n");
        free(soc);
        soc = NULL;
        return;
    }
    memset(soc, 0, sizeof(*soc));
    /* Enable E/P cluster power gates (iBoot leaves P-cluster bit 31 clear on T8142). */
    hv_s2r_t8142_pwrgate_enable(&soc_io);
    __atomic_store_n(&soc_ready, true, __ATOMIC_RELEASE);
    printf("HV: s2r: soc: winsleep=5 ready: the SoC sleeps in standby once the guest allows it\n");
}

void hv_s2r_soc_disarm(void)
{
    __atomic_store_n(&soc_allowed, 0, __ATOMIC_RELEASE);
    __atomic_store_n(&soc_ready, false, __ATOMIC_RELEASE);
}

int hv_s2r_soc_can_commit(void)
{
    return __atomic_load_n(&soc_ready, __ATOMIC_ACQUIRE) &&
           !__atomic_load_n(&soc_stopped, __ATOMIC_ACQUIRE);
}

/* 3: given with the standby epoch, taken back by the guest or by the epoch's end. */
unsigned long long hv_s2r_soc_allow(int allow)
{
    if (allow && !hv_s2r_soc_can_commit())
        return 0;
    __atomic_store_n(&soc_allowed, allow ? 1 : 0, __ATOMIC_RELEASE);
    return 1;
}

int hv_s2r_soc_allowed(void)
{
    return __atomic_load_n(&soc_allowed, __ATOMIC_ACQUIRE);
}

/* 18: AURASTBY op 7 */
unsigned long long hv_s2r_soc_smc_buffer(unsigned long long pa)
{
    if (!__atomic_load_n(&soc_ready, __ATOMIC_ACQUIRE) ||
        !__atomic_load_n(&soc_smc_ready, __ATOMIC_ACQUIRE))
        return 0;
    if (pa && !hv_s2r_smc_buffer_ok(soc_smc_base, soc_smc_size, pa)) {
        __atomic_store_n(&soc_smc_shmem, 0, __ATOMIC_RELEASE);
        return 0;
    }
    __atomic_store_n(&soc_smc_shmem, pa, __ATOMIC_RELEASE);
    if (pa)
        __atomic_store_n(&soc_smc_owed, false, __ATOMIC_RELEASE); /* 19 */
    return __atomic_load_n(&soc_smc_last, __ATOMIC_ACQUIRE);
}

/* 18: AURASTBY op 12 */
unsigned long long hv_s2r_soc_wake_record(void)
{
    return __atomic_load_n(&soc_wake_last, __ATOMIC_ACQUIRE);
}

unsigned long long hv_s2r_soc_wake_raw(void)
{
    return __atomic_load_n(&soc_wake_raw, __ATOMIC_ACQUIRE);
}

void hv_s2r_soc_tag_init(void)
{
    u64 seed = 0, smc_base = 0, smc_size = 0;
    u32 len = 0;
    int node = adt_path_offset(adt, "/chosen");
    const u8 *p = node < 0 ? NULL : adt_getprop(adt, node, "random-seed", &len);

    if (p && len >= sizeof(seed))
        memcpy(&seed, p, sizeof(seed));
    __atomic_store_n(&soc_boot_tag, hv_s2r_soc_boot_tag(seed, mrs(CNTPCT_EL0)), __ATOMIC_RELEASE);
    printf("HV: s2r: soc: boot tag set (%s seed)\n", p && len >= sizeof(seed) ? "ADT" : "no");
    /* 18: log the SMC nub's region on T8142 boots (winsleep=5 checks it again) */
    if (chip_id == T8142)
        soc_smc_window(&smc_base, &smc_size);
}

/* The guest asks after EXIT, when no core is in the ladder: nothing writes these then. */
unsigned long long hv_s2r_soc_detail(void)
{
    return hv_s2r_soc_detail_word(soc_detail_pipes, soc_detail_stuck, &soc_detail_soon);
}

/* For a trial's tick, on any core: only what can be read while the guest runs. */
int hv_s2r_soc_slept(struct hv_exit_slept *o)
{
    u64 wakes = __atomic_load_n(&soc_generation, __ATOMIC_ACQUIRE);

    if (!wakes)
        return 0;
    *o = (struct hv_exit_slept){
        .wakes = wakes,
        .clock_flags = soc_clock_flags,
        .failure = soc_failure,
        .ssd_on = soc_ans_is_powered() == 1,
        .slept_s = soc_slept_s,
        .alarm_s = soc_alarm_s,
        .woke = soc_woke_by,
        .late = soc_late_word,
        .clocked = __atomic_load_n(&gic_cpuif_clocked, __ATOMIC_RELAXED),
    };
    return 1;
}

unsigned long long hv_s2r_soc_generation(void)
{
    return hv_s2r_soc_generation_word(__atomic_load_n(&soc_boot_tag, __ATOMIC_ACQUIRE),
                                      __atomic_load_n(&soc_generation, __ATOMIC_ACQUIRE));
}

/* 2, 12 */
static void soc_fail(enum hv_s2r_soc_failure f)
{
    if (f == HV_S2R_SOC_WHOLE)
        return;
    if (!soc_failure)
        soc_failure = f;
    __atomic_store_n(&soc_stopped, true, __ATOMIC_RELEASE);
    __atomic_store_n(&soc_allowed, 0, __ATOMIC_RELEASE);
    printf("HV: s2r: soc sleep FAILED (%u); no more this boot\n", f);
}

static struct hv_s2r_clock_mark soc_mark(void)
{
    return (struct hv_s2r_clock_mark){.counter = mrs(CNTPCT_EL0), .ticks = get_ticks()};
}

/* 8: aura's image and what the way back reads, before the first step. */
static void s2r_soc_clean(struct s2r_soc *s)
{
    dc_cvac_range((void *)_base, _rodata_end - _base);
    dc_cvac_range((void *)_data_start, _bss_end - _data_start);
    dc_cvac_range(soc_cfg, soc_cfg_words * sizeof(*soc_cfg));
    dc_cvac_range(s, sizeof(*s));
    asc_clean(soc_smc_asc);    /* 18: the way back's mailbox */
    asc_clean(soc_ans_hw.asc); /* 22 */
    if (soc_pmp_have && soc_pmp_hw.asc)
        asc_clean(soc_pmp_hw.asc); /* 23 */
    if (soc_gpu_have) {
        for (unsigned int i = 0; i < HV_S2R_T8142_GPU_ROLES; i++)
            asc_clean(soc_gpu_hw[i].asc);
    }
    sysop("dsb sy");
}

/* 8: aura's data again, now that every step that writes to it is done.  Megabytes, so not after
 * the clusters' words, from which the engine gives the cores about 33 ms to their last WFI. */
static void s2r_soc_clean_data(void)
{
    dc_cvac_range((void *)_data_start, _bss_end - _data_start);
    dc_cvac_range(soc_cfg, soc_cfg_words * sizeof(*soc_cfg));
    sysop("dsb sy");
}

/* 8, 10: what the reset reads with the MMU off, right before the commit. */
static void s2r_soc_clean_last(struct s2r_soc *s)
{
    s->magic = S2R_SOC_MAGIC;
    s->stage = S2R_SOC_COMMITTED;
    dc_civac_range(s, sizeof(*s));
    hv_s2r_cpu_boot_clean();
    sysop("dsb sy");
}

/* 11: into a trial's exit record.  The PMU's bus is the sleep's own from prepare() on. */
static void s2r_soc_phase(enum hv_s2r_soc_phase phase)
{
    u8 where;

    if (hv_windows_s2r_where(HV_S2R_STEP_SOC, phase, &where))
        (void)hv_s2r_t8142_note(&soc_io, PMU_WIN_DETAIL + 1, where);
}

/*
 * On the boot core's saved context, every other core held and interrupts masked.  Returns 0 when a
 * step refused (s->refused says which), with everything undone; does not return once committed.
 * The order is the Linux driver's apple_sleep_commit() (hv_s2r_t8142_commit.h).
 */
static u64 s2r_soc_down(void *arg)
{
    struct s2r_soc *s = arg;
    const struct hv_s2r_t8142_io *io = &soc_io;

    /* 20: reads only, before anything is armed */
    if (!hv_windows_mtp_soc_save()) {
        s->refused = HV_S2R_SOC_MTP;
        return 0;
    }
    /* 21: reads only too */
    if (!hv_sep_soc_save()) {
        s->refused = HV_S2R_SOC_SEP;
        return 0;
    }
    /* 26: reads only; nobody votes for the radio */
    if (!hv_windows_n1_quiet()) {
        s->refused = HV_S2R_SOC_RADIO;
        return 0;
    }
    /* 28: reads only; the engines' drivers have no vote either */
    s->engines = hv_s2r_t8142_engines_on(io);
    if (s->engines) {
        s->refused = HV_S2R_SOC_ENGINES;
        return 0;
    }
    /* 22: reads only; the controller's word, whatever the guest's vote says */
    if (!hv_s2r_soc_ans_check(s))
        return 0;
    /* 23: aura's own PMP session; its waiting messages answered before anything is cleaned */
    if (!soc_pmp_check(s, true))
        return 0;

    /* 18: before anything is armed; the buffer is read once, here */
    enum hv_s2r_smc_refusal m =
        hv_s2r_smc_prepare(&s->smc, &soc_smc_io, soc_smc_base, soc_smc_size,
                           __atomic_load_n(&soc_smc_shmem, __ATOMIC_ACQUIRE));

    if (m != HV_S2R_SMC_OK) {
        s->refused = m == HV_S2R_SMC_NO_BUFFER ? HV_S2R_SOC_SMC_NO_BUFFER : HV_S2R_SOC_SMC_BUSY;
        return 0;
    }
    s2r_soc_clean(s);
    /* 9: the reset takes the wake stack from here on; a refusal disarms it again */
    if (!hv_s2r_cpu_boot_arm()) {
        s->refused = HV_S2R_SOC_REFUSED;
        return 0;
    }

    (void)pmgr_power_on(0, "NUB_SPMI0"); /* 7: the bus is read next, and gates itself when idle */
    /* 7: what still waits a back-off after the last refusal is nobody's: its user gave up */
    if (soc_tries[HV_S2R_SOC_PMU_BUSY])
        hv_s2r_t8142_bus_drain(io);
    enum hv_s2r_t8142_refusal r = hv_s2r_t8142_prepare(&s->c, io, s->seconds);

    if (r != HV_S2R_T8142_OK) {
        s->refused = r == HV_S2R_T8142_BUS_BUSY ? HV_S2R_SOC_PMU_BUSY
                     : r == HV_S2R_T8142_NO_PMU ? HV_S2R_SOC_NO_PMU
                                                : HV_S2R_SOC_TOO_SOON;
        return 0;
    }
    s->before = soc_mark(); /* 13: next to the PMU's first clock read */
    /* 14: every line masked from here */
    if (hv_s2r_aic_save(&s->aic, io, &soc_aic, soc_cfg, soc_cfg_words) != HV_S2R_AIC_OK) {
        hv_s2r_t8142_finish(&s->c, io);
        s->refused = HV_S2R_SOC_AIC;
        return 0;
    }
    /* 4: no line can come any more; one that came to a held core is the guest's to see first */
    if (hv_s2r_cpu_stirred(s->others)) {
        hv_s2r_aic_restore(&s->aic, io);
        hv_s2r_t8142_finish(&s->c, io);
        s->refused = HV_S2R_SOC_PENDING;
        return 0;
    }
    /* 22: the SSD again, after the AIC's mask: an I/O started since the first look calls it off */
    if (!hv_s2r_soc_ans_check(s)) {
        hv_s2r_aic_restore(&s->aic, io);
        hv_s2r_t8142_finish(&s->c, io);
        s->refused = HV_S2R_SOC_ANS;
        return 0;
    }
    /* 23: the PMP again: a message that came since the first look calls it off */
    if (!soc_pmp_check(s, false)) {
        hv_s2r_aic_restore(&s->aic, io);
        hv_s2r_t8142_finish(&s->c, io);
        return 0;
    }
    /* 17: withdraw PMP device requests (DVFS then PS-REQ) before dispext/GPU power down */
    soc_pmp_withdraw(s);
    /* 24: the external displays, as the Linux driver lowers them before the enclave's stop */
    if (hv_s2r_t8142_dispext_down(&s->x, io, soc_dispext_ports)) {
        hv_s2r_t8142_dispext_back(&s->x, io);
        soc_pmp_restore_requests(s);
        hv_s2r_aic_restore(&s->aic, io);
        hv_s2r_t8142_finish(&s->c, io);
        s->refused = HV_S2R_SOC_DISPEXT;
        return 0;
    }
    /* 18, 21: the last steps that can call the sleep off: the SMC's mailbox again, then the SEP */
    bool sep_lost = false, smc_quiet = hv_s2r_smc_look(&s->smc, &soc_smc_io) == HV_S2R_SMC_OK;

    if (!smc_quiet || !hv_sep_soc_stop(&sep_lost)) {
        hv_s2r_t8142_dispext_back(&s->x, io); /* 24 */
        soc_pmp_restore_requests(s);
        hv_s2r_aic_restore(&s->aic, io);
        hv_s2r_t8142_finish(&s->c, io);
        s->refused = smc_quiet ? HV_S2R_SOC_SEP : HV_S2R_SOC_SMC_BUSY;
        if (sep_lost)
            s->failure = HV_S2R_SOC_FAIL_SEP;
        return 0;
    }
    /* Past the last refusal: save AP GPIO pins while GPIO domain is active, then arm. */
    s2r_soc_phase(HV_S2R_SOC_PHASE_ARMED);
    soc_pins_save(s);
    soc_usb_save(s); /* 30: arm() changes the ports' power words */
    hv_s2r_t8142_arm(&s->c, io);
    /* 25: the GPU, first of the coprocessors, as the Linux driver registers it */
    soc_gpu_stop(s);
    /* 23: guest-owned PMP polled idle, before PS_PMP goes down */
    soc_pmp_stop(s);
    /* 22: the Linux driver's ANS last stop, before the PCIe block's ANS domains go down */
    soc_ans_stop(s);
    s2r_soc_phase(HV_S2R_SOC_PHASE_COPROC);
    hv_s2r_t8142_match(&s->c, io);
    /* 18: SMC late notice (slpw + pmVC 0x101) before lowering IO/USB/PCIe/PMP, matching
     * Linux sleep.c's T8142 sequence. */
    hv_s2r_smc_stop(&s->smc, &soc_smc_io);
    if (hv_s2r_smc_called(&s->smc)) { /* too late to call it off: back as soon as may be */
        hv_s2r_t8142_alarm_soon(&s->c);
        s->seconds = s->c.seconds;
    }
    s2r_soc_phase(HV_S2R_SOC_PHASE_SMC);
    /* They come back only with the SoC's reset (hv_s2r_cpu.h, 1): nothing below may return. */
    s->cpus_off = hv_s2r_cpu_off(s->others);
    s2r_soc_phase(HV_S2R_SOC_PHASE_CPUS);
    hv_s2r_t8142_extra_down(&s->c, io);
    hv_s2r_t8142_usb_down(&s->s, io);
    hv_s2r_t8142_pcie_down(&s->p, io);
    s2r_soc_phase(HV_S2R_SOC_PHASE_IO);
    hv_s2r_t8142_pmp_down(&s->c, io);
    s2r_soc_phase(HV_S2R_SOC_PHASE_LAST);
    s2r_soc_clean_data();
    hv_s2r_t8142_last_watchdog(&s->c, io);
    hv_s2r_t8142_memory_down(&s->s, io);
    hv_s2r_t8142_power_down(&s->s, io);
    s2r_soc_clean_last(s);
    hv_s2r_t8142_go(io); /* no way to call it off from here */
    hv_s2r_t8142_alarm(&s->c, io);
    dc_civac_range(&s->c, sizeof(s->c));
    sysop("dsb sy");
    udelay(S2R_SOC_BOOT_WFI_US);

    /* Linux's sleep_quiet_cpu() and t8142_deep_wfi_arm() on the boot core too, but for
     * debug's hold (27): T8142 needs C1_6_POWER_DOWN for P0 and its cluster to power down. */
    msr(CNTP_CTL_EL0, S2R_SOC_TIMER_MASKED);
    msr(CNTV_CTL_EL0, S2R_SOC_TIMER_MASKED);
    reg_set(SYS_IMP_APL_C1_6_EL1, C1_6_POWER_DOWN);
    msr(SYS_CNTP_CTL_EL02, S2R_SOC_TIMER_MASKED);
    msr(SYS_CNTV_CTL_EL02, S2R_SOC_TIMER_MASKED);
    msr(SYS_IMP_APL_PMCR0, 0);
    reg_clr(SYS_IMP_APL_UPMCR0, S2R_SOC_UPMCR0_IMODE);
    reg_set(SYS_IMP_APL_DEEP_SLEEP_EL1, DEEP_SLEEP_ENABLE);
    sysop("isb");
    for (;;) {
        sysop("dsb sy");
        sysop("isb");
        cpu_wfi_stateless();
        hv_s2r_aic_take(&s->aic, io, S2R_SOC_TAKE_MAX);
        msr(SYS_IMP_APL_IPI_SR_EL1, IPI_SR_PENDING);
    }
}

/* 10: from the reset, the MMU off, on the wake stack. */
static void s2r_soc_early(void *arg)
{
    struct s2r_soc *s = arg;

    hv_s2r_t8142_watchdog(&soc_io, S2R_SOC_WATCHDOG_S); /* the 5 s of last_watchdog() still run */
    if (s->magic != S2R_SOC_MAGIC || s->stage != S2R_SOC_COMMITTED)
        reboot();
}

/* 12, 13, 14: the MMU on, before any of EL2's or the guest's registers go back. */
static void s2r_soc_up(void *arg)
{
    struct s2r_soc *s = arg;
    const struct hv_s2r_t8142_io *io = &soc_io;
    struct hv_s2r_soc_after a = {0};

    /* 16: before any core runs the guest again, whatever comes back below */
    __atomic_add_fetch(&soc_generation, 1, __ATOMIC_RELEASE);
    s->stage = S2R_SOC_IDLE;
    hv_s2r_aic_restore(&s->aic, io); /* the Linux driver's order: before the hardware wakes */
    hv_s2r_t8142_up(&s->s, io);
    hv_s2r_t8142_woke(&s->c, io);
    hv_s2r_t8142_restore_early(&s->c, io);
    s2r_soc_phase(HV_S2R_SOC_PHASE_UP);
    /* As the Linux driver does, before the PCIe block; they wait with everything saved for the
     * freeze's word, which comes after the shift below (hv_s2r_cpu.h, 12 and 14). */
    hv_s2r_cpu_start(s->others);
    s2r_soc_phase(HV_S2R_SOC_PHASE_START);
    hv_s2r_t8142_pcie_up(&s->p, io);
    s2r_soc_phase(HV_S2R_SOC_PHASE_PCIE_UP);
    soc_pins_restore(s); /* right before ANS wake, matching Linux sleep.c */
    soc_ans_woke(s);     /* 22 */
    if (s->p.fabric && !s->p.late)
        a.fabric_ret = hv_windows_n1_after_sleep();
    /* 18: after the radio's block and the pins, as in Linux; under the watchdog.  What it leaves
     * is the guest's to finish, not a failure. */
    hv_s2r_smc_wake(&s->smc, &soc_smc_io);
    u64 word = hv_s2r_smc_word(&s->smc, (u32)soc_generation);
    if (word & HV_S2R_SMC_WORD_OWED)
        __atomic_store_n(&soc_smc_owed, true, __ATOMIC_RELEASE); /* 19 */
    __atomic_store_n(&soc_smc_last, word, __ATOMIC_RELEASE);
    __atomic_store_n(&soc_wake_raw, s->smc.mbsw_valid ? s->smc.mbsw : 0, __ATOMIC_RELEASE);
    __atomic_store_n(
        &soc_wake_last,
        hv_s2r_smc_wake_word(&soc_wake_bits, s->smc.mbsw_valid, s->smc.mbsw, (u32)soc_generation) |
            hv_s2r_smc_called_word(&s->smc),
        __ATOMIC_RELEASE);
    s2r_soc_phase(HV_S2R_SOC_PHASE_SSD_UP);
    /* 20: under the watchdog, as the Linux driver's devices come after the SoC's own steps */
    a.mtp_lost = !hv_windows_mtp_soc_woke();
    a.sep_lost = !hv_sep_soc_woke();      /* 21 */
    hv_s2r_t8142_dispext_back(&s->x, io); /* 24: before any core runs the guest */
    s2r_soc_phase(HV_S2R_SOC_PHASE_COPROC_UP);
    /* 23: warm-restart guest-owned PMP while WD2 is still armed */
    soc_pmp_woke(s);
    hv_s2r_t8142_restore_late(&s->c, io);
    soc_usb_restore(s); /* 30 */
    s2r_soc_phase(HV_S2R_SOC_PHASE_DONE);
    hv_s2r_t8142_finish(&s->c, io);
    s->after = soc_mark();
    hv_windows_trial_slept(s->after.counter - s->before.counter);

    hv_s2r_clock_judge(&s->k, &s->before, &s->after, s->c.clock, s->c.clock_ret == 0,
                       mrs(CNTFRQ_EL0));
    hv_s2r_cpu_shift_saved(s->others, s->k.virt_add);
    hv_add_time(-(s64)s->k.virt_add);
    timer_windows_offset += s->k.ticks_add;
    hv_timer_skew -= s->k.virt_add;
    __atomic_store_n(&gic_cpuif_clocked, 0, __ATOMIC_RELAXED);
    soc_clock_flags = s->k.flags;
    soc_slept_s = s->k.slept / mrs(CNTFRQ_EL0);
    soc_alarm_s = s->c.alarm_ret ? 0 : s->seconds;
    soc_woke_by = hv_s2r_t8142_woke_by(&s->c);
    soc_late_word = soc_late(s);

    a.cluster_late = s->s.cluster_late;
    a.ps_late = s->s.ps_late + s->x.late + s->c.late; /* 24 */
    a.cfg_lost = s->s.cfg_lost;
    a.pcie_late = s->p.late;
    a.rtc_ret = s->c.rtc_ret;
    a.clock_flags = s->k.flags;
    s->failure = hv_s2r_soc_judge(&a);
}

static bool soc_backs_off(enum hv_s2r_soc_verdict v)
{
    return v == HV_S2R_SOC_PCIE || v == HV_S2R_SOC_PMU_BUSY || v == HV_S2R_SOC_NO_PMU ||
           v == HV_S2R_SOC_AIC || v == HV_S2R_SOC_SMC_BUSY || v == HV_S2R_SOC_MTP ||
           v == HV_S2R_SOC_SEP || v == HV_S2R_SOC_ANS || v == HV_S2R_SOC_PMP ||
           v == HV_S2R_SOC_DISPEXT || v == HV_S2R_SOC_RADIO || v == HV_S2R_SOC_ENGINES;
}

static int soc_not(enum hv_s2r_soc_verdict v, u64 now)
{
    soc_verdict = v;
    soc_tries[v]++;
    if (soc_backs_off(v))
        soc_not_before = now + HV_S2R_SOC_BACKOFF_S * mrs(CNTFRQ_EL0);
    return 0;
}

/*
 * After a try that a step called off, everything undone: what each of the checks before the commit
 * says now, not only the first that refused.  Nothing here changes what the guest sees but the
 * answers to its coprocessors' waiting notifications, as in the try itself.
 */
static void soc_print_checks(struct s2r_soc *s)
{
    unsigned int verdict = s->refused;
    bool mtp = hv_windows_mtp_soc_save(), sep = hv_sep_soc_save(), radio = hv_windows_n1_quiet();
    bool ans = hv_s2r_soc_ans_check(s), pmp = soc_pmp_check(s, true);
    enum hv_s2r_smc_refusal smc =
        hv_s2r_smc_prepare(&s->smc, &soc_smc_io, soc_smc_base, soc_smc_size,
                           __atomic_load_n(&soc_smc_shmem, __ATOMIC_ACQUIRE));

    printf("HV: s2r: soc: called off, verdict %u; now MTP %d SEP %d radio %d SSD %d PMP %d SMC %u "
           "(events %u, other %u), external display domains 0x%x, engines 0x%x\n",
           verdict, mtp, sep, radio, ans, pmp, smc, s->smc.events, s->smc.foreign,
           hv_s2r_t8142_dispext_pipes(&soc_io), hv_s2r_t8142_engines_on(&soc_io));
    s->refused = verdict;
}

/* What there is for or against a sleep now.  Interrupts are masked on this core. */
static enum hv_s2r_soc_verdict soc_look(u64 others, int proven, struct hv_s2r_soc_state *st)
{
    u64 ms = HV_S2R_SOC_NO_DEADLINE;

    *st = (struct hv_s2r_soc_state){
        .ready = __atomic_load_n(&soc_ready, __ATOMIC_ACQUIRE),
        .stopped = __atomic_load_n(&soc_stopped, __ATOMIC_ACQUIRE),
        .proven = proven,
        .allowed = hv_s2r_soc_allowed(),
        .now = hv_host_counter(),
        .not_before = soc_not_before,
        .smc_buffer = __atomic_load_n(&soc_smc_shmem, __ATOMIC_ACQUIRE) != 0,
        .smc_owed = __atomic_load_n(&soc_smc_owed, __ATOMIC_ACQUIRE),
    };
    if (st->ready && !st->stopped && st->proven && st->allowed) {
        u64 deadline = hv_soc_sleep_nearest_deadline(others | BIT(boot_cpu_idx));

        st->reasons = hv_soc_sleep_query().reasons;
        ms = hv_s2r_soc_ms_left(deadline, st->now, mrs(CNTFRQ_EL0));
        soc_timer_ms = ms;
        st->alarm = hv_s2r_t8142_alarm_seconds(ms);
        u32 limit = hv_windows_trial_sleep_limit();
        if (limit && st->alarm > limit)
            st->alarm = limit;
        st->pending = mrs(ISR_EL1) != 0;
        st->pcie_ready = hv_s2r_t8142_pcie_ready(&soc_io);
    }

    enum hv_s2r_soc_verdict v = hv_s2r_soc_decide(st);

    if (v == HV_S2R_SOC_TOO_SOON)
        hv_s2r_soc_soon_note(&soc_soon, ms);
    return v;
}

int hv_s2r_soc_due(unsigned long long others)
{
    struct hv_s2r_soc_state st;
    enum hv_s2r_soc_verdict v = soc_look(others, 1, &st);

    return v == HV_S2R_SOC_OK ? 1 : soc_not(v, st.now);
}

int hv_s2r_soc_try(unsigned long long others, int proven)
{
    struct hv_s2r_soc_state st;
    enum hv_s2r_soc_verdict v = soc_look(others, proven, &st); /* 4: again, with them held */

    if (v == HV_S2R_SOC_TOO_SOON && soc_tries[v] < 4) /* 5: it was not when they were asked */
        hv_soc_sleep_print_nearest(others | BIT(boot_cpu_idx));
    if (v != HV_S2R_SOC_OK)
        return soc_not(v, st.now);

    soc->others = others;
    soc->seconds = st.alarm;
    soc->refused = HV_S2R_SOC_OK;
    soc->failure = HV_S2R_SOC_WHOLE;

    hv_windows_s2r_phase(HV_S2R_STEP_SOC, HV_S2R_SOC_PHASE_CHECK);

    bool slc_off, sleep_was_prepared = hv_sleep_pre_s2r(&slc_off);

    if (!slc_off) { /* 8 */
        hv_sleep_post_s2r(sleep_was_prepared);
        printf("HV: s2r: soc: no sleep: the SLC did not go off\n");
        return soc_not(HV_S2R_SOC_REFUSED, st.now);
    }

    enum hv_s2r_cpu_boot br = hv_s2r_cpu_boot_cycle(s2r_soc_down, s2r_soc_early, s2r_soc_up, soc);
    hv_sleep_post_s2r(sleep_was_prepared);

    switch (br) {
        case HV_S2R_CPU_BOOT_REFUSED:
            return soc_not(HV_S2R_SOC_REFUSED, st.now);
        case HV_S2R_CPU_BOOT_NOT_DOWN:
            if (soc->refused == HV_S2R_SOC_DISPEXT) { /* 24 */
                soc_detail_pipes = soc->x.pipes;
                soc_detail_stuck = soc->x.stuck;
                printf("HV: s2r: soc: dcpext not down (ports 0x%x, CPU words on 0x%x, pipes on "
                       "0x%x), DISP_CPU 0x%x\n",
                       soc_dispext_ports, soc->x.stuck, soc->x.pipes, soc->x.disp_on);
            }
            if (soc->refused == HV_S2R_SOC_ENGINES) { /* 28 */
                soc_detail_pipes = soc->engines;
                soc_detail_stuck = HV_S2R_SOC_DETAIL_ENGINES;
            }
            if (soc_tries[soc->refused] < 4)
                soc_print_checks(soc);
            soc_fail(soc->failure); /* 21, 27: nothing slept, but no other sleep may be tried */
            return soc_not(soc->refused, st.now);
        case HV_S2R_CPU_BOOT_WHOLE:
            break;
    }
    soc_report(soc);
    soc_gpu_report(&soc->g); /* 25 */
    soc_usb_report(soc);     /* 30 */
    soc_verdict = HV_S2R_SOC_OK;
    soc_tries[HV_S2R_SOC_OK]++;
    if (soc->failure != HV_S2R_SOC_WHOLE) {
        soc_fail(soc->failure);
        return 1;
    }
    soc_sleeps++;
    if (soc->smc.late || soc->smc.stop_failed || soc->smc.wake_failed)
        printf("HV: s2r: soc: SMC: stop step %u, wake step %u not answered%s; left to the guest\n",
               soc->smc.stop_failed, soc->smc.wake_failed, soc->smc.late ? ", late" : "");
    if (soc->x.stopped | soc->x.wr_dis | soc->x.adma_stuck | soc->x.late)
        printf("HV: s2r: soc: dcpext ports 0x%x stopped 0x%x wr-dis 0x%x adma stuck 0x%x late %u\n",
               soc_dispext_ports, soc->x.stopped, soc->x.wr_dis, soc->x.adma_stuck, soc->x.late);
    if (soc_sleeps == 1)
        printf("HV: s2r: the SoC slept %lu ticks and came back whole (alarm %u s, flags 0x%x, "
               "AIC events %u, cores off 0x%lx of 0x%lx)\n",
               soc->k.slept, soc->seconds, soc->k.flags, soc->aic.taken, soc->cpus_off,
               soc->others);
    return 1;
}

void hv_s2r_soc_cpus_back(int whole)
{
    if (!whole)
        soc_fail(HV_S2R_SOC_FAIL_CPUS);
}

/* 15 */
void hv_s2r_soc_epoch_end(struct hv_s2r_report *r)
{
    __atomic_store_n(&soc_allowed, 0, __ATOMIC_RELEASE);
    r->soc_sleeps = soc_sleeps;
    /* no try this epoch leaves OK in the word: say why, where the reason is a standing one */
    r->soc_verdict = !soc_ready ? HV_S2R_SOC_OFF : soc_stopped ? HV_S2R_SOC_STOPPED : soc_verdict;
    r->soc_failure = soc_failure;
    r->soc_stopped = __atomic_load_n(&soc_stopped, __ATOMIC_ACQUIRE);
    if (soc_tries[HV_S2R_SOC_OK] || soc_verdict != HV_S2R_SOC_OK)
        printf("HV: s2r: soc: %u sleeps this epoch, last verdict %u, failure %u%s\n", soc_sleeps,
               soc_verdict, soc_failure, r->soc_stopped ? ", stopped" : "");
    if (soc_soon.tries)
        printf("HV: s2r: soc: too soon %u times this epoch, the nearest timer %lu to %lu ms away\n",
               soc_soon.tries, (u64)soc_soon.near_ms, (u64)soc_soon.far_ms);
    soc_detail_soon = soc_soon;
    soc_sleeps = 0;
    soc_verdict = HV_S2R_SOC_OK;
    memset(soc_tries, 0, sizeof(soc_tries));
    memset(&soc_soon, 0, sizeof(soc_soon));
}
