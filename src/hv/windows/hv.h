/* SPDX-License-Identifier: MIT */

#ifndef HV_H
#define HV_H

#include "../../../build/build_cfg.h"

#include "../../../config.h"

#ifdef RELEASE
#define hv_dbg_printf(...)                                                                         \
    do {                                                                                           \
    } while (0)
#else
#define hv_dbg_printf(...) printf(__VA_ARGS__)
#endif

#include "exception.h"
#include "hv_nv2.h"
#include "hv_sleep.h"
#include "hv_xfer.h"
#include "iodev.h"
#include "types.h"
#include "uartproxy.h"
#include "windows_compat.h"
#include "windows_regs.h"

void hv_windows_system_exit(bool reset) __attribute__((noreturn));
void hv_windows_abort_guest(void);
int hv_windows_configure(u64 flags);
int hv_boot_windows_mu_standalone(void *mu_image, size_t mu_size);
bool hv_standalone_mu_active(void);
/* winhib=1 (payload.c): prepare a standalone Mu boot for Windows hibernation; see hv.c. */
void hv_windows_set_hib(bool on);
/* Where the guest's framebuffer of that size stays from boot to boot; 0: anywhere. */
u64 hv_windows_hib_fb_slot(u64 size);
int hv_windows_configure_ecpu(u64 state, u64 khz);
bool hv_windows_guest_compat_enabled(void);
/* The SoC has no architectural PMUv3 bank: EL1 accesses UNDEF (T8142, T8152). */
bool hv_absent_pmuv3(void);
bool hv_windows_serial_capture_enabled(void);
bool hv_windows_serial_cdc_enabled(void);
bool hv_windows_mtp_enabled(void);
bool hv_windows_cpufreq_owned(void);
bool hv_windows_tso_enabled(void);
bool hv_windows_nested_el2_enabled(void);
void hv_windows_disable_nested_el2(void);
void hv_vgic3_set_it_lines(u32 it_lines);
void hv_refresh_pmccntr_fastpath(void);
void hv_refresh_cntpct_fastpath_cpu(void);
void hv_reset_stolen_time(void);
void hv_sync_cntvoff(void);
bool hv_windows_soft_gic_trapall_enabled(void);
void hv_windows_disable_soft_gic_trapall(void);
bool hv_windows_can_prepare_device(void);
/*
 * flush_and_reboot(), after nvme_shutdown(): on a board whose guest drives ANS itself
 * (hv_soc_caps guest_owns_ans, or a T8142 winhib=1 boot), the controller shutdown that guest's
 * writes need, through CC.SHN (nvme_guest_controller_shutdown()), once the guest has been
 * entered. True on every other board and before guest entry; false: park.
 */
bool hv_guest_nvme_reset_close(void);
/*
 * Shut down an Aura-owned NVMe session before handing storage to Mu/Windows: on SoCs whose
 * hv_soc_caps set nvme_quiesce_for_guest (T8132/T8140/T8142/T6050/T6051/T8152), perform a normal
 * controller shutdown + RTKit quiesce so ANS stays wakeable instead of powering off; elsewhere
 * run plain nvme_shutdown() (M1-M3 sleep+reset, T6040/T6041 live handoff).
 */
bool hv_nvme_shutdown_for_guest(void);
void hv_windows_quarantine(void);
/* P_HV_WINDOWS_CAPS2: 'AWI2' in the top half, feature bits below. */
#define HV_WINDOWS_CAPS2_MAGIC             0x4157493200000000ULL
#define HV_WINDOWS_CAPS2_T8152_GIC_TRAPALL BIT(12) /* every ICC_* trapped, software cpuif */
#define HV_WINDOWS_CAPS2_NESTED_EL2        BIT(13) /* FEAT_NV2 virtual EL2 + 4K shadow Stage-2 */

/* Vendor HVC reporting active media/Touch ID capabilities to Windows drivers ("J8MEDCAP"). */
#define HV_WINDOWS_J804_MEDIA_CAPS_CALL 0x4A384D4544434150ULL /* "J8MEDCAP" */
#define HV_WINDOWS_J804_MEDIA_CAPS_ACK  0x4A384D45444F4BULL   /* "J8MEDOK" */

/*
 * Guest compatibility: the absent-PMUv3 UNDEF recovery (vector redirect, access-site
 * replacement, wedge recovery; hv_exc.c) on SoCs where an EL1 PMUv3 access UNDEFs
 * before MDCR_EL2.TPM can trap it.  hv_windows_configure() refuses it on other chips.
 */
#define HV_WINDOWS_GUEST_COMPAT     BIT(0)
#define HV_WINDOWS_FB_SHADOW        BIT(1)
#define HV_WINDOWS_SERIAL_CAPTURE   BIT(2)
#define HV_WINDOWS_SERIAL_CDC       BIT(3)
#define HV_WINDOWS_MTP              BIT(4)
#define HV_WINDOWS_CPUFREQ          BIT(5)
#define HV_WINDOWS_TSO              BIT(6)
#define HV_WINDOWS_NESTED_EL2       BIT(7)
#define HV_WINDOWS_SOFT_GIC_TRAPALL BIT(8)
/* The guest's ACTLR_EL1 from EL2. Never touches the implementation-defined alias when arch-only. */
u64 hv_guest_actlr_read(void);
void hv_guest_actlr_write(u64 value);
void hv_guest_actlr_write_sync(u64 value);
bool hv_fast_ipi(void);
bool hv_soft_gic_cpuif(void);
/*
 * Trap-all software GICv3 CPU interface (hv_exc_gic.c): the guest OS takes the emulated GIC
 * (claim), after which every CPU runs ICH_HCR_EL2 = En | TC | TALL0 | TALL1 with
 * HCR_EL2.IMO/FMO set and EL2 answers every ICC_* access.  enter_cpu returns true when
 * it programmed this CPU (owned GIC); false leaves the caller's Mu-phase routing.
 */
bool hv_t8152_gic(void);
bool hv_t8152_gic_owned(void);
void hv_t8152_gic_claim(const char *why);
void hv_t8152_gic_release(void);
void hv_t8152_gic_release_post_publish(void);
bool hv_t8152_gic_enter_cpu(bool os_phase);
void hv_t8152_gic_cpu_start(void);
/* Withdraw or migrate pending hardware SPIs after GICD_ICENABLER / GICD_IROUTER writes. */
void hv_gic_spi_disable(u32 intid);
void hv_gic_spi_reroute(u32 intid);
int hv_gic_cpuif_active_intid(void);
void hv_ipi_map_init(void);
bool hv_ipi_kick_fast(int cpu);
void hv_kick_cpu(int cpu);
/* Reset the machine only after NVMe is shut down; otherwise park (see hv.c). */
void hv_safe_reset(const char *why) __attribute__((noreturn));

typedef bool(hv_hook_t)(struct exc_info *ctx, u64 addr, u64 *val, bool write, int width);

#define MMIO_EVT_ATTR  GENMASK(31, 24)
#define MMIO_EVT_CPU   GENMASK(23, 16)
#define MMIO_EVT_SH    GENMASK(15, 14)
#define MMIO_EVT_MULTI BIT(6)
#define MMIO_EVT_WRITE BIT(5)
#define MMIO_EVT_WIDTH GENMASK(4, 0)

struct hv_evt_mmiotrace {
    u32 flags;
    u32 reserved;
    u64 pc;
    u64 addr;
    u64 data;
};

struct hv_evt_irqtrace {
    u32 flags;
    u16 type;
    u16 num;
};

#define HV_MAX_RW_SIZE  64
#define HV_MAX_RW_WORDS (HV_MAX_RW_SIZE >> 3)

struct hv_vm_proxy_hook_data {
    u32 flags;
    u32 id;
    u64 addr;
    u64 data[HV_MAX_RW_WORDS];
};

typedef enum _hv_entry_type {
    HV_HOOK_VM = 1,
    HV_VTIMER,
    HV_USER_INTERRUPT,
    HV_WDT_BARK,
    HV_CPU_SWITCH,
    HV_VIRTIO,
    HV_PANIC,
    HV_XFER = 9, /* one event per bulk-channel doorbell -- see hv_xfer.c */
    /* Mu has initialized its vectors and reached a safe exception-hook point. */
    HV_SYSREG_ASSIST_READY,
} hv_entry_type;

/* VM */
void hv_pt_init(void);
int hv_map(u64 from, u64 to, u64 size, u64 incr);
int hv_unmap(u64 from, u64 size);
int hv_map_hw(u64 from, u64 to, u64 size);
int hv_map_hw_ngnre(u64 from, u64 to, u64 size);
int hv_map_hw_ro(u64 from, u64 to, u64 size);
int hv_map_sw(u64 from, u64 to, u64 size);
int hv_map_hook(u64 from, hv_hook_t *hook, u64 size);
bool hv_pt_is_ram(u64 ipa);
struct hv_pt_hw_info {
    u64 pa;
    u64 span_size;
    u32 memattr;
    bool writable;
    bool is_hw;
    bool is_mapped;
};
bool hv_pt_lookup_hw(u64 ipa, struct hv_pt_hw_info *out);
int hv_pt_set_writable(u64 ipa, bool writable);
void hv_pt_set_ram_xn(bool xn);
u64 hv_pt_build_nonvm_vttbr(void);
int hv_pt_nonvm_set_page_ro(u64 ipa, bool ro, bool flush_tlb);
bool hv_pt_nonvm_is_writable(u64 ipa);
bool hv_pt_get_hw_leaf(u64 ipa, u64 *pte_out, bool *is_l2_out);
int hv_pt_remap_page_attrs(u64 ipa, u64 pa, bool readable, bool writable, bool executable,
                           bool flush_tlb);
/* Restore a 16 KiB hv_map_hw() identity MMIO page whose sole L4 hooks match expected_hook. */
int hv_pt_restore_hooked_hw_page(u64 ipa, hv_hook_t *expected_hook);
bool hv_emulate_store_pa(struct exc_info *ctx, u32 insn, u64 far, u64 pa, u64 *bytes_out);
u64 hv_translate(u64 addr, bool s1only, bool w, u64 *par_out);
u64 hv_translate_el(u64 addr, bool s1only, bool w, u64 el, u64 *par_out);
u64 hv_pt_walk(u64 addr);
bool hv_handle_dabort(struct exc_info *ctx);
bool hv_handle_dabort_ipa(struct exc_info *ctx, u64 ipa_override);
bool hv_pa_write(struct exc_info *ctx, u64 addr, u64 *val, int width);
bool hv_pa_read(struct exc_info *ctx, u64 addr, u64 *val, int width);
bool hv_pa_rw(struct exc_info *ctx, u64 addr, u64 *val, bool write, int width);

/* AIC events through tracing the MMIO event address */
bool hv_trace_irq(u32 type, u32 num, u32 count, u32 flags);

/* Virtual peripherals */
void hv_vuart_poll(void);
void hv_map_vuart(u64 base, int irq, iodev_id_t iodev);
struct virtio_conf;
void hv_map_virtio(u64 base, struct virtio_conf *conf);
void virtio_put_buffer(u64 base, int qu, u32 id, u32 len);

/* Exceptions */
void hv_exc_proxy(struct exc_info *ctx, uartproxy_boot_reason_t reason, u32 type, void *extra);
void hv_set_time_stealing(bool enabled, bool reset);
void hv_add_time(s64 time);

/* WDT */
void hv_wdt_pet(void);
void hv_wdt_suspend(void);
void hv_wdt_resume(void);
void hv_wdt_init(void);
int hv_wdt_start(int cpu);
int hv_wdt_stop(void);
void hv_wdt_breadcrumb(char c);
u64 hv_wdt_breadcrumbs_read(int cpu);
void hv_do_panic(void);

#define hv_panic(fmt, ...)                                                                         \
    do {                                                                                           \
        debug_printf("HV panic:" fmt, ##__VA_ARGS__);                                              \
        hv_do_panic();                                                                             \
        hv_safe_reset("HV panic");                                                                 \
    } while (0)

/* Utilities */
void hv_write_hcr(u64 val);
u64 hv_get_spsr(void);
void hv_set_spsr(u64 val);
u64 hv_get_esr(void);
u64 hv_get_far(void);
u64 hv_get_elr(void);
u64 hv_get_afsr1(void);
void hv_set_elr(u64 val);

/* HV main */
int hv_init(void);
int hv_start(void *entry, u64 regs[4]);
int hv_start_secondary(int cpu, void *entry, u64 regs[4]);
u64 hv_secondary_stack_top(int cpu);
void hv_exit_cpu(int cpu);
void hv_rendezvous(void);
bool hv_switch_cpu(int cpu);
void hv_pin_cpu(int cpu);
/* SError A/B: the host tick's CPU (hv.c).  set: before entry; owner: the CPU that ticks now. */
int hv_windows_set_tick_cpu(s64 cpu);
int hv_tick_owner(void);
u64 hv_host_counter(void);
/*
 * How far the guest's physical counter, hv_host_counter(), is ahead of the CNTPCT that its EL02
 * timers compare with: what sleeps of the SoC had to correct, if any did (hv_s2r_clock.h, 6).
 * Written with every other core held.
 */
extern u64 hv_timer_skew;
void hv_arm_tick(bool secondary);
void hv_arm_wfi_wake(void);
/* A guest WFI or CPU_SUSPEND: wait at EL2 on the unlocked fast path (hv_exc.c). */
void hv_guest_idle_wait(void);
void hv_guest_deep_idle_wait(void);
bool hv_standby_wake_supported(void);
u64 hv_standby_ctl(u64 op);
#define HV_STANDBY_CLIENT_STBY  BIT(0)
#define HV_STANDBY_CLIENT_SLEEP BIT(1)
void hv_standby_pacing_enter(u32 client);
void hv_standby_pacing_exit(u32 client);

/*
 * Scanlines converted per call from the guest's BGRA shadow into the panel's
 * X2R10G10B10 scanout. Idle cores about to park in WFI do the bulk of it on the
 * unlocked path; the tick's slice is a floor for a guest that never idles, and
 * is bounded because hv_tick() holds the big hypervisor lock.
 *
 * Sized from a measurement of this machine's memory system, taken from
 * hv_fb_init() before the guest exists:
 *
 *   read cached 38 GB/s, read NC 20 GB/s, write NC 21 GB/s
 *   full-frame convert 5239 MB/s -- 3 ms for all 17 MB, a 322 fps ceiling
 *
 * So a scanline costs about 1.95 us and bandwidth was never the constraint.
 * The old idle slice of 8 was: cores reach the WFI path roughly 80 times a
 * second each, so nine of them moved 9 * 80 * 8 = 5760 lines/s, and against a
 * 1664-line panel that is 3.5 fps -- which is exactly the "4 fps" this was
 * assumed to be capped at by memory bandwidth.  It was a scheduling limit the
 * whole time.
 *
 * 160 lines puts the same nine cores at 9 * 80 * 160 = 115,200 lines/s, near
 * 70 fps, for 0.31 ms of work per wakeup on a core that was about to sleep.
 *
 * Boot 144 measured the run-time cost at about 130 us per scanline, not 1.95 us
 * (four-byte loads from the Normal-NC shadow, each a DRAM round trip), so the
 * idle slice is ~21 ms.  hv_fb_convert_idle() does it in HV_FB_SLICE_STEP steps
 * and stops at the first pending interrupt; see docs/windows-wfi-fb-slice.md.
 */
#define HV_FB_SLICE_IDLE 160
#define HV_FB_SLICE_TICK 64
#define HV_FB_SLICE_STEP 4
/* Full passes a second the idle conversion is paced to; docs/windows-fb-cached-read.md. */
#define HV_FB_IDLE_FPS   60

/*
 * Vendor HVC ("AURAFBCT") for display shadow control, Aura hypervisor capability
 * discovery, and EL2 ADT alias window metadata:
 *   x1 = HV_FB_SHADOW_CTL_RESUME (0) / PAUSE (1) / QUERY (2): shadow FB copy state
 *   x1 = HV_FB_SHADOW_CTL_QUERY_CAPS (3): returns HV_AURA_CAP_* bitmask in x0
 *   x1 = HV_FB_SHADOW_CTL_QUERY_ADT (4): returns the EL2-mapped guest ADT alias
 *        window geometry (advertised by HV_AURA_CAP_ADT_INFO in QUERY_CAPS):
 *          x0 = HV_AURA_CAP_VALID | 1 when mapped (HV_AURA_CAP_VALID when unmapped)
 *          x1 = adt_pa (guest IPA / EL2 alias base: ADT_EL2_36_BIT or ADT_EL2_42_BIT)
 *          x2 = adt_size (ALIGN_UP(devtree_size, SZ_16K), exact backed tree size)
 *          x3 = adt_window_size (total backed window size >= adt_size; padded with
 *               zero-filler to >= ADT_EL2_WINDOW_SIZE when the tree is smaller, and
 *               equal to adt_size when the tree exceeds ADT_EL2_WINDOW_SIZE)
 */
#define HV_FB_SHADOW_CTL_MAGIC      0x4155524146424354ULL /* "AURAFBCT" */
#define HV_FB_SHADOW_CTL_RESUME     0ULL
#define HV_FB_SHADOW_CTL_PAUSE      1ULL
#define HV_FB_SHADOW_CTL_QUERY      2ULL
#define HV_FB_SHADOW_CTL_QUERY_CAPS 3ULL
#define HV_FB_SHADOW_CTL_QUERY_ADT  4ULL
#define HV_AURA_CAP_VALID           BIT(63)
#define HV_AURA_CAP_DEEP_WFI        BIT(0)
#define HV_AURA_CAP_STANDBY_WAKE    BIT(1)
#define HV_AURA_CAP_SOC_SLEEP       BIT(2)
#define HV_AURA_CAP_USB_PROXY_CTL   BIT(3)
/* BIT(4) meant something else before; an older aura may still set it. */
/* Set up to let the SoC sleep in Modern Standby (winsleep=5, HV_STANDBY_CTL_SOC_ALLOW). */
#define HV_AURA_CAP_STANDBY_SLEEP   BIT(5)
/* AURAFBCT op 4 (HV_FB_SHADOW_CTL_QUERY_ADT) reports exact {adt_pa, adt_size, adt_window_size}. */
#define HV_AURA_CAP_ADT_INFO BIT(6)

bool hv_adt_el2_info(u64 *pa_out, u64 *size_out, u64 *window_out);

/*
 * Vendor HVC for the guest's Modern Standby epoch (display off, standby entered).  While active,
 * a guest WFI held at EL2 is bounded at HV_STANDBY_WFI_WAKE_RATE instead of HV_WFI_WAKE_RATE
 * (hv.c).  x1 = op.  Returns x0 = 1 accepted, 0 refused (HV_AURA_CAP_STANDBY_WAKE clear); EXIT
 * is never refused, and with winsleep=2 and up its x0 is the last finished epoch's report word
 * instead of 1, bit 0 still set (hv_s2r_report_word() in hv_s2r.h).  QUERY
 * returns the state in bit 0 and the number of entries in bits 32..63.
 */
#define HV_STANDBY_CTL_MAGIC        0x4155524153544259ULL /* "AURASTBY" */
#define HV_STANDBY_CTL_QUERY        0ULL
#define HV_STANDBY_CTL_ENTER        1ULL
#define HV_STANDBY_CTL_EXIT         2ULL
/*
 * winsleep=5 (hv_s2r_soc.h): SOC_ALLOW says the guest stopped its devices and starts them cold
 * after a sleep; x0 = 1 accepted, 0 refused (no standby epoch, or the query says NO_COMMIT).
 * SOC_REVOKE takes it back, x0 = 1; EXIT and the epoch's end take it back too.
 * SOC_GENERATION changes nothing: x0 = bit 63 | the number of SoC sleeps this boot, whole or
 * not (hv_s2r_soc.h, failure mode 16), with or without winsleep=5.
 */
#define HV_STANDBY_CTL_SOC_ALLOW      4ULL
#define HV_STANDBY_CTL_SOC_REVOKE     5ULL
#define HV_STANDBY_CTL_SOC_GENERATION 6ULL
/*
 * SOC_SMC_BUFFER: x2 = the physical address of the SMC session's buffer, as its INITIALIZE gave
 * it to the guest's driver; 0 takes it back.  Given again after each new session.  x0 = 0 when
 * refused (no winsleep=5, or not inside the SMC window aura took from the ADT), else bit 63 and
 * what the last sleep's SMC halves left the guest (hv_s2r_smc_word(), hv_s2r_smc.h;
 * hv_s2r_soc.h, 18).  Not a consent to a sleep: that is SOC_ALLOW.
 */
#define HV_STANDBY_CTL_SOC_SMC_BUFFER 7ULL
/*
 * SOC_MTP_AP_POWER: x2 = 0 status, 1 idle (inside a standby epoch with winsleep=5 only), 2 on.
 * Records the wish; aura's MTP poller sends the AP power notice and takes its answer.  x0 = 0
 * when refused (no MTP of aura's, or an idle outside an epoch), else hv_s2r_mtp_word()
 * (hv_s2r_mtp.h): the guest votes once IDLE is set with the wish it gave, and sleeps not at all
 * while PENDING is.  EXIT takes an idle back.
 */
#define HV_STANDBY_CTL_SOC_MTP_AP_POWER 8ULL
/* SOC_DETAIL: what the last epoch's report word has no room for, hv_s2r_soc_detail_word(). */
#define HV_STANDBY_CTL_SOC_DETAIL 11ULL
/*
 * SOC_WAKE_RECORD: what ended the last sleep of the SoC, hv_s2r_smc_wake_word() (hv_s2r_smc.h),
 * and in x1 the SMC's record itself (MBSW; 0 when it was not read).  The press or the lid that
 * woke the Mac reaches the guest only here: aura takes the SMC's events of a sleep.
 */
#define HV_STANDBY_CTL_SOC_WAKE_RECORD 12ULL

/* Vendor HVC to notify Aura's USB2 CDC proxy of port plug/unplug/UFP-swap events. */
#define HV_USB_PROXY_CTL_MAGIC              0x4155524155534250ULL /* "AURAUSBP" */
#define HV_USB_PROXY_CTL_REATTACH           1ULL
#define HV_USB_PROXY_CTL_REATTACH_IF_UNSEEN 2ULL
#define HV_USB_PROXY_CTL_DETACH             3ULL
#define HV_USB_PROXY_CTL_PAUSE              4ULL

/* Vendor HVC for guest deep-retention idle (WFI_MODE=3 with full GPR+SIMD save/restore). */
#define HV_DEEP_WFI_MAGIC           0x4155524144574649ULL /* "AURADWFI" */
#define HV_DEEP_WFI_ENTER           1ULL

/* Vendor HVC to query or disarm FEAT_NV2 Virtual EL2 from UEFI Setup before OS launch. */
#define HV_NV2_CTL_MAGIC         0x415552414E563243ULL /* "AURANV2C" */
#define HV_NV2_CTL_ACK           0x415552414E563241ULL /* "AURANV2A" */
#define HV_NV2_CTL_OP_QUERY      0ULL
#define HV_NV2_CTL_OP_DISARM     1ULL
#define HV_NV2_CTL_CAP_SUPPORTED BIT(0)
#define HV_NV2_CTL_CAP_ARMED     BIT(1)

/*
 * Vendor HVC for Aurora CSM mode (architecture-agnostic x86/x86_64 guest support):
 * queries/enables Apple hardware TSO across BSP and future secondary APs,
 * optionally disarms FEAT_NV2 Virtual EL2 for zero-overhead EL1 execution, and
 * reports live CPU count plus any mapped hv_xfer doorbell IPA.
 */
#define HV_CSM_CTL_MAGIC           0x4155524143534D43ULL /* "AURACSMC" */
#define HV_CSM_CTL_ACK             0x4155524143534D41ULL /* "AURACSMA" */
#define HV_CSM_CTL_OP_QUERY        0ULL
#define HV_CSM_CTL_OP_SET_TSO      1ULL
#define HV_CSM_CTL_OP_PREPARE      2ULL
#define HV_CSM_CTL_OP_ENUM_CPUS    3ULL
#define HV_CSM_CTL_OP_POWER           4ULL
#define HV_CSM_CTL_OP_POWER_CLOSE     5ULL
#define HV_CSM_CTL_OP_DISPLAY_INIT    11ULL
#define HV_CSM_CTL_OP_DISPLAY_PRESENT 12ULL
#define HV_CSM_CTL_OP_DISPLAY_STATS   13ULL
#define HV_CSM_CTL_CAP_POWER          BIT(4)
#define HV_CSM_CTL_CAP_PROMOTION_120  BIT(7)
#define HV_CSM_CTL_CAP_TSO_SUP     BIT(0)
#define HV_CSM_CTL_CAP_TSO_ACTIVE  BIT(1)
#define HV_CSM_CTL_CAP_NV2_ARMED   BIT(2)
#define HV_CSM_CTL_CAP_XFER_READY  BIT(3)
#define HV_CSM_CTL_PREP_WANT_TSO   BIT(0)
#define HV_CSM_CTL_PREP_DISARM_NV2 BIT(1)

#define HV_CSM_CTL_OP_DISPLAY_MAP_ARENA  14ULL
#define HV_CSM_CTL_OP_DISPLAY_COMMIT     15ULL
#define HV_CSM_CTL_OP_DISPLAY_GET_CAPS   16ULL
#define HV_CSM_CTL_OP_DISPLAY_VSYNC_INFO 17ULL
#define HV_CSM_CTL_CAP_DISPLAY_ZEROCOPY  BIT(8)
#define HV_CSM_CTL_CAP_DISPLAY_CURSOR    BIT(9)
#define HV_CSM_CTL_CAP_DISPLAY_ASYNC     BIT(10)

/*
 * Vendor HVC for runtime UEFI RealTimeClockLib PMU RTC persistence:
 *   x0 = AURA_WIN_RTC_HVC_CALL, x1 = op (0 = GET, 1 = SET), x2 = UTC epoch seconds (for SET)
 *   Returns: x0 = AURA_WIN_RTC_HVC_ACK, x1 = 0 on success (or negative error), x2 = epoch (for GET)
 */
#define AURA_WIN_RTC_HVC_CALL 0x4155525254430000ULL /* "AURRTC\0\0" */
#define AURA_WIN_RTC_HVC_ACK  0x415552524F4B0000ULL /* "AURROK\0\0" */
#define AURA_RTC_HVC_OP_GET   0ULL
#define AURA_RTC_HVC_OP_SET   1ULL

/*
 * Vendor HVC for the trackpad AFE reset, for a guest firmware without an SMC driver:
 *   x0 = AURA_WIN_AFE_RESET_HVC_CALL, x1 = 1 to assert the reset, 0 to release it
 *   Returns: x0 = AURA_WIN_AFE_RESET_HVC_ACK, x1 = 0 on success (or negative error)
 * A standalone boot offers it as /chosen/aura,mtp-afe-reset-hvc-v1 when the ADT's
 * multi-touch/function-afe-reset is an SMC function; without one the call gets -ENODEV.
 */
#define AURA_WIN_AFE_RESET_HVC_CALL 0x4155524146450000ULL /* "AURAFE\0\0" */
#define AURA_WIN_AFE_RESET_HVC_ACK  0x415552414F4B0000ULL /* "AURAOK\0\0" */
bool hv_windows_afe_reset_hvc(u64 *regs);

#define HV_RTC_BASE 0xf70044000UL
#define HV_RTC_SIZE 0x4000UL

bool hv_windows_rtc_hvc(u64 *regs);
void hv_rtc_guest_entered(void);

u64 hv_csm_query_caps(u64 *cpu_count_out, u64 *xfer_base_out);
bool hv_csm_set_tso(bool enable, u64 *caps_out);
bool hv_csm_prepare(u64 flags, u64 *caps_out);
bool hv_csm_prepared(void);
bool hv_csm_display_prepared(void);
bool hv_standalone_guest_ram_valid(u64 pa, u64 size);
bool hv_standalone_guest_ram_fast_valid(u64 pa, u64 size);
void hv_arm_display_poll(void);
bool hv_display_tick_fast_only(void);
#ifdef AURA_CSM_SMC
bool hv_csm_power_probed(void);
bool hv_csm_power_available(void);
bool hv_csm_power_prepared(void);
bool hv_csm_power_prepared_cached(void);
void hv_csm_power_read(u64 *out);
bool hv_csm_power_close(void);
#endif
bool hv_psci_get_cpu_info(unsigned int dense, u64 *mpidr_out, u64 *meta_out);

#define HV_TICK_RATE              5000
#define HV_WINDOWS_IDLE_TICK_RATE 100

u64 hv_windows_active_tick_rate(void);
bool hv_vuart_try_fast_access(struct exc_info *ctx, u64 esr, u64 ipa);
bool hv_standalone_uart_try_fast_access(struct exc_info *ctx, u64 esr, u64 ipa);
u32 hv_standalone_uart_tail(void (*emit)(void *ctx, u8 c), void *ctx);

struct boot_args;
bool hv_fb_init(struct boot_args *gba);
bool hv_fb_shadow_active(void);
void hv_fb_convert_slice(u32 lines);
void hv_fb_convert_tick(void);
void hv_fb_convert_idle(void);
void hv_fb_draw_bugcheck_banner(const char *line1, const char *line2, const char *line3);
void hv_fb_report(void);
u64 hv_fb_shadow_ctl(u64 action);
bool hv_fb_shadow_running(void);
bool hv_fb_shadow_contains(u64 pa);
bool hv_mask_pending_tick(void);
void hv_maybe_exit(void);
void hv_tick(struct exc_info *ctx);
bool hv_handle_t8142_sysreg_assist(u32 instruction, u64 input, u64 *output);
bool hv_recover_t8142_sysreg_undef(struct exc_info *ctx);
void hv_track_t8142_undef_vector(struct exc_info *ctx);
void hv_recheck_t8142_undef_vector(struct exc_info *ctx);
bool hv_windows_check_range_ctxr(u64 base, u64 size);
void hv_verify_t8142_undef_vectors(void);
void hv_scan_t8142_guest_modules(void);
void hv_report_t8142_process(struct exc_info *ctx);
void hv_report_t8142_gic_activity(void);
/* Per-CPU EL2 time accounting; the vector stubs in hv_asm.S call enter/exit. */
void hv_el2_enter(u64 cause);
void hv_el2_exit(void);
void hv_report_t8142_el2_acct(void);
/* Guest TLBI trap totals, printed once at guest exit; docs/windows-tlbi-trap-count.md. */
void hv_report_tlbi_traps(void);
void hv_check_t8142_bugcheck(void);
void hv_dump_t8142_bugcheck_stack(struct exc_info *ctx);

//
// PSCI init
//

void hv_psci_init(void);
void hv_psci_cpu_parked(int cpu);
void hv_vgicv3_init(void);
void init_vgic_irq_queues(void);
//
// windows-native-aic: initialize the Mu-only reserved AIC software-line cleanup
// state used by the timer-FIQ reflector (hv_exc.c, hv_update_fiq()). Windows-ready
// timer delivery uses the per-CPU HCR.VI/AIC EVENT(2/3) bridge instead; it does not
// use AIC2 target affinity or these reserved lines. Must run after AIC and SMP CPU
// discovery are up (see the call site in hv_init(), hv.c).
//
void hv_timer_reflect_init(void);
void hv_timer_native_enable(void);
void hv_timer_reflect_hold(void);
void hv_timer_reflect_enable(void);
void hv_carrier_retire_active_sgis(void);
bool hv_native_aic_event_replay(u64 *event);
bool hv_native_aic_event_read(u64 raw_event, u64 *event);
/*
 * Mu and Windows both own the real AIC.  Mu receives native IRQ and FIQ
 * exceptions; when Mu disables AIC2 CONFIG at ExitBootServices, the hook
 * changes only timer delivery: FIQ remains trapped at EL2 and is presented to
 * Windows as a synthetic IRQ whose AIC EVENT value is the Apple timer source.
 */
void hv_native_aic_transition_init(void);
bool hv_native_aic_active(void);
bool hv_native_aic_windows_active(void);
bool hv_native_aic_windows_ready(void);
bool hv_native_aic_mu_timer_active(void);
bool hv_native_aic_mu_aic_ready(void);
void hv_native_aic_timer_ready(void);
void hv_native_aic_enter_cpu(void);
/*
 * One-shot, idempotent handover: Windows' native AIC controller is installed
 * and may now own interrupt delivery.  Two things can report it -- an AIC2
 * CONFIG enable write, or the HAL extension's explicit SMC (AIC3 has no global
 * CONFIG register, so there is no write to watch).  Returns true for the caller
 * that actually performed the transition.
 */
bool hv_native_aic_windows_controller_ready(const char *source);
bool hv_native_aic_complete_deferred_s4_handoff(const char *source);
void hv_native_aic_delivery_report(void);

/*
 * Keep the mechanics of changing HCR.FMO/IMO/VI in one place. The helper
 * always reads the current CPU-local HCR itself, keeps FIQ routed to EL2, and
 * changes only the IRQ route selected by the caller.
 */
enum hv_native_aic_hcr_route {
    HV_NATIVE_AIC_HCR_PASSTHROUGH,
    HV_NATIVE_AIC_HCR_STARTUP_CARRIER,
    HV_NATIVE_AIC_HCR_SYNTHETIC_DOORBELL,
    HV_NATIVE_AIC_HCR_STARTUP_PENDING,
    HV_NATIVE_AIC_HCR_CLEAR_VI,
};

void hv_native_aic_apply_hcr_route(enum hv_native_aic_hcr_route route);

/*
 * Native-AIC diagnostics are deliberately a fixed-size binary ring rather
 * than printf calls in interrupt paths.  The ring is dumped only on a
 * watchdog/panic path, where the extra output is useful and bounded.
 */
enum hv_native_aic_trace_code {
    HV_NATIVE_AIC_TRACE_CONFIG = 1,
    HV_NATIVE_AIC_TRACE_EVENT_RESERVED,
    HV_NATIVE_AIC_TRACE_BRK,
    HV_NATIVE_AIC_TRACE_STACK,
    HV_NATIVE_AIC_TRACE_CARRIER_VI,
    HV_NATIVE_AIC_TRACE_CARRIER_IAR,
    HV_NATIVE_AIC_TRACE_CARRIER_EOI,
    HV_NATIVE_AIC_TRACE_CARRIER_SYSREG,
    HV_NATIVE_AIC_TRACE_CARRIER_DEFER,
    HV_NATIVE_AIC_TRACE_CARRIER_MIGRATE,
    HV_NATIVE_AIC_TRACE_CARRIER_RETIRE,
    HV_NATIVE_AIC_TRACE_WFI_POLICY,
    HV_NATIVE_AIC_TRACE_TIMER_REPOST,
};

#ifdef RELEASE
static inline void hv_native_aic_trace_record(u16 code, u64 arg0, u64 arg1)
{
    (void)code;
    (void)arg0;
    (void)arg1;
}
static inline void hv_native_aic_trace_context(u16 code, const struct exc_info *ctx)
{
    (void)code;
    (void)ctx;
}
static inline void hv_native_aic_trace_dump(void)
{
}
#else
void hv_native_aic_trace_record(u16 code, u64 arg0, u64 arg1);
void hv_native_aic_trace_context(u16 code, const struct exc_info *ctx);
void hv_native_aic_trace_dump(void);
#endif
bool hv_handle_psci_smc(struct exc_info *ctx);

#endif
