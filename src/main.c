/* SPDX-License-Identifier: MIT AND GPL-2.0-only */

#include "../build/build_cfg.h"
#include "../build/build_tag.h"

#include "../config.h"

#include "adt.h"
#include "aic.h"
#include "boot_options.h"
#include "bringup_t8152.h"
#include "chainload.h"
#include "cpufreq.h"
#include "debugport.h"
#include "display.h"
#include "dockchannel_uart.h"
#include "exception.h"
#include "fb.h"
#include "firmware.h"
#include "gxf.h"
#include "heapblock.h"
#include "kboot.h"
#include "malloc.h"
#include "mcc.h"
#include "memory.h"
#include "nvme.h"
#include "payload.h"
#include "pcie.h"
#include "pmgr.h"
#include "pmu_counter.h"
#include "proxy_fallback.h"
#include "secboot.h"
#include "sep.h"
#include "smp.h"
#include "spmi.h"
#include "stage1_config.h"
#include "stage1_proxy.h"
#include "string.h"
#include "tps6598x.h"
#include "uart.h"
#include "uartproxy.h"
#include "usb.h"
#include "usb_cdc.h"
#include "utils.h"
#include "wdt.h"
#include "xnuboot.h"

struct vector_args next_stage;

const char version_tag[] = "##aura_ver##" BUILD_TAG;
const char *const aura_version = version_tag + 12;

u32 board_id = ~0, chip_id = ~0;

void get_device_info(void)
{
    const char *model = (const char *)adt_getprop(adt, 0, "model", NULL);
    const char *target = (const char *)adt_getprop(adt, 0, "target-type", NULL);

    printf("Device info:\n");

    if (model)
        printf("  Model: %s\n", model);

    if (target)
        printf("  Target: %s\n", target);

    is_mac = !!strstr(model, "Mac");

    int chosen = adt_path_offset(adt, "/chosen");
    if (chosen > 0) {
        if (ADT_GETPROP(adt, chosen, "board-id", &board_id) < 0)
            printf("Failed to find board-id\n");
        if (ADT_GETPROP(adt, chosen, "chip-id", &chip_id) < 0)
            printf("Failed to find chip-id\n");

        printf("  Board-ID: 0x%x\n", board_id);
        printf("  Chip-ID: 0x%x\n", chip_id);
    } else {
        printf("No chosen node!\n");
    }

#ifdef ESP_STAGE2
    /*
     * A production ESP Stage 2 boot publishes the layout by default on chips
     * where default-on hibernation is enabled (currently T6040 and T8142), and
     * on T8103 and T8112 when the target device tree declares hibernation
     * support (apple,wd1-hibernation-backstop on an enabled watchdog node), so
     * Linux can hibernate without a test payload line; hib=0 in the payload
     * always turns it off. Opt-in chips (T6041 and T8132) require hib=1 in the
     * payload. The layout is still refused later if this chip or this placement
     * cannot have it. Stage 1 keeps its policy: no layout unless asked.
     */
    kboot_request_hibernate_layout_default();
#endif

    printf("\n");
}

static void watchdog_init(void)
{
    wdt_disable();
    if (aura_trial_enabled() && wdt_arm_trial())
        printf("WDT: could not arm the trial watchdog\n");
#if defined(CHAINLOADING) && !defined(ESP_STAGE2)
    else if (!aura_trial_enabled() && wdt_arm_boot())
        printf("WDT: could not arm the boot watchdog\n");
    else if (!aura_trial_enabled())
        printf("WDT: boot watchdog armed (%u s)\n", WDT_BOOT_SECONDS);
#elif defined(CHAINLOADING) && !defined(BRINGUP)
    /*
     * Stage 2 on a plain boot takes Stage 1's boot watchdog over with a fresh period: a stop
     * anywhere before the hand-off (storage that never answers, a display or payload step that
     * never returns) would otherwise wait for the power button. The hand-off disarms it again
     * (U-Boot and GRUB menus may wait for a person; U-Boot runs its own watchdog), and so does
     * the first host request. A debug boot has someone at the Mac.
     */
    else if (!aura_trial_enabled() && !aura_debug_enabled() && wdt_arm_boot())
        printf("WDT: could not arm the boot watchdog\n");
    else if (!aura_trial_enabled() && !aura_debug_enabled())
        printf("WDT: boot watchdog armed until the hand-off (%u s)\n", WDT_BOOT_SECONDS);
#endif
}

/* Stage 1 runs at most one proxy window per boot: from its config or an aura-proxy request. */
static bool stage1_window_done;
static enum stage1_proxy_result stage1_window_result = STAGE1_PROXY_TIMEOUT;

static void stage1_run_host_proxy(void)
{
    printf("Stage 1: host request received\n");
    fb_set_active(true);
    uartproxy_run_presynced();
    while (!next_stage.entry)
        uartproxy_run(NULL);
}

static bool stage1_wait_request_window(void)
{
    stage1_window_result = uartproxy_wait_stage1(STAGE1_PROXY_REQUEST_MS);
    if (stage1_window_result == STAGE1_PROXY_CDC || stage1_window_result == STAGE1_PROXY_KIS) {
        stage1_run_host_proxy();
        return true;
    }
    printf("Stage 1: proxy window ended\n");
    return false;
}

bool stage1_proxy_request_window(void)
{
    if (stage1_window_done || stage1_chained || !secboot_host_proxy_allowed())
        return false;
    stage1_window_done = true;
    printf("Stage 1: aura-proxy on the ESP, waiting %u s for a host\n",
           STAGE1_PROXY_REQUEST_MS / 1000);
    return stage1_wait_request_window();
}

#ifdef DEBUGUSB_PROXY
bool stage1_window_offered(void)
{
    return stage1_window_done;
}

/*
 * A boot started by a VDM `reboot debugusb` with a host reading the DockChannel console gets the
 * aura-proxy window, once per chain: not after an earlier aura stage offered one. An ESP Stage 2
 * goes by aura.host-window alone: a Stage 1 without this window chains it with nvme.adopt too,
 * and the host would otherwise have no window at all.
 */
bool debugusb_proxy_window(void)
{
#ifdef ESP_STAGE2
    bool offered = stage1_window_passed;
#else
    bool offered = stage1_chained || stage1_window_passed;
#endif
    if (stage1_window_done || offered || !secboot_host_proxy_allowed() ||
        !dockchannel_uart_host_seen())
        return false;
    stage1_window_done = true;
    printf("aura: debugusb boot, opening proxy window\n");
    printf("Stage 1: waiting %u s for a host\n", STAGE1_PROXY_REQUEST_MS / 1000);
    return stage1_wait_request_window();
}
#endif

#if defined(CHAINLOADING) && !defined(ESP_STAGE2)
/* iBoot's record of the previous boot, read before anything in this boot can change it. */
static bool stage1_boot_record_valid;
static u8 stage1_boot_counts, stage1_boot_error_stage;

static void stage1_read_boot_record(void)
{
    stage1_boot_record_valid = !pmu_read_boot_record(&stage1_boot_counts, &stage1_boot_error_stage);
}

/*
 * A Stage 2 that hangs or faults before its OS starts leaves nothing in this boot to see, but
 * iBoot records the failed boot. Wait briefly for a host then, so one can load a working Stage 2
 * over USB and replace the bad one; without a host, boot the configured Stage 2 again.
 */
bool stage1_recovery_window(void)
{
    if (stage1_window_done || stage1_chained || !stage1_boot_record_valid ||
        !secboot_unrequested_proxy_allowed() ||
        !stage1_previous_boot_stopped_early(stage1_boot_counts, stage1_boot_error_stage))
        return false;
    stage1_window_done = true;
    printf("Stage 1: the last boot stopped before an OS (failed boots %u, stage 0x%x); "
           "waiting %u s for a host\n",
           stage1_boot_counts & 0xf, stage1_boot_error_stage, STAGE1_RECOVERY_WINDOW_MS / 1000);
    stage1_window_result = uartproxy_wait_stage1(STAGE1_RECOVERY_WINDOW_MS);
    if (stage1_window_result == STAGE1_PROXY_CDC || stage1_window_result == STAGE1_PROXY_KIS) {
        stage1_run_host_proxy();
        return true;
    }
    printf("Stage 1: recovery window ended\n");
    return false;
}
#else
bool stage1_recovery_window(void)
{
    return false;
}
#endif

/* Shown on the panel: this is where a user without a USB host ends up. */
static void stage1_explain_failure(const char *file)
{
    printf("\nStage 1: could not start the configured Stage 2 from the EFI partition.\n"
           "  Check that %s exists on its EFI partition.\n"
           "  Hold the power button to shut down, then hold it again to choose another "
           "system.\n",
           file);
    if (wdt_boot_watchdog_armed() && secboot_unrequested_proxy_allowed())
        printf("  Without a host, this Mac restarts by itself within %u s to try again.\n",
               WDT_BOOT_SECONDS);
}

/*
 * Shown on the panel. No proxy: a host could run anything through it. Never stop here: nobody may
 * be at the Mac. A Stage 1 reboots into the same check (the owner can choose another system at
 * startup); a Stage 2 reboots to Stage 1, which boots its configured image.
 */
static void reboot_without_next_stage(void)
{
    printf("\nNo next stage could be started, and this build gives no USB host a proxy.\n"
           "  Rebooting in 10 s. To stop, hold the power button and choose another\n"
           "  system; then reinstall %sStage 2.\n",
           secboot_enforcing() ? "a signed " : "");
    mdelay(10000);
    flush_and_reboot();
}

void run_actions(void)
{
    bool usb_up = false;
    enum stage1_proxy_result window_result = STAGE1_PROXY_TIMEOUT;
    enum stage1_payload_action payload_action;

    /* An enforcing build never gives a USB host the proxy: it would run unsigned code. */
    u32 window_ms = secboot_host_proxy_allowed() ? stage1_config_window_ms() : 0;
    /* aura-proxy: wait for a host, then boot as normal if none came. */
    if (aura_proxy_enabled() && secboot_host_proxy_allowed() &&
        window_ms < STAGE1_PROXY_REQUEST_MS) {
        printf("aura-proxy: waiting %u s for a host\n", STAGE1_PROXY_REQUEST_MS / 1000);
        window_ms = STAGE1_PROXY_REQUEST_MS;
    } else if (window_ms) {
        /* Announced as aura-proxy's window is: host tools claim the window on this line */
        printf("Stage 1: waiting %u s for a host\n", window_ms / 1000);
    }
    if (window_ms) {
        window_result = stage1_window_result = uartproxy_wait_stage1(window_ms);
        stage1_window_done = true;
        if (window_result == STAGE1_PROXY_CDC || window_result == STAGE1_PROXY_KIS) {
            stage1_run_host_proxy();
            return;
        }
        printf("Stage 1: proxy window ended\n");
    }

#ifndef BRINGUP
#ifdef EARLY_PROXY_TIMEOUT
    int node = adt_path_offset(adt, "/chosen/asmb");
    u64 lp_sip0 = 0;

    if (node >= 0) {
        ADT_GETPROP(adt, node, "lp-sip0", &lp_sip0);
        printf("Boot policy: sip0 = %ld\n", lp_sip0);
    }

    if (chip_id != T8140 && !cur_boot_args.video.display && lp_sip0 == 127 &&
        secboot_host_proxy_allowed()) {
        if (!usb_up) {
            printf("Bringing up USB for early debug...\n");
            usb_init();
            usb_iodev_init();
            usb_up = true;
        }

        printf("Waiting for proxy connection... ");
        for (int i = 0; i < EARLY_PROXY_TIMEOUT * 100; i++) {
            for (int j = 0; j < USB_IODEV_COUNT; j++) {
                iodev_id_t iodev = IODEV_USB0 + j;

                if (!(iodev_get_usage(iodev) & USAGE_UARTPROXY))
                    continue;

                usb_iodev_vuart_setup(iodev);
                iodev_handle_events(iodev);
                if (iodev_can_write(iodev) || iodev_can_write(IODEV_USB_VUART)) {
                    printf(" Connected!\n");
                    uartproxy_run(NULL);
                    return;
                }
            }

            mdelay(10);
            if (i % 100 == 99)
                printf(".");
        }
        printf(" Timed out\n");
    }
#endif
#endif

    printf("Checking for payloads...\n");

    bool payload_valid = payload_run() == 0;
    payload_action = stage1_proxy_payload_action(stage1_window_result, payload_valid,
                                                 usb_cdc_ready(), !usb_cdc_owns_carrier());
    if (payload_action == STAGE1_PAYLOAD_NATIVE) {
        printf("Valid payload found\n");
        return;
    }
    fb_set_active(true);

    printf("No valid payload found\n");
    if (stage1_config_target())
        stage1_explain_failure("the file this Stage 1 names");

    if (payload_action == STAGE1_PAYLOAD_HALT)
        panic("Stage 1: no safe proxy carrier after CDC failure\n");

    if (!secboot_unrequested_proxy_allowed())
        reboot_without_next_stage();

    /*
     * An aura-try trial reboots after a bounded wait for a host instead of stopping here
     * (proxy_fallback.c). It listens on the carriers already up and decides before USB is brought
     * up below: that bring-up may reset a port controller and arm a watchdog of its own, which a
     * stage on its way to a reboot must not do.
     */
    bool host_attached = proxy_fallback("no payload could be started");

#ifndef BRINGUP
    /*
     * A proxy window brought USB up already; a second bring-up would register its ports twice. A
     * host that attached in the fallback window has its carrier: bringing USB up could drop it.
     */
    if (!host_attached && !usb_up && !aura_debug_enabled() &&
        !(stage1_window_done && chip_id != T8140)) {
        usb_init();
        usb_iodev_init();
    }
#endif

    printf("Running proxy...\n");

    uartproxy_run(NULL);
}

/*
 * Only on the way into the proxy, which a host reaches through the debug port alone. The check
 * takes every port controller out of its boot power state, and a kernel expects to find them in
 * it (t8152_usb_handoff()), so a boot that goes straight to a payload does not run it.
 */
static void t8152_debugport_check(void)
{
    debugport_powerup();
    debugport_check();
}

#if defined(STAGE1) && defined(USE_FB) && !defined(NO_DISPLAY)
/*
 * No next stage started: light a display to show why. Its bring-up logs more than a screen holds,
 * so repeat what was printed before it.
 */
static void t8152_show_failure(void)
{
    static char text[1024];
    size_t len = iodev_console_snapshot(text, sizeof(text)), start = 0;

    if (display_init_last_stage() < 0)
        printf("display: initialization failed, continuing with firmware framebuffer\n");
    /* From the first whole line on */
    while (start < len && text[start++] != '\n')
        ;
    printf("\nBefore the display came up:\n");
    iodev_console_write(text + start, len - start);
}
#endif

static void t8152_run_proxy(void)
{
    /* Adopt firmware power and USB state. Only the qualified display route
     * may be initialized here; secondary CPUs remain parked for the proxy. */
    printf("T8152: bring-up with native SMP (board 0x%x)\n", board_id);
    mmu_init();
    watchdog_init();
    if (smp_init() < 0)
        panic("Unsupported T8152 CPU topology\n");
    /* The DCPEXT0/DPTX_PHY power gates are PMGR2 devices; without this the
     * HDMI phy stays gated and the first register access aborts. */
    pmgr_init();
#ifdef USE_FB
    if (display_init() < 0)
        printf("display: initialization failed, continuing with firmware framebuffer\n");
    fb_init(false);
    fb_display_logo();
#ifdef FB_SILENT_MODE
    /* Drawing a line takes 5.5 ms at 4K. A failure below brings the log to the screen. */
    fb_set_active(!cur_boot_args.video.display);
#else
    fb_set_active(true);
#endif
#endif
#ifndef STAGE1
    /* What the T8152 Linux device trees expect the loader to have done. */
    t8152_usb_prep();
    t8152_n1_power();
    t8152_sdreader_power();
    t8152_pcie_prep();
#endif
    printf("Initialization complete.\n");

    /*
     * An appended payload (or boot= from storage) boots directly, unless aura-proxy asks for the
     * proxy first and this stage may give one: never in the secure flavour or while enforcing.
     */
    const bool proxy_request = aura_proxy_enabled() && secboot_host_proxy_allowed();
    if (!proxy_request) {
        printf("Checking for payloads...\n");
        if (payload_run() == 0) {
            printf("Valid payload found\n");
            return;
        }
        printf("No valid payload found\n");
    }
    /* No return to the boot from here on: show the log, also what it holds already. */
    fb_set_active(true);
#if defined(STAGE1) && defined(USE_FB) && !defined(NO_DISPLAY)
    t8152_show_failure();
#endif
    if (!proxy_request) {
        const char *target = stage1_config_target();
        if (target)
            stage1_explain_failure(strchr(target, ';') + 1);
        if (!secboot_unrequested_proxy_allowed())
            reboot_without_next_stage();
    }
    t8152_debugport_check();
    /* A failed trial with no host should return to the configured image before WD2 fires. */
    if (!proxy_request && aura_trial_enabled())
        proxy_fallback("no payload could be started");
    printf("Running proxy...\n");
    uartproxy_run(NULL);
}

/*
 * J804 (14-inch MacBook Pro M6, Mac18,1, board 0x22) on the shared T8152 entry path. Unlike
 * J873g it has no KIS console and no DCP bring-up here: the proxy runs on the USB0 CDC device,
 * the panel keeps iBoot's framebuffer, and aura runs on the boot CPU only.
 */
static bool j804_is_target(void)
{
    u32 model_len = 0, target_len = 0;
    const char *model = adt_getprop(adt, 0, "model", &model_len);
    const char *target = adt_getprop(adt, 0, "target-type", &target_len);

    return board_id == 0x22 && model && model_len == sizeof("Mac18,1") &&
           !memcmp(model, "Mac18,1", sizeof("Mac18,1")) && target && target_len == sizeof("J804") &&
           !memcmp(target, "J804", sizeof("J804"));
}

static void j804_usb_step(unsigned step)
{
    printf("J804: USB0 step %u\n", step);
}

/*
 * Wake hpm0 (SSPS 0) and leave it awake, as j873_hpm_wake() does for the J873 ports:
 * tps6598x_shutdown() would put the controller back to sleep, and a sleeping controller does not
 * connect the port's USB2 path. J804's hpm0 refuses AP-side USB2 routing, so none is attempted.
 */
static int j804_hpm0_wake(void)
{
    spmi_dev_t *spmi = spmi_init("/arm-io/nub-spmi-a0");
    if (!spmi) {
        printf("J804: nub-spmi-a0 init failed\n");
        return -1;
    }
    tps6598x_dev_t *tps = tps6598x_init_spmi("/arm-io/nub-spmi-a0/hpm0", spmi);
    int ret = tps ? tps6598x_powerup(tps) : -1;
    printf(ret ? "J804: hpm0 wake (SSPS 0) failed\n" : "J804: hpm0 awake (SSPS 0), left on\n");
    free(tps);
    spmi_shutdown(spmi);
    return ret;
}

static void j804_run_proxy(void)
{
    printf("J804: USB CDC bring-up, single CPU\n");
    mmu_init();
    wdt_disable();
    /* Registers the boot CPU (kboot prunes CPUs that are not alive) and validates the CPU map;
     * no secondary is started here. */
    if (smp_init() < 0)
        printf("J804: SMP init failed; kboot will have no live CPU\n");
#ifdef USE_FB
    /* Draw over iBoot's scanout without touching DCP: the logo is the visible proof that this
     * image is executing. */
    fb_init(false);
    fb_display_logo();
    fb_set_active(true);
#endif
    /* KIS is unavailable on J804: its hpm0 refuses the AP's USB2 routing request and never
     * routes USB2 after the host VDM. Use the T8152 USB0 CDC device instead (left-front port);
     * the proxy polls it. */
    j804_hpm0_wake();
    if (usb_cdc_link_start(j804_usb_step, false))
        printf("J804: USB0 CDC start failed\n");
    else
        printf("J804: USB0 CDC up, proxy on USB\n");
    /* PMGR topology (only powers parents of active devices); lets the proxy power the MTP
     * domains (MTP_CPU/SRAM/...), which iBoot leaves off. */
    if (pmgr_init())
        printf("J804: pmgr init failed\n");
#ifndef STAGE1
    /* Left-rear (usb-drd1) and right (usb-drd3) USB-C ports as USB2 hosts, as t8152_usb_prep()
     * does for T8152; Linux describes them as DWC3 hosts. */
    t8152_usb_prep();
    /* apcie as on J873g: port 0 is the N1 (Wi-Fi/BT, SMC-held reset), port 2 the SD reader.
     * Same ADT layout; pcie-apple trains the ports. */
    t8152_n1_power();
    t8152_sdreader_power();
    t8152_pcie_prep();
#endif
    printf("Initialization complete.\n");
    /*
     * An appended payload boots directly, as on J873g. Under CHAINLOADING a Stage 1 also
     * chainloads its configured Stage 2 from the ESP (an aura-proxy file there opens a host
     * window first), and a Stage 2 boots its appended kernel. USB0 CDC is up already, so a
     * failure falls back to the same proxy.
     */
#if defined(CHAINLOADING) && !defined(ESP_STAGE2)
    stage1_read_boot_record();
#endif
    printf("Checking for payloads...\n");
    if (payload_run() == 0 && next_stage.entry) {
        printf("Valid payload found\n");
        return;
    }
#ifdef CHAINLOADING
    if (stage1_config_target())
        printf("\nStage 1: could not start the configured Stage 2 from the EFI partition.\n");
#endif
#ifdef SECBOOT_SECURE_FLAVOUR
    /* As on J873g: the secure flavour has no proxy (secboot_host_proxy_allowed()). */
    printf("\nSecure boot: no verified next stage could be started, and this build gives\n"
           "  no USB host a proxy. Rebooting in 10 s.\n");
    mdelay(10000);
    flush_and_reboot();
#else
    printf("Running proxy...\n");
    uartproxy_run(NULL);
#endif
}

void aura_main(void)
{
    printf("\n\naura %s\n", aura_version);
    printf("Copyright Aurora Silicon and contributors\n");
    printf("GPL-2.0-only, with inherited code under MIT. See LICENSE.\n\n");

    printf("Running in EL%lu\n\n", mrs(CurrentEL) >> 2);

    firmware_init();

    heapblock_init();

    if (chip_id == T8152 && j804_is_target()) {
        j804_run_proxy();
        goto next_stage;
    }
    if (chip_id == T8152) {
        t8152_run_proxy();
        goto next_stage;
    }

#ifndef BRINGUP
#ifndef STAGE1
    if (supports_gxf())
        gxf_init();
#endif
    /*
     * This runs before the trial watchdog is armed, so a failure here resets the Mac with no
     * trial fallback. No MCC driver fails on what the ADT says: an unknown revision, an ADT that
     * does not give a driver its counts (4 or 8 bytes) or register windows, or that contradicts
     * itself, and a firmware-owned cache in a state aura does not know leave the MCC alone
     * (MCC_UNSUPPORTED), as does a SoC with no MCC in the ADT (MCC_ABSENT).
     * mcc_unmap_carveouts() then takes the carveouts from the ADT list, which it requires, and
     * kboot_boot() refuses a T8140 whose MCC was left alone.
     */
    if (mcc_init() < 0)
        panic("MCC initialization failed\n");
    mmu_init();
    if (aic_init())
        sysop("msr daifclr, 2"); // IRQ, masked since exception_initialize()
    smp_init();
#endif
    watchdog_init();
#ifndef BRINGUP
    if (pmgr_init() && chip_id == T8140)
        panic("T8140 PMGR initialization failed\n");
#ifdef USE_DEBUG_USB
    tps6598x_enable_debugusb();
#else
    if (aura_debug_enabled())
        tps6598x_enable_debugusb();
#endif
#ifdef USE_FB
    display_init();
    // Kick DCP to sleep, so dodgy monitors which cause reconnect cycles don't cause us to lose the
    // framebuffer.
    display_shutdown(DCP_SLEEP_IF_EXTERNAL);
    // On idevice we need to always clear, because otherwise it looks scuffed on white devices
    fb_init(!is_mac);
    fb_display_logo();
#ifdef FB_SILENT_MODE
    fb_set_active(!cur_boot_args.video.display);
#else
    fb_set_active(true);
#endif
#endif

#ifndef STAGE1
    cpufreq_fixup();
#endif
#endif

#if defined(CHAINLOADING) && !defined(ESP_STAGE2)
    stage1_read_boot_record();
#endif
    /*
     * Nothing else in an aura chain clears iBoot's failed-boot count, on any chip: a test kernel
     * that hangs, or a proxy session that ends in a reset, counts as a failed boot, and enough of
     * them end in recoveryOS. The primary PMU's info-leg_scrpad in the ADT locates the count on
     * every SoC; one without it is left alone, and the Stage 1 recovery window has already read
     * the record.
     */
    pmu_clear_panic_counter();

    printf("Initialization complete.\n");

    run_actions();

next_stage:
    if (!next_stage.entry) {
        panic("Nothing to do!\n");
    }
    if (smp_has_pending_calls()) {
        next_stage.entry = NULL;
        panic("Refusing next stage while secondary callbacks are pending\n");
    }

    printf("Preparing to run next stage at %p...\n", next_stage.entry);

    if (!nvme_shutdown()) {
        /* Shown on the panel, like the other proxy stops */
        fb_set_active(true);
        printf("NVMe handoff failed; returning to proxy\n");
        if (!secboot_unrequested_proxy_allowed())
            flush_and_reboot();
        /* The T8152 handoff has put the port controllers back in their boot power state, where
         * the debug port takes no host: wake them for the proxy, as on the way into it above. */
        if (chip_id == T8152)
            t8152_debugport_check();
        proxy_fallback("NVMe handoff failed");
        uartproxy_run(NULL);
        panic("NVMe handoff failed\n");
    }
    usb_cdc_cleanup();
    usb_t8152_handoff(); /* J804 only: stop USB0 and idle its DART stream for the next stage */
    exception_shutdown();
#ifndef BRINGUP
    if (chip_id != T8152) {
        usb_iodev_shutdown();
#ifndef STAGE1
        /*
         * A controller that could not be stopped keeps its buffers: boot on with
         * them reserved, so the kernel never hands out memory it may still write.
         */
        if (kboot_reserve_usb_dma())
            printf("USB: retained DMA not fully reserved; booting on\n");
#endif
        /* Its firmware may still use memory the next stage will reuse. */
        if (display_shutdown(DCP_SLEEP_IF_EXTERNAL) < 0) {
            fb_set_active(true);
            printf("Display handoff failed; returning to proxy\n");
            if (!secboot_unrequested_proxy_allowed())
                flush_and_reboot();
            proxy_fallback("Display handoff failed");
            uartproxy_run(NULL);
            panic("Display handoff failed\n");
        }
    }
#ifdef USE_FB
    fb_shutdown(next_stage.restore_logo);
#endif
    mmu_shutdown();
#endif

    /* Give the next stage of a trial boot the whole watchdog period. */
    bool trial_armed = false;
    if (aura_trial_enabled()) {
        trial_armed = !wdt_arm_trial();
        if (!trial_armed)
            printf("WDT: could not arm the trial watchdog\n");
    }
#if defined(CHAINLOADING) && defined(ESP_STAGE2)
    /*
     * A resume from hibernation (hib=1) hands to a kernel that must unfreeze its own devices
     * before it can pet a watchdog; a step that wedges there would otherwise wait for the power
     * button. Keep WD2 armed in reset mode across the hand-off, as a trial boot does: the kernel's
     * driver finds it running and keeps it fed on a good resume, and a wedged one resets instead.
     * The layout is on by default and is not itself a resume; only hib=1 keeps the watchdog.
     * A trial watchdog armed above already covers the hand-off: it is kept as it is, since a
     * second arm that fails its readback would leave the watchdog disabled.
     */
    if (!trial_armed && kboot_hibernate_resume_boot()) {
        if (wdt_arm_seconds(WDT_BOOT_SECONDS))
            printf("WDT: could not arm the hibernation-resume watchdog\n");
        else
            printf("WDT: hibernation-resume watchdog armed until the kernel takes it (%u s)\n",
                   WDT_BOOT_SECONDS);
    }
    /* A plain boot without hib=1 brings its own watchdog: leave the hardware as Stage 2 found it.
     */
    else if (!aura_trial_enabled())
        wdt_disarm_boot();
#endif
    printf("Vectoring to next stage...\n");
#if defined(CHAINLOADING) && !defined(ESP_STAGE2)
    stage1_log_flush();
#endif

    next_stage.entry(next_stage.args[0], next_stage.args[1], next_stage.args[2], next_stage.args[3],
                     next_stage.args[4]);

    panic("Next stage returned!\n");
}
