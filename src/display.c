/* SPDX-License-Identifier: MIT AND GPL-2.0-only */

#include "../build/build_cfg.h"

#include "display.h"
#include "adt.h"
#include "assert.h"
#include "dcp.h"
#include "dcp_iboot.h"
#include "display_route.h"
#include "fb.h"
#include "firmware.h"
#include "memory.h"
#include "soc.h"
#include "sptm_virt.h"
#include "string.h"
#include "utils.h"
#include "xnuboot.h"

#ifndef NO_DISPLAY
#include "dcp/atc_phy.h"
#endif
#include "dcp/atc_phy_t8103.h"
#include "dcp/dptx_phy.h"

#ifndef NO_DISPLAY

#ifdef ESP_STAGE2
#define DISPLAY_STATUS_DELAY         20
#define DISPLAY_STATUS_RETRIES(dptx) ((dptx) ? 500 : 100)
#else
#define DISPLAY_STATUS_DELAY         100
#define DISPLAY_STATUS_RETRIES(dptx) ((dptx) ? 100 : 20)
#endif

#define COMPARE(a, b)                                                                              \
    if ((a) > (b)) {                                                                               \
        *best = modes[i];                                                                          \
        continue;                                                                                  \
    } else if ((a) < (b)) {                                                                        \
        continue;                                                                                  \
    }

static dcp_dev_t *dcp;
static dcp_iboot_if_t *iboot;
static u64 fb_dva;
static u64 fb_size;
bool has_dcp;
bool display_is_external;
bool display_is_dptx;
bool display_needs_power_cycle;
static bool display_external_lit;

static const display_config_t display_config_m1 = {
    .dcp = "/arm-io/dcp",
    .dcp_dart = "/arm-io/dart-dcp",
    .disp_dart = "/arm-io/dart-disp0",
    .pmgr_dev = "DISP0_CPU0",
    .dcp_alias = "dcp",
};

/* J873g HDMI: as on macOS, the base DCP (dispint0) drives the dptx-phy in
 * display-crossbar0's lpdptx slot, through the PS190 DP-to-HDMI converter
 * powered from dp2hdmi-gpio0. */
static const display_config_t display_config_j873_hdmi = {
    .dcp = "/arm-io/dcp",
    .dcp_dart = "/arm-io/dart-dcp",
    .disp_dart = "/arm-io/dart-disp0",
    .dp2hdmi_gpio = "/arm-io/dp2hdmi-gpio0",
    .dptx_phy = "/arm-io/dptx-phy",
    .pmgr_dev = "DISP0_CPU0",
    .dcp_alias = "dcp",
    .dcp_index = 0,
    .num_dptxports = 2,
};

/* J873g HDMI next to a USB-C display: the base DCP drives USB-C, so HDMI goes
 * through DCPEXT0 (dispext0, source select 1). */
static const display_config_t display_config_j873_hdmi_ext = {
    .dcp = "/arm-io/dcpext0",
    .dcp_dart = "/arm-io/dart-dcpext0",
    .disp_dart = "/arm-io/dart-dispext0",
    .dp2hdmi_gpio = "/arm-io/dp2hdmi-gpio0",
    .dptx_phy = "/arm-io/dptx-phy",
    .pmgr_dev = "DISPEXT0_CPU0",
    .dcp_alias = "dcpext0",
    .dcp_index = 1,
    .num_dptxports = 2,
};

/* Config used by display_start_dcp(); the USB-C route keeps the base DCP. */
static const display_config_t *t8152_config = &display_config_m1;

/* J873g second display (HDMI while USB-C is up). Its state is kept here and
 * swapped with the globals while it is configured; the console stays on the
 * first display. The loader reads display_second_video. */
static struct {
    dcp_dev_t *dcp;
    dcp_iboot_if_t *iboot;
    u64 fb_dva, fb_size;
    bool fb_dva_allocated;
    bool is_dptx;
    const display_config_t *cfg;
    struct boot_video video;
} display_other;
struct boot_video display_second_video;

/* T8152: the RTKit of the internal DCP and of DCPEXT0 at the hand-off: -1 aura never
 * started it, 1 running, 0 quiesced after a failed start. HDMI uses DCPEXT0 both as the
 * second display and in place of a USB-C display that failed. */
static int display_dcp_state = -1, display_dcpext0_state = -1;

/* The state of the DCP that the current configuration uses. */
static int *display_active_state(void)
{
    if (chip_id != T8152)
        return NULL;
    if (!strcmp(t8152_config->dcp, "/arm-io/dcp"))
        return &display_dcp_state;
    if (!strcmp(t8152_config->dcp, "/arm-io/dcpext0"))
        return &display_dcpext0_state;
    return NULL;
}

int display_dcp_handoff_state(void)
{
    return display_dcp_state;
}

int display_dcpext0_handoff_state(void)
{
    return display_dcpext0_state;
}
/* Framebuffer size display_start_dcp maps instead of /vram (the first
 * display's memory) when bringing up the second display. */
static u64 display_fb_override_size;
/* display_configure() runs for the second display, with the first one lit. */
static bool display_second;
/* "max" mode config: the largest of the sink's own modes, without the
 * boot-console preference for modes up to 1920x1200 or for ones that fit the
 * current framebuffer. */
static bool display_mode_max;
/* fb_dva came from iova_alloc() (a framebuffer that did not fit at its old DVA)
 * and goes back to the allocator when it is replaced. */
static bool fb_dva_allocated;

#define USE_DCPEXT 1

static const display_config_t display_config_t8103_dcpext[2] = {
    {
        .dcp = "/arm-io/dcpext",
        .dcp_dart = "/arm-io/dart-dcpext",
        .disp_dart = "/arm-io/dart-dispext0",
        .dptx_phy = "/arm-io/atc-phy0",
        .pmgr_dev = "DISPEXT_CPU0",
        .dcp_alias = "dcpext",
        .dcp_index = 0,
        .num_dptxports = 2,
    },
    {
        .dcp = "/arm-io/dcpext",
        .dcp_dart = "/arm-io/dart-dcpext",
        .disp_dart = "/arm-io/dart-dispext0",
        .dptx_phy = "/arm-io/atc-phy1",
        .pmgr_dev = "DISPEXT_CPU0",
        .dcp_alias = "dcpext",
        .dcp_index = 0,
        .num_dptxports = 2,
    },
};

static const display_config_t *t8103_config = &display_config_m1;
/* True while bringing up T8103 USB-C DP alongside an already-live HDMI display on /vram. */
static bool display_mirroring_vram;

/* The controllers whose live AFK endpoints are passed on (dcp.afk-live=). */
static const char *const display_afk_paths[2] = {"/arm-io/dcp", "/arm-io/dcpext0"};
/* Endpoints an earlier aura stage left running on them (dcp.afk-live=). */
static u32 display_afk_inherited[2];
/* This stage took the earlier stage's display over as it was, and which controllers it
 * started a session of its own on since: only an adopted, untouched one still runs those. */
static bool display_afk_adopted;
static bool display_afk_restarted[2];
static char display_afk_line[sizeof("dcp.afk-live=ffff,ffff")];

/* This stage starts a session of its own on the controller at @adt_path. */
static void display_afk_restart(const char *adt_path)
{
    for (size_t i = 0; i < ARRAY_SIZE(display_afk_paths); i++)
        if (!strcmp(display_afk_paths[i], adt_path))
            display_afk_restarted[i] = true;
}

/*
 * J473: HDMI (the DP to HDMI converter behind dptx-phy) on the primary DCP, as
 * macOS does; dcpext serves the USB-C ports, where it offers DSC.
 */
static const display_config_t display_config_m2 = {
    .dcp = "/arm-io/dcp",
    .dcp_dart = "/arm-io/dart-dcp",
    .disp_dart = "/arm-io/dart-disp0",
    .pmgr_dev = "DISP0_CPU0",
    .dcp_alias = "dcp",
    .dcp_index = 0,
    .dp2hdmi_gpio = "/arm-io/dp2hdmi-gpio",
    .dptx_phy = "/arm-io/dptx-phy",
    .num_dptxports = 2,
};

static const display_config_t display_config_m2_pro_max = {
#if USE_DCPEXT
    .dcp = "/arm-io/dcpext0",
    .dcp_dart = "/arm-io/dart-dcpext0",
    .disp_dart = "/arm-io/dart-dispext0",
    .pmgr_dev = "DISPEXT0_CPU0",
    .dcp_alias = "dcpext0",
    .dcp_index = 1,
    .num_dptxports = 2,
#else
    .dcp = "/arm-io/dcp0",
    .dcp_dart = "/arm-io/dart-dcp0",
    .disp_dart = "/arm-io/dart-disp0",
    .pmgr_dev = "DISP0_CPU0",
    .dcp_alias = "dcp",
    .dcp_index = 0,
    .num_dptxports = 1,
#endif
    .dp2hdmi_gpio = "/arm-io/dp2hdmi-gpio0",
    .dptx_phy = "/arm-io/lpdptx-phy0",
};

static const display_config_t display_config_m2_ultra = {
    .dcp = "/arm-io/dcpext4",
    .dcp_dart = "/arm-io/dart-dcpext4",
    .disp_dart = "/arm-io/dart-dispext4",
    .dp2hdmi_gpio = "/arm-io/dp2hdmi-gpio1",
    .dptx_phy = "/arm-io/lpdptx-phy1",
    .pmgr_dev = "DISPEXT0_CPU0",
    .dcp_alias = "dcpext4",
    .dcp_index = 1,
    .num_dptxports = 2,
    .die = 1,
};

#define abs(x) ((x) >= 0 ? (x) : -(x))

u64 display_mode_fb_size(dcp_timing_mode_t *mode)
{
    // assume 4 byte per pixel (either BGRA x2r10b10g10)
    return mode->width * mode->height * 4;
}

static void display_choose_timing_mode(dcp_timing_mode_t *modes, int cnt, dcp_timing_mode_t *best,
                                       dcp_timing_mode_t *want)
{
    /* Byte 0 bit 6 marks standard modes a converter adds on its own (the
     * J873g PS190 lists 3840x2160 for a 2560x1440 EIZO); "max" skips them. */
    for (int i = 0; i < cnt; i++)
        printf("display: mode %4dx%-4d %3d.%02d Hz%s%s\n", modes[i].width, modes[i].height,
               modes[i].fps >> 16, ((modes[i].fps & 0xffff) * 100 + 0x7fff) >> 16,
               modes[i].valid ? "" : " (not valid)",
               (modes[i].pad[0] & 0x40) ? " (added by the converter)" : "");

    *best = modes[0];

    for (int i = 1; i < cnt; i++) {
        COMPARE(modes[i].valid, best->valid);
        if (want && want->valid) {
            COMPARE(modes[i].width == want->width && modes[i].height == want->height,
                    best->width == want->width && best->height == want->height);
            /* Without a wanted rate, the rules below choose it. */
            if (want->fps) {
                COMPARE(-abs((long)modes[i].fps - (long)want->fps),
                        -abs((long)best->fps - (long)want->fps));
            }
        } else if (!display_mode_max) {
            COMPARE(display_mode_fb_size(&modes[i]) <= fb_size,
                    display_mode_fb_size(best) <= fb_size);
        }

        /* Skip modes a converter adds on its own (see above); the
         * sink's EDID modes have byte 0 bit 6 clear. */
        COMPARE(!(modes[i].pad[0] & 0x40), !(best->pad[0] & 0x40));
        if (!display_mode_max) {
            COMPARE(modes[i].width <= 1920, best->width <= 1920);
            COMPARE(modes[i].height <= 1200, best->height <= 1200);
        }
        COMPARE(modes[i].fps <= 60 << 16, best->fps <= 60 << 16);
        COMPARE(modes[i].width, best->width);
        COMPARE(modes[i].height, best->height);
        COMPARE(modes[i].fps, best->fps);
    }

    printf("display: timing mode: valid=%d %dx%d %d.%02d Hz\n", best->valid, best->width,
           best->height, best->fps >> 16, ((best->fps & 0xffff) * 100 + 0x7fff) >> 16);
}

static void display_choose_color_mode(dcp_color_mode_t *modes, int cnt, dcp_color_mode_t *best)
{
    *best = modes[0];

    for (int i = 1; i < cnt; i++) {
        COMPARE(modes[i].valid, best->valid);
        COMPARE(modes[i].bpp <= 32, best->bpp <= 32);
        COMPARE(modes[i].bpp, best->bpp);
        COMPARE(-modes[i].colorimetry, -best->colorimetry);
        COMPARE(-modes[i].encoding, -best->encoding);
        COMPARE(-modes[i].eotf, -best->eotf);
    }

    printf("display: color mode: valid=%d colorimetry=%d eotf=%d encoding=%d bpp=%d\n", best->valid,
           best->colorimetry, best->eotf, best->encoding, best->bpp);
}

int display_get_vram(u64 *paddr, u64 *size)
{
    int ret = 0;
    int adt_path[4];
    int node = adt_path_offset_trace(adt, "/vram", adt_path);

    if (node < 0) {
        printf("display: '/vram' not found\n");
        return -1;
    }

    int pp = 0;
    while (adt_path[pp])
        pp++;
    adt_path[pp + 1] = 0;

    ret = adt_get_reg(adt, adt_path, "reg", 0, paddr, size);
    if (ret < 0) {
        printf("display: failed to read /vram/reg\n");
        return -1;
    }

    if (*paddr != cur_boot_args.video.base) {
        printf("display: vram does not match boot_args.video.base\n");
        return -1;
    }

    return 0;
}

/* True only when both DARTs dropped the range; otherwise keep its IOVA and memory. */
static bool display_unmap_fb(uintptr_t iova, size_t size)
{
    if (!dart_unmap_checked(dcp->dart_disp, iova, size))
        return false;
    return dart_unmap_checked(dcp->dart_dcp, iova, size);
}

/* Whether the pages from old_size up to size are free behind a framebuffer mapping,
 * on both DARTs. The firmware has mappings of its own there. */
static bool display_fb_has_room(uintptr_t iova, size_t old_size, size_t size)
{
    for (size_t offset = old_size; offset < size; offset += SZ_16K)
        if (dart_translate_silent(dcp->dart_disp, iova + offset) ||
            dart_translate_silent(dcp->dart_dcp, iova + offset))
            return false;
    return true;
}

static uintptr_t display_map_fb(uintptr_t iova, u64 paddr, u64 size)
{
    if (dart_has_failed(dcp->dart_disp) || dart_has_failed(dcp->dart_dcp))
        return DART_PTR_ERR;
    if (iova == 0) {
        u64 iova_disp0 = 0;
        u64 iova_dcp = 0;

        // start scanning for free iova space on vm-base
        iova_dcp = dart_find_iova(dcp->dart_dcp, dart_vm_base(dcp->dart_dcp) + SZ_16K, size);
        if (DART_IS_ERR(iova_dcp)) {
            printf("display: failed to find IOVA for fb of %06zx bytes (dcp)\n", size);
            return iova_dcp;
        }

        // try to map the fb to the same IOVA on disp0
        iova_disp0 = dart_find_iova(dcp->dart_disp, iova_dcp, size);
        if (DART_IS_ERR(iova_disp0)) {
            printf("display: failed to find IOVA for fb of %06zx bytes (disp0)\n", size);
            return iova_disp0;
        }

        // try to find the same IOVA on DCP again
        if (iova_disp0 != iova_dcp) {
            iova_dcp = dart_find_iova(dcp->dart_dcp, iova_disp0, size);
            if (DART_IS_ERR(iova_dcp)) {
                printf("display: failed to find IOVA for fb of %06zx bytes (dcp)\n", size);
                return iova_dcp;
            }
        }

        // assume this results in the same IOVA, not sure if this is required but matches what iboot
        // does on other models.
        if (iova_disp0 != iova_dcp) {
            printf("display: IOVA mismatch for fb between dcp (%08lx) and disp0 (%08lx)\n",
                   (u64)iova_dcp, (u64)iova_disp0);
            return DART_PTR_ERR;
        }

        iova = iova_dcp;
    }

    int ret = dart_map(dcp->dart_disp, iova, (void *)paddr, size);
    if (ret < 0) {
        printf("display: failed to map fb to dart-disp0\n");
        return DART_PTR_ERR;
    }

    ret = dart_map(dcp->dart_dcp, iova, (void *)paddr, size);
    if (ret < 0) {
        printf("display: failed to map fb to dart-dcp\n");
        (void)dart_unmap_checked(dcp->dart_disp, iova, size);
        return DART_PTR_ERR;
    }

    return iova;
}

_Static_assert(sizeof(((display_config_t *)0)->dcp) == DISPLAY_ROUTE_PATH &&
                   sizeof(((display_config_t *)0)->dcp_alias) == DISPLAY_ROUTE_ALIAS,
               "display_route fields must fit display_config_t");

/*
 * The HDMI port's engine as the ADT routes it (display_route_hdmi()), worked out once per stage:
 * it depends on the ADT alone, so every lookup gives the same engine.
 */
static const display_config_t *display_hdmi_route_config(void)
{
    static display_config_t route_config;
    static int state; /* 0: not looked up yet, 1: found, -1: none */

    if (!state) {
        struct display_route route;

        state = -1;
        if (display_route_hdmi(&route) == DISPLAY_ROUTE_FOUND) {
            memcpy(route_config.dcp, route.dcp, sizeof(route.dcp));
            memcpy(route_config.dcp_dart, route.dcp_dart, sizeof(route.dcp_dart));
            memcpy(route_config.disp_dart, route.disp_dart, sizeof(route.disp_dart));
            memcpy(route_config.dptx_phy, route.dptx_phy, sizeof(route.dptx_phy));
            memcpy(route_config.dp2hdmi_gpio, route.dp2hdmi_gpio, sizeof(route.dp2hdmi_gpio));
            memcpy(route_config.pmgr_dev, route.pmgr_dev, sizeof(route.pmgr_dev));
            memcpy(route_config.dcp_alias, route.dcp_alias, sizeof(route.dcp_alias));
            route_config.dcp_index = route.source;
            /* The dptx-port service's two ports, as every external-engine config opens it */
            route_config.num_dptxports = 2;
            route_config.die = route.die;
            state = 1;
        }
    }
    return state > 0 ? &route_config : NULL;
}

const display_config_t *display_get_config(void)
{
    const display_config_t *conf = NULL;

    if (adt_is_compatible(adt, 0, "J473AP"))
        conf = &display_config_m2;
    else if (adt_is_compatible(adt, 0, "J474sAP") || adt_is_compatible(adt, 0, "J475cAP"))
        conf = &display_config_m2_pro_max;
    else if (adt_is_compatible(adt, 0, "J180dAP") || adt_is_compatible(adt, 0, "J475dAP"))
        conf = &display_config_m2_ultra;
    else if (chip_id == T8152)
        conf = t8152_config;
    else if (chip_id == T8103)
        conf = t8103_config;
    else if (!(conf = display_hdmi_route_config()))
        conf = &display_config_m1;

    has_dcp = adt_path_offset(adt, conf->dcp) > 0;
    if (!has_dcp) {
        return NULL;
    }

    return conf;
}

/* display_scanout_dcp() */
static const char *display_scanout;

/* The DCP a modeset just completed on scanned the framebuffer out */
static void display_note_scanout(void)
{
    const display_config_t *conf = display_get_config();
    display_scanout = conf ? conf->dcp : NULL;
}

const char *display_scanout_dcp(void)
{
    if (display_scanout)
        return display_scanout;

    const char *alias = NULL;
    if (display_inherited_live_rtkit_state(&alias) && alias) {
        const display_config_t *conf = display_get_config();
        if (conf && !strcmp(alias, conf->dcp_alias))
            return conf->dcp;
    }
    return NULL;
}

/*
 * Whether this stage or an earlier one may have mapped into the inherited tables
 * of a locked display DART (dart_init_adt_display()). T8140 and T8132 never get
 * that far: display_init() returns before any DCP or DART work on them, in every
 * stage, and kboot keeps their retained heap separately.
 */
bool display_dart_tables_inherited(void)
{
    if (chip_id == T8140 || chip_id == T8132)
        return false;

    const display_config_t *conf = display_get_config();
    return conf && (dart_adt_locked(conf->dcp_dart, 0) || dart_adt_locked(conf->disp_dart, 0));
}

/*
 * On T6030 the internal DCP is left exactly as iBoot started it (see kboot_display_handoff.c). The
 * modeset below is untested there, and its fallback config names a power domain T6030 does not
 * have, so it must never run (display= variable, non-retina heuristic, proxy).
 */
static bool display_t6030_hands_off(const char *what)
{
    if (chip_id != T6030)
        return false;
    printf("display: T6030: %s skipped, keeping the display iBoot set up\n", what);
    return true;
}

/* Stop a DCP that did not come up, and record its state. */
static void display_stop_failed_dcp(void)
{
    bool stopped = !dcp_shutdown(dcp, false);
    int *state = display_active_state();

    if (state)
        *state = !stopped;
}

bool display_inherited_live_heap(u64 *start)
{
    int chosen = adt_path_offset(adt, "/chosen");
    u64 base;
    if (chosen < 0 || ADT_GETPROP(adt, chosen, DISPLAY_LIVE_ADT_PROP, &base) != sizeof(base))
        return false;
    if (start)
        *start = base;
    return true;
}

int display_start_dcp(void)
{
    if (iboot)
        return 0;

    if (dcp_left_running() || (display_inherited_live_heap(NULL) && !display_mirroring_vram)) {
        printf("display: a DCP is still running; not starting it again\n");
        return -1;
    }

    if (display_t6030_hands_off("DCP start"))
        return 0;

#ifdef NO_DISPLAY
    printf("display: NO_DISPLAY!\n");
    return 0;
#endif

    const display_config_t *disp_cfg = display_get_config();

    if (!has_dcp) {
        printf("display: device has no DCP. Display will not be initialised.\n");
        return -1;
    }

    display_is_dptx = !!disp_cfg->dptx_phy[0];
    display_external_lit = false;

    int *state = display_active_state();

    display_afk_restart(disp_cfg->dcp);
    dcp = dcp_init(disp_cfg);
    if (!dcp) {
        /* dcp_init() leaves a DCP it booted quiesced, or running if that failed. */
        if (state) {
            if (dcp_left_running())
                *state = 1;
            else if (dcp_init_left_quiesced())
                *state = 0;
        }
        printf("display: failed to initialize DCP\n");
        return -1;
    }
    if (state)
        *state = 1;

    // determine frame buffer PA and size from "/vram"
    u64 pa, size;
    if (display_fb_override_size) {
        pa = cur_boot_args.video.base;
        size = fb_size = display_fb_override_size;
    } else if (display_get_vram(&pa, &size)) {
        // use a safe fb_size
        fb_size = cur_boot_args.video.stride * cur_boot_args.video.height *
                  ((cur_boot_args.video.depth + 7) / 8);
    } else {
        fb_size = size;
    }

    // Find the framebuffer DVA
    fb_dva_allocated = false;
    fb_dva = dart_search(dcp->dart_disp, (void *)cur_boot_args.video.base);
    // framebuffer is not mapped on the M1 Ultra Mac Studio
    if (DART_IS_ERR(fb_dva) || !fb_dva) {
        uintptr_t target_iova = 0;
        if (display_mirroring_vram) {
            /* Match dart-disp0's existing /vram IOVA so Linux's shared &display
             * iommu-addresses reservation covers both disp0 and dispext0 DARTs. */
            dart_dev_t *dart_disp0 = dart_init_adt("/arm-io/dart-disp0", 0, 0, true);
            if (dart_disp0) {
                u64 disp0_iova = dart_search(dart_disp0, (void *)cur_boot_args.video.base);
                if (!DART_IS_ERR(disp0_iova) && disp0_iova)
                    target_iova = disp0_iova;
                dart_shutdown(dart_disp0);
            }
        }
        fb_dva = display_map_fb(target_iova, pa, size);
        if (DART_IS_ERR(fb_dva) && target_iova)
            fb_dva = display_map_fb(0, pa, size);
    }
    if (DART_IS_ERR(fb_dva)) {
        printf("display: failed to find display DVA\n");
        fb_dva = 0;
        display_stop_failed_dcp();
        return -1;
    }

    iboot = dcp_ib_init(dcp);
    if (!iboot) {
        printf("display: failed to initialize DCP iBoot interface\n");
        display_stop_failed_dcp();
        return -1;
    }

    return 0;
}

struct display_options {
    bool retina;
};

int display_parse_mode(const char *config, dcp_timing_mode_t *mode, struct display_options *opts)
{
    memset(mode, 0, sizeof(*mode));
    display_mode_max = config && !strcmp(config, "max");

    if (!config || !strcmp(config, "auto") || display_mode_max)
        return 0;

    const char *s_w = config;
    const char *s_h = strchr(config, 'x');
    const char *s_fps = strchr(config, '@');

    if (s_w && s_h) {
        mode->width = atol(s_w);
        mode->height = atol(s_h + 1);
        mode->valid = mode->width && mode->height;
    }

    if (s_fps) {
        const char *p = s_fps + 1;
        u32 hz = 0;
        while (*p >= '0' && *p <= '9') {
            hz = hz * 10 + (*p++ - '0');
            if (hz > 0xffff) {
                mode->valid = false;
                return 0;
            }
        }

        /* Convert decimal digits from right to left in 16.16. Each step prepends
         * one digit to a fraction below one, regardless of the input precision. */
        u32 fraction = 0;
        if (*p == '.') {
            const char *start = ++p;
            while (*p >= '0' && *p <= '9')
                p++;
            while (p > start)
                fraction = (((*--p - '0') << 16) + fraction) / 10;
        }
        mode->fps = (hz << 16) + fraction;
    }

    const char *option = config;
    while (option && opts) {
        if (!strncmp(option + 1, "retina", 6))
            opts->retina = true;
        option = strchr(option + 1, ',');
    }

    printf("display: want mode: valid=%d %dx%d %d.%02d Hz\n", mode->valid, mode->width,
           mode->height, mode->fps >> 16, ((mode->fps & 0xffff) * 100 + 0x7fff) >> 16);

    return mode->valid;
}

static int display_swap(u64 iova, u32 stride, u32 width, u32 height)
{
    int ret;

    dcp_layer_t layer = {
        .planes = {{
            .addr = iova,
            .stride = stride,
            .addr_format = ADDR_PLANAR,
        }},
        .plane_cnt = 1,
        .width = width,
        .height = height,
        .surface_fmt = chip_id == T8152 ? FMT_BGRA : FMT_w30r,
        .colorspace = 2,
        .eotf = EOTF_GAMMA_SDR,
        .transform = XFRM_NONE,
    };

    if ((ret = dcp_ib_set_surface(iboot, &layer)) < 0) {
        printf("display: failed to set surface\n");
        return -1;
    }

    return 0;
}

static int display_service_dcp(u32 usec)
{
    u64 deadline = timeout_calculate(usec);
    do {
        if (dcp_work(dcp) < 0)
            return -1;
    } while (get_ticks() < deadline);
    return 0;
}

/* Service the firmware until it reports a sink with modes: false if there is none after 8 s. */
static bool display_wait_sink(void)
{
    int timing_cnt = 0, color_cnt = 0;
    u64 start = get_ticks(), deadline = timeout_calculate(8000000);

    do {
        /* Not more often: a query's round trip interrupts the link training. */
        if (display_service_dcp(100000) < 0)
            return false;
        if (dcp_ib_get_hpd(iboot, &timing_cnt, &color_cnt) == 1 && timing_cnt && color_cnt) {
            printf("display: sink after %ld ms\n", ticks_to_msecs(get_ticks() - start));
            return true;
        }
    } while (get_ticks() < deadline);
    return false;
}

int display_configure(const char *config)
{
    dcp_timing_mode_t want;
    struct display_options opts = {0};

#ifdef NO_DISPLAY
    printf("display: skip configuration (NO_DISPLAY)\n");
    return 0;
#endif

    if (display_t6030_hands_off("DCP modeset"))
        return 0;

    display_parse_mode(config, &want, &opts);

    u64 start_time = get_ticks();

    int ret = display_start_dcp();
    if (ret < 0)
        return ret;

    // connect dptx if necessary
    if (display_is_dptx) {
        ret = dcp_connect_dptx(dcp);
        if (ret < 0)
            return ret;
        if (dcp_dptx_needs_ap_hpd(dcp)) {
            /* The sink drives HPD. When the pin says nothing is attached (it reads low although
             * the connector's 5 V was on before this stage), the firmware will not find a
             * display however long it is asked, so tell it the truth and skip the status wait.
             * A pin that cannot tell yet keeps the old report (HPD asserted) and the wait. */
            int level = dcp_hdmi_hpd_level(dcp, !display_second);

            if (dcp_dptx_hpd(dcp->dptx_ep, 0, level != 0))
                printf("display: telling the dptx-port about HPD failed\n");
            if (level == 0) {
                printf("display: HPD not asserted, no display attached\n");
                return 0;
            }
        }
    }

    if (!display_is_external) {
        // Sequoia bug workaround: Force power cycle
        if (display_needs_power_cycle) {
            if ((ret = dcp_ib_set_power(iboot, false)) < 0)
                printf("display: failed to set power off (continuing anyway)\n");
            mdelay(100);
        }
        // Sonoma bug workaround: Power on internal panel early
        if ((ret = dcp_ib_set_power(iboot, true)) < 0)
            printf("display: failed to set power on (continuing anyway)\n");
    }

    // Detect if display is connected
    int timing_cnt, color_cnt;
    int hpd = 0, retries = 0;

    /* Keep processing firmware requests between queries in ESP Stage 2. Link training can
     * require the AP to service DPTX callbacks before the firmware reports a mode.
     * Stage 1 keeps the existing mdelay() wait unchanged.
     */
#ifdef ESP_STAGE2
    u64 status_start = get_ticks();
#endif
    while (retries++ < (DISPLAY_STATUS_RETRIES(display_is_dptx))) {
        dcp_work(dcp);
        hpd = dcp_ib_get_hpd(iboot, &timing_cnt, &color_cnt);
        /* Only the latest status query decides; the power requests above are
         * best effort and an earlier failed query may be followed by a good one. */
        ret = hpd < 0 ? hpd : 0;
        if (hpd > 0 && timing_cnt && color_cnt)
            break;
#ifdef ESP_STAGE2
        if (retries < DISPLAY_STATUS_RETRIES(display_is_dptx) &&
            display_service_dcp(DISPLAY_STATUS_DELAY * 1000) < 0) {
            printf("display: failed to service DCP during status wait\n");
            return 0;
        }
        /* The M6's HDMI converter needs the firmware's help while it trains an FRL link
         * (HDMI 2.1), and its requests do not show on the HPD line. Without them every training
         * fails, and the modes come only after 6 s, for TMDS. */
        if (chip_id == T8152 && display_is_dptx && dcp->dp2hdmi &&
            !(retries % (100 / DISPLAY_STATUS_DELAY)))
            dcp_dptx_sink_irq(dcp->dptx_ep, 0);
#else
        if (retries < DISPLAY_STATUS_RETRIES(display_is_dptx))
            mdelay(DISPLAY_STATUS_DELAY);
#endif
    }
#ifdef ESP_STAGE2
    printf("display: waited %ld ms for display status\n",
           ticks_to_msecs(get_ticks() - status_start));
#else
    printf("display: waited %d ms for display status\n", (retries - 1) * DISPLAY_STATUS_DELAY);
#endif
    if (ret < 0) {
        printf("display: failed to get display status\n");
        return 0;
    }

    printf("display: connected:%d timing_cnt:%d color_cnt:%d\n", hpd, timing_cnt, color_cnt);

    if (!hpd || !timing_cnt || !color_cnt)
        return 0;

    // Power on
    if ((ret = dcp_ib_set_power(iboot, true)) < 0) {
        printf("display: failed to set power\n");
        return ret;
    }
    if (display_is_external)
        display_external_lit = true;

    // Sonoma bug workaround
    mdelay(100);

    // Find best modes
    dcp_timing_mode_t *tmodes, tbest;
    if ((ret = dcp_ib_get_timing_modes(iboot, &tmodes)) < 0) {
        printf("display: failed to get timing modes\n");
        return -1;
    }
    assert(ret == timing_cnt);
    display_choose_timing_mode(tmodes, timing_cnt, &tbest, &want);

    dcp_color_mode_t *cmodes, cbest;
    if ((ret = dcp_ib_get_color_modes(iboot, &cmodes)) < 0) {
        printf("display: failed to get color modes\n");
        return -1;
    }
    assert(ret == color_cnt);
    display_choose_color_mode(cmodes, color_cnt, &cbest);

    // Set mode
    if ((ret = dcp_ib_set_mode(iboot, &tbest, &cbest)) < 0) {
        printf("display: failed to set mode. trying again...\n");
        mdelay(500);
        if ((ret = dcp_ib_set_mode(iboot, &tbest, &cbest)) < 0) {
            printf("display: failed to set mode twice.\n");
            return ret;
        }
    }

    u64 fb_pa = cur_boot_args.video.base;
    u64 tmp_dva = 0;
    bool swapped = false;

    size_t size =
        ALIGN_UP(tbest.width * tbest.height * ((cbest.bpp + 7) / 8) + 24 * SZ_16K, SZ_16K);

    if (fb_size < size) {
        if (display_mirroring_vram) {
            printf("display: mirrored framebuffer is too small for new mode\n");
            return -1;
        }
        printf("display: current framebuffer is too small for new mode\n");

        /* rtkit uses 0x10000000 as DVA offset, FB starts in the first page */
        if ((s64)size > 7 * SZ_32M) {
            printf("display: not enough reserved L2 DVA space for fb size 0x%zx\n", size);
            return -1;
        }

        fb_pa = top_of_memory_alloc(size);
        memset((void *)fb_pa, 0, size);

        tmp_dva = iova_alloc(dcp->iovad_dcp, size);
        if (!tmp_dva) {
            printf("display: failed to allocate temporary framebuffer IOVA\n");
            return -1;
        }

        tmp_dva = display_map_fb(tmp_dva, fb_pa, size);
        if (DART_IS_ERR(tmp_dva)) {
            printf("display: failed to map new fb\n");
            return -1;
        }

        // Swap!
        u32 stride = tbest.width * 4;
        ret = display_swap(tmp_dva, stride, tbest.width, tbest.height);
        if (ret < 0)
            return ret;

        /* wait for swap durations + 1ms */
        u32 delay = (((1000 << 16) + tbest.fps - 1) / tbest.fps) + 1;
        mdelay(delay);
        if (!display_unmap_fb(fb_dva, fb_size)) {
            printf("display: old framebuffer mapping could not be removed\n");
            return -1;
        }

        if (fb_dva_allocated || !display_fb_has_room(fb_dva, fb_size, size)) {
            /* The larger framebuffer does not fit at the old DVA. On a J873g
             * there are 19936 KiB, and 3840x2160 needs 32400. The DCP already
             * scans out from tmp_dva, so that becomes the framebuffer DVA. It
             * is no longer temporary: the cleanup below must not unmap or free
             * it. A DVA from iova_alloc() does not grow past its allocation. */
            printf("display: no room for the framebuffer at %lx, staying at %lx\n", fb_dva,
                   tmp_dva);
            if (fb_dva_allocated)
                iova_free(dcp->iovad_dcp, fb_dva, fb_size);
            fb_dva = tmp_dva;
            fb_dva_allocated = true;
            tmp_dva = 0;
            swapped = true;
        } else {
            fb_dva = display_map_fb(fb_dva, fb_pa, size);
            if (DART_IS_ERR(fb_dva)) {
                printf("display: failed to map new fb\n");
                fb_dva = 0;
                return -1;
            }
        }

        fb_size = size;
        mmu_map_framebuffer(fb_pa, fb_size);

        /* update ADT with the physical address of the new framebuffer */
        u64 fb_reg[2] = {fb_pa, size};
        int node = adt_path_offset(adt, "vram");
        if (node >= 0) {
            // TODO: adt_set_reg(adt, node, "vram", fb_pa, size);?
            ret = adt_setprop(adt, node, "reg", &fb_reg, sizeof(fb_reg));
            if (ret < 0)
                printf("display: failed to update '/vram'\n");
        }
        node = adt_path_offset(adt, "/chosen/carveout-memory-map");
        if (node >= 0) {
            // TODO: adt_set_reg(adt, node, "vram", fb_pa, size);?
            ret = adt_setprop(adt, node, "region-id-14", &fb_reg, sizeof(fb_reg));
            if (ret < 0)
                printf("display: failed to update '/chosen/carveout-memory-map/region-id-14'\n");
        }
    }

    // Swap!
    u32 stride = display_mirroring_vram ? cur_boot_args.video.stride : tbest.width * 4;
    if (display_mirroring_vram &&
        (tbest.width != cur_boot_args.video.width || tbest.height != cur_boot_args.video.height)) {
        printf("display: USB-C mode %dx%d does not match active framebuffer %ldx%ld\n", tbest.width,
               tbest.height, cur_boot_args.video.width, cur_boot_args.video.height);
        return -1;
    }
    /* A reused framebuffer still holds the previous console at another
     * stride (the stage before left 640x1136 text there). */
    if (chip_id == T8152 && !swapped)
        memset((void *)fb_pa, 0, (size_t)stride * tbest.height);
    if (!swapped) {
        ret = display_swap(fb_dva, stride, tbest.width, tbest.height);
        if (ret < 0)
            return ret;

        printf("display: swapped! (swap_id=%d)\n", ret);

        // Wait until the swap completes before powering down DCP
        // 50ms is too low, 100 works, 150 for good measure
        mdelay(150);
    }

    bool reinit = false;
    if (!display_mirroring_vram &&
        (fb_pa != cur_boot_args.video.base || cur_boot_args.video.stride != stride ||
         cur_boot_args.video.width != tbest.width || cur_boot_args.video.height != tbest.height ||
         (cur_boot_args.video.depth & FB_DEPTH_MASK) != (chip_id == T8152 ? 32 : 30))) {
        cur_boot_args.video.base = fb_pa;
        cur_boot_args.video.stride = stride;
        cur_boot_args.video.width = tbest.width;
        cur_boot_args.video.height = tbest.height;
        cur_boot_args.video.depth =
            (chip_id == T8152 ? 32 : 30) | (opts.retina ? FB_DEPTH_FLAG_RETINA : 0);
        reinit = true;
    }

    if (!display_is_external && !(cur_boot_args.video.depth & FB_DEPTH_FLAG_RETINA)) {
        cur_boot_args.video.depth |= FB_DEPTH_FLAG_RETINA;
        reinit = true;
    }

    if (reinit)
        fb_reinit();

    /* Update for python / subsequent stages */
    memcpy((void *)boot_args_addr, &cur_boot_args, sizeof(cur_boot_args));

    /* The temporary IOVA aliases the live framebuffer. Free it only once both
     * DARTs confirmed the unmap; otherwise keep it reserved. */
    if (tmp_dva) {
        if (display_unmap_fb(tmp_dva, size))
            iova_free(dcp->iovad_dcp, tmp_dva, size);
        else
            printf("display: keeping the temporary framebuffer IOVA mapped\n");
    }

    u64 msecs = ticks_to_msecs(get_ticks() - start_time);
    printf("display: Modeset took %ld ms\n", msecs);

    /* Published only now: the swap, the boot-args update and the temporary mapping are done */
    display_note_scanout();
    return 1;
}

static int display_init_t8152_hdmi(const display_config_t *cfg)
{
    printf("display: trying HDMI (dptx-phy via %s)\n", cfg->dcp);
    t8152_config = cfg;

    /* The sink's largest mode, as with a USB-C monitor. The default prefers modes up to 1920x1200,
     * and of its own a 4K TV may list only 640x480 there. */
    int ret = display_configure("max");
    if (ret < 0 && dcp)
        ret = display_configure(NULL);

    if (ret <= 0) {
        printf("display: HDMI initialization failed\n");
        if (dcp && display_shutdown(DCP_QUIESCED) < 0)
            return -1;
        dcp = NULL;
        iboot = NULL;
        t8152_config = &display_config_m1;
        return ret < 0 ? ret : 0;
    }

    return 1;
}

static void display_swap_state(void)
{
#define SWAP(a, b)                                                                                 \
    do {                                                                                           \
        __typeof__(a) t = a;                                                                       \
        a = b;                                                                                     \
        b = t;                                                                                     \
    } while (0)
    SWAP(dcp, display_other.dcp);
    SWAP(iboot, display_other.iboot);
    SWAP(fb_dva, display_other.fb_dva);
    SWAP(fb_size, display_other.fb_size);
    SWAP(fb_dva_allocated, display_other.fb_dva_allocated);
    SWAP(display_is_dptx, display_other.is_dptx);
    SWAP(t8152_config, display_other.cfg);
    SWAP(cur_boot_args.video, display_other.video);
#undef SWAP
}

/*
 * Whether display_shutdown() hands the display controllers on live, sessions and scanout
 * intact, at both the Stage 1 and the Linux boundary: Linux owns the live J700/J713
 * controllers. On T8152 that holds for every mode but DCP_HANDOFF, which the stage that
 * started a session runs at both boundaries (display_handoff_t8152()), so its endpoints are
 * stopped by then and nothing is reported or passed on. Elsewhere display_shutdown() stops the
 * endpoints before the next stage runs.
 */
static bool display_hands_on_live(void)
{
    return chip_id == T8140 || chip_id == T8132 || chip_id == T8152;
}

/*
 * The AFK endpoints aura (this stage or an earlier one) started and left running on the
 * controller at @adt_path, as bits from endpoint 0x20, 0 if none. An earlier stage's count
 * only where this stage adopted its display and started nothing of its own there. An INIT
 * on a live endpoint asserts in the firmware, so the next owner must stop these first.
 */
u32 display_live_endpoints(const char *adt_path)
{
    u32 mask = 0;

    if (dcp && t8152_config && !strcmp(t8152_config->dcp, adt_path))
        mask |= afk_epic_live_endpoints(dcp->afk);
    if (display_other.dcp && display_other.cfg && !strcmp(display_other.cfg->dcp, adt_path))
        mask |= afk_epic_live_endpoints(display_other.dcp->afk);
    for (size_t i = 0; i < ARRAY_SIZE(display_afk_paths); i++)
        if (display_afk_adopted && !display_afk_restarted[i] &&
            !strcmp(display_afk_paths[i], adt_path))
            mask |= display_afk_inherited[i];

    return mask;
}

/* dcp.afk-live=XXXX,XXXX from an earlier stage: its live endpoints on /arm-io/dcp, dcpext0. */
bool display_set_afk_live(const char *val)
{
    u32 masks[2] = {0, 0};

    for (size_t i = 0; i < ARRAY_SIZE(masks); i++, val++) {
        for (int d = 0; d < 4; d++, val++) {
            char c = *val | 0x20;
            if (!((c >= '0' && c <= '9') || (c >= 'a' && c <= 'f')))
                return false;
            masks[i] = masks[i] << 4 | (c <= '9' ? c - '0' : c - 'a' + 10);
        }
        if (*val != (i ? '\0' : ','))
            return false;
    }
    memcpy(display_afk_inherited, masks, sizeof(masks));
    return true;
}

/*
 * The variable that passes the live endpoints on to the next aura stage, or NULL if none: only
 * where display_shutdown() keeps the sessions running. On T8152 chainload_load() runs
 * display_shutdown(DCP_HANDOFF) first, so it carries only an endpoint that did not stop.
 */
char *display_afk_var(void)
{
    u32 live[2];

    for (size_t i = 0; i < ARRAY_SIZE(live); i++)
        live[i] = display_live_endpoints(display_afk_paths[i]);
    if (!display_hands_on_live() || !(live[0] | live[1]))
        return NULL;
    snprintf(display_afk_line, sizeof(display_afk_line), "dcp.afk-live=%04x,%04x", live[0],
             live[1]);
    return display_afk_line;
}

/* Second display (HDMI on DCPEXT0 alongside USB-C on DCP) applies to external-display
 * T8152 systems whose ADT exposes the DCPEXT0 + DP-to-HDMI converter route. */
static bool display_t8152_has_second_route(void)
{
    const display_config_t *cfg = &display_config_j873_hdmi_ext;
    if (chip_id != T8152 || !adt)
        return false;
    int disp = adt_path_offset(adt, "/arm-io/disp0");
    int phy = adt_path_offset(adt, cfg->dptx_phy);
    return disp >= 0 && adt_getprop(adt, disp, "external", NULL) &&
           adt_path_offset(adt, cfg->dcp) >= 0 && adt_path_offset(adt, cfg->dcp_dart) >= 0 &&
           adt_path_offset(adt, cfg->disp_dart) >= 0 &&
           adt_path_offset(adt, cfg->dp2hdmi_gpio) >= 0 && phy >= 0 &&
           adt_is_compatible(adt, phy, "dptx-phy,t8152");
}

/* Configure the second display: bring it up on first use with its own
 * framebuffer, or modeset it later (the loader calls this by symbol). */
int display_configure_second(const char *config)
{
    if (!display_t8152_has_second_route()) {
        printf("display: no second display on this machine\n");
        return -1;
    }

    bool first = !display_other.dcp;

    if (first) {
        /* Its own framebuffer, mapped when the DCP starts, as /vram is for
         * the first display; sized so that any mode up to 3840x2160 fits.
         * Switching DCPEXT0 to a reallocated framebuffer later leaves it
         * scanning out nothing. A retry after a failed bring-up reuses it. */
        u64 size = ALIGN_UP(3840 * 2160 * 4 + 24 * SZ_16K, SZ_16K);
        if (!display_other.video.base) {
            u64 pa = top_of_memory_alloc(size);
            memset((void *)pa, 0, size);
            /* Clean the zeros out of the caches, as display_configure() does: fb_init() leaves
             * that out in a stage 2 vectored in place. */
            mmu_map_framebuffer(pa, size);
            display_other.video = (struct boot_video){
                .base = pa, .stride = 3840 * 4, .width = 3840, .height = 2160, .depth = 32};
        }
        display_other.cfg = &display_config_j873_hdmi_ext;
        display_fb_override_size = size;
    }
    display_swap_state();
    display_second = true;
    int ret = display_configure(config);
    display_second = false;
    display_fb_override_size = 0;
    if (ret > 0) {
        display_second_video = cur_boot_args.video;
    } else if (first) {
        /* Drop everything the failed bring-up set up; the first display's
         * state is swapped back below untouched. */
        if (dcp)
            display_shutdown(DCP_QUIESCED);
        dcp = NULL;
        iboot = NULL;
        fb_dva = fb_size = 0;
        fb_dva_allocated = false;
    }
    display_swap_state();

    /* display_configure moved the console and boot args to the second
     * framebuffer; put both back on the first display. */
    memcpy((void *)boot_args_addr, &cur_boot_args, sizeof(cur_boot_args));
    fb_reinit();
    return ret;
}

#ifdef STAGE1
/* No next stage started, so this one has to show why (display_init_last_stage()). */
static bool display_last_stage;
#endif

static int display_init_t8152(void)
{
    /* A real firmware framebuffer already has a working transport. Adopt it
     * unchanged, whether it came from HDMI, USB-C or another firmware route. */
    if (cur_boot_args.video.base && cur_boot_args.video.width && cur_boot_args.video.height &&
        !(cur_boot_args.video.width == 640 && cur_boot_args.video.height == 1136)) {
        printf("display: Using firmware framebuffer (%ldx%ld)\n", cur_boot_args.video.width,
               cur_boot_args.video.height);
        display_afk_adopted = true;
        return 0;
    }

#ifdef NO_DISPLAY
    return 0;
#endif

#ifdef STAGE1
    /* The ESP stage brings the displays up. Of those lit here it could adopt only the first, so a
     * second one would get no boot menu, and it would not know that DCPEXT0 runs. */
    if (!display_last_stage) {
        printf("display: left to the next stage\n");
        return 0;
    }
#endif

    /* Probe J873g's rear USB-C ports (ATC3, ATC1, ATC0) before any PHY writes.
     * USB4/Thunderbolt docks stay untouched. */
    const char *usbc_port = atc_phy_find_port();
    dptx_phy_t *phy = usbc_port ? dptx_phy_init(usbc_port, 0) : NULL;
    if (!phy) {
        printf("display: No supported USB-C display connected\n");
        return display_init_t8152_hdmi(&display_config_j873_hdmi);
    }

    if (display_start_dcp() < 0) {
        dptx_phy_shutdown(phy);
        return -1;
    }

    /* Keep the native route owned by DCP for modesets and later shutdown.
     * Do not use the older HDMI power/reset path on this PMGR2 platform. */
    dcp->phy = phy;
    dcp->dpav_ep = dcp_dpav_init(dcp);
    if (!dcp->dpav_ep)
        goto fail;
    dcp->dptx_ep = dcp_dptx_init(dcp, 2);
    if (!dcp->dptx_ep)
        goto fail;
    if (dcp_connect_dptx(dcp) || dcp_dptx_hpd(dcp->dptx_ep, 0, true))
        goto fail;

    /* Service firmware continuously while the USB-C DP route trains. Idle delays
     * interrupt this exchange. */
    if (!display_wait_sink() || dcp_ib_set_power(iboot, true) < 0 || !display_wait_sink())
        goto fail;

    /* One display is enough for the boot menu: the OS lights HDMI beside it. A TV in standby
     * would keep this one waiting for 6.5 s. display2= still asks for both. */
    if (display_configure("max") > 0 || display_configure("1280x720@60") > 0)
        return 1;

fail:
    printf("display: USB-C initialization failed, trying HDMI\n");
    if (dcp->dptx_ep)
        dcp_dptx_disconnect(dcp->dptx_ep, 0);
    /* Stop the failed USB-C route on /arm-io/dcp before releasing the PHY and
     * falling back to built-in HDMI on /arm-io/dcpext0. If any endpoint stays
     * live, retain dcp and phy so display_live_endpoints() still reports it. */
    if (display_shutdown(DCP_QUIESCED) < 0)
        return -1;
    dcp->phy = NULL;
    dptx_phy_shutdown(phy);
    dcp = NULL;
    return display_init_t8152_hdmi(&display_config_j873_hdmi_ext);
}

/*
 * iBoot records the internal panel it found in the ADT: the panel's pixel pitch in the display
 * node's dot-pitch and the panel's serial number in /product raw-panel-serial-number. A Mac with
 * its panel disconnected has a zero dot-pitch and no panel serial, and its DCP never reports a
 * connected display, so waiting for one only costs the whole status timeout (2 s). Both must say
 * so; a missing or unexpected dot-pitch, or no /product node, counts as a panel.
 */
static bool display_internal_panel_absent(int node, int product)
{
    u32 len = 0;
    const u32 *dot_pitch = adt_getprop(adt, node, "dot-pitch", &len);

    if (!dot_pitch || len != sizeof(*dot_pitch) || *dot_pitch || product < 0)
        return false;
    return !adt_getprop(adt, product, "raw-panel-serial-number", NULL);
}

static int display_init_t8103_dp(bool mirror_existing)
{
    int port = atc_t8103_find_dp_port();
    if (port < 0)
        return 0;

    printf("display: %s, trying USB-C DP Alt Mode on port %d\n",
           mirror_existing ? "HDMI active" : "no HDMI display", port);
    if (!mirror_existing && dcp) {
        display_shutdown(DCP_SLEEP_IF_EXTERNAL);
        dcp = NULL;
        iboot = NULL;
    }

    char mode_buf[32];
    const char *mode_cfg = "max";
    if (mirror_existing && cur_boot_args.video.width && cur_boot_args.video.height) {
        snprintf(mode_buf, sizeof(mode_buf), "%lux%lu", cur_boot_args.video.width,
                 cur_boot_args.video.height);
        mode_cfg = mode_buf;
    }

    display_mirroring_vram = mirror_existing;
    t8103_config = &display_config_t8103_dcpext[port];
    int ret = display_configure(mode_cfg);
    display_mirroring_vram = false;
    if (ret <= 0) {
        printf("display: USB-C DP Alt Mode initialization failed (%d)\n", ret);
        if (dcp)
            display_shutdown(DCP_QUIESCED);
        dcp = NULL;
        iboot = NULL;
        if (!dcp_handed_on_live())
            t8103_config = &display_config_m1;
        return ret;
    }

    return ret;
}

int display_init(void)
{
#ifdef SPTM_VIRT
    u64 carveout_base, carveout_limit;

    /*
     * Under the virtualized SPTM the guest's XNU owns the display, from the state iBoot left it
     * in. A session started here would hand the DCP on running, its DART mapping buffers from
     * aura's heap, which lies in the carve-out SPTM is told it must not manage.
     */
    if (sptm_virt_heap_window(&carveout_base, &carveout_limit)) {
        printf("display: SPTM-virt guest owns the display, leaving it as iBoot left it\n");
        return 0;
    }
#endif

    if (chip_id == T8152) {
        int disp = adt_path_offset(adt, "/arm-io/disp0");
        if (disp >= 0 && !adt_getprop(adt, disp, "external", NULL)) {
            display_is_external = false;
            printf("display: T8152 internal panel, keeping iBoot framebuffer\n");
            return 0;
        }
        display_is_external = true;
        return display_init_t8152();
    }

    const char *disp_path;
    if (adt_is_compatible(adt, 0, "J180dAP") || adt_is_compatible(adt, 0, "J475dAP"))
        disp_path = "/arm-io/dispext4";
    else
        disp_path = "/arm-io/disp0";

    bool has_notch = false;
    UNUSED(has_notch);

    int product = adt_path_offset(adt, "/product");
    if (product < 0) {
        printf("/product node not found!\n");
    } else {
        u32 val = 0;
        ADT_GETPROP(adt, product, "partially-occluded-display", &val);
        has_notch = !!val;
    }

    int node = adt_path_offset(adt, disp_path);
    if (node < 0) {
#ifdef ESP_STAGE2
        if (display_hdmi_route_config()) {
            display_is_external = true;
            printf("display: Display is external (no %s)\n", disp_path);
        } else {
            printf("%s node not found!\n", disp_path);
            return -1;
        }
#else
        printf("%s node not found!\n", disp_path);
        return -1;
#endif
    } else {
        display_is_external = adt_getprop(adt, node, "external", NULL);
        if (display_is_external)
            printf("display: Display is external\n");
        else
            printf("display: Display is internal\n");
    }

    if (display_inherited_live_heap(NULL)) {
        printf("display: preserving live display from the previous stage (%ldx%ld)\n",
               cur_boot_args.video.width, cur_boot_args.video.height);
        const char *inh_alias = NULL;
        if (chip_id == T8103 && display_is_external &&
            display_inherited_live_rtkit_state(&inh_alias) && inh_alias &&
            !strcmp(inh_alias, "dcp"))
            (void)display_init_t8103_dp(true);
        return 0;
    }

    /* The M4 Pro/Max display block (ADT disp0 "disp0,t604x") without a panel (disp0 external:
     * J575c, J773s): iBoot leaves the internal DCP running with no panel and a dummy framebuffer,
     * and aura's DCP code has no interface for this block's firmware; the T6041 display handoff
     * gives the external processors to the kernel as iBoot left them. Only ESP Stage 2 selects by
     * the display block; the shipped Stage 1 keeps its J575c-only selection, so its framebuffer
     * setup on other boards is unchanged. */
#ifdef ESP_STAGE2
    bool t604x_no_panel =
        node >= 0 && display_is_external && adt_is_compatible(adt, node, "disp0,t604x");
#else
    bool t604x_no_panel = chip_id == T6041 && adt_is_compatible(adt, 0, "J575cAP");
#endif

    if (chip_id == T8140 || chip_id == T8132 ||
        (chip_id == T6040 && board_id == 4 && adt_is_compatible(adt, 0, "J614sAP")) ||
        t604x_no_panel) {
        printf("display: preserving inherited display (%ldx%ld)\n", cur_boot_args.video.width,
               cur_boot_args.video.height);
        return 0;
    }

    if (!display_is_external && is_mac && display_internal_panel_absent(node, product)) {
        printf("display: no internal panel (dot-pitch 0, no panel serial), skipping display "
               "setup\n");
        return 0;
    }

    if ((cur_boot_args.video.width == 640 && cur_boot_args.video.height == 1136) &&
        chip_id != S5L8960X) {
        printf("display: Dummy framebuffer found, initializing display\n");
        int ret = display_configure(NULL);
        if (!ret && chip_id == T8103 && display_is_external)
            return display_init_t8103_dp(false);
        return ret;
    } else if (display_is_external && is_mac) {
        printf("display: External display found, reconfiguring\n");
        int ret = display_configure(NULL);
        if (!ret && chip_id == T8103)
            return display_init_t8103_dp(false);
        return ret;
    } else if ((!(cur_boot_args.video.depth & FB_DEPTH_FLAG_RETINA)) && is_mac) {
        printf("display: Internal display with non-retina flag, assuming Sonoma bug and "
               "reconfiguring\n");
        fb_clear_direct(); // Old aura stage1 ends up with an ugly logo situation, clear it.
        return display_configure(NULL);
#ifndef CHAINLOADING
    } else if (!has_notch && firmware_sfw_in_range(V15_0B1, FW_MAX) &&
               os_firmware.version < V15_0B1) {
        printf("display: Internal display on t8103 or t8112 with Sequoia SFW, power cycling\n");
        display_needs_power_cycle = true;
        return display_configure(NULL);
#endif
    } else {
        printf("display: Display is already initialized (%ldx%ld)\n", cur_boot_args.video.width,
               cur_boot_args.video.height);
        return 0;
    }
}

#ifdef STAGE1
/* T8152: the display bring-up that display_init() leaves to the next stage, when none started. */
int display_init_last_stage(void)
{
    display_last_stage = true;
    return display_init();
}
#endif

/*
 * Hand one T8152 display controller over with its AFK endpoints stopped and RTKit running, while
 * leaving the display pipe lit so U-Boot and GRUB keep showing the framebuffer. The next owner,
 * an aura stage or Linux, starts its own session on the running core; Linux powers the pipe off
 * before attaching its scanout DART (aurora-silicon/linux#6685). A session handed on with live
 * endpoints fails there: the firmware asks the new owner for a buffer it never mapped and crashes
 * before any endpoint can be stopped (aura#419). A stage that only adopted the display has
 * nothing to hand over here (iboot is NULL); the stage that started the session ran this at its
 * own boundary.
 */
static int display_handoff_one_t8152(const char *what)
{
    if (!iboot)
        return 0;
    /* Keep the display lit across U-Boot/GRUB while stopping the iBoot and AFK endpoints.
     * An endpoint that does not stop stays registered and is reported as live. */
    dcp_ib_shutdown(iboot);
    iboot = NULL;
    printf("display: stopping the %s DCP's endpoints, RTKit stays on\n", what);
    if (dcp_handoff(dcp) < 0) {
        printf("display: a %s DCP endpoint did not stop\n", what);
        return -1;
    }
    return 0;
}

static int display_handoff_t8152(void)
{
    int ret = display_handoff_one_t8152("first");

    if (display_other.dcp) {
        display_swap_state();
        if (display_handoff_one_t8152("second") < 0)
            ret = -1;
        display_swap_state();
    }
    return ret;
}

/*
 * Once a dptx-port that speaks AFKv2 has been connected (M2 Mac mini on 27.2 firmware), or an
 * external display on an AFKv2 iBoot interface has been powered on (M1 Mac mini J274 HDMI on 27.2
 * firmware), its DCP acknowledges no power request: neither AP QUIESCED or IDLE nor IOP SLEEP is
 * answered. It cannot be slept or quiesced, so it is handed on running, as the T8152 and T8132
 * displays are, with the display left lit: the next stage keeps showing the framebuffer and Linux
 * adopts the live RTKit session via apple,rtkit-handoff ("dcp-live-v1").
 *
 * Without an attached display (headless), a direct external AFKv2 DCP never powers on or modesets
 * and still sleeps cleanly, so it keeps the sleep path.
 */
static bool display_dcp_hands_on(void)
{
    if (!dcp)
        return false;
    if (display_is_dptx && dcp_dptx_is_afkv2(dcp->dptx_ep))
        return true;
    return display_is_external && display_external_lit && dcp_ib_is_afkv2(iboot);
}

bool display_needs_live_receiver(void)
{
    return dcp_handed_on_live() || display_inherited_live_heap(NULL) ||
           (iboot && display_dcp_hands_on() && !display_hands_on_live());
}

/* Stop the endpoints before callers lay out the next image or measure its reservations. */
int display_prepare_live_handoff(void)
{
    if (!iboot || !display_dcp_hands_on())
        return 0;

    return display_shutdown(DCP_SLEEP_IF_EXTERNAL);
}

/* Whether a DCP was handed on running; its buffers stay in this stage's heap. */
bool display_handed_on_live(void)
{
    return dcp_handed_on_live();
}

_Static_assert(sizeof(struct display_live_rtkit_record) == DISPLAY_LIVE_RTKIT_RECORD_SIZE,
               "live RTKit record size");
_Static_assert(offsetof(struct display_live_rtkit_record, rtkit) == 24 &&
                   offsetof(struct rtkit_live_state, buffers) == 40 &&
                   sizeof(struct rtkit_live_buffer) == 32 && RTKIT_LIVE_MAX_BUFFERS == 4,
               "live RTKit record layout");

/*
 * The record of the DCP this stage handed on running, for the next aura stage. Returns -1 if this
 * stage cannot describe the session (rtkit_get_live_state() found the IOP crashed or the endpoint
 * map incomplete): the caller then must not hand that DCP on to anyone.
 */
int display_live_rtkit_record(struct display_live_rtkit_record *rec)
{
    const struct rtkit_live_state *st = dcp_live_rtkit_state();
    const display_config_t *conf = st ? display_get_config() : NULL;

    memset(rec, 0, sizeof(*rec));
    if (!conf)
        return -1;
    rec->version = DISPLAY_LIVE_RTKIT_VERSION;
    rec->size = sizeof(*rec);
    memcpy(rec->alias, conf->dcp_alias, sizeof(rec->alias));
    rec->rtkit = *st;
    return 0;
}

/*
 * Check the record an earlier stage passed on: it must name this stage's DCP and hold a session
 * that is whole. Owned buffers are checked against the reserved range when they are reserved.
 */
static int display_parse_live_rtkit_record(const void *prop, u32 len,
                                           struct display_live_rtkit_record *rec)
{
    static const struct rtkit_live_buffer unused;
    const display_config_t *conf = display_get_config();

    if (!prop || len != sizeof(*rec) || !conf)
        return -1;
    memcpy(rec, prop, sizeof(*rec));
    bool alias_ok =
        !memcmp(rec->alias, conf->dcp_alias, sizeof(rec->alias)) ||
        (chip_id == T8103 &&
         ((!strcmp(rec->alias, "dcpext") && adt_path_offset(adt, "/arm-io/dcpext") > 0) ||
          (!strcmp(rec->alias, "dcp") && adt_path_offset(adt, "/arm-io/dcp") > 0)));
    if (rec->version != DISPLAY_LIVE_RTKIT_VERSION || rec->size != sizeof(*rec) ||
        rec->reserved[0] || rec->reserved[1] || rec->alias[sizeof(rec->alias) - 1] || !alias_ok ||
        rec->rtkit.n_buffers > RTKIT_LIVE_MAX_BUFFERS)
        return -1;
    for (u32 i = 0; i < RTKIT_LIVE_MAX_BUFFERS; i++) {
        const struct rtkit_live_buffer *b = &rec->rtkit.buffers[i];
        if (i >= rec->rtkit.n_buffers) {
            if (memcmp(b, &unused, sizeof(*b)))
                return -1;
        } else if ((b->flags & ~RTKIT_LIVE_BUFFER_OWNED) || b->iova > UINT64_MAX - b->size ||
                   b->phys > UINT64_MAX - b->size) {
            return -1;
        }
    }
    return 0;
}

/*
 * The RTKit session of the DCP handed on running, and that DCP's DT alias: this stage's own if it
 * handed the DCP on, else the one in the record of the stage that did. NULL if no DCP was handed
 * on running, or if one was and its session cannot be described: this stage could not read it,
 * or the earlier stage's record is missing, names another DCP or is not one this stage
 * understands.
 */
const struct rtkit_live_state *display_local_live_rtkit_state(const char **alias)
{
    static struct display_live_rtkit_record rec;

    if (!dcp_handed_on_live() || display_live_rtkit_record(&rec) < 0)
        return NULL;
    *alias = rec.alias;
    return &rec.rtkit;
}

const struct rtkit_live_state *display_inherited_live_rtkit_state(const char **alias)
{
    static struct display_live_rtkit_record rec;
    u32 len = 0;
    int chosen = adt_path_offset(adt, "/chosen");
    const void *prop =
        chosen < 0 ? NULL : adt_getprop(adt, chosen, DISPLAY_LIVE_RTKIT_ADT_PROP, &len);

    if (!display_inherited_live_heap(NULL) || display_parse_live_rtkit_record(prop, len, &rec) < 0)
        return NULL;
    *alias = rec.alias;
    return &rec.rtkit;
}

const struct rtkit_live_state *display_live_rtkit_state(const char **alias)
{
    if (dcp_handed_on_live())
        return display_local_live_rtkit_state(alias);
    return display_inherited_live_rtkit_state(alias);
}

int display_shutdown(dcp_shutdown_mode mode)
{
    if (chip_id == T8152 && mode == DCP_HANDOFF)
        return display_handoff_t8152();
    if (chip_id == T8152 && mode == DCP_QUIESCED)
        return display_handoff_one_t8152("failed");

    /* Linux owns the live J700/J713 controllers, and T8152's outside DCP_HANDOFF. Keep the
     * inherited ASC session and scanout intact at both the Stage 1 and Linux boundaries. */
    if (display_hands_on_live())
        return 0;

    /* We have no DCP, so just exit */
    if (!has_dcp)
        return 0;

    if (iboot) {
        bool hands_on = display_dcp_hands_on();
        /* An endpoint that does not stop stays registered, so dcp_shutdown()
         * retries it with the rest and reports the DCP as still running. */
        dcp_ib_shutdown(iboot);
        display_external_lit = false;
        if (hands_on) {
            printf("display: handing the DCP on running (%s)\n",
                   display_is_dptx ? "its dptx-port speaks AFKv2" : "external AFKv2 display");
            iboot = NULL;
            return dcp_hand_on(dcp) < 0 ? -1 : 0;
        }
        switch (mode) {
            case DCP_QUIESCED:
                printf("display: Quiescing DCP (unconditional)\n");
                dcp_shutdown(dcp, false);
                break;
            case DCP_SLEEP_IF_EXTERNAL:
                if (!display_is_external)
                    printf("display: Quiescing DCP (internal)\n");
                else
                    printf("display: Sleeping DCP (external)\n");
                dcp_shutdown(dcp, display_is_external);
                break;
            case DCP_SLEEP:
                printf("display: Sleeping DCP (unconditional)\n");
                dcp_shutdown(dcp, true);
                break;
        }
        iboot = NULL;
    }

    /* A DCP that did not stop at any point may still use its buffers; one handed on running
     * keeps them on purpose. */
    return dcp_left_running() && !dcp_handed_on_live() ? -1 : 0;
}

#else /* NO_DISPLAY */

bool display_is_external = false;
struct boot_video display_second_video;

bool display_inherited_live_heap(u64 *start)
{
    int chosen = adt_path_offset(adt, "/chosen");
    u64 base;
    if (chosen < 0 || ADT_GETPROP(adt, chosen, DISPLAY_LIVE_ADT_PROP, &base) != sizeof(base))
        return false;
    if (start)
        *start = base;
    return true;
}

int display_init(void)
{
    int node = adt_path_offset(adt, "/arm-io/disp0");
    if (node < 0)
        node = adt_path_offset(adt, "/arm-io/dispext4");

    display_is_external = node >= 0 && adt_getprop(adt, node, "external", NULL) != NULL;

    printf("display: NO_DISPLAY, keeping firmware framebuffer (%ldx%ld)\n",
           cur_boot_args.video.width, cur_boot_args.video.height);
    return 0;
}

int display_start_dcp(void)
{
    printf("display: NO_DISPLAY!\n");
    return 0;
}

int display_configure(const char *config)
{
    UNUSED(config);
    printf("display: skip configuration (NO_DISPLAY)\n");
    return 0;
}

int display_configure_second(const char *config)
{
    UNUSED(config);
    return 0;
}

int display_dcpext0_handoff_state(void)
{
    return -1;
}

int display_dcp_handoff_state(void)
{
    return -1;
}

u32 display_live_endpoints(const char *adt_path)
{
    UNUSED(adt_path);
    return 0;
}

bool display_set_afk_live(const char *val)
{
    UNUSED(val);
    return true;
}

char *display_afk_var(void)
{
    return NULL;
}

int display_shutdown(dcp_shutdown_mode mode)
{
    UNUSED(mode);
    return 0;
}

const display_config_t *display_get_config(void)
{
    return NULL;
}

const char *display_scanout_dcp(void)
{
    return NULL;
}

bool display_dart_tables_inherited(void)
{
    return false;
}

bool display_needs_live_receiver(void)
{
    return display_inherited_live_heap(NULL);
}

int display_prepare_live_handoff(void)
{
    return 0;
}

bool display_handed_on_live(void)
{
    return false;
}

int display_live_rtkit_record(struct display_live_rtkit_record *rec)
{
    UNUSED(rec);
    return -1;
}

const struct rtkit_live_state *display_local_live_rtkit_state(const char **alias)
{
    UNUSED(alias);
    return NULL;
}

const struct rtkit_live_state *display_inherited_live_rtkit_state(const char **alias)
{
    UNUSED(alias);
    return NULL;
}

const struct rtkit_live_state *display_live_rtkit_state(const char **alias)
{
    UNUSED(alias);
    return NULL;
}

#endif /* NO_DISPLAY */
