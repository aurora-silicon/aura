/* SPDX-License-Identifier: MIT AND GPL-2.0-only */

#include "../build/build_cfg.h"

#include <stdint.h>

#include "kboot.h"
#include "adt.h"
#include "asc.h"
#include "assert.h"
#include "boot_options.h"
#include "clk.h"
#include "ctxr_exec.h"
#include "dapf.h"
#include "dart.h"
#include "devicetree.h"
#include "display.h"
#include "dockchannel_uart.h"
#include "exception.h"
#include "fdt_disable.h"
#include "firmware.h"
#include "heapblock.h"
#include "iodev.h"
#include "isp.h"
#include "j813_n1.h"
#include "t8152_board.h"
#include "kboot_atc.h"
#include "kboot_audio.h"
#include "kboot_display_facts.h"
#include "kboot_display_t8142.h"
#include "kboot_gpu_t8122.h"
#include "kboot_legacy.h"
#include "kboot_mte.h"
#include "kboot_pmp.h"
#include "kboot_pmp_t8122.h"
#include "kboot_t6031.h"
#include "malloc.h"
#include "mcc.h"
#include "memory.h"
#include "nvme.h"
#include "pcie.h"
#include "pmgr.h"
#include "rtkit.h"
#include "sart.h"
#include "secboot.h"
#include "sep.h"
#include "sio.h"
#include "smp.h"
#include "tunables.h"
#include "types.h"
#include "usb.h"
#include "usb_dwc3.h"
#include "utils.h"
#include "vsprintf.h"
#include "wdt.h"
#include "xnuboot.h"

#include "libfdt/libfdt.h"
#include "tinf/tinf.h"

/*
 * The ADT reader checks each property header's four-byte alignment. Its value
 * follows the 36-byte header, so even packed firmware records can be read a
 * word at a time. A u64 within a record still need not be eight-byte aligned.
 */
__typeof__(adt_getprop) adt_getprop __attribute__((assume_aligned(4)));

/* Share libfdt's strlen + property write across the boot-time fixups. */
#undef fdt_setprop_string
static int fdt_setprop_string(void *fdt, int node, const char *name, const char *value)
{
    return fdt_setprop(fdt, node, name, value, strlen(value) + 1);
}

#define MAX_CHOSEN_PARAMS 16
#define MAX_UBOOT_CONFIGS 4

#define MAX_ATC_DEVS 8
#define MAX_CIO_DEVS 8

#define MAX_DISP_MAPPINGS 8

#define MAX_MEM_REGIONS 32

/* Room kboot_prepare_dt() leaves for its own additions to the tree (272K). */
#define DT_EDIT_MARGIN (17 * SZ_16K)

static void *dt = NULL;
static int dt_bufsize = 0;
static bool dt_ready;
static bool dt_retained_live_dcp;
static void *initrd_start = NULL;
static size_t initrd_size = 0;
static char *chosen_params[MAX_CHOSEN_PARAMS][2];
/* Entries dt_set_m3_defaults() added; any other kboot_set_chosen() of the entry clears its flag */
static bool chosen_is_default[MAX_CHOSEN_PARAMS];
/*
 * A config line was lost this session: a kboot_set_chosen() failed, or the payload scan lost one
 * (kboot_set_config_lost()). An owner's chosen.<switch>=0 may be among the lost.
 */
static bool chosen_lost;
static char *uboot_config[MAX_UBOOT_CONFIGS][2];

extern const char *const aura_version;
extern u64 relocated_from;

int dt_set_gpu(void *dt);
int dt_set_gpu_perf_states_t8152(void *dt);
int dt_set_display_handoff(void *dt);
void dt_set_display_scanout(const char *adt_dcp);

u64 kboot_ram_base(void)
{
    return cur_boot_args.phys_base;
}

u64 kboot_ram_size(void)
{
    return cur_boot_args.mem_size;
}

u64 kboot_fb_base(void)
{
    return cur_boot_args.video.base;
}

void kboot_loaded_file_part(u64 *base, u64 *size)
{
    *base = relocated_from ? relocated_from : (u64)_base;
    *size = (u64)_file_end - (u64)_base;
}

#define DT_ALIGN 16384

#define bail(...)                                                                                  \
    do {                                                                                           \
        printf(__VA_ARGS__);                                                                       \
        return -1;                                                                                 \
    } while (0)

#define bail_cleanup(...)                                                                          \
    do {                                                                                           \
        printf(__VA_ARGS__);                                                                       \
        ret = -1;                                                                                  \
        goto err;                                                                                  \
    } while (0)

static bool adt_panel_has_notch(int product)
{
    u32 val;

    return product >= 0 && ADT_GETPROP(adt, product, "partially-occluded-display", &val) >= 0 &&
           val;
}

static u64 fb_notch_height(int product, bool panel_has_notch)
{
    const struct boot_video *v = &cur_boot_args.video;
    bool phone = chip_id == T8015 && (board_id == 0x6 || board_id == 0xe);
    if (product < 0 || (!panel_has_notch && !phone))
        return 0;

    /* The unobscured area has a 16:N aspect ratio, except on the phone. */
    u64 hfrac = v->height * 16 / v->width;
    u64 height = phone ? 2346 : v->width * hfrac / 16;
    return height && height < v->height ? v->height - height : 0;
}

/* Keep the boot framebuffer and the OS scanout at the same panel height. */
static bool kboot_show_notch(bool panel_has_notch)
{
    for (int i = 0; i < MAX_CHOSEN_PARAMS && chosen_params[i][0]; i++)
        if (!strcmp(chosen_params[i][0], "aurora,show-notch"))
            return chosen_params[i][1] && !strcmp(chosen_params[i][1], "1");

    return panel_has_notch;
}

static int dt_set_rng_seed_sep(int node)
{
    u64 kaslr_seed;
    uint8_t rng_seed[128]; // same size used by Linux for kexec

    if (sep_get_random(&kaslr_seed, sizeof(kaslr_seed)) != sizeof(kaslr_seed))
        bail("SEP: couldn't get enough random bytes for KASLR seed\n");
    if (sep_get_random(rng_seed, sizeof(rng_seed)) != sizeof(rng_seed))
        bail("SEP: couldn't get enough random bytes for RNG seed\n");

    if (fdt_setprop_u64(dt, node, "kaslr-seed", kaslr_seed))
        bail("FDT: couldn't set kaslr-seed\n");
    if (fdt_setprop(dt, node, "rng-seed", rng_seed, sizeof(rng_seed)))
        bail("FDT: couldn't set rng-seed\n");

    printf("FDT: Passing %ld bytes of KASLR seed and %ld bytes of random seed\n",
           sizeof(kaslr_seed), sizeof(rng_seed));

    return 0;
}

static int dt_set_rng_seed_adt(int node)
{
    int anode = adt_path_offset(adt, "/chosen");

    if (anode < 0)
        bail("ADT: /chosen not found\n");

    const uint8_t *random_seed;
    u32 seed_length;

    random_seed = adt_getprop(adt, anode, "random-seed", &seed_length);
    if (random_seed) {
        printf("ADT: %d bytes of random seed available\n", seed_length);

        if (seed_length >= sizeof(u64)) {
            u64 kaslr_seed;

            memcpy(&kaslr_seed, random_seed, sizeof(kaslr_seed));

            // Ideally we would throw away the kaslr_seed part of random_seed
            // and avoid reusing it. However, Linux wants 64 bytes of bootloader
            // random seed to consider its CRNG initialized, which is exactly
            // how much iBoot gives us. This probably doesn't matter, since
            // that entropy is going to get shuffled together and Linux makes
            // sure to clear the FDT randomness after using it anyway, but just
            // in case let's mix in a few bits from our own KASLR base to make
            // kaslr_seed unique.

            kaslr_seed ^= (u64)cur_boot_args.virt_base;

            if (fdt_setprop_u64(dt, node, "kaslr-seed", kaslr_seed))
                bail("FDT: couldn't set kaslr-seed\n");

            printf("FDT: KASLR seed initialized\n");
        } else {
            printf("ADT: not enough random data for kaslr-seed\n");
        }

        if (seed_length) {
            if (fdt_setprop(dt, node, "rng-seed", random_seed, seed_length))
                bail("FDT: couldn't set rng-seed\n");

            printf("FDT: Passing %d bytes of random seed\n", seed_length);
        }
    } else {
        printf("ADT: no random-seed available!\n");
    }

    return 0;
}

/*
 * libfdt lets a path component without a unit address match the first node of that base name,
 * so "/soc/dcp@..." can resolve "soc" to "soc@200000000" and miss the node. This matches the
 * full name of every component, as the OS does.
 */
int kboot_fdt_path_exact(const void *fdt, const char *path)
{
    if (path && path[0] != '/')
        path = fdt_get_alias(fdt, path);
    if (!path || path[0] != '/')
        return -FDT_ERR_NOTFOUND;

    int node = 0;
    while (node >= 0 && *path) {
        while (*path == '/')
            path++;
        const char *end = strchr(path, '/');
        int len = end ? end - path : (int)strlen(path), child, nlen;
        if (!len)
            break;
        int found = -FDT_ERR_NOTFOUND;
        fdt_for_each_subnode(child, fdt, node)
        {
            const char *name = fdt_get_name(fdt, child, &nlen);
            if (name && nlen == len && !memcmp(name, path, len)) {
                found = child;
                break;
            }
        }
        node = found;
        path += len;
    }
    return node;
}

static int dt_set_fb(void)
{
    if (!cur_boot_args.video.base) {
        printf("FDT: Framebuffer unavailable, skipping framebuffer initialization");
        return 0;
    }

    int fb = fdt_path_offset(dt, "/chosen/framebuffer");

    if (fb < 0) {
        printf("FDT: No framebuffer found\n");
        return 0;
    }

    const struct boot_video *v = &cur_boot_args.video;
    const char *format;
    switch (v->depth & 0xff) {
        case 32:
            format = "x8r8g8b8";
            break;
        case 30:
            format = "x2r10g10b10";
            break;
        case 16:
            format = "r5g6b5";
            break;
        default:
            printf("FDT: unsupported fb depth %lu, not enabling\n", v->depth);
            return fdt_disable_node(dt, fb);
    }

    /* The DT dimensions are single cells. Bound the full span before cropping it. */
    u32 bytes = (v->depth & 0xff) == 16 ? 2 : 4;
    if (!v->width || !v->height || v->height > UINT32_MAX || v->stride > UINT32_MAX ||
        v->width > v->stride / bytes || v->stride * v->height > UINT64_MAX - v->base) {
        printf("FDT: invalid framebuffer geometry\n");
        return fdt_disable_node(dt, fb);
    }

    int product = adt_path_offset(adt, "/product");
    bool panel_has_notch = adt_panel_has_notch(product);
    u64 notch_height = fb_notch_height(product, panel_has_notch);
    bool show_notch = notch_height && kboot_show_notch(panel_has_notch);
    u64 skip = show_notch ? 0 : notch_height;
    u64 fb_base = v->base + v->stride * skip;
    u64 fb_height = v->height - skip;
    u64 fb_size = v->stride * fb_height;
    u64 fbreg[2] = {cpu_to_fdt64(fb_base), cpu_to_fdt64(fb_size)};
    char fbname[32];

    snprintf(fbname, sizeof(fbname), "framebuffer@%lx", fb_base);
    if (fdt_setprop(dt, fb, "reg", fbreg, sizeof(fbreg)) || fdt_set_name(dt, fb, fbname) ||
        fdt_setprop_u32(dt, fb, "width", v->width) ||
        fdt_setprop_u32(dt, fb, "height", fb_height) ||
        fdt_setprop_u32(dt, fb, "stride", v->stride) ||
        fdt_setprop_string(dt, fb, "format", format))
        bail("FDT: couldn't set framebuffer properties\n");

    fdt_delprop(dt, fb, "status"); // may fail if it does not exist

    printf("FDT: %s %lux%lu size 0x%lx, skipped %lu rows\n", fbname, v->width, fb_height, fb_size,
           skip);

    // We do not need to reserve the framebuffer, as it will be excluded from the usable RAM
    // range already.

    if (show_notch &&
        fdt_setprop_string(dt, fdt_path_offset(dt, "/chosen"), "aurora,show-notch", "1"))
        bail("FDT: couldn't set chosen.aurora,show-notch property\n");

    // save notch height in the dcp node if present (also when the notch rows are kept,
    // so that a display driver hiding the notch still can)
    if (notch_height) {
        int dcp = fdt_path_offset(dt, "dcp");
        if (dcp < 0)
            dcp = kboot_fdt_path_exact(dt, "dcp");
        if (dcp >= 0)
            if (fdt_setprop_u32(dt, dcp, "apple,notch-height", notch_height))
                printf("FDT: couldn't set apple,notch-height\n");
    }

    return 0;
}

/*
 * M3 graphics on by default, with no boot.bin config line. Every T8122 board (the M3 Airs J613,
 * J615, the 14" MacBook Pro J504, the iMacs), the M3 Pros (J514S, J516S) and the 16-inch M3 Max
 * with the 40-core GPU (J516C) hand the internal display and the GPU to the OS on every boot, as
 * M1 and M2 Macs do. Every other T6031 and T6034 board (the 14-inch M3 Max with the 40-core GPU
 * J514C, the T6034 Maxes J514M and J516M, and any other board of those chips) gets the display
 * default only, with no board list: whether the display is handed over is decided by the handoff
 * from the ADT (the running DCP image and its segments, kboot_display_handoff.c). Their GPU power
 * inputs would be stand-ins taken from other machines, not read from this one, so the GPU stays
 * off unless the owner turns it on with their own line. The J516C recipe keeps its board list for
 * that reason only: the stand-in GPU power model was run on that board. On T8122 the power inputs
 * that matter are this Mac's own (its ADT perf states and power values, its leakage fuse, its
 * powered identity), the same on every T8122 board, so T8122 has no board list. Each switch below
 * is put in /chosen as "1" unless a config line set it
 * already, so chosen.<switch>=0 in /etc/m1n1.conf (update-m1n1 copies it into boot.bin) still
 * turns that one off, and chosen.aurora,m3-defaults=0 adds none of them (an owner's own lines,
 * an =1 included, stay as written). If a config line was
 * lost this session (a full table, a failed allocation, or one the payload scan lost), an owner's
 * =0 may be the one lost while an earlier =1 still stands, so these Macs hand no graphics over:
 * no default goes in, and every graphics line of the board is dropped. They still boot, on the
 * boot framebuffer. Only the switch
 * changes: every check behind it (board, firmware, identity, reservations, PMP values, resources)
 * still runs, and a failed check still leaves the boot framebuffer and a disabled GPU node.
 *
 * The Air switches are the recipe the boot package wrote on these Macs: the display
 * handoff (which also passes the PMP values), the GPU, and the stand-in power model with this
 * Mac's leakage fuse. It wrote the GPU lines only beside a display line of 1, so an owner's
 * chosen.aurora,t8122-dcp=0 keeps the default GPU switches off as well; an owner's own GPU line
 * still counts. chosen.aurora,t8122-dcpext gets no default here (dt_t8122_dcpext_armed() decides).
 * Every T8122 board gets this recipe (the J504, the 14" M3 MacBook Pro, runs the Airs' 14.x and
 * 27.2 DCP and GPU images; its ADT describes the same sgx and gfx-asc values).
 * The Pro switches are its display handoff and GPU; its external display handoffs (t6030-dcpext,
 * t6030-dispext) keep their own lines.
 *
 * The J516C switches are its display handoff and GPU, each on its own as on the Pro: an owner's
 * chosen.aurora,t6031-gpu=0 keeps the GPU off and the display default still goes in, and
 * chosen.aurora,t6031-dcp=0 the other way round. The kernel decides whether it takes the display
 * over; one that does not leaves it on the boot framebuffer. Any other T6031 board (the J514C)
 * and every T6034 board get the display default only; T6034 external displays get no handoff.
 * There an owner's chosen.aurora,t6031-gpu=1 or chosen.aurora,t6034-gpu=1 still turns the GPU on.
 */
struct m3_default_board {
    const char *soc;
    /* NULL: every board of the SoC (an earlier entry with a list takes its boards first) */
    const char *const *boards;
    const char *const *switches;
    /* The switches after the first get a default only while the first is 1 or unset */
    bool rest_need_first;
    /* Prefixes of the board's graphics lines, all dropped when a config line was lost */
    const char *const *graphics;
};

/*
 * Every T8122 board (the Airs J613/J615, the J504, the iMacs, any other): one recipe, no board
 * list. The GPU switches only arm the checks: the firmware image, this Mac's ADT perf states and
 * power values, its leakage fuse, the powered identity (G15G, one cluster of 8 or 10 cores) and,
 * on 27.2, the ADT start values decide whether the GPU is handed over.
 */
static const char *const m3_air_switches[] = {"aurora,t8122-dcp", "aurora,t8122-gpu",
                                              "aurora,t8122-gpu-power-standin",
                                              "aurora,t8122-gpu-fuse-leakage", NULL};
static const char *const m3_pro_boards[] = {"apple,j514s", "apple,j516s", NULL};
static const char *const m3_pro_switches[] = {"aurora,t6030-dcp", "aurora,t6030-gpu", NULL};
static const char *const m3_max_boards[] = {"apple,j516c", NULL};
static const char *const m3_max_switches[] = {"aurora,t6031-dcp", "aurora,t6031-gpu", NULL};
/* Any other T6031 (the J514C): the display default only; its GPU power inputs are stand-ins */
static const char *const m3_max_display_switches[] = {"aurora,t6031-dcp", NULL};
/* Every T6034 (J514M, J516M): the display default only; its GPU power inputs are stand-ins */
static const char *const m3_max14_switches[] = {"aurora,t6034-dcp", NULL};
static const char *const m3_air_graphics[] = {"aurora,t8122-", "aurora,j613-", "aurora,j615-",
                                              NULL};
static const char *const m3_pro_graphics[] = {"aurora,t6030-", NULL};
static const char *const m3_max_graphics[] = {"aurora,t6031-", NULL};
static const char *const m3_max14_graphics[] = {"aurora,t6034-", NULL};

static const struct m3_default_board m3_default_boards[] = {
    {"apple,t8122", NULL, m3_air_switches, true, m3_air_graphics},
    {"apple,t6030", m3_pro_boards, m3_pro_switches, false, m3_pro_graphics},
    {"apple,t6031", m3_max_boards, m3_max_switches, false, m3_max_graphics},
    {"apple,t6031", NULL, m3_max_display_switches, false, m3_max_graphics},
    {"apple,t6034", NULL, m3_max14_switches, false, m3_max14_graphics},
};

#define M3_DEFAULTS_SWITCH "aurora,m3-defaults"

/* The config value of chosen.<name>, NULL when no config line set it */
static const char *kboot_chosen_param(const char *name)
{
    for (int i = 0; i < MAX_CHOSEN_PARAMS && chosen_params[i][0]; i++)
        if (!strcmp(chosen_params[i][0], name))
            return chosen_params[i][1] ? chosen_params[i][1] : "";
    return NULL;
}

/*
 * A later preparation (the proxy can prepare again, with another device tree or after changing
 * the config) first removes the defaults an earlier one added, so an earlier default never
 * answers for a later config or board. An owner's later value for a switch clears its flag and
 * is kept.
 */
static void dt_drop_m3_defaults(void)
{
    int i = 0;
    while (i < MAX_CHOSEN_PARAMS && chosen_params[i][0]) {
        if (chosen_is_default[i])
            kboot_delete_chosen(chosen_params[i][0]); /* the next entry moves to i */
        else
            i++;
    }
}

/* Every graphics line of the board, the owner's included */
static void dt_drop_m3_graphics(const struct m3_default_board *e)
{
    for (const char *const *g = e->graphics; *g; g++) {
        int i = 0;
        while (i < MAX_CHOSEN_PARAMS && chosen_params[i][0]) {
            if (!strncmp(chosen_params[i][0], *g, strlen(*g)))
                kboot_delete_chosen(chosen_params[i][0]); /* the next entry moves to i */
            else
                i++;
        }
    }
}

static int dt_set_m3_defaults(void)
{
    dt_drop_m3_defaults();
    for (size_t i = 0; i < sizeof(m3_default_boards) / sizeof(m3_default_boards[0]); i++) {
        const struct m3_default_board *e = &m3_default_boards[i];
        const char *board = NULL;

        if (fdt_node_check_compatible(dt, 0, e->soc))
            continue;
        if (!e->boards) {
            /* The root's first compatible names the board in the log */
            board = fdt_getprop(dt, 0, "compatible", NULL);
            if (!board)
                board = e->soc;
        }
        for (const char *const *b = e->boards; b && *b; b++) {
            if (!fdt_node_check_compatible(dt, 0, *b)) {
                board = *b;
                break;
            }
        }
        if (!board)
            continue;

        if (chosen_lost) {
            dt_drop_m3_graphics(e);
            printf("kboot: %s: a config line was lost, so an owner's =0 may be missing: no "
                   "graphics handoff\n",
                   board);
            return 0;
        }
        const char *all = kboot_chosen_param(M3_DEFAULTS_SWITCH);
        if (all && strcmp(all, "1")) {
            printf("kboot: %s: graphics defaults off (chosen.%s=%s)\n", board, M3_DEFAULTS_SWITCH,
                   all);
            return 0;
        }
        /*
         * The Air's GPU only beside its display, as the boot package's recipe had it: an owner's
         * chosen.aurora,t8122-dcp other than 1 keeps the default GPU switches off too. The owner's
         * own lines, a GPU line included, stay as written.
         */
        int count = 0;
        while (e->switches[count])
            count++;
        const char *first = kboot_chosen_param(e->switches[0]);
        if (e->rest_need_first && first && strcmp(first, "1")) {
            printf("kboot: %s: chosen.%s=%s: no default switch beside it\n", board, e->switches[0],
                   first);
            count = 1;
        }
        /* All of a board's missing switches go in, or none: never half of the Air recipe */
        int missing = 0, used = 0;
        for (int k = 0; k < count; k++) {
            const char *sw = e->switches[k], *set = kboot_chosen_param(sw);
            if (set)
                printf("kboot: %s: chosen.%s=%s from the config\n", board, sw, set);
            else
                missing++;
        }
        while (used < MAX_CHOSEN_PARAMS && chosen_params[used][0])
            used++;
        if (missing > MAX_CHOSEN_PARAMS - used) {
            printf("kboot: %s: no room for %d default switches (%d free): graphics stay as the "
                   "config sets them\n",
                   board, missing, MAX_CHOSEN_PARAMS - used);
            return 0;
        }
        for (int k = 0; k < count; k++) {
            const char *sw = e->switches[k];
            if (kboot_chosen_param(sw))
                continue;
            int idx = kboot_set_chosen(sw, "1");
            if (idx < 0) {
                dt_drop_m3_defaults();
                printf("kboot: %s: could not add the default chosen.%s=1: graphics stay as the "
                       "config sets them\n",
                       board, sw);
                return 0;
            }
            chosen_is_default[idx] = true;
            printf("kboot: %s: chosen.%s=1 by default (chosen.%s=0 turns it off)\n", board, sw, sw);
        }
        return 0;
    }
    return 0;
}

/*
 * /chosen stdout-path makes Linux register that UART as a console when the command line names
 * none. The Apple DTS sets it to serial0 on every laptop: the Samsung UART on M1 and M2, the
 * DockChannel UART on the MacBook Neo. Both are reachable only from a debug host (a VDM
 * `reboot debugusb` link), so on a normal boot the console is one nobody reads, and Plymouth,
 * seeing a serial console, drops to its text mode. The property is kept on a debug boot only:
 * aura-debug or aura-console in the boot arguments, a debugusb host reading the DockChannel
 * console (DEBUGUSB_PROXY builds), chosen.aura,serial-console=1 in the config, or a config line
 * that sets stdout-path itself. chosen.aura,serial-console=0 removes it on any boot. The UART
 * node stays, so console=ttyDC0 or console=ttySAC0 on the command line still works.
 */
#define SERIAL_CONSOLE_SWITCH "aura,serial-console"

static const char *const debug_uart_compatibles[] = {"apple,s5l-uart", "apple,dockchannel-uart"};

/* True when the stdout path in prop names a node that is a debug-only UART */
static bool dt_stdout_is_debug_uart(int chosen, const char *prop)
{
    int len;
    const char *path = fdt_getprop(dt, chosen, prop, &len);

    if (!path || len <= 0 || !memchr(path, 0, len))
        return false;
    const char *colon = strchr(path, ':');
    int node = fdt_path_offset_namelen(dt, path, colon ? (int)(colon - path) : (int)strlen(path));
    if (node < 0)
        return false;
    for (size_t i = 0; i < ARRAY_SIZE(debug_uart_compatibles); i++)
        if (!fdt_node_check_compatible(dt, node, debug_uart_compatibles[i]))
            return true;
    return false;
}

/* Why this boot keeps the debug UART as the console, NULL on a normal boot */
static const char *kboot_serial_console_reason(void)
{
    const char *sw = kboot_chosen_param(SERIAL_CONSOLE_SWITCH);

    if (sw && !strcmp(sw, "0"))
        return NULL;
    if (sw && !strcmp(sw, "1"))
        return "chosen." SERIAL_CONSOLE_SWITCH "=1";
    if (kboot_chosen_param("stdout-path") || kboot_chosen_param("linux,stdout-path"))
        return "a config line sets it";
    if (aura_debug_enabled())
        return "aura-debug";
    if (aura_console_enabled())
        return "aura-console";
#ifdef DEBUGUSB_PROXY
    if (dockchannel_uart_host_seen())
        return "debugusb host";
#endif
    return NULL;
}

static int dt_set_stdout_path(int chosen)
{
    static const char *const props[] = {"stdout-path", "linux,stdout-path"};
    const char *reason = kboot_serial_console_reason();

    for (size_t i = 0; i < ARRAY_SIZE(props); i++) {
        if (!dt_stdout_is_debug_uart(chosen, props[i]))
            continue;
        if (reason) {
            printf("FDT: keeping chosen.%s on the debug UART (%s)\n", props[i], reason);
            continue;
        }
        if (fdt_delprop(dt, chosen, props[i]))
            bail("FDT: couldn't remove chosen.%s\n", props[i]);
        printf("FDT: removed chosen.%s (debug UART, not a debug boot)\n", props[i]);
    }
    return 0;
}

/*
 * Publish the physical window the OS runs in at EL2. With CONFIG_ARM64_CTXR_EXECMEM
 * the kernel confines all of its executable code (static text, modules, BPF,
 * kprobes, ftrace) to it. U-Boot relocates its image there, which holds its EFI
 * runtime code, and loads the kernel there. A kernel that finds EFI runtime code
 * outside the window turns runtime services off.
 */
static int dt_set_ctxr_exec_window(int node)
{
    u64 base, size;

    if (!ctxr_exec_window(&base, &size))
        return 0;

    fdt64_t win[2] = {cpu_to_fdt64(base), cpu_to_fdt64(size)};
    if (fdt_setprop(dt, node, "aurora,ctxr-exec-window", win, sizeof(win)))
        bail("FDT: couldn't set aurora,ctxr-exec-window\n");

    printf("FDT: CTXR exec window base 0x%lx size 0x%lx\n", base, size);
    return 0;
}

/*
 * An OS at EL2 has no monitor below it, so it powers cores off and suspends the system
 * itself, and where iBoot locked RVBAR a reset brings each core back through this image.
 * The mailbox tells the OS so: a secondary returns through its spin-table release address,
 * the boot core through the mailbox. The CPUs keep spin-table, which every kernel knows.
 */
static int dt_set_s2r_mailbox(int node)
{
    if (!in_el2())
        return 0;
    if (!smp_resets_return_here()) {
        /* Say why, so that a missing deep sleep can be told from the OS side. */
        const char *why = smp_s2r_why();
        if (fdt_setprop_string(dt, node, "aurora,s2r-unavailable", why))
            printf("FDT: couldn't set chosen.aurora,s2r-unavailable\n");
        return 0;
    }

    /* A core leaving reset is confined to CTXR_D: an OS outside its window can't resume. */
    u64 lower, upper;
    if (ctxr_range(CTXR_RANGE_D, &lower, &upper) && !ctxr_exec_window(NULL, NULL)) {
        printf("FDT: no S2R mailbox: CTXR_D is armed and the OS is outside its window\n");
        fdt_setprop_string(dt, node, "aurora,s2r-unavailable",
                           "CTXR_D armed, OS outside its window");
        return 0;
    }

    /*
     * Execute-window chips (data/execute-window.json: M4, A18 Pro, M5 and later) are qualified
     * for S2R only behind a padded Mach-O Stage 1 with an active CTXR execute window. Under an
     * unconfined raw Stage 1 on those chips, stay bootable and leave Linux on s2idle.
     */
    if (ctxr_exec_expected() && !ctxr_exec_window(NULL, NULL)) {
        printf("FDT: no S2R mailbox: raw boot of an execute-window chip\n");
        fdt_setprop_string(dt, node, "aurora,s2r-unavailable",
                           "raw boot of an execute-window chip: S2R requires Mach-O Stage 1");
        return 0;
    }

    /*
     * A wake may have to set PCIe up again before the OS runs (smp_s2r_pcie_reinit()), which it
     * does only under a watchdog that can still reset the SoC. kboot sets PCIe up after this, so
     * decide from the ADT alone whether that step can come up at all.
     */
    if (pcie_sleep_reinit_possible() && !wdt_s2r_guard_supported()) {
        printf("FDT: no S2R mailbox: no watchdog for the wake's PCIe bring-up\n");
        fdt_setprop_string(dt, node, "aurora,s2r-unavailable",
                           "no watchdog for the wake's PCIe bring-up");
        return 0;
    }

    u64 mailbox = smp_s2r_publish();
    if (fdt_setprop_u64(dt, node, "aurora,s2r-mailbox", mailbox))
        bail("FDT: couldn't set aurora,s2r-mailbox\n");
    printf("FDT: S2R mailbox at 0x%lx\n", mailbox);
    return 0;
}

static bool in_exec_window(u64 start, u64 size)
{
    u64 window, window_size;

    return ctxr_exec_window(&window, &window_size) && start < window + window_size &&
           start + size > window;
}

/* fdt_add_mem_rsv(), leaving out the window the OS owns. */
static int dt_reserve_outside_exec_window(u64 start, u64 size)
{
    u64 window, window_size;

    if (!ctxr_exec_window(&window, &window_size))
        return fdt_add_mem_rsv(dt, start, size);

    u64 end = start + size, window_end = window + window_size;

    if (start < window && fdt_add_mem_rsv(dt, start, min(end, window) - start))
        return -1;
    if (end > window_end) {
        u64 above = max(start, window_end);
        if (fdt_add_mem_rsv(dt, above, end - above))
            return -1;
    }
    return 0;
}

/*
 * U-Boot may discard an entire memreserve entry that partially overlaps an earlier one.
 * Add only uncovered intervals, including when the DT buffer or an individual DART table
 * occupies part of the retained heap.
 */
static int dt_reserve_retained_span(u64 start, u64 end)
{
    int count = fdt_num_mem_rsv(dt);
    if (count < 0)
        return -1;

    while (start < end) {
        u64 covered_end = start, gap_end = end;
        for (int i = 0; i < count; i++) {
            u64 base, size;
            if (fdt_get_mem_rsv(dt, i, &base, &size) || size > UINT64_MAX - base)
                return -1;
            if (!size)
                continue;
            if (base <= start)
                covered_end = max(covered_end, base + size);
            else
                gap_end = min(gap_end, base);
        }
        if (covered_end > start) {
            start = covered_end;
            continue;
        }
        if (dt_reserve_outside_exec_window(start, gap_end - start))
            return -1;
        start = gap_end;
    }
    return 0;
}

/*
 * The retained heap/high-water reservations cover gaps between boot objects too. Record only
 * the exact entries produced for those envelopes, so firmware-owned RTBuddySeg log pages can
 * acquire no-map names without weakening checks against other memory reservations. An entry
 * that does not fit is not recorded: a log inside it is then left unnamed.
 */
static struct {
    u64 base, size;
} retained_rsv[16];
static unsigned retained_rsv_count;

static void dt_record_retained_rsv(int first)
{
    int count = fdt_num_mem_rsv(dt);
    for (int i = first; i < count; i++) {
        if (retained_rsv_count == ARRAY_SIZE(retained_rsv) ||
            fdt_get_mem_rsv(dt, i, &retained_rsv[retained_rsv_count].base,
                            &retained_rsv[retained_rsv_count].size))
            break;
        retained_rsv_count++;
    }
}

/*
 * A DCP handed on running (display_shutdown()) keeps its RTKit session: the next owner must not
 * repeat HELLO/EPMAP, which a running IOP does not answer. Describe that session on the DCP's own
 * node so the kernel can adopt it, with the RTKit handoff properties other handed-over
 * co-processors use (apple,rtkit-handoff + apple,rtkit-buffers) plus what a DCP needs on top:
 *   apple,rtkit-handoff   "dcp-live-v1"
 *   apple,rtkit-buffers   <ep dva_hi dva_lo size is_mapped> per system buffer: the DART input
 *                         address, the size, and 1 if the firmware supplied the address (0 if
 *                         this loader allocated it)
 *   apple,rtkit-version   <n>        RTKit protocol version the session runs
 *   apple,rtkit-epmap     <8 cells>  endpoint map the IOP announced; cell i holds endpoints
 *                                    32 * i to 32 * i + 31 (application endpoints included; all
 *                                    are stopped at handoff)
 * Each loader-allocated buffer also gets a no-map reserved-memory region with iommu-addresses
 * (dt_reserve_live_rtkit_buffer()), so its IOVA stays mapped when the kernel rebuilds the
 * display DART from those regions. So does a firmware-placed buffer that no no-map region the
 * DCP's memory-region names already holds (dt_live_rtkit_covered()): the binding puts every
 * buffer in one, and the T6050 external DCPs' firmware places its OSLog buffer in memory the DT
 * does not describe. Such a region is the whole 16K pages the buffer touches, at the IOVA of
 * their start: the firmware DMAs into those pages, so they are never the kernel's to use. The
 * buffer itself is published as the firmware gave it. The DCP is already running and DMAs into
 * these buffers, so
 * this is fail-hard: a loader-allocated buffer outside the reserved range [@lo, @hi), or any
 * failure to describe it, stops the Linux boot instead of handing over unmapped live DMA.
 * Called after dt_set_display(), whose handoff paths treat a DCP node that already has a
 * memory-region as described elsewhere.
 * The session is the one this stage handed on or, in a Stage 1 -> Stage 2 chain, the one the
 * earlier stage recorded in the private ADT (display_live_rtkit_state()); both are published
 * here. Its buffers then lie in that stage's heap, which this stage keeps reserved too. Only
 * called when a DCP was handed on running, so a session that cannot be described (this stage
 * could not read it; the earlier stage's record is missing, names another DCP or is not
 * understood) stops the boot the same way.
 */
static int dt_reserve_live_rtkit_buffer(const char *path, const char *alias,
                                        const struct rtkit_live_buffer *b);

/* Whether a no-map region the node at @path names in memory-region holds [@phys, @phys + @size). */
static bool dt_live_rtkit_covered(const char *path, u64 phys, u64 size)
{
    int len = 0, node = fdt_path_offset(dt, path);
    const fdt32_t *refs = node < 0 ? NULL : fdt_getprop(dt, node, "memory-region", &len);

    for (int i = 0; refs && i < len / (int)sizeof(*refs); i++) {
        int rlen = 0, mem = fdt_node_offset_by_phandle(dt, fdt32_ld(&refs[i]));
        const fdt64_t *reg = mem < 0 ? NULL : fdt_getprop(dt, mem, "reg", &rlen);
        if (!reg || rlen != 2 * sizeof(*reg) || !fdt_getprop(dt, mem, "no-map", NULL) ||
            fdt_getprop(dt, mem, "reusable", NULL))
            continue;
        u64 base = fdt64_ld(&reg[0]), rsize = fdt64_ld(&reg[1]);
        if (phys >= base && size <= rsize && phys - base <= rsize - size)
            return true;
    }
    return false;
}

static int dt_publish_one_live_rtkit(const struct rtkit_live_state *st, const char *alias, u64 lo,
                                     u64 hi)
{
    if (!st || !alias) {
        printf("FDT: live RTKit: the running DCP's session cannot be described\n");
        return -1;
    }

    /* A copy: setting properties moves the rest of the tree, the alias string included. */
    char path[128];
    const char *apath = fdt_get_alias(dt, alias);
    if (!apath || strlen(apath) >= sizeof(path) || fdt_path_offset(dt, apath) < 0) {
        printf("FDT: live RTKit: no node for alias %s\n", alias);
        return -1;
    }
    strcpy(path, apath);

    fdt32_t bufs[RTKIT_LIVE_MAX_BUFFERS * 5];
    struct rtkit_live_buffer regions[RTKIT_LIVE_MAX_BUFFERS];
    u32 n_regions = 0;
    for (u32 i = 0; i < st->n_buffers; i++) {
        const struct rtkit_live_buffer *b = &st->buffers[i];
        bool owned = b->flags & RTKIT_LIVE_BUFFER_OWNED;
        if (!b->size || b->size > UINT32_MAX) {
            printf("FDT: live RTKit: %s buffer ep %u size 0x%lx\n", alias, b->ep, b->size);
            return -1;
        }
        if (!owned && !dt_live_rtkit_covered(path, b->phys, b->size)) {
            /* Its pages map at the IOVA of their start only if both share an offset in them */
            u64 off = b->phys & (SZ_16K - 1);
            if (!b->phys || ((b->phys ^ b->iova) & (SZ_16K - 1)) || b->iova < off ||
                b->phys > UINT64_MAX - (b->size + off + SZ_16K)) {
                printf("FDT: live RTKit: %s buffer ep %u [0x%lx+0x%lx) at IOVA 0x%lx cannot "
                       "be given a region\n",
                       alias, b->ep, b->phys, b->size, b->iova);
                return -1;
            }
            struct rtkit_live_buffer *r = &regions[n_regions++];
            *r = *b;
            r->phys -= off;
            r->iova -= off;
            r->size = ALIGN_UP(b->size + off, SZ_16K);
        }
        if (owned && (b->phys < lo || b->size > hi - lo || b->phys - lo > hi - lo - b->size)) {
            printf("FDT: live RTKit: %s buffer ep %u [0x%lx+0x%lx) outside [0x%lx, 0x%lx)\n", alias,
                   b->ep, b->phys, b->size, lo, hi);
            return -1;
        }
        /* Its region is no-map: whole pages only, or the kernel unmaps its neighbours too */
        if (owned && ((b->phys | b->size) & (SZ_16K - 1))) {
            printf("FDT: live RTKit: %s buffer ep %u [0x%lx+0x%lx) not 16K aligned\n", alias, b->ep,
                   b->phys, b->size);
            return -1;
        }
        fdt32_t *c = &bufs[i * 5];
        c[0] = cpu_to_fdt32(b->ep);
        c[1] = cpu_to_fdt32(b->iova >> 32);
        c[2] = cpu_to_fdt32(b->iova);
        c[3] = cpu_to_fdt32(b->size);
        c[4] = cpu_to_fdt32(!owned);
    }
    /* The names below must not contain a path separator */
    if (strchr(alias, '/'))
        alias = "dcp";
    for (u32 i = 0; i < st->n_buffers; i++)
        if ((st->buffers[i].flags & RTKIT_LIVE_BUFFER_OWNED) &&
            dt_reserve_live_rtkit_buffer(path, alias, &st->buffers[i]))
            return -1;
    for (u32 i = 0; i < n_regions; i++)
        if (dt_reserve_live_rtkit_buffer(path, alias, &regions[i]))
            return -1;

    fdt32_t epmap[8];
    for (int i = 0; i < 8; i++)
        epmap[i] = cpu_to_fdt32(st->epmap[i]);

    /* The reservations above moved the tree: find the node again for every write */
    if (fdt_setprop_u32(dt, fdt_path_offset(dt, path), "apple,rtkit-version", st->version) ||
        fdt_setprop(dt, fdt_path_offset(dt, path), "apple,rtkit-epmap", epmap, sizeof(epmap)) ||
        fdt_setprop(dt, fdt_path_offset(dt, path), "apple,rtkit-buffers", bufs,
                    st->n_buffers * 5 * sizeof(fdt32_t)) ||
        fdt_setprop_string(dt, fdt_path_offset(dt, path), "apple,rtkit-handoff", "dcp-live-v1"))
        return -1;

    printf("FDT: %s: live RTKit session v%u, %u system buffer(s), epmap %08x %08x\n", alias,
           st->version, st->n_buffers, st->epmap[0], st->epmap[1]);
    return 0;
}

static int dt_publish_live_rtkit(u64 lo, u64 hi)
{
    bool has_inh = display_inherited_live_heap(NULL);
    bool has_loc = display_handed_on_live();

    if (has_inh && has_loc) {
        const char *alias = NULL;
        const struct rtkit_live_state *st = display_inherited_live_rtkit_state(&alias);
        if (dt_publish_one_live_rtkit(st, alias, lo, hi))
            return -1;
        alias = NULL;
        st = display_local_live_rtkit_state(&alias);
        return dt_publish_one_live_rtkit(st, alias, lo, hi);
    }

    const char *alias = NULL;
    const struct rtkit_live_state *st = display_live_rtkit_state(&alias);
    return dt_publish_one_live_rtkit(st, alias, lo, hi);
}

/* Windows A to C. One inside the firmware RO range is reserved with that range. */
static int dt_reserve_ctxr_low_windows(void)
{
    static const enum ctxr_range windows[] = {CTXR_RANGE_A, CTXR_RANGE_B, CTXR_RANGE_C};
    u64 ro_start, ro_end;

    if (memory_fw_ro_range(&ro_start, &ro_end) != 1)
        ro_start = ro_end = 0;

    for (size_t i = 0; i < ARRAY_SIZE(windows); i++) {
        u64 lower, upper;
        if (!ctxr_range(windows[i], &lower, &upper) || (lower >= ro_start && upper <= ro_end))
            continue;
        u64 start = ALIGN_DOWN(lower, SZ_16K);
        u64 end = ALIGN_UP(upper, SZ_16K);
        if (fdt_add_mem_rsv(dt, start, end - start))
            return -1;
        printf("FDT: reserved CTXR window [0x%lx, 0x%lx)\n", start, end);
    }
    return 0;
}

/*
 * What the secondaries can't write. The firmware RO range is reserved, and kept out of
 * the linear map, at either EL. On M4 and later the secondaries also enforce CTRR_C and
 * CTRR_D, and Linux crashes writing there from one. Where aura knows the firmware RO range,
 * CTRR_C is that range. CTRR_D: on J813 (M5) it covers the ~1 MiB below the iBoot-loaded image.
 */
static int dt_reserve_secondary_ro(void)
{
    static const enum ctxr_range ranges[] = {CTRR_RANGE_C, CTRR_RANGE_D};
    u64 start, end;
    int firmware_ro = memory_fw_ro_range(&start, &end);

    if (firmware_ro < 0)
        bail("FDT: invalid firmware RO range\n");
    if (firmware_ro) {
        if (fdt_add_mem_rsv(dt, start, end - start))
            bail("FDT: couldn't reserve the firmware RO range\n");

        int resv = fdt_path_offset(dt, "/reserved-memory");
        if (resv < 0)
            bail("FDT: missing /reserved-memory for firmware RO range\n");
        char name[48];
        snprintf(name, sizeof(name), "aura-secondary-ro@%lx", start);
        int node = fdt_subnode_offset(dt, resv, name);
        if (node < 0)
            node = fdt_add_subnode(dt, resv, name);
        if (node < 0)
            bail("FDT: couldn't create firmware RO node\n");
        fdt64_t reg[] = {cpu_to_fdt64(start), cpu_to_fdt64(end - start)};
        if (fdt_setprop(dt, node, "reg", reg, sizeof(reg)) || fdt_setprop_empty(dt, node, "no-map"))
            bail("FDT: couldn't describe firmware RO node\n");
        printf("FDT: reserved firmware RO [0x%lx, 0x%lx)\n", start, end);
    }
    if (cpu_features->apple_sysregs_unlocked)
        return 0;
    if (!in_el2()) {
        /*
         * A guest under the aura hypervisor runs at EL1. The host keeps the
         * SMP-RO range and starts the guest's CPUs itself, so the guest
         * leaves it out. This is how the J616s guest boots.
         */
        printf("FDT: running at EL1, leaving %s to the host\n",
               firmware_ro ? "CTRR_D" : "CTRR_C and CTRR_D");
        return 0;
    }
    for (size_t i = 0; i < ARRAY_SIZE(ranges); i++) {
        if ((!i && firmware_ro) || !ctxr_range(ranges[i], &start, &end))
            continue;
        if (fdt_add_mem_rsv(dt, start, end - start))
            bail("FDT: couldn't add reservation for M4+ SMP-RO CTRR_%c\n", 'C' + (int)i);
        printf("FDT: reserved M4+ SMP-RO CTRR_%c [0x%lx, 0x%lx)\n", 'C' + (int)i, start, end);
    }
    return 0;
}

/*
 * On an aura-try trial each aura stage arms the trial watchdog (wdt.c) so a hang anywhere before
 * Linux feeds it resets into the configured Stage 2. U-Boot with WATCHDOG_AUTOSTART takes the
 * watchdog over and services it from its own loops, so a U-Boot that waits forever (on a disk it
 * cannot reach, say) would never be reset. Tell it to leave the watchdog alone on a trial boot.
 */
static void dt_set_trial_watchdog(void)
{
    if (!aura_trial_enabled())
        return;
    /* The compatibles U-Boot's apple_wdt driver binds to */
    static const char *const compat[] = {"apple,t8103-wdt", "apple,wdt"};
    for (size_t i = 0; i < ARRAY_SIZE(compat); i++) {
        int node = -1;
        while ((node = fdt_node_offset_by_compatible(dt, node, compat[i])) >= 0) {
            if (fdt_getprop(dt, node, "u-boot,noautostart", NULL))
                continue;
            if (fdt_setprop(dt, node, "u-boot,noautostart", NULL, 0))
                printf("FDT: couldn't mark the watchdog for the trial\n");
            else
                printf("FDT: trial boot: U-Boot leaves the watchdog to the trial budget\n");
        }
    }
}

static bool dt_ranges_identity_covers(int parent, u64 addr, u64 size)
{
    int ranges_len = 0;
    const u8 *ranges = fdt_getprop(dt, parent, "ranges", &ranges_len);
    if (!ranges || ranges_len == 0)
        return true;

    int grand = fdt_parent_offset(dt, parent);
    if (grand < 0 || fdt_address_cells(dt, grand) != 2)
        return false;

    const int stride = 3 * (int)sizeof(fdt64_t);
    if (ranges_len % stride != 0)
        return false;

    for (int off = 0; off < ranges_len; off += stride) {
        fdt64_t triple[3];
        memcpy(triple, ranges + off, sizeof(triple));
        u64 child = fdt64_to_cpu(triple[0]);
        u64 paddr = fdt64_to_cpu(triple[1]);
        u64 len = fdt64_to_cpu(triple[2]);
        if (child == paddr && addr >= child && size <= len && addr - child <= len - size)
            return true;
    }
    return false;
}

/*
 * Publish the ADT's simple-reconfig routing register (reg[3]) onto the Linux watchdog DT node
 * whenever the ADT selects the WD2 simple-reconfig path (wdt-version >= 3 with
 * simple-reconfig-wdog-support) and the DT node lacks a "reconfig" entry. Keeps the ADT as the
 * single source so Linux's apple_wdt adopts WD2 on every v3+ simple-reconfig SoC (including T8142
 * if its static DTS lists only the primary window), while leaving wdt-version 2 SoCs on WD1.
 */
static void dt_set_wdt_reconfig(void)
{
    u64 primary = 0, reconfig = 0;
    if (!wdt_simple_reconfig_reg(&primary, &reconfig))
        return;

    static const char *const compat[] = {"apple,t8103-wdt", "apple,wdt"};
    for (size_t i = 0; i < ARRAY_SIZE(compat); i++) {
        int node = -1;
        while ((node = fdt_node_offset_by_compatible(dt, node, compat[i])) >= 0) {
            if (fdt_stringlist_search(dt, node, "reg-names", "reconfig") >= 0)
                continue;
            int parent = fdt_parent_offset(dt, node);
            if (parent < 0 || fdt_address_cells(dt, parent) != 2 || fdt_size_cells(dt, parent) != 2)
                continue;
            int reg_len = 0;
            const void *reg = fdt_getprop(dt, node, "reg", &reg_len);
            if (!reg || reg_len < 2 * (int)sizeof(fdt64_t))
                continue;
            fdt64_t orig_reg[2];
            memcpy(orig_reg, reg, sizeof(orig_reg));
            if (fdt64_to_cpu(orig_reg[0]) != primary)
                continue;
            if (reg_len != 2 * (int)sizeof(fdt64_t) || fdt64_to_cpu(orig_reg[1]) < 0x30) {
                printf("FDT: watchdog @ 0x%lx skipped: unexpected reg shape (len=%d)\n", primary,
                       reg_len);
                continue;
            }
            if (!dt_ranges_identity_covers(parent, primary, 0x30) ||
                !dt_ranges_identity_covers(parent, reconfig, 4)) {
                printf("FDT: watchdog @ 0x%lx skipped: parent ranges does not cover reconfig\n",
                       primary);
                continue;
            }
            bool has_names = fdt_getprop(dt, node, "reg-names", NULL) != NULL;
            if (has_names && fdt_stringlist_count(dt, node, "reg-names") != 1) {
                printf("FDT: watchdog @ 0x%lx skipped: unexpected reg-names count\n", primary);
                continue;
            }
            fdt64_t cells[2];
            fdt64_st(&cells[0], reconfig);
            fdt64_st(&cells[1], 4);
            if (fdt_appendprop(dt, node, "reg", cells, sizeof(cells)) < 0) {
                printf("FDT: couldn't append watchdog reconfig reg\n");
                continue;
            }
            int ret;
            if (has_names) {
                ret = fdt_appendprop_string(dt, node, "reg-names", "reconfig");
            } else {
                static const char names[] = "wdt\0reconfig";
                ret = fdt_setprop(dt, node, "reg-names", names, sizeof(names));
            }
            if (ret < 0) {
                fdt_setprop(dt, node, "reg", orig_reg, sizeof(orig_reg));
                printf("FDT: couldn't publish watchdog reg-names\n");
            } else {
                printf("FDT: published watchdog reconfig reg @ 0x%lx\n", reconfig);
            }
        }
    }
}

/*
 * An aura-try trial must boot the install its Stage 1 names. U-Boot picks the ESP from
 * /chosen/aurora,efi-system-partition; without it, it takes the first ESP with an EFI loader, which
 * on a disk with several installs is another system. A trial without the name refuses its payload,
 * and the trial path reboots into the configured Stage 2.
 */
static int dt_check_trial_esp(void)
{
    if (!aura_trial_enabled() || chip_id == T8152)
        return 0;
    int chosen = fdt_path_offset(dt, "/chosen");
    if (chosen >= 0 && fdt_getprop(dt, chosen, "aurora,efi-system-partition", NULL))
        return 0;
    printf("FDT: trial boot without aurora,efi-system-partition from Stage 1: not starting the "
           "next stage on a guessed ESP\n");
    return -1;
}

/*
 * Hibernation layout (T6040 and T8142 default in ESP Stage 2; T8103 target-DT gated in ESP
 * Stage 2; T6041 opt-in in ESP Stage 2 via config line hib=1).
 *
 * A hibernation image restores every page Linux saved to the frame it came from, so the boot that
 * resumes it must give Linux the same RAM and keep the same ranges from it. Without hib=1 they
 * move: iBoot picks where in a 32 MiB range it loads the boot object, in 16K steps, and what it
 * places after the object, Stage 1's heap with the staged Stage 2, and this stage's heap with the
 * device tree and the firmware buffers kboot reserves in it all follow, and so does the RAM between
 * them.
 *
 * With hib=1, everything from the start of RAM to a fixed end is kept from Linux, but the CTXR
 * exec window, which stays the OS's as without hib=1. The heap restarts at a fixed address. The
 * device tree Linux is started with is copied, as the last step before the handoff, into a 2 MiB
 * slot just below that heap: a kernel restored from an image was started with an earlier boot's
 * tree, and the slot is in the range the image does not save, so that kernel finds this boot's
 * tree at the address it was started with, and in it what moved (firmware segments such as the
 * AOP log). Linux maps at most 2 MiB of device tree. /chosen/aura,hibernate-layout holds the start
 * of RAM and the fixed end, /chosen/aura,hibernate-dt the slot.
 *
 * The slot is HIB_OBJECT_REGION above the 32 MiB aligned start of RAM on T6040,
 * HIB_T8103_OBJECT_REGION on T8103, and HIB_T8142_OBJECT_REGION on T8142. iBoot puts the boot
 * object 16 to 48 MiB above that on CTXR chips
 * (ctxr_exec.c: its first virtual address is 16 MiB into a 32 MiB block, and the slide moves it by
 * less than 32 MiB); the 28 placements seen on the J616s, rover and EL2 objects alike, were all in
 * that range, two of them at its lowest. The padded Stage 1 arms CTXR_D 146 MiB above its base,
 * iBoot places SEPFW, the boot arguments and the CTXR_A-C pages after it, and Stage 1's heap with
 * the staged Stage 2, then this stage's heap, follow: on the J616s EL2 boots this stage's heap was
 * 241 MiB above the object when the tree was allocated, so at most 289 MiB above the start for the
 * highest object. The T6040 slot leaves 31 MiB above that.
 *
 * On T8103 (M1), there is no CTXR execute window or padded Stage 1: iBoot's low carveouts end
 * below phys_base (~0x802078000), and Stage 1, SEPFW, Stage 2, and its initial heap all sit well
 * below lo + 192 MiB (where lo = ALIGN_UP(phys_base, 32 MiB) = 0x804000000). Placing the 2 MiB
 * device-tree slot at lo + 192 MiB with a 64 MiB slot-and-heap span keeps [phys_base, lo + 256 MiB)
 * contiguous from Linux, leaving headroom below the slot for U-Boot chains and direct boot= while
 * fitting both 8 GiB and 16 GiB T8103 SKUs. To preserve the existing default on T8103 kernels
 * without hibernation support, an ESP Stage 2 boot without an explicit hib=1 line enables the
 * T8103 layout only when the target device tree declares apple,wd1-hibernation-backstop on an
 * enabled watchdog node, and validates the placement against the ADT memory maps before reserving
 * the range.
 *
 * On T8142 (J815/J813), ADT carveout region-id-45 spans [lo, lo + 512 MiB), region-id-353 wraps
 * region-id-45 from phys_base, and region-id-46 starts at lo + 512 MiB. Placing the slot at
 * lo + 432 MiB with an 80 MiB heap span ends the kept range flush at region-id-45's upper bound
 * while leaving room below the slot for both the U-Boot chain and direct boot= (which stages the
 * kernel image and initramfs in heapblock before kboot_prepare_dt()). Region 45's exact extent is
 * checked against the ADT on every boot. Anything iBoot or aura placed that is not below the slot,
 * or a fixed range that meets a range iBoot or the firmware owns, refuses the layout: kboot says
 * why and boots without it, and Linux then refuses to hibernate.
 *
 * Where iBoot loads the object is not aura's to fix, and the CTXR exec window above aura's slot
 * moves with it. The restored kernel runs from the pages it was saved from, so hib=1 asks
 * ctxr_exec.c for the window every placement of the object arms, at the same address on every
 * boot, and a boot that can't have it gets no layout. This image (its spin tables and the S2R
 * mailbox) still moves with the object: Linux uses the release addresses only when it starts, and
 * a restored kernel reads the mailbox of the boot it runs on from the tree in the slot.
 */
#define HIB_RAM_ALIGN           SZ_32M
#define HIB_OBJECT_REGION       (320 * SZ_1M)
#define HIB_HEAP_SPAN           (128 * SZ_1M)
#define HIB_T8103_OBJECT_REGION (192 * SZ_1M)
#define HIB_T8103_HEAP_SPAN     (64 * SZ_1M)
#define HIB_T8142_OBJECT_REGION (432 * SZ_1M)
#define HIB_T8142_HEAP_SPAN     (80 * SZ_1M)
#define HIB_T8142_REGION45_SIZE (512 * SZ_1M)
#define HIB_DT_SLOT             (2 * SZ_1M)
/* What aura may still allocate after the last check, as in the rover layout */
#define HIB_HEAP_MARGIN (8 * SZ_1M)

static bool hib_requested, hib_explicit, hib_decided;
/* While the layout holds: the device tree slot, the heap above it, and the fixed end */
static u64 hib_dt_base, hib_heap_base, hib_heap_end;
/* The CTXR exec window inside the kept range, which the OS owns; empty without one */
static u64 hib_window_base, hib_window_end;

static bool hib_chip_uses_ctxr_window(void)
{
#ifdef ESP_STAGE2
    if (chip_id == T6041)
        return true;
#endif
    return chip_id == T6040 || chip_id == T8142;
}

static bool hib_chip_supported(void)
{
    return hib_chip_uses_ctxr_window() || chip_id == T8103;
}

void kboot_request_hibernate_layout(bool on)
{
    hib_requested = on;
    hib_explicit = true;
    /*
     * Only CTXR-confined chips with a known fixed layout (T6040 and T8142, plus opt-in T6041 in
     * ESP Stage 2) ask ctxr_exec.c for the fixed window; T8103 has no CTXR exec window and other
     * chips keep the window they always had.
     */
    ctxr_exec_request_fixed_window(on && hib_chip_uses_ctxr_window());
}

/*
 * Whether the target device tree declares T8103 hibernation support via an enabled watchdog node
 * carrying apple,wd1-hibernation-backstop.
 */
static bool hib_t8103_target_supported(const void *fdt)
{
    static const char *const compat[] = {"apple,t8103-wdt", "apple,wdt"};

    if (!fdt || fdt_check_header(fdt) != 0)
        return false;
    for (size_t i = 0; i < ARRAY_SIZE(compat); i++) {
        int node = -1;
        while ((node = fdt_node_offset_by_compatible(fdt, node, compat[i])) >= 0) {
            int status_len = 0;
            const char *status = fdt_getprop(fdt, node, "status", &status_len);
            if (status && (status_len <= 0 || status[status_len - 1] != '\0' ||
                           (strcmp(status, "okay") && strcmp(status, "ok"))))
                continue;
            if (fdt_getprop(fdt, node, "apple,wd1-hibernation-backstop", NULL))
                return true;
        }
    }
    return false;
}

#ifdef ESP_STAGE2
static bool hib_chip_default_on(void)
{
    return chip_id == T6040 || chip_id == T8142;
}

void kboot_request_hibernate_layout_default(void)
{
    if (hib_chip_default_on() || chip_id == T8103) {
        kboot_request_hibernate_layout(true);
        hib_explicit = false;
    }
}
#endif

/* Whether this boot may resume from a hibernation image (the hib=1 payload line). */
static bool hib_resume_boot;

void kboot_request_hibernate_resume_boot(bool on)
{
    hib_resume_boot = on;
    if (on)
        kboot_request_hibernate_layout(true);
}

bool kboot_hibernate_resume_boot(void)
{
    return hib_resume_boot;
}

/* Whether this boot publishes the fixed hibernation layout to Linux. */
bool kboot_hibernate_layout_requested(void)
{
    return hib_requested;
}

/* Whether [start, end) meets a range iBoot or the firmware owns, saying which. */
static bool hib_fixed_range_taken(u64 start, u64 end)
{
    static const enum ctxr_range ranges[] = {CTXR_RANGE_A, CTXR_RANGE_B, CTXR_RANGE_C,
                                             CTXR_RANGE_D, CTRR_RANGE_C, CTRR_RANGE_D};
    static const char *const maps[] = {"/chosen/memory-map", "/chosen/carveout-memory-map"};
    u64 a, b;
    int ro = memory_fw_ro_range(&a, &b);

    if (ro < 0 || (ro && a < end && b > start)) {
        printf("hib: the fixed range meets the firmware RO range\n");
        return true;
    }
    for (size_t i = 0; i < ARRAY_SIZE(ranges); i++) {
        if (ctxr_range(ranges[i], &a, &b) && a < end && b > start) {
            printf("hib: the fixed range meets CTXR/CTRR range %zu [0x%lx, 0x%lx)\n", i, a, b);
            return true;
        }
    }
    for (size_t i = 0; i < mcc_carveout_count; i++) {
        a = mcc_carveouts[i].base;
        b = a + mcc_carveouts[i].size;
        if (mcc_carveouts[i].size && b > a && a < end && b > start) {
            printf("hib: the fixed range meets MCC carveout [0x%lx, 0x%lx)\n", a, b);
            return true;
        }
    }
    for (size_t m = 0; m < ARRAY_SIZE(maps); m++) {
        int node = adt_path_offset(adt, maps[m]);

        if (node < 0) {
            printf("hib: ADT %s not found\n", maps[m]);
            return true;
        }
        ADT_FOREACH_PROPERTY(adt, node, prop)
        {
            u64 r[2];

            if (prop->size != sizeof(r))
                continue;
            memcpy(r, prop->value, sizeof(r));
            /*
             * Region 24 is the usable RAM itself; on CTXR chips region 45 is the one iBoot loads
             * the object in, and on T8142 region 353 wraps region 45 from the start of RAM.
             */
            if (!r[1] || r[0] > UINT64_MAX - r[1] ||
                (m && (!strcmp(prop->name, "region-id-24") ||
                       (hib_chip_uses_ctxr_window() && !strcmp(prop->name, "region-id-45")) ||
                       (chip_id == T8142 && !strcmp(prop->name, "region-id-353")))))
                continue;
            if (r[0] < end && r[0] + r[1] > start) {
                printf("hib: the fixed range meets ADT %s/%s [0x%lx, 0x%lx)\n", maps[m], prop->name,
                       r[0], r[0] + r[1]);
                return true;
            }
        }
    }
    return false;
}

/* Verify T8142's ADT carveout region-id-45 spans [lo, lo + 512 MiB) before using +432/+80 MiB. */
static const char *hib_t8142_region45(u64 lo)
{
    int node = adt_path_offset(adt, "/chosen/carveout-memory-map");

    if (node < 0)
        return "ADT /chosen/carveout-memory-map not found";
    ADT_FOREACH_PROPERTY(adt, node, prop)
    {
        u64 r[2];

        if (strcmp(prop->name, "region-id-45") != 0 || prop->size != sizeof(r))
            continue;
        memcpy(r, prop->value, sizeof(r));
        if (r[0] != lo || r[1] != HIB_T8142_REGION45_SIZE)
            return "T8142: ADT carveout region-id-45 does not match [lo, lo + 512 MiB)";
        return NULL;
    }
    return "T8142: ADT carveout region-id-45 not found";
}

/*
 * Validate T8103's fixed layout against the ADT memory maps: both maps must exist with valid
 * entries, and when region-id-24 (usable RAM) is present it must be well-formed and cover
 * [ram, top). Overlap of [base, top) with iBoot/firmware/carveout ranges is checked below by
 * hib_fixed_range_taken().
 */
static const char *hib_t8103_memory_map(u64 ram, u64 top)
{
    int mmap_node = adt_path_offset(adt, "/chosen/memory-map");
    int cmap_node = adt_path_offset(adt, "/chosen/carveout-memory-map");
    bool mmap_valid = false, cmap_valid = false;

    if (mmap_node < 0)
        return "ADT /chosen/memory-map not found";
    if (cmap_node < 0)
        return "ADT /chosen/carveout-memory-map not found";

    ADT_FOREACH_PROPERTY(adt, mmap_node, prop)
    {
        u64 r[2];

        if (prop->size != sizeof(r))
            continue;
        memcpy(r, prop->value, sizeof(r));
        if (!r[1] || r[0] > UINT64_MAX - r[1])
            continue;
        mmap_valid = true;
    }
    if (!mmap_valid)
        return "T8103: ADT /chosen/memory-map has no valid entries";

    ADT_FOREACH_PROPERTY(adt, cmap_node, prop)
    {
        u64 r[2];

        if (!strcmp(prop->name, "region-id-24")) {
            if (prop->size != sizeof(r))
                return "T8103: malformed ADT carveout region-id-24";
            memcpy(r, prop->value, sizeof(r));
            if (!r[1] || r[0] > UINT64_MAX - r[1] || r[0] > ram || r[0] + r[1] < top)
                return "T8103: ADT carveout region-id-24 does not cover the fixed layout";
            cmap_valid = true;
            continue;
        }
        if (prop->size != sizeof(r))
            continue;
        memcpy(r, prop->value, sizeof(r));
        if (!r[1] || r[0] > UINT64_MAX - r[1])
            continue;
        cmap_valid = true;
    }
    if (!cmap_valid)
        return "T8103: ADT /chosen/carveout-memory-map has no valid entries";
    return NULL;
}

/* Why this boot can't have the fixed layout, or NULL with it computed. Changes nothing. */
static const char *hib_layout_refused(u64 *slot, u64 *end, u64 *window, u64 *window_end)
{
    u64 ram = cur_boot_args.phys_base, size = cur_boot_args.mem_size;
    u64 lo, base, top, win = 0, win_size = 0;
    u64 region = HIB_OBJECT_REGION;
    u64 span = HIB_HEAP_SPAN;
    const char *why;

    if (!hib_chip_supported())
#ifdef ESP_STAGE2
        return "the fixed layout is only known for T6040, T6041, T8103, and T8142";
#else
        return "the fixed layout is only known for T6040, T8103, and T8142";
#endif
    if (chip_id == T8103) {
        region = HIB_T8103_OBJECT_REGION;
        span = HIB_T8103_HEAP_SPAN;
    } else if (chip_id == T8142) {
        region = HIB_T8142_OBJECT_REGION;
        span = HIB_T8142_HEAP_SPAN;
    }
    if (!size || ram > UINT64_MAX - size)
        return "invalid RAM extent";
    lo = ALIGN_UP(ram, HIB_RAM_ALIGN);
    if (lo < ram || lo - ram > size || size - (lo - ram) < region + span)
        return "too little RAM";
    base = lo + region;
    top = base + span;
    if (chip_id == T8142) {
        why = hib_t8142_region45(lo);
        if (why)
            return why;
    } else if (chip_id == T8103) {
        why = hib_t8103_memory_map(ram, top);
        if (why)
            return why;
    }
    if (ctxr_exec_window(&win, &win_size)) {
        if (!hib_chip_uses_ctxr_window())
            return "a CTXR exec window is not supported by this chip's fixed layout";
        if (win <= ram || win > base || win_size > base - win)
            return "the CTXR exec window is not below the fixed slot";
    }
    if (win_size && !ctxr_exec_window_is_fixed())
        return "the CTXR exec window is not at a fixed address";
    if ((u64)_base < ram || (u64)_end < (u64)_base || (u64)_end > base)
        return "aura is not below the fixed slot";
    if (boot_args_addr < ram || boot_args_addr > base - SZ_16K)
        return "boot_args is not below the fixed slot";
    if (cur_boot_args.top_of_kernel_data < ram || cur_boot_args.top_of_kernel_data > base)
        return "what iBoot and Stage 1 placed reaches the fixed slot";
    if (heapblock_high_water() < ram || heapblock_high_water() > base)
        return "the heap reaches the fixed slot";
    if (hib_fixed_range_taken(base, top))
        return "the fixed slot and heap meet a range iBoot or the firmware owns";
    *slot = base;
    *end = top;
    *window = win;
    *window_end = win + win_size;
    return NULL;
}

/*
 * Fix the layout, once a boot, before kboot_prepare_dt() allocates. When it can't, say why and
 * change nothing: the boot goes on without the layout, and Linux refuses to hibernate.
 */
static void kboot_decide_hibernate_layout(const void *fdt)
{
    u64 slot = 0, end = 0, win = 0, win_end = 0, heap = heapblock_high_water();
    const char *why;

    if (!hib_requested || hib_decided)
        return;
    hib_decided = true;

    if (chip_id == T8103 && !hib_explicit && !hib_t8103_target_supported(fdt)) {
        printf("hib: T8103 target device tree does not declare hibernation support; keeping "
               "default layout\n");
        return;
    }

    why = hib_layout_refused(&slot, &end, &win, &win_end);
    if (!why && !heapblock_raise_base(slot + HIB_DT_SLOT))
        why = "the heap reaches the fixed slot";
    if (why) {
        printf("hib: fixed layout refused: %s (RAM 0x%lx, aura 0x%lx..0x%lx, boot_args 0x%lx, "
               "top 0x%lx, heap 0x%lx); Linux will not hibernate this boot\n",
               why, cur_boot_args.phys_base, (u64)_base, (u64)_end, boot_args_addr,
               cur_boot_args.top_of_kernel_data, heap);
        return;
    }
    hib_dt_base = slot;
    hib_heap_base = slot + HIB_DT_SLOT;
    hib_heap_end = end;
    hib_window_base = win;
    hib_window_end = win_end;
    printf("hib: fixed layout: RAM 0x%lx..0x%lx kept from Linux, device tree slot 0x%lx, heap "
           "0x%lx..0x%lx (aura 0x%lx, top 0x%lx, heap was 0x%lx)\n",
           cur_boot_args.phys_base, end, slot, hib_heap_base, end, (u64)_base,
           cur_boot_args.top_of_kernel_data, heap);
    if (win_end > win)
        printf("hib: the OS keeps its CTXR exec window 0x%lx..0x%lx\n", win, win_end);
}

/* The layout no longer holds: take it out of the tree, so that Linux refuses to hibernate. */
static int kboot_withdraw_hibernate_layout(const char *why)
{
    static const char *const props[] = {"aura,hibernate-layout", "aura,hibernate-dt"};
    int node = fdt_path_offset(dt, "/chosen");

    printf("hib: fixed layout withdrawn: %s; Linux will not hibernate this boot\n", why);
    hib_dt_base = hib_heap_base = hib_heap_end = 0;
    if (node < 0)
        bail("FDT: /chosen not found to withdraw the hibernation layout\n");
    for (size_t i = 0; i < ARRAY_SIZE(props); i++) {
        int ret = fdt_delprop(dt, node, props[i]);
        if (ret && ret != -FDT_ERR_NOTFOUND)
            bail("FDT: couldn't remove chosen.%s\n", props[i]);
    }
    return 0;
}

/* Everything from the start of RAM to the fixed end, but the OS window. */
static int dt_reserve_hibernate_layout(void)
{
    u64 ram = cur_boot_args.phys_base;

    if (!hib_heap_end)
        return 0;
    if (hib_window_end > hib_window_base) {
        if (fdt_add_mem_rsv(dt, ram, hib_window_base - ram) ||
            fdt_add_mem_rsv(dt, hib_window_end, hib_heap_end - hib_window_end))
            bail("FDT: couldn't reserve the hibernation layout\n");
    } else if (fdt_add_mem_rsv(dt, ram, hib_heap_end - ram)) {
        bail("FDT: couldn't reserve the hibernation layout\n");
    }
    printf("FDT: hibernation layout, RAM 0x%lx..0x%lx kept from Linux\n", ram, hib_heap_end);
    return 0;
}

static int dt_set_hibernate_layout(int node)
{
    if (!hib_heap_end)
        return 0;

    fdt64_t layout[2] = {cpu_to_fdt64(cur_boot_args.phys_base), cpu_to_fdt64(hib_heap_end)};
    if (fdt_setprop(dt, node, "aura,hibernate-layout", layout, sizeof(layout)))
        bail("FDT: couldn't set chosen.aura,hibernate-layout\n");
    if (fdt_setprop_u64(dt, node, "aura,hibernate-dt", hib_dt_base))
        bail("FDT: couldn't set chosen.aura,hibernate-dt\n");
    return 0;
}

/*
 * The device tree Linux gets: with the layout, a copy in its fixed slot, made last so that nothing
 * writes the tree after it. NULL when the layout could not be withdrawn from the tree.
 */
static void *kboot_hibernate_handoff_dt(void)
{
    const char *why = NULL;
    u64 high_water = heapblock_high_water();
    u32 size;

    if (!hib_dt_base)
        return dt;
    size = fdt_totalsize(dt);
    if (size > HIB_DT_SLOT)
        why = "the device tree does not fit its slot";
    else if (high_water > hib_heap_end - HIB_HEAP_MARGIN)
        why = "the heap came within 8 MiB of the fixed end";
    if (why)
        return kboot_withdraw_hibernate_layout(why) ? NULL : dt;

    memcpy((void *)hib_dt_base, dt, size);
    dc_cvac_range((void *)hib_dt_base, size);
    sysop("dsb sy");
    printf("hib: device tree copied to its slot 0x%lx (%u bytes), heap high water 0x%lx of "
           "0x%lx..0x%lx\n",
           hib_dt_base, size, high_water, hib_heap_base, hib_heap_end);
    return (void *)hib_dt_base;
}

/* The hibernation slot's capacity when fdt is the tree copied there, else 0. */
static int kboot_hibernate_handoff_size(const void *fdt)
{
    return hib_dt_base && fdt == (const void *)hib_dt_base ? HIB_DT_SLOT : 0;
}

static int dt_set_chosen(void)
{

    int node = fdt_path_offset(dt, "/chosen");
    if (node < 0)
        bail("FDT: /chosen node not found in devtree\n");

    for (int i = 0; i < MAX_CHOSEN_PARAMS; i++) {
        if (!chosen_params[i][0])
            break;

        const char *name = chosen_params[i][0];
        const char *value = chosen_params[i][1];
        if (fdt_setprop(dt, node, name, value, strlen(value) + 1) < 0)
            bail("FDT: couldn't set chosen.%s property\n", name);
        printf("FDT: set chosen.%s\n", name);
    }

    if (dt_set_stdout_path(node))
        return -1;

    if (dt_set_ctxr_exec_window(node))
        return -1;

    if (dt_set_s2r_mailbox(node))
        return -1;

    if (dt_set_hibernate_layout(node))
        return -1;

    if (initrd_start && initrd_size) {
        if (fdt_setprop_u64(dt, node, "linux,initrd-start", (u64)initrd_start))
            bail("FDT: couldn't set chosen.linux,initrd-start property\n");

        u64 end = ((u64)initrd_start) + initrd_size;
        if (fdt_setprop_u64(dt, node, "linux,initrd-end", end))
            bail("FDT: couldn't set chosen.linux,initrd-end property\n");

        if (fdt_add_mem_rsv(dt, (u64)initrd_start, initrd_size))
            bail("FDT: couldn't add reservation for the initrd\n");

        printf("FDT: initrd at %p size 0x%lx\n", initrd_start, initrd_size);
    }

    if (dt_set_fb())
        return -1;

    node = fdt_path_offset(dt, "/chosen");
    if (node < 0)
        bail("FDT: /chosen node not found in devtree\n");

    if (is_mac) {
        if (fdt_setprop(dt, node, "aurora,iboot1-version", system_firmware.iboot,
                        strlen(system_firmware.iboot) + 1))
            bail("FDT: couldn't set aurora,iboot1-version\n");

        if (fdt_setprop(dt, node, "aurora,system-fw-version", system_firmware.string,
                        strlen(system_firmware.string) + 1))
            bail("FDT: couldn't set aurora,system-fw-version\n");
    }

    if (fdt_setprop(dt, node, "aurora,iboot2-version", os_firmware.iboot,
                    strlen(os_firmware.iboot) + 1))
        bail("FDT: couldn't set aurora,iboot2-version\n");

    if (fdt_setprop(dt, node, "aurora,os-fw-version", os_firmware.string,
                    strlen(os_firmware.string) + 1))
        bail("FDT: couldn't set aurora,os-fw-version\n");

    if (fdt_setprop(dt, node, "aurora,aura-stage2-version", aura_version, strlen(aura_version) + 1))
        bail("FDT: couldn't set aurora,aura-stage2-version\n");

    if (adt) {
        int anode = adt_path_offset(adt, "/chosen");
        if (anode >= 0) {
            u32 uuid_len = 0;
            const void *prop = adt_getprop(adt, anode, "apfs-preboot-uuid", &uuid_len);
            if (!prop)
                prop = adt_getprop(adt, anode, "boot-uuid", &uuid_len);

            if (prop && uuid_len > 0) {
                char uuid_str[37];
                if (uuid_len == 16) {
                    const u8 *b = prop;
                    snprintf(uuid_str, sizeof(uuid_str),
                             "%02x%02x%02x%02x-%02x%02x-%02x%02x-%02x%02x-%02x%02x%02x%02x%02x%02x",
                             b[0], b[1], b[2], b[3], b[4], b[5], b[6], b[7], b[8], b[9], b[10],
                             b[11], b[12], b[13], b[14], b[15]);
                    if (fdt_setprop(dt, node, "apfs-preboot-uuid", uuid_str, sizeof(uuid_str)) < 0)
                        printf("FDT: warning: couldn't set apfs-preboot-uuid\n");
                    else
                        printf("FDT: apfs-preboot-uuid = '%s'\n", uuid_str);
                } else if (uuid_len == 36 || uuid_len == 37) {
                    char str_buf[37];
                    memcpy(str_buf, prop, 36);
                    str_buf[36] = '\0';
                    if (fdt_setprop(dt, node, "apfs-preboot-uuid", str_buf, sizeof(str_buf)) < 0)
                        printf("FDT: warning: couldn't set apfs-preboot-uuid\n");
                    else
                        printf("FDT: apfs-preboot-uuid = '%s'\n", str_buf);
                }
            }
        }
    }

    /*
     * On M2 (T8112, T602x) and later SoCs, iBoot establishes hardware warm
     * registration of the Secure Enclave (SEP) and Touch ID sensor before
     * handoff. Querying the SEP ASC mailbox in aura desynchronizes this
     * state, causing the SEP firmware to refuse subsequent biometric commands.
     * M1 SoCs (T8103, T600x) rely on cold boot and do not have this restriction.
     */
    bool sep_warm_active =
        (chip_id != T8103 && chip_id != T6000 && chip_id != T6001 && chip_id != T6002);

    if (sep_warm_active) {
        printf("SEP: Preserving iBoot warm registration; seeding RNG from ADT\n");
        if (dt_set_rng_seed_adt(node))
            bail("FDT: couldn't set random seed");
    } else if (dt_set_rng_seed_sep(node)) {
        if (dt_set_rng_seed_adt(node))
            bail("FDT: couldn't set random seed");
    }

    return 0;
}

static int dt_set_speaker_safety(void)
{
    int chosen = fdt_path_offset(dt, "/chosen");
    if (chosen < 0)
        return -1;

    for (int node = fdt_first_subnode(dt, chosen); node >= 0;) {
        int next = fdt_next_subnode(dt, node);
        const char *name = fdt_get_name(dt, node, NULL);
        if ((!strncmp(name, "aurora-speaker-safety", 21) && (name[21] == 0 || name[21] == '@')) ||
            (!strncmp(name, "asahi-speaker-safety", 20) && (name[20] == 0 || name[20] == '@')))
            fdt_nop_node(dt, node);
        node = next;
    }

    static const struct {
        const char *adt_name;
        const char *dt_name;
    } words[] =
        {
            {"enabledChannels", "aurora,adt-enabled-channels"},
            {"historyChannels", "aurora,adt-history-channels"},
            {"supportedChannels", "aurora,adt-supported-channels"},
            {"safety-offset-seed-us", "aurora,adt-safety-offset-seed-us"},
        },
      longs[] = {
          {"speaker-cpms-bgd_100ms", "aurora,adt-speaker-cpms-bgd-100ms-raw"},
          {"speaker-cpms-bgd_1s", "aurora,adt-speaker-cpms-bgd-1s-raw"},
          {"speaker-cpms-bgd_inst", "aurora,adt-speaker-cpms-instant-raw"},
      };

    /*
     * The profile is published wherever /product/audio carries the speaker CPMS background
     * values (speaker-cpms-bgd_*), whatever the SoC or board. Without them the ADT describes no
     * such profile and none is published. With any of them, the acoustic ID and the whole set
     * above must be there: a partial profile stops the boot rather than publish half of it.
     */
    int audio = adt_path_offset(adt, "/product/audio");
    if (audio < 0)
        return 0;
    bool described = false;
    for (size_t i = 0; i < ARRAY_SIZE(longs); i++)
        described |= adt_getprop(adt, audio, longs[i].adt_name, NULL) != NULL;
    if (!described)
        return 0;

    u32 acoustic_id;
    if (ADT_GETPROP(adt, audio, "acoustic-id", &acoustic_id) != sizeof(acoustic_id))
        bail("ADT: incomplete speaker safety profile\n");
    u32 word_values[ARRAY_SIZE(words)];
    u64 long_values[ARRAY_SIZE(longs)];
    for (size_t i = 0; i < ARRAY_SIZE(words); i++)
        if (ADT_GETPROP(adt, audio, words[i].adt_name, &word_values[i]) != sizeof(u32))
            bail("ADT: incomplete speaker safety profile\n");
    for (size_t i = 0; i < ARRAY_SIZE(longs); i++)
        if (ADT_GETPROP(adt, audio, longs[i].adt_name, &long_values[i]) != sizeof(u64))
            bail("ADT: incomplete speaker safety profile\n");

    /*
     * J700 (acoustic ID 44) keeps the board compatible its binding names first; every
     * profile also carries the board-independent one.
     */
    static const char j700_compatible[] = "aurora,j700-speaker-safety\0aurora,adt-speaker-safety";
    static const char adt_compatible[] = "aurora,adt-speaker-safety";
    int node = fdt_add_subnode(dt, chosen, "aurora-speaker-safety");
    if (node < 0 ||
        (acoustic_id == 44
             ? fdt_setprop(dt, node, "compatible", j700_compatible, sizeof(j700_compatible))
             : fdt_setprop(dt, node, "compatible", adt_compatible, sizeof(adt_compatible))) ||
        fdt_setprop_u32(dt, node, "aurora,schema-version", 1) ||
        fdt_setprop_string(dt, node, "aurora,speaker-output-policy", "forbidden") ||
        fdt_setprop_string(dt, node, "aurora,cpms-value-encoding", "opaque-adt-u64") ||
        fdt_setprop_string(dt, node, "aurora,calibration-data-status", "not-provided") ||
        fdt_setprop_string(dt, node, "aurora,source", "adt:/product/audio") ||
        fdt_setprop_u32(dt, node, "aurora,adt-acoustic-id", acoustic_id))
        bail("FDT: could not create speaker safety profile\n");

    for (size_t i = 0; i < ARRAY_SIZE(words); i++)
        if (fdt_setprop_u32(dt, node, words[i].dt_name, word_values[i]))
            bail("FDT: could not set speaker safety profile\n");
    for (size_t i = 0; i < ARRAY_SIZE(longs); i++)
        if (fdt_setprop_u64(dt, node, longs[i].dt_name, long_values[i]))
            bail("FDT: could not set speaker safety profile\n");

    return 0;
}

static int dt_set_uboot_config(void)
{
    // return without modifying dt if no params are set
    if (!uboot_config[0][0])
        return 0;

    int root = fdt_path_offset(dt, "/");
    if (root < 0)
        bail("FDT: root node not found in devtree\n");

    int node = fdt_add_subnode(dt, root, "config");
    if (node < 0)
        bail("FDT: could not add /config node\n");

    for (int i = 0; i < MAX_UBOOT_CONFIGS; i++) {
        if (!uboot_config[i][0])
            break;

        const char *name = uboot_config[i][0];
        const char *value = uboot_config[i][1];
        if (fdt_setprop(dt, node, name, value, strlen(value) + 1) < 0)
            bail("FDT: couldn't set config.%s property\n", name);
        printf("FDT: /config/%s = '%s'\n", name, value);
    }

    return 0;
}

/* The MTE tag storage (kboot_mte.c): the initrd and the device tree must end below it. */
static int dt_set_mte_tag_storage(u64 dram_base, u64 dram_size, u64 ram_start, u64 *ram_end)
{
    u64 os_end = max((u64)dt + dt_bufsize, initrd_start ? (u64)initrd_start + initrd_size : 0);

    return kboot_mte_reserve(dt, os_end, dram_base, dram_size, ram_start, ram_end);
}

static int dt_set_memory(void)
{
    int anode = adt_path_offset(adt, "/chosen");

    if (anode < 0)
        bail("ADT: /chosen not found\n");

    u64 dram_base = 0, dram_size = 0;

    // iOS 12 and below seems to be missing a bunch of stuff...
    if (ADT_GETPROP(adt, anode, "dram-base", &dram_base) < 0) {
        printf("ADT: Failed to get dram-base\n");
        dram_base = 0x800000000;
    }

    if (ADT_GETPROP(adt, anode, "dram-size", &dram_size) < 0) {
        printf("ADT: Failed to get dram-size\n");
        dram_size = mem_size_actual;
    }

    // Tell the kernel our usable memory range. We cannot declare all of DRAM, and just reserve the
    // bottom and top, because the kernel would still map it (and just not use it), which breaks
    // ioremap (e.g. simplefb).

    u64 dram_min = cur_boot_args.phys_base;
    u64 dram_max = cur_boot_args.phys_base + cur_boot_args.mem_size;

    if (dt_set_mte_tag_storage(dram_base, dram_size, dram_min, &dram_max))
        return -1;

    printf("FDT: DRAM at 0x%lx size 0x%lx\n", dram_base, dram_size);
    printf("FDT: Usable memory is 0x%lx..0x%lx (0x%lx)\n", dram_min, dram_max, dram_max - dram_min);

    struct {
        fdt64_t start;
        fdt64_t size;
    } memreg[MAX_MEM_REGIONS] = {{cpu_to_fdt64(dram_min), cpu_to_fdt64(dram_max - dram_min)}};
    int num_regions = 1;

    int resv_node = fdt_path_offset(dt, "/reserved-memory");
    if (resv_node < 0) {
        printf("FDT: '/reserved-memory' not found\n");
    } else {
        int node;

        /* Find all reserved memory nodes */
        fdt_for_each_subnode(node, dt, resv_node)
        {
            const char *name = fdt_get_name(dt, node, NULL);
            const char *status = fdt_getprop(dt, node, "status", NULL);
            if (status && !strcmp(status, "disabled"))
                continue;

            if (fdt_getprop(dt, node, "no-map", NULL))
                continue;

            const fdt64_t *reg = fdt_getprop(dt, node, "reg", NULL);
            if (!reg)
                continue;

            u64 resv_start = fdt64_ld(&reg[0]);
            u64 resv_len = fdt64_ld(&reg[1]);
            u64 resv_end = resv_start + resv_len;

            if (resv_start < dram_min) {
                if (resv_end > dram_min) {
                    bail("FDT: reserved-memory node %s intersects start of RAM (%lx..%lx "
                         "%lx..%lx)\n",
                         name, resv_start, resv_end, dram_min, dram_max);
                }
            } else if (resv_end > dram_max) {
                if (resv_start < dram_max) {
                    bail("FDT: reserved-memory node %s intersects end of RAM (%lx..%lx %lx..%lx)\n",
                         name, resv_start, resv_end, dram_min, dram_max);
                }
            } else {
                continue;
            }

            if ((resv_start | resv_len) & (get_page_size() - 1)) {
                bail("FDT: reserved-memory node %s not page-aligned, ignoring (%lx..%lx)\n", name,
                     resv_start, resv_end);
                continue;
            }

            printf("FDT: Adding reserved-memory node %s (%lx..%lx) to RAM map\n", name, resv_start,
                   resv_end);

            if (num_regions >= MAX_MEM_REGIONS) {
                bail("FDT: Out of memory regions for reserved-memory\n");
            }

            memreg[num_regions].start = cpu_to_fdt64(resv_start);
            memreg[num_regions++].size = cpu_to_fdt64(resv_len);
        }
    }

    int node = fdt_path_offset(dt, "/memory");
    if (node < 0)
        bail("FDT: /memory node not found in devtree\n");

    if (fdt_setprop(dt, node, "reg", memreg, sizeof(memreg[0]) * num_regions))
        bail("FDT: couldn't set memory.reg property\n");

    return 0;
}

static int dt_reserve_bootloader_handoff(void)
{
    int node;

    while ((node = fdt_node_offset_by_compatible(
                dt, -1, "linux-enablement-mac,resident-bootloader")) >= 0) {
        int len;
        const fdt64_t *reg = fdt_getprop(dt, node, "reg", &len);
        if (!reg || len != 2 * (int)sizeof(*reg)) {
            printf("FDT: invalid resident bootloader range on %s\n", fdt_get_name(dt, node, NULL));
            return -1;
        }

        u64 start = fdt64_ld(&reg[0]);
        u64 size = fdt64_ld(&reg[1]);
        if (!size || (start | size) & (SZ_16K - 1)) {
            printf("FDT: unaligned resident bootloader range on %s\n",
                   fdt_get_name(dt, node, NULL));
            return -1;
        }

        /* Whatever lives in this range is in the way of the kernel the window has to hold. */
        if (in_exec_window(start, size)) {
            printf("FDT: bootloader handoff 0x%lx..0x%lx overlaps the CTXR exec window\n", start,
                   start + size);
            return -1;
        }

        if (fdt_add_mem_rsv(dt, start, size))
            return -1;

        printf("FDT: reserved described bootloader handoff 0x%lx..0x%lx\n", start, start + size);

        /*
         * This node is packaging metadata, not an OS reserved-memory region.
         * In particular it may cover the running kernel and initramfs, so a
         * no-map property would make the handoff image itself inaccessible.
         * Consume it after promoting the range to the FDT reservation map.
         */
        if (fdt_del_node(dt, node))
            return -1;
    }

    return 0;
}

static int dt_set_serial_number(void)
{

    int fdt_root = fdt_path_offset(dt, "/");
    int adt_root = adt_path_offset(adt, "/");

    if (fdt_root < 0)
        bail("FDT: could not open a handle to FDT root.\n");
    if (adt_root < 0)
        bail("ADT: could not open a handle to ADT root.\n");

    u32 sn_len;
    const char *serial_number = adt_getprop(adt, adt_root, "serial-number", &sn_len);
    if (fdt_setprop_string(dt, fdt_root, "serial-number", serial_number))
        bail("FDT: unable to set device serial number!\n");
    printf("FDT: reporting device serial number: %s\n", serial_number);

    return 0;
}

/*
 * SMBIOS values for U-Boot's sysinfo-smbios driver, which builds the firmware tables Linux reads
 * (/sys/firmware/dmi, dmidecode, systemd-hostnamed, udev's memory properties). Everything comes
 * from the ADT and the device tree, so it holds for every machine without a per-model table.
 */

/* SMBIOS 3.7 values used below */
#define SMBIOS_PROCESSOR_TYPE_CENTRAL  0x03
#define SMBIOS_PROCESSOR_FAMILY_EXT    0xfe
#define SMBIOS_PROCESSOR_FAMILY2_ARMV8 0x101
#define SMBIOS_PROCESSOR_FAMILY2_ARMV9 0x102
#define SMBIOS_PROCESSOR_STATUS_OK     0x41 /* socket populated, CPU enabled */
#define SMBIOS_PROCESSOR_UPGRADE_NONE  0x06
#define SMBIOS_MA_LOCATION_BOARD       0x03
#define SMBIOS_MA_USE_SYSTEM           0x03
#define SMBIOS_MA_ERRCORR_NONE         0x03
#define SMBIOS_MD_FF_ROW_OF_CHIPS      0x0b
#define SMBIOS_MD_TD_SYNCHRONOUS       0x0080
#define SMBIOS_MD_TECH_DRAM            0x03
#define SMBIOS_MD_OPMC_VOLATILE        0x0008
#define SMBIOS_BOARD_FEATURE_HOSTING   0x01
#define SMBIOS_BOARD_TYPE_MOTHERBOARD  0x0a
#define SMBIOS_STATE_SAFE              0x03
#define SMBIOS_SECURITY_NONE           0x03
#define SMBIOS_PROCESSOR_EXEC_PROTECT  0x0020
#define SMBIOS_PROCESSOR_VIRT          0x0040
#define SMBIOS_PROCESSOR_POWER_CONTROL 0x0080
#define SMBIOS_CACHE_L2_CONFIG         0x0381 /* level 2, enabled, internal, mode unknown */
#define SMBIOS_CACHE_UNKNOWN           0x02
#define SMBIOS_CACHE_SRAM_UNKNOWN      0x0002
#define SMBIOS_CACHE_TYPE_UNIFIED      0x05
#define SMBIOS_FW_STATE_ENABLED        0x04
#define SMBIOS_FW_UPDATABLE            0x0001 /* can be updated by software */

/* An ADT string property, or NULL if it is absent or empty. Values may be NUL padded. */
static const char *adt_string(int node, const char *name)
{
    u32 len;
    const char *s = adt_getprop(adt, node, name, &len);

    if (!s || !len || !s[0] || !memchr(s, 0, len))
        return NULL;
    return s;
}

static int dt_smbios_node(int parent, const char *name)
{
    int node = fdt_subnode_offset(dt, parent, name);

    if (node >= 0)
        return node;
    return fdt_add_subnode(dt, parent, name);
}

/* SMBIOS Memory Device type for the ADT's /chosen dram-type */
static u32 smbios_memory_type(const char *dram_type)
{
    if (!dram_type)
        return 0x02; /* Unknown */
    if (!strncmp(dram_type, "LPDDR5", 6))
        return 0x23;
    if (!strncmp(dram_type, "LPDDR4", 6))
        return 0x1e;
    if (!strncmp(dram_type, "LPDDR3", 6))
        return 0x1d;
    return 0x01; /* Other */
}

/*
 * Cores and their highest frequency, from the CPU nodes left after dt_set_cpus() and the OPP
 * tables they point at.
 */
static void dt_cpu_summary(u32 *cores, u32 *max_mhz)
{
    int cpus = fdt_path_offset(dt, "/cpus");
    int node;
    u64 max_hz = 0;

    *cores = 0;
    *max_mhz = 0;
    if (cpus < 0)
        return;

    fdt_for_each_subnode(node, dt, cpus)
    {
        const char *type = fdt_getprop(dt, node, "device_type", NULL);
        const char *status = fdt_getprop(dt, node, "status", NULL);
        const fdt32_t *opp_ph;
        int opp, entry;

        if (!type || strcmp(type, "cpu"))
            continue;
        if (status && strcmp(status, "okay") && strcmp(status, "ok"))
            continue;
        (*cores)++;

        opp_ph = fdt_getprop(dt, node, "operating-points-v2", NULL);
        if (!opp_ph)
            continue;
        opp = fdt_node_offset_by_phandle(dt, fdt32_ld(opp_ph));
        if (opp < 0)
            continue;
        fdt_for_each_subnode(entry, dt, opp)
        {
            int len;
            const fdt32_t *hz = fdt_getprop(dt, entry, "opp-hz", &len);
            u64 val;

            if (!hz || len < 4)
                continue;
            val = len >= 8 ? fdt64_ld((const fdt64_t *)hz) : fdt32_ld(hz);
            if (val > max_hz)
                max_hz = val;
        }
    }

    *max_mhz = max_hz / 1000000;
}

/* An ADT property holding a NUL padded string of known size, copied into buf */
static const char *adt_padded_string(int node, const char *name, char *buf, size_t size)
{
    u32 len;
    const char *s = adt_getprop(adt, node, name, &len);
    size_t n;

    if (!s || !len)
        return NULL;
    n = strnlen(s, min((size_t)len, size - 1));
    if (!n)
        return NULL;
    memcpy(buf, s, n);
    buf[n] = 0;
    return buf;
}

/* The highest data rate of the DRAM's operating points (apple,data-rate), in MT/s */
static u32 dt_dram_data_rate(void)
{
    int opp = fdt_node_offset_by_compatible(dt, -1, "operating-points-v2-apple-dram");
    int entry;
    u64 max_rate = 0;

    if (opp < 0)
        return 0;
    fdt_for_each_subnode(entry, dt, opp)
    {
        int len;
        const fdt64_t *rate = fdt_getprop(dt, entry, "apple,data-rate", &len);

        if (rate && len == 8 && fdt64_ld(rate) > max_rate)
            max_rate = fdt64_ld(rate);
    }
    return (max_rate + 500000) / 1000000;
}

/*
 * The CPUs' L2 caches from the device tree: their total size in KiB, and a description of the
 * instances, e.g. "L2 Cache (2x 16 MiB, 1x 4 MiB)". The caches of the clusters differ, and an
 * SMBIOS processor links one L2 structure, so it describes them together.
 */
static u32 dt_l2_summary(char *desc, size_t size)
{
    int cpus = fdt_path_offset(dt, "/cpus");
    u32 phandles[16], sizes[16], n = 0, total = 0;
    int node;

    if (cpus < 0)
        return 0;
    fdt_for_each_subnode(node, dt, cpus)
    {
        const char *type = fdt_getprop(dt, node, "device_type", NULL);
        const fdt32_t *next = fdt_getprop(dt, node, "next-level-cache", NULL);
        int cache, len;
        u32 ph, i;

        if (!type || strcmp(type, "cpu") || !next)
            continue;
        ph = fdt32_ld(next);
        for (i = 0; i < n && phandles[i] != ph; i++)
            ;
        if (i < n || n == ARRAY_SIZE(phandles))
            continue;
        cache = fdt_node_offset_by_phandle(dt, ph);
        if (cache < 0)
            continue;
        const fdt32_t *level = fdt_getprop(dt, cache, "cache-level", &len);
        const fdt32_t *bytes = fdt_getprop(dt, cache, "cache-size", &len);
        if (!level || fdt32_ld(level) != 2 || !bytes)
            continue;
        phandles[n] = ph;
        sizes[n++] = fdt32_ld(bytes) >> 10;
        total += fdt32_ld(bytes) >> 10;
    }
    if (!total)
        return 0;

    /* Group equal sizes, largest first */
    size_t pos = snprintf(desc, size, "L2 Cache (");
    for (u32 done = 0; done < n;) {
        u32 big = 0, count = 0;
        for (u32 i = 0; i < n; i++)
            if (sizes[i] > big)
                big = sizes[i];
        for (u32 i = 0; i < n; i++)
            if (sizes[i] == big) {
                sizes[i] = 0;
                count++;
            }
        done += count;
        if (pos < size)
            pos += snprintf(desc + pos, size - pos, "%s%ux %u %s", pos > 10 ? ", " : "", count,
                            big >= 1024 ? big / 1024 : big, big >= 1024 ? "MiB" : "KiB");
    }
    if (pos < size)
        snprintf(desc + pos, size - pos, ")");
    return total;
}

/* An SMBIOS cache size word: KiB, or 64 KiB units with bit 15 set when that does not fit */
static u32 smbios_cache_size16(u32 kib)
{
    if (kib < 0x8000)
        return kib;
    if (kib / 64 < 0x8000)
        return 0x8000 | (kib / 64);
    return 0xffff;
}

/* "2024" or "Nov 2024": the release date Apple and the device trees end a product name with */
static bool smbios_is_date(const char *s, size_t n)
{
    static const char months[] = "JanFebMarAprMayJunJulAugSepOctNovDec";

    if (n == 8 && s[3] == ' ') {
        bool month = false;
        for (size_t i = 0; i < 36; i += 3)
            if (!strncmp(s, months + i, 3))
                month = true;
        if (!month)
            return false;
        s += 4;
        n = 4;
    }
    if (n != 4)
        return false;
    for (size_t i = 0; i < 4; i++)
        if (s[i] < '0' || s[i] > '9')
            return false;
    return true;
}

/*
 * The product name without its release date: "MacBook Pro (16-inch, M4 Pro, Nov 2024)" becomes
 * "MacBook Pro (16-inch, M4 Pro)", "Mac mini (2023)" becomes "Mac mini". When chip is given and a
 * date went, the chip takes its place, for names that carry a year instead of the chip:
 * "MacBook Pro (16-inch, 2021)" with "M1 Pro" becomes "MacBook Pro (16-inch, M1 Pro)".
 */
static void smbios_product_name(const char *in, const char *chip, char *out, size_t size)
{
    size_t len = strlen(in);
    const char *open = strrchr(in, '(');

    snprintf(out, size, "%s", in);
    if (!len || in[len - 1] != ')' || !open)
        return;

    /* The last item in the parentheses */
    const char *item = open + 1;
    for (const char *c = open + 1; c < in + len - 1; c++)
        if (c[0] == ',' && c[1] == ' ')
            item = c + 2;
    if (!smbios_is_date(item, in + len - 1 - item))
        return;
    /* A name that already carries the chip does not take it twice */
    if (chip && strstr(in, chip) && strstr(in, chip) < item)
        chip = NULL;

    if (item == open + 1) {
        /* Only the date in the parentheses: drop them and the space before */
        size_t keep = open - in;
        while (keep && in[keep - 1] == ' ')
            keep--;
        if (chip)
            snprintf(out, size, "%.*s (%s)", (int)keep, in, chip);
        else
            snprintf(out, size, "%.*s", (int)keep, in);
    } else {
        size_t keep = item - 2 - in;
        if (chip)
            snprintf(out, size, "%.*s, %s)", (int)keep, in, chip);
        else
            snprintf(out, size, "%.*s)", (int)keep, in);
    }
}

static int dt_set_smbios(void)
{
    int fdt_root = fdt_path_offset(dt, "/");
    int adt_root = adt_path_offset(adt, "/");
    int adt_product = adt_path_offset(adt, "/product");
    int adt_chosen = adt_path_offset(adt, "/chosen");
    int len, node, smbios_node;
    char buf[160];

    if (fdt_root < 0)
        bail("FDT: could not open a handle to FDT root.\n");
    if (adt_root < 0)
        bail("ADT: could not open a handle to ADT root.\n");

    node = dt_smbios_node(fdt_root, "smbios");
    if (node < 0)
        bail("FDT: failed to add node 'smbios' to  '/'\n");
    fdt_setprop_string(dt, node, "compatible", "u-boot,sysinfo-smbios");

    smbios_node = dt_smbios_node(node, "smbios");
    if (smbios_node < 0)
        bail("FDT: failed to add node 'smbios' to  '/smbios'\n");

    const char *manuf = adt_string(adt_root, "manufacturer");
    if (!manuf)
        bail("ADT: failed to get manufacturer property\n");
    /* The identifier, e.g. "Mac16,7" */
    const char *model = adt_string(adt_root, "model");
    if (!model)
        bail("ADT: failed to get model property\n");
    const char *serial = adt_string(adt_root, "serial-number");
    if (!serial)
        bail("ADT: failed to get serial-number property\n");
    /* Apple's name for the product, e.g. "MacBook Pro (16-inch, 2024)" */
    const char *product_name = adt_product >= 0 ? adt_string(adt_product, "product-name") : NULL;
    /* The chip, e.g. "Apple M4 Pro" */
    const char *soc_name = adt_product >= 0 ? adt_string(adt_product, "product-soc-name") : NULL;

    /*
     * Product Name: the device tree's model without the brand and the release date, which names
     * the machine with its chip, e.g. "MacBook Pro (16-inch, M4 Pro)". Without a model, Apple's
     * product name with the chip in place of the year. The identifier ("Mac16,7") is the SKU
     * Number.
     */
    const char *dt_model = fdt_getprop(dt, fdt_root, "model", &len);
    char name_buf[96];
    const char *name = NULL;
    if (dt_model && len > 1 && memchr(dt_model, 0, len)) {
        const char *space = strchr(manuf, ' ');
        size_t brand = space ? (size_t)(space - manuf) : strlen(manuf);
        const char *model_name = dt_model;
        if (!strncmp(model_name, manuf, brand) && model_name[brand] == ' ')
            model_name += brand + 1;
        smbios_product_name(model_name, NULL, name_buf, sizeof(name_buf));
        name = name_buf;
    } else if (product_name) {
        const char *chip = soc_name;
        if (chip && !strncmp(chip, "Apple ", 6))
            chip += 6;
        smbios_product_name(product_name, chip, name_buf, sizeof(name_buf));
        name = name_buf;
    }

    /*
     * Platform firmware: aura and U-Boot together. U-Boot appends its own version to this one
     * ("aura <version> / U-Boot <version>").
     */
    node = dt_smbios_node(smbios_node, "bios");
    if (node < 0)
        bail("FDT: failed to add node 'bios' to  '/smbios'\n");
    fdt_setprop_string(dt, node, "vendor", "Aurora Silicon");
    snprintf(buf, sizeof(buf), "aura %s", aura_version);
    fdt_setprop_string(dt, node, "version", buf);

    node = dt_smbios_node(smbios_node, "system");
    if (node < 0)
        bail("FDT: failed to add node 'system' to  '/smbios'\n");
    fdt_setprop_string(dt, node, "manufacturer", manuf);
    fdt_setprop_string(dt, node, "product", name ? name : model);
    fdt_setprop_string(dt, node, "sku", model);
    fdt_setprop_string(dt, node, "serial", serial);
    /* Version: the regulatory model number, e.g. "A2681", the hardware revision Apple marks */
    char regulatory[16];
    if (adt_padded_string(adt_root, "regulatory-model-number", regulatory, sizeof(regulatory)))
        fdt_setprop_string(dt, node, "version", regulatory);
    else
        regulatory[0] = 0;
    /* UUID: the platform UUID macOS shows as the Hardware UUID */
    u8 uuid[16];
    if (!rust_platform_uuid(uuid)) {
        snprintf(buf, sizeof(buf),
                 "%02x%02x%02x%02x-%02x%02x-%02x%02x-%02x%02x-%02x%02x%02x%02x%02x%02x", uuid[0],
                 uuid[1], uuid[2], uuid[3], uuid[4], uuid[5], uuid[6], uuid[7], uuid[8], uuid[9],
                 uuid[10], uuid[11], uuid[12], uuid[13], uuid[14], uuid[15]);
        fdt_setprop_string(dt, node, "uuid", buf);
    }
    /* Family: the product line, Apple's product name up to its details, e.g. "MacBook Pro" */
    if (product_name) {
        const char *paren = strchr(product_name, '(');
        size_t n = paren ? (size_t)(paren - product_name) : strlen(product_name);
        while (n && product_name[n - 1] == ' ')
            n--;
        if (n && n < sizeof(buf)) {
            memcpy(buf, product_name, n);
            buf[n] = 0;
            fdt_setprop_string(dt, node, "family", buf);
        }
    }

    node = dt_smbios_node(smbios_node, "baseboard");
    if (node < 0)
        bail("FDT: failed to add node 'baseboard' to  '/smbios'\n");
    fdt_setprop_string(dt, node, "manufacturer", manuf);
    const char *target_type = adt_string(adt_root, "target-type");
    if (!target_type)
        bail("ADT: failed to get target-type property\n");
    fdt_setprop_string(dt, node, "product", target_type);
    const char *mlb_serial = adt_string(adt_root, "mlb-serial-number");
    if (mlb_serial)
        fdt_setprop_string(dt, node, "serial", mlb_serial);
    fdt_setprop_u32(dt, node, "feature-flags", SMBIOS_BOARD_FEATURE_HOSTING);
    fdt_setprop_u32(dt, node, "board-type", SMBIOS_BOARD_TYPE_MOTHERBOARD);

    node = dt_smbios_node(smbios_node, "chassis");
    if (node < 0)
        bail("FDT: failed to add node 'chassis' to  '/smbios'\n");
    fdt_setprop_string(dt, node, "manufacturer", manuf);
    u32 enclosure = 0x02;
    const char *chassis_type = fdt_getprop(dt, fdt_root, "chassis-type", &len);
    if (chassis_type) {
        if (!strcmp(chassis_type, "desktop"))
            enclosure = 0x03;
        else if (!strcmp(chassis_type, "laptop"))
            enclosure = 0x09;
        else if (!strcmp(chassis_type, "all-in-one"))
            enclosure = 0x0d;
        else if (!strcmp(chassis_type, "server"))
            enclosure = 0x11;
    }
    fdt_setprop_u32(dt, node, "chassis-type", enclosure);
    if (regulatory[0])
        fdt_setprop_string(dt, node, "version", regulatory);
    fdt_setprop_string(dt, node, "serial", serial);
    /* SKU Number: the part number Apple sells the machine as, e.g. "MLY13X/A" */
    char part[16], region[8];
    if (adt_padded_string(adt_root, "model-number", part, sizeof(part))) {
        if (adt_padded_string(adt_root, "region-info", region, sizeof(region)))
            snprintf(buf, sizeof(buf), "%s%s", part, region);
        else
            snprintf(buf, sizeof(buf), "%s", part);
        fdt_setprop_string(dt, node, "sku", buf);
    }
    /* It booted, and nothing in a Mac reports a chassis intrusion or lock */
    fdt_setprop_u32(dt, node, "bootup-state", SMBIOS_STATE_SAFE);
    fdt_setprop_u32(dt, node, "security-status", SMBIOS_SECURITY_NONE);

    /* Processor: the SoC as one package, with all of its cores */
    u32 cores, max_mhz;
    dt_cpu_summary(&cores, &max_mhz);

    node = dt_smbios_node(smbios_node, "processor");
    if (node < 0)
        bail("FDT: failed to add node 'processor' to  '/smbios'\n");
    fdt_setprop_string(dt, node, "socket-design", "SoC");
    fdt_setprop_u32(dt, node, "processor-type", SMBIOS_PROCESSOR_TYPE_CENTRAL);
    fdt_setprop_u32(dt, node, "family", SMBIOS_PROCESSOR_FAMILY_EXT);
    /* SME is an Armv9 feature: M4 and later implement Armv9, earlier chips Armv8 */
    fdt_setprop_u32(dt, node, "family2",
                    FIELD_GET(ID_AA64PFR1_SME, mrs(SYS_ID_AA64PFR1_EL1))
                        ? SMBIOS_PROCESSOR_FAMILY2_ARMV9
                        : SMBIOS_PROCESSOR_FAMILY2_ARMV8);
    fdt_setprop_string(dt, node, "manufacturer", manuf);
    if (soc_name)
        fdt_setprop_string(dt, node, "version", soc_name);
    fdt_setprop_u32(dt, node, "processor-status", SMBIOS_PROCESSOR_STATUS_OK);
    fdt_setprop_u32(dt, node, "upgrade", SMBIOS_PROCESSOR_UPGRADE_NONE);
    if (max_mhz) {
        fdt_setprop_u32(dt, node, "max-speed", max_mhz);
        fdt_setprop_u32(dt, node, "current-speed", max_mhz);
    }
    if (cores) {
        fdt_setprop_u32(dt, node, "core-count", cores);
        fdt_setprop_u32(dt, node, "core-enabled", cores);
        fdt_setprop_u32(dt, node, "thread-count", cores);
        fdt_setprop_u32(dt, node, "thread-enabled", cores);
    }
    /* The SoC's reference clock */
    int refclk = fdt_path_offset(dt, "/clock-ref");
    const fdt32_t *refhz = refclk >= 0 ? fdt_getprop(dt, refclk, "clock-frequency", &len) : NULL;
    if (refhz && len == 4)
        fdt_setprop_u32(dt, node, "external-clock", fdt32_ld(refhz) / 1000000);
    /* Part Number: the SoC, e.g. "T6040" */
    char platform[16];
    if (adt_padded_string(adt_root, "platform-name", platform, sizeof(platform))) {
        for (char *c = platform; *c; c++)
            if (*c >= 'a' && *c <= 'z')
                *c -= 'a' - 'A';
        fdt_setprop_string(dt, node, "part-number", platform);
    }
    /*
     * Added to what U-Boot reads from the CPU: execute protection (Armv8 XN), hardware
     * virtualization when aura runs at EL2, and frequency control when the CPUs have OPPs.
     */
    fdt_setprop_u32(dt, node, "characteristics",
                    SMBIOS_PROCESSOR_EXEC_PROTECT | (in_el2() ? SMBIOS_PROCESSOR_VIRT : 0) |
                        (max_mhz ? SMBIOS_PROCESSOR_POWER_CONTROL : 0));

    /* Caches: the L2s the device tree describes (the cores do not report their geometry) */
    char l2_desc[64];
    u32 l2_kib = dt_l2_summary(l2_desc, sizeof(l2_desc));
    if (l2_kib) {
        int cache = dt_smbios_node(smbios_node, "cache");
        if (cache < 0 || (node = dt_smbios_node(cache, "l2-cache")) < 0)
            bail("FDT: failed to add node 'cache' to  '/smbios'\n");
        fdt_setprop_string(dt, node, "socket-design", l2_desc);
        fdt_setprop_u32(dt, node, "config", SMBIOS_CACHE_L2_CONFIG);
        fdt_setprop_u32(dt, node, "max-size", smbios_cache_size16(l2_kib));
        fdt_setprop_u32(dt, node, "installed-size", smbios_cache_size16(l2_kib));
        fdt_setprop_u32(dt, node, "max-size2", l2_kib);
        fdt_setprop_u32(dt, node, "installed-size2", l2_kib);
        fdt_setprop_u32(dt, node, "supported-sram-type", SMBIOS_CACHE_SRAM_UNKNOWN);
        fdt_setprop_u32(dt, node, "current-sram-type", SMBIOS_CACHE_SRAM_UNKNOWN);
        fdt_setprop_u32(dt, node, "error-correction-type", SMBIOS_CACHE_UNKNOWN);
        fdt_setprop_u32(dt, node, "system-cache-type", SMBIOS_CACHE_TYPE_UNIFIED);
        fdt_setprop_u32(dt, node, "associativity", SMBIOS_CACHE_UNKNOWN);
    }

    /* No expansion slots: the PCIe links go to built-in devices */
    if (dt_smbios_node(smbios_node, "system-slot") < 0)
        bail("FDT: failed to add node 'system-slot' to  '/smbios'\n");

    /*
     * Memory: the installed DRAM as the ADT gives it, before any carve-out, as one array with
     * one device, since it sits on the SoC package.
     */
    u64 dram_base, dram_size;
    if (adt_chosen < 0 || ADT_GETPROP(adt, adt_chosen, "dram-base", &dram_base) != sizeof(u64) ||
        ADT_GETPROP(adt, adt_chosen, "dram-size", &dram_size) != sizeof(u64) || !dram_size) {
        printf("ADT: no DRAM size, leaving SMBIOS memory out\n");
        return 0;
    }
    const char *dram_type = adt_string(adt_chosen, "dram-type");
    const char *dram_vendor = adt_string(adt_chosen, "dram-vendor");
    u64 dram_kib = dram_size >> 10, dram_mib = dram_size >> 20;

    int mem = dt_smbios_node(smbios_node, "memory-array");
    if (mem < 0 || (node = dt_smbios_node(mem, "dram")) < 0)
        bail("FDT: failed to add node 'memory-array' to  '/smbios'\n");
    fdt_setprop_u32(dt, node, "location", SMBIOS_MA_LOCATION_BOARD);
    fdt_setprop_u32(dt, node, "use", SMBIOS_MA_USE_SYSTEM);
    fdt_setprop_u32(dt, node, "memory-error-correction", SMBIOS_MA_ERRCORR_NONE);
    if (dram_kib < 0x80000000) {
        fdt_setprop_u32(dt, node, "maximum-capacity", dram_kib);
    } else {
        fdt_setprop_u32(dt, node, "maximum-capacity", 0x80000000);
        fdt_setprop_u64(dt, node, "extended-maximum-capacity", dram_size);
    }
    fdt_setprop_u32(dt, node, "number-of-memory-devices", 1);

    mem = dt_smbios_node(smbios_node, "memory-device");
    if (mem < 0 || (node = dt_smbios_node(mem, "dram")) < 0)
        bail("FDT: failed to add node 'memory-device' to  '/smbios'\n");
    if (dram_mib < 0x7fff) {
        fdt_setprop_u32(dt, node, "size", dram_mib);
    } else {
        fdt_setprop_u32(dt, node, "size", 0x7fff);
        fdt_setprop_u32(dt, node, "extended-size", dram_mib);
    }
    fdt_setprop_u32(dt, node, "form-factor", SMBIOS_MD_FF_ROW_OF_CHIPS);
    fdt_setprop_u32(dt, node, "memory-type", smbios_memory_type(dram_type));
    fdt_setprop_u32(dt, node, "type-detail", SMBIOS_MD_TD_SYNCHRONOUS);
    fdt_setprop_string(dt, node, "device-locator", "SoC");
    if (dram_vendor)
        fdt_setprop_string(dt, node, "manufacturer", dram_vendor);
    fdt_setprop_u32(dt, node, "memory-technology", SMBIOS_MD_TECH_DRAM);
    fdt_setprop_u32(dt, node, "memory-operating-mode-capability", SMBIOS_MD_OPMC_VOLATILE);
    fdt_setprop_u64(dt, node, "volatile-size", dram_size);
    /* Speed: the highest data rate of the DRAM operating points */
    u32 rate = dt_dram_data_rate();
    if (rate && rate < 0xffff) {
        fdt_setprop_u32(dt, node, "speed", rate);
        fdt_setprop_u32(dt, node, "configured-memory-speed", rate);
    }
    /* Width: the DRAM controller's channels, 16 bits each on LPDDR4 and LPDDR5 */
    int mcc = adt_path_offset(adt, "/arm-io/mcc");
    u32 channels = 0;
    if (mcc >= 0 && dram_type && !strncmp(dram_type, "LPDDR", 5) &&
        (dram_type[5] == '4' || dram_type[5] == '5') &&
        ADT_GETPROP(adt, mcc, "dcs_num_channels", &channels) > 0 && channels) {
        fdt_setprop_u32(dt, node, "data-width", channels * 16);
        fdt_setprop_u32(dt, node, "total-width", channels * 16);
    }

    mem = dt_smbios_node(smbios_node, "memory-array-mapped-address");
    if (mem < 0 || (node = dt_smbios_node(mem, "dram")) < 0)
        bail("FDT: failed to add node 'memory-array-mapped-address' to  '/smbios'\n");
    fdt_setprop_u32(dt, node, "starting-address", 0xffffffff);
    fdt_setprop_u32(dt, node, "ending-address", 0xffffffff);
    fdt_setprop_u64(dt, node, "extended-starting-address", dram_base);
    fdt_setprop_u64(dt, node, "extended-ending-address", dram_base + dram_size - 1);

    printf("FDT: SMBIOS %s, %s, %u cores up to %u MHz, %lu MiB %s\n", name ? name : model,
           soc_name ? soc_name : "unnamed SoC", cores, max_mhz, (unsigned long)dram_mib,
           dram_type ? dram_type : "DRAM");
    return 0;
}

/* One firmware component for U-Boot's SMBIOS Firmware Inventory (type 45) */
static int dt_smbios_firmware(int *inventory, const char *id, const char *name, const char *version,
                              const char *manufacturer, u32 characteristics)
{
    int node = dt_smbios_node(*inventory, id);

    if (node < 0)
        bail("FDT: failed to add firmware '%s' to the SMBIOS inventory\n", id);
    if (name)
        fdt_setprop_string(dt, node, "component-name", name);
    if (version)
        fdt_setprop_string(dt, node, "version", version);
    if (manufacturer)
        fdt_setprop_string(dt, node, "manufacturer", manufacturer);
    fdt_setprop_u32(dt, node, "characteristics", characteristics);
    fdt_setprop_u32(dt, node, "state", SMBIOS_FW_STATE_ENABLED);
    *inventory = fdt_path_offset(dt, "/smbios/smbios/firmware-inventory");
    return *inventory < 0 ? -1 : 0;
}

/*
 * The firmware components that run before or beside U-Boot, for its SMBIOS Firmware Inventory:
 * Apple's system and OS-paired firmware, both aura stages and the firmware versions aura reads
 * for the OS. U-Boot adds itself. Run last, once the versions are in /chosen.
 */
static int dt_set_smbios_firmware(void)
{
    int adt_product = adt_path_offset(adt, "/product");
    const char *manuf = "Apple Inc.";
    char buf[96], stage1[64] = "", ave_text[16] = "", ave_data[16] = "";
    int smbios_node, inv, len;

    /*
     * Copy what /chosen holds first: adding nodes under /smbios, which libfdt places before
     * /chosen, moves it.
     */
    int chosen = fdt_path_offset(dt, "/chosen");
    if (chosen >= 0) {
        const char *s1 = fdt_getprop(dt, chosen, "aurora,aura-stage1-version", &len);
        if (s1 && len > 1)
            strncpy(stage1, s1, sizeof(stage1) - 1);
        const char *text = fdt_getprop(dt, chosen, "aurora,ave-text-crc32", &len);
        const char *data = fdt_getprop(dt, chosen, "aurora,ave-data-crc32", NULL);
        if (text && data) {
            strncpy(ave_text, text, sizeof(ave_text) - 1);
            strncpy(ave_data, data, sizeof(ave_data) - 1);
        }
    }

    smbios_node = fdt_path_offset(dt, "/smbios/smbios");
    if (smbios_node < 0)
        return 0;
    inv = dt_smbios_node(smbios_node, "firmware-inventory");
    if (inv < 0)
        bail("FDT: failed to add node 'firmware-inventory' to  '/smbios'\n");

    if (system_firmware.string[0] && system_firmware.iboot[0]) {
        snprintf(buf, sizeof(buf), "%s (%s)", system_firmware.string, system_firmware.iboot);
        if (dt_smbios_firmware(&inv, "system", "Apple System Firmware", buf, manuf, 0))
            return -1;
    }
    if (os_firmware.string[0] && os_firmware.iboot[0]) {
        snprintf(buf, sizeof(buf), "%s (%s)", os_firmware.string, os_firmware.iboot);
        if (dt_smbios_firmware(&inv, "os", "Apple OS Firmware", buf, manuf, 0))
            return -1;
    }
    if (stage1[0] &&
        dt_smbios_firmware(&inv, "stage1", "aura Stage 1", stage1, "Aurora Silicon", 0))
        return -1;
    /* Stage 2 updates from the OS (update-m1n1); stage 1 needs recoveryOS (kmutil) */
    if (dt_smbios_firmware(&inv, "stage2", "aura Stage 2", aura_version, "Aurora Silicon",
                           SMBIOS_FW_UPDATABLE))
        return -1;
    /*
     * U-Boot describes itself in its entry. Tell it how it is kept: inside this Stage 2, so it
     * updates from the OS with it.
     */
    if (dt_smbios_firmware(&inv, "u-boot", NULL, NULL, NULL, SMBIOS_FW_UPDATABLE))
        return -1;

    /* The video encoder firmware aura hands Linux, identified by its CRC32s */
    if (ave_text[0]) {
        snprintf(buf, sizeof(buf), "text CRC32 %s, data CRC32 %s", ave_text, ave_data);
        if (dt_smbios_firmware(&inv, "ave", "Video Encoder Firmware", buf, manuf, 0))
            return -1;
    }

    /* The panel's timing controller firmware, where the ADT reports it */
    u32 tcon_fw, tcon_bundle;
    if (adt_product >= 0 &&
        ADT_GETPROP(adt, adt_product, "dp855-tcon-firmware-ver", &tcon_fw) > 0) {
        if (ADT_GETPROP(adt, adt_product, "dp855-tcon-bundle-ver", &tcon_bundle) > 0)
            snprintf(buf, sizeof(buf), "%u (bundle %u)", tcon_fw, tcon_bundle);
        else
            snprintf(buf, sizeof(buf), "%u", tcon_fw);
        if (dt_smbios_firmware(&inv, "tcon", "Display Timing Controller Firmware", buf, manuf, 0))
            return -1;
    }

    return 0;
}

/* Remove cooling-device entries whose CPU providers were pruned. Cooling
 * specifiers have provider-defined argument counts; preserve other providers. */
static int dt_prune_cpu_cooling(void *fdt, const u32 *pruned, const u32 *pruned_cells,
                                size_t pruned_count)
{
    int node = fdt_path_offset(fdt, "/thermal-zones"), depth = 0;
    if (node == -FDT_ERR_NOTFOUND || !pruned_count)
        return 0;
    if (node < 0)
        return node;

    while (node >= 0 && depth >= 0) {
        int len;
        const fdt32_t *list = fdt_getprop(fdt, node, "cooling-device", &len);
        if (list) {
            char path[256];
            if (fdt_get_path(fdt, node, path, sizeof(path)))
                snprintf(path, sizeof(path), "node at offset %d", node);
            if (len <= 0 || len % sizeof(*list)) {
                printf("FDT: %s: malformed cooling-device, leaving unchanged\n", path);
                goto next;
            }
            fdt32_t *kept = malloc(len);
            if (!kept)
                return -FDT_ERR_NOSPACE;
            size_t count = len / sizeof(*list), i = 0, used = 0;
            bool changed = false;
            while (i < count) {
                u32 phandle = fdt32_ld(list + i), args = UINT32_MAX;
                bool drop = false;
                for (size_t j = 0; j < pruned_count; j++) {
                    if (phandle && pruned[j] == phandle) {
                        args = pruned_cells[j];
                        drop = true;
                        break;
                    }
                }
                if (!drop) {
                    int provider = fdt_node_offset_by_phandle(fdt, phandle), bytes;
                    const fdt32_t *prop =
                        provider < 0 ? NULL : fdt_getprop(fdt, provider, "#cooling-cells", &bytes);
                    if (prop && bytes == sizeof(*prop))
                        args = fdt32_ld(prop);
                }
                if (!phandle || args == UINT32_MAX || args > count - i - 1) {
                    free(kept);
                    printf("FDT: %s: invalid cooling specifier or unknown cell count, "
                           "leaving unchanged\n",
                           path);
                    goto next;
                }
                size_t cells = 1 + args;
                if (drop) {
                    changed = true;
                } else {
                    memcpy(kept + used, list + i, cells * sizeof(*list));
                    used += cells;
                }
                i += cells;
            }
            if (changed) {
                /* Keep the zone and its trips even when this map has no
                 * remaining cooling action. */
                int ret = used
                              ? fdt_setprop(fdt, node, "cooling-device", kept, used * sizeof(*kept))
                              : fdt_delprop(fdt, node, "cooling-device");
                free(kept);
                if (ret)
                    return ret;
                if (!used)
                    printf("FDT: %s: removed empty cooling-device\n", path);
            } else {
                free(kept);
            }
        } else if (len != -FDT_ERR_NOTFOUND) {
            return len;
        }
    next:
        node = fdt_next_node(fdt, node, &depth);
    }
    return node == -FDT_ERR_NOTFOUND || depth < 0 ? 0 : node;
}

static int dt_set_cpus(void)
{
    int ret = 0;

    int cpus = fdt_path_offset(dt, "/cpus");
    if (cpus < 0)
        bail("FDT: /cpus node not found in devtree\n");

    uint32_t *pruned_phandles = calloc(MAX_CPUS, sizeof(uint32_t));
    size_t pruned = 0;
    u32 pruned_cooling_cells[MAX_CPUS];
    if (!pruned_phandles)
        bail("FDT: out of memory\n");

    /* Prune CPU nodes */
    int node, cpu = 0;
    for (node = fdt_first_subnode(dt, cpus); node >= 0;) {
        const char *name = fdt_get_name(dt, node, NULL);
        if (strncmp(name, "cpu@", 4))
            goto next_node;

        if (cpu > MAX_CPUS)
            bail_cleanup("Maximum number of CPUs exceeded, consider increasing MAX_CPUS\n");

        const fdt64_t *prop = fdt_getprop(dt, node, "reg", NULL);
        if (!prop)
            bail_cleanup("FDT: failed to get reg property of CPU\n");

        u64 dt_mpidr = fdt64_ld(prop);

        if (dt_mpidr == (mrs(MPIDR_EL1) & 0xFFFFFF))
            goto next_cpu;

        /*
         * DT and ADT CPU numbering can differ: J616s has no ADT cpu9, while
         * its DT numbers the cores contiguously. Match by MPIDR when the
         * positional CPU is absent or is a different core.
         */
        int idx = cpu;
        if (!smp_is_alive(idx) || smp_get_mpidr(idx) != dt_mpidr) {
            idx = -1;
            for (int i = 0; i < MAX_CPUS; i++) {
                if (smp_is_alive(i) && smp_get_mpidr(i) == dt_mpidr) {
                    idx = i;
                    break;
                }
            }
        }

        if (idx < 0) {
            printf("FDT: CPU %d (MPIDR 0x%lx) is not alive, disabling...\n", cpu, dt_mpidr);
            int cells_len;
            const fdt32_t *cooling_cells = fdt_getprop(dt, node, "#cooling-cells", &cells_len);
            pruned_phandles[pruned] = fdt_get_phandle(dt, node);
            pruned_cooling_cells[pruned++] = cooling_cells && cells_len == sizeof(*cooling_cells)
                                                 ? fdt32_ld(cooling_cells)
                                                 : UINT32_MAX;

            int next = fdt_next_subnode(dt, node);
            fdt_nop_node(dt, node);
            cpu++;
            node = next;
            continue;
        }

        u64 mpidr = smp_get_mpidr(idx);
        u64 release_addr = chip_id == T8152 && fdt_getprop(dt, 0, "aurora,minimal-boot", NULL)
                               ? smp_get_kernel_release_addr(idx)
                               : smp_get_release_addr(idx);
        if (fdt_setprop_inplace_u64(dt, node, "cpu-release-addr", release_addr))
            bail_cleanup("FDT: couldn't set cpu-release-addr property\n");
        printf("FDT: CPU %d MPIDR=0x%lx release-addr=0x%lx\n", cpu, mpidr, release_addr);

    next_cpu:
        cpu++;
    next_node:
        node = fdt_next_subnode(dt, node);
    }

    if ((node < 0) && (node != -FDT_ERR_NOTFOUND)) {
        bail_cleanup("FDT: error iterating through CPUs\n");
    }

    int cooling_ret = dt_prune_cpu_cooling(dt, pruned_phandles, pruned_cooling_cells, pruned);
    if (cooling_ret)
        printf("FDT: could not prune CPU cooling references (%d), continuing\n", cooling_ret);

    /* Prune AIC PMU affinities */
    int aic = fdt_node_offset_by_compatible(dt, -1, "apple,aic");
    if (aic == -FDT_ERR_NOTFOUND)
        aic = fdt_node_offset_by_compatible(dt, -1, "apple,aic2");
    if (aic == -FDT_ERR_NOTFOUND)
        aic = fdt_node_offset_by_compatible(dt, -1, "apple,t8122-aic3");
    if (aic == -FDT_ERR_NOTFOUND)
        aic = fdt_node_offset_by_compatible(dt, -1, "apple,t8152-aic3");
    if (aic < 0)
        bail_cleanup("FDT: Failed to find AIC node\n");

    int affinities = fdt_subnode_offset(dt, aic, "affinities");
    if (affinities < 0) {
        printf("FDT: Failed to find AIC affinities node, ignoring...\n");
    } else {
        int node;
        for (node = fdt_first_subnode(dt, affinities); node >= 0;
             node = fdt_next_subnode(dt, node)) {
            int len;
            const fdt32_t *phs = fdt_getprop(dt, node, "cpus", &len);
            if (!phs)
                bail_cleanup("FDT: Failed to find cpus property under AIC affinity\n");

            fdt32_t *new_phs = calloc(len, 1);
            size_t index = 0;
            size_t count = len / sizeof(fdt32_t);

            for (size_t i = 0; i < count; i++) {
                uint32_t phandle = fdt32_ld(&phs[i]);
                bool prune = false;

                for (size_t j = 0; j < pruned; j++) {
                    if (pruned_phandles[j] == phandle) {
                        prune = true;
                        break;
                    }
                }
                if (!prune)
                    new_phs[index++] = phs[i];
            }

            ret = fdt_setprop(dt, node, "cpus", new_phs, sizeof(fdt32_t) * index);
            free(new_phs);

            if (ret < 0)
                bail_cleanup("FDT: Failed to set cpus property under AIC affinity\n");

            const char *name = fdt_get_name(dt, node, NULL);
            printf("FDT: Pruned %ld/%ld CPU references in [AIC]/affinities/%s\n", count - index,
                   count, name);
        }

        if ((node < 0) && (node != -FDT_ERR_NOTFOUND))
            bail_cleanup("FDT: Error iterating through affinity nodes\n");
    }

    /* Prune CPU-map */
    int cpu_map = fdt_path_offset(dt, "/cpus/cpu-map");
    if (cpu_map < 0) {
        printf("FDT: /cpus/cpu-map node not found in devtree, ignoring...\n");
        free(pruned_phandles);
        return 0;
    }

    int cluster_idx = 0;
    int cluster_node;
    for (cluster_node = fdt_first_subnode(dt, cpu_map); cluster_node >= 0;) {
        const char *name = fdt_get_name(dt, cluster_node, NULL);
        int cpu_idx = 0;

        if (strncmp(name, "cluster", 7))
            goto next_cluster;

        int cpu_node;
        for (cpu_node = fdt_first_subnode(dt, cluster_node); cpu_node >= 0;) {
            const char *cpu_name = fdt_get_name(dt, cpu_node, NULL);

            if (strncmp(cpu_name, "core", 4))
                goto next_map_cpu;

            int len;
            const fdt32_t *cpu_ph = fdt_getprop(dt, cpu_node, "cpu", &len);

            if (!cpu_ph || len != sizeof(*cpu_ph))
                bail_cleanup("FDT: Failed to get cpu prop for /cpus/cpu-map/%s/%s\n", name,
                             cpu_name);

            uint32_t phandle = fdt32_ld(cpu_ph);
            bool prune = false;
            for (size_t i = 0; i < pruned; i++) {
                if (pruned_phandles[i] == phandle) {
                    prune = true;
                    break;
                }
            }

            if (prune) {
                printf("FDT: Pruning /cpus/cpu-map/%s/%s\n", name, cpu_name);

                int next = fdt_next_subnode(dt, cpu_node);
                fdt_nop_node(dt, cpu_node);
                cpu_node = next;
                continue;
            } else {
                char new_name[16];

                snprintf(new_name, 16, "core%d", cpu_idx++);
                fdt_set_name(dt, cpu_node, new_name);
            }
        next_map_cpu:
            cpu_node = fdt_next_subnode(dt, cpu_node);
        }

        if ((cpu_node < 0) && (cpu_node != -FDT_ERR_NOTFOUND))
            bail_cleanup("FDT: Error iterating through CPU nodes\n");

        if (cpu_idx == 0) {
            printf("FDT: Pruning /cpus/cpu-map/%s\n", name);

            int next = fdt_next_subnode(dt, cluster_node);
            fdt_nop_node(dt, cluster_node);
            cluster_node = next;
            continue;
        } else {
            char new_name[16];

            snprintf(new_name, 16, "cluster%d", cluster_idx++);
            fdt_set_name(dt, cluster_node, new_name);
        }
    next_cluster:
        cluster_node = fdt_next_subnode(dt, cluster_node);
    }

    if ((cluster_node < 0) && (cluster_node != -FDT_ERR_NOTFOUND))
        bail_cleanup("FDT: Error iterating through CPU clusters\n");

    return 0;

err:
    free(pruned_phandles);
    return ret;
}

/*
 * Whether one of the node's compatible strings starts with prefix. The radios are PCI functions,
 * named by PCI vendor: "pci14e4," is Broadcom, "pci14c3," is MediaTek.
 */
static bool dt_compatible_has_prefix(int node, const char *prefix)
{
    int count = fdt_stringlist_count(dt, node, "compatible");
    size_t plen = strlen(prefix);

    for (int i = 0; i < count; i++) {
        int len;
        const char *compatible = fdt_stringlist_get(dt, node, "compatible", i, &len);
        if (compatible && (size_t)len >= plen && !strncmp(compatible, prefix, plen))
            return true;
    }
    return false;
}

/* The Wi-Fi and Bluetooth calibration and identity below are Broadcom's. */
static bool dt_is_broadcom_radio(int node)
{
    return dt_compatible_has_prefix(node, "pci14e4,") || dt_compatible_has_prefix(node, "brcm,");
}

static struct {
    const char *alias;
    const char *fdt_property;
    bool swap;
} mac_address_devices[] = {
    {
        .alias = "bluetooth0",
        .fdt_property = "local-bd-address",
        .swap = true,
    },
    {
        .alias = "ethernet0",
        .fdt_property = "local-mac-address",
    },
    {
        .alias = "ethernet1",
        .fdt_property = "local-mac-address",
    },
    {
        .alias = "wifi0",
        .fdt_property = "local-mac-address",
    },
};

static int dt_set_mac_addresses(void)
{
    int anode = adt_path_offset(adt, "/chosen");

    if (anode < 0)
        bail("ADT: /chosen not found\n");

    for (size_t i = 0; i < sizeof(mac_address_devices) / sizeof(*mac_address_devices); i++) {
        char propname[32];
        snprintf(propname, sizeof(propname), "mac-address-%s", mac_address_devices[i].alias);

        uint8_t addr[6];
        if (ADT_GETPROP_ARRAY(adt, anode, propname, addr) != sizeof(addr))
            continue;

        if (mac_address_devices[i].swap) {
            for (size_t i = 0; i < sizeof(addr) / 2; ++i) {
                uint8_t tmp = addr[i];
                addr[i] = addr[sizeof(addr) - i - 1];
                addr[sizeof(addr) - i - 1] = tmp;
            }
        }

        const char *path = fdt_get_alias(dt, mac_address_devices[i].alias);
        if (path == NULL)
            continue;

        int node = fdt_path_offset(dt, path);
        if (node < 0)
            continue;

        if (fdt_setprop(dt, node, mac_address_devices[i].fdt_property, addr, sizeof(addr)))
            bail("FDT: could not set %s MAC address\n", mac_address_devices[i].alias);

        /* A MediaTek radio's driver takes its address from /chosen as well. */
        if (!strcmp(mac_address_devices[i].alias, "wifi0") &&
            dt_compatible_has_prefix(node, "pci14c3,")) {
            int chosen = fdt_path_offset(dt, "/chosen");
            if (chosen < 0 ||
                fdt_setprop(dt, chosen, "aurora,wifi-mac-address", addr, sizeof(addr)))
                bail("FDT: could not set deferred Wi-Fi MAC address\n");
        }
    }

    return 0;
}

static int dt_set_bluetooth_cal(int anode, int node, const char *adt_name, const char *fdt_name)
{
    u32 len;
    const u8 *cal_blob = adt_getprop(adt, anode, adt_name, &len);

    if (!cal_blob || !len) {
        printf("ADT: Failed to get %s. Replaced module?\n", adt_name);
        return 0;
    }

    fdt_setprop(dt, node, fdt_name, cal_blob, len);
    return 0;
}

static int dt_set_bluetooth(void)
{
    int ret;
    int anode = adt_path_offset(adt, "/arm-io/bluetooth");

    if (anode < 0) {
        /*
         * t8012-based system does not have bluetooth, and on
         * some other devices bluetooth is connected with UART.
         */
        printf("ADT: /arm-io/bluetooth not found\n");
        return 0;
    }

    const char *path = fdt_get_alias(dt, "bluetooth0");
    if (path == NULL)
        return 0;

    int node = fdt_path_offset(dt, path);
    if (node < 0)
        return 0;

    /* A Bluetooth function of another vendor (J700's MediaTek radio) has no such blobs. */
    if (!dt_is_broadcom_radio(node))
        return 0;

    ret = dt_set_bluetooth_cal(anode, node, "bluetooth-taurus-calibration-bf",
                               "brcm,taurus-bf-cal-blob");
    if (ret)
        return ret;

    ret = dt_set_bluetooth_cal(anode, node, "bluetooth-taurus-calibration", "brcm,taurus-cal-blob");
    if (ret)
        return ret;

    return 0;
}

static int dt_set_multitouch(void)
{
    const char *path = fdt_get_alias(dt, "touchbar0");
    if (path == NULL)
        return 0;

    int node = fdt_path_offset(dt, path);
    if (node < 0)
        bail("FDT: alias points at nonexistent node\n");

    const char *adt_touchbar;
    if (fdt_node_check_compatible(dt, 0, "apple,j293") == 0)
        adt_touchbar = "/arm-io/spi0/multi-touch";
    else if (fdt_node_check_compatible(dt, 0, "apple,j493") == 0)
        adt_touchbar = "/arm-io/spi3/touch-bar";
    else
        return 0;

    int anode = adt_path_offset(adt, adt_touchbar);
    if (anode < 0)
        bail("ADT: touchbar node %s not found\n", adt_touchbar);

    u32 len;
    const u8 *cal_blob = adt_getprop(adt, anode, "multi-touch-calibration", &len);
    if (!cal_blob || !len) {
        printf("ADT: Failed to get multi-touch-calibration from %s\n", adt_touchbar);
        return 0;
    }

    fdt_setprop(dt, node, "apple,z2-cal-blob", cal_blob, len);
    return 0;
}

#include "keyboard_types.h"

static int dt_set_ipd(void)
{
    int chosen = fdt_path_offset(dt, "/chosen");
    if (chosen < 0)
        bail("FDT: /chosen node not found in devtree\n");

    int ipd = adt_path_offset(adt, "/arm-io/spi3/ipd");
    if (ipd < 0)
        ipd = adt_path_offset(adt, "/arm-io/dockchannel-mtp/mtp-transport/keyboard");

    if (ipd < 0) {
        printf("ADT: no keyboard found\n");
        return 0;
    }

    u32 len;
    const u8 *kblang = adt_getprop(adt, ipd, "kblang-calibration", &len);
    if (!kblang || len < 2) {
        printf("ADT: kblang-calibration not found, no keyboard layout\n");
        return 0;
    }
    u8 code = kblang[1];

    if (fdt_setprop_u32(dt, chosen, "aurora,kblang-code", code))
        bail("FDT: couldn't set aurora,kblang-code\n");

    const char *path = fdt_get_alias(dt, "keyboard");
    if (path == NULL)
        return 0;

    int node = fdt_path_offset(dt, path);
    if (node < 0)
        bail("FDT: keyboard alias points at nonexistent node\n");

    if (fdt_setprop_u32(dt, node, "apple,keyboard-layout-id", code))
        bail("FDT: couldn't set apple,keyboard-layout-id\n");

    if (code >= ARRAY_SIZE(keyboard_types))
        printf("ADT: kblang code out of range, not setting country code\n");
    else if (fdt_setprop_u32(dt, node, "hid-country-code", keyboard_types[code]))
        bail("FDT: couldn't set hid-country-code\n");

    return 0;
}

#define NVRAM_START    0x700000
#define NVRAM_MAX_SIZE SZ_1M

/*
 * The boot NOR's NVRAM partition: on the SPI controller (spi1) on most chips, on the QSPI
 * controller (qspi) on those that moved the boot NOR there, T6050 among them.
 */
static const char *const nvram_adt_paths[] = {"/arm-io/spi1/spinor/anvram",
                                              "/arm-io/qspi/spinor/anvram"};

#ifdef ESP_STAGE2
#define NVRAM_DT_MAX_FLASHES 4
#define NVRAM_DT_PATH_LEN    128

/*
 * The controller of an "nvram" partition: partition -> fixed-partitions -> jedec,spi-nor flash at
 * reg 0 -> controller. Returns the controller and sets *flash, or a negative libfdt error when
 * @part is not laid out that way.
 */
static int dt_nvram_partition_controller(int part, int *flash)
{
    int len;
    const char *label = fdt_getprop(dt, part, "label", &len);
    if (!label || len != sizeof("nvram") || memcmp(label, "nvram", sizeof("nvram")))
        return -FDT_ERR_NOTFOUND;

    int parts = fdt_parent_offset(dt, part);
    if (parts < 0 || fdt_node_check_compatible(dt, parts, "fixed-partitions"))
        return -FDT_ERR_NOTFOUND;

    int nor = fdt_parent_offset(dt, parts);
    if (nor < 0 || fdt_node_check_compatible(dt, nor, "jedec,spi-nor"))
        return -FDT_ERR_NOTFOUND;

    *flash = nor;
    return fdt_parent_offset(dt, nor);
}

/* A path component without a unit address can match an earlier sibling that has one. */
static bool dt_nvram_save_path(int node, char *path)
{
    return !fdt_get_path(dt, node, path, NVRAM_DT_PATH_LEN) && fdt_path_offset(dt, path) == node;
}

/*
 * A board's DT may describe the boot NOR on more than one controller (spi1 and qspi), since the
 * firmware decides which one it is wired through: the same J615 hands over an ADT with the NOR
 * on spi1 under one system firmware and on qspi under another. Put the "nvram" alias on the
 * partition whose controller sits at @ctrl_base, the register base of the ADT's NOR controller,
 * enable that controller and flash, and disable the other NOR flashes, which would only probe an
 * empty bus. Return the selected partition's current offset, or a negative value on failure.
 */
static int dt_nvram_follow_adt(u64 ctrl_base)
{
    char target[NVRAM_DT_PATH_LEN] = "";
    char others[NVRAM_DT_MAX_FLASHES][NVRAM_DT_PATH_LEN];
    size_t n_others = 0;
    int node = -1;

    /* With no depth pointer, fdt_next_node also reports NOTFOUND on truncation. */
    if (fdt_check_full(dt, fdt_totalsize(dt)))
        return -1;

    /* Record paths first: every property write below may move node offsets. */
    while ((node = fdt_next_node(dt, node, NULL)) >= 0) {
        int flash;
        int ctrl = dt_nvram_partition_controller(node, &flash);
        if (ctrl < 0)
            continue;

        if (dt_get_address(dt, ctrl) == ctrl_base) {
            if (target[0]) {
                printf("DT: more than one nvram partition on the ADT's NOR controller\n");
                return -1;
            }
            if (!dt_nvram_save_path(node, target))
                return -1;
        } else if (n_others < NVRAM_DT_MAX_FLASHES) {
            if (!dt_nvram_save_path(flash, others[n_others]))
                return -1;
            n_others++;
        }
    }

    if (node != -FDT_ERR_NOTFOUND || !target[0]) {
        printf("DT: no nvram partition on the ADT's NOR controller (0x%lx)\n", ctrl_base);
        return -1;
    }

    int aliases = fdt_path_offset(dt, "/aliases");
    if (aliases < 0 || fdt_setprop_string(dt, aliases, "nvram", target)) {
        printf("FDT: couldn't point the nvram alias at %s\n", target);
        return -1;
    }

    /*
     * Enable the partition's flash and its controller, which the board DT may have off. A write
     * to the flash moves only what follows it, so the flash and its parent keep their offsets.
     */
    int flash;
    int ctrl = dt_nvram_partition_controller(fdt_path_offset(dt, target), &flash);
    if (ctrl < 0 || dt_get_address(dt, ctrl) != ctrl_base ||
        fdt_setprop_string(dt, flash, "status", "okay") ||
        fdt_setprop_string(dt, ctrl, "status", "okay")) {
        printf("FDT: couldn't enable the boot NOR flash and its controller\n");
        return -1;
    }

    for (size_t i = 0; i < n_others; i++) {
        int other = fdt_path_offset(dt, others[i]);
        if (other >= 0 && fdt_disable_node(dt, other))
            printf("FDT: couldn't disable %s\n", others[i]);
    }

    /* Status edits can move the partition. Check the alias again before handing it back. */
    node = fdt_path_offset(dt, "nvram");
    ctrl = dt_nvram_partition_controller(node, &flash);
    if (ctrl < 0 || dt_get_address(dt, ctrl) != ctrl_base)
        return -1;

    printf("DT: nvram on %s, as the ADT places the boot NOR\n", target);
    return node;
}
#endif /* ESP_STAGE2 */

static int dt_set_nvram(void)
{
    int adt_path[8];
    u64 start, size;

    int anode = -1;
    for (size_t i = 0; anode < 0 && i < ARRAY_SIZE(nvram_adt_paths); i++)
        anode = adt_path_offset_trace(adt, nvram_adt_paths[i], adt_path);
    if (anode < 0) {
        printf("ADT: nvram partition not found\n");
        return 0;
    }

    int ret = adt_get_reg(adt, adt_path, "reg", 0, &start, &size);
    if (ret < 0) {
        printf("ADT: could not read nvram partition start/size\n");
        return 0;
    }

    if (start != NVRAM_START || !size || size > NVRAM_MAX_SIZE) {
        printf("ADT: unexpected nvram partition start (0x%lx) size (0x%lx)\n", start, size);
        return 0;
    }

#ifdef ESP_STAGE2
    /* Both paths trace arm-io, controller, spinor, anvram. Keep just the first two. */
    adt_path[2] = 0;
    u64 ctrl_base;
    /* Never copy the ADT extent onto a stale alias if controller selection failed. */
    if (adt_get_reg(adt, adt_path, "reg", 0, &ctrl_base, NULL) < 0 || !ctrl_base)
        return 0;

    int node = dt_nvram_follow_adt(ctrl_base);
#else
    int node = fdt_path_offset(dt, "nvram");
#endif
    if (node < 0) {
        printf("DT: could not select nvram partition\n");
        return 0;
    }

    fdt32_t reg[2];
    fdt32_st(reg + 0, start);
    fdt32_st(reg + 1, size);
    if (fdt_setprop(dt, node, "reg", reg, sizeof(reg))) {
        printf("FDT: couldn't set nvram.reg\n");
        return 0;
    }

    if (fdt_setprop_string(dt, node, "status", "okay") < 0)
        printf("FDT: failed to enable nvram partition node\n");

    return 0;
}

static int dt_set_wifi(void)
{
    int anode = adt_path_offset(adt, "/arm-io/wlan");

    if (anode < 0) {
        /*
         * t8012-based system does not have wifi, and on some other
         * devices WIFI is connected via an internal EHCI controller.
         */
        printf("ADT: /arm-io/wlan not found\n");
        return 0;
    }

    const char *path = fdt_get_alias(dt, "wifi0");
    if (path == NULL)
        return 0;

    int node = fdt_path_offset(dt, path);
    if (node < 0)
        return 0;

    /* The SKU, module and antenna facts below are Broadcom's (J700's radio is MediaTek). */
    if (!dt_is_broadcom_radio(node))
        return 0;

    uint8_t info[16];
    if (ADT_GETPROP_ARRAY(adt, anode, "wifi-antenna-sku-info", info) < 0)
        bail("ADT: Failed to get wifi-antenna-sku-info\n");

    char antenna[8];
    memcpy(antenna, &info[8], sizeof(antenna));
    fdt_setprop_string(dt, node, "apple,antenna-sku", antenna);

    u32 len;
    const u8 *cal_blob = adt_getprop(adt, anode, "wifi-calibration-msf", &len);

    if (!cal_blob || !len) {
        printf("ADT: Failed to get wifi-calibration-msf. Replaced module?\n");
        return 0;
    }

    fdt_setprop(dt, node, "brcm,cal-blob", cal_blob, len);

    return 0;
}

static void dt_set_uboot_dm_preloc(int node)
{
    // Tell U-Boot to bind this node early
    fdt_setprop_empty(dt, node, "u-boot,dm-pre-reloc");
    fdt_setprop_empty(dt, node, "bootph-all");

    // Make sure the power domains are bound early as well
    int pds_size;
    const fdt32_t *pds = fdt_getprop(dt, node, "power-domains", &pds_size);
    if (!pds)
        return;

    fdt32_t *phandles = calloc(pds_size, 1);
    if (!phandles) {
        printf("FDT: out of memory\n");
        return;
    }
    memcpy(phandles, pds, pds_size);

    for (int i = 0; i < pds_size / 4; i++) {
        node = fdt_node_offset_by_phandle(dt, fdt32_ld(&phandles[i]));
        if (node < 0)
            continue;
        dt_set_uboot_dm_preloc(node);

        // restore node offset after DT update
        node = fdt_node_offset_by_phandle(dt, fdt32_ld(&phandles[i]));
        if (node < 0)
            continue;

        // And make sure the PMGR node is bound early too
        node = fdt_parent_offset(dt, node);
        if (node < 0)
            continue;
        dt_set_uboot_dm_preloc(node);
    }

    free(phandles);
}

static int dt_set_uboot(void)
{
    // Make sure that U-Boot can initialize the serial port in its
    // pre-relocation phase by marking its node and the nodes of the
    // power domains it depends on with a "u-boot,dm-pre-reloc"
    // property.

    const char *path = fdt_get_alias(dt, "serial0");
    if (path == NULL)
        return 0;

    int node = fdt_path_offset(dt, path);
    if (node < 0)
        return 0;

    dt_set_uboot_dm_preloc(node);
    return 0;
}

struct adt_tunable_info {
    const char *adt_name;
    const char *fdt_name;
    size_t reg_offset;
    size_t reg_size;
    bool required;
};

static const struct adt_tunable_info usb4_nhi_tunables[] = {
    {"hi_up_tx_desc_fabric_tunables", "apple,tunable-nhi", 0xf0000, 0x4000, true},
    {"hi_up_tx_data_fabric_tunables", "apple,tunable-nhi", 0xec000, 0x4000, true},
    {"hi_up_rx_desc_fabric_tunables", "apple,tunable-nhi", 0xe8000, 0x4000, true},
    {"hi_up_wr_fabric_tunables", "apple,tunable-nhi", 0xf4000, 0x4000, true},
    {"hi_up_merge_fabric_tunables", "apple,tunable-nhi", 0xf8000, 0x4000, true},
    {"hi_dn_merge_fabric_tunables", "apple,tunable-nhi", 0xfc000, 0x4000, true},
    {"fw_int_ctl_management_tunables", "apple,tunable-nhi", 0x4000, 0x4000, true},
};

static const struct adt_tunable_info usb4_rc_tunables[] = {
    {"top_tunables", "apple,tunable-rc", 0x0, 0x4000, true},
    {"hbw_fabric_tunables", "apple,tunable-rc", 0x4000, 0x4000, true},
    {"lbw_fabric_tunables", "apple,tunable-rc", 0x8000, 0x4000, true},
};

/*
 * ACIO v2 routers (T8142, T6041, T6050) do not publish the four per-direction
 * fabric tables, so they are optional here.
 */
static const struct adt_tunable_info usb4_v2_nhi_tunables[] = {
    {"hi_up_tx_desc_fabric_tunables", "apple,tunable-nhi", 0xe8000, 0x4000, false},
    {"hi_up_tx_data_fabric_tunables", "apple,tunable-nhi", 0xec000, 0x4000, false},
    {"hi_up_rx_desc_fabric_tunables", "apple,tunable-nhi", 0xf0000, 0x4000, false},
    {"hi_up_wr_fabric_tunables", "apple,tunable-nhi", 0xf4000, 0x4000, false},
    {"hi_up_merge_fabric_tunables", "apple,tunable-nhi", 0xf8000, 0x4000, true},
    {"hi_dn_merge_fabric_tunables", "apple,tunable-nhi", 0xfc000, 0x4000, true},
    {"fw_int_ctl_management_tunables", "apple,tunable-nhi", 0x4000, 0x4000, true},
};

static const struct adt_tunable_info usb4_pcie_adapter_tunables[] = {
    {"pcie_adapter_regs_tunables", "apple,tunable-pcie-adapter", 0x0, 0x4000, true},
};

struct acio_tunable {
    u32 offset;
    u32 size;
    u64 mask;
    u64 value;
} PACKED;
static_assert(sizeof(struct acio_tunable) == 24, "Invalid acio_tunable size");

/*
 * This is *almost* identical to dt_append_atc_tunable except for the different
 * tunable struct and that tunable->size is in bytes instead of bits.
 * If only C had generics that aren't macros :-(
 */
static int dt_append_acio_tunable(int adt_node, int fdt_node,
                                  const struct adt_tunable_info *tunable_info)
{
    u32 tunables_len;
    const struct acio_tunable *tunable_adt =
        adt_getprop(adt, adt_node, tunable_info->adt_name, &tunables_len);

    if (!tunable_adt) {
        printf("ADT: tunable %s not found\n", tunable_info->adt_name);

        if (tunable_info->required)
            return -1;
        else
            return 0;
    }

    if ((tunable_info->required && !tunables_len) || tunables_len % sizeof(*tunable_adt)) {
        printf("ADT: tunable %s with invalid length %d\n", tunable_info->adt_name, tunables_len);
        return -1;
    }

    u32 n_tunables = tunables_len / sizeof(*tunable_adt);
    if (!n_tunables)
        return 0;

    fdt32_t *cells = malloc(n_tunables * 3 * sizeof(*cells));
    if (!cells)
        return -1;

    for (size_t j = 0; j < n_tunables; j++) {
        const struct acio_tunable *tunable = &tunable_adt[j];

        /* A table padded to a fixed length (J813 admac-dispextN-ced-ssw ssw-tunables: one
         * entry, then thirteen of zeros) ends at its first all-zero entry. */
        if (!tunable->size && !tunable->offset && !tunable->mask && !tunable->value) {
            n_tunables = j;
            break;
        }

        if (tunable->size != 4) {
            printf("kboot: ACIO tunable has invalid size %d\n", tunable->size);
            free(cells);
            return -1;
        }

        if (tunable->offset % tunable->size) {
            printf("kboot: ACIO tunable has unaligned offset %x\n", tunable->offset);
            free(cells);
            return -1;
        }

        if (tunable_info->reg_size < tunable->size ||
            tunable->offset > tunable_info->reg_size - tunable->size ||
            tunable_info->reg_offset > UINT32_MAX - tunable->offset) {
            printf("kboot: ACIO tunable has invalid offset %x\n", tunable->offset);
            free(cells);
            return -1;
        }

        if (tunable->mask > UINT32_MAX || tunable->value > UINT32_MAX) {
            printf("kboot: ACIO tunable does not fit a 32-bit register\n");
            free(cells);
            return -1;
        }

        cells[3 * j] = cpu_to_fdt32(tunable->offset + tunable_info->reg_offset);
        cells[3 * j + 1] = cpu_to_fdt32(tunable->mask);
        cells[3 * j + 2] = cpu_to_fdt32(tunable->value);
    }

    int ret = 0;
    if (n_tunables)
        ret = fdt_appendprop(dt, fdt_node, tunable_info->fdt_name, cells,
                             n_tunables * 3 * sizeof(*cells));
    free(cells);
    return ret < 0 ? -1 : 0;
}

static int dt_append_dart_tunable(int adt_node, int fdt_node,
                                  const struct adt_tunable_info *tunable_info)
{
    u32 len;
    const struct acio_tunable *rows = adt_getprop(adt, adt_node, tunable_info->adt_name, &len);

    if (rows && !(len % sizeof(*rows))) {
        for (u32 i = 0; i < len / sizeof(*rows); i++) {
            if (rows[i].value & ~rows[i].mask) {
                printf("kboot: DART tunable value exceeds its field mask\n");
                return -1;
            }
        }
    }

    return dt_append_acio_tunable(adt_node, fdt_node, tunable_info);
}

static bool dt_node_is_apple_dart(int node)
{
    int count = fdt_stringlist_count(dt, node, "compatible");

    for (int i = 0; i < count; i++) {
        int len;
        const char *compatible = fdt_stringlist_get(dt, node, "compatible", i, &len);

        if (compatible && len > 12 && !memcmp(compatible, "apple,t", 7) &&
            !memcmp(compatible + len - 5, "-dart", 5))
            return true;
    }

    return false;
}

struct dt_dart_entry {
    u64 address;
    int node;
    bool duplicate;
};

struct dt_dart_index {
    struct dt_dart_entry *entries;
    size_t count;
    size_t cap;
    bool valid;
};

/* A physical register window is the only stable join key between the two trees. */
static int dt_find_dart_by_address(u64 address)
{
    int found = -FDT_ERR_NOTFOUND;
    int node = -1;

    while ((node = fdt_next_node(dt, node, NULL)) >= 0) {
        const char *status;

        if (!dt_node_is_apple_dart(node))
            continue;
        status = fdt_getprop(dt, node, "status", NULL);
        if (status && !strcmp(status, "disabled"))
            continue;
        if (dt_get_address(dt, node) != address)
            continue;
        if (found >= 0)
            return -FDT_ERR_EXISTS;
        found = node;
    }

    return found;
}

/* The size of a DART node's first register window, or 0 if its device tree does not give one. */
static u64 dt_dart_window(int dart)
{
    int parent = fdt_parent_offset(dt, dart);
    int ac = parent < 0 ? -1 : fdt_address_cells(dt, parent);
    int sc = parent < 0 ? -1 : fdt_size_cells(dt, parent);
    int len;
    const fdt32_t *reg = fdt_getprop(dt, dart, "reg", &len);

    if (!reg || ac < 1 || sc < 1 || sc > 2 || len < (int)((ac + sc) * sizeof(*reg)))
        return 0;
    if (sc == 1)
        return fdt32_ld(&reg[ac]);
    return ((u64)fdt32_ld(&reg[ac]) << 32) | fdt32_ld(&reg[ac + 1]);
}

static void dt_dart_index_init(struct dt_dart_index *idx)
{
    memset(idx, 0, sizeof(*idx));
    idx->valid = true;

    for (int node = fdt_next_node(dt, -1, NULL); node >= 0; node = fdt_next_node(dt, node, NULL)) {
        const char *status;

        if (!dt_node_is_apple_dart(node))
            continue;
        status = fdt_getprop(dt, node, "status", NULL);
        if (status && !strcmp(status, "disabled"))
            continue;

        u64 address = dt_get_address(dt, node);
        bool matched = false;
        for (size_t i = 0; i < idx->count; i++) {
            if (idx->entries[i].address == address) {
                idx->entries[i].duplicate = true;
                matched = true;
                break;
            }
        }
        if (matched)
            continue;

        if (idx->count == idx->cap) {
            size_t new_cap = idx->cap ? idx->cap * 2 : 64;
            struct dt_dart_entry *grown = realloc(idx->entries, new_cap * sizeof(*grown));
            if (!grown) {
                free(idx->entries);
                memset(idx, 0, sizeof(*idx));
                return;
            }
            idx->entries = grown;
            idx->cap = new_cap;
        }
        idx->entries[idx->count++] = (struct dt_dart_entry){
            .address = address,
            .node = node,
            .duplicate = false,
        };
    }
}

static int dt_dart_index_find(const struct dt_dart_index *idx, u64 address)
{
    if (!idx || !idx->valid)
        return dt_find_dart_by_address(address);

    for (size_t i = 0; i < idx->count; i++) {
        if (idx->entries[i].address == address)
            return idx->entries[i].duplicate ? -FDT_ERR_EXISTS : idx->entries[i].node;
    }
    return -FDT_ERR_NOTFOUND;
}

static void dt_dart_index_adjust(struct dt_dart_index *idx, int edited_node, int delta)
{
    if (!idx || !idx->valid || !delta)
        return;

    for (size_t i = 0; i < idx->count; i++) {
        if (idx->entries[i].node > edited_node)
            idx->entries[i].node += delta;
    }
}

static int dt_copy_dart_tunable(struct dt_dart_index *idx, int adt_node, const char *adt_name,
                                u64 address)
{
    struct adt_tunable_info tunable = {
        .adt_name = adt_name,
        .fdt_name = "apple,tunable",
        .reg_size = 0x4000,
        .required = true,
    };
    int dart = dt_dart_index_find(idx, address);

    if (dart < 0) {
        printf("FDT: no unique enabled DART at 0x%lx for ADT %s\n", address, adt_name);
        return -1;
    }
    if (fdt_getprop(dt, dart, tunable.fdt_name, NULL))
        return 0;
    /*
     * Every row must fall inside the DART's register window as its device tree node gives it
     * (the T8152 USB4 DARTs have rows past 0x4000 in a 0xc000 one). Without one, 0x4000.
     */
    u64 window = dt_dart_window(dart);
    if (window)
        tunable.reg_size = window;

    u32 before = fdt_size_dt_struct(dt);
    int ret = dt_append_dart_tunable(adt_node, dart, &tunable);
    if (ret) {
        /* The converter can have appended valid rows before rejecting one. */
        fdt_delprop(dt, dart, tunable.fdt_name);
        dt_dart_index_adjust(idx, dart, (int)fdt_size_dt_struct(dt) - (int)before);
        printf("FDT: rejected ADT DART table %s at 0x%lx\n", adt_name, address);
        return -1;
    }
    dt_dart_index_adjust(idx, dart, (int)fdt_size_dt_struct(dt) - (int)before);

    printf("FDT: copied ADT DART table %s to 0x%lx\n", adt_name, address);
    return 0;
}

/*
 * Copy every DART register table independently. Do not infer DART identity
 * from a consumer's phandle order: ADT reg[N] and the DT DART's translated
 * register address must name the same physical window.
 */
/*
 * Copy every ADT DART table to the enabled DART at its address that has none. With @only (a
 * NULL-terminated list of ADT node name prefixes), only those ADT DARTs are copied.
 */
static void dt_copy_dart_tunables(const char *const *only)
{
    int path[8];
    int arm_io = adt_path_offset_trace(adt, "/arm-io", path);
    int depth = 0;

    if (arm_io < 0) {
        printf("ADT: /arm-io absent, DART tunables not copied\n");
        return;
    }
    while (depth < (int)ARRAY_SIZE(path) && path[depth])
        depth++;
    if (depth + 1 >= (int)ARRAY_SIZE(path)) {
        printf("ADT: /arm-io path too deep, DART tunables not copied\n");
        return;
    }
    path[depth + 1] = 0;

    struct dt_dart_index dart_idx;
    dt_dart_index_init(&dart_idx);

    int node = arm_io;
    ADT_FOREACH_CHILD(adt, node)
    {
        const char *name = adt_get_name(adt, node);

        if (!name || strncmp(name, "dart-", 5))
            continue;
        if (only) {
            const char *const *prefix = only;

            while (*prefix && strncmp(name, *prefix, strlen(*prefix)))
                prefix++;
            if (!*prefix)
                continue;
        }
        path[depth] = node;

        for (unsigned int instance = 0; instance < 64; instance++) {
            char prop[40];
            u64 address;

            if (adt_get_reg(adt, path, "reg", instance, &address, NULL) < 0)
                break;
            snprintf(prop, sizeof(prop), "dart-tunables-instance-%u", instance);
            if (!adt_getprop(adt, node, prop, NULL)) {
                /*
                 * Preserve the PCIe-C handoff contract: an empty instance-0
                 * list says that this ADT was inspected and requests no
                 * writes. The old PCIe-C-only path emitted this marker too.
                 */
                if (!instance && !strncmp(name, "dart-apciec", 11)) {
                    int dart = dt_dart_index_find(&dart_idx, address);

                    if (dart >= 0 && !fdt_getprop(dt, dart, "apple,tunable", NULL)) {
                        u32 before = fdt_size_dt_struct(dt);
                        if (fdt_setprop_empty(dt, dart, "apple,tunable") < 0)
                            printf("FDT: could not mark empty PCIe-C DART table at 0x%lx\n",
                                   address);
                        else
                            printf("FDT: ADT PCIe-C DART at 0x%lx requests no tunables\n", address);
                        dt_dart_index_adjust(&dart_idx, dart,
                                             (int)fdt_size_dt_struct(dt) - (int)before);
                    }
                }
                continue;
            }

            /* Fail soft and continue with every other DART instance. */
            dt_copy_dart_tunable(&dart_idx, node, prop, address);
        }
    }

    free(dart_idx.entries);
}

static u8 crc8(u8 *b, size_t len)
{
    u8 value = 0xff;

    for (unsigned i = 0; i < len; i++) {
        value /*= value*/ ^= b[i];
        for (unsigned j = 0; j < 8; j++)
            value = (value << 1) ^ ((value & 0x80) ? 7 : 0);
    }

    return value;
}

static int dt_copy_usb4_drom(const char *adt_path, const char *dt_alias, u64 router_uuid)
{
    u8 drom[256];

    int adt_node = adt_path_offset(adt, adt_path);
    if (adt_node < 0)
        return -1;

    const char *fdt_path = fdt_get_alias(dt, dt_alias);
    if (fdt_path == NULL)
        bail("FDT: Unable to find alias %s\n", dt_alias);

    int fdt_node = fdt_path_offset(dt, fdt_path);
    if (fdt_node < 0)
        bail("FDT: Unable to find path %s for alias %s\n", fdt_path, dt_alias);

    u32 drom_len;
    const u8 *drom_blob = adt_getprop(adt, adt_node, "thunderbolt-drom", &drom_len);
    if (!drom_blob || drom_len < 1 + sizeof(router_uuid))
        bail("ADT: Failed to get thunderbolt-drom\n");

    if (drom_len > sizeof(drom))
        bail("ADT: thunderbolt-drom exceed buffer size (%u > %zu)\n", drom_len, sizeof(drom));

    memcpy(drom, drom_blob, drom_len);
    memcpy(&drom[1], &router_uuid, sizeof(router_uuid));

    drom[0] = crc8(&drom[1], 8);

    return fdt_setprop(dt, fdt_node, "apple,thunderbolt-drom", drom, drom_len);
}

static int dt_copy_acio_tunables_to(int adt_node, int fdt_node,
                                    const struct adt_tunable_info *tunables, size_t n_tunables)
{
    int ret;

    for (size_t i = 0; i < n_tunables; ++i) {
        ret = dt_append_acio_tunable(adt_node, fdt_node, &tunables[i]);
        if (ret)
            bail_cleanup("ADT: unable to convert '%s' tunable", tunables[i].adt_name);
    }

    return 0;

err:
    for (size_t i = 0; i < n_tunables; ++i)
        fdt_delprop(dt, fdt_node, tunables[i].fdt_name);

    return -1;
}

static int dt_copy_acio_tunables(const char *adt_path, const char *dt_alias,
                                 const struct adt_tunable_info *tunables, size_t n_tunables)
{
    int adt_node = adt_path_offset(adt, adt_path);
    if (adt_node < 0)
        return -1;

    const char *fdt_path = fdt_get_alias(dt, dt_alias);
    if (fdt_path == NULL)
        bail("FDT: Unable to find alias %s\n", dt_alias);

    int fdt_node = fdt_path_offset(dt, fdt_path);
    if (fdt_node < 0)
        bail("FDT: Unable to find path %s for alias %s\n", fdt_path, dt_alias);

    return dt_copy_acio_tunables_to(adt_node, fdt_node, tunables, n_tunables);
}

/*
 * The node an alias names, each path component matched exactly: libfdt's
 * fdt_path_offset() also matches "soc" against "soc@200000000" and takes
 * the first, and the T6050 trees have both a "soc@200000000" and a "soc".
 */
static int dt_alias_node_exact(const char *alias)
{
    const char *path = fdt_get_alias(dt, alias);
    int node = 0;

    if (!path || path[0] != '/')
        return -FDT_ERR_NOTFOUND;
    while (*path) {
        const char *end;
        size_t len;
        int child, found = -FDT_ERR_NOTFOUND;

        while (*path == '/')
            path++;
        if (!*path)
            break;
        end = strchr(path, '/');
        len = end ? (size_t)(end - path) : strlen(path);
        fdt_for_each_subnode(child, dt, node)
        {
            int name_len;
            const char *name = fdt_get_name(dt, child, &name_len);

            if (name && (size_t)name_len == len && !memcmp(name, path, len)) {
                found = child;
                break;
            }
        }
        if (found < 0)
            return found;
        node = found;
        path += len;
    }
    return node;
}

/*
 * The LLT escalation detectors of the display engines' own ADMACs (T6050
 * /arm-io/admac-<engine>-ced-ssw, the ADMAC that feeds the engine's
 * DisplayPort audio): their ADT tunables, for each one the DT names by its
 * admac-<engine>-control alias. apple-admac applies them before each stream
 * and leaves the block as it is without them.
 */
static const struct adt_tunable_info admac_control_tunables[] = {
    {"ced-tunables", "apple,tunable-ced", 0x0, 0x4000, true},
    {"ssw-tunables", "apple,tunable-ssw", 0x0, 0x4000, true},
};

static void dt_set_admac_control_tunables(void)
{
    static const char *const engines[] = {"disp0", "dispext0", "dispext1", "dispext2", "dispext3"};
    char adt_path[48];
    char fdt_alias[40];

    for (size_t i = 0; i < ARRAY_SIZE(engines); i++) {
        snprintf(fdt_alias, sizeof(fdt_alias), "admac-%s-control", engines[i]);
        if (!fdt_get_alias(dt, fdt_alias))
            continue;
        snprintf(adt_path, sizeof(adt_path), "/arm-io/admac-%s-ced-ssw", engines[i]);
        int adt_node = adt_path_offset(adt, adt_path);
        int fdt_node = dt_alias_node_exact(fdt_alias);
        if (adt_node < 0 || fdt_node < 0 ||
            dt_copy_acio_tunables_to(adt_node, fdt_node, admac_control_tunables,
                                     ARRAY_SIZE(admac_control_tunables)))
            printf("kboot: no ADT tunables for %s (%s: %d, DT: %d)\n", fdt_alias, adt_path,
                   adt_node, fdt_node);
        else
            printf("kboot: %s: ADT tunables copied\n", fdt_alias);
    }
}

/* The router generation is in the ADT: "acio" for v1, "acio,v2" for v2. */
static bool adt_acio_is_v2(int adt_node)
{
    return adt_is_compatible(adt, adt_node, "acio,v2");
}

/*
 * Which /arm-io/acioN register is the root complex block that the DT names
 * its cio@ node after. v1 routers list a 0x30004 window ahead of it (reg 2),
 * v2 routers drop that window (reg 1).
 */
static int adt_acio_rc_regnum(void)
{
    char adt_path[32];

    for (int i = 0; i < MAX_CIO_DEVS; ++i) {
        snprintf(adt_path, sizeof(adt_path), "/arm-io/acio%d", i);
        int node = adt_path_offset(adt, adt_path);
        if (node >= 0)
            return adt_acio_is_v2(node) ? 1 : 2;
    }

    return 2;
}

/* A named reg entry at its bus's #address-cells and #size-cells. */
static int dt_get_named_reg(int node, const char *name, u64 *base, u64 *size)
{
    int index = fdt_stringlist_search(dt, node, "reg-names", name);
    int bus = fdt_parent_offset(dt, node);
    int len;

    if (index < 0 || bus < 0)
        return -1;

    int ac = fdt_address_cells(dt, bus);
    int sc = fdt_size_cells(dt, bus);
    const fdt32_t *reg = fdt_getprop(dt, node, "reg", &len);
    if (ac < 1 || ac > 2 || sc < 1 || sc > 2 || !reg ||
        len < (int)((index + 1) * (ac + sc) * sizeof(*reg)))
        return -1;

    reg += index * (ac + sc);
    if (base)
        *base = ac == 2 ? ((u64)fdt32_ld(reg) << 32) | fdt32_ld(reg + 1) : fdt32_ld(reg);
    reg += ac;
    *size = sc == 2 ? ((u64)fdt32_ld(reg) << 32) | fdt32_ld(reg + 1) : fdt32_ld(reg);
    return 0;
}

/*
 * The router's AP firmware window takes its own table. The kernel applies it
 * only to a router whose reg names that window ("router-ap-fw"), so it is
 * copied only to such a router, and each row must fall inside that window.
 * A tree that still carries the table keeps it.
 */
static void dt_copy_router_ap_fw_tunable(int adt_node, const char *fdt_alias)
{
    const char *fdt_path = fdt_get_alias(dt, fdt_alias);
    int fdt_node = fdt_path ? fdt_path_offset(dt, fdt_path) : -1;
    struct adt_tunable_info tunable = {
        .adt_name = "pcie_router_ap_fw",
        .fdt_name = "apple,tunable-router-ap-fw",
    };
    u64 size;

    if (fdt_node < 0 || fdt_getprop(dt, fdt_node, tunable.fdt_name, NULL) ||
        dt_get_named_reg(fdt_node, "router-ap-fw", NULL, &size))
        return;

    tunable.reg_size = size;
    if (dt_append_acio_tunable(adt_node, fdt_node, &tunable)) {
        /* The converter can have appended valid rows before rejecting one. */
        fdt_delprop(dt, fdt_node, tunable.fdt_name);
        printf("kboot: %s: router AP firmware tunable not copied\n", fdt_alias);
    }
}

static int dt_set_acio_tunables(void)
{
    char adt_path[32];
    char fdt_alias[32];
    u64 router_uuid = rust_usb4_router_uuid();

    if (!router_uuid)
        bail("ADT: unable to generate USB4 router UUID\n");

    for (int i = 0; i < MAX_CIO_DEVS; ++i) {
        const struct adt_tunable_info *nhi_tunables = usb4_nhi_tunables;
        size_t n_nhi_tunables = ARRAY_SIZE(usb4_nhi_tunables);

        snprintf(adt_path, sizeof(adt_path), "/arm-io/acio%d", i);
        int adt_node = adt_path_offset(adt, adt_path);
        if (adt_node < 0)
            continue;
        if (adt_acio_is_v2(adt_node)) {
            nhi_tunables = usb4_v2_nhi_tunables;
            n_nhi_tunables = ARRAY_SIZE(usb4_v2_nhi_tunables);
        }

        /*
         * Each of the port's three nodes is looked up by its own alias. A node the device tree
         * does not describe (neither spelling of its alias, as on a T8152 tree that names only
         * usb4-3-acio) is left alone without a log line; the others are handled as before.
         */
        snprintf(fdt_alias, sizeof(fdt_alias), "usb4_%d_rc", i);
        if (!fdt_get_alias(dt, fdt_alias))
            snprintf(fdt_alias, sizeof(fdt_alias), "usb4-%d-acio", i);
        if (fdt_get_alias(dt, fdt_alias)) {
            dt_copy_acio_tunables(adt_path, fdt_alias, usb4_rc_tunables,
                                  sizeof(usb4_rc_tunables) / sizeof(*usb4_rc_tunables));
            dt_copy_router_ap_fw_tunable(adt_node, fdt_alias);
        }

        snprintf(fdt_alias, sizeof(fdt_alias), "usb4_%d_pcie_adapter", i);
        if (!fdt_get_alias(dt, fdt_alias))
            snprintf(fdt_alias, sizeof(fdt_alias), "usb4-%d-pcie-adapter", i);
        if (fdt_get_alias(dt, fdt_alias))
            dt_copy_acio_tunables(adt_path, fdt_alias, usb4_pcie_adapter_tunables,
                                  sizeof(usb4_pcie_adapter_tunables) /
                                      sizeof(*usb4_pcie_adapter_tunables));

        snprintf(fdt_alias, sizeof(fdt_alias), "usb4_%d_nhi", i);
        if (!fdt_get_alias(dt, fdt_alias))
            snprintf(fdt_alias, sizeof(fdt_alias), "usb4-%d-nhi", i);
        if (fdt_get_alias(dt, fdt_alias)) {
            dt_copy_acio_tunables(adt_path, fdt_alias, nhi_tunables, n_nhi_tunables);
            dt_copy_usb4_drom(adt_path, fdt_alias, router_uuid | i);
        }
    }

    return 0;
}

static const struct adt_tunable_info pciec_tunables[] = {
    {"atc-apcie-debug-tunables", "apple,tunable-debug", 0, 0x2000, true},
    {"atc-apcie-fabric-tunables", "apple,tunable-fabric", 0, 0x4000, true},
    {"atc-apcie-rc-tunables", "apple,tunable-rc", 0, 0x4000, true},
};
static const struct adt_tunable_info pciec_port_tunable = {
    .adt_name = "apcie-config-tunables",
    .fdt_name = "apple,tunable",
    .reg_offset = 0,
    .reg_size = 0x4000,
    .required = true,
};

static int dt_copy_pciec_tunables(const char *adt_path, const char *dt_alias)
{
    int ret;
    int adt_node = adt_path_offset(adt, adt_path);

    if (adt_node < 0)
        return -1;

    const char *fdt_path = fdt_get_alias(dt, dt_alias);
    if (fdt_path == NULL)
        bail("FDT: Unable to find alias %s\n", dt_alias);

    int fdt_node = fdt_path_offset(dt, fdt_path);
    if (fdt_node < 0)
        bail("FDT: Unable to find path %s for alias %s\n", fdt_path, dt_alias);

    int fdt_port_node = fdt_first_subnode(dt, fdt_node);
    if (fdt_port_node < 0)
        bail("FDT: Unable to find port node for %s\n", fdt_path);

    ret = dt_append_acio_tunable(adt_node, fdt_port_node, &pciec_port_tunable);
    if (ret)
        bail_cleanup("PCIEC: unable to convert '%s' tunable", pciec_tunables[0].adt_name);

    for (size_t i = 0; i < sizeof(pciec_tunables) / sizeof(*pciec_tunables); ++i) {
        ret = dt_append_acio_tunable(adt_node, fdt_node, &pciec_tunables[i]);
        if (ret)
            bail_cleanup("PCIEC: unable to convert '%s' tunable", pciec_tunables[i].adt_name);
    }

    return 0;

err:
    for (size_t i = 0; i < sizeof(pciec_tunables) / sizeof(*pciec_tunables); ++i)
        fdt_delprop(dt, fdt_node, pciec_tunables[i].fdt_name);
    fdt_delprop(dt, fdt_port_node, pciec_port_tunable.fdt_name);

    return -1;
}

static int dt_set_pcie_tunables(void)
{
    char adt_path[32];
    char fdt_alias[32];

    for (int i = 0; i < MAX_CIO_DEVS; ++i) {
        memset(adt_path, 0, sizeof(adt_path));
        snprintf(adt_path, sizeof(adt_path), "/arm-io/apciec%d", i);

        memset(fdt_alias, 0, sizeof(adt_path));
        snprintf(fdt_alias, sizeof(fdt_alias), "usb4_%d_pcie", i);
        if (!fdt_get_alias(dt, fdt_alias))
            snprintf(fdt_alias, sizeof(fdt_alias), "usb4-%d-pcie", i);

        dt_copy_pciec_tunables(adt_path, fdt_alias);
    }

    return 0;
}

static int dt_add_pcie_iommu(uint32_t *phandles, int *count, uint32_t phandle)
{
    if (!phandle || fdt_node_offset_by_phandle(dt, phandle) < 0)
        return -1;

    for (int i = 0; i < *count; i++)
        if (phandles[i] == phandle)
            return 0;

    if (*count >= 128)
        return -1;
    phandles[(*count)++] = phandle;
    return 0;
}

static int dt_pcie_iommu_cells(uint32_t phandle)
{
    int iommu = fdt_node_offset_by_phandle(dt, phandle);
    int len;
    if (iommu < 0)
        return -1;
    const fdt32_t *cells = fdt_getprop(dt, iommu, "#iommu-cells", &len);
    if (!cells || len != (int)sizeof(fdt32_t))
        return -1;
    return fdt32_ld(cells) <= 16 ? (int)fdt32_ld(cells) : -1;
}

static int dt_collect_pcie_iommus(int node, uint32_t *phandles, int *count)
{
    int len;
    const fdt32_t *map = fdt_getprop(dt, node, "iommu-map", &len);
    if (map) {
        if (len % (int)sizeof(fdt32_t))
            return -1;
        for (int i = 0; i < len / (int)sizeof(fdt32_t);) {
            if (len / (int)sizeof(fdt32_t) - i < 3)
                return -1;
            uint32_t phandle = fdt32_ld(&map[i + 1]);
            int cells = dt_pcie_iommu_cells(phandle);
            if (cells < 0 || len / (int)sizeof(fdt32_t) - i < 3 + cells ||
                dt_add_pcie_iommu(phandles, count, phandle))
                return -1;
            i += 3 + cells;
        }
    } else if (len != -FDT_ERR_NOTFOUND) {
        return -1;
    }

    const fdt32_t *iommus = fdt_getprop(dt, node, "iommus", &len);
    if (!iommus)
        return len == -FDT_ERR_NOTFOUND ? 0 : -1;
    if (len % (int)sizeof(fdt32_t))
        return -1;

    for (int i = 0; i < len / (int)sizeof(fdt32_t);) {
        uint32_t phandle = fdt32_ld(&iommus[i]);
        int cells = dt_pcie_iommu_cells(phandle);
        if (cells < 0 || cells > len / (int)sizeof(fdt32_t) - i - 1 ||
            dt_add_pcie_iommu(phandles, count, phandle))
            return -1;
        i += 1 + cells;
    }

    return 0;
}

static bool dt_is_pcie_mapper(int node)
{
    const char *name = fdt_get_name(dt, node, NULL);
    return (name && (!strncmp(name, "piodma", 6) || !strncmp(name, "pio-dma", 7) ||
                     !strncmp(name, "mapper", 6) || !strncmp(name, "iommu-mapper", 12))) ||
           !fdt_node_check_compatible(dt, node, "apple,t8140-pcie-piodma") ||
           !fdt_node_check_compatible(dt, node, "iommu-mapper");
}

static int dt_disable_pcie_mappers(int parent)
{
    int nodes[64];
    int count = 0;
    int depth = 0;
    int node = parent;

    while ((node = fdt_next_node(dt, node, &depth)) >= 0 && depth > 0) {
        if (!dt_is_pcie_mapper(node))
            continue;
        if (count >= (int)ARRAY_SIZE(nodes))
            return -1;
        nodes[count++] = node;
    }
    if (node < 0 && node != -FDT_ERR_NOTFOUND)
        return -1;

    for (int i = count - 1; i >= 0; i--) {
        printf("FDT: disabling PCIe mapper/PIO-DMA %s\n", fdt_get_name(dt, nodes[i], NULL));
        if (fdt_setprop_string(dt, nodes[i], "status", "disabled") < 0)
            return -1;
    }
    return 0;
}

static int dt_disable_t8140_piodma(void)
{
    static const char *const compatibles[] = {
        "apple,t8140-piodma-diagnostic",
        "apple,t8140-pcie-piodma",
    };
    for (size_t i = 0; i < ARRAY_SIZE(compatibles); i++) {
        int node = -1;
        while ((node = fdt_node_offset_by_compatible(dt, node, compatibles[i])) >= 0) {
            if (fdt_setprop_string(dt, node, "status", "disabled"))
                return -1;
        }
        if (node != -FDT_ERR_NOTFOUND)
            return -1;
    }
    return 0;
}

static int dt_disable_t8140_pcie(void)
{
    if (dt_disable_t8140_piodma())
        return -1;
    int nodes[64];
    int count = 0;
    int node = -1;
    uint32_t iommus[128];
    int iommu_count = 0;

    while ((node = fdt_node_offset_by_prop_value(dt, node, "device_type", "pci", sizeof("pci"))) >=
           0) {
        if (count >= (int)ARRAY_SIZE(nodes)) {
            printf("FDT: too many PCIe controller or port nodes\n");
            return -1;
        }
        if (dt_collect_pcie_iommus(node, iommus, &iommu_count)) {
            printf("FDT: invalid PCIe IOMMU reference in %s\n", fdt_get_name(dt, node, NULL));
            return -1;
        }
        nodes[count++] = node;
    }
    if (node != -FDT_ERR_NOTFOUND)
        return -1;

    /* Work backwards so inserting a property cannot move an earlier offset. */
    for (int i = count - 1; i >= 0; i--) {
        if (dt_disable_pcie_mappers(nodes[i]))
            return -1;
        if (fdt_setprop_string(dt, nodes[i], "status", "disabled") < 0)
            return -1;
    }

    /* Resolve each phandle again: the PCIe status writes can move DART nodes. */
    for (int i = 0; i < iommu_count; i++) {
        node = fdt_node_offset_by_phandle(dt, iommus[i]);
        if (node < 0 || dt_disable_pcie_mappers(node))
            return -1;
        node = fdt_node_offset_by_phandle(dt, iommus[i]);
        if (node < 0)
            return -1;
        printf("FDT: disabling PCIe IOMMU %s (phandle %u)\n", fdt_get_name(dt, node, NULL),
               iommus[i]);
        if (fdt_setprop_string(dt, node, "status", "disabled") < 0)
            return -1;
    }

    printf("FDT: T8140 APCIe skipped; disabled %d PCIe controller/port nodes and %d IOMMUs\n",
           count, iommu_count);
    return 0;
}

static int dt_get_iommu_node(int node, u32 num)
{
    int len;
    assert(num < 32);
    const void *prop = fdt_getprop(dt, node, "iommus", &len);
    if (!prop || len < 0 || (u32)len < 8 * (num + 1)) {
        printf("FDT: unexpected 'iommus' prop / len %d\n", len);
        return -FDT_ERR_NOTFOUND;
    }

    const fdt32_t *iommus = prop;
    uint32_t phandle = fdt32_ld(&iommus[num * 2]);

    return fdt_node_offset_by_phandle(dt, phandle);
}

static dart_dev_t *dt_init_dart_by_node(int node, u32 num)
{
    int len;
    assert(num < 32);
    const void *prop = fdt_getprop(dt, node, "iommus", &len);
    if (!prop || len < 8) {
        printf("FDT: unexpected 'iommus' prop / len %d\n", len);
        return NULL;
    }

    const fdt32_t *iommus = prop;
    u32 cells = (u32)len / 4;
    u32 off = 0;
    for (u32 i = 0; i < num; i++) {
        if (off >= cells) {
            printf("FDT: 'iommus' index %u out of range (len %d)\n", num, len);
            return NULL;
        }
        int dnode = fdt_node_offset_by_phandle(dt, fdt32_ld(&iommus[off]));
        u32 icells = 1;
        if (dnode >= 0) {
            int clen;
            const fdt32_t *cp = fdt_getprop(dt, dnode, "#iommu-cells", &clen);
            if (cp && clen == 4)
                icells = fdt32_ld(cp);
        }
        off += 1 + icells;
    }
    if (off + 2 > cells) {
        printf("FDT: unexpected 'iommus' prop / len %d for index %u\n", len, num);
        return NULL;
    }

    u32 iommu_phandle = fdt32_ld(&iommus[off]);
    u32 iommu_stream = fdt32_ld(&iommus[off + 1]);

    printf("FDT: iommu phande:%u stream:%u\n", iommu_phandle, iommu_stream);

    if (chip_id == T8140)
        return dart_init_fdt_locked(dt, iommu_phandle, iommu_stream);
    return dart_init_fdt(dt, iommu_phandle, iommu_stream, true);
}

static u64 dart_get_mapping(dart_dev_t *dart, const char *path, u64 paddr, size_t size)
{
    u64 iova = dart_search_range(dart, paddr, size);
    if (DART_IS_ERR(iova)) {
        printf("ADT: %s paddr: 0x%lx is not contiguously mapped\n", path, paddr);
        return iova;
    }
    return iova;
}

static int dt_device_set_reserved_mem(int node, const char *name, uint32_t phandle, u64 iova,
                                      u64 size)
{
    int ret;

    ret = fdt_appendprop_u32(dt, node, "iommu-addresses", phandle);
    if (ret != 0)
        bail("FDT: could not append phandle to '%s.iommu-addresses' property: %d\n", name, ret);

    ret = fdt_appendprop_u64(dt, node, "iommu-addresses", iova);
    if (ret != 0)
        bail("FDT: could not append iova to '%s.iommu-addresses' property: %d\n", name, ret);

    ret = fdt_appendprop_u64(dt, node, "iommu-addresses", size);
    if (ret != 0)
        bail("FDT: could not append size to '%s.iommu-addresses' property: %d\n", name, ret);

    return 0;
}

static int dt_device_set_reserved_mem_from_dart(int node, dart_dev_t *dart, const char *device,
                                                const char *name, uint32_t phandle, u64 paddr,
                                                u64 size)
{
    u64 iova = dart_get_mapping(dart, name, paddr, size);
    if (DART_IS_ERR(iova)) {
        printf("FDT: %s DART %s: no contiguous mapping for PA 0x%lx size 0x%lx\n", device, name,
               paddr, size);
        if (chip_id == T8140) {
            u64 first = dart_search_range(dart, paddr, SZ_16K);
            if (DART_IS_ERR(first)) {
                printf("FDT: %s DART %s: first PA 0x%lx has no IOVA\n", device, name, paddr);
            } else {
                size_t pages = ALIGN_UP(size, SZ_16K) / SZ_16K;
                for (size_t page = 0; page < pages; page++) {
                    u64 check_iova = first + page * SZ_16K;
                    u64 expected = paddr + page * SZ_16K;
                    u64 actual = (u64)dart_translate_silent(dart, check_iova);
                    if (actual != expected) {
                        printf("FDT: %s DART %s: IOVA 0x%lx expected PA 0x%lx, got 0x%lx"
                               " (range IOVA 0x%lx size 0x%lx)\n",
                               device, name, check_iova, expected, actual, first, size);
                        break;
                    }
                }
            }
        }
        /* A T8140 reservation must never claim a device without a complete,
         * inherited DART view of every page in the range. */
        return chip_id == T8140 ? -1 : 0;
    }

    if (chip_id == T8140)
        printf("FDT: %s DART %s: IOVA 0x%lx -> PA 0x%lx size 0x%lx validated\n", device, name, iova,
               paddr, size);
    /* dart_search returns a page-table offset without the bus address's
     * high bits. On T8142 the display DARTs translate a size-aligned window
     * high in the bus address space (64 GiB at 1 TiB); add the window base so
     * Linux reserves the IOVA the device actually uses.
     */
    if (!fdt_node_check_compatible(dt, 0, "apple,t8142")) {
        int owner = fdt_node_offset_by_phandle(dt, phandle);
        int iommu = owner < 0 ? owner : dt_get_iommu_node(owner, 0);
        int len = 0;
        const fdt64_t *range = iommu < 0 ? NULL : fdt_getprop(dt, iommu, "apple,dma-range", &len);
        if (range && len == 16) {
            u64 base = fdt64_ld(&range[0]), span = fdt64_ld(&range[1]);
            if (span && !(span & (span - 1)) && base >= span && !(base & (span - 1)) && iova < span)
                iova |= base;
        }
    }

    return dt_device_set_reserved_mem(node, name, phandle, iova, size);
}

static int dt_get_or_add_reserved_mem(const char *node_name, const char *compat, bool nomap,
                                      u64 paddr, size_t size)
{
    int ret;
    int resv_node = fdt_path_offset(dt, "/reserved-memory");
    if (resv_node < 0)
        bail("FDT: '/reserved-memory' not found\n");

    int node = fdt_subnode_offset(dt, resv_node, node_name);
    if (node < 0) {
        node = fdt_add_subnode(dt, resv_node, node_name);
        if (node < 0)
            bail("FDT: failed to add node '%s' to  '/reserved-memory'\n", node_name);

        uint32_t phandle;
        ret = fdt_generate_phandle(dt, &phandle);
        if (ret)
            bail("FDT: failed to generate phandle: %d\n", ret);

        ret = fdt_setprop_u32(dt, node, "phandle", phandle);
        if (ret != 0)
            bail("FDT: couldn't set '%s.phandle' property: %d\n", node_name, ret);
    }

    u64 reg[2] = {cpu_to_fdt64(paddr), cpu_to_fdt64(size)};
    ret = fdt_setprop(dt, node, "reg", reg, sizeof(reg));
    if (ret != 0)
        bail("FDT: couldn't set '%s.reg' property: %d\n", node_name, ret);

    ret = fdt_setprop_string(dt, node, "compatible", compat);
    if (ret != 0)
        bail("FDT: couldn't set '%s.compatible' property: %d\n", node_name, ret);

    if (nomap) {
        ret = fdt_setprop_empty(dt, node, "no-map");
        if (ret != 0)
            bail("FDT: couldn't set '%s.no-map' property: %d\n", node_name, ret);
    }

    return node;
}

static int dt_device_add_mem_region(const char *alias, uint32_t phandle, const char *name)
{
    int ret;
    int dev_node = fdt_path_offset(dt, alias);
    if (dev_node < 0)
        bail("FDT: failed to get node for alias '%s'\n", alias);

    ret = fdt_appendprop_u32(dt, dev_node, "memory-region", phandle);
    if (ret != 0)
        bail("FDT: failed to append to 'memory-region' property\n");

    dev_node = fdt_path_offset(dt, alias);
    if (dev_node < 0)
        bail("FDT: failed to update node for alias '%s'\n", alias);

    if (!name)
        return 0;

    ret = fdt_appendprop_string(dt, dev_node, "memory-region-names", name);
    if (ret != 0)
        bail("FDT: failed to append to 'memory-region-names' property\n");

    return 0;
}

/*
 * Keep a loader-owned live buffer mapped for the kernel: a reserved-memory region for its pages
 * whose iommu-addresses give the IOVA the IOP uses, referenced from the DCP's memory-region. The
 * kernel rebuilds a display DART's translations from these regions when it takes the stream over,
 * so a buffer without one is no longer mapped once it does.
 */
static int dt_reserve_live_rtkit_buffer(const char *path, const char *alias,
                                        const struct rtkit_live_buffer *b)
{
    char node_name[64], region_name[32];
    int dev = fdt_path_offset(dt, path);
    uint32_t dev_phandle = dev < 0 ? 0 : fdt_get_phandle(dt, dev);

    /* iommu-addresses names the device by phandle; give it one if the DT did not */
    if (dev >= 0 && !dev_phandle &&
        (fdt_generate_phandle(dt, &dev_phandle) ||
         fdt_setprop_u32(dt, dev, "phandle", dev_phandle)))
        dev_phandle = 0;
    if (!dev_phandle)
        bail("FDT: live RTKit: no phandle for %s\n", path);
    snprintf(node_name, sizeof(node_name), "%s-rtkit-ep%u@%lx", alias, b->ep, b->phys);
    snprintf(region_name, sizeof(region_name), "rtkit-ep%u", b->ep);

    /*
     * no-map: the kernel maps these pages write-combined for the DCP, so they must not also sit
     * in its cacheable linear map.
     */
    int mem = dt_get_or_add_reserved_mem(node_name, "apple,asc-mem", true, b->phys, b->size);
    if (mem < 0)
        return mem;
    uint32_t mem_phandle = fdt_get_phandle(dt, mem);
    if (dt_device_set_reserved_mem(mem, node_name, dev_phandle, b->iova, b->size))
        return -1;
    return dt_device_add_mem_region(path, mem_phandle, region_name);
}

static int dt_set_dcp_firmware(const char *alias)
{
    const char *path = fdt_get_alias(dt, alias);

    /* A complete DT need not provide an alias for every external DCP. */
    if (!path && alias[0] == '/')
        path = alias;

    if (!path)
        return 0;

    int node = fdt_path_offset(dt, path);
    if (node < 0)
        return 0;

    if (firmware_set_fdt(dt, node, "apple,firmware-version", &os_firmware) < 0)
        bail("FDT: Could not set apple,firmware-version for %s\n", path);

    const struct fw_version_info *compat;

    switch (os_firmware.version) {
        case V12_3_1:
        case V12_4:
            compat = &fw_versions[V12_3];
            break;
        case V13_5B4:
        case V13_5:
        case V13_6_1:
            compat = &fw_versions[V13_5];
            break;
        case V14_7:
            compat = &fw_versions[V14_7];
            break;
        default:
            compat = &os_firmware;
            break;
    }

    if (firmware_set_fdt(dt, node, "apple,firmware-compat", compat) < 0)
        bail("FDT: Could not set apple,firmware-compat for %s\n", path);

    return 0;
}

/*
 * The T600x loader owns the external DCP handoff. Publish its explicitly
 * disabled Type-C routes and controller together, after firmware reservation.
 * Keep other chips' route ownership (notably the T8122 kernel gate) intact.
 */
static int dt_enable_dcp_with_typec_routes(const char *alias)
{
    int node = fdt_path_offset(dt, alias);
    if (node < 0)
        return node;
    /* Other SoCs keep the original single-property enable path. */
    if (chip_id != T6000 && chip_id != T6001 && chip_id != T6002)
        return fdt_setprop_string(dt, node, "status", "okay");

    int routes = fdt_subnode_offset(dt, node, "typec-routes");
    if (routes < 0 && routes != -FDT_ERR_NOTFOUND)
        return routes;
    /* A controller without routes, such as the internal DCP, has nothing to publish with it. */
    if (routes == -FDT_ERR_NOTFOUND)
        return fdt_setprop_string(dt, node, "status", "okay");

    void *original = dt;
    size_t capacity = fdt_totalsize(original);
    void *scratch = malloc(capacity);
    if (!scratch) {
        /* Without the transaction, enable the controller as before; leave route statuses alone. */
        printf("FDT: no memory to publish the %s Type-C routes; leaving route statuses unchanged\n",
               alias);
        return fdt_setprop_string(dt, node, "status", "okay");
    }
    memcpy(scratch, original, capacity);
    dt = scratch;

    int ret = 0;
    node = fdt_path_offset(dt, alias);
    routes = node < 0 ? node : fdt_subnode_offset(dt, node, "typec-routes");
    if (routes < 0) {
        ret = routes;
        goto out;
    }
    int route;
    fdt_for_each_subnode(route, dt, routes)
    {
        int len = 0;
        const char *status = fdt_getprop(dt, route, "status", &len);
        if (!status) {
            if (len == -FDT_ERR_NOTFOUND)
                continue;
            ret = len;
            goto out;
        }
        /* Do not turn a reserved, failed or malformed route on. */
        if (len != sizeof("disabled") || memcmp(status, "disabled", len))
            continue;
        ret = fdt_setprop_string(dt, route, "status", "okay");
        if (ret)
            goto out;
    }
    if (route != -FDT_ERR_NOTFOUND) {
        ret = route;
        goto out;
    }

    /* Resolve the owner again after editing its route properties. */
    node = fdt_path_offset(dt, alias);
    ret = node < 0 ? node : fdt_setprop_string(dt, node, "status", "okay");
out:
    dt = original;
    if (!ret)
        memcpy(original, scratch, capacity);
    free(scratch);
    return ret;
}

struct disp_mapping {
    char region_adt[24];
    char mem_fdt[24];
    bool map_dcp;
    bool map_disp;
    bool map_piodma;
    u32 disp_iommu_idx;
};

struct mem_region {
    u64 paddr;
    u64 size;
};

/*
 * A display device that does not resolve. A DT without that alias does not describe the device
 * (an older DT without display nodes): skip it, as on any chip. An alias that is there but does
 * not resolve, or an absolute path a caller took from the DT, names a device the DT describes:
 * reserving its memory without it would hand the OS a device whose DMA view is unknown, so refuse.
 */
static int dt_display_node_unresolved(const char *name)
{
    if (name[0] != '/' && !fdt_get_alias(dt, name)) {
        printf("FDT: no '%s' alias, the device tree describes no such display device\n", name);
        return 0;
    }
    printf("FDT: could not resolve '%s', refusing its display reservations\n", name);
    return -1;
}

static int dt_add_reserved_regions(const char *dcp_alias, const char *disp_alias,
                                   const char *piodma_alias, const char *compat,
                                   struct disp_mapping *maps, struct mem_region *region,
                                   u32 num_maps)
{
    int ret = 0;
    dart_dev_t *dart_dcp = NULL, *dart_disp = NULL, *dart_piodma = NULL;
    uint32_t dcp_phandle = 0, disp_phandle = 0, piodma_phandle = 0;

    /* Resolve each display device; dt_display_node_unresolved() decides whether a missing
     * one is an old DT without display nodes (no error) or a broken one (refused).
     * Otherwise init each dart and retrieve the node's phandle.
     */
    if (dcp_alias) {
        int dcp_node = fdt_path_offset(dt, dcp_alias);
        if (dcp_node < 0) {
            ret = dt_display_node_unresolved(dcp_alias);
            goto err; // cleanup
        }
        dart_dcp = dt_init_dart_by_node(dcp_node, 0);
        if (!dart_dcp)
            bail_cleanup("FDT: failed to init DART for '%s'\n", dcp_alias);
        dcp_phandle = fdt_get_phandle(dt, dcp_node);
    }

    if (disp_alias) {
        int disp_node = fdt_path_offset(dt, disp_alias);
        if (disp_node < 0) {
            ret = dt_display_node_unresolved(disp_alias);
            goto err; // cleanup
        }
        u32 disp_iommu_idx = num_maps ? maps[0].disp_iommu_idx : 0;
        dart_disp = dt_init_dart_by_node(disp_node, disp_iommu_idx);
        if (!dart_disp)
            bail_cleanup("FDT: failed to init DART for '%s'\n", disp_alias);
        disp_phandle = fdt_get_phandle(dt, disp_node);
    }

    if (piodma_alias) {
        int piodma_node = fdt_path_offset(dt, piodma_alias);
        if (piodma_node < 0) {
            ret = dt_display_node_unresolved(piodma_alias);
            goto err; // cleanup
        }

        dart_piodma = dt_init_dart_by_node(piodma_node, 0);
        if (!dart_piodma)
            bail_cleanup("FDT: failed to init DART for '%s'\n", piodma_alias);
        piodma_phandle = fdt_get_phandle(dt, piodma_node);
    }

    for (unsigned i = 0; i < num_maps; i++) {
        const char *name = maps[i].mem_fdt;
        char node_name[64];

        snprintf(node_name, sizeof(node_name), "%s@%lx", name, region[i].paddr);
        int mem_node =
            dt_get_or_add_reserved_mem(node_name, compat, true, region[i].paddr, region[i].size);
        if (mem_node < 0) {
            ret = mem_node;
            goto err;
        }

        uint32_t mem_phandle = fdt_get_phandle(dt, mem_node);

        if (maps[i].map_dcp && dart_dcp) {
            ret =
                dt_device_set_reserved_mem_from_dart(mem_node, dart_dcp, dcp_alias, node_name,
                                                     dcp_phandle, region[i].paddr, region[i].size);
            if (ret != 0)
                goto err;
        }
        if (maps[i].map_disp && dart_disp) {
            ret =
                dt_device_set_reserved_mem_from_dart(mem_node, dart_disp, disp_alias, node_name,
                                                     disp_phandle, region[i].paddr, region[i].size);
            if (ret != 0)
                goto err;
        }
        if (maps[i].map_piodma && dart_piodma) {
            ret = dt_device_set_reserved_mem_from_dart(mem_node, dart_piodma, piodma_alias,
                                                       node_name, piodma_phandle, region[i].paddr,
                                                       region[i].size);
            if (ret != 0)
                goto err;
        }

        /* modify device nodes after filling /reserved-memory to avoid
         * reloading mem_node's offset */
        if (maps[i].map_dcp && dcp_alias) {
            ret = dt_device_add_mem_region(dcp_alias, mem_phandle, maps[i].mem_fdt);
            if (ret < 0)
                goto err;
        }
        if (maps[i].map_disp && disp_alias) {
            ret = dt_device_add_mem_region(disp_alias, mem_phandle, maps[i].mem_fdt);
            if (ret < 0)
                goto err;
        }
        if (maps[i].map_piodma && piodma_alias) {
            ret = dt_device_add_mem_region(piodma_alias, mem_phandle, maps[i].mem_fdt);
            if (ret < 0)
                goto err;
        }
    }

    /* enable dart-disp0, it is disabled in device tree to avoid resetting
     * it and breaking display scanout when booting with old aura which
     * does not lock dart-disp0.
     */
    if (disp_alias && chip_id != T8140) {
        int disp_node = fdt_path_offset(dt, disp_alias);

        int dart_disp0 = dt_get_iommu_node(disp_node, 0);
        if (dart_disp0 < 0)
            bail_cleanup("FDT: failed to find 'dart-disp0'\n");

        if (fdt_setprop_string(dt, dart_disp0, "status", "okay") < 0)
            bail_cleanup("FDT: failed to enable 'dart-disp0'\n");
    }
    /* T8140 admission is published by its ownership-aware handoff. */
    if (chip_id != T8140) {
        /* Enable the owner and its loader-controlled routes atomically. */
        ret = dt_enable_dcp_with_typec_routes(dcp_alias);
        if (ret)
            bail_cleanup("FDT: failed to enable '%s'\n", dcp_alias);
    }

err:
    if (dart_dcp)
        dart_shutdown(dart_dcp);
    if (dart_disp)
        dart_shutdown(dart_disp);
    if (dart_piodma)
        dart_shutdown(dart_piodma);

    return ret;
}

static int dt_carveout_reserved_regions(const char *dcp_alias, const char *disp_alias,
                                        const char *piodma_alias, struct disp_mapping *maps,
                                        u32 num_maps)
{
    int ret = 0;

    struct mem_region region[MAX_DISP_MAPPINGS];

    assert(num_maps <= MAX_DISP_MAPPINGS);

    // return early if dcp_alias does not exists
    if (!fdt_get_alias(dt, dcp_alias))
        return 0;

    ret = dt_set_dcp_firmware(dcp_alias);
    if (ret)
        return ret;

    int node = adt_path_offset(adt, "/chosen/carveout-memory-map");
    if (node < 0)
        bail("ADT: '/chosen/carveout-memory-map' not found\n");

    /* read physical addresses of reserved memory regions */
    /* do this up front to avoid errors after modifying the DT */
    for (unsigned i = 0; i < num_maps; i++) {

        int ret;
        u64 phys_map[2];
        struct disp_mapping *map = &maps[i];
        const char *name = map->region_adt;

        ret = ADT_GETPROP_ARRAY(adt, node, name, phys_map);
        if (ret != sizeof(phys_map))
            bail("ADT: could not get carveout memory '%s'\n", name);
        if (!phys_map[0] || !phys_map[1])
            bail("ADT: carveout memory '%s'\n", name);

        region[i].paddr = phys_map[0];
        region[i].size = phys_map[1];
    }

    return dt_add_reserved_regions(dcp_alias, disp_alias, piodma_alias, "apple,asc-mem", maps,
                                   region, num_maps);
}

static struct disp_mapping disp_reserved_regions_vram[] = {
    // boot framebuffer, mapped to dart-disp0 sid 0 and dart-dcp sid 0/5
    {"vram", "framebuffer", true, true, false},
};

static int dt_vram_reserved_region(const char *dcp_alias, const char *disp_alias)
{
    int ret = 0;
    int adt_path[4];
    struct mem_region region;

    // return early if dcp_alias does not exists
    if (!fdt_get_alias(dt, dcp_alias))
        return 0;

    int node = adt_path_offset_trace(adt, "/vram", adt_path);

    if (node < 0)
        bail("ADT: '/vram' not found\n");

    int pp = 0;
    while (adt_path[pp])
        pp++;
    adt_path[pp + 1] = 0;

    ret = adt_get_reg(adt, adt_path, "reg", 0, &region.paddr, &region.size);
    if (ret < 0)
        bail("ADT: failed to read /vram/reg\n");

    struct disp_mapping vram_map = disp_reserved_regions_vram[0];
    if (dcp_alias && !strcmp(dcp_alias, "dcpext") &&
        !fdt_node_check_compatible(dt, 0, "apple,t8103"))
        vram_map.disp_iommu_idx = 1;

    return dt_add_reserved_regions(dcp_alias, disp_alias, NULL, "framebuffer", &vram_map, &region,
                                   1);
}

#define DART_T8110_PARAMS3          0x08
#define DART_T8110_PARAMS3_VA_WIDTH GENMASK(21, 16)

struct dt_dart_match {
    int adt_node;
    u64 base;
    u64 size;
};

/*
 * Find the T8110-style DART named by the device's first FDT iommus entry.
 * The ADT device's iommu-parent must name the same DART or one of its mappers.
 */
static int dt_match_device_dart(int fdt_node, int adt_node, struct dt_dart_match *match)
{
    int len = 0;
    const fdt32_t *iommus = fdt_getprop(dt, fdt_node, "iommus", &len);
    if (!iommus || len < 4)
        return -1;
    int dart = fdt_node_offset_by_phandle(dt, fdt32_ld(iommus));
    if (dart < 0 || fdt_node_check_compatible(dt, dart, "apple,t8110-dart"))
        return -1;
    const fdt32_t *reg = fdt_getprop(dt, dart, "reg", &len);
    if (!reg || len < 16)
        return -1;
    u64 base = ((u64)fdt32_ld(&reg[0]) << 32) | fdt32_ld(&reg[1]);

    u32 plen = 0, parent;
    const void *pprop = adt_getprop(adt, adt_node, "iommu-parent", &plen);
    if (!pprop || plen != sizeof(parent))
        return -1;
    memcpy(&parent, pprop, sizeof(parent));

    int node = adt_path_offset(adt, "/arm-io");
    if (node < 0)
        return -1;
    ADT_FOREACH_CHILD(adt, node)
    {
        /* iommu-parent names the DART or, as on the T8112 AOP, one of its mapper children */
        u32 ph;
        bool linked = ADT_GETPROP(adt, node, "AAPL,phandle", &ph) == sizeof(ph) && ph == parent;
        int mapper = node;
        ADT_FOREACH_CHILD(adt, mapper)
        {
            if (!linked && ADT_GETPROP(adt, mapper, "AAPL,phandle", &ph) == sizeof(ph) &&
                ph == parent)
                linked = true;
        }
        if (!linked || !adt_is_compatible(adt, node, "dart,t8110"))
            continue;

        char path[64];
        int trace[8];
        u64 adt_base, adt_size;
        snprintf(path, sizeof(path), "/arm-io/%s", adt_get_name(adt, node));
        if (adt_path_offset_trace(adt, path, trace) < 0 ||
            adt_get_reg(adt, trace, "reg", 0, &adt_base, &adt_size) < 0 || adt_base != base)
            return -1;

        *match = (struct dt_dart_match){.adt_node = node, .base = adt_base, .size = adt_size};
        return dart;
    }
    return -1;
}

static int dt_device_dart_mmio(int fdt_node, int adt_node, u64 *addr, u64 *size)
{
    struct dt_dart_match matched;
    if (dt_match_device_dart(fdt_node, adt_node, &matched) < 0)
        return -1;

    /*
     * These callers read the DART's registers. Leave a DART that the PMGR reports gated
     * untouched: an access to a powered-down block can stall the bus instead of faulting.
     */
    char path[64];
    snprintf(path, sizeof(path), "/arm-io/%s", adt_get_name(adt, matched.adt_node));
    if (pmgr_adt_is_powered(path) == 0) {
        printf("FDT: %s is powered down, not reading its registers\n", path);
        return -1;
    }
    *addr = matched.base;
    *size = matched.size;
    return 0;
}

static int dt_device_dart_va_bits(int fdt_node, int adt_node, u32 *bits)
{
    u64 base, size;
    if (dt_device_dart_mmio(fdt_node, adt_node, &base, &size) || size < DART_T8110_PARAMS3 + 4)
        return -1;

    u32 va = FIELD_GET(DART_T8110_PARAMS3_VA_WIDTH, read32(base + DART_T8110_PARAMS3));
    if (va < 32 || va > 48)
        return -1;
    *bits = va;
    return 0;
}

/*
 * MTP firmware gets RTKit buffers through its own mapper. Give the OS and any
 * intervening boot stage the DMA window iBoot described for it when the MTP
 * node is enabled, uses a matching T8110 DART, and has no explicit DT range.
 */
static int dt_set_mtp_dma_window(void)
{
    int mtp = fdt_node_offset_by_compatible(dt, -1, "apple,mtp");
    if (mtp < 0)
        return 0;
    const char *status = fdt_getprop(dt, mtp, "status", NULL);
    if (status && strcmp(status, "okay") && strcmp(status, "ok"))
        return 0;

    int dart = dt_get_iommu_node(mtp, 0);
    if (dart < 0 || fdt_node_check_compatible(dt, dart, "apple,t8110-dart") ||
        fdt_getprop(dt, dart, "apple,dma-range", NULL))
        return 0;

    int asc = adt_path_offset(adt, "/arm-io/mtp");
    int trace[8];
    int adart = adt_path_offset_trace(adt, "/arm-io/dart-mtp", trace);
    if (asc < 0 || adart < 0)
        return 0;

    u64 base, size, adt_mmio, mmio, mmio_size;
    if (ADT_GETPROP(adt, adart, "vm-base", &base) != sizeof(base) ||
        ADT_GETPROP(adt, adart, "vm-size", &size) != sizeof(size) || !size ||
        ((base | size) & (SZ_16K - 1)) || adt_get_reg(adt, trace, "reg", 0, &adt_mmio, NULL) < 0 ||
        dt_device_dart_mmio(mtp, asc, &mmio, &mmio_size) || mmio != adt_mmio ||
        mmio_size < DART_T8110_PARAMS3 + sizeof(u32))
        return 0;

    u32 bits = FIELD_GET(DART_T8110_PARAMS3_VA_WIDTH, read32(mmio + DART_T8110_PARAMS3));
    if (bits < 32 || bits > 44)
        return 0;
    u64 limit = 1ULL << bits;
    if (base >= limit || size > limit - base)
        return 0;

    fdt64_t range[] = {cpu_to_fdt64(base), cpu_to_fdt64(size)};
    int ret = fdt_setprop(dt, dart, "apple,dma-range", range, sizeof(range));
    if (ret)
        bail("FDT: MTP DART DMA window: %s\n", fdt_strerror(ret));
    printf("FDT: MTP DART DMA window 0x%lx+0x%lx\n", base, size);
    return 0;
}

/*
 * Reserve the firmware segments of an ASC coprocessor from its ADT
 * segment-ranges and attach them to its FDT node. With dram_only, segments
 * outside DRAM (such as the coprocessor's own SRAM, which the OS maps as MMIO)
 * are left out. The device node is found again by its phandle after each edit, so a caller can
 * pass a node whose path does not resolve back to it (on T6050 "/soc" resolves to /soc@200000000).
 */
static int dt_reserve_asc_segments_at(int fdt_node, const char *adt_path, const char *adt_path_alt,
                                      const char *fdt_path, bool remap, u64 base, bool dram_only)
{
    int ret = 0;

    int node = adt_path_offset(adt, adt_path);
    if (node < 0 && adt_path_alt)
        node = adt_path_offset(adt, adt_path_alt);
    if (node < 0)
        bail("ADT: '%s' not found\n", adt_path);

    u32 segments_len = 0;
    const struct adt_segment_ranges *seg = adt_getprop(adt, node, "segment-ranges", &segments_len);
    if (!seg || !segments_len || segments_len % sizeof(*seg))
        bail("ADT: invalid ASC firmware segment list for %s\n", fdt_path);
    unsigned int num_maps = segments_len / sizeof(*seg);

    u64 dram_base = 0, dram_end = 0;
    if (dram_only) {
        int chosen = adt_path_offset(adt, "/chosen");
        u64 dram_size;

        if (chosen < 0 || ADT_GETPROP(adt, chosen, "dram-base", &dram_base) != sizeof(dram_base) ||
            ADT_GETPROP(adt, chosen, "dram-size", &dram_size) != sizeof(dram_size) || !dram_size ||
            dram_base > UINT64_MAX - dram_size)
            bail("ADT: no DRAM range for '%s'\n", adt_path);
        dram_end = dram_base + dram_size;
    }

    /* Only the DRAM segment reservation (dram_only) checks them against the DART's range */
    u32 va_bits = 0;
    bool have_window = dram_only && !dt_device_dart_va_bits(fdt_node, node, &va_bits);
    u64 win_end = have_window ? 1ULL << va_bits : 0;
    if (dram_only)
        printf("FDT: %s: DART input range %s%u bits\n", fdt_path, have_window ? "" : "unknown, ",
               va_bits);

    uint32_t dev_phandle = fdt_get_phandle(dt, fdt_node);
    if (!dev_phandle) {
        ret = fdt_generate_phandle(dt, &dev_phandle);
        if (!ret)
            ret = fdt_setprop_u32(dt, fdt_node, "phandle", dev_phandle);
        if (ret != 0)
            bail("FDT: couldn't set '%s.phandle' property: %d\n", fdt_path, ret);
    }

    for (unsigned i = 0; i < num_maps; i++, seg++) {
        if (dram_only) {
            u64 span = ALIGN_UP((u64)seg->size, SZ_16K);

            if (seg->phys < dram_base || seg->phys >= dram_end || span > dram_end - seg->phys) {
                printf("FDT: %s: segment at 0x%lx is outside DRAM, not reserved\n", fdt_path,
                       seg->phys);
                continue;
            }
        }

        u64 iova = (remap ? seg->remap : seg->iova) | base;

        char node_name[64];
        snprintf(node_name, sizeof(node_name), "asc-firmware@%lx", seg->phys);

        size_t seg_size = seg->size;
        if (seg->size & (SZ_16K - 1)) {
            printf("ADT: segment %s uses non 16k aligned size: 0x%06zx\n", node_name, seg_size);
            seg_size = ALIGN_UP(seg_size, SZ_16K);
        }

        int mem_node =
            dt_get_or_add_reserved_mem(node_name, "apple,asc-mem", true, seg->phys, seg_size);
        if (mem_node < 0)
            return mem_node;
        /*
         * A segment above the device DART's input address range (the T8112 AOP's OS log on
         * 27.2 firmware runs at its DRAM address, past the DART's 32 bits) is reserved RAM
         * only, not an IOVA of the device.
         */
        if (have_window && (seg_size > win_end || iova > win_end - seg_size)) {
            printf("FDT: %s: segment 0x%lx at 0x%lx is past the DART's %u-bit range, RAM only\n",
                   fdt_path, seg->phys, iova, va_bits);
            continue;
        }
        uint32_t mem_phandle = fdt_get_phandle(dt, mem_node);

        /*
         * The OS log segment (flags 0xa) of a display coprocessor, internal or
         * external, whose descriptor says it runs at its physical address (remap
         * equal to phys) is not reached through the DART: reserve its RAM, marked
         * as such, without an IOMMU mapping. The segment itself selects this, on
         * every chip. A flags-0xa segment with a real remap keeps its mapping (a
         * T8142 __OS_LOG can have a live DART alias, see
         * dt_reserve_m5_display_segments()).
         */
        if (!strncmp(fdt_path, "dcp", 3) && seg->unk == 0xa && seg->remap == seg->phys)
            ret = fdt_setprop_empty(dt, mem_node, "apple,dcp-os-log");
        else
            ret = dt_device_set_reserved_mem(mem_node, node_name, dev_phandle, iova, seg_size);
        if (ret < 0)
            return ret;

        int dev_node = fdt_node_offset_by_phandle(dt, dev_phandle);
        if (dev_node < 0 || fdt_appendprop_u32(dt, dev_node, "memory-region", mem_phandle))
            bail("FDT: failed to append to '%s' memory-region\n", fdt_path);
    }

    return 0;
}

static int dt_reserve_asc_segments(const char *adt_path, const char *adt_path_alt,
                                   const char *fdt_path, bool remap, u64 base, bool dram_only)
{
    int fdt_node = fdt_path_offset(dt, fdt_path);
    if (fdt_node < 0) {
        printf("FDT: '%s' not found\n", fdt_path);
        return 0;
    }
    return dt_reserve_asc_segments_at(fdt_node, adt_path, adt_path_alt, fdt_path, remap, base,
                                      dram_only);
}

static int dt_reserve_asc_firmware(const char *adt_path, const char *adt_path_alt,
                                   const char *fdt_path, bool remap, u64 base)
{
    return dt_reserve_asc_segments(adt_path, adt_path_alt, fdt_path, remap, base, false);
}

/*
 * The AVE video encoders run firmware that iBoot preloads, each its own copy. The ADT calls an
 * encoder "ave" on the M2, M3, A18 Pro and M5, and "ave<N>" where a SoC has several (ave0 and ave1
 * on the M1 Max, M3 Max and M4 Max, one per encoder on each die of the M1 and M3 Ultra). A DT node
 * is an encoder when one of its compatibles names the block: "apple,ave", or "apple,t<SoC>-ave".
 * No SoC is listed: every encoder the DT describes is handed over when its ADT twin (the encoder
 * at its address) has a preloaded firmware with a valid segment list, and disabled otherwise.
 */
static bool dt_ave_compatible(const char *c)
{
    size_t n = strlen(c);

    if (!strcmp(c, "apple,ave"))
        return true;
    if (n <= strlen("apple,t-ave") || strncmp(c, "apple,t", 7) || strcmp(c + n - 4, "-ave"))
        return false;
    for (c += 7, n -= 11; n; c++, n--)
        if (!((*c >= '0' && *c <= '9') || (*c >= 'a' && *c <= 'z')))
            return false;
    return true;
}

/*
 * The compatible an encoder node is found again by, its first (the SoC's own), or NULL when the
 * node is not an encoder.
 */
static const char *dt_ave_node_compat(int node)
{
    int len;
    const char *list = fdt_getprop(dt, node, "compatible", &len);

    if (!list || len <= 0 || list[len - 1])
        return NULL;
    for (int pos = 0; pos < len; pos += strlen(list + pos) + 1)
        if (dt_ave_compatible(list + pos))
            return list;
    return NULL;
}

#define AVE_MAX_COMPATIBLES 4
#define AVE_COMPATIBLE_LEN  32

/* The distinct first compatibles of the DT's encoder nodes, in tree order, or -1. */
static int dt_ave_compatibles(char compats[AVE_MAX_COMPATIBLES][AVE_COMPATIBLE_LEN])
{
    int count = 0;

    for (int node = fdt_next_node(dt, -1, NULL); node >= 0; node = fdt_next_node(dt, node, NULL)) {
        const char *compat = dt_ave_node_compat(node);
        bool seen = false;

        if (!compat)
            continue;
        for (int i = 0; i < count; i++)
            seen |= !strcmp(compats[i], compat);
        if (seen)
            continue;
        if (count == AVE_MAX_COMPATIBLES || strlen(compat) >= AVE_COMPATIBLE_LEN) {
            /* No DT has this many; one that is not handed over stays off. */
            printf("FDT: AVE %s disabled: too many encoder compatibles\n",
                   fdt_get_name(dt, node, NULL));
            if (fdt_setprop_string(dt, node, "status", "disabled"))
                return -1;
            continue;
        }
        strcpy(compats[count++], compat);
    }
    return count;
}

/* An ADT encoder node is named "ave" or "ave<N>". */
static bool adt_ave_name(const char *name)
{
    if (!name || strncmp(name, "ave", 3))
        return false;
    for (name += 3; *name; name++)
        if (*name < '0' || *name > '9')
            return false;
    return true;
}

/*
 * The ADT encoder a DT encoder node describes: the /arm-io/ave<N> whose first register range is
 * at the node's first register address. Where a SoC has several encoders the names say nothing
 * about which DT node is which, and an A18 Pro has one of two encoders, which the ADT describes
 * as ave (encoder 0, 0x285100000) or ave1 (encoder 1, 0x289100000, on the J700 measured).
 * Returns @buf, or NULL when no ADT encoder is at that address.
 */
static const char *dt_ave_adt_path(int node, char *buf, size_t size)
{
    u64 dt_address = dt_get_address(dt, node);
    int arm_io = adt_path_offset(adt, "/arm-io");

    if (!dt_address || arm_io < 0)
        return NULL;
    int child = arm_io;
    ADT_FOREACH_CHILD(adt, child)
    {
        const char *name = adt_get_name(adt, child);
        int adt_path[8] = {0};
        u64 adt_address;

        if (!adt_ave_name(name) || snprintf(buf, size, "/arm-io/%s", name) >= (int)size)
            continue;
        if (adt_path_offset_trace(adt, buf, adt_path) < 0)
            continue;
        if (adt_get_reg(adt, adt_path, "reg", 0, &adt_address, NULL) < 0)
            continue;
        if (adt_address == dt_address)
            return buf;
    }
    return NULL;
}

static bool dt_ave_node_disabled(int node)
{
    int len;
    const char *status = fdt_getprop(dt, node, "status", &len);

    return status &&
           !((len == 5 && !memcmp(status, "okay", 5)) || (len == 3 && !memcmp(status, "ok", 3)));
}

/*
 * Power-domain chains are walked to their top: a T8140 encoder's me1 power state sits eight
 * providers below it on DTs that describe the fabric power states. The bound is only a sanity
 * stop for a broken DT; a cycle is refused as soon as it is seen.
 */
#define DT_POWER_CHAIN_MAX_DEPTH     32
#define DT_POWER_CHAIN_MAX_PROVIDERS 16
#define DT_POWER_CHAIN_MAX_DONE      128

struct dt_power_chain {
    u32 path[DT_POWER_CHAIN_MAX_DEPTH]; /* the nodes being walked, the consumer first */
    int depth;
    u32 done[DT_POWER_CHAIN_MAX_DONE]; /* nodes whose whole chain is already enabled */
    size_t ndone;
};

static const char *dt_power_chain_name(u32 phandle)
{
    int node = fdt_node_offset_by_phandle(dt, phandle);
    const char *name = node >= 0 ? fdt_get_name(dt, node, NULL) : NULL;

    return name ? name : "?";
}

/* Enable a node and, first, every power-domain provider above it, up to the top. */
static int dt_power_chain_enable(struct dt_power_chain *walk, u32 phandle)
{
    u32 providers[DT_POWER_CHAIN_MAX_PROVIDERS];
    size_t count = 0;
    int node, len;

    for (size_t i = 0; i < walk->ndone; i++)
        if (walk->done[i] == phandle)
            return 0;
    for (int i = 0; i < walk->depth; i++) {
        if (walk->path[i] == phandle) {
            printf("FDT: power-domain cycle at %s (from %s)\n", dt_power_chain_name(phandle),
                   dt_power_chain_name(walk->path[0]));
            return -1;
        }
    }
    if (walk->depth == DT_POWER_CHAIN_MAX_DEPTH) {
        printf("FDT: power-domain chain of %s deeper than %d at %s\n",
               dt_power_chain_name(walk->path[0]), DT_POWER_CHAIN_MAX_DEPTH,
               dt_power_chain_name(phandle));
        return -1;
    }

    node = fdt_node_offset_by_phandle(dt, phandle);
    if (node < 0) {
        printf("FDT: power-domain provider 0x%x of %s not found\n", phandle,
               walk->depth ? dt_power_chain_name(walk->path[walk->depth - 1]) : "?");
        return -1;
    }

    const fdt32_t *pd = fdt_getprop(dt, node, "power-domains", &len);
    for (int i = 0; pd && i < len / (int)sizeof(*pd);) {
        u32 ph = fdt32_to_cpu(pd[i]);
        int provider = fdt_node_offset_by_phandle(dt, ph);
        if (provider < 0) {
            printf("FDT: power-domain provider 0x%x of %s not found\n", ph,
                   fdt_get_name(dt, node, NULL));
            return -1;
        }
        if (count == ARRAY_SIZE(providers)) {
            printf("FDT: %s names more than %d power domains\n", fdt_get_name(dt, node, NULL),
                   DT_POWER_CHAIN_MAX_PROVIDERS);
            return -1;
        }
        const fdt32_t *cells = fdt_getprop(dt, provider, "#power-domain-cells", NULL);
        providers[count++] = ph;
        i += 1 + (cells ? fdt32_to_cpu(*cells) : 0);
    }

    walk->path[walk->depth++] = phandle;
    for (size_t i = 0; i < count; i++) {
        if (dt_power_chain_enable(walk, providers[i])) {
            walk->depth--;
            return -1;
        }
    }
    walk->depth--;

    /* Enabling a provider may have moved this node. */
    node = fdt_node_offset_by_phandle(dt, phandle);
    if (node < 0)
        return -1;
    if (dt_ave_node_disabled(node) && fdt_setprop_string(dt, node, "status", "okay"))
        return -1;
    /* A full list only costs a second walk of a chain that is already enabled. */
    if (walk->ndone < ARRAY_SIZE(walk->done))
        walk->done[walk->ndone++] = phandle;
    return 0;
}

/* Consume one complete provider specifier. Validate before advancing. */
static int dt_iommu_specifier(const fdt32_t *list, int len, int *cursor, u32 *ph)
{
    int words = len / (int)sizeof(*list);
    if (*cursor >= words)
        return -1;
    *ph = fdt32_to_cpu(list[(*cursor)++]);
    int node = fdt_node_offset_by_phandle(dt, *ph);
    if (node < 0)
        return -1;
    int bytes;
    const fdt32_t *cells = fdt_getprop(dt, node, "#iommu-cells", &bytes);
    if (!cells || bytes != sizeof(*cells))
        return -1;
    u32 count = fdt32_to_cpu(*cells);
    if (count > (u32)(words - *cursor))
        return -1;
    *cursor += count;
    return 0;
}

/*
 * The DARTs an encoder node names in its iommus, each once, as phandles. Returns how many, or -1
 * for a dangling phandle or more than @max DARTs.
 */
static int dt_ave_darts(int node, u32 *darts, size_t max)
{
    size_t count = 0;
    int len;

    const fdt32_t *iommus = fdt_getprop(dt, node, "iommus", &len);
    if (!iommus)
        return len == -FDT_ERR_NOTFOUND ? 0 : -1;
    if (len % sizeof(*iommus))
        return -1;
    for (int i = 0; i < len / (int)sizeof(*iommus);) {
        u32 ph;
        bool seen = false;
        if (dt_iommu_specifier(iommus, len, &i, &ph))
            return -1;
        for (size_t j = 0; j < count; j++)
            seen |= darts[j] == ph;
        if (seen)
            continue;
        if (count == max)
            return -1;
        darts[count++] = ph;
    }
    return count;
}

/* The encoder, its DARTs and the power states of both. */
static int dt_ave_enable(u32 self)
{
    u32 refs[8];
    int node = fdt_node_offset_by_phandle(dt, self);
    if (node < 0)
        return -1;
    int count = dt_ave_darts(node, refs, ARRAY_SIZE(refs));
    if (count < 0)
        return -1;
    struct dt_power_chain walk = {0};
    for (int i = 0; i < count; i++)
        if (dt_power_chain_enable(&walk, refs[i]))
            return -1;
    return dt_power_chain_enable(&walk, self);
}

/* Whether a node that is not disabled names the IOMMU @dart in its iommus. */
static bool dt_iommu_in_use(u32 dart)
{
    if (fdt_check_header(dt) || fdt_check_full(dt, fdt_totalsize(dt)))
        return true;

    int node = -1, depth = -1;
    while ((node = fdt_next_node(dt, node, &depth)) >= 0 && depth >= 0) {
        if (dt_ave_node_disabled(node))
            continue;
        int len;
        const fdt32_t *iommus = fdt_getprop(dt, node, "iommus", &len);
        if (!iommus && len == -FDT_ERR_NOTFOUND)
            continue;
        if (!iommus || len % sizeof(*iommus))
            return true;
        for (int i = 0; i < len / (int)sizeof(*iommus);) {
            u32 ph;
            if (dt_iommu_specifier(iommus, len, &i, &ph) || ph == dart)
                return true;
        }
    }
    return node < 0 || depth >= 0;
}

/*
 * Disable the DARTs of an encoder that was just disabled, except one that a node still enabled
 * names too. Left on, a DART probes and powers its encoder's power states although the encoder
 * cannot run. Call this after the encoder's status is written: it moves the nodes after them.
 */
static int dt_ave_disable_darts(const u32 *darts, int count)
{
    for (int i = 0; i < count; i++) {
        if (dt_iommu_in_use(darts[i]))
            continue;
        int node = fdt_node_offset_by_phandle(dt, darts[i]);
        if (node < 0)
            return -1;
        if (dt_ave_node_disabled(node))
            continue;
        if (fdt_setprop_string(dt, node, "status", "disabled"))
            return -1;
        node = fdt_node_offset_by_phandle(dt, darts[i]);
        printf("FDT: AVE DART %s disabled with its encoder\n",
               node >= 0 ? fdt_get_name(dt, node, NULL) : "?");
    }
    return 0;
}

static int dt_ave_next(int node, const char *compat);

/*
 * The node is found again by its compatible after each edit, never by its path: on T6050 "/soc"
 * resolves to /soc@200000000, a sibling of the /soc that holds the encoder. Where several
 * encoders share a compatible, it is found by @phandle instead; for a lone encoder @phandle is 0.
 */
static int dt_set_ave_node(int node, const char *compat, u32 phandle)
{
    char path[64];
    if (fdt_get_path(dt, node, path, sizeof(path)))
        bail("FDT: AVE node path too long\n");

    const char *reason = "invalid ADT firmware segments";
    bool t8140 = !fdt_node_check_compatible(dt, node, "apple,t8140-ave");
    char adt_buf[40], dart_path[48];
    const char *adt_path = dt_ave_adt_path(node, adt_buf, sizeof(adt_buf));
    int anode = adt_path ? adt_path_offset(adt, adt_path) : -1;
    if (anode < 0) {
        reason = "ADT node absent";
        goto disable;
    }

    u32 preloaded;
    if (ADT_GETPROP(adt, anode, "pre-loaded", &preloaded) != sizeof(preloaded) || preloaded != 1) {
        reason = "firmware not preloaded";
        goto disable;
    }

    u32 seg_len, names_len;
    const struct adt_segment_ranges *seg = adt_getprop(adt, anode, "segment-ranges", &seg_len);
    const char *names = adt_getprop(adt, anode, "segment-names", &names_len);
    if (!seg || !names || !seg_len || seg_len % sizeof(*seg) || seg_len > 4 * sizeof(*seg) ||
        !names_len)
        goto disable;

    int dram_node = adt_path_offset(adt, "/chosen");
    u64 dram_base;
    if (dram_node < 0 || ADT_GETPROP(adt, dram_node, "dram-base", &dram_base) != sizeof(dram_base))
        goto disable;
    if (dram_base > cur_boot_args.phys_base)
        goto disable;

    size_t count = seg_len / sizeof(*seg);
    char normalized[4][16] = {{0}};
    u64 phys_end[4], remap_end[4];
    size_t pos = 0;
    for (size_t i = 0; i < count; i++) {
        while (pos < names_len && names[pos] == '_')
            pos++;
        size_t n = 0;
        while (pos < names_len && names[pos] != ';' && names[pos]) {
            char c = names[pos++];
            if (c >= 'A' && c <= 'Z')
                c += 'a' - 'A';
            if (n == 15 || !((c >= 'a' && c <= 'z') || (c >= '0' && c <= '9')))
                goto disable;
            normalized[i][n++] = c;
        }
        if (!n || (i + 1 < count && (pos >= names_len || names[pos++] != ';')))
            goto disable;
        for (size_t j = 0; j < i; j++)
            if (!strcmp(normalized[i], normalized[j]))
                goto disable;

        u64 span = ALIGN_UP((u64)seg[i].size, SZ_16K);
        if (!seg[i].size || !seg[i].remap || (seg[i].phys & (SZ_16K - 1)) ||
            (seg[i].remap & (SZ_16K - 1)) || seg[i].phys > UINT64_MAX - span ||
            seg[i].remap > UINT64_MAX - span || seg[i].phys < dram_base ||
            seg[i].phys + span > cur_boot_args.phys_base)
            goto disable;
        phys_end[i] = seg[i].phys + span;
        remap_end[i] = seg[i].remap + span;
        for (size_t j = 0; j < i; j++)
            if ((seg[i].phys < phys_end[j] && seg[j].phys < phys_end[i]) ||
                (seg[i].remap < remap_end[j] && seg[j].remap < remap_end[i]))
                goto disable;
    }
    if (pos < names_len && (names[pos] != 0 || pos + 1 != names_len))
        goto disable;

    u32 crcs[4];
    for (size_t i = 0; i < count; i++)
        crcs[i] = tinf_crc32((void *)seg[i].phys, seg[i].size);

    /*
     * The firmware runs where iBoot left it: TEXT at the start of the encoder's DART window,
     * the DART's ADT vm-base, and each segment at vm-base plus its offset (the ADT iova-offset).
     * That is 0 on the M1 family (vm-base 0), 0x800000000 on the M2, and 0x10000000000 on the M2
     * Pro and every later encoder, M3 to M5 and the A18 Pro. From the M2 on, the segments' ADT
     * remap addresses are those same addresses (live ADTs of an M2, an M3 J615 and an M4 Pro
     * J616s; iBoot's TEXT address on the A18 Pro). The M1 family's remap address is TEXT's
     * physical address, beyond the 32-bit DART, so the remap addresses are never used.
     */
    u64 dva_base = 0;
    /* The encoder's DART is its ADT name prefixed with "dart-": dart-ave for ave. */
    snprintf(dart_path, sizeof(dart_path), "/arm-io/dart-%s", adt_path + strlen("/arm-io/"));
    int dnode = adt_path_offset(adt, dart_path);
    u32 vlen = 0;
    const void *vprop = dnode < 0 ? NULL : adt_getprop(adt, dnode, "vm-base", &vlen);

    if (vprop && vlen == sizeof(u64)) {
        memcpy(&dva_base, vprop, sizeof(dva_base));
    } else if (vprop && vlen == sizeof(u32)) {
        u32 v;
        memcpy(&v, vprop, sizeof(v));
        dva_base = v;
    } else {
        reason = "AVE DART vm-base missing";
        goto disable;
    }
    if (dva_base & (SZ_16K - 1)) {
        reason = "AVE DART vm-base not 16K aligned";
        goto disable;
    }
    /*
     * Each offset stays below the window base's lowest set bit, so base | offset (as the
     * reservation computes it) is base + offset. An offset that already carries the base is
     * not the layout described above.
     */
    for (size_t i = 0; dva_base && i < count; i++) {
        u64 window = dva_base & -dva_base, span = ALIGN_UP((u64)seg[i].size, SZ_16K);

        if (seg[i].iova > window || span > window - seg[i].iova) {
            reason = "firmware segment outside its DART window";
            goto disable;
        }
        /*
         * Fail closed where iBoot's remap address is not the window address computed here:
         * such an encoder is left off rather than handed over at an address its firmware does
         * not run at.
         */
        if (seg[i].remap != (dva_base | seg[i].iova)) {
            reason = "ADT remap disagrees with the DART window";
            goto disable;
        }
    }
    /*
     * With vm-base 0 (the M1 family) each segment is reserved at its own ADT offset, so check the
     * shape that layout has in every live M1 ADT instead: TEXT's remap address is its physical
     * address, and every offset is 16K aligned with its segment inside the 32-bit DART. Anything
     * else is left off, as above.
     */
    for (size_t i = 0; !dva_base && i < count; i++) {
        const u64 dart_end = 1ULL << 32;
        u64 span = ALIGN_UP((u64)seg[i].size, SZ_16K);

        if ((seg[i].iova & (SZ_16K - 1)) || seg[i].iova > dart_end ||
            span > dart_end - seg[i].iova ||
            (!strcmp(normalized[i], "text") && seg[i].remap != seg[i].phys)) {
            reason = "ADT remap disagrees with the DART window";
            goto disable;
        }
    }
    if (dt_reserve_asc_segments_at(node, adt_path, NULL, path, false, dva_base, false)) {
        reason = "firmware reservation failed";
        goto disable;
    }
    /*
     * Export each encoder's preloaded segment CRCs on its own DT node: multi-encoder SoCs
     * (e.g. M4 Max / T6041) preload independent copies whose DATA (or per-load TEXT) differs
     * between instances. Mirror the first handed-over encoder's CRCs into /chosen for SMBIOS
     * firmware inventory and kernels that only read /chosen, without overwriting them when a
     * later encoder differs.
     */
    int chosen = fdt_path_offset(dt, "/chosen");
    if (chosen < 0) {
        reason = "CRC export failed";
        goto disable;
    }
    bool export_chosen = true;
    for (size_t i = 0; i < count; i++) {
        char prop[48];
        snprintf(prop, sizeof(prop), "aurora,ave-%s-crc32", normalized[i]);
        if (fdt_getprop(dt, chosen, prop, NULL)) {
            export_chosen = false;
            break;
        }
    }
    for (size_t i = 0; i < count; i++) {
        char prop[48], value[9];
        snprintf(prop, sizeof(prop), "aurora,ave-%s-crc32", normalized[i]);
        snprintf(value, sizeof(value), "%08x", crcs[i]);
        node = phandle ? fdt_node_offset_by_phandle(dt, phandle) : dt_ave_next(-1, compat);
        if (node < 0 || fdt_setprop_string(dt, node, prop, value)) {
            reason = "CRC export failed";
            goto disable;
        }
        if (export_chosen) {
            chosen = fdt_path_offset(dt, "/chosen");
            if (chosen < 0 || fdt_setprop_string(dt, chosen, prop, value)) {
                reason = "CRC export failed";
                goto disable;
            }
        }
    }
    /* The qualified T8112 AVE AXI2AF list is explicitly empty. */
    node = phandle ? fdt_node_offset_by_phandle(dt, phandle) : dt_ave_next(-1, compat);
    if (node < 0 || (!fdt_node_check_compatible(dt, node, "apple,t8112-ave") &&
                     !fdt_getprop(dt, node, "apple,tunable-axi2af", NULL) &&
                     fdt_setprop_empty(dt, node, "apple,tunable-axi2af") < 0)) {
        reason = "AXI2AF tunable handoff failed";
        goto disable;
    }
    /*
     * An A18 Pro has one of its two encoders, and only the ADT says which: the DT leaves both
     * T8140 encoders off, and this part has the one just handed over. Elsewhere every encoder
     * the SoC has is there, and the DT enables those Linux may use.
     */
    if (t8140) {
        if (dt_ave_enable(phandle ? phandle : fdt_get_phandle(dt, node))) {
            reason = "cannot enable it, its DARTs or its power states";
            goto disable;
        }
        printf("FDT: AVE %s enabled from ADT %s\n", path, adt_path);
    } else if (phandle) {
        printf("FDT: AVE %s handed over from ADT %s\n", path, adt_path);
    }
    return 0;

disable:
    node = phandle ? fdt_node_offset_by_phandle(dt, phandle) : dt_ave_next(-1, compat);
    u32 darts[8];
    int ndarts = node >= 0 ? dt_ave_darts(node, darts, ARRAY_SIZE(darts)) : 0;
    if (node >= 0 && fdt_setprop_string(dt, node, "status", "disabled"))
        return -1;
    if (phandle)
        printf("FDT: AVE %s disabled: %s\n", path, reason);
    else
        printf("FDT: AVE disabled: %s\n", reason);
    if (ndarts < 0)
        printf("FDT: AVE %s: its DARTs cannot be listed, left as they are\n", path);
    else if (dt_ave_disable_darts(darts, ndarts))
        return -1;
    return 0;
}

#define AVE_MAX_ENCODERS 8

/*
 * The next encoder node after @node whose FIRST compatible is @compat.
 * fdt_node_offset_by_compatible() also matches fallbacks: a node whose fallback is another
 * encoder's first compatible would otherwise be handed over twice.
 */
static int dt_ave_next(int node, const char *compat)
{
    for (node = fdt_node_offset_by_compatible(dt, node, compat); node >= 0;
         node = fdt_node_offset_by_compatible(dt, node, compat)) {
        const char *first = dt_ave_node_compat(node);
        if (first && !strcmp(first, compat))
            return node;
    }
    return node;
}

/*
 * Every encoder node of @compat. A lone node is handed over as it is found. Several (two on the
 * A18 Pro, M1 Max and M5 Pro/Max, four on the M1 Ultra) are each found by their phandle: handing
 * one over moves the others.
 */
static int dt_set_aves(const char *compat)
{
    u32 phandles[AVE_MAX_ENCODERS];
    size_t count = 0;
    bool edited;
    int ret = 0;

    int first = dt_ave_next(-1, compat);
    if (first < 0)
        return 0;
    if (dt_ave_next(first, compat) < 0)
        return dt_set_ave_node(first, compat, 0);

    /* A node without a phandle gets one; that moves the nodes, so look again from the start. */
    do {
        edited = false;
        count = 0;
        for (int node = dt_ave_next(-1, compat); node >= 0; node = dt_ave_next(node, compat)) {
            u32 ph = fdt_get_phandle(dt, node);
            if (count == ARRAY_SIZE(phandles)) {
                /* No SoC has this many; more than are handed over stay off. */
                printf("FDT: more than %d %s nodes, %s disabled\n", AVE_MAX_ENCODERS, compat,
                       fdt_get_name(dt, node, NULL));
                if (fdt_setprop_string(dt, node, "status", "disabled"))
                    return -1;
                continue;
            }
            if (!ph) {
                if (fdt_generate_phandle(dt, &ph) || fdt_setprop_u32(dt, node, "phandle", ph))
                    bail("FDT: couldn't give an AVE node a phandle\n");
                edited = true;
                break;
            }
            phandles[count++] = ph;
        }
    } while (edited);

    for (size_t i = 0; i < count && !ret; i++) {
        int node = fdt_node_offset_by_phandle(dt, phandles[i]);
        if (node >= 0)
            ret = dt_set_ave_node(node, compat, phandles[i]);
    }
    return ret;
}

static int dt_set_ave(void)
{
    char compats[AVE_MAX_COMPATIBLES][AVE_COMPATIBLE_LEN];
    int count = dt_ave_compatibles(compats);

    if (count < 0)
        return -1;
    for (int i = 0; i < count; i++) {
        int ret = dt_set_aves(compats[i]);
        if (ret)
            return ret;
    }
    return 0;
}

/*
 * Program the CPU DART filter of every encoder the next stage gets, after the DT is final, and
 * leave off one whose filter is not programmed. Each encoder fetches its preloaded __TEXT through
 * its own CPU DART, dart-<ADT name>:
 *  - dart-ave0 (encoder 0 of the M1 Pro and later multi-encoder SoCs) is one of dapf.c's
 *    dapf_entries: one dapf_init_fdt() programmed is done, one it failed leaves its encoder off,
 *    and one it skipped (a tree without the "ave" alias, as on T6041, or the tree-less pass,
 *    dapf_init_all_but_encoders(), which leaves every encoder's filter to this) is programmed
 *    here;
 *  - dart-ave (the one encoder of the M2 through M5 and T8152) keeps the filter iBoot left
 *    (dapf_ave_filter_inherited());
 *  - every further encoder's (the M1 Max's second, the M1 Ultra's three more) is programmed here;
 *  - a filter dapf.c keeps as inherited (dapf_keeps_inherited(), T8140) is left alone.
 *
 * Returns how many encoders were left off, or -1 if one whose filter failed could not be
 * disabled: that encoder would stay on with an unprogrammed filter, so the handoff must stop.
 */
static int dt_set_ave_dapf(void)
{
    bool edited = false;
    int off = 0;
    /* The DARTs of the encoders left off, disabled after the walk: that moves the nodes. */
    u32 darts[AVE_MAX_ENCODERS * 8];
    int ndarts = 0;

    for (int node = fdt_next_node(dt, -1, NULL); node >= 0; node = fdt_next_node(dt, node, NULL)) {
        char adt_buf[40], dart[48];

        if (!dt_ave_node_compat(node) || dt_ave_node_disabled(node))
            continue;
        const char *adt_path = dt_ave_adt_path(node, adt_buf, sizeof(adt_buf));
        if (!adt_path)
            continue;
        snprintf(dart, sizeof(dart), "/arm-io/dart-%s", adt_path + strlen("/arm-io/"));
        if (dapf_keeps_inherited(dart) || dapf_ave_filter_inherited(dart) ||
            adt_path_offset(adt, dart) < 0)
            continue;
        /* dapf.c programmed it, or did not try (no DT alias): program it here. */
        if (dapf_programmed(dart) || (!dapf_failed(dart) && dapf_init(dart, 3) >= 0))
            continue;
        /* Node offsets survive reopening the packed tree in place. */
        if (!edited && fdt_open_into(dt, dt, dt_bufsize))
            return -1;
        u32 own[8];
        int n = dt_ave_darts(node, own, ARRAY_SIZE(own));
        for (int i = 0; i < n && ndarts < (int)ARRAY_SIZE(darts); i++)
            darts[ndarts++] = own[i];
        if (n < 0)
            printf("FDT: AVE %s: its DARTs cannot be listed, left as they are\n", adt_path);
        if (fdt_setprop_string(dt, node, "status", "disabled"))
            return -1;
        edited = true;
        off++;
        printf("FDT: AVE %s disabled: its DART filter %s cannot be programmed\n", adt_path, dart);
    }
    if (dt_ave_disable_darts(darts, ndarts))
        return -1;
    if (edited && fdt_pack(dt))
        return -1;
    return off;
}

/*
 * Neural Engines run firmware that iBoot preloads into DRAM below the OS: /arm-io/ane0 or
 * /arm-io/ane is pre-loaded, with exactly a __TEXT and a __DATA segment range. Reserve both
 * segments no-map and give them to the ANE node as its "firmware-text" and "firmware-data" memory
 * regions, with the device addresses the firmware runs them at (their remap addresses) as
 * apple,firmware-iovas. A DT that describes the two regions as placeholders gets them filled in
 * place, renamed to their physical addresses and enabled; a DT without them gets them added. The
 * node's status is left as the DT has it, except that a node whose preload cannot be handed over is
 * disabled. The M2 (T8112) ANE also has a disk-loaded path for the macOS 13.5 firmware, so its
 * handoff is optional: it is published only on bare metal, together with the cold-boot marker
 * and apple,firmware-preloaded on the node, and otherwise leaves the FDT untouched.
 *
 * When aura runs on bare metal (EL2, booted from iBoot, not a guest of a
 * hypervisor that may have run another OS first) and the hand-off succeeds,
 * /chosen/apple,ane-cold-boot tells the driver that nothing has run the ANE
 * since iBoot loaded it, so it may start the preloaded firmware itself.
 */
static const char *const ane_compatibles[] = {
    "apple,t6030-ane", "apple,t6031-ane", "apple,t6041-ane", "apple,t6050-ane",
    "apple,t8122-ane", "apple,t8132-ane", "apple,t8140-ane", "apple,t8142-ane",
#ifdef ESP_STAGE2
    "apple,t8152-ane",
#endif
};

static int dt_ane_fill_region(int resv, uint32_t phandle, const char *kind, u64 phys, u64 size)
{
    int node = fdt_node_offset_by_phandle(dt, phandle);
    if (node < 0 || fdt_parent_offset(dt, node) != resv) {
        printf("FDT: ANE %s reservation: phandle %u at %d, parent %d, not /reserved-memory %d\n",
               kind, phandle, node, node < 0 ? node : fdt_parent_offset(dt, node), resv);
        return -1;
    }

    char name[48];
    snprintf(name, sizeof(name), "ane-firmware-%s@%lx", kind, phys);
    int other = fdt_subnode_offset(dt, resv, name);
    if (other >= 0 && other != node) {
        printf("FDT: ANE %s reservation: %s exists\n", kind, name);
        return -1;
    }

    u64 reg[2] = {cpu_to_fdt64(phys), cpu_to_fdt64(size)};
    int ret = fdt_setprop(dt, node, "reg", reg, sizeof(reg));
    if (!ret)
        ret = fdt_setprop_empty(dt, node, "no-map");
    if (!ret)
        ret = fdt_setprop_string(dt, node, "status", "okay");
    if (!ret) {
        node = fdt_node_offset_by_phandle(dt, phandle);
        ret = node < 0 ? node : fdt_set_name(dt, node, name);
    }
    if (ret)
        printf("FDT: ANE %s reservation: %s\n", kind, fdt_strerror(ret));
    return ret ? -1 : 0;
}

/*
 * The node is looked up again by its compatible after each edit, never by its path: "/soc" can
 * resolve to a sibling soc@ node (libfdt matches a name without a unit address to the first one).
 */
static int dt_set_ane_node(int node, const char *compat, bool optional)
{
    static const char names_expected[] = "__TEXT;__DATA";
    static const char *const kinds[2] = {"text", "data"};

    char path[64];
    if (fdt_get_path(dt, node, path, sizeof(path)))
        bail("FDT: ANE node path too long\n");

    const char *reason = "invalid ADT firmware segments";
    /*
     * An optional handoff is only useful with cold ownership: the driver starts preloaded
     * firmware only with the bare-metal marker. Without it (a guest of a hypervisor that may
     * have run another OS first), leave the node and the FDT as they are so the legacy loader
     * keeps working.
     */
    if (optional && !in_el2()) {
        reason = "no cold-boot ownership (not bare metal)";
        goto unavailable;
    }

    int anode = adt_path_offset(adt, "/arm-io/ane0");
    if (anode < 0)
        anode = adt_path_offset(adt, "/arm-io/ane");
    if (anode < 0) {
        reason = "ADT node absent";
        goto unavailable;
    }

    u32 preloaded = 0;
    bool is_preloaded =
        ADT_GETPROP(adt, anode, "pre-loaded", &preloaded) == sizeof(preloaded) && preloaded == 1;
    static const char *const nub_names[] = {"iop-ane-nub", "iop-ane0-nub"};
    for (size_t i = 0; !is_preloaded && i < ARRAY_SIZE(nub_names); i++) {
        int nub = adt_subnode_offset(adt, anode, nub_names[i]);
        if (nub >= 0 && ADT_GETPROP(adt, nub, "pre-loaded", &preloaded) == sizeof(preloaded) &&
            preloaded == 1)
            is_preloaded = true;
    }
    if (!is_preloaded) {
        reason = "firmware not preloaded";
        goto unavailable;
    }

    u32 seg_len, names_len;
    const struct adt_segment_ranges *seg = adt_getprop(adt, anode, "segment-ranges", &seg_len);
    const char *names = adt_getprop(adt, anode, "segment-names", &names_len);
    if (!seg || seg_len != 2 * sizeof(*seg) || !names || names_len < sizeof(names_expected) - 1 ||
        names_len > sizeof(names_expected) ||
        memcmp(names, names_expected, sizeof(names_expected) - 1) ||
        (names_len == sizeof(names_expected) && names[names_len - 1]))
        goto unavailable;

    int chosen = adt_path_offset(adt, "/chosen");
    u64 dram_base;
    if (chosen < 0 || ADT_GETPROP(adt, chosen, "dram-base", &dram_base) != sizeof(dram_base) ||
        dram_base > cur_boot_args.phys_base)
        goto unavailable;

    u64 span[2];
    for (int i = 0; i < 2; i++) {
        span[i] = ALIGN_UP((u64)seg[i].size, SZ_16K);
        if (!seg[i].size || !seg[i].remap || (seg[i].phys & (SZ_16K - 1)) ||
            (seg[i].remap & (SZ_16K - 1)) || seg[i].phys < dram_base ||
            seg[i].phys > cur_boot_args.phys_base ||
            span[i] > cur_boot_args.phys_base - seg[i].phys || seg[i].remap > UINT64_MAX - span[i])
            goto unavailable;
    }
    if ((seg[0].phys < seg[1].phys + span[1] && seg[1].phys < seg[0].phys + span[0]) ||
        (seg[0].remap < seg[1].remap + span[1] && seg[1].remap < seg[0].remap + span[0]))
        goto unavailable;

    int resv = fdt_path_offset(dt, "/reserved-memory");
    const fdt32_t *ac = resv < 0 ? NULL : fdt_getprop(dt, resv, "#address-cells", NULL);
    const fdt32_t *sc = resv < 0 ? NULL : fdt_getprop(dt, resv, "#size-cells", NULL);
    if (!ac || !sc || fdt32_ld(ac) != 2 || fdt32_ld(sc) != 2) {
        reason = "no 64-bit /reserved-memory";
        goto unavailable;
    }

    reason = "firmware reservation failed";
    int len = 0;
    node = fdt_node_offset_by_compatible(dt, -1, compat);
    const fdt32_t *regions = node < 0 ? NULL : fdt_getprop(dt, node, "memory-region", &len);
    uint32_t phandles[2];
    if (regions) {
        /* Placeholders from the DT: fill them where they are. */
        if (len != sizeof(phandles))
            goto unavailable;
        phandles[0] = fdt32_ld(&regions[0]);
        phandles[1] = fdt32_ld(&regions[1]);
        for (int i = 0; i < 2; i++) {
            resv = fdt_path_offset(dt, "/reserved-memory");
            if (dt_ane_fill_region(resv, phandles[i], kinds[i], seg[i].phys, span[i]))
                goto unavailable;
        }
    } else {
        for (int i = 0; i < 2; i++) {
            char name[48];
            snprintf(name, sizeof(name), "ane-firmware-%s@%lx", kinds[i], seg[i].phys);
            int mem = dt_get_or_add_reserved_mem(name, "apple,asc-mem", true, seg[i].phys, span[i]);
            if (mem < 0)
                goto unavailable;
            phandles[i] = fdt_get_phandle(dt, mem);
            if (!phandles[i])
                goto unavailable;
        }
    }

    fdt32_t region_cells[2] = {cpu_to_fdt32(phandles[0]), cpu_to_fdt32(phandles[1])};
    static const char region_names[] = "firmware-text\0firmware-data";
    fdt64_t iovas[2] = {cpu_to_fdt64(seg[0].remap), cpu_to_fdt64(seg[1].remap)};
    node = fdt_node_offset_by_compatible(dt, -1, compat);
    if (node < 0 || fdt_setprop(dt, node, "memory-region", region_cells, sizeof(region_cells)))
        goto unavailable;
    node = fdt_node_offset_by_compatible(dt, -1, compat);
    if (node < 0 ||
        fdt_setprop(dt, node, "memory-region-names", region_names, sizeof(region_names)))
        goto unavailable;
    node = fdt_node_offset_by_compatible(dt, -1, compat);
    if (node < 0 || fdt_setprop(dt, node, "apple,firmware-iovas", iovas, sizeof(iovas)))
        goto unavailable;

    if (in_el2()) {
        static const char marker[] = "raw-no-xnu-ane-untouched-v1";
        int chosen_dt = fdt_path_offset(dt, "/chosen");
        if (chosen_dt < 0 ||
            fdt_setprop(dt, chosen_dt, "apple,ane-cold-boot", marker, sizeof(marker))) {
            if (optional) {
                reason = "cold-boot marker publication failed";
                goto unavailable;
            }
            printf("FDT: ANE cold-boot marker not set\n");
        }
    }

    if (optional) {
        node = fdt_node_offset_by_compatible(dt, -1, compat);
        if (node < 0 || fdt_setprop_empty(dt, node, "apple,firmware-preloaded")) {
            reason = "preload marker publication failed";
            goto unavailable;
        }
    }
    printf("FDT: %s: ANE firmware TEXT 0x%lx DATA 0x%lx reserved\n", path, seg[0].phys,
           seg[1].phys);
    return 0;

unavailable:
    if (optional) {
        printf("FDT: optional ANE handoff skipped: %s\n", reason);
        return -1;
    }
    printf("FDT: ANE disabled: %s\n", reason);
    node = fdt_node_offset_by_compatible(dt, -1, compat);
    int ret = node < 0 ? node : fdt_setprop_string(dt, node, "status", "disabled");
    if (ret) {
        printf("FDT: ANE: %s: status not set: %s\n", path, fdt_strerror(ret));
        return -1;
    }
    return 0;
}

/* Keep the legacy device and its reservations intact if the handoff fails. */
static void dt_ane_optional_handoff(int node, const char *compat)
{
    void *original = dt;
    size_t capacity = fdt_totalsize(original);
    void *scratch = malloc(capacity);
    if (!scratch) {
        printf("FDT: optional ANE handoff skipped: no FDT scratch space\n");
        return;
    }
    memcpy(scratch, original, capacity);
    dt = scratch;
    int ret = dt_set_ane_node(node, compat, true);
    dt = original;
    if (!ret)
        memcpy(original, scratch, capacity);
    free(scratch);
}

static int dt_set_ane_firmware(void)
{
    for (size_t i = 0; i < ARRAY_SIZE(ane_compatibles); i++) {
        int node = fdt_node_offset_by_compatible(dt, -1, ane_compatibles[i]);
        if (node >= 0)
            return dt_set_ane_node(node, ane_compatibles[i], false);
    }

    const char *legacy_compat = "apple,t8112-ane";
    int node = fdt_node_offset_by_compatible(dt, -1, legacy_compat);
    if (node >= 0)
        dt_ane_optional_handoff(node, legacy_compat);
    return 0;
}

static const char dcpext_aliases[][8] = {
    "dcpext",  "dcpext0", "dcpext1", "dcpext2", "dcpext3",
    "dcpext4", "dcpext5", "dcpext6", "dcpext7",
};

/* Commit a complete FDT update, or discard every partial edit. */
static int dt_display_transaction(int (*apply)(unsigned int), unsigned int index)
{
    void *original = dt;
    size_t capacity = fdt_totalsize(original);
    void *scratch = malloc(capacity);
    if (!scratch)
        return -1;
    memcpy(scratch, original, capacity);
    dt = scratch;
    int ret = apply(index);
    dt = original;
    if (!ret)
        memcpy(original, scratch, capacity);
    free(scratch);
    return ret;
}

#define T8122_DCPEXT_READY "apple,t8122-dcpext-firmware-ready"
#define T6031_DCPEXT_READY "apple,t6031-dcpext-firmware-ready"
#define T8132_DCPEXT_READY "apple,t8132-dcpext-firmware-ready"
#define T8132_DCP_READY    "apple,t8132-dcp-firmware-ready"

/* Native26 validates the inherited stream using the public locked-DART walker. */
static const char *ext26_step = "not-started";
static char ext26_detail[256];

static void dt_ext26_step(const char *step)
{
    ext26_step = step;
    ext26_detail[0] = 0;
    printf("FDT: J613 ext26 step=%s\n", step);
}

/* This receipt is written to the original tree after commit/rollback. */
static void dt_ext26_result(int error)
{
    char result[512];
    snprintf(result, sizeof(result), "step=%s error=%d%s%s", ext26_step, error,
             ext26_detail[0] ? " " : "", ext26_detail);
    printf("FDT: J613 ext26 result: %s\n", result);
    int chosen = fdt_path_offset(dt, "/chosen");
    int ret = chosen < 0
                  ? chosen
                  : fdt_setprop_string(dt, chosen, "aurora,j613-25g83-dcpext-result", result);
    if (ret)
        printf("FDT: J613 ext26 result publication failed: %d\n", ret);
}

struct dt_ext26_pages {
    const struct adt_segment_ranges *segments;
    u64 seen[4];
};

static int dt_ext26_page(u64 iova, u64 physical, void *cookie)
{
    struct dt_ext26_pages *p = cookie;
    for (unsigned int index = 0; index < 4; index++) {
        const struct adt_segment_ranges *s = p->segments + index;
        u64 bytes = ALIGN_UP((u64)s->size, SZ_16K);
        u64 start = s->remap & ((1UL << 36) - 1);
        if (index == 2 || iova < start || iova - start >= bytes)
            continue;
        if (physical != s->phys + iova - start)
            return -1;
        p->seen[index] += SZ_16K;
        return 0;
    }
    return -1;
}

/* No power or DART writes: an unlocked inherited stream is refused. */
static int dt_ext26_power(const struct pmgr_gate *gate, unsigned int depth)
{
    if (!gate->found || depth == 16)
        return -1;
    if (!gate->virt) {
        if (!gate->psreg)
            return -1;
        u32 state = read32(gate->psreg);
        printf("FDT: J613 ext26 power gate=%u address=%lx state=%x\n", gate->id, gate->psreg,
               state);
        if (((state >> 4) & 15) != 15 && !((state & BIT(28)) && (state & 15) == 15))
            return -1;
    }
    for (unsigned int parent = 0; parent < 2; parent++) {
        struct pmgr_gate ancestor;
        u16 id = gate->parent[parent];
        if (!id || id == gate->id)
            continue;
        if (pmgr_device_gate(gate->die, id, &ancestor) || dt_ext26_power(&ancestor, depth + 1))
            return -1;
    }
    return 0;
}

/* Hold the inherited CPU carrier before Linux's power-domain provider probes. */
static int dt_ext26_retain_cpu(const char *alias)
{
    int ext = fdt_path_offset(dt, alias), len;
    const fdt32_t *pd = ext < 0 ? NULL : fdt_getprop(dt, ext, "power-domains", &len);
    if (!pd || len != sizeof(*pd))
        return -1;
    int cpu = fdt_node_offset_by_phandle(dt, fdt32_ld(pd));
    const char *label = cpu < 0 ? NULL : fdt_getprop(dt, cpu, "label", &len);
    if (!label || len != sizeof("dispext_cpu") || memcmp(label, "dispext_cpu", len) ||
        fdt_node_check_compatible(dt, cpu, "apple,t8122-pmgr-pwrstate"))
        return -1;
    const fdt32_t *reg = fdt_getprop(dt, cpu, "reg", &len);
    if (!reg || len != 8 || fdt32_ld(reg) != 0x488 || fdt32_ld(reg + 1) != 4)
        return -1;
    if (fdt_setprop(dt, cpu, "apple,firmware-owned", NULL, 0))
        return -1;
    printf("FDT: J613 ext26 CPU domain retained before Linux PMGR probe; no power/reset write\n");
    return 0;
}

static int dt_ext26_publish(const char *alias, const u32 state[4], const char *uuid)
{
    int node = fdt_path_offset(dt, alias);
    const fdt32_t compat[] = {cpu_to_fdt32(26), cpu_to_fdt32(6), cpu_to_fdt32(2)};
    if (node < 0 || fdt_setprop(dt, node, "apple,firmware-compat", compat, sizeof(compat)) ||
        fdt_setprop(dt, node, "apple,j613-25g83-dcpext-boot-state", state, 4 * sizeof(*state)) ||
        fdt_setprop_string(dt, node, "apple,firmware-uuid", uuid))
        return -1;
    node = fdt_path_offset(dt, alias);
    return node < 0 ? -1 : fdt_setprop_u32(dt, node, "apple,j613-25g83-dcpext-handoff", 1);
}

static int dt_ext26_snapshot_inner(const char *alias)
{
    int panel = fdt_path_offset(dt, "dcp"), ext = fdt_path_offset(dt, alias), length;
    dt_ext26_step("internal-mapping-handoff");
    if (panel < 0 || !fdt_getprop(dt, panel, "apple,j613-25g83-mapping-handoff", NULL))
        return os_firmware.version == V26_6_2 ? -1
                                              : 0; /* The unchanged classic reservation path. */
    dt_ext26_step("board-firmware-alias");
    if (ext < 0 || chip_id != T8122 || os_firmware.version != V26_6_2 ||
        fdt_node_check_compatible(dt, 0, "apple,j613") || strcmp(alias, "dcpext"))
        return -1;
    dt_ext26_step("ADT-external-nub");
    int nub = adt_path_offset(adt, "/arm-io/dcpext/iop-dcpext-nub");
    u32 bytes, loaded;
    if (nub < 0)
        return -1;
    dt_ext26_step("ADT-segments-UUID-preloaded");
    const struct adt_segment_ranges *segments = adt_getprop(adt, nub, "segment-ranges", &bytes);
    const char *uuid = adt_getprop(adt, nub, "uuid", &loaded);
    if (!segments || bytes != 4 * sizeof(*segments) || !uuid ||
        loaded != sizeof("C042E95C-B9D8-3F0E-94B3-582A08AA6FDD") ||
        memcmp(uuid, "C042E95C-B9D8-3F0E-94B3-582A08AA6FDD", loaded) ||
        ADT_GETPROP(adt, nub, "pre-loaded", &loaded) != sizeof(loaded) || loaded != 1)
        return -1;
    dt_ext26_step("segment-flags");
    const u32 flags[] = {1, 0, 10, 2};
    for (unsigned int i = 0; i < 4; i++)
        if (segments[i].unk != flags[i])
            return -1;
    /* Require the complete power ancestry before reading processor MMIO. */
    dt_ext26_step("power-ancestry");
    struct pmgr_gate gate;
    unsigned int gates = 0;
    while (!pmgr_adt_gate("/arm-io/dcpext", "clock-gates", gates, &gate)) {
        if (gates++ == 16 || dt_ext26_power(&gate, 0))
            return -1;
    }
    if (!gates)
        return -1;
    dt_ext26_step("ADT-register-resources");
    u64 coproc, span, iommu;
    int path[8];
    if (adt_path_offset_trace(adt, "/arm-io/dcpext", path) < 0 ||
        adt_get_reg(adt, path, "reg", 0, &coproc, &span) ||
        adt_path_offset_trace(adt, "/arm-io/dart-dcpext", path) < 0 ||
        adt_get_reg(adt, path, "reg", 0, &iommu, &span))
        return -1;
    dt_ext26_step("DT-coproc-register");
    const fdt64_t *reg = fdt_getprop(dt, ext, "reg", &length);
    if (!reg || length < 16 || fdt64_ld(reg) != coproc)
        return -1;
    dt_ext26_step("DT-firmware-DART-register");
    int provider = dt_get_iommu_node(ext, 0);
    reg = provider < 0 ? NULL : fdt_getprop(dt, provider, "reg", &length);
    if (!reg || length < 16 || fdt64_ld(reg) != iommu)
        return -1;
    dt_ext26_step("ADT-DART-window");
    u64 window, window_size;
    int adart = adt_path_offset(adt, "/arm-io/dart-dcpext");
    if (adart < 0 || !adt_is_compatible(adt, adart, "dart,t8110"))
        return -1;
    if (ADT_GETPROP(adt, adart, "vm-base", &window) != sizeof(window) ||
        ADT_GETPROP(adt, adart, "vm-size", &window_size) != sizeof(window_size))
        return -1;
    dt_ext26_step("DT-DART-window");
    const fdt64_t *range = fdt_getprop(dt, provider, "apple,dma-range", &length);
    if (!range || length != 16 || fdt64_ld(range) != window || fdt64_ld(range + 1) != window_size)
        return -1;
    dt_ext26_step("hardware-boot-state");
    u32 state[4] = {1, read32(coproc + 0x44), read32(coproc + 0x48), read32(iommu + 0x200)};
    printf("FDT: J613 ext26 power=%u control=%x status=%x protect=%x\n", state[0], state[1],
           state[2], state[3]);
    if (!(state[3] & 1))
        return -1;
    dt_ext26_step("ADT-DRAM");
    int chosen = adt_path_offset(adt, "/chosen");
    u64 dram, size;
    if (chosen < 0 || ADT_GETPROP(adt, chosen, "dram-base", &dram) != sizeof(dram) ||
        ADT_GETPROP(adt, chosen, "dram-size", &size) != sizeof(size))
        return -1;
    dt_ext26_step("locked-stream5-pages");
    struct dt_ext26_pages maps = {.segments = segments};
    if (dart_walk_locked_t8110(iommu, min(span, fdt64_ld(reg + 1)), 5, dram, size, dt_ext26_page,
                               &maps))
        return -1;
    dt_ext26_step("segment-page-coverage");
    for (unsigned int i = 0; i < 4; i++)
        if (i != 2 && maps.seen[i] != ALIGN_UP((u64)segments[i].size, SZ_16K))
            return -1;
    /* Reserve every inherited root/leaf page, retaining the public DART view. */
    dt_ext26_step("locked-table-collection");
    u64 *tables = malloc(2049 * sizeof(*tables));
    size_t count = 0;
    int result = -1;
    if (!tables) {
        snprintf(ext26_detail, sizeof(ext26_detail),
                 "substep=allocation expected-bytes=%zu actual=null", 2049 * sizeof(*tables));
        result = -12;
        goto done;
    }
    result = dart_collect_native_t8110(iommu, 5, dram, size, tables, 2049, &count, ext26_detail,
                                       sizeof(ext26_detail));
    if (result)
        goto done;
    result = -1;
    dt_ext26_step("table-reservations");
    for (size_t i = 0; i < count; i++) {
        char name[64];
        snprintf(name, sizeof(name), "dcpext26-tables@%lx", tables[i]);
        if (dt_get_or_add_reserved_mem(name, "apple,asc-mem", true, tables[i], SZ_16K) < 0)
            goto done;
    }
    for (unsigned int i = 0; i < 4; i++)
        state[i] = cpu_to_fdt32(state[i]);
    dt_ext26_step("identity-state-publication");
    result = dt_ext26_publish(alias, state, uuid);
done:
    free(tables);
    return result;
}

static int dt_ext26_snapshot(const char *alias)
{
    int previous = exc_guard;
    int faults = exc_count;
    exc_guard = GUARD_MARK | GUARD_SILENT;
    int result = dt_ext26_snapshot_inner(alias);
    sysop("dsb sy");
    sysop("isb");
    exc_guard = previous;
    if (exc_count != faults) {
        char prior_detail[sizeof(ext26_detail)];
        memcpy(prior_detail, ext26_detail, sizeof(prior_detail));
        snprintf(ext26_detail, sizeof(ext26_detail), "substep=guard-fault prior=%.190s",
                 prior_detail);
        printf("FDT: J613 ext26 MMIO fault during %s\n", ext26_step);
        return -1;
    }
    return result;
}

/*
 * Find an existing reservation for a native26 segment. Only an exact no-map
 * match of a segment the internal DCP shares may be reused; any other overlap
 * is refused with -FDT_ERR_INTERNAL. No overlap returns -FDT_ERR_NOTFOUND.
 */
static int dt_ext26_existing_reservation(u64 physical, u64 bytes, bool shared)
{
    int parent = fdt_path_offset(dt, "/reserved-memory"), node, found = -FDT_ERR_NOTFOUND;
    fdt_for_each_subnode(node, dt, parent)
    {
        int len;
        const fdt64_t *reg = fdt_getprop(dt, node, "reg", &len);
        if (!reg || len != 16)
            continue;
        u64 start = fdt64_ld(reg), span = fdt64_ld(reg + 1);
        if (start >= physical + bytes || physical >= start + span)
            continue;
        if (!shared || start != physical || span != bytes || found >= 0 ||
            !fdt_getprop(dt, node, "no-map", NULL))
            return -FDT_ERR_INTERNAL;
        found = node;
    }
    return found;
}

static int dt_ext26_reserve(const char *alias)
{
    int nub = adt_path_offset(adt, "/arm-io/dcpext/iop-dcpext-nub");
    u32 length;
    const struct adt_segment_ranges *segments = adt_getprop(adt, nub, "segment-ranges", &length);
    int owner = fdt_path_offset(dt, alias);
    u32 phandle = fdt_get_phandle(dt, owner);
    if (!phandle &&
        (fdt_generate_phandle(dt, &phandle) || fdt_setprop_u32(dt, owner, "phandle", phandle)))
        return -1;
    const char *names[] = {"asc-firmware", "dcp_data", "os_log", "heap"};
    for (unsigned int i = 0; i < 4; i++) {
        u64 physical = segments[i].phys;
        u64 bytes = ALIGN_UP((u64)segments[i].size, SZ_16K);
        /* Only firmware text and the log buffer are shared with the internal DCP. */
        int found = dt_ext26_existing_reservation(physical, bytes, i == 0 || i == 2);
        if (found == -FDT_ERR_INTERNAL)
            return -1;
        if (found < 0) {
            char name[64];
            snprintf(name, sizeof(name), "ext26-%s@%lx", names[i], physical);
            found = dt_get_or_add_reserved_mem(name, "apple,asc-mem", true, physical, bytes);
        }
        if (found < 0)
            return -1;
        u32 mem = fdt_get_phandle(dt, found);
        if (!mem)
            return -1;
        if (i != 2 &&
            dt_device_set_reserved_mem(found, names[i], phandle, segments[i].remap, bytes))
            return -1;
        if (i == 2 && fdt_getprop(dt, found, "iommu-addresses", NULL))
            return -1;
        if (dt_device_add_mem_region(alias, mem, names[i]))
            return -1;
    }
    return dt_set_dcp_firmware(alias);
}

/*
 * Power of a DT node's first power domain (an apple,t8103-pmgr-pwrstate register): 1 when it is
 * on, 0 when it is off, -1 for any other state or a domain that cannot be read.
 */
static int dt_node_power(int node)
{
    int len = 0;
    const fdt32_t *pd = fdt_getprop(dt, node, "power-domains", &len);
    int ps = pd && len >= 4 ? fdt_node_offset_by_phandle(dt, fdt32_ld(pd)) : -1;
    const fdt32_t *reg = ps < 0 ? NULL : fdt_getprop(dt, ps, "reg", &len);
    if (!reg || len < 4 || fdt_node_check_compatible(dt, ps, "apple,t8103-pmgr-pwrstate"))
        return -1;
    u64 pmgr = dt_get_address(dt, fdt_parent_offset(dt, ps));
    if (!pmgr)
        return -1;
    u32 actual = (read32(pmgr + fdt32_ld(reg)) >> 4) & 15;
    return actual == 15 ? 1 : actual == 0 ? 0 : -1;
}

/*
 * Fail closed on the DARTs of the external processor at @alias before it is promised to the
 * kernel: every DART its DT node and children reference (iommus) is read. A DART whose own power
 * domain is off holds nothing for the kernel to keep; one that is on is read under the exception
 * guard (dart_collect_inherited_t8110()): unlocked and idle, nothing to keep; locked, the tables
 * an earlier stage left are reserved. Anything else (a domain neither on nor off, a live unlocked
 * stream, tables that cannot be collected, an MMIO fault, a tree that cannot be walked) refuses
 * the processor; the panel is not affected. So does a description that cannot be read whole: an
 * empty iommus, one that is not a list of (DART, stream) pairs, a provider that does not take one
 * cell, or no DART at all on the processor and its children.
 */
static int dt_dcpext_inherited_darts(const char *alias)
{
    int chosen = adt_path_offset(adt, "/chosen");
    u64 dram, size;
    if (chosen < 0 || ADT_GETPROP(adt, chosen, "dram-base", &dram) != sizeof(dram) ||
        ADT_GETPROP(adt, chosen, "dram-size", &size) != sizeof(size))
        return -1;

    int owner = fdt_path_offset(dt, alias);
    if (owner < 0)
        return -1;
    u64 *tables = malloc(256 * sizeof(*tables));
    if (!tables)
        return -1;
    int result = 0, device = owner, depth = 0;
    size_t total = 0, darts = 0;
    int previous = exc_guard, faults = exc_count;
    exc_guard = GUARD_MARK | GUARD_SILENT;
    /* The processor node, then its children (piodma). Read only: no tree writes in the walk. */
    do {
        int len = 0;
        const fdt32_t *iommus = fdt_getprop(dt, device, "iommus", &len);
        /* One phandle and one stream cell per DART: anything else is not read in part. */
        if (iommus && (len <= 0 || len % (2 * (int)sizeof(*iommus))))
            result = -1;
        for (int i = 0; !result && iommus && i + 1 < len / (int)sizeof(*iommus); i += 2) {
            int provider = fdt_node_offset_by_phandle(dt, fdt32_ld(&iommus[i]));
            u64 base = provider < 0 ? 0 : dt_get_address(dt, provider);
            int cells_len = 0;
            const fdt32_t *cells =
                provider < 0 ? NULL : fdt_getprop(dt, provider, "#iommu-cells", &cells_len);
            char detail[160] = "";
            size_t count = 0;
            if (!base || fdt_node_check_compatible(dt, provider, "apple,t8110-dart") || !cells ||
                cells_len != sizeof(*cells) || fdt32_ld(cells) != 1) {
                result = -1;
                break;
            }
            darts++;
            int power = dt_node_power(provider);
            if (power > 0)
                result = dart_collect_inherited_t8110(base, dram, size, tables + total, 256 - total,
                                                      &count, detail, sizeof(detail));
            else
                result = power;
            sysop("dsb sy");
            sysop("isb");
            if (exc_count != faults)
                result = -1;
            printf("FDT: '%s' DART %lx: power %s %s%s\n", alias, base,
                   power > 0 ? "on"
                   : power   ? "unknown"
                             : "off",
                   detail, result ? " (refused)" : "");
            total += count;
        }
        device = fdt_next_node(dt, device, &depth);
        if (device < 0 && device != -FDT_ERR_NOTFOUND)
            result = -1;
    } while (!result && device >= 0 && depth > 0);
    exc_guard = previous;
    if (!result && !darts)
        result = -1;
    if (result)
        printf("FDT: '%s': %zu DART(s) inspected, refused\n", alias, darts);
    for (size_t t = 0; !result && t < total; t++) {
        char name[48];
        snprintf(name, sizeof(name), "dcpext-tables@%lx", tables[t]);
        if (dt_get_or_add_reserved_mem(name, "apple,asc-mem", true, tables[t], SZ_16K) < 0)
            result = -1;
    }
    free(tables);
    return result;
}

/*
 * Where the external processor runs the handed-over image, the internal handoff already reserved
 * its text (and its __OS_LOG) with exact no-map nodes: give this processor those nodes, its text
 * at its own IOVA and the log physical as the internal DCP uses it, instead of reserving the same
 * pages a second time. Any other overlap refuses; a segment nothing reserved yet gets its own
 * node, as before.
 */
static int dt_t8122_dcpext_reserve(const char *nub_path, const char *alias)
{
    int nub = adt_path_offset(adt, nub_path), owner = fdt_path_offset(dt, alias);
    u32 len = 0;
    const struct adt_segment_ranges *seg =
        nub < 0 ? NULL : adt_getprop(adt, nub, "segment-ranges", &len);
    if (!seg || !len || len % sizeof(*seg) || owner < 0)
        return -1;
    u32 phandle = fdt_get_phandle(dt, owner);
    if (!phandle &&
        (fdt_generate_phandle(dt, &phandle) || fdt_setprop_u32(dt, owner, "phandle", phandle)))
        return -1;
    for (u32 i = 0; i < len / sizeof(*seg); i++) {
        u64 bytes = ALIGN_UP((u64)seg[i].size, SZ_16K);
        bool log = seg[i].unk == 0xa;
        int found =
            dt_ext26_existing_reservation(seg[i].phys, bytes, !i || log /* text, __OS_LOG */);
        if (found == -FDT_ERR_INTERNAL) {
            printf("FDT: '%s' segment %u at %lx overlaps another reservation\n", alias, i,
                   seg[i].phys);
            return -1;
        }
        bool reused = found >= 0;
        if (!reused) {
            char name[64];
            snprintf(name, sizeof(name), "asc-firmware@%lx", seg[i].phys);
            found = dt_get_or_add_reserved_mem(name, "apple,asc-mem", true, seg[i].phys, bytes);
        }
        u32 mem = found < 0 ? 0 : fdt_get_phandle(dt, found);
        if (!mem)
            return -1;
        if (reused)
            printf("FDT: '%s' segment %u shares %s\n", alias, i, fdt_get_name(dt, found, NULL));
        /* The log is a physical buffer, never mapped (as the internal DCP's): no IOVA. */
        if (log ? (reused ? fdt_getprop(dt, found, "iommu-addresses", NULL) != NULL
                          : fdt_setprop_empty(dt, found, "apple,dcp-os-log") < 0)
                : dt_device_set_reserved_mem(found, "dcpext", phandle, seg[i].remap, bytes) < 0)
            return -1;
        owner = fdt_path_offset(dt, alias);
        if (owner < 0 || fdt_appendprop_u32(dt, owner, "memory-region", mem))
            return -1;
    }
    return dt_set_dcp_firmware(alias);
}

static int dt_reserve_dcpext_ready(unsigned int n, const char *marker, bool shared_image)
{
    if (n >= ARRAY_SIZE(dcpext_aliases))
        return -1;
    const char *alias = dcpext_aliases[n];
    bool ext26 = shared_image && chip_id == T8122;
    char path[48];
    snprintf(path, sizeof(path), "/arm-io/%s/iop-%s-nub", alias, alias);
    if (ext26)
        dt_ext26_step("segment-DRAM-bounds");
    int nub = adt_path_offset(adt, path);
    int chosen = adt_path_offset(adt, "/chosen");
    u32 len = 0;
    const struct adt_segment_ranges *segments =
        nub < 0 ? NULL : adt_getprop(adt, nub, "segment-ranges", &len);
    u64 dram_base = 0, dram_size = 0;
    if (!segments || !len || len % sizeof(*segments) || len / sizeof(*segments) > 64 ||
        chosen < 0 || ADT_GETPROP(adt, chosen, "dram-base", &dram_base) != sizeof(dram_base) ||
        ADT_GETPROP(adt, chosen, "dram-size", &dram_size) != sizeof(dram_size) || !dram_size ||
        dram_base > UINT64_MAX - dram_size)
        return -1;
    for (u32 i = 0; i < len / sizeof(*segments); i++) {
        u64 size = ALIGN_UP((u64)segments[i].size, SZ_16K);
        if (!size || (segments[i].phys & (SZ_16K - 1)) || segments[i].phys < dram_base ||
            size > dram_size || segments[i].phys - dram_base > dram_size - size ||
            segments[i].remap > UINT64_MAX - size)
            return -1;
    }
    /* Only T8122 can take the J613 native26 path; T6031 and J713 keep shared reservation. */
    if (ext26 && dt_ext26_snapshot(alias))
        return -1;
    int ext = fdt_path_offset(dt, alias);
    bool native =
        ext26 && ext >= 0 && fdt_getprop(dt, ext, "apple,j613-25g83-dcpext-handoff", NULL);
    if (native)
        dt_ext26_step("firmware-memory-reservations");
    if (native ? dt_ext26_reserve(alias)
        : shared_image
            ? dt_dcpext_inherited_darts(alias) || dt_t8122_dcpext_reserve(path, alias)
            : (dt_reserve_asc_firmware(path, NULL, alias, true, 0) || dt_set_dcp_firmware(alias)))
        return -1;
    if (native) {
        dt_ext26_step("CPU-domain-retention");
        if (dt_ext26_retain_cpu(alias))
            return -1;
        dt_ext26_step("firmware-ready-publication");
    }
    int node = fdt_path_offset(dt, alias);
    return node < 0 ? node : fdt_setprop_u32(dt, node, marker, 1);
}

static int dt_reserve_t8122_dcpext_one(unsigned int n)
{
    return dt_reserve_dcpext_ready(n, T8122_DCPEXT_READY, true);
}

static int dt_reserve_t6031_dcpext_one(unsigned int n)
{
    return dt_reserve_dcpext_ready(n, T6031_DCPEXT_READY, true);
}

static int dt_reserve_j713_dcpext_one(unsigned int n)
{
    if (n >= ARRAY_SIZE(dcpext_aliases))
        return -1;
    const char *alias = dcpext_aliases[n];
    char path[48];
    u32 len = 0;

    /* Published like the internal DCP's; the firmware version gates the adoption. */
    snprintf(path, sizeof(path), "/arm-io/%s/iop-%s-nub", alias, alias);
    int nub = adt_path_offset(adt, path);
    const char *uuid = nub < 0 ? NULL : adt_getprop(adt, nub, "uuid", &len);
    int node = fdt_path_offset(dt, alias);
    if (!uuid || len != 37 || uuid[len - 1] || node < 0 ||
        fdt_setprop_string(dt, node, "apple,firmware-uuid", uuid))
        return -1;
    return dt_reserve_dcpext_ready(n, T8132_DCPEXT_READY, false);
}

/*
 * iBoot leaves an external DCP it started with DISPEXTn SYS and FE on, and its CPU domain
 * targeted on but gated by hardware while the controller idles. Read only: the CPU domain and
 * the controller's registers are left to the kernel.
 */
static bool dt_j713_dcpext_powered(const char *alias)
{
    char sys[16], fe[16], cpu[16];

    /* dcpext0 and dcpext1 only: DISPEXT0 and DISPEXT1. */
    if (strlen(alias) != 7 || (alias[6] != '0' && alias[6] != '1'))
        return false;
    snprintf(sys, sizeof(sys), "DISPEXT%c_SYS", alias[6]);
    snprintf(fe, sizeof(fe), "DISPEXT%c_FE", alias[6]);
    snprintf(cpu, sizeof(cpu), "DISPEXT%c_CPU", alias[6]);
    return pmgr_power_is_on(0, sys) == 1 && pmgr_power_is_on(0, fe) == 1 &&
           pmgr_power_is_requested(0, cpu) == 1;
}

/*
 * J713: iBoot starts both external DCPs and leaves them quiesced, as it does the internal one,
 * with their DARTs set up. Reserve their firmware memory and mark each
 * apple,t8132-dcpext node ready for the kernel to adopt the running controller. On by default
 * wherever the tree describes the controller, unless a config line was lost; the boot.bin config
 * line chosen.aurora,j713-dcpext=0 turns it off (any value other than 1 does). Only after the
 * internal DCP was handed over (an external DCP must never cost the panel), only for an
 * apple,t8132-dcpext node, and only for a controller iBoot left powered. Those are the hardware's
 * conditions, so the board is not checked.
 */
static void dt_reserve_j713_dcpext(void)
{
    int chosen = fdt_path_offset(dt, "/chosen");
    int len = 0;
    const char *opt = chosen < 0 ? NULL : fdt_getprop(dt, chosen, "aurora,j713-dcpext", &len);
    int dcp = fdt_path_offset(dt, "dcp");
    /*
     * Without a config line the external displays are handed over, unless a line was lost (an
     * owner's =0 may be among them); with one, only "1" arms.
     */
    bool wanted = opt ? len == 2 && opt[0] == '1' && opt[1] == '\0' : !chosen_lost;
    bool armed = wanted && dcp >= 0 && fdt_getprop(dt, dcp, "apple,firmware-uuid", NULL);

    for (size_t n = 0; n < ARRAY_SIZE(dcpext_aliases); n++) {
        const char *alias = dcpext_aliases[n];
        int node = fdt_path_offset(dt, alias);
        if (node < 0)
            continue;

        /* Withdraw a previous promise before attempting a fresh transaction. */
        int ret = fdt_delprop(dt, node, T8132_DCPEXT_READY);
        if (ret && ret != -FDT_ERR_NOTFOUND) {
            printf("FDT: cannot clear the '%s' firmware marker\n", alias);
            continue;
        }
        if (!armed) {
            printf("FDT: '%s' firmware not reserved (off by chosen.aurora,j713-dcpext, a lost "
                   "config line, or no internal display handoff); kernel gate remains closed\n",
                   alias);
            continue;
        }
        node = fdt_path_offset(dt, alias);
        const char *status = fdt_getprop(dt, node, "status", &len);
        /* Older embedded trees disable the controller; current kernels keep it
         * available and gate adoption on the ready marker. Preserve either form. */
        bool supported_status =
            (!status && len == -FDT_ERR_NOTFOUND) ||
            (status && ((len == sizeof("disabled") && !memcmp(status, "disabled", len)) ||
                        (len == sizeof("okay") && !memcmp(status, "okay", len)) ||
                        (len == sizeof("ok") && !memcmp(status, "ok", len))));
        if (!supported_status || fdt_node_check_compatible(dt, node, "apple,t8132-dcpext"))
            continue;
        if (!dt_j713_dcpext_powered(alias)) {
            printf("FDT: '%s' is not powered; kernel gate remains closed\n", alias);
            continue;
        }
        if (dt_display_transaction(dt_reserve_j713_dcpext_one, n))
            printf("FDT: '%s' firmware not ready; kernel gate remains closed\n", alias);
        else
            printf("FDT: '%s' firmware reserved, left to the kernel\n", alias);
    }
}

/*
 * The first firmware segment of the ADT nub at @path: where the processor's image (its text) sits.
 */
static bool adt_nub_first_segment(const char *path, u64 *phys, u32 *size, const char **uuid)
{
    int nub = adt_path_offset(adt, path);
    u32 len = 0, uuid_len = 0;
    const struct adt_segment_ranges *seg =
        nub < 0 ? NULL : adt_getprop(adt, nub, "segment-ranges", &len);

    /* Segment 0 must be the text (flags 1). */
    if (!seg || len < sizeof(*seg) || len % sizeof(*seg) || !seg[0].size || seg[0].unk != 1)
        return false;
    *uuid = adt_getprop(adt, nub, "uuid", &uuid_len);
    if (!*uuid || !uuid_len || (*uuid)[uuid_len - 1] || uuid_len != strlen(*uuid) + 1)
        return false;
    *phys = seg[0].phys;
    *size = seg[0].size;
    return true;
}

/*
 * Does the external processor at @alias run the image the internal display handoff pinned? iBoot
 * then loads no image of its own for it: its nub names the internal DCP's image (same uuid) and its
 * first segment is the internal DCP's text (seen with macOS 27.2 on the J615). The kernel starts
 * it on that image, beside the panel, in the panel's DMA window.
 */
static bool dt_t8122_dcpext_shares_image(const char *alias)
{
    char path[48];
    u64 ext_phys, dcp_phys;
    u32 ext_size, dcp_size;
    const char *ext_uuid, *dcp_uuid;

    snprintf(path, sizeof(path), "/arm-io/%s/iop-%s-nub", alias, alias);
    return adt_nub_first_segment(path, &ext_phys, &ext_size, &ext_uuid) &&
           adt_nub_first_segment("/arm-io/dcp/iop-dcp-nub", &dcp_phys, &dcp_size, &dcp_uuid) &&
           ext_phys == dcp_phys && ext_size == dcp_size && !strcmp(ext_uuid, dcp_uuid);
}

/*
 * T8122: reserve the external DCP firmware for the kernel's gate only when the internal display
 * was handed over (apple,t8122-handoff on dcp), the one case where the kernel would enable it.
 * With the boot.bin config line chosen.aurora,t8122-dcpext=1 it is armed; any other value turns it
 * off. Without a line it is on by default where the external processor runs the image the
 * internal handoff pinned (dt_t8122_dcpext_shares_image()), unless a config line was lost (an
 * owner's =0 may be among them). Otherwise it stays off without the line: an external DCP that
 * does not run the image the internal handoff pinned is not known to work. (Pre-aurora15 kernels
 * crashed the internal DCP after disp0 DART faults with dcpext enabled.)
 */
static bool dt_t8122_dcpext_armed(const char *alias)
{
    int chosen = fdt_path_offset(dt, "/chosen");
    int len = 0;
    const char *opt = chosen < 0 ? NULL : fdt_getprop(dt, chosen, "aurora,t8122-dcpext", &len);
    int panel = fdt_path_offset(dt, "dcp");
    bool native = panel >= 0 && fdt_getprop(dt, panel, "apple,j613-25g83-mapping-handoff", NULL);
    if (native)
        opt = chosen < 0 ? NULL : fdt_getprop(dt, chosen, "aurora,j613-25g83-dcpext", &len);

    if (native)
        return opt && len == 2 && opt[0] == '1' && opt[1] == '\0';
    if (panel < 0 || !fdt_getprop(dt, panel, "apple,t8122-handoff", NULL))
        return false;
    if (opt)
        return len == 2 && opt[0] == '1' && opt[1] == '\0';
    return !chosen_lost && dt_t8122_dcpext_shares_image(alias);
}

/*
 * T6031: reserve an external DCP's firmware for the kernel's gate only when the internal display
 * was handed over (apple,t6031-handoff on dcp) and the external processor shares the internal
 * image's ADT text range and UUID (dt_t8122_dcpext_shares_image()). With
 * chosen.aurora,t6031-dcpext=1 it is armed; any other value turns it off. Without a line it is on
 * by default unless a config line was lost.
 */
static bool dt_t6031_dcpext_armed(const char *alias)
{
    int chosen = fdt_path_offset(dt, "/chosen");
    int len = 0;
    const char *opt = chosen < 0 ? NULL : fdt_getprop(dt, chosen, "aurora,t6031-dcpext", &len);
    int panel = fdt_path_offset(dt, "dcp");

    if (panel < 0 || !fdt_getprop(dt, panel, "apple,t6031-handoff", NULL))
        return false;
    if (!dt_t8122_dcpext_shares_image(alias))
        return false;
    if (opt)
        return len == 2 && opt[0] == '1' && opt[1] == '\0';
    return !chosen_lost;
}

/*
 * T8122 firmware-ready handoff adapted from Marius Gehrmann's public patch.
 * Copyright (c) 2026 Marius Gehrmann; additional MIT notice:
 * 3rdparty_licenses/LICENSE.Marius-Gehrmann.
 *
 * With enable=false, leave the controller disabled for the kernel's gate, and reserve its
 * firmware only when armed (dt_t8122_dcpext_armed() / dt_t6031_dcpext_armed()). A previous
 * promise is withdrawn either way.
 */
static int dt_reserve_dcpext_firmware(bool enable)
{
    bool is_t8122 = chip_id == T8122 && !fdt_node_check_compatible(dt, 0, "apple,t8122");
    bool is_t6031 = chip_id == T6031 && !fdt_node_check_compatible(dt, 0, "apple,t6031");
    if (!enable && !is_t8122 && !is_t6031)
        return 0;
    /* reserve asc for all  */
    for (size_t n = 0; n < ARRAY_SIZE(dcpext_aliases); n++) {
        const char *dcpext_alias = dcpext_aliases[n];
        char adt_path[48];

        snprintf(adt_path, sizeof(adt_path) - 1, "/arm-io/%s/iop-%s-nub", dcpext_alias,
                 dcpext_alias);
        adt_path[sizeof(adt_path) - 1] = '\0';

        if (enable && adt_path_offset(adt, adt_path) < 0)
            continue;

        int dcpext_node = fdt_path_offset(dt, dcpext_alias);
        if (dcpext_node < 0)
            continue;

        if (!enable) {
            const char *ready_prop = is_t6031 ? T6031_DCPEXT_READY : T8122_DCPEXT_READY;
            const char *ext_compat = is_t6031 ? "apple,t6031-dcpext" : "apple,t8122-dcpext";
            /* Withdraw a previous promise before attempting a fresh transaction. */
            int ret = fdt_delprop(dt, dcpext_node, ready_prop);
            if (ret && ret != -FDT_ERR_NOTFOUND)
                return ret;
            bool native26 = is_t8122 && os_firmware.version == V26_6_2 &&
                            !fdt_node_check_compatible(dt, 0, "apple,j613");
            if (native26)
                dt_ext26_step("native-switch-and-internal-handoff");
            bool armed = is_t6031 ? dt_t6031_dcpext_armed(dcpext_alias)
                                  : dt_t8122_dcpext_armed(dcpext_alias);
            if (!armed) {
                if (native26)
                    dt_ext26_result(-1);
                printf("FDT: '%s' firmware not reserved (needs the internal display handoff, and "
                       "chosen.aurora,%s-dcpext=1 unless it runs the handed-over image); "
                       "kernel gate remains closed\n",
                       dcpext_alias, is_t6031 ? "t6031" : "t8122");
                continue;
            }
            dcpext_node = fdt_path_offset(dt, dcpext_alias);
            int len = 0;
            const char *status = fdt_getprop(dt, dcpext_node, "status", &len);
            if (!status || len != sizeof("disabled") || strcmp(status, "disabled") ||
                fdt_node_check_compatible(dt, dcpext_node, ext_compat)) {
                if (native26) {
                    dt_ext26_step("external-disabled-compatible");
                    dt_ext26_result(-1);
                }
                continue;
            }
            int result = dt_display_transaction(
                is_t6031 ? dt_reserve_t6031_dcpext_one : dt_reserve_t8122_dcpext_one, n);
            if (native26)
                dt_ext26_result(result);
            if (result)
                printf("FDT: '%s' firmware not ready; kernel gate remains closed\n", dcpext_alias);
            else
                printf("FDT: '%s' firmware reserved, left to the kernel\n", dcpext_alias);
            continue;
        }

        int ret = dt_reserve_asc_firmware(adt_path, NULL, dcpext_alias, true, 0);
        if (ret < 0)
            bail("FDT: reserving ASC firmware for %s failed!\n", dcpext_alias);

        ret = dt_set_dcp_firmware(dcpext_alias);
        if (ret)
            continue;

        ret = dt_enable_dcp_with_typec_routes(dcpext_alias);
        if (ret)
            printf("FDT: failed to enable '%s'\n", dcpext_alias);
    }

    return 0;
}

/*
 * A display block whose ADT describes external display processors (an iop-dcpextN-nub) but no
 * internal one: no /arm-io/dcp and no /arm-io/disp0, as on the M3 Ultra Mac Studio (J575D, whose
 * displays are dcpext0..7). Keyed on the ADT's shape, not on a board or chip.
 */
static bool adt_dcpext_only(void)
{
    if (adt_path_offset(adt, "/arm-io/dcp") >= 0 || adt_path_offset(adt, "/arm-io/disp0") >= 0)
        return false;
    for (size_t n = 0; n < ARRAY_SIZE(dcpext_aliases); n++) {
        char path[48];
        snprintf(path, sizeof(path), "/arm-io/%s/iop-%s-nub", dcpext_aliases[n], dcpext_aliases[n]);
        if (adt_path_offset(adt, path) >= 0)
            return true;
    }
    return false;
}

/*
 * The DCP images a dcpext-only block may run, by OS firmware. Without an internal display
 * handoff nothing has pinned the image, so each processor's own nub must name one of these:
 * T6031's image (t603xdcp), which macOS 27.2 (26B123) also loads for the T6032's dcpexts.
 */
static const struct {
    enum fw_version os_fw;
    const char *uuid;
} dcpext_only_images[] = {
    {V27_2, "0C885956-0484-36CA-97D6-0255FA2D4F9E"},
};

/*
 * dcpext-only: reserve the firmware of the external processor at @alias for the kernel's gate
 * when iBoot loaded it (pre-loaded on its nub), its first segment is the text, and its nub's
 * uuid is a known image for this OS firmware (dcpext_only_images[]). This takes the place of the
 * internal handoff the T6031 laptops need (dt_t6031_dcpext_armed()): there is no internal DCP
 * whose image could be shared. Same config line as T6031 (the nodes are apple,t6031-dcpext):
 * chosen.aurora,t6031-dcpext=1 arms, any other value turns it off, and without a line it is on
 * unless a config line was lost.
 */
static bool dt_dcpext_only_armed(const char *alias)
{
    int chosen = fdt_path_offset(dt, "/chosen");
    int len = 0;
    const char *opt = chosen < 0 ? NULL : fdt_getprop(dt, chosen, "aurora,t6031-dcpext", &len);
    char path[48];
    u64 phys;
    u32 size, plen = 0;
    const char *uuid;
    bool known = false;

    snprintf(path, sizeof(path), "/arm-io/%s/iop-%s-nub", alias, alias);
    int nub = adt_path_offset(adt, path);
    if (nub < 0 || !adt_getprop(adt, nub, "pre-loaded", &plen) ||
        !adt_nub_first_segment(path, &phys, &size, &uuid))
        return false;
    for (size_t i = 0; i < ARRAY_SIZE(dcpext_only_images); i++)
        if (os_firmware.version == dcpext_only_images[i].os_fw &&
            !strcmp(uuid, dcpext_only_images[i].uuid))
            known = true;
    if (!known) {
        printf("FDT: '%s' runs DCP image %s, not one known for OS firmware %s\n", alias, uuid,
               os_firmware.string);
        return false;
    }
    if (opt)
        return len == 2 && opt[0] == '1' && opt[1] == '\0';
    return !chosen_lost;
}

/* One dcpext-only processor, in its own transaction: its image's uuid, then its firmware. */
static int dt_reserve_dcpext_only_one(unsigned int n)
{
    if (n >= ARRAY_SIZE(dcpext_aliases))
        return -1;
    const char *alias = dcpext_aliases[n];
    char path[48];
    u32 len = 0;

    snprintf(path, sizeof(path), "/arm-io/%s/iop-%s-nub", alias, alias);
    int nub = adt_path_offset(adt, path);
    const char *uuid = nub < 0 ? NULL : adt_getprop(adt, nub, "uuid", &len);
    int node = fdt_path_offset(dt, alias);
    if (!uuid || len != 37 || uuid[len - 1] || node < 0 ||
        fdt_setprop_string(dt, node, "apple,firmware-uuid", uuid))
        return -1;
    return dt_reserve_dcpext_ready(n, T6031_DCPEXT_READY, true);
}

/*
 * dcpext-only display block (adt_dcpext_only()): each external processor the ADT and the device
 * tree describe (a disabled apple,t6031-dcpext node at its alias) is reserved for the kernel's
 * gate on its own, as dt_reserve_dcpext_firmware() does for T6031 beside the internal panel, but
 * with the image's uuid and segments from its own iop-dcpextN-nub instead of the internal
 * handoff's: firmware memory and its DART mappings (dt_dcpext_inherited_darts(),
 * dt_t8122_dcpext_reserve(), segments shared between processors reserved once),
 * apple,firmware-uuid/-version/-compat and apple,t6031-dcpext-firmware-ready. A previous promise
 * is withdrawn first, on every described node, even one whose nub is missing. The nodes stay
 * disabled: the kernel decides.
 */
static void dt_reserve_dcpext_only(void)
{
    if (!adt_dcpext_only())
        return;
    for (size_t n = 0; n < ARRAY_SIZE(dcpext_aliases); n++) {
        const char *alias = dcpext_aliases[n];
        char path[48];
        int len = 0;

        snprintf(path, sizeof(path), "/arm-io/%s/iop-%s-nub", alias, alias);
        int node = fdt_path_offset(dt, alias);
        if (node < 0) {
            if (adt_path_offset(adt, path) >= 0)
                printf("FDT: '%s' is not in the device tree; firmware not reserved\n", alias);
            continue;
        }
        /* Withdraw any earlier promise first, also for a node whose nub is missing. */
        int ret = fdt_delprop(dt, node, T6031_DCPEXT_READY);
        if (ret && ret != -FDT_ERR_NOTFOUND) {
            printf("FDT: cannot clear the '%s' firmware marker\n", alias);
            continue;
        }
        if (adt_path_offset(adt, path) < 0) {
            if (!ret)
                printf("FDT: '%s' has no nub in the ADT; firmware marker withdrawn\n", alias);
            continue;
        }
        node = fdt_path_offset(dt, alias);
        const char *status = fdt_getprop(dt, node, "status", &len);
        if (!status || len != sizeof("disabled") || strcmp(status, "disabled") ||
            fdt_node_check_compatible(dt, node, "apple,t6031-dcpext")) {
            printf("FDT: '%s' is not a disabled apple,t6031-dcpext; firmware not reserved\n",
                   alias);
            continue;
        }
        if (!dt_dcpext_only_armed(alias)) {
            printf("FDT: '%s' firmware not reserved (no internal DCP: needs a pre-loaded, known "
                   "image on its nub, and chosen.aurora,t6031-dcpext=1 or no config line); "
                   "kernel gate remains closed\n",
                   alias);
            continue;
        }
        if (dt_display_transaction(dt_reserve_dcpext_only_one, n))
            printf("FDT: '%s' firmware not ready; kernel gate remains closed\n", alias);
        else
            printf("FDT: '%s' firmware reserved (dcpext-only), left to the kernel\n", alias);
    }
}

static struct disp_mapping disp_reserved_regions_t8103[] = {
    {"region-id-50", "dcp_data", true, false, false},
    {"region-id-57", "region57", true, false, false},
    // The 2 following regions are mapped in dart-dcp sid 0 and dart-disp0 sid 0 and 4
    {"region-id-94", "region94", true, true, false},
    {"region-id-95", "region95", true, false, true},
};

static struct disp_mapping dcpext_reserved_regions_t8103[] = {
    {"region-id-73", "dcpext_data", true, false, false},
    {"region-id-74", "region74", true, false, false},
};

static struct disp_mapping disp_reserved_regions_t8112[] = {
    {"region-id-49", "asc-firmware", true, false, false},
    {"region-id-50", "dcp_data", true, false, false},
    {"region-id-57", "region57", true, false, false},
    // The 2 following regions are mapped in dart-dcp sid 5 and dart-disp0 sid 0 and 4
    {"region-id-94", "region94", true, true, false},
    {"region-id-95", "region95", true, false, true},
};

static struct disp_mapping disp_reserved_regions_t600x[] = {
    {"region-id-50", "dcp_data", true, false, false},
    {"region-id-57", "region57", true, false, false},
    // The 2 following regions are mapped in dart-dcp sid 0 and dart-disp0 sid 0 and 4
    {"region-id-94", "region94", true, true, false},
    {"region-id-95", "region95", true, false, true},
    // used on M1 Pro/Max/Ultra, mapped to dcp and disp0
    {"region-id-157", "region157", true, true, false},
};

#define MAX_DCPEXT 8

static struct disp_mapping dcpext_reserved_regions_t600x[MAX_DCPEXT][2] = {
    {
        {"region-id-73", "dcpext0_data", true, false, false},
        {"region-id-74", "", true, false, false},
    },
    {
        {"region-id-88", "dcpext1_data", true, false, false},
        {"region-id-89", "region89", true, false, false},
    },
    {
        {"region-id-111", "dcpext2_data", true, false, false},
        {"region-id-112", "region112", true, false, false},
    },
    {
        {"region-id-119", "dcpext3_data", true, false, false},
        {"region-id-120", "region120", true, false, false},
    },
    {
        {"region-id-127", "dcpext4_data", true, false, false},
        {"region-id-128", "region128", true, false, false},
    },
    {
        {"region-id-135", "dcpext5_data", true, false, false},
        {"region-id-136", "region136", true, false, false},
    },
    {
        {"region-id-143", "dcpext6_data", true, false, false},
        {"region-id-144", "region144", true, false, false},
    },
    {
        {"region-id-151", "dcpext7_data", true, false, false},
        {"region-id-152", "region152", true, false, false},
    },
};

static struct disp_mapping disp_reserved_regions_t602x[] = {
    {"region-id-49", "asc-firmware", true, false, false},
    {"region-id-50", "dcp_data", true, false, false},
    {"region-id-57", "region57", true, false, false},
    // The 2 following regions are mapped in dart-dcp sid 0 and dart-disp0 sid 0 and 4
    {"region-id-94", "region94", true, true, false},
    {"region-id-95", "region95", true, false, true},
    // used on M1 Pro/Max/Ultra, mapped to dcp and disp0
    {"region-id-157", "region157", true, true, false},
};

/* Reserve a measured carveout only if the live, locked DART has a complete
 * contiguous translation for it. The ADT supplies physical ownership, not
 * an authoritative IOVA. */
struct dt_t8140_dram {
    u64 base, size;
};

/* These opaque disp0 inputs are described by the public apple,dcp binding.
 * Keep their firmware byte order; they are not FDT integer cells. */
static int dt_t8140_copy_provider_props(const char *dcp_path)
{
    static const struct {
        const char *name;
        u32 size;
    } props[] = {
        {"power-lut-data-x", 4},      {"power-lut-data-y", 4},    {"power-lut-data-xindex", 52},
        {"power-lut-data-yindex", 4}, {"power-lut-data-lut", 52},
    };
    const void *values[ARRAY_SIZE(props)];
    int disp = adt_path_offset(adt, "/arm-io/disp0");
    if (disp < 0)
        return 0; /* Leave absent data to the kernel's qualified fallback. */

    /* Validate all present inputs before modifying the transactional FDT. */
    for (size_t i = 0; i < ARRAY_SIZE(props); i++) {
        u32 size = 0;
        values[i] = adt_getprop(adt, disp, props[i].name, &size);
        if (values[i] && size != props[i].size) {
            printf("FDT: disp0 %s has %u bytes, expected %u\n", props[i].name, size, props[i].size);
            return -FDT_ERR_BADVALUE;
        }
    }
    for (size_t i = 0; i < ARRAY_SIZE(props); i++) {
        if (!values[i])
            continue;
        int node = fdt_path_offset(dt, dcp_path);
        if (node < 0)
            return node;
        char name[64];
        snprintf(name, sizeof(name), "apple,%s", props[i].name);
        int ret = fdt_setprop(dt, node, name, values[i], props[i].size);
        if (ret)
            return ret;
    }
    return 0;
}

static bool dt_t8140_in_physical_dram(const struct dt_t8140_dram *dram, u64 base, u64 size)
{
    return size && base >= dram->base && base <= dram->base + dram->size &&
           size <= dram->base + dram->size - base;
}

static int dt_t8140_reserve_carveout(const char *dcp_path, const char *disp_path,
                                     const char *region_id, const char *name, bool map_disp,
                                     const struct dt_t8140_dram *dram)
{
    int node = adt_path_offset(adt, "/chosen/carveout-memory-map");
    u64 pair[2] = {0};
    int len = node < 0 ? -1 : ADT_GETPROP_ARRAY(adt, node, region_id, pair);
    if (len != sizeof(pair) || !pair[0] || !pair[1] || (pair[0] & (SZ_16K - 1)) ||
        (pair[1] & (SZ_16K - 1)) || pair[0] > UINT64_MAX - pair[1]) {
        printf("FDT: T8140 %s/%s: invalid ADT %s PA 0x%lx size 0x%lx (len %d)\n", dcp_path, name,
               region_id, pair[0], pair[1], len);
        return -1;
    }
    if (!dt_t8140_in_physical_dram(dram, pair[0], pair[1])) {
        printf("FDT: T8140 %s/%s: ADT %s PA 0x%lx size 0x%lx outside physical DRAM"
               " 0x%lx..0x%lx\n",
               dcp_path, name, region_id, pair[0], pair[1], dram->base, dram->base + dram->size);
        return -1;
    }

    struct disp_mapping map = {0};
    struct mem_region region = {pair[0], pair[1]};
    snprintf(map.mem_fdt, sizeof(map.mem_fdt), "%s", name);
    map.map_dcp = true;
    map.map_disp = map_disp;
    return dt_add_reserved_regions(dcp_path, disp_path, NULL, "apple,asc-mem", &map, &region, 1);
}

/* Region 50/73 ends with the nub's shared-data segment. Its physical pages
 * are adjacent, but the live DART puts the final segment at a different IOVA.
 * Export two truthful translations instead of one invented contiguous one. */
static int dt_t8140_reserve_data(const char *dcp_path, const char *nub_path, const char *region_id,
                                 const char *name, const struct dt_t8140_dram *dram)
{
    int node = adt_path_offset(adt, "/chosen/carveout-memory-map");
    u64 pair[2] = {0};
    int pair_len = node < 0 ? -1 : ADT_GETPROP_ARRAY(adt, node, region_id, pair);
    if (pair_len != sizeof(pair)) {
        printf("FDT: T8140 %s/%s: missing ADT %s (len %d)\n", dcp_path, name, region_id, pair_len);
        return -1;
    }
    node = adt_path_offset(adt, nub_path);
    u32 len = 0;
    const struct adt_segment_ranges *seg =
        node < 0 ? NULL : adt_getprop(adt, node, "segment-ranges", &len);
    if (!seg || len < 2 * sizeof(*seg) || len % sizeof(*seg) || len > 32 * sizeof(*seg) ||
        !pair[0] || !pair[1] || (pair[0] & (SZ_16K - 1)) || (pair[1] & (SZ_16K - 1)) ||
        pair[0] > UINT64_MAX - pair[1]) {
        printf("FDT: T8140 %s/%s: invalid ADT %s PA 0x%lx size 0x%lx; %s segment len %u\n",
               dcp_path, name, region_id, pair[0], pair[1], nub_path, len);
        return -1;
    }
    if (!dt_t8140_in_physical_dram(dram, pair[0], pair[1])) {
        printf("FDT: T8140 %s/%s: ADT %s PA 0x%lx size 0x%lx outside physical DRAM"
               " 0x%lx..0x%lx\n",
               dcp_path, name, region_id, pair[0], pair[1], dram->base, dram->base + dram->size);
        return -1;
    }
#ifdef ESP_STAGE2
    const struct adt_segment_ranges *tail = NULL;
    u32 count = len / sizeof(*seg);
    for (u32 i = 0; i < count; i++) {
        if (!seg[i].size || (seg[i].phys & (SZ_16K - 1)) || (seg[i].size & (SZ_16K - 1)) ||
            seg[i].size >= pair[1] || seg[i].phys != pair[0] + pair[1] - seg[i].size)
            continue;
        if (tail) {
            printf("FDT: T8140 %s/%s: %s has multiple tail segments ending ADT %s PA 0x%lx size "
                   "0x%lx\n",
                   dcp_path, name, nub_path, region_id, pair[0], pair[1]);
            return -1;
        }
        tail = &seg[i];
    }
    if (!tail) {
        printf("FDT: T8140 %s/%s: %s has no tail segment ending ADT %s PA 0x%lx size 0x%lx\n",
               dcp_path, name, nub_path, region_id, pair[0], pair[1]);
        return -1;
    }

    struct mem_region regions[2] = {{pair[0], pair[1] - tail->size}, {tail->phys, tail->size}};
#else
    if (!seg[1].size || (seg[1].phys & (SZ_16K - 1)) || (seg[1].size & (SZ_16K - 1)) ||
        seg[1].size >= pair[1] || seg[1].phys != pair[0] + pair[1] - seg[1].size) {
        printf("FDT: T8140 %s/%s: %s tail PA 0x%lx size 0x%x does not end"
               " ADT %s PA 0x%lx size 0x%lx\n",
               dcp_path, name, nub_path, seg[1].phys, seg[1].size, region_id, pair[0], pair[1]);
        return -1;
    }

    struct mem_region regions[2] = {{pair[0], pair[1] - seg[1].size}, {seg[1].phys, seg[1].size}};
#endif
    struct disp_mapping maps[2] = {0};
    snprintf(maps[0].mem_fdt, sizeof(maps[0].mem_fdt), "%s", name);
    snprintf(maps[1].mem_fdt, sizeof(maps[1].mem_fdt), "%s_tail", name);
    maps[0].map_dcp = maps[1].map_dcp = true;
    return dt_add_reserved_regions(dcp_path, NULL, NULL, "apple,asc-mem", maps, regions, 2);
}

/* The DART helpers below read each specifier as <phandle stream>: require that width. */
static bool dt_t8140_one_cell_iommu(int provider)
{
    int len;
    const fdt32_t *cells = fdt_getprop(dt, provider, "#iommu-cells", &len);
    return cells && len == sizeof(*cells) && fdt32_to_cpu(*cells) == 1;
}

/* A display DART is published only with its firmware tables reserved. */
static bool dt_t8140_dart_handed_off(int dart)
{
    int len;
    const fdt32_t *cell =
        dart < 0 ? NULL : fdt_getprop(dt, dart, "apple,firmware-root-handoff", &len);
    return cell && len == sizeof(*cell) && fdt32_to_cpu(*cell) == 1;
}

static bool dt_t8140_node_enabled(int node)
{
    int length;
    const char *status = fdt_getprop(dt, node, "status", &length);
    if (!status)
        return length == -FDT_ERR_NOTFOUND;
    return (length == 5 && !memcmp(status, "okay", 5)) || (length == 3 && !memcmp(status, "ok", 3));
}

static int dt_t8140_audit_iommus(int node)
{
    int len;
    const fdt32_t *refs = fdt_getprop(dt, node, "iommus", &len);
    if (!refs)
        return len == -FDT_ERR_NOTFOUND ? 0 : -1;
    if (len <= 0 || len % (2 * sizeof(*refs)))
        return -1;
    for (int i = 0; i < len / (int)sizeof(*refs); i += 2) {
        int dart = fdt_node_offset_by_phandle(dt, fdt32_to_cpu(refs[i]));
        if (dart < 0 || !dt_t8140_one_cell_iommu(dart) || !dt_t8140_node_enabled(dart) ||
            !dt_t8140_dart_handed_off(dart))
            return -1;
    }
    return 0;
}

/* Linux drops every translation of a consumer whose IOMMU list names a
 * disabled DART. Before publication, each enabled display consumer and its
 * PIODMA child may reference only enabled DARTs with reserved tables. */
static int dt_t8140_audit_display_iommus(void)
{
    static const char *const compatibles[] = {
        "apple,t8140-dcp",
        "apple,t8140-dcpext",
        "apple,display-subsystem",
    };
    for (size_t i = 0; i < ARRAY_SIZE(compatibles); i++) {
        int node = -1;
        while ((node = fdt_node_offset_by_compatible(dt, node, compatibles[i])) >= 0) {
            if (!dt_t8140_node_enabled(node))
                continue;
            if (dt_t8140_audit_iommus(node)) {
                printf("FDT: T8140 %s references an unpublished DART\n",
                       fdt_get_name(dt, node, NULL));
                return -1;
            }
            int piodma = fdt_subnode_offset(dt, node, "piodma");
            if (piodma < 0 && piodma != -FDT_ERR_NOTFOUND)
                return -1;
            if (piodma >= 0 && dt_t8140_audit_iommus(piodma)) {
                printf("FDT: T8140 %s/piodma references an unpublished DART\n",
                       fdt_get_name(dt, node, NULL));
                return -1;
            }
        }
        if (node != -FDT_ERR_NOTFOUND)
            return -1;
    }
    return 0;
}

static int dt_t8140_enable_consumer(const char *path)
{
    int node = fdt_path_offset(dt, path);
    if (node < 0) {
        printf("FDT: T8140 %s: consumer node missing (%d)\n", path, node);
        return -1;
    }
    int dart = dt_get_iommu_node(node, 0);
    if (dart < 0) {
        printf("FDT: T8140 %s: IOMMU node missing (%d)\n", path, dart);
        return -1;
    }
    if (!dt_t8140_dart_handed_off(dart)) {
        printf("FDT: T8140 %s: IOMMU has no reserved firmware tables\n", path);
        return -1;
    }
    int ret = fdt_setprop_string(dt, dart, "status", "okay");
    if (ret < 0) {
        printf("FDT: T8140 %s: cannot enable IOMMU (%d)\n", path, ret);
        return -1;
    }
    node = fdt_path_offset(dt, path);
    ret = node < 0 ? node : fdt_setprop_string(dt, node, "status", "okay");
    if (ret < 0)
        printf("FDT: T8140 %s: cannot enable consumer (%d)\n", path, ret);
    return ret;
}

static bool dt_t8140_validate_dcp_asc(const char *path, const char *name,
                                      enum asc_inherited_state state)
{
    asc_dev_t *asc = asc_init(path);
    if (!asc) {
        printf("FDT: T8140 %s: ASC unavailable at %s\n", name, path);
        return false;
    }
    bool ready = asc_validate_inherited_dcp(asc, name, state);
    asc_free(asc);
    return ready;
}

static bool dt_t8140_table_reservations_fit(void)
{
    u64 start = cur_boot_args.phys_base;
    if (start > UINT64_MAX - cur_boot_args.mem_size)
        return false;
    u64 end = start + cur_boot_args.mem_size;
    int parent = fdt_path_offset(dt, "/reserved-memory"), node;
    unsigned int regions = 1;
    fdt_for_each_subnode(node, dt, parent)
    {
        const char *status = fdt_getprop(dt, node, "status", NULL);
        if ((status && !strcmp(status, "disabled")) || fdt_getprop(dt, node, "no-map", NULL))
            continue;
        int len;
        const fdt64_t *reg = fdt_getprop(dt, node, "reg", &len);
        if (!reg)
            continue;
        if (len < 2 * (int)sizeof(*reg))
            return false;
        u64 base = fdt64_ld(&reg[0]), size = fdt64_ld(&reg[1]);
        if (base > UINT64_MAX - size)
            return false;
        if (base >= start && base + size <= end)
            continue;
        if ((base < start && base + size > start) || (base < end && base + size > end) ||
            (base | size) & (SZ_16K - 1) || ++regions > MAX_MEM_REGIONS)
            return false;
    }
    return true;
}

/* The display subsystem lists the internal and external scanout DARTs
 * together. A DART referenced by the external controller or its PIODMA child
 * belongs to the external display; every other display DART is internal.
 * Each half reserves and publishes only the DARTs it owns, so the internal
 * handoff never depends on external translations. */
struct dt_t8140_external_darts {
    u32 phandles[16];
    size_t count;
};

static int dt_t8140_collect_external_darts(struct dt_t8140_external_darts *ext)
{
    ext->count = 0;
    int controller = fdt_node_offset_by_compatible(dt, -1, "apple,t8140-dcpext");
    if (controller < 0)
        return controller == -FDT_ERR_NOTFOUND ? 0 : -1;
    int piodma = fdt_subnode_offset(dt, controller, "piodma");
    if (piodma < 0 && piodma != -FDT_ERR_NOTFOUND)
        return -1;
    const int nodes[] = {controller, piodma};
    for (size_t n = 0; n < ARRAY_SIZE(nodes); n++) {
        if (nodes[n] < 0)
            continue;
        int len;
        const fdt32_t *refs = fdt_getprop(dt, nodes[n], "iommus", &len);
        if (!refs) {
            if (len != -FDT_ERR_NOTFOUND)
                return -1;
            continue;
        }
        if (len <= 0 || len % (2 * sizeof(*refs)))
            return -1;
        for (int i = 0; i < len / (int)sizeof(*refs); i += 2) {
            u32 phandle = fdt32_to_cpu(refs[i]);
            int provider = fdt_node_offset_by_phandle(dt, phandle);
            if (provider < 0 || !dt_t8140_one_cell_iommu(provider))
                return -1;
            size_t j = 0;
            while (j < ext->count && ext->phandles[j] != phandle)
                j++;
            if (j < ext->count)
                continue;
            if (ext->count == ARRAY_SIZE(ext->phandles))
                return -1;
            ext->phandles[ext->count++] = phandle;
        }
    }
    return 0;
}

static bool dt_t8140_external_dart(const struct dt_t8140_external_darts *ext, u32 phandle)
{
    for (size_t i = 0; i < ext->count; i++)
        if (ext->phandles[i] == phandle)
            return true;
    return false;
}

static int dt_t8140_reserve_tables(const char *alias, const struct dt_t8140_dram *dram,
                                   const struct dt_t8140_external_darts *ext, bool external)
{
    int node = fdt_path_offset(dt, alias), len;
    const fdt32_t *prop = node < 0 ? NULL : fdt_getprop(dt, node, "iommus", &len);
    if (!prop || len <= 0 || len % (2 * sizeof(*prop)) || len > (int)(16 * sizeof(*prop)))
        return -1;
    fdt32_t iommus[16];
    memcpy(iommus, prop, len);
    u64 *pages = malloc(2049 * sizeof(*pages));
    if (!pages)
        return -1;
    int ret = -1;
    for (int i = 0; i < len / (int)sizeof(*prop); i += 2) {
        ret = -1;
        int provider = fdt_node_offset_by_phandle(dt, fdt32_to_cpu(iommus[i]));
        if (provider < 0 || !dt_t8140_one_cell_iommu(provider) ||
            fdt32_to_cpu(iommus[i + 1]) >= 256)
            goto out;
        if (dt_t8140_external_dart(ext, fdt32_to_cpu(iommus[i])) != external)
            continue;
        dart_dev_t *dart =
            dart_init_fdt_locked(dt, fdt32_to_cpu(iommus[i]), fdt32_to_cpu(iommus[i + 1]));
        size_t count;
        if (!dart)
            goto out;
        ret = dart_collect_locked_tables(dart, dram->base, dram->size, pages, 2049, &count);
        dart_shutdown(dart);
        if (ret)
            goto out;
        for (size_t j = 1; j < count; j++) {
            u64 page = pages[j];
            size_t k = j;
            while (k && pages[k - 1] > page) {
                pages[k] = pages[k - 1];
                k--;
            }
            pages[k] = page;
        }
        for (size_t j = 0; j < count;) {
            u64 base = pages[j], size = SZ_16K;
            while (++j < count && pages[j] == base + size)
                size += SZ_16K;
            char name[64];
            snprintf(name, sizeof(name), "dart-tables@%lx", base);
            int parent = fdt_path_offset(dt, "/reserved-memory");
            int existing = parent < 0 ? parent : fdt_subnode_offset(dt, parent, name);
            int reg_len;
            const fdt64_t *reg = existing < 0 ? NULL : fdt_getprop(dt, existing, "reg", &reg_len);
            if (reg) {
                if (reg_len != 2 * sizeof(*reg) || fdt64_ld(&reg[0]) != base ||
                    fdt64_ld(&reg[1]) > dram->size ||
                    !dt_t8140_in_physical_dram(dram, base, fdt64_ld(&reg[1]))) {
                    ret = -1;
                    goto out;
                }
                if (fdt64_ld(&reg[1]) > size)
                    size = fdt64_ld(&reg[1]);
            }
            int region =
                dt_get_or_add_reserved_mem(name, "apple,firmware-dart-tables", false, base, size);
            if (region < 0 || fdt_getprop(dt, region, "no-map", NULL)) {
                ret = -1;
                goto out;
            }
        }
        if (!dt_t8140_table_reservations_fit()) {
            ret = -1;
            goto out;
        }
        int target = fdt_node_offset_by_phandle(dt, fdt32_to_cpu(iommus[i]));
        if (target < 0 || fdt_setprop_u32(dt, target, "apple,firmware-root-handoff", 1)) {
            ret = -1;
            goto out;
        }
    }
    ret = 0;
out:
    free(pages);
    return ret;
}

static int dt_t8140_reserve_piodma_tables(const char *alias, bool required,
                                          const struct dt_t8140_dram *dram,
                                          const struct dt_t8140_external_darts *ext, bool external)
{
    int parent = fdt_path_offset(dt, alias);
    int child = parent < 0 ? parent : fdt_subnode_offset(dt, parent, "piodma");
    if (child == -FDT_ERR_NOTFOUND && !required)
        return 0;
    char path[128];
    if (child < 0 || fdt_get_path(dt, child, path, sizeof(path)))
        return -1;
    return dt_t8140_reserve_tables(path, dram, ext, external);
}

/* Reserve the external streams of every scanout master. */
static int dt_t8140_reserve_master_tables(const struct dt_t8140_dram *dram,
                                          const struct dt_t8140_external_darts *ext)
{
    char paths[8][128];
    size_t count = 0;
    int node = -1;
    while ((node = fdt_node_offset_by_compatible(dt, node, "apple,display-subsystem")) >= 0) {
        int len;
        if (!fdt_getprop(dt, node, "iommus", &len)) {
            if (len != -FDT_ERR_NOTFOUND)
                return -1;
            continue;
        }
        if (count == ARRAY_SIZE(paths) || fdt_get_path(dt, node, paths[count], sizeof(paths[0])))
            return -1;
        count++;
    }
    if (node != -FDT_ERR_NOTFOUND)
        return -1;
    for (size_t i = 0; i < count; i++)
        if (dt_t8140_reserve_tables(paths[i], dram, ext, true))
            return -1;
    return 0;
}

static int dt_t8140_disable_refs(int node, const char *prop, const char *cells_prop)
{
    int len;
    const fdt32_t *refs = fdt_getprop(dt, node, prop, &len);
    if (!refs)
        return len == -FDT_ERR_NOTFOUND ? 0 : -1;
    if (len < 0 || len % (int)sizeof(*refs) || len > 64 * (int)sizeof(*refs))
        return -1;

    u32 phandles[64];
    size_t count = 0;
    for (int i = 0; i < len / (int)sizeof(*refs);) {
        u32 phandle = fdt32_to_cpu(refs[i]);
        int target = fdt_node_offset_by_phandle(dt, phandle);
        int cells_len;
        const fdt32_t *args = target < 0 ? NULL : fdt_getprop(dt, target, cells_prop, &cells_len);
        if (!args || cells_len != (int)sizeof(*args))
            return -1;
        u32 arg_count = fdt32_to_cpu(*args);
        if (arg_count > 16 || arg_count >= (u32)(len / (int)sizeof(*refs) - i))
            return -1;
        phandles[count++] = phandle;
        i += arg_count + 1;
    }
    for (size_t i = 0; i < count; i++) {
        int target = fdt_node_offset_by_phandle(dt, phandles[i]);
        if (target < 0)
            return -1;
        if (!strcmp(cells_prop, "#iommu-cells")) {
            int ret = fdt_delprop(dt, target, "apple,firmware-root-handoff");
            if (ret && ret != -FDT_ERR_NOTFOUND)
                return -1;
            target = fdt_node_offset_by_phandle(dt, phandles[i]);
        }
        if (target < 0 || fdt_setprop_string(dt, target, "status", "disabled"))
            return -1;
    }
    return 0;
}

/* Validate optional aliases before libfdt follows their property as a C string. */
static int dt_t8140_alias_offset(const char *alias)
{
    int aliases = fdt_path_offset(dt, "/aliases");
    if (aliases < 0)
        return aliases;
    int length;
    const char *path = fdt_getprop(dt, aliases, alias, &length);
    if (!path)
        return length;
    /* Relative aliases can recurse, and malformed strings can overrun the property. */
    if (length < 2 || path[0] != '/' || memchr(path, '\0', length) != path + length - 1)
        return -FDT_ERR_BADVALUE;
    int node = fdt_path_offset(dt, path);
    return node == -FDT_ERR_NOTFOUND ? -FDT_ERR_BADVALUE : node;
}

/* A PD controller linked to a Type-C route on a disabled DCP would wait for a
 * mode switch that never registers. */
static int dt_t8140_disable_typec_routes(const char *dcp_path)
{
    char names[4][32];
    size_t count = 0;
    int route;

    int node = fdt_path_offset(dt, dcp_path);
    if (node < 0)
        return -1;
    int routes = fdt_subnode_offset(dt, node, "typec-routes");
    if (routes < 0)
        return routes == -FDT_ERR_NOTFOUND ? 0 : -1;
    fdt_for_each_subnode(route, dt, routes)
    {
        int length;
        const char *name = fdt_get_name(dt, route, &length);
        if (!name || length < 0 || (size_t)length >= sizeof(names[0]) || count == ARRAY_SIZE(names))
            return -1;
        memcpy(names[count++], name, length + 1);
    }
    if (route != -FDT_ERR_NOTFOUND)
        return -1;
    for (size_t i = 0; i < count; i++) {
        char path[160];
        int length = snprintf(path, sizeof(path), "%s/typec-routes/%s", dcp_path, names[i]);
        if (length < 0 || (size_t)length >= sizeof(path))
            return -1;
        node = fdt_path_offset(dt, path);
        if (node < 0 || fdt_setprop_string(dt, node, "status", "disabled") < 0)
            return -1;
    }
    return 0;
}

/*
 * Follow the bounded, zero-cell power-domain chain described by the DT.
 *
 * The chain ends at the first ancestor (after the controller's own state)
 * that is marked apple,always-on: such a state is shared SoC fabric that
 * Linux never switches, so it is neither published nor withdrawn with the
 * display, and its own parents (which may be several) are not walked.
 */
static int dt_t8140_power_paths(int node, char (*paths)[128], size_t capacity)
{
    if (!capacity || capacity > 3)
        return -1;
    int count = 0;
    while (node >= 0) {
        int length;
        const fdt32_t *ref = fdt_getprop(dt, node, "power-domains", &length);
        if (!ref)
            return length == -FDT_ERR_NOTFOUND ? count : -1;
        if (length != sizeof(*ref))
            return -1;
        int next = fdt_node_offset_by_phandle(dt, fdt32_to_cpu(*ref));
        if (next < 0)
            return -1;
        if (count && fdt_getprop(dt, next, "apple,always-on", NULL))
            return count;
        if ((size_t)count == capacity)
            return -1;
        node = next;
        if (fdt_get_path(dt, node, paths[count], sizeof(paths[0])))
            return -1;
        for (int i = 0; i < count; i++)
            if (!strcmp(paths[i], paths[count]))
                return -1;
        const fdt32_t *cells = fdt_getprop(dt, node, "#power-domain-cells", &length);
        if (!cells || length != sizeof(*cells) || fdt32_to_cpu(*cells))
            return -1;
        count++;
    }
    return -1;
}

/* Publish the external controller only when its complete dependency group can
 * be enabled. Node offsets must be refreshed after each FDT mutation. */
static int dt_t8140_enable_external(const char *path)
{
    int node = fdt_path_offset(dt, path);
    if (node < 0)
        return -1;
    int piodma = fdt_subnode_offset(dt, node, "piodma");
    int dcp_dart = dt_get_iommu_node(node, 0);
    int display_dart = piodma < 0 ? piodma : dt_get_iommu_node(piodma, 0);
    int length = 0;
    const fdt32_t *mailbox = fdt_getprop(dt, node, "mboxes", &length);
    if (piodma < 0 || dcp_dart < 0 || display_dart < 0 || !mailbox || length != sizeof(*mailbox))
        return -1;
    int mbox = fdt_node_offset_by_phandle(dt, fdt32_to_cpu(*mailbox));
    if (mbox < 0)
        return -1;
    /* Both external DARTs keep firmware translations Linux adopts. */
    if (!dt_t8140_dart_handed_off(dcp_dart) || !dt_t8140_dart_handed_off(display_dart))
        return -1;

    int nodes[] = {dcp_dart, display_dart, mbox, piodma, node};
    char paths[8][128];
    int power_count = dt_t8140_power_paths(node, &paths[ARRAY_SIZE(nodes)],
                                           ARRAY_SIZE(paths) - ARRAY_SIZE(nodes));
    if (power_count <= 0)
        return -1;
    size_t count = ARRAY_SIZE(nodes) + power_count;
    for (size_t i = 0; i < ARRAY_SIZE(nodes); i++)
        if (fdt_get_path(dt, nodes[i], paths[i], sizeof(paths[i])))
            return -1;

    void *saved = malloc(dt_bufsize);
    if (!saved)
        return -1;
    memcpy(saved, dt, dt_bufsize);
    int ret = 0;
    for (size_t i = 0; i < count; i++) {
        node = fdt_path_offset(dt, paths[i]);
        ret = node < 0 ? node : fdt_setprop_string(dt, node, "status", "okay");
        if (ret)
            break;
    }
    if (ret)
        memcpy(dt, saved, dt_bufsize);
    free(saved);
    return ret;
}

/* A specifier occupies its provider phandle and the provider's complete argument list. */
static int dt_t8140_iommu_width(const fdt32_t *cells, int remaining)
{
    if (remaining <= 0)
        return -1;
    int provider = fdt_node_offset_by_phandle(dt, fdt32_to_cpu(cells[0]));
    int length;
    const fdt32_t *args = provider < 0 ? NULL : fdt_getprop(dt, provider, "#iommu-cells", &length);
    if (!args || length != sizeof(*args))
        return -1;
    u32 count = fdt32_to_cpu(*args);
    if (count > 16 || count >= (u32)remaining)
        return -1;
    return count + 1;
}

/* Withdraw only the external scanout DART from component masters. Parse every
 * specifier before editing and retain paths rather than offsets across writes. */
static int dt_t8140_withdraw_external_scanout(int external)
{
    enum { MAX_CELLS = 64, MAX_MASTERS = 8 };
    struct {
        char path[256];
        fdt32_t cells[MAX_CELLS];
        int count;
    } edits[MAX_MASTERS];
    u32 external_darts[MAX_CELLS];
    int n_darts = 0, n_edits = 0, length;
    int piodma = fdt_subnode_offset(dt, external, "piodma");
    if (piodma == -FDT_ERR_NOTFOUND)
        return 0;
    if (piodma < 0)
        return -1;
    const fdt32_t *refs = fdt_getprop(dt, piodma, "iommus", &length);
    if (!refs)
        return length == -FDT_ERR_NOTFOUND ? 0 : -1;
    if (length < 0 || length % sizeof(*refs) || length > (int)sizeof(external_darts))
        return -1;
    int count = length / sizeof(*refs);
    for (int i = 0; i < count;) {
        int width = dt_t8140_iommu_width(&refs[i], count - i);
        if (width < 0)
            return -1;
        external_darts[n_darts++] = fdt32_to_cpu(refs[i]);
        i += width;
    }
    if (!n_darts)
        return 0;

    int master = -1;
    while ((master = fdt_node_offset_by_compatible(dt, master, "apple,display-subsystem")) >= 0) {
        refs = fdt_getprop(dt, master, "iommus", &length);
        if (!refs) {
            if (length == -FDT_ERR_NOTFOUND)
                continue;
            return -1;
        }
        if (length < 0 || length % sizeof(*refs) || length > MAX_CELLS * (int)sizeof(*refs))
            return -1;
        fdt32_t retained[MAX_CELLS];
        int kept = 0;
        count = length / sizeof(*refs);
        for (int i = 0; i < count;) {
            int width = dt_t8140_iommu_width(&refs[i], count - i);
            if (width < 0)
                return -1;
            bool remove = false;
            for (int j = 0; j < n_darts; j++)
                if (fdt32_to_cpu(refs[i]) == external_darts[j])
                    remove = true;
            if (!remove) {
                memcpy(&retained[kept], &refs[i], width * sizeof(*refs));
                kept += width;
            }
            i += width;
        }
        if (kept == count)
            continue;
        if (n_edits == MAX_MASTERS ||
            fdt_get_path(dt, master, edits[n_edits].path, sizeof(edits[0].path)))
            return -1;
        memcpy(edits[n_edits].cells, retained, kept * sizeof(*refs));
        edits[n_edits++].count = kept;
    }
    if (master != -FDT_ERR_NOTFOUND)
        return -1;
    if (!n_edits)
        return 0;

    void *saved = malloc(dt_bufsize);
    if (!saved)
        return -1;
    memcpy(saved, dt, dt_bufsize);
    int ret = 0;
    for (int i = 0; i < n_edits; i++) {
        master = fdt_path_offset(dt, edits[i].path);
        ret = master < 0 ? master
                         : fdt_setprop(dt, master, "iommus", edits[i].cells,
                                       edits[i].count * sizeof(fdt32_t));
        if (ret)
            break;
    }
    if (ret)
        memcpy(dt, saved, dt_bufsize);
    free(saved);
    return ret;
}

/* Refusal aliases must identify the role established by the public DT graph.
 * Keep offsets only during this read-only preflight; edits reacquire paths. */
struct dt_t8140_refusal_group {
    int controller, piodma;
    int providers[4][64]; /* controller DART, scanout DART, mailbox, power */
    int count[4];
};

static int dt_t8140_ref_nodes(int node, const char *prop, const char *cells_prop, int *nodes)
{
    int length;
    const fdt32_t *refs = fdt_getprop(dt, node, prop, &length);
    if (!refs)
        return length == -FDT_ERR_NOTFOUND ? 0 : -1;
    if (length < 0 || length % sizeof(*refs) || length > 64 * (int)sizeof(*refs))
        return -1;
    int count = 0, cells = length / sizeof(*refs);
    for (int i = 0; i < cells;) {
        int provider = fdt_node_offset_by_phandle(dt, fdt32_to_cpu(refs[i]));
        int size;
        const fdt32_t *args = provider < 0 ? NULL : fdt_getprop(dt, provider, cells_prop, &size);
        if (!args || size != sizeof(*args))
            return -1;
        u32 width = fdt32_to_cpu(*args);
        if (width > 16 || width >= (u32)(cells - i))
            return -1;
        nodes[count++] = provider;
        i += width + 1;
    }
    return count;
}

static bool dt_t8140_group_has(const struct dt_t8140_refusal_group *group, int role, int node)
{
    for (int i = 0; i < group->count[role]; i++)
        if (group->providers[role][i] == node)
            return true;
    return false;
}

/* An alias must not select a different controller with a valid absolute path. */
static int dt_t8140_unique_controller(const char *compatible)
{
    int node = fdt_node_offset_by_compatible(dt, -1, compatible);
    if (node < 0)
        return node;
    if (fdt_node_offset_by_compatible(dt, node, compatible) != -FDT_ERR_NOTFOUND)
        return -FDT_ERR_BADVALUE;
    return node;
}

static int dt_t8140_refusal_group(const char *compatible, struct dt_t8140_refusal_group *group)
{
    memset(group, 0, sizeof(*group));
    group->controller = dt_t8140_unique_controller(compatible);
    group->piodma = -FDT_ERR_NOTFOUND;
    if (group->controller < 0)
        return group->controller == -FDT_ERR_NOTFOUND ? 0 : -1;
    group->piodma = fdt_subnode_offset(dt, group->controller, "piodma");
    if (group->piodma < 0 && group->piodma != -FDT_ERR_NOTFOUND)
        return -1;
    group->count[0] =
        dt_t8140_ref_nodes(group->controller, "iommus", "#iommu-cells", group->providers[0]);
    group->count[1] = group->piodma < 0 ? 0
                                        : dt_t8140_ref_nodes(group->piodma, "iommus",
                                                             "#iommu-cells", group->providers[1]);
    group->count[2] =
        dt_t8140_ref_nodes(group->controller, "mboxes", "#mbox-cells", group->providers[2]);
    char paths[3][128];
    group->count[3] = dt_t8140_power_paths(group->controller, paths, ARRAY_SIZE(paths));
    for (int role = 0; role < 4; role++) {
        if (group->count[role] < 0)
            return -1;
        for (int i = 0; i < group->count[role]; i++) {
            int node = role == 3 ? fdt_path_offset(dt, paths[i]) : group->providers[role][i];
            if (node < 0)
                return -1;
            group->providers[role][i] = node;
            const char *type = role < 2    ? "apple,t8140-dart"
                               : role == 2 ? "apple,t8140-asc-mailbox"
                                           : "apple,t8140-pmgr-pwrstate";
#ifdef ESP_STAGE2
            /* The internal DCP can also use a second, zero-cell RTBuddy
             * proxy. Keep it in the group for shared-consumer checks. */
            if (role == 2 && i == 1 && group->count[role] == 2 &&
                !strcmp(compatible, "apple,t8140-dcp") &&
                !fdt_node_check_compatible(dt, node, "apple,t8140-secure-rtbuddy-proxy")) {
                int len;
                const char *names = fdt_getprop(dt, group->controller, "mbox-names", &len);
                static const char expected[] = "mbox\0secure";
                if (!names || len != sizeof(expected) || memcmp(names, expected, sizeof(expected)))
                    return -1;
                if (!fdt_getprop(dt, group->controller, "mboxes", &len) ||
                    len != 2 * sizeof(fdt32_t))
                    return -1;
                continue;
            }
#endif
            if (fdt_node_check_compatible(dt, node, type))
                return -1;
        }
    }
    return 0;
}

/* A component master is owned only through its complete scanout tuples. */
static int dt_t8140_refusal_master(int node, const struct dt_t8140_refusal_group *internal,
                                   const struct dt_t8140_refusal_group *external,
                                   bool external_only)
{
    if (fdt_node_check_compatible(dt, node, "apple,display-subsystem"))
        return 0;
    int refs[64];
    int count = dt_t8140_ref_nodes(node, "iommus", "#iommu-cells", refs);
    if (count < 0)
        return -1;
    bool ours = false, other = false;
    for (int i = 0; i < count; i++) {
        bool owned = dt_t8140_group_has(external, 1, refs[i]) ||
                     (!external_only && dt_t8140_group_has(internal, 1, refs[i]));
        ours |= owned;
        other |= !owned;
    }
    return ours && other ? -1 : ours;
}

/* Phandles and saved paths must identify one node before establishing ownership. */
static int dt_t8140_refusal_identity(void)
{
    int node = -1, depth = 0;
    while ((node = fdt_next_node(dt, node, &depth)) >= 0 && depth >= 0) {
        int name_length;
        const char *name = fdt_get_name(dt, node, &name_length);
        if (!name || name_length < 0)
            return -1;
        int parent = fdt_parent_offset(dt, node);
        if (parent >= 0) {
            int sibling = fdt_first_subnode(dt, parent);
            for (; sibling >= 0 && sibling != node; sibling = fdt_next_subnode(dt, sibling)) {
                int length;
                const char *other = fdt_get_name(dt, sibling, &length);
                if (!other || length < 0 || (length == name_length && !memcmp(name, other, length)))
                    return -1;
            }
            if (sibling != node)
                return -1;
        } else if (parent != -FDT_ERR_NOTFOUND || node != 0) {
            return -1;
        }
        u32 phandle = 0;
        static const char *const props[] = {"phandle", "linux,phandle"};
        for (size_t i = 0; i < ARRAY_SIZE(props); i++) {
            int length;
            const fdt32_t *value = fdt_getprop(dt, node, props[i], &length);
            if (!value) {
                if (length != -FDT_ERR_NOTFOUND)
                    return -1;
                continue;
            }
            if (length != sizeof(*value))
                return -1;
            u32 current = fdt32_to_cpu(*value);
            if (!current || current == UINT32_MAX || (phandle && current != phandle))
                return -1;
            phandle = current;
        }
        if (phandle && fdt_node_offset_by_phandle(dt, phandle) != node)
            return -1;
    }
    return node == -FDT_ERR_NOTFOUND || (node >= 0 && depth < 0) ? 0 : -1;
}

static int dt_t8140_refusal_preflight(bool whole, struct dt_t8140_refusal_group *internal,
                                      struct dt_t8140_refusal_group *external)
{
    if (dt_t8140_refusal_identity() || dt_t8140_refusal_group("apple,t8140-dcp", internal) ||
        dt_t8140_refusal_group("apple,t8140-dcpext", external))
        return -1;
    if (internal->controller >= 0 && internal->controller == external->controller)
        return -1;
    static const char *const aliases[] = {
        "dcpext", "dispext0", "dcpext_dart", "dispext0_dart", "dcpext_mbox",
        "dcp",    "disp0",    "dcp_dart",    "disp0_dart",    "dcp_mbox",
    };
    for (size_t i = 0; i < (whole ? ARRAY_SIZE(aliases) : 5); i++) {
        int node = dt_t8140_alias_offset(aliases[i]);
        if (node == -FDT_ERR_NOTFOUND)
            continue;
        if (node < 0)
            return -1;
        const struct dt_t8140_refusal_group *group = i < 5 ? external : internal;
        size_t role = i % 5;
        bool owned = role == 0   ? node == group->controller
                     : role == 1 ? dt_t8140_refusal_master(node, internal, external, i < 5) == 1
                                 : dt_t8140_group_has(group, role - 2, node);
#ifdef ESP_STAGE2
        /* A mailbox alias still identifies the ASC, never the optional proxy. */
        if (role == 4 && fdt_node_check_compatible(dt, node, "apple,t8140-asc-mailbox"))
            return -1;
#endif
        if (!owned)
            return -1;
    }
    /* Suppliers cannot be withdrawn while another consumer still owns them.
     * Scan complete specifiers so argument cells cannot impersonate phandles. */
    static const char *const props[] = {"iommus", "mboxes", "power-domains"};
    static const char *const widths[] = {"#iommu-cells", "#mbox-cells", "#power-domain-cells"};
    int node = -1, depth = 0;
    while ((node = fdt_next_node(dt, node, &depth)) >= 0 && depth >= 0) {
        for (size_t p = 0; p < ARRAY_SIZE(props); p++) {
            int refs[64];
            int count = dt_t8140_ref_nodes(node, props[p], widths[p], refs);
            if (count < 0)
                return -1;
            for (int i = 0; i < count; i++) {
                bool ext = dt_t8140_group_has(external, p == 0 ? 0 : p + 1, refs[i]) ||
                           (p == 0 && dt_t8140_group_has(external, 1, refs[i]));
                bool in = whole && p < 2 &&
                          (dt_t8140_group_has(internal, p == 0 ? 0 : 2, refs[i]) ||
                           (p == 0 && dt_t8140_group_has(internal, 1, refs[i])));
                if (!ext && !in)
                    continue;
                const struct dt_t8140_refusal_group *group = ext ? external : internal;
                bool owned = node == group->controller || node == group->piodma;
                if (p == 2)
                    owned |=
                        dt_t8140_group_has(group, 2, node) || dt_t8140_group_has(group, 3, node);
                if (p == 0 && dt_t8140_group_has(group, 1, refs[i]))
                    owned |= !fdt_node_check_compatible(dt, node, "apple,display-subsystem");
                if (!owned)
                    return -1;
            }
        }
    }
    return node == -FDT_ERR_NOTFOUND || (node >= 0 && depth < 0) ? 0 : -1;
}

/* Leave the external DCP to its firmware: disable it, its DART, mailbox and routes. */
static int dt_t8140_disable_dcpext(void)
{
    struct dt_t8140_refusal_group internal, external_group;
    if (dt_t8140_refusal_preflight(false, &internal, &external_group))
        return -1;
    int external = fdt_node_offset_by_compatible(dt, -1, "apple,t8140-dcpext");
    if (external < 0 && external != -FDT_ERR_NOTFOUND)
        return -1;
    if (external >= 0 && dt_t8140_withdraw_external_scanout(external))
        return -1;

    static const char *const aliases[] = {
        "dcpext", "dispext0", "dcpext_dart", "dispext0_dart", "dcpext_mbox",
    };
    for (size_t i = 0; i < ARRAY_SIZE(aliases); i++) {
        int node = dt_t8140_alias_offset(aliases[i]);
        if (node < 0 && node != -FDT_ERR_NOTFOUND)
            return -1;
        if (node >= 0 && fdt_setprop_string(dt, node, "status", "disabled") < 0)
            return -1;
    }

    int node = fdt_node_offset_by_compatible(dt, -1, "apple,t8140-dcpext");
    if (node < 0)
        return node == -FDT_ERR_NOTFOUND ? 0 : -1;
    char path[128];
    char power_paths[3][128];
    int power_count = dt_t8140_power_paths(node, power_paths, ARRAY_SIZE(power_paths));
    if (fdt_get_path(dt, node, path, sizeof(path)))
        return -1;
    if (power_count < 0)
        return -1;
    for (int i = 0; i < power_count; i++) {
        int power = fdt_path_offset(dt, power_paths[i]);
        if (power < 0 || fdt_setprop_string(dt, power, "status", "disabled"))
            return -1;
    }
    node = fdt_path_offset(dt, path);
    if (node < 0)
        return -1;
    /* PIODMA has its own scanout DART. External resource aliases are optional. */
    int piodma = fdt_subnode_offset(dt, node, "piodma");
    if (piodma >= 0) {
        if (dt_t8140_disable_refs(piodma, "iommus", "#iommu-cells"))
            return -1;
    } else if (piodma != -FDT_ERR_NOTFOUND) {
        return -1;
    }
    node = fdt_path_offset(dt, path);
    if (node < 0 || dt_t8140_disable_refs(node, "iommus", "#iommu-cells"))
        return -1;
    node = fdt_path_offset(dt, path);
    if (node < 0 || dt_t8140_disable_refs(node, "mboxes", "#mbox-cells"))
        return -1;
    node = fdt_path_offset(dt, path);
    if (node < 0 || fdt_setprop_string(dt, node, "status", "disabled") < 0)
        return -1;
    return dt_t8140_disable_typec_routes(path);
}

/* A refused handoff must not let Linux bind an unclaimed live controller. */
static int dt_t8140_refuse_display(void)
{
    struct dt_t8140_refusal_group internal, external;
    if (dt_t8140_refusal_preflight(true, &internal, &external))
        return -1;
    static const char *const compatibles[] = {
        "apple,t8140-dcp",
        "apple,t8140-dcpext",
        "apple,display-subsystem",
    };
    static const char *const consumers[] = {
        "dcp",        "disp0",       "dcpext",        "dispext0", "dcp_dart",
        "disp0_dart", "dcpext_dart", "dispext0_dart", "dcp_mbox", "dcpext_mbox",
    };
    char paths[16][128];
    size_t count = 0;

    int chosen = fdt_path_offset(dt, "/chosen");
    if (chosen < 0)
        return -1;
    for (size_t i = 0; i < ARRAY_SIZE(compatibles); i++) {
        int node = -1;
        while ((node = fdt_node_offset_by_compatible(dt, node, compatibles[i])) >= 0) {
            if (i == 2) {
                int owned = dt_t8140_refusal_master(node, &internal, &external, false);
                if (owned < 0)
                    return -1;
                if (!owned)
                    continue;
            }
            if (count == ARRAY_SIZE(paths) ||
                fdt_get_path(dt, node, paths[count], sizeof(paths[count])))
                return -1;
            count++;
        }
        if (node != -FDT_ERR_NOTFOUND)
            return -1;
    }
    /* Ownership and the complete owned path set were checked before edits. */
    int ret = fdt_delprop(dt, chosen, "apple,firmware-root-handoff");
    if (ret && ret != -FDT_ERR_NOTFOUND)
        return -1;
    ret = fdt_delprop(dt, chosen, "apple,dcp-rtkit-live");
    if (ret && ret != -FDT_ERR_NOTFOUND)
        return -1;
    ret = fdt_delprop(dt, chosen, "apple,dcp-rtkit-quiesced");
    if (ret && ret != -FDT_ERR_NOTFOUND)
        return -1;
    chosen = fdt_path_offset(dt, "/chosen");
    if (chosen < 0 || fdt_setprop_string(dt, chosen, "apple,dcp-handoff-reason", "withdrawn"))
        return -1;
    if (dt_t8140_disable_dcpext())
        return -1;
    for (size_t i = 0; i < count; i++) {
        int node = fdt_path_offset(dt, paths[i]);
        if (node < 0)
            return -1;
        /* A master is selected only through direct scanout references. Its
         * other references do not establish ownership of those suppliers. */
        bool controller = !fdt_node_check_compatible(dt, node, "apple,t8140-dcp") ||
                          !fdt_node_check_compatible(dt, node, "apple,t8140-dcpext");
        int piodma = controller ? fdt_subnode_offset(dt, node, "piodma") : -FDT_ERR_NOTFOUND;
        if (piodma >= 0) {
            if (dt_t8140_disable_refs(piodma, "iommus", "#iommu-cells"))
                return -1;
        } else if (piodma != -FDT_ERR_NOTFOUND) {
            return -1;
        }
        node = fdt_path_offset(dt, paths[i]);
        if (node < 0 || dt_t8140_disable_refs(node, "iommus", "#iommu-cells"))
            return -1;
        node = fdt_path_offset(dt, paths[i]);
        if (node < 0 || (controller && dt_t8140_disable_refs(node, "mboxes", "#mbox-cells")))
            return -1;
        node = fdt_path_offset(dt, paths[i]);
        if (node < 0)
            return -1;
        if (fdt_setprop_string(dt, node, "status", "disabled"))
            return -1;
        if (dt_t8140_disable_typec_routes(paths[i]))
            return -1;
    }
    for (size_t i = 0; i < ARRAY_SIZE(consumers); i++) {
        int node = dt_t8140_alias_offset(consumers[i]);
        if (node < 0 && node != -FDT_ERR_NOTFOUND)
            return -1;
        if (node >= 0 && fdt_setprop_string(dt, node, "status", "disabled"))
            return -1;
    }
    return 0;
}

/* Validate roles before metadata export, reservation or DART access. A master
 * belongs to the internal display through its scanout IOMMU references, not
 * through its name. A separate external-only master remains valid.
 *
 * Each alias the handoff follows must name one absolute path: libfdt follows
 * a relative alias recursively. Only the external controller's alias is
 * optional.
 *
 * Returns 1, and sets *absent, when the tree does not describe the internal
 * display: no internal controller, or no dcp or disp0 alias. The caller keeps
 * simplefb then. Returns -1 when a description is present but inconsistent. */
static int dt_t8140_display_alias_roles(const char **absent)
{
    int internal = dt_t8140_unique_controller("apple,t8140-dcp");
    int external = dt_t8140_unique_controller("apple,t8140-dcpext");
    int dcp = dt_t8140_alias_offset("dcp");
    int disp0 = dt_t8140_alias_offset("disp0");
    int alias = dt_t8140_alias_offset("dcpext");
    /* Whatever is present must be consistent, absent parts or not. */
    if ((internal < 0 && internal != -FDT_ERR_NOTFOUND) ||
        (external < 0 && external != -FDT_ERR_NOTFOUND) || (dcp < 0 && dcp != -FDT_ERR_NOTFOUND) ||
        (disp0 < 0 && disp0 != -FDT_ERR_NOTFOUND) || (alias < 0 && alias != -FDT_ERR_NOTFOUND) ||
        (internal >= 0 && internal == external) || (dcp >= 0 && dcp != internal) ||
        (alias >= 0 && alias != external) ||
        (disp0 >= 0 && fdt_node_check_compatible(dt, disp0, "apple,display-subsystem")))
        return -1;
    if (internal == -FDT_ERR_NOTFOUND) {
        *absent = "FDT T8140 DCP absent";
        return 1;
    }
    if (dcp == -FDT_ERR_NOTFOUND) {
        *absent = "FDT dcp alias absent";
        return 1;
    }

    int piodma = fdt_subnode_offset(dt, internal, "piodma");
    if (piodma < 0 && piodma != -FDT_ERR_NOTFOUND)
        return -1;
    int scanout[64];
    int count = piodma < 0 ? 0 : dt_t8140_ref_nodes(piodma, "iommus", "#iommu-cells", scanout);
    if (count < 0)
        return -1;
    /* Without a scanout reference or a disp0 alias, the tree describes no display pipeline. */
    if (!count) {
        if (disp0 == -FDT_ERR_NOTFOUND) {
            *absent = "FDT disp0 alias absent";
            return 1;
        }
        return -1;
    }

    int master = -FDT_ERR_NOTFOUND;
    int node = -1;
    while ((node = fdt_node_offset_by_compatible(dt, node, "apple,display-subsystem")) >= 0) {
        int refs[64];
        int nrefs = dt_t8140_ref_nodes(node, "iommus", "#iommu-cells", refs);
        if (nrefs < 0)
            return -1;
        bool owned = false;
        for (int i = 0; i < nrefs; i++)
            for (int j = 0; j < count; j++)
                owned |= refs[i] == scanout[j];
        if (owned) {
            if (master >= 0)
                return -1;
            master = node;
        }
    }
    if (node != -FDT_ERR_NOTFOUND)
        return -1;
    if (disp0 == -FDT_ERR_NOTFOUND) {
        *absent = "FDT disp0 alias absent";
        return 1;
    }
    if (master < 0 || disp0 != master)
        return -1;
    return 0;
}

static int dt_set_display_t8140(void)
{
    int ret = -1;
    const char *reason = "validation failed";
    const char *step = "preflight";
    int roles = dt_t8140_display_alias_roles(&reason);
    if (roles < 0) {
        printf("FDT: T8140 display aliases do not identify unique display roles\n");
        return -1;
    }
    /* The observation also diagnoses a tree that describes no display. */
    if (roles)
        goto refuse;
    u64 base, size, end, fb_size;
    struct dt_t8140_dram dram = {0};
    int adt_path[4];
    int node = adt_path_offset_trace(adt, "/vram", adt_path);
    if (node < 0) {
        reason = "ADT /vram absent";
        goto refuse;
    }

    int depth = 0;
    while (depth < 3 && adt_path[depth])
        depth++;
    if (depth >= 3) {
        reason = "ADT /vram trace too deep";
        goto refuse;
    }
    adt_path[depth + 1] = 0;
    base = size = 0;
    int reg_ret = adt_get_reg(adt, adt_path, "reg", 0, &base, &size);
    if (reg_ret < 0 || !size || (base & (SZ_16K - 1)) || (size & (SZ_16K - 1)) ||
        base > UINT64_MAX - size) {
        reason = "invalid ADT /vram reg or alignment";
        goto refuse;
    }
    if (!cur_boot_args.video.base || !cur_boot_args.video.height || !cur_boot_args.video.stride ||
        cur_boot_args.video.stride > UINT64_MAX / cur_boot_args.video.height) {
        printf("FDT: T8140 framebuffer geometry: PA 0x%lx stride 0x%lx height 0x%lx\n",
               cur_boot_args.video.base, cur_boot_args.video.stride, cur_boot_args.video.height);
        reason = "invalid boot framebuffer geometry";
        goto refuse;
    }

    end = base + size;
    fb_size = cur_boot_args.video.stride * cur_boot_args.video.height;
    if (cur_boot_args.video.base < base || cur_boot_args.video.base > end ||
        fb_size > end - cur_boot_args.video.base) {
        reason = "boot framebuffer lies outside /vram";
        goto refuse;
    }
    /* Match dt_set_memory's physical DRAM source, not the boot-args usable
     * window. iBoot keeps the display carveouts above that window. */
    node = adt_path_offset(adt, "/chosen");
    if (node < 0) {
        reason = "ADT /chosen absent";
        goto refuse;
    }
    if (ADT_GETPROP(adt, node, "dram-base", &dram.base) < 0)
        dram.base = 0x800000000;
    if (ADT_GETPROP(adt, node, "dram-size", &dram.size) < 0)
        dram.size = mem_size_actual;
    if (!dram.size || dram.base > UINT64_MAX - dram.size) {
        reason = "invalid physical DRAM extent";
        goto refuse;
    }
    if (!dt_t8140_in_physical_dram(&dram, base, size)) {
        reason = "/vram lies outside physical DRAM";
        goto refuse;
    }

    /* On the measured J700 ADT, /vram exactly matches carveout region 14
     * and an opaque DCP nub segment. Check both independent ADT descriptions
     * before publishing it; neither establishes an IOVA on its own. */
    node = adt_path_offset(adt, "/chosen/carveout-memory-map");
    u64 carveout[2] = {0};
    int carveout_len = node < 0 ? -1 : ADT_GETPROP_ARRAY(adt, node, "region-id-14", carveout);
    if (carveout_len != sizeof(carveout) || carveout[0] != base || carveout[1] != size) {
        reason = "ADT region-id-14 differs from /vram";
        goto refuse;
    }
    node = adt_path_offset(adt, "/arm-io/dcp/iop-dcp-nub");
    u32 seg_len = 0;
    const struct adt_segment_ranges *seg =
        node < 0 ? NULL : adt_getprop(adt, node, "segment-ranges", &seg_len);
    if (!seg || !seg_len || seg_len % sizeof(*seg) || seg_len > 32 * sizeof(*seg)) {
        printf("FDT: T8140 DCP nub: invalid segment-ranges len %u (node %d)\n", seg_len, node);
        reason = "invalid DCP nub segment-ranges";
        goto refuse;
    }
    bool segment_found = false;
    for (u32 i = 0; i < seg_len / sizeof(*seg); i++) {
        if (seg[i].phys == base && seg[i].size == size)
            segment_found = true;
    }
    if (!segment_found) {
        reason = "DCP nub has no segment matching /vram";
        goto refuse;
    }

    /* The upstream helpers mutate the FDT as they go. Restore the complete
     * tree if a DART span or any property write fails. */
    void *saved = malloc(dt_bufsize);
    if (!saved) {
        reason = "FDT snapshot allocation failed";
        goto refuse;
    }
    memcpy(saved, dt, dt_bufsize);
    step = "/vram DCP/disp0 DART reservation";
    ret = dt_vram_reserved_region("dcp", "disp0");
    if (!ret) {
        step = "DCP firmware properties";
        ret = dt_set_dcp_firmware("dcp");
    }
    if (!ret) {
        step = "DCP region-id-49 reservation";
        ret = dt_t8140_reserve_carveout("dcp", NULL, "region-id-49", "asc-firmware", false, &dram);
    }
    if (!ret) {
        step = "DCP region-id-50 reservation";
        ret = dt_t8140_reserve_data("dcp", "/arm-io/dcp/iop-dcp-nub", "region-id-50", "dcp_data",
                                    &dram);
    }
    const struct {
        const char *region, *name;
        bool disp;
    } internal[] = {
        {"region-id-57", "region57", false},
        {"region-id-94", "region94", true},
        {"region-id-95", "region95", false},
        {"region-id-233", "region233", false},
    };
    for (size_t i = 0; !ret && i < ARRAY_SIZE(internal); i++) {
        step = internal[i].region;
        ret =
            dt_t8140_reserve_carveout("dcp", internal[i].disp ? "disp0" : NULL, internal[i].region,
                                      internal[i].name, internal[i].disp, &dram);
    }
    if (ret) {
        memcpy(dt, saved, dt_bufsize);
        free(saved);
        reason = "reservation or DART validation failed";
        goto refuse;
    }

    step = "internal DCP provider properties";
    if (dt_t8140_copy_provider_props("dcp"))
        goto rollback;

    /* H17P keeps its locked translations and live RTKit session. Linux
     * performs INIT/HELLO; stage 2 must not change AP/IOP power first. */
    step = "internal DCP ASC and mailboxes";
    if (!dt_t8140_validate_dcp_asc("/arm-io/dcp", "dcp", ASC_INHERITED_RUNNING)) {
        reason = "inherited DCP ASC is not live with healthy empty mailboxes";
        goto rollback;
    }

    step = "internal firmware DART table reservation";
    struct dt_t8140_external_darts ext_darts;
    if (dt_t8140_collect_external_darts(&ext_darts) ||
        dt_t8140_reserve_tables("dcp", &dram, &ext_darts, false) ||
        dt_t8140_reserve_tables("disp0", &dram, &ext_darts, false) ||
        dt_t8140_reserve_piodma_tables("dcp", true, &dram, &ext_darts, false))
        goto rollback;

    /* External firmware has its own DART. It is optional for the internal
     * panel, so a failed external validation only rolls back that controller. */
    void *ext_saved = malloc(dt_bufsize);
    if (!ext_saved) {
        step = "external FDT snapshot";
        goto rollback;
    }
    memcpy(ext_saved, dt, dt_bufsize);
    char ext_path[128];
    const char *ext = NULL;
    node = dt_t8140_alias_offset("dcpext");
    if (node == -FDT_ERR_NOTFOUND)
        node = fdt_node_offset_by_compatible(dt, -1, "apple,t8140-dcpext");
    if (node >= 0 && fdt_get_path(dt, node, ext_path, sizeof(ext_path)) == 0)
        ext = ext_path;
    bool ext_ready = false;
    u32 ext_step = ext ? 1 : 0;
    if (ext && pmgr_power_is_on(0, "DISPEXT0_CPU") == 1) {
        step = "DCPEXT firmware properties";
        ext_step = 2;
        ret = dt_set_dcp_firmware(ext);
        if (!ret) {
            step = "DCPEXT region-id-49 reservation";
            ext_step = 3;
            ret =
                dt_t8140_reserve_carveout(ext, NULL, "region-id-49", "asc-firmware", false, &dram);
        }
        if (!ret) {
            step = "DCPEXT region-id-73 reservation";
            ext_step = 4;
            ret = dt_t8140_reserve_data(ext, "/arm-io/dcpext/iop-dcpext-nub", "region-id-73",
                                        "dcpext0_data", &dram);
        }
        if (!ret) {
            step = "DCPEXT region-id-74 reservation";
            ext_step = 5;
            ret = dt_t8140_reserve_carveout(ext, NULL, "region-id-74", "region74", false, &dram);
        }
        if (!ret) {
            step = "DCPEXT region-id-234 reservation";
            ext_step = 6;
            ret = dt_t8140_reserve_carveout(ext, NULL, "region-id-234", "region234", false, &dram);
        }
        if (!ret) {
            step = "DCPEXT provider properties";
            ret = dt_t8140_copy_provider_props(ext);
        }
        if (!ret) {
            step = "DCPEXT ASC and mailboxes";
            ext_step = 7;
            bool idle = dt_t8140_validate_dcp_asc("/arm-io/dcpext", "dcpext", ASC_INHERITED_IDLE);
            ret = idle ? 0 : -1;
        }
        if (!ret) {
            step = "external firmware DART table reservation";
            ext_step = 8;
            ret = dt_t8140_reserve_tables(ext, &dram, &ext_darts, true);
            if (!ret)
                ret = dt_t8140_reserve_piodma_tables(ext, true, &dram, &ext_darts, true);
            if (!ret)
                ret = dt_t8140_reserve_master_tables(&dram, &ext_darts);
        }
        ext_ready = !ret;
        if (ret) {
            memcpy(dt, ext_saved, dt_bufsize);
            printf("FDT: T8140 %s failed (%d); leaving dcpext disabled\n", step, ret);
        }
    } else {
        printf("FDT: T8140 DCPEXT absent or powered off; internal panel continues\n");
    }
    free(ext_saved);

    step = "enable DCP and disp0 consumers/IOMMUs";
    if (dt_t8140_enable_consumer("dcp") || dt_t8140_enable_consumer("disp0"))
        goto rollback;
    if (ext_ready) {
        step = "enable DCPEXT dependency group";
        ext_step = 9;
        if (dt_t8140_enable_external(ext)) {
            printf("FDT: T8140 external dependencies unavailable; internal panel continues\n");
            ext_ready = false;
            if (dt_t8140_disable_dcpext())
                goto rollback;
        }
    } else {
        step = "disable unvalidated DCPEXT";
        if (dt_t8140_disable_dcpext())
            goto rollback;
    }
    step = "disable unvalidated external display consumer";
    node = -1;
    while ((node = fdt_node_offset_by_compatible(dt, node, "apple,display-subsystem")) >= 0) {
        int name_len;
        const char *name = fdt_get_name(dt, node, &name_len);
        if (!name || name_len < 0)
            goto rollback;
        if (strstr(name, "dispext")) {
            char path[128];
            if (fdt_get_path(dt, node, path, sizeof(path)))
                goto rollback;
            if (fdt_setprop_string(dt, node, "status", "disabled") < 0)
                goto rollback;
            node = fdt_path_offset(dt, path);
            if (node < 0)
                goto rollback;
        }
    }
    step = "audit published display IOMMUs";
    if (dt_t8140_audit_display_iommus())
        goto rollback;
    step = "publish live RTKit and firmware-root handoff";
    node = fdt_path_offset(dt, "/chosen");
    if (node < 0)
        goto rollback;
    ret = fdt_delprop(dt, node, "apple,dcp-rtkit-quiesced");
    if (ret && ret != -FDT_ERR_NOTFOUND)
        goto rollback;
    node = fdt_path_offset(dt, "/chosen");
    if (fdt_setprop_string(dt, node, "apple,dcp-handoff-reason", "live-session") < 0)
        goto rollback;
    node = fdt_path_offset(dt, "/chosen");
    if (fdt_setprop_u32(dt, node, "apple,dcp-rtkit-live", 1) < 0)
        goto rollback;
    /* A diagnostic result for this preflight, not a hardware-ready claim.
     * 0: absent, 1: power off, 2..7: validation stage, 8: firmware DART
     * table reservation, 9: dependencies. */
    if (fdt_setprop_u32(dt, node, "aurora,external-display-preflight",
                        ext_ready ? 0x100 : ext_step))
        printf("FDT: external preflight observation unavailable\n");
    free(saved);
    printf("FDT: T8140 DCP enabled with validated framebuffer, firmware and live inherited RTKit "
           "session%s;"
           " /chosen/apple,dcp-rtkit-live=1\n",
           ext_ready ? " (dcpext enabled)" : "");
    return 0;

rollback:
    memcpy(dt, saved, dt_bufsize);
    free(saved);
    if (!strcmp(reason, "validation failed"))
        reason = "FDT consumer or property update failed";

refuse:
    printf("FDT: T8140 display refused at %s: %s; retaining simplefb\n", step, reason);
    if (dt_t8140_refuse_display())
        return -1;
    node = fdt_path_offset(dt, "/chosen");
    if (node < 0 || fdt_setprop_string(dt, node, "apple,dcp-handoff-reason", reason))
        return -1;
    return 0;
}

static int dt_t8140_recheck_display(void)
{
    int chosen = fdt_path_offset(dt, "/chosen");
    if (chosen < 0)
        return -1;
    if (!fdt_getprop(dt, chosen, "apple,dcp-rtkit-live", NULL))
        return 0;

    bool healthy = dt_t8140_validate_dcp_asc("/arm-io/dcp", "dcp", ASC_INHERITED_RUNNING);
    int ext = fdt_node_offset_by_compatible(dt, -1, "apple,t8140-dcpext");
    const char *status = ext < 0 ? NULL : fdt_getprop(dt, ext, "status", NULL);
    if (!healthy) {
        printf("kboot: DCP changed state before handoff; disabling display\n");
        if (dt_t8140_refuse_display() || fdt_pack(dt))
            return -1;
    } else if (status && !strcmp(status, "okay") &&
               (pmgr_power_is_on(0, "DISPEXT0_CPU") != 1 ||
                !dt_t8140_validate_dcp_asc("/arm-io/dcpext", "dcpext", ASC_INHERITED_IDLE))) {
        /* The internal panel does not depend on the external DCP. */
        printf("kboot: DCPEXT changed state before handoff; disabling it\n");
        if (dt_t8140_disable_dcpext())
            return -1;
        if (dt_t8140_audit_display_iommus()) {
            printf(
                "kboot: display IOMMUs inconsistent after DCPEXT withdrawal; disabling display\n");
            if (dt_t8140_refuse_display())
                return -1;
        }
        if (fdt_pack(dt))
            return -1;
    }
    return 0;
}

/* T8142 display carveouts: DCP uses SID 23, the display pipe SID 0 and
 * PIODMA SID 16. IOVAs are resolved from the inherited DART tables, since the
 * live OS-log alias can differ from its static segment descriptor.
 */
static struct disp_mapping disp_reserved_regions_t8142[] = {
    {"region-id-49", "asc-firmware", true, false, false},
    {"region-id-50", "dcp_data", true, false, false},
    {"region-id-57", "region57", true, false, false},
    {"region-id-94", "region94", true, true, false},
    {"region-id-95", "region95", true, false, true},
};

static bool dt_display_phys_reserved(u64 phys, u64 size)
{
    int parent = fdt_path_offset(dt, "/reserved-memory");
    int node;

    fdt_for_each_subnode(node, dt, parent)
    {
        int len;
        const fdt64_t *reg = fdt_getprop(dt, node, "reg", &len);
        if (!reg || len != 16 || !fdt_getprop(dt, node, "no-map", NULL))
            continue;
        u64 base = fdt64_ld(&reg[0]), count = fdt64_ld(&reg[1]);
        if (phys >= base && size <= count && phys - base <= count - size)
            return true;
    }
    return false;
}

/* The T8142 DCP data carveout is fragmented in DVA space, and __SHARED
 * extends outside it. Preserve every live segment, including aliases whose ADT
 * physical field differs from the active DART translation (__OS_LOG).
 * IOVA-only reservations avoid overlapping physical reserved-memory nodes
 * when a segment is already contained in a carveout or the framebuffer.
 * The external DCPs share the layout (their __TEXT is the internal DCP's). For
 * one of those only a DART that iBoot left locked is inspected: an unlocked
 * DART belongs to a coprocessor iBoot did not start, and initialising a view
 * of it would program it.
 */
static int dt_reserve_m5_display_segments(const char *alias, const char *nub_path, bool external)
{
    int owner = fdt_path_offset(dt, alias);
    int nub = adt_path_offset(adt, nub_path);
    int chosen = adt_path_offset(adt, "/chosen");
    u64 dram, dram_size;
    u32 len = 0;
    int ret = 0;
    const struct adt_segment_ranges *segments;

    if (owner < 0)
        return 0;
    if (nub < 0 || chosen < 0 || ADT_GETPROP(adt, chosen, "dram-base", &dram) != sizeof(dram) ||
        ADT_GETPROP(adt, chosen, "dram-size", &dram_size) != sizeof(dram_size))
        bail("ADT: missing M5 display firmware memory bounds\n");
    segments = adt_getprop(adt, nub, "segment-ranges", &len);
    if (!segments || !len || len % sizeof(*segments) || len / sizeof(*segments) > 64)
        bail("ADT: invalid M5 display segment inventory\n");
    u32 owner_phandle = fdt_get_phandle(dt, owner);
    dart_dev_t *dart = NULL;
    if (external) {
        int iommus_len;
        const fdt32_t *iommus = fdt_getprop(dt, owner, "iommus", &iommus_len);
        if (iommus && iommus_len >= 8)
            dart = dart_init_fdt_locked(dt, fdt32_ld(&iommus[0]), fdt32_ld(&iommus[1]));
    } else {
        dart = dt_init_dart_by_node(owner, 0);
    }
    if (!dart)
        bail("FDT: cannot inspect %s firmware translations\n", alias);

    u64 total = 0;
    for (u32 i = 0; i < len / sizeof(*segments); i++) {
        u64 start = segments[i].remap;
        u64 size = ALIGN_UP((u64)segments[i].size, SZ_16K);
        total += size;
        if (!size || (start & (SZ_16K - 1)) || start < (1ULL << 40) ||
            start - (1ULL << 40) >= (1ULL << 36) || size > (1ULL << 36) - (start - (1ULL << 40)) ||
            total > 128 * SZ_1M)
            bail_cleanup("ADT: unsupported M5 display firmware segment\n");
        /*
         * Some boots list the 0xa segment (__OS_LOG) at its physical address,
         * not remapped, and leave it out of the DCP's DART: the DCP cannot
         * reach it then, so there is no live mapping to preserve.
         */
        if (segments[i].remap == segments[i].phys && !dart_translate_silent(dart, start)) {
            printf("FDT: %s segment %u at 0x%lx (0x%x bytes) is not mapped, skipped\n", alias, i,
                   start, segments[i].size);
            continue;
        }
        /* An idle external DCP may list a segment its DART does not map yet. */
        if (external && !dart_translate_silent(dart, start)) {
            printf("FDT: %s segment %u at 0x%lx (0x%x bytes) is not mapped, skipped\n", alias, i,
                   start, segments[i].size);
            continue;
        }
        for (u64 offset = 0; offset < size;) {
            u64 iova = start + offset;
            u64 phys = (u64)dart_translate(dart, iova);
            if (phys < dram || phys - dram > dram_size - SZ_16K || (phys & (SZ_16K - 1)))
                bail_cleanup("DART: invalid M5 display firmware page\n");
            bool reserved = dt_display_phys_reserved(phys, SZ_16K);
            u64 count = SZ_16K;
            while (offset + count < size) {
                u64 next = (u64)dart_translate(dart, iova + count);
                if (next != phys + count || next < dram || next - dram > dram_size - SZ_16K ||
                    dt_display_phys_reserved(next, SZ_16K) != reserved)
                    break;
                count += SZ_16K;
            }
            char name[64];
            int node;
            if (!reserved) {
                snprintf(name, sizeof(name), "%s-firmware@%lx", alias, phys);
                node = dt_get_or_add_reserved_mem(name, "apple,asc-mem", true, phys, count);
            } else {
                snprintf(name, sizeof(name), "%s-iova-%lx", alias, iova);
                int parent = fdt_path_offset(dt, "/reserved-memory");
                node = fdt_add_subnode(dt, parent, name);
                if (node < 0)
                    bail_cleanup("FDT: cannot add M5 display IOVA reservation\n");
                u32 phandle;
                if (fdt_generate_phandle(dt, &phandle) ||
                    fdt_setprop_u32(dt, node, "phandle", phandle) ||
                    fdt_setprop_string(dt, node, "compatible", "apple,asc-mem"))
                    bail_cleanup("FDT: cannot describe M5 display IOVA reservation\n");
            }
            if (node < 0)
                bail_cleanup("FDT: cannot reserve M5 display firmware\n");
            u32 phandle = fdt_get_phandle(dt, node);
            if (dt_device_set_reserved_mem(node, name, owner_phandle, iova, count) ||
                dt_device_add_mem_region(alias, phandle, NULL))
                bail_cleanup("FDT: cannot attach M5 display firmware reservation\n");
            offset += count;
        }
    }
    printf("FDT: %s: reserved live firmware segments (%lu bytes)\n", alias, total);
err:
    dart_shutdown(dart);
    return ret;
}

/*
 * T8142 external display processors (J813/J815: dcpext0 and dcpext1 behind the
 * two USB-C ports; J704: dcpext1 also feeds HDMI). iBoot preloads each with the
 * internal DCP's image and leaves it running idle, its firmware DART locked.
 * Such a processor is handed over like the internal one, so that the kernel can
 * adopt the session and light a display that is plugged in later. The hand-off
 * follows dmitzsaz's J704 work (aura 3f296895, 9b440447).
 *
 * Every step is optional: a processor that fails a check stays disabled, and
 * with it its Type-C routes, so the USB-C ports keep working as plain USB.
 * The result of each attempt is recorded in /chosen (aurora,dcpextN-handoff),
 * where it survives a boot without a serial console.
 */
static struct disp_mapping dcpext0_reserved_regions_t8142[] = {
    {"region-id-73", "dcpext0_data", true, false, false},
    {"region-id-74", "region74", true, false, false},
};

static struct disp_mapping dcpext1_reserved_regions_t8142[] = {
    {"region-id-88", "dcpext1_data", true, false, false},
    {"region-id-89", "region89", true, false, false},
};

/* Indexed like dcpext_aliases[]; a controller without an entry is refused. */
static struct disp_mapping *const dcpext_reserved_regions_t8142[ARRAY_SIZE(dcpext_aliases)] = {
    [1] = dcpext0_reserved_regions_t8142,
    [2] = dcpext1_reserved_regions_t8142,
};

static const char *t8142_dcpext_result;

struct t8142_stream_pages {
    u64 mapped, outside;
    u64 first_iova, first_paddr;
};

/* A physical page the kernel will not hand out: a no-map reservation or a /memreserve/. */
static bool dt_t8142_page_kept(u64 paddr)
{
    if (dt_display_phys_reserved(paddr, SZ_16K))
        return true;
    for (int i = 0, n = fdt_num_mem_rsv(dt); i < n; i++) {
        u64 base, size;
        if (!fdt_get_mem_rsv(dt, i, &base, &size) && paddr >= base && size >= SZ_16K &&
            paddr - base <= size - SZ_16K)
            return true;
    }
    return false;
}

static int dt_t8142_stream_page(u64 iova, u64 paddr, void *opaque)
{
    struct t8142_stream_pages *pages = opaque;

    pages->mapped++;
    if (!dt_t8142_page_kept(paddr) && !pages->outside++) {
        pages->first_iova = iova;
        pages->first_paddr = paddr;
    }
    return 0;
}

/*
 * The scanout and PIODMA streams of a frontend iBoot left translating may still be read by the
 * hardware after the hand-off (a display lit at boot keeps scanning out). Every page they map
 * must already be kept from the kernel: inside the carve-outs, the firmware segments or another
 * reservation. A stream that does not translate maps nothing (0); a page outside refuses (-1).
 */
static int dt_t8142_stream_pages_kept(const char *alias, u32 provider, u32 sid)
{
    int chosen = adt_path_offset(adt, "/chosen");
    u64 dram, size, base, window;
    if (chosen < 0 || ADT_GETPROP(adt, chosen, "dram-base", &dram) != sizeof(dram) ||
        ADT_GETPROP(adt, chosen, "dram-size", &size) != sizeof(size))
        return -1;
    int translating = dart_fdt_t8110_translating(dt, provider, sid);
    if (translating <= 0)
        return translating < 0 ? -1 : 0;
    struct t8142_stream_pages pages = {0};
    /* dart_fdt_t8110_translating() bounded sid by the T8110's 256 streams. */
    if (dart_fdt_t8110_window(dt, provider, &base, &window) ||
        dart_walk_locked_t8110(base, window, (u8)sid, dram, size, dt_t8142_stream_page, &pages))
        return -1;
    if (pages.outside) {
        printf("FDT: %s: sid %u maps %lu of %lu pages outside reserved memory (first iova 0x%lx -> "
               "0x%lx)\n",
               alias, sid, pages.outside, pages.mapped, pages.first_iova, pages.first_paddr);
        return -1;
    }
    printf("FDT: %s: sid %u maps %lu pages, all inside reserved memory\n", alias, sid,
           pages.mapped);
    return 0;
}

static int dt_t8142_node_okay(u32 phandle)
{
    int node = fdt_node_offset_by_phandle(dt, phandle);
    return node < 0 ? -1 : fdt_setprop_string(dt, node, "status", "okay");
}

/* Enable the PMGR chain above a node; the islands have one parent each. */
static int dt_t8142_enable_power_domains(u32 phandle, unsigned int depth)
{
    int node = fdt_node_offset_by_phandle(dt, phandle), len;
    if (node < 0 || depth > 8)
        return -1;
    const fdt32_t *domains = fdt_getprop(dt, node, "power-domains", &len);
    if (!domains)
        return len == -FDT_ERR_NOTFOUND ? 0 : -1;
    for (int i = 0; i < len / (int)sizeof(*domains); i++) {
        node = fdt_node_offset_by_phandle(dt, phandle);
        domains = fdt_getprop(dt, node, "power-domains", &len);
        if (!domains || i >= len / (int)sizeof(*domains))
            return -1;
        u32 parent = fdt32_ld(&domains[i]);
        int supplier = fdt_node_offset_by_phandle(dt, parent);
        const fdt32_t *cells =
            supplier < 0 ? NULL : fdt_getprop(dt, supplier, "#power-domain-cells", NULL);
        if (!cells || fdt32_ld(cells) || dt_t8142_enable_power_domains(parent, depth + 1) ||
            dt_t8142_node_okay(parent))
            return -1;
    }
    return 0;
}

static int dt_set_t8142_dcpext(unsigned int n)
{
    if (n >= ARRAY_SIZE(dcpext_aliases))
        return -1;
    const char *alias = dcpext_aliases[n];
    char nub[48], path[160];
    int len;

    t8142_dcpext_result = "no device tree node";
    int node = fdt_path_offset(dt, alias);
    if (node < 0 || fdt_get_path(dt, node, path, sizeof(path)))
        return -1;
    /*
     * The power-domain walk below finds the node again by phandle, as the tree
     * moves under it. dtc gives a node one only when something refers to it,
     * and nothing refers to a dcpext node, so give it one here.
     */
    u32 owner = fdt_get_phandle(dt, node);
    if (!owner && (fdt_generate_phandle(dt, &owner) || fdt_setprop_u32(dt, node, "phandle", owner)))
        return -1;
    node = fdt_path_offset(dt, path);
    const fdt32_t *prop = node < 0 ? NULL : fdt_getprop(dt, node, "iommus", &len);
    if (!prop || len != 8)
        return -1;
    u32 fw_dart = fdt32_ld(&prop[0]), fw_sid = fdt32_ld(&prop[1]);

    /* The PIODMA stream of the external display's frontend DART. */
    u32 pio_dart = 0, pio_sid = 0;
    char pio_path[160];
    int piodma = node < 0 ? node : kboot_t8142_dcpext_piodma(dt, alias);
    if (piodma < 0 || fdt_get_path(dt, piodma, pio_path, sizeof(pio_path)))
        return -1;
    prop = fdt_getprop(dt, piodma, "iommus", &len);
    if (prop && len == 8) {
        pio_dart = fdt32_ld(&prop[0]);
        pio_sid = fdt32_ld(&prop[1]);
    }

    prop = fdt_getprop(dt, node, "mboxes", &len);
    u32 mbox = prop && len == 4 ? fdt32_ld(prop) : 0;
    if (!mbox || !pio_dart)
        return -1;

    t8142_dcpext_result = "not started by iBoot";
    snprintf(nub, sizeof(nub), "/arm-io/%s/iop-%s-nub", alias, alias);
    int adt_nub = adt_path_offset(adt, nub);
    u32 running = 0;
    if (adt_nub < 0 || !adt_getprop(adt, adt_nub, "segment-ranges", NULL) ||
        (ADT_GETPROP(adt, adt_nub, "running", &running) == sizeof(running) && running != 1))
        return -1;

    t8142_dcpext_result = "not powered";
    if (!dt_j713_dcpext_powered(alias))
        return -1;

    t8142_dcpext_result = "firmware DART not locked or not translating";
    if (dart_fdt_t8110_translating(dt, fw_dart, fw_sid) != 1)
        return -1;

    /*
     * Every page the three streams map and their page tables, so a port iBoot lit keeps its
     * scanout buffer. Idle scanout and PIODMA streams have nothing to keep yet.
     */
    t8142_dcpext_result = "live display mappings not preserved";
    if (kboot_t8142_dcpext_preserve(dt, alias, pio_path))
        return -1;

    t8142_dcpext_result = "carveout reservation failed";
    if (!dcpext_reserved_regions_t8142[n] ||
        dt_carveout_reserved_regions(alias, NULL, NULL, dcpext_reserved_regions_t8142[n], 2))
        return -1;

    t8142_dcpext_result = "firmware segment reservation failed";
    if (dt_reserve_m5_display_segments(alias, nub, true))
        return -1;

    t8142_dcpext_result = "scanout or PIODMA maps memory that is not reserved";
    if (dt_t8142_stream_pages_kept(alias, pio_dart, 0) ||
        dt_t8142_stream_pages_kept(alias, pio_dart, pio_sid))
        return -1;

    t8142_dcpext_result = "firmware version not published";
    if (dt_set_dcp_firmware(alias))
        return -1;

    t8142_dcpext_result = "device tree update failed";
    /* The external frontend scans out through the display subsystem. */
    int display = fdt_path_offset(dt, "disp0");
    if (display < 0)
        return -1;
    /* A tree may list the frontend in disp0 already (the J704's does). */
    bool listed = false;
    prop = fdt_getprop(dt, display, "iommus", &len);
    for (int i = 0; prop && i + 1 < len / (int)sizeof(*prop); i += 2)
        listed |= fdt32_ld(&prop[i]) == pio_dart && !fdt32_ld(&prop[i + 1]);
    fdt32_t scanout[2] = {cpu_to_fdt32(pio_dart), 0};
    if (!listed && fdt_appendprop(dt, display, "iommus", scanout, sizeof(scanout)))
        return -1;
    if (dt_t8142_enable_power_domains(owner, 0) || dt_t8142_enable_power_domains(mbox, 0) ||
        dt_t8142_enable_power_domains(fw_dart, 0) || dt_t8142_enable_power_domains(pio_dart, 0) ||
        dt_t8142_node_okay(mbox) || dt_t8142_node_okay(fw_dart) || dt_t8142_node_okay(pio_dart))
        return -1;

    /* Routes and controller together: a route on a disabled DCP stalls its port. */
    node = fdt_path_offset(dt, path);
    int routes = node < 0 ? node : fdt_subnode_offset(dt, node, "typec-routes");
    if (routes >= 0) {
        char names[4][32];
        size_t count = 0;
        int route;
        fdt_for_each_subnode(route, dt, routes)
        {
            const char *name = fdt_get_name(dt, route, &len);
            if (!name || len < 0 || (size_t)len >= sizeof(names[0]) || count == ARRAY_SIZE(names))
                return -1;
            /* A route the board file marks "reserved" is not offered yet. */
            const char *status = fdt_getprop(dt, route, "status", NULL);
            if (status && !strcmp(status, "reserved"))
                continue;
            memcpy(names[count++], name, len + 1);
        }
        for (size_t i = 0; i < count; i++) {
            char rpath[224];
            snprintf(rpath, sizeof(rpath), "%s/typec-routes/%s", path, names[i]);
            int rnode = fdt_path_offset(dt, rpath);
            if (rnode < 0 || fdt_setprop_string(dt, rnode, "status", "okay"))
                return -1;
        }
    } else if (routes != -FDT_ERR_NOTFOUND) {
        return -1;
    }
    node = fdt_path_offset(dt, path);
    if (node < 0 || fdt_setprop_string(dt, node, "status", "okay"))
        return -1;
    t8142_dcpext_result = "okay";
    return 0;
}

/* After the internal DCP: each external one in its own transaction. */
static void dt_set_t8142_dcpexts(void)
{
    for (unsigned int n = 0; n < ARRAY_SIZE(dcpext_aliases); n++) {
        const char *alias = dcpext_aliases[n];
        int node = fdt_path_offset(dt, alias), len = 0;
        if (node < 0)
            continue;
        const char *status = fdt_getprop(dt, node, "status", &len);
        if (!status || strcmp(status, "disabled") ||
            fdt_node_check_compatible(dt, node, "apple,t8142-dcpext"))
            continue;
        t8142_dcpext_result = "refused";
        if (dt_display_transaction(dt_set_t8142_dcpext, n) && !strcmp(t8142_dcpext_result, "okay"))
            t8142_dcpext_result = "refused";
        printf("FDT: %s handoff: %s\n", alias, t8142_dcpext_result);
        char property[40];
        snprintf(property, sizeof(property), "aurora,%s-handoff", alias);
        int chosen = fdt_path_offset(dt, "/chosen");
        if (chosen >= 0)
            fdt_setprop_string(dt, chosen, property, t8142_dcpext_result);
    }
}

/*
 * J514S (T6030) internal display.
 *
 * iBoot leaves the panel's display coprocessor (DCP) running, its firmware
 * DART and the display frontend DART locked and translating. The OS adopts
 * that session as it is, so this only describes it: the firmware segments are
 * reserved at the DART addresses the firmware uses, and the frontend's
 * inherited scanout (SID0) and PIODMA (SID4) mappings are published once every
 * page of them matched a display segment of the firmware. Nothing is reset or
 * enabled in hardware; a refused handoff keeps the boot framebuffer.
 */

/* DCP firmware builds whose handoff the J514S display driver implements. */
static const char *const t6030_dcp_uuids[] = {
    "DDF38191-93B3-324A-BC8F-643006F5AC82",
};

/* Why the frontend handoff stopped, published in /chosen for the OS. */
static char t6030_display_handoff[160] = "not attempted";

static int t6030_display_handoff_fail(const char *fmt, ...)
{
    va_list ap;

    va_start(ap, fmt);
    vsnprintf(t6030_display_handoff, sizeof(t6030_display_handoff), fmt, ap);
    va_end(ap);
    printf("FDT: J514S display handoff: %s\n", t6030_display_handoff);
    return -1;
}

struct t6030_display_maps {
    const struct adt_segment_ranges *segments;
    u32 count;
    u64 bytes[32];
    u64 rejected_iova, rejected_paddr;
    bool rejected;
};

/* Account an inherited page to the display segment it belongs to. */
static int t6030_display_page(u64 iova, u64 paddr, void *opaque)
{
    struct t6030_display_maps *maps = opaque;

    for (u32 i = 0; i < maps->count; i++) {
        const struct adt_segment_ranges *seg = &maps->segments[i];
        u64 start = seg->remap & (BIT(36) - 1);
        u64 size = ALIGN_UP((u64)seg->size, SZ_16K);

        if (seg->unk != 2 || iova < start || iova - start >= size)
            continue;
        if ((seg->remap >> 36) != 0x10 || paddr != seg->phys + iova - start)
            break;
        maps->bytes[i] += SZ_16K;
        return 0;
    }

    /* Never drop an inherited mapping that cannot be described. */
    maps->rejected = true;
    maps->rejected_iova = iova;
    maps->rejected_paddr = paddr;
    return -1;
}

static int dt_t6030_enable_iommu(int node)
{
    int dart = dt_get_iommu_node(node, 0);

    if (dart < 0)
        return -1;
    return fdt_setprop_string(dt, dart, "status", "okay") ? -1 : 0;
}

static int dt_set_t6030_display_maps(const struct adt_segment_ranges *segments, u32 count,
                                     u64 dram_base, u64 dram_size)
{
    static const char *const aliases[] = {"disp0", "disp0_piodma"};
    static const u8 streams[] = {0, 4};
    static const u32 expected[] = {3, 1};
    struct t6030_display_maps maps[2] = {
        {.segments = segments, .count = count},
        {.segments = segments, .count = count},
    };
    u32 phandles[2];
    int adt_path[8];
    u64 adt_base, adt_size;
    int len;

    /* The frontend DART's registers, as described by both trees. */
    int display = fdt_path_offset(dt, "disp0");
    int dart = display < 0 ? display : dt_get_iommu_node(display, 0);
    if (dart < 0)
        return t6030_display_handoff_fail("disp0 has no DART node (%d)", dart);
    const fdt32_t *reg = fdt_getprop(dt, dart, "reg", &len);
    if (!reg || len < 16)
        return t6030_display_handoff_fail("disp0 DART has no reg");
    u64 dart_base = ((u64)fdt32_ld(&reg[0]) << 32) | fdt32_ld(&reg[1]);
    u64 dart_size = ((u64)fdt32_ld(&reg[2]) << 32) | fdt32_ld(&reg[3]);
    if (adt_path_offset_trace(adt, "/arm-io/dart-disp0", adt_path) < 0 ||
        adt_get_reg(adt, adt_path, "reg", 0, &adt_base, &adt_size) < 0)
        return t6030_display_handoff_fail("ADT has no /arm-io/dart-disp0 reg");
    if (adt_size < 0x1440 || dart_size < 0x1440 || dart_base > UINT64_MAX - 0x1440)
        return t6030_display_handoff_fail("disp0 DART register window is too small");
    if (adt_base != dart_base)
        return t6030_display_handoff_fail("DART base: FDT 0x%lx, ADT 0x%lx", dart_base, adt_base);

    for (u32 n = 0; n < 2; n++) {
        if (dart_walk_locked_t8110(dart_base, min(adt_size, dart_size), streams[n], dram_base,
                                   dram_size, t6030_display_page, &maps[n])) {
            if (maps[n].rejected)
                return t6030_display_handoff_fail("SID%u: no segment for iova 0x%lx -> 0x%lx",
                                                  streams[n], maps[n].rejected_iova,
                                                  maps[n].rejected_paddr);
            /* PROTECT, TCR and TTBR, as the walk has just read them. */
            return t6030_display_handoff_fail(
                "SID%u: walk refused, protect 0x%x tcr 0x%x ttbr 0x%x", streams[n],
                read32(dart_base + 0x200), read32(dart_base + 0x1000 + 4 * streams[n]),
                read32(dart_base + 0x1400 + 4 * streams[n]));
        }

        u32 regions = 0;
        for (u32 i = 0; i < count; i++) {
            u64 size = ALIGN_UP((u64)segments[i].size, SZ_16K);

            if (!maps[n].bytes[i])
                continue;
            if (maps[n].bytes[i] != size)
                return t6030_display_handoff_fail("SID%u: segment %u mapped 0x%lx of 0x%lx bytes",
                                                  streams[n], i, maps[n].bytes[i], size);
            regions++;
        }
        if (regions != expected[n])
            return t6030_display_handoff_fail("SID%u: %u segments mapped, expected %u", streams[n],
                                              regions, expected[n]);
    }

    /* Every inherited page is accounted for; publish them. */
    for (u32 n = 0; n < 2; n++) {
        int node = fdt_path_offset(dt, aliases[n]);
        if (node < 0)
            return t6030_display_handoff_fail("could not publish the mappings");
        phandles[n] = fdt_get_phandle(dt, node);
        if (!phandles[n] && (fdt_generate_phandle(dt, &phandles[n]) ||
                             fdt_setprop_u32(dt, node, "phandle", phandles[n])))
            return t6030_display_handoff_fail("could not publish the mappings");
    }
    for (u32 i = 0; i < count; i++) {
        u64 size = ALIGN_UP((u64)segments[i].size, SZ_16K);
        char name[64];

        if (!maps[0].bytes[i] && !maps[1].bytes[i])
            continue;
        snprintf(name, sizeof(name), "asc-firmware@%lx", segments[i].phys);
        int node = dt_get_or_add_reserved_mem(name, "apple,asc-mem", true, segments[i].phys, size);
        if (node < 0)
            return t6030_display_handoff_fail("could not publish the mappings");
        u32 phandle = fdt_get_phandle(dt, node);
        for (u32 n = 0; n < 2; n++)
            if (maps[n].bytes[i] &&
                dt_device_set_reserved_mem(node, name, phandles[n], segments[i].remap, size))
                return t6030_display_handoff_fail("could not publish the mappings");
        for (u32 n = 0; n < 2; n++)
            if (maps[n].bytes[i] && dt_device_add_mem_region(aliases[n], phandle, NULL))
                return t6030_display_handoff_fail("could not publish the mappings");
    }

    int piodma = fdt_path_offset(dt, "disp0_piodma");
    if (piodma < 0 || dt_t6030_enable_iommu(piodma))
        return t6030_display_handoff_fail("could not publish the mappings");
    piodma = fdt_path_offset(dt, "disp0_piodma");
    if (fdt_setprop_empty(dt, piodma, "apple,j514s-inherited-mappings") ||
        fdt_setprop_string(dt, piodma, "status", "okay"))
        return t6030_display_handoff_fail("could not publish the mappings");
    printf("FDT: J514S DISP0 SID0/SID4 mappings preserved; PIODMA enabled\n");
    snprintf(t6030_display_handoff, sizeof(t6030_display_handoff), "PIODMA enabled");

    int dcp = fdt_path_offset(dt, "dcp");
    if (dcp >= 0 && fdt_getprop(dt, dcp, "apple,j514s-native-scanout", NULL)) {
        display = fdt_path_offset(dt, "disp0");
        if (display < 0 ||
            fdt_node_check_compatible(dt, display, "apple,t6030-display-diagnostics") ||
            fdt_setprop_empty(dt, display, "apple,j514s-inherited-mappings"))
            return t6030_display_handoff_fail("could not publish the mappings");
        display = fdt_path_offset(dt, "disp0");
        if (fdt_setprop_string(dt, display, "status", "okay"))
            return t6030_display_handoff_fail("could not publish the mappings");
        printf("FDT: J514S scanout enabled with the inherited SID0 mappings\n");
    }

    return 0;
}

/*
 * Reserve the running panel DCP's firmware and publish its identity. The DCP
 * firmware DART is enabled only once its reservations are published.
 */
static int dt_set_t6030_dcp_handoff(void)
{
    int dcp = fdt_path_offset(dt, "dcp");
    if (dcp < 0)
        return -1; /* no display coprocessor described: boot framebuffer only */
    if (chip_id != T6030 || fdt_node_check_compatible(dt, 0, "apple,j514s") ||
        fdt_node_check_compatible(dt, dcp, "apple,t6030-dcp"))
        bail("FDT: unsupported T6030 DCP handoff target\n");

    int nub = adt_path_offset(adt, "/arm-io/dcp/iop-dcp-nub");
    if (nub < 0)
        bail("ADT: missing J514S DCP firmware metadata\n");

    u32 len;
    const struct adt_segment_ranges *segments = adt_getprop(adt, nub, "segment-ranges", &len);
    if (!segments || !len || len % sizeof(*segments) || len / sizeof(*segments) > 32)
        bail("ADT: invalid J514S DCP firmware segment list\n");
    u32 count = len / sizeof(*segments);

    int chosen = adt_path_offset(adt, "/chosen");
    u64 dram_base, dram_size;
    if (chosen < 0 || ADT_GETPROP(adt, chosen, "dram-base", &dram_base) != sizeof(dram_base) ||
        ADT_GETPROP(adt, chosen, "dram-size", &dram_size) != sizeof(dram_size))
        bail("ADT: missing J514S DRAM bounds\n");
    u64 dram_end = dram_base + dram_size;
    if (!dram_size || dram_end <= dram_base)
        bail("ADT: invalid J514S DRAM bounds\n");

    /* Validate the whole list before changing the FDT. */
    for (u32 i = 0; i < count; i++) {
        u64 size = ALIGN_UP((u64)segments[i].size, SZ_16K);

        if (!size || (segments[i].phys | segments[i].remap) & (SZ_16K - 1) ||
            segments[i].phys < dram_base || segments[i].phys + size < segments[i].phys ||
            segments[i].phys + size > dram_end || segments[i].remap + size < segments[i].remap)
            bail("ADT: invalid J514S DCP firmware segment %u\n", i);
    }

    const char *uuid = adt_getprop(adt, nub, "uuid", &len);
    if (!uuid || len != 37 || uuid[len - 1])
        bail("ADT: invalid J514S DCP firmware UUID\n");
    bool qualified = false;
    for (size_t i = 0; i < ARRAY_SIZE(t6030_dcp_uuids); i++)
        if (!strcmp(uuid, t6030_dcp_uuids[i]))
            qualified = true;
    if (!qualified) {
        printf("FDT: J514S DCP firmware %s not supported; keeping the boot framebuffer\n", uuid);
        return -1;
    }
    if (fdt_setprop_string(dt, dcp, "apple,firmware-uuid", uuid))
        bail("FDT: cannot publish the J514S DCP firmware UUID\n");

    if (dt_set_dcp_firmware("dcp"))
        return -1;
    if (dt_reserve_asc_firmware("/arm-io/dcp/iop-dcp-nub", NULL, "dcp", true, 0))
        return -1;

    dcp = fdt_path_offset(dt, "dcp");
    if (dcp < 0 || dt_t6030_enable_iommu(dcp))
        bail("FDT: cannot enable the J514S DCP firmware DART\n");

    dcp = fdt_path_offset(dt, "dcp");
    if (fdt_getprop(dt, dcp, "apple,j514s-native-piodma", NULL)) {
        if (dt_set_t6030_display_maps(segments, count, dram_base, dram_size))
            return -1; /* The transaction discards partial consumer enablement. */
        chosen = fdt_path_offset(dt, "/chosen");
        if (chosen < 0 ||
            fdt_setprop_string(dt, chosen, "aurora,j514s-display-handoff", t6030_display_handoff))
            printf("FDT: cannot record the J514S display handoff result\n");
    }

    printf("FDT: J514S DCP firmware %s handed over\n", uuid);
    return 0;
}

/*
 * J514S external display controllers (DCPEXT0/1). iBoot loads the panel's
 * firmware image for them as well and leaves their segments and DART tables in
 * memory; it starts a controller only for a display attached at power-on. The
 * OS may run a controller once its segments are reserved before it allocates
 * memory (the OS log segment lies in usable RAM) at the DART addresses the
 * firmware uses, and the controller is published with its firmware identity
 * and its Type-C display routes. Only the ADT and the FDT are read here: the
 * controllers may be unpowered. A controller that does not validate stays
 * disabled.
 */
#define T6030_DCPEXT_SEGMENTS 4

/* ADT segment flags and runtime DART addresses of TEXT, DATA, OS log and scratch. */
static const u32 t6030_dcpext_seg_flags[T6030_DCPEXT_SEGMENTS] = {0x1, 0x0, 0xa, 0x2};
static const u64 t6030_dcpext_text_remap = 0x10040000000UL;
static const u64 t6030_dcpext_data_remap = 0x10080000000UL;
static const u64 t6030_dcpext_scratch_remap[2] = {0x100c0000000UL, 0x100c1000000UL};

/* Carveouts holding the page tables of each controller's DART streams. */
static const u32 t6030_dcpext_table_regions[2][3] = {{70, 68, 69}, {85, 83, 84}};

static bool ranges_overlap(u64 a, u64 a_size, u64 b, u64 b_size)
{
    return a < b + b_size && b < a + a_size;
}

/* An existing reservation of the same name must cover exactly the same range. */
static bool dt_t6030_reservation_matches(const char *name, u64 paddr, u64 size)
{
    int resv = fdt_path_offset(dt, "/reserved-memory");
    int node = resv < 0 ? resv : fdt_subnode_offset(dt, resv, name);
    int len;

    if (node < 0)
        return true;

    const fdt64_t *reg = fdt_getprop(dt, node, "reg", &len);
    return reg && len == 2 * sizeof(*reg) && fdt64_ld(&reg[0]) == paddr &&
           fdt64_ld(&reg[1]) == size && fdt_getprop(dt, node, "no-map", NULL);
}

static int dt_t6030_dcpext_validate(unsigned int n, const char *nub_path, char *uuid_out)
{
    int nub = adt_path_offset(adt, nub_path);
    if (nub < 0)
        bail("ADT: J514S DCPEXT%u: %s not found\n", n, nub_path);

    u32 len = 0;
    const struct adt_segment_ranges *segs = adt_getprop(adt, nub, "segment-ranges", &len);
    if (!segs || len != T6030_DCPEXT_SEGMENTS * sizeof(*segs))
        bail("ADT: J514S DCPEXT%u: unexpected segment-ranges (%u bytes)\n", n, segs ? len : 0);

    int chosen = adt_path_offset(adt, "/chosen");
    u64 dram_base = 0, dram_size = 0;
    if (chosen < 0 || ADT_GETPROP(adt, chosen, "dram-base", &dram_base) != sizeof(dram_base) ||
        ADT_GETPROP(adt, chosen, "dram-size", &dram_size) != sizeof(dram_size) || !dram_size ||
        dram_base > UINT64_MAX - dram_size)
        bail("ADT: J514S DCPEXT%u: no DRAM bounds\n", n);

    for (unsigned int i = 0; i < T6030_DCPEXT_SEGMENTS; i++) {
        struct adt_segment_ranges seg;
        u64 remap;
        char name[64];

        memcpy(&seg, &segs[i], sizeof(seg));
        u64 size = ALIGN_UP((u64)seg.size, SZ_16K);

        switch (i) {
            case 0:
                remap = t6030_dcpext_text_remap;
                break;
            case 1:
                remap = t6030_dcpext_data_remap;
                break;
            case 2:
                remap = seg.phys; /* the OS log runs at its physical address */
                break;
            default:
                remap = t6030_dcpext_scratch_remap[n];
                break;
        }

        if (seg.unk != t6030_dcpext_seg_flags[i] || seg.remap != remap || !seg.size ||
            (seg.phys & (SZ_16K - 1)) || seg.phys < dram_base || size > dram_size ||
            seg.phys - dram_base > dram_size - size)
            bail("ADT: J514S DCPEXT%u: unexpected segment %u: PA 0x%lx remap 0x%lx size 0x%x "
                 "flags 0x%x\n",
                 n, i, seg.phys, seg.remap, seg.size, seg.unk);

        for (unsigned int j = 0; j < i; j++) {
            struct adt_segment_ranges prev;

            memcpy(&prev, &segs[j], sizeof(prev));
            if (ranges_overlap(seg.phys, size, prev.phys, ALIGN_UP((u64)prev.size, SZ_16K)))
                bail("ADT: J514S DCPEXT%u: segments %u and %u overlap\n", n, j, i);
        }

        /* TEXT is the panel's image and shares its reservation. */
        snprintf(name, sizeof(name), "asc-firmware@%lx", seg.phys);
        if (!dt_t6030_reservation_matches(name, seg.phys, size))
            bail("FDT: J514S DCPEXT%u: conflicting reservation %s\n", n, name);
    }

    int cmap = adt_path_offset(adt, "/chosen/carveout-memory-map");
    for (unsigned int i = 0; i < 3; i++) {
        char prop[24];
        u64 region[2];

        snprintf(prop, sizeof(prop), "region-id-%u", t6030_dcpext_table_regions[n][i]);
        if (cmap < 0 || ADT_GETPROP_ARRAY(adt, cmap, prop, region) != sizeof(region) ||
            !region[1] || (region[0] | region[1]) & (SZ_16K - 1) || region[0] < dram_base ||
            region[1] > dram_size || region[0] - dram_base > dram_size - region[1])
            bail("ADT: J514S DCPEXT%u: no DART table storage %s\n", n, prop);
    }

    /* The image is the panel's: only hand over what the panel's handoff qualified. */
    const char *uuid = adt_getprop(adt, nub, "uuid", &len);
    if (!uuid || !len || len > 64 || strnlen(uuid, len) != 36)
        bail("ADT: J514S DCPEXT%u: no firmware UUID\n", n);
    int dcp = fdt_path_offset(dt, "dcp");
    int panel_len = 0;
    const char *panel = dcp < 0 ? NULL : fdt_getprop(dt, dcp, "apple,firmware-uuid", &panel_len);
    if (!panel || panel_len != 37)
        bail("FDT: J514S DCPEXT%u: the internal display firmware was not handed over\n", n);
    if (strncmp(uuid, panel, 36) || panel[36])
        bail("FDT: J514S DCPEXT%u: firmware %.36s is not the panel's %s\n", n, uuid, panel);

    memcpy(uuid_out, panel, 37);
    return 0;
}

/* Reserve the DART table storage that lies in usable RAM. */
static int dt_t6030_dcpext_reserve_tables(unsigned int n)
{
    int cmap = adt_path_offset(adt, "/chosen/carveout-memory-map");
    u64 ram = cur_boot_args.phys_base, ram_size = cur_boot_args.mem_size;

    for (unsigned int i = 0; i < 3; i++) {
        char prop[24], name[40];
        u64 region[2];

        snprintf(prop, sizeof(prop), "region-id-%u", t6030_dcpext_table_regions[n][i]);
        if (ADT_GETPROP_ARRAY(adt, cmap, prop, region) != sizeof(region))
            return -1;

        u64 size = ALIGN_UP(region[1], SZ_16K);
        if (!ranges_overlap(region[0], size, ram, ram_size))
            continue;

        snprintf(name, sizeof(name), "dart-tables@%lx", region[0]);
        if (dt_get_or_add_reserved_mem(name, "apple,dart-mem", true, region[0], size) < 0)
            return -1;
    }

    return 0;
}

/*
 * Enable the controller's Type-C display routes, then the controller. DCPEXT0
 * drives the built-in HDMI port instead: a fixed output without routes.
 */
static int dt_t6030_dcpext_enable(const char *alias)
{
    int node = fdt_path_offset(dt, alias);
    if (node < 0)
        return -1;

    int routes = fdt_subnode_offset(dt, node, "typec-routes");
    if (routes < 0 && routes != -FDT_ERR_NOTFOUND)
        return -1;

    int route;
    if (routes >= 0)
        fdt_for_each_subnode(route, dt, routes)
        {
            int len = 0;
            const char *status = fdt_getprop(dt, route, "status", &len);
            if (!status) {
                if (len == -FDT_ERR_NOTFOUND)
                    continue;
                return len;
            }
            /* Preserve unavailable and malformed route policy from the DT. */
            if (len != sizeof("disabled") || memcmp(status, "disabled", len))
                continue;
            if (fdt_setprop_string(dt, route, "status", "okay"))
                return -1;
        }
    if (routes >= 0 && route != -FDT_ERR_NOTFOUND)
        return route;

    node = fdt_path_offset(dt, alias);
    if (node < 0 || fdt_setprop_string(dt, node, "status", "okay"))
        return -1;

    return 0;
}

static int dt_set_t6030_dcpext(unsigned int n)
{
    char alias[16], nub_path[48], uuid[40];

    if (n >= 2)
        return -1;

    snprintf(alias, sizeof(alias), "dcpext%u", n);
    if (!fdt_get_alias(dt, alias))
        return 0; /* not described by this device tree */

    int node = fdt_path_offset(dt, alias);
    if (node < 0)
        return -1;
    int status_len = 0;
    const char *status = fdt_getprop(dt, node, "status", &status_len);
    if (status && status_len == sizeof("okay") && !memcmp(status, "okay", status_len)) {
        printf("FDT: J514S DCPEXT%u already enabled; leaving it alone\n", n);
        return 0;
    }
    if (status && (status_len != sizeof("disabled") || memcmp(status, "disabled", status_len)))
        return -1;
    if (!status && status_len != -FDT_ERR_NOTFOUND)
        return status_len;

    snprintf(nub_path, sizeof(nub_path), "/arm-io/%s/iop-%s-nub", alias, alias);
    if (dt_t6030_dcpext_validate(n, nub_path, uuid))
        return -1;

    /* Everything validated: from here on only FDT updates. */
    if (dt_t6030_dcpext_reserve_tables(n) ||
        dt_reserve_asc_firmware(nub_path, NULL, alias, true, 0) || dt_set_dcp_firmware(alias)) {
        printf("FDT: J514S DCPEXT%u: cannot reserve the firmware\n", n);
        return -1;
    }

    node = fdt_path_offset(dt, alias);
    if (node < 0 || fdt_setprop_string(dt, node, "apple,firmware-uuid", uuid) ||
        dt_t6030_dcpext_enable(alias)) {
        printf("FDT: J514S DCPEXT%u: cannot publish the controller\n", n);
        return -1;
    }

    printf("FDT: J514S DCPEXT%u firmware %s handed over\n", n, uuid);
    return 0;
}

/* Native handoffs publish a complete dependency group or leave the live DT
 * byte-for-byte unchanged. No hardware is changed by these callbacks. */
static int dt_t6030_panel(unsigned int unused)
{
    (void)unused;
    /* The frontend mapping check replaces this with its own result. */
    snprintf(t6030_display_handoff, sizeof(t6030_display_handoff), "DCP firmware handoff refused");
    return dt_set_t6030_dcp_handoff();
}

/* The native path of the matched J514S development DT: the panel, then each external controller. */
static void dt_set_j514s_native(void)
{
    /* The panel step replaces this as it starts. */
    snprintf(t6030_display_handoff, sizeof(t6030_display_handoff),
             "no memory for the handoff transaction");
    if (dt_display_transaction(dt_t6030_panel, 0)) {
        printf("FDT: J514S native handoff refused; keeping the boot framebuffer\n");
        /* The refused transaction discarded its edits, its result with them. */
        int chosen = fdt_path_offset(dt, "/chosen");
        if (chosen < 0 ||
            fdt_setprop_string(dt, chosen, "aurora,j514s-display-handoff", t6030_display_handoff))
            printf("FDT: cannot record the J514S display handoff result\n");
        return;
    }
    for (unsigned int n = 0; n < 2; n++)
        if (dt_display_transaction(dt_set_t6030_dcpext, n))
            printf("FDT: J514S DCPEXT%u handoff refused\n", n);
}

struct j713_display_maps {
    const struct adt_segment_ranges *segments;
    u32 count;
    u64 bytes[32];
    u64 fb_base, fb_size; /* the retained framebuffer a stream may also map; none when 0 */
};

static int j713_display_page(u64 iova, u64 physical, void *opaque)
{
    struct j713_display_maps *maps = opaque;
    for (u32 i = 0; i < maps->count; i++) {
        const struct adt_segment_ranges *seg = &maps->segments[i];
        u64 start = seg->remap & ((1ULL << 36) - 1);
        u64 size = ALIGN_UP((u64)seg->size, SZ_16K);
        if (seg->unk != 2 || iova < start || iova - start >= size)
            continue;
        if ((seg->remap >> 36) != 0x10 || physical != seg->phys + iova - start)
            return -1;
        maps->bytes[i] += SZ_16K;
        return 0;
    }
    if (physical >= maps->fb_base && physical - maps->fb_base < maps->fb_size)
        return 0;
    return -1; /* Never drop an inherited mapping that we cannot describe. */
}

/*
 * Describe the display frontend's inherited mappings: SID0 (disp0) and SID16 (PIODMA) of the
 * display DART. With a panel SID0 maps two DCP segments, and the devices are enabled. With an
 * HDMI DCP (hdmi) SID0 maps one segment and may still map pages of the retained framebuffer
 * (/vram), which disp0 is given as a "framebuffer" region; the devices are left as the tree
 * has them, and a tree that already has frontend reservations is not changed.
 */
static int dt_set_j713_display_maps(const struct adt_segment_ranges *segments, u32 count,
                                    u64 dram_start, u64 dram_size, bool hdmi)
{
    const char *piodma_alias = fdt_get_alias(dt, "disp0-piodma") ? "disp0-piodma" : "disp0_piodma";
    const char *aliases[] = {"disp0", piodma_alias};
    const u8 streams[] = {0, 16};
    struct j713_display_maps maps[2] = {
        {.segments = segments, .count = count},
        {.segments = segments, .count = count},
    };
    u32 phandles[2];

    if (hdmi) {
        for (u32 n = 0; n < ARRAY_SIZE(aliases); n++) {
            int frontend = fdt_path_offset(dt, aliases[n]);
            if (frontend >= 0 && (fdt_getprop(dt, frontend, "memory-region", NULL) ||
                                  fdt_getprop(dt, frontend, "memory-region-names", NULL)))
                return -1;
        }
        int vram_path[8];
        if (adt_path_offset_trace(adt, "/vram", vram_path) < 0 ||
            adt_get_reg(adt, vram_path, "reg", 0, &maps[0].fb_base, &maps[0].fb_size) < 0 ||
            !maps[0].fb_size || (maps[0].fb_base | maps[0].fb_size) & (SZ_16K - 1))
            return -1;
    }

    /* Read the inherited tables without enabling or resetting the streams. */
    int dart_path[8];
    u64 dart_base, dart_size;
    if (adt_path_offset_trace(adt, "/arm-io/dart-disp0", dart_path) < 0 ||
        adt_get_reg(adt, dart_path, "reg", 0, &dart_base, &dart_size) < 0 || !dart_base ||
        (dart_base & (sizeof(u32) - 1)) || !dart_size || dart_size > UINT64_MAX - dart_base)
        return -1;

    for (u32 n = 0; n < 2; n++) {
        if (dart_walk_locked_t8110(dart_base, dart_size, streams[n], dram_start, dram_size,
                                   j713_display_page, &maps[n]))
            return -1;
        u32 regions = 0;
        for (u32 i = 0; i < count; i++) {
            if (!maps[n].bytes[i])
                continue;
            if (maps[n].bytes[i] != ALIGN_UP((u64)segments[i].size, SZ_16K))
                return -1;
            regions++;
        }
        if (regions != (n == 0 && !hdmi ? 2 : 1))
            return -1;
    }

    /* Publish only after every inherited PTE passed the physical/IOVA check. */
    for (u32 n = 0; n < 2; n++) {
        int node = fdt_path_offset(dt, aliases[n]);
        if (node < 0)
            return -1;
        phandles[n] = fdt_get_phandle(dt, node);
        if (!phandles[n]) {
            if (fdt_generate_phandle(dt, &phandles[n]) ||
                fdt_setprop_u32(dt, node, "phandle", phandles[n]))
                return -1;
        }
    }
    /* The display binding names only the first region: the retained framebuffer. */
    if (hdmi) {
        char name[64];
        snprintf(name, sizeof(name), "framebuffer@%lx", maps[0].fb_base);
        int node = dt_get_or_add_reserved_mem(name, "apple,asc-mem", true, maps[0].fb_base,
                                              maps[0].fb_size);
        if (node < 0 || dt_device_add_mem_region("disp0", fdt_get_phandle(dt, node), "framebuffer"))
            return -1;
    }
    for (u32 i = 0; i < count; i++) {
        if (!maps[0].bytes[i] && !maps[1].bytes[i])
            continue;
        char name[64];
        snprintf(name, sizeof(name), "asc-firmware@%lx", segments[i].phys);
        u64 size = ALIGN_UP((u64)segments[i].size, SZ_16K);
        int node = dt_get_or_add_reserved_mem(name, "apple,asc-mem", true, segments[i].phys, size);
        if (node < 0)
            return -1;
        u32 phandle = fdt_get_phandle(dt, node);
        for (u32 n = 0; n < 2; n++) {
            if (maps[n].bytes[i] &&
                dt_device_set_reserved_mem(node, name, phandles[n], segments[i].remap, size))
                return -1;
        }
        for (u32 n = 0; n < 2; n++) {
            if (maps[n].bytes[i] && dt_device_add_mem_region(aliases[n], phandle, NULL))
                return -1;
        }
    }
    if (hdmi) {
        printf("FDT: M4 HDMI DISP0 SID0/SID16 mappings and framebuffer [0x%lx, +0x%lx) "
               "published\n",
               maps[0].fb_base, maps[0].fb_size);
        return 0;
    }
    int piodma = fdt_path_offset(dt, piodma_alias);
    int dart = dt_get_iommu_node(piodma, 0);
    if (dart < 0 || fdt_setprop_string(dt, dart, "status", "okay"))
        return -1;
    piodma = fdt_path_offset(dt, piodma_alias);
    if (fdt_setprop_empty(dt, piodma, "apple,j713-inherited-mappings"))
        return -1;
    if (fdt_setprop_string(dt, piodma, "status", "okay"))
        return -1;
    printf("FDT: M4 DISP0 SID0/SID16 mappings preserved; PIODMA enabled\n");
    int dcp = fdt_path_offset(dt, "dcp");
    if (dcp >= 0 && fdt_getprop(dt, dcp, "apple,j713-native-scanout", NULL)) {
        int display = fdt_path_offset(dt, "disp0");
        if (display < 0 ||
            (fdt_node_check_compatible(dt, display, "apple,t8132-display-diagnostics") &&
             fdt_node_check_compatible(dt, display, "apple,t8132-display-subsystem")))
            return -1;
        if (fdt_setprop_empty(dt, display, "apple,j713-inherited-mappings") ||
            fdt_setprop_string(dt, display, "status", "okay"))
            return -1;
        printf("FDT: M4 native scanout diagnostic enabled with preserved SID0 mappings\n");
    }
    return 0;
}

/*
 * T8152 internal display handoff for Linux's DCP driver, on every T8152 tree whose "dcp" alias is
 * an apple,t8152-dcp node (the J804's). If any check or later step fails, nothing is published
 * (the tree is edited in a dt_display_transaction()) and the display nodes stay disabled (the
 * panel keeps the simple-framebuffer). A tree with the apple,t8152-dcp-iboot contract (J873g) is
 * not a target.
 *
 * iBoot leaves the DCP running with its firmware mapped through locked DART tables. The ADT
 * iop-dcp-nub segment-ranges give each segment's physical address and, in "remap", its DVA in the
 * DARTs' 1 TiB window, except __OS_LOG (flags 0xa), whose remap repeats the physical address. Every
 * dart-dcp DCP-stream page and every dart-disp0 SID 0 / SID 16 page is checked against those
 * segments before anything is published: dcp gets one reserved region per segment, display (SID 0)
 * and disp0_piodma (SID 16) get the flags-2 segments their tables map, with iommu-addresses. The
 * coprocessor and both DARTs are found by their ADT reg.
 *
 * The DCP stays as iBoot started it, so apple,dcp-rtkit-running stays absent:
 * dt_set_dcp_state_t8152() publishes it only for a DCP aura itself started.
 */
/* The DCP's stream on dart-dcp. */
#define T8152_DCP_SID 23
/* remap[63:36]: the DARTs' 1 TiB DVA window (0x10 << 36) the firmware segments run in. */
#define T8152_DCP_DVA_SHIFT  36
#define T8152_DCP_DVA_WINDOW 0x10

static int t8152_dcp_page(u64 iova, u64 physical, void *opaque)
{
    struct j713_display_maps *maps = opaque;
    for (u32 i = 0; i < maps->count; i++) {
        const struct adt_segment_ranges *seg = &maps->segments[i];
        u64 start = seg->remap & ((1ULL << T8152_DCP_DVA_SHIFT) - 1);
        u64 size = ALIGN_UP((u64)seg->size, SZ_16K);
        if (seg->unk == 0xa || iova < start || iova - start >= size)
            continue;
        if ((seg->remap >> T8152_DCP_DVA_SHIFT) != T8152_DCP_DVA_WINDOW ||
            physical != seg->phys + iova - start)
            return -1;
        maps->bytes[i] += SZ_16K;
        return 0;
    }
    return -1;
}

/* The register window of an ADT DART, by its reg; -1 when the ADT has none. */
static int t8152_dcp_dart(const char *path, u64 *base, u64 *size)
{
    int trace[8];

    if (adt_path_offset_trace(adt, path, trace) < 0 ||
        adt_get_reg(adt, trace, "reg", 0, base, size) < 0 || !*base || !*size)
        return -1;
    return 0;
}

static int dt_set_status_okay_iommu(const char *alias)
{
    int node = fdt_path_offset(dt, alias);
    int dart = node < 0 ? -1 : dt_get_iommu_node(node, 0);
    if (dart < 0 || fdt_setprop_string(dt, dart, "status", "okay"))
        return -1;
    node = fdt_path_offset(dt, alias);
    if (node < 0 || fdt_setprop_string(dt, node, "status", "okay"))
        return -1;
    return 0;
}

static int dt_t8152_dram(u64 *dram, u64 *size);

/*
 * Every firmware segment whole inside DRAM [dram_start, dram_start + dram_size), 16K-aligned at
 * both its physical and its remap address, with neither end wrapping. Returns the index of the
 * first segment that is not, or -1 when all are.
 */
static int t8152_dcp_bad_segment(const struct adt_segment_ranges *segments, u32 count,
                                 u64 dram_start, u64 dram_size)
{
    for (u32 i = 0; i < count; i++) {
        u64 phys = segments[i].phys, remap = segments[i].remap;
        u64 size = ALIGN_UP((u64)segments[i].size, SZ_16K);
        if (!size || (phys | remap) & (SZ_16K - 1) || phys > UINT64_MAX - size ||
            remap > UINT64_MAX - size || phys < dram_start || size > dram_size ||
            phys - dram_start > dram_size - size)
            return i;
    }
    return -1;
}

/* Runs in dt_display_transaction(): a failure at any step discards every edit it made. */
static int dt_set_t8152_dcp_handoff_one(unsigned int unused)
{
    (void)unused;
    int nub = adt_path_offset(adt, "/arm-io/dcp/iop-dcp-nub");
    u64 dram_start, dram_size;
    u32 len;
    if (nub < 0)
        bail("FDT: T8152 DCP: missing ADT nub\n");
    /* Exact u64 dram-base and dram-size, non-zero, not wrapping. */
    if (dt_t8152_dram(&dram_start, &dram_size))
        return -1;
    const struct adt_segment_ranges *segments = adt_getprop(adt, nub, "segment-ranges", &len);
    if (!segments || !len || len % sizeof(*segments) || len / sizeof(*segments) > 32)
        bail("FDT: T8152 DCP: invalid segment-ranges\n");
    u32 count = len / sizeof(*segments);
    int bad = t8152_dcp_bad_segment(segments, count, dram_start, dram_size);
    if (bad >= 0)
        bail("FDT: T8152 DCP: invalid segment %d\n", bad);

    u64 dart_dcp, dart_dcp_size, dart_disp0, dart_disp0_size;
    if (t8152_dcp_dart("/arm-io/dart-dcp", &dart_dcp, &dart_dcp_size) ||
        t8152_dcp_dart("/arm-io/dart-disp0", &dart_disp0, &dart_disp0_size))
        bail("FDT: T8152 DCP: no ADT reg for dart-dcp or dart-disp0\n");

    asc_dev_t *asc = asc_init("/arm-io/dcp");
    bool running = asc && asc_cpu_running(asc);
    asc_free(asc);
    if (!running)
        bail("FDT: T8152 DCP: coprocessor is not running\n");

    /* Every page the running firmware maps must belong to a segment. */
    struct j713_display_maps dcpmap = {.segments = segments, .count = count};
    if (dart_walk_locked_t8110(dart_dcp, dart_dcp_size, T8152_DCP_SID, dram_start, dram_size,
                               t8152_dcp_page, &dcpmap))
        bail("FDT: T8152 DCP: dart-dcp SID %u maps outside the firmware segments\n", T8152_DCP_SID);

    const char *piodma_alias = kboot_t8142_disp0_piodma_alias(dt);
    if (!piodma_alias)
        bail("FDT: T8152 DCP: no disp0-piodma alias\n");

    const char *aliases[] = {"disp0", piodma_alias};
    const u8 streams[] = {0, 16};
    struct j713_display_maps maps[2] = {
        {.segments = segments, .count = count},
        {.segments = segments, .count = count},
    };
    for (u32 n = 0; n < 2; n++) {
        if (dart_walk_locked_t8110(dart_disp0, dart_disp0_size, streams[n], dram_start, dram_size,
                                   j713_display_page, &maps[n]))
            bail("FDT: T8152 DCP: dart-disp0 SID %u maps outside the firmware segments\n",
                 streams[n]);
        for (u32 i = 0; i < count; i++)
            if (maps[n].bytes[i] && maps[n].bytes[i] != ALIGN_UP((u64)segments[i].size, SZ_16K))
                bail("FDT: T8152 DCP: SID %u maps segment %u partially\n", streams[n], i);
    }

    enum fw_version fw = firmware_os_components();
    if (fw == V_UNKNOWN || !fw_versions[fw].num_length)
        bail("FDT: T8152 DCP: unknown OS firmware version (%s)\n", os_firmware.iboot);
    const struct fw_version_info *ver = &fw_versions[fw];

    const char *uuid = adt_getprop(adt, nub, "uuid", &len);
    int dcp = fdt_path_offset(dt, "dcp");
    if (!uuid || len != 37 || uuid[len - 1] || dcp < 0 ||
        fdt_setprop_string(dt, dcp, "apple,firmware-uuid", uuid))
        bail("FDT: T8152 DCP: cannot publish the firmware UUID\n");
    dcp = fdt_path_offset(dt, "dcp");
    if (dcp < 0 || firmware_set_fdt(dt, dcp, "apple,firmware-version", ver))
        bail("FDT: T8152 DCP: cannot publish the firmware version\n");
    dcp = fdt_path_offset(dt, "dcp");
    if (dcp < 0 || firmware_set_fdt(dt, dcp, "apple,firmware-compat", ver))
        bail("FDT: T8152 DCP: cannot publish the firmware compat\n");

    if (dt_reserve_asc_firmware("/arm-io/dcp/iop-dcp-nub", NULL, "dcp", true, 0))
        bail("FDT: T8152 DCP: firmware reservation failed\n");

    u32 phandles[2];
    for (u32 n = 0; n < 2; n++) {
        int node = fdt_path_offset(dt, aliases[n]);
        if (node < 0)
            bail("FDT: T8152 DCP: no %s alias\n", aliases[n]);
        phandles[n] = fdt_get_phandle(dt, node);
        if (!phandles[n] && (fdt_generate_phandle(dt, &phandles[n]) ||
                             fdt_setprop_u32(dt, node, "phandle", phandles[n])))
            bail("FDT: T8152 DCP: no phandle for %s\n", aliases[n]);
    }
    for (u32 i = 0; i < count; i++) {
        if (!maps[0].bytes[i] && !maps[1].bytes[i])
            continue;
        char name[64];
        snprintf(name, sizeof(name), "asc-firmware@%lx", segments[i].phys);
        u64 size = ALIGN_UP((u64)segments[i].size, SZ_16K);
        int node = dt_get_or_add_reserved_mem(name, "apple,asc-mem", true, segments[i].phys, size);
        if (node < 0)
            return -1;
        u32 phandle = fdt_get_phandle(dt, node);
        for (u32 n = 0; n < 2; n++) {
            if (!maps[n].bytes[i])
                continue;
            node = fdt_subnode_offset(dt, fdt_path_offset(dt, "/reserved-memory"), name);
            if (node < 0 ||
                dt_device_set_reserved_mem(node, name, phandles[n], segments[i].remap, size) ||
                dt_device_add_mem_region(aliases[n], phandle, NULL))
                return -1;
        }
    }

    if (dt_set_status_okay_iommu("dcp") || dt_set_status_okay_iommu("disp0") ||
        dt_set_status_okay_iommu(piodma_alias))
        bail("FDT: T8152 DCP: could not enable the display nodes\n");
    printf("FDT: T8152 DCP handoff published (%u segments, firmware %s, compat %s)\n", count, uuid,
           ver->string);
    return 0;
}

/* The hardware selects the handoff: a "dcp" alias naming an apple,t8152-dcp node. */
static int dt_set_t8152_dcp_handoff(void)
{
    int dcp = fdt_path_offset(dt, "dcp");
    if (dcp < 0 || fdt_node_check_compatible(dt, dcp, "apple,t8152-dcp"))
        return 0;
    return dt_display_transaction(dt_set_t8152_dcp_handoff_one, 0);
}

/* The display transaction callback takes an index; handoff runs single-threaded. */
static struct {
    const struct adt_segment_ranges *segments;
    u32 count;
    u64 dram_start;
    u64 dram_size;
} hdmi_display_maps;

static int dt_set_hdmi_display_maps(unsigned int index)
{
    (void)index;
    return dt_set_j713_display_maps(hdmi_display_maps.segments, hdmi_display_maps.count,
                                    hdmi_display_maps.dram_start, hdmi_display_maps.dram_size,
                                    true);
}

static int dt_set_dcp_fw27_clocks(const char *alias, const char *adt_engine);

/*
 * Firmware 27 DCPs are given their firmware clocks by the OS: the one rule by which dcp's are
 * published (dt_set_dcp_fw27_clocks()) and the external processors' handoff is chosen.
 *
 * This is a release test because no ADT property separates the two interfaces: on the 26.5.1
 * J713 and 26.6.2 J773 ADTs the external processors already run dcp's uuid and share its __TEXT
 * (same address and size), as on 27.2, yet they take the firmware-ready path there. Any firmware
 * 27 boot takes this path and publishes each processor with its own uuid, firmware-version and
 * memory; the kernel decides which releases it drives, and such a boot never gets the 26.6.2
 * ready marker.
 */
static bool dt_dcp_fw_clocks(void)
{
    return os_firmware.version >= V27_0;
}

/*
 * The internal DCP's handoff marker, the counterpart of each external DCP's: the kernel can key
 * the adoption of its inherited display DARTs on it instead of on a firmware version. It is
 * withdrawn before anything else in the handoff, so no early exit leaves a marker that this pass
 * did not earn. Failures only leave the kernel gate closed: they never fail the handoff.
 */
AURA_XTEXT static void dt_clear_m4_dcp_ready(void)
{
    int dcp_node = fdt_path_offset(dt, "dcp");
    int ret = dcp_node < 0 ? 0 : fdt_delprop(dt, dcp_node, T8132_DCP_READY);

    if (ret && ret != -FDT_ERR_NOTFOUND)
        printf("FDT: cannot clear the M4 DCP firmware marker; kernel display DART gate may be "
               "stale\n");
}

/*
 * Publish the firmware-27 clocks with the inherited display maps, and say whether THIS pass
 * published them: a property the tree already carried, or a failed publication, does not count.
 */
AURA_XTEXT static bool dt_publish_m4_dcp_fw27_clocks(bool maps)
{
    if (!maps)
        return false;
    int dcp_node = fdt_path_offset(dt, "dcp");
    bool had = dcp_node >= 0 && fdt_getprop(dt, dcp_node, "apple,clock-ids", NULL);
    if (dt_set_dcp_fw27_clocks("dcp", "/arm-io/disp0")) {
        printf("FDT: M4 DCP firmware clocks not published\n");
        return false;
    }
    dcp_node = fdt_path_offset(dt, "dcp");
    return !had && dcp_node >= 0 && fdt_getprop(dt, dcp_node, "apple,clock-ids", NULL);
}

/*
 * Mark the internal DCP ready, once its firmware memory is reserved. Firmware 27 also needs the
 * inherited display maps and the clocks this pass published (adopted without them it faults on
 * its DART).
 */
AURA_XTEXT static void dt_mark_m4_dcp_ready(bool fw27_clocks)
{
    int dcp_node = fdt_path_offset(dt, "dcp");

    if (dt_dcp_fw_clocks() && !fw27_clocks)
        printf("FDT: M4 DCP firmware not marked ready; kernel display DART gate remains closed\n");
    else if (dcp_node < 0 || fdt_setprop_u32(dt, dcp_node, T8132_DCP_READY, 1))
        printf("FDT: cannot publish the M4 DCP firmware marker; kernel display DART gate remains "
               "closed\n");
    else
        printf("FDT: M4 DCP firmware marked ready for display DART adoption\n");
}

/* A headless T8132's fixed HDMI port: the tree's DCP connector says HDMI-A. */
static bool dt_dcp_is_hdmi(int dcp_node)
{
    int len;
    const char *type = fdt_getprop(dt, dcp_node, "apple,connector-type", &len);
    return type && len == sizeof("HDMI-A") && !memcmp(type, "HDMI-A", len);
}

/* The tree names the display PIODMA device (either alias spelling) and the node exists. */
static bool dt_has_piodma_alias(void)
{
    const char *path = fdt_get_alias(dt, "disp0-piodma");
    if (!path)
        path = fdt_get_alias(dt, "disp0_piodma");
    return path && fdt_path_offset(dt, path) >= 0;
}

/* Publish inherited DCP mappings only when its DT connector agrees with the ADT route. */
static int dt_set_m4_dcp_handoff(enum dcp_internal *internal)
{
    *internal = DCP_INTERNAL_NONE;
    int dcp_node = fdt_path_offset(dt, "dcp");
    if (dcp_node < 0)
        return 0; /* Older DT with simple-framebuffer only. */
    dt_clear_m4_dcp_ready();
    if (fdt_node_check_compatible(dt, dcp_node, "apple,t8132-dcp"))
        bail("FDT: unsupported native DCP handoff target\n");

    bool hdmi = dt_dcp_is_hdmi(dcp_node);
    int disp0 = adt_path_offset(adt, "/arm-io/disp0");
    bool external = disp0 >= 0 && adt_getprop(adt, disp0, "external", NULL);
    if (!hdmi && external) {
        *internal = DCP_INTERNAL_NO_PANEL;
        bail("FDT: no internal panel, no native DCP handoff\n");
    }
    if (disp0 < 0 || hdmi != external)
        bail("FDT: device tree and ADT disagree about the native DCP output\n");

    /*
     * Firmware 27 drives the HDMI port from the external processors (dt_set_dcpext_handoff()),
     * chosen by the one firmware-27 rule (dt_dcp_fw_clocks()); the main DCP drives it only on
     * older firmware. The tree is left as it is for the external handoff.
     */
    if (hdmi && dt_dcp_fw_clocks()) {
        *internal = DCP_INTERNAL_NO_PANEL;
        printf("FDT: HDMI DCP on firmware 27: deferring to the external processors\n");
        return 0;
    }
    /* The main-DCP route is for firmware positively known to be older than 27. */
    if (hdmi && os_firmware.version == V_UNKNOWN)
        bail("FDT: HDMI DCP on unrecognized firmware, no native DCP handoff\n");

    if (hdmi && fdt_getprop(dt, dcp_node, "memory-region", NULL))
        bail("FDT: HDMI DCP already has memory-region in the tree, no native DCP handoff\n");

    int nub = adt_path_offset(adt, "/arm-io/dcp/iop-dcp-nub");
    if (nub < 0)
        bail("ADT: missing M4 DCP firmware metadata\n");

    u32 len;
    const struct adt_segment_ranges *segments = adt_getprop(adt, nub, "segment-ranges", &len);
    if (!segments || !len || len % sizeof(*segments) || len / sizeof(*segments) > 32)
        bail("ADT: invalid M4 DCP firmware segment list\n");
    u32 count = len / sizeof(*segments);

    /* Firmware carveouts are outside the OS-usable boot-args interval. */
    int chosen = adt_path_offset(adt, "/chosen");
    u64 dram_start, dram_size;
    if (chosen < 0 || ADT_GETPROP(adt, chosen, "dram-base", &dram_start) < 0 ||
        ADT_GETPROP(adt, chosen, "dram-size", &dram_size) < 0)
        bail("ADT: missing M4 physical DRAM bounds\n");
    u64 dram_end = dram_start + dram_size;
    if (!dram_size || dram_end <= dram_start)
        bail("ADT: invalid M4 DRAM bounds\n");

    /* Validate the entire list before mutating the FDT. Use remap addresses:
     * CPU-image offsets are not the addresses in the inherited DCP DART.
     */
    for (unsigned i = 0; i < len / sizeof(*segments); i++) {
        u64 size = ALIGN_UP((u64)segments[i].size, SZ_16K);
        if (!size || (segments[i].phys | segments[i].remap) & (SZ_16K - 1) ||
            segments[i].phys < dram_start || segments[i].phys + size < segments[i].phys ||
            segments[i].phys + size > dram_end || segments[i].remap + size < segments[i].remap)
            bail("ADT: invalid M4 DCP firmware segment %u\n", i);
    }

    const char *uuid = adt_getprop(adt, nub, "uuid", &len);
    if (!uuid || len != 37 || uuid[len - 1])
        bail("ADT: invalid M4 DCP firmware UUID\n");
    if (fdt_setprop_string(dt, dcp_node, "apple,firmware-uuid", uuid))
        bail("FDT: cannot publish M4 DCP firmware UUID\n");

    int ret = dt_set_dcp_firmware("dcp");
    if (ret)
        return ret;
    ret = dt_reserve_asc_firmware("/arm-io/dcp/iop-dcp-nub", NULL, "dcp", true, 0);
    if (ret)
        return ret;

    bool maps = false;
    dcp_node = fdt_path_offset(dt, "dcp");
    /* The panel's PIODMA stream, where the tree describes the PIODMA device (t8132-laptop.dtsi). */
    if (!hdmi && dt_has_piodma_alias()) {
        /*
         * The walk checks every inherited SID0/SID16 page against the segments of the image
         * the DCP runs and publishes nothing unless all of them match, so it needs no list of
         * firmware versions.
         */
        if (dt_set_j713_display_maps(segments, count, dram_start, dram_size, false))
            printf("FDT: M4 PIODMA handoff unqualified; retaining disabled device\n");
        else
            maps = true;
    }
    /* Fail-soft: without it the kernel only leaves the display frontend alone. */
    if (hdmi) {
        hdmi_display_maps.segments = segments;
        hdmi_display_maps.count = count;
        hdmi_display_maps.dram_start = dram_start;
        hdmi_display_maps.dram_size = dram_size;
        if (dt_display_transaction(dt_set_hdmi_display_maps, 0))
            printf("FDT: M4 HDMI display frontend regions refused; DCP mappings kept\n");
        else
            dt_mark_m4_dcp_ready(false);
    }

    /*
     * Firmware 27 is given its clocks by the OS (/arm-io/disp0 clock-ids); without them it
     * does not start, but the rest of the boot does. Nothing is published on 26.6.2.
     * The kernel admits a firmware-27 DCP on apple,clock-ids, so they go out only together
     * with the inherited display maps: a DCP adopted without them faults on its DART.
     */
    if (!hdmi)
        dt_mark_m4_dcp_ready(dt_publish_m4_dcp_fw27_clocks(maps));

    /* Complete: the maps, and the clocks firmware 27 needs (the kernel admits on them). */
    dcp_node = fdt_path_offset(dt, "dcp");
    if (!hdmi && maps &&
        (!dt_dcp_fw_clocks() ||
         (dcp_node >= 0 && fdt_getprop(dt, dcp_node, "apple,clock-ids", NULL))))
        *internal = DCP_INTERNAL_COMPLETE;

    printf("FDT: M4 DCP firmware mappings published%s; display device status unchanged\n",
           hdmi ? " (HDMI DCP, external disp0)" : "");
    return 0;
}

/*
 * Firmware 27 DCPs are given their firmware clocks by the OS: /arm-io/<engine> clock-ids index
 * /arm-io clock-frequencies from 256 (a zero rate is a real entry). Device trees written for
 * older firmware (M1/M2) list only the display clock. Publish the rest as fixed clocks named
 * firmware-<n> after it, with apple,clock-ids, when the node has no apple,clock-ids of its own.
 */
static int dt_set_dcp_fw27_clocks(const char *alias, const char *adt_engine)
{
    /* Copied: the alias string lives in the blob, which the node additions below move. */
    char path[64];
    const char *alias_path = fdt_get_alias(dt, alias);
    if (!alias_path || strlen(alias_path) >= sizeof(path))
        return 0;
    strcpy(path, alias_path);
    int node = fdt_path_offset(dt, path);
    if (node < 0 || !dt_dcp_fw_clocks() || fdt_getprop(dt, node, "apple,clock-ids", NULL))
        return 0;

    int disp = adt_path_offset(adt, adt_engine);
    int arm = adt_path_offset(adt, "/arm-io");
    u32 len = 0, flen = 0;
    const u8 *raw_ids = disp < 0 ? NULL : adt_getprop(adt, disp, "clock-ids", &len);
    const u8 *freq = arm < 0 ? NULL : adt_getprop(adt, arm, "clock-frequencies", &flen);
    /*
     * An empty list (every T602x disp0/dispext<n> on 27.2) says the firmware takes no provider
     * clocks. Publish it as such: without apple,clock-ids the kernel refuses a firmware-27 DCP.
     * The display clock the node already has stays its own.
     */
    if (raw_ids && !len) {
        int ret = fdt_setprop_empty(dt, node, "apple,clock-ids");
        if (!ret)
            printf("FDT: %s: no firmware clocks in %s; empty apple,clock-ids\n", alias, adt_engine);
        return ret;
    }
    u32 nclk = raw_ids ? len / sizeof(u32) : 0;
    if (!nclk || len % sizeof(u32) || nclk > 8 || !freq || flen % sizeof(u32)) {
        printf("FDT: %s: no firmware clocks in the ADT; left unchanged\n", alias);
        return 0;
    }

    /*
     * A tree written for older firmware has the display clock alone; one written for a
     * processor that only ever ran firmware-27-style interfaces (T8132) has no clocks at all.
     */
    int clen = 0;
    const fdt32_t *display = fdt_getprop(dt, node, "clocks", &clen);
    if ((display && clen != sizeof(fdt32_t)) || fdt_getprop(dt, node, "clock-names", NULL)) {
        printf("FDT: %s: unexpected clock properties; firmware clocks not published\n", alias);
        return 0;
    }

    fdt32_t clocks[9], ids[8];
    char names[9 * 12];
    u32 first = 0;
    int names_len = 0;
    if (display) {
        names_len = snprintf(names, sizeof(names), "display") + 1;
        clocks[0] = *display;
        first = 1;
    }
    for (u32 i = 0; i < nclk; i++) {
        u32 id, hz;
        memcpy(&id, raw_ids + i * sizeof(u32), sizeof(id));
        if (id < 256 || id - 256 >= flen / sizeof(u32)) {
            printf("FDT: %s: firmware clock %u out of range; not published\n", alias, id);
            return 0;
        }
        memcpy(&hz, freq + (id - 256) * sizeof(u32), sizeof(hz));

        char name[40];
        snprintf(name, sizeof(name), "clock-%s-firmware-%u", alias, id);
        int clk = fdt_subnode_offset(dt, 0, name);
        if (clk < 0)
            clk = fdt_add_subnode(dt, 0, name);
        if (clk < 0)
            return clk;
        u32 ph = fdt_get_phandle(dt, clk);
        if (!ph) {
            int ret = fdt_generate_phandle(dt, &ph);
            if (ret)
                return ret;
        }
        int ret = fdt_setprop_string(dt, clk, "compatible", "fixed-clock");
        ret = ret ?: fdt_setprop_u32(dt, clk, "#clock-cells", 0);
        ret = ret ?: fdt_setprop_u32(dt, clk, "clock-frequency", hz);
        ret = ret ?: fdt_setprop_u32(dt, clk, "phandle", ph);
        if (ret)
            return ret;
        clocks[i + first] = cpu_to_fdt32(ph);
        ids[i] = cpu_to_fdt32(id);
        names_len += snprintf(names + names_len, sizeof(names) - names_len, "firmware-%u", i) + 1;
    }

    node = fdt_path_offset(dt, path);
    if (node < 0)
        return node;
    int ret = fdt_setprop(dt, node, "clocks", clocks, (nclk + first) * sizeof(*clocks));
    node = fdt_path_offset(dt, path);
    ret = ret ?: fdt_setprop(dt, node, "clock-names", names, names_len);
    node = fdt_path_offset(dt, path);
    ret = ret ?: fdt_setprop(dt, node, "apple,clock-ids", ids, nclk * sizeof(*ids));
    if (!ret)
        printf("FDT: %s: %u firmware clocks published from %s\n", alias, nclk, adt_engine);
    return ret;
}

/*
 * Every display processor the tree names: dcp runs /arm-io/disp0 and dcpext<n> runs
 * /arm-io/dispext<n>; a tree with one external processor calls it dcpext (dispext0).
 */
static void dt_set_dcp_fw27_clocks_all(void)
{
    if (dt_set_dcp_fw27_clocks("dcp", "/arm-io/disp0"))
        printf("FDT: dcp: publishing the firmware clocks failed\n");
    for (size_t n = 0; n < ARRAY_SIZE(dcpext_aliases); n++) {
        char engine[24];
        snprintf(engine, sizeof(engine), "/arm-io/dispext%u", n ? (unsigned)(n - 1) : 0);
        if (dt_set_dcp_fw27_clocks(dcpext_aliases[n], engine))
            printf("FDT: %s: publishing the firmware clocks failed\n", dcpext_aliases[n]);
    }
}

static bool fw_log_overlaps(u64 a, u64 size, u64 b, u64 bytes)
{
    return size && bytes && a < b + bytes && b < a + size;
}

/*
 * The os-log nodes this pass added. Two logs can share a 16K page: the second then meets the
 * first one's node and grows it to cover both. Each __OS_LOG segment of the ADT adds at most one
 * node and a merge only removes, so the segment count bounds the entries. The record is fixed
 * storage, so the optional pass never allocates: an ADT that lists more segments than it holds
 * keeps every log as it was.
 */
#define FW_LOG_NAMED_MAX 256
static struct fw_log_extent {
    u64 base, size;
} fw_log_named[FW_LOG_NAMED_MAX];
static unsigned fw_log_named_count;

/* Whether /reserved-memory node @node, with the one reg entry @a+@s, is one this pass added */
static bool dt_fw_log_ours(int node, u64 a, u64 s, int len)
{
    char name[32];
    const char *have = fdt_get_name(dt, node, NULL);
    if (len != (int)(2 * sizeof(fdt64_t)) || !have)
        return false;
    snprintf(name, sizeof(name), "os-log@%lx", a);
    if (strcmp(have, name))
        return false;
    for (unsigned j = 0; j < fw_log_named_count; j++)
        if (fw_log_named[j].base == a && fw_log_named[j].size == s)
            return true;
    return false;
}

/*
 * Whether the firmware log [base, base + size) can be named no-map: 1 when an enabled
 * /reserved-memory node that is not reusable already holds all of it, 0 when it can be added,
 * 2 when it can be added by growing the os-log nodes this pass added that it overlaps to
 * [*lo, *hi), the extent that covers it and them, and -1 when it overlaps a reusable
 * /reserved-memory node, part of any other one, the OS's execute window, a live boot allocation
 * or a memory reservation other than the retained heap and image envelopes.
 */
static int dt_fw_log_check(u64 base, u64 size, u64 *lo, u64 *hi)
{
    int resv = fdt_path_offset(dt, "/reserved-memory"), node;
    bool ours = false;
    *lo = base;
    *hi = base + size;
    if (resv < 0)
        bail("FDT: no /reserved-memory for the firmware logs\n");
    fdt_for_each_subnode(node, dt, resv)
    {
        /* Linux reserves a node only when it is available: no status, or "okay" or "ok". */
        const char *status = fdt_stringlist_get(dt, node, "status", 0, NULL);
        if (status && strcmp(status, "okay") && strcmp(status, "ok"))
            continue;
        int len;
        const fdt64_t *reg = fdt_getprop(dt, node, "reg", &len);
        if (!reg)
            continue;
        if (len <= 0 || len % (2 * sizeof(*reg)))
            bail("FDT: reserved-memory/%s has a malformed reg\n", fdt_get_name(dt, node, NULL));
        /* The OS hands a reusable node's pages to its page allocator: it does not hold a log. */
        bool reusable = fdt_getprop(dt, node, "reusable", NULL);
        /* Linux reserves only a node's first reg entry; the others hold nothing. */
        u64 a = fdt64_ld(&reg[0]), s = fdt64_ld(&reg[1]);
        if (s > UINT64_MAX - a || !fw_log_overlaps(base, size, a, s))
            continue;
        if (reusable)
            bail("FDT: firmware log 0x%lx+0x%lx lies in reusable reserved-memory/%s\n", base, size,
                 fdt_get_name(dt, node, NULL));
        if (base >= a && size <= a + s - base)
            return 1;
        if (dt_fw_log_ours(node, a, s, len)) {
            *lo = a < *lo ? a : *lo;
            *hi = a + s > *hi ? a + s : *hi;
            ours = true;
            continue;
        }
        bail("FDT: firmware log 0x%lx+0x%lx straddles reserved-memory/%s\n", base, size,
             fdt_get_name(dt, node, NULL));
    }

    if (in_exec_window(base, size))
        bail("FDT: firmware log 0x%lx+0x%lx lies in the OS's execute window\n", base, size);
    u64 high_water = heapblock_high_water();
    if (high_water < cur_boot_args.top_of_kernel_data ||
        fw_log_overlaps(base, size, (u64)_base, (u64)_end - (u64)_base) ||
        (relocated_from && cur_boot_args.top_of_kernel_data > relocated_from &&
         fw_log_overlaps(base, size, relocated_from,
                         cur_boot_args.top_of_kernel_data - relocated_from)) ||
        fw_log_overlaps(base, size, cur_boot_args.top_of_kernel_data,
                        high_water - cur_boot_args.top_of_kernel_data))
        bail("FDT: firmware log 0x%lx+0x%lx overlaps a live boot allocation\n", base, size);

    for (int i = 0; i < fdt_num_mem_rsv(dt); i++) {
        u64 a, s;
        if (fdt_get_mem_rsv(dt, i, &a, &s) || s > UINT64_MAX - a)
            return -1;
        if (!fw_log_overlaps(base, size, a, s))
            continue;
        bool envelope = false;
        for (unsigned j = 0; j < retained_rsv_count; j++)
            envelope |= a == retained_rsv[j].base && s == retained_rsv[j].size;
        if (!envelope || base < a || size > a + s - base)
            bail("FDT: firmware log 0x%lx+0x%lx overlaps memory reservation 0x%lx+0x%lx\n", base,
                 size, a, s);
    }
    return ours ? 2 : 0;
}

static bool fw_log_inside(unsigned j, u64 lo, u64 hi)
{
    return fw_log_named[j].base >= lo && fw_log_named[j].base < hi &&
           fw_log_named[j].size <= hi - fw_log_named[j].base;
}

/*
 * Grow the lowest os-log node this pass added inside [lo, hi) to all of it, renamed to
 * os-log@<lo>, and remove the other ones it now covers. Nothing changes when the rename or the
 * reg fails.
 */
static int dt_fw_log_merge(u64 lo, u64 hi)
{
    int resv = fdt_path_offset(dt, "/reserved-memory"), keep = -1;
    if (resv < 0)
        return -1;
    for (unsigned j = 0; j < fw_log_named_count; j++)
        if (fw_log_inside(j, lo, hi) &&
            (keep < 0 || fw_log_named[j].base < fw_log_named[keep].base))
            keep = j;
    if (keep < 0)
        return -1;

    char name[32], old[32];
    snprintf(old, sizeof(old), "os-log@%lx", fw_log_named[keep].base);
    snprintf(name, sizeof(name), "os-log@%lx", lo);
    int node = fdt_subnode_offset(dt, resv, old);
    if (node < 0)
        return -1;
    if (lo != fw_log_named[keep].base) {
        if (fdt_subnode_offset(dt, resv, name) != -FDT_ERR_NOTFOUND)
            bail("FDT: reserved-memory/%s already exists: left as it was\n", name);
        if (fdt_set_name(dt, node, name))
            return -1;
    }
    fdt64_t reg[2] = {cpu_to_fdt64(lo), cpu_to_fdt64(hi - lo)};
    if (fdt_setprop(dt, node, "reg", reg, sizeof(reg))) {
        fdt_set_name(dt, node, old);
        return -1;
    }

    unsigned n = 0;
    for (unsigned j = 0; j < fw_log_named_count; j++) {
        if ((int)j == keep) {
            fw_log_named[n].base = lo;
            fw_log_named[n++].size = hi - lo;
            continue;
        }
        if (!fw_log_inside(j, lo, hi)) {
            fw_log_named[n++] = fw_log_named[j];
            continue;
        }
        /* Covered by the grown node now: a node left by a failed delete is only redundant. */
        snprintf(old, sizeof(old), "os-log@%lx", fw_log_named[j].base);
        resv = fdt_path_offset(dt, "/reserved-memory");
        node = resv < 0 ? resv : fdt_subnode_offset(dt, resv, old);
        if (node >= 0)
            fdt_del_node(dt, node);
    }
    fw_log_named_count = n;
    return 0;
}

/* Whether segment @idx of a "name;name;..." segment-names list is @want */
static bool adt_segment_named(const char *names, u32 len, u32 idx, const char *want)
{
    u32 i = 0;
    while (idx--) {
        while (i < len && names[i] && names[i] != ';')
            i++;
        if (i >= len || names[i] != ';')
            return false;
        i++;
    }
    size_t n = strlen(want);
    return i + n <= len && !memcmp(names + i, want, n) &&
           (i + n == len || names[i + n] == ';' || !names[i + n]);
}

/* The segments of ADT node @at that dt_reserve_fw_logs_of() considers: flags 0xa, __OS_LOG */
static u32 adt_count_fw_logs(int at)
{
    u32 len = 0, names_len = 0, n = 0;
    const struct adt_segment_ranges *seg = adt_getprop(adt, at, "segment-ranges", &len);
    const char *names = adt_getprop(adt, at, "segment-names", &names_len);
    if (!seg || !len || len % sizeof(*seg) || !names)
        return 0;
    for (u32 i = 0; i < len / sizeof(*seg); i++) {
        struct adt_segment_ranges r;
        memcpy(&r, &seg[i], sizeof(r));
        n += r.unk == 0xa && r.size && adt_segment_named(names, names_len, i, "__OS_LOG");
    }
    return n;
}

/* Name each __OS_LOG segment of ADT node @at no-map inside [ram_start, ram_end); counts what was
 * named, held or left. */
static void dt_reserve_fw_logs_of(int at, u64 owner, u64 owner_size, u64 ram_start, u64 ram_end,
                                  int count[3])
{
    u32 len = 0, names_len = 0;
    const struct adt_segment_ranges *seg = adt_getprop(adt, at, "segment-ranges", &len);
    const char *names = adt_getprop(adt, at, "segment-names", &names_len);
    if (!seg || !len || len % sizeof(*seg) || !names)
        return;
    for (u32 i = 0; i < len / sizeof(*seg); i++) {
        struct adt_segment_ranges r;
        memcpy(&r, &seg[i], sizeof(r));
        if (r.unk != 0xa || !r.size || !adt_segment_named(names, names_len, i, "__OS_LOG"))
            continue;
        if (r.phys > UINT64_MAX - r.size - (SZ_16K - 1))
            continue;
        u64 base = ALIGN_DOWN(r.phys, SZ_16K);
        u64 end = ALIGN_UP(r.phys + r.size, SZ_16K), size = end - base;
        if (base < owner || end > owner + owner_size) {
            printf("FDT: %s __OS_LOG 0x%lx+0x%x is outside RTBuddySeg: left unnamed\n",
                   adt_get_name(adt, at), r.phys, r.size);
            count[2]++;
            continue;
        }
        if (base < ram_start || end > ram_end) {
            printf("FDT: %s __OS_LOG 0x%lx+0x%x is outside OS RAM: left unnamed\n",
                   adt_get_name(adt, at), r.phys, r.size);
            count[2]++;
            continue;
        }
        u64 lo, hi;
        int held = dt_fw_log_check(base, size, &lo, &hi);
        if (held == 1 || held < 0) {
            count[held > 0 ? 1 : 2]++;
            continue;
        }
        /* It shares a 16K page with a log named before it: grow that one's node over both. */
        if (held == 2) {
            count[dt_fw_log_merge(lo, hi) ? 2 : 0]++;
            continue;
        }
        /* Never true: the pass checked that the record holds every __OS_LOG segment. */
        if (fw_log_named_count >= ARRAY_SIZE(fw_log_named)) {
            count[2]++;
            continue;
        }
        char name[32];
        snprintf(name, sizeof(name), "os-log@%lx", base);
        /* A node of that name the scan let pass (a disabled one) is not ours to rewrite. */
        int resv = fdt_path_offset(dt, "/reserved-memory");
        if (resv < 0 || fdt_subnode_offset(dt, resv, name) != -FDT_ERR_NOTFOUND) {
            printf("FDT: reserved-memory/%s already exists: left as it was\n", name);
            count[2]++;
            continue;
        }
        /* On failure, remove what this call added: the name was free before it. */
        if (dt_get_or_add_reserved_mem(name, "apple,os-log", true, base, size) < 0) {
            resv = fdt_path_offset(dt, "/reserved-memory");
            int node = resv < 0 ? resv : fdt_subnode_offset(dt, resv, name);
            if (node >= 0)
                fdt_del_node(dt, node);
            count[2]++;
            continue;
        }
        fw_log_named[fw_log_named_count].base = base;
        fw_log_named[fw_log_named_count++].size = size;
        count[0]++;
    }
}

/*
 * The coprocessors write their __OS_LOG segments, where those segments lie in the ADT's RTBuddySeg
 * extent, from before aura starts. Wherever that extent lies in the OS's RAM (after MTE tag
 * storage has been carved out in dt_set_memory()), name each log no-map ("apple,os-log") that no
 * /reserved-memory node holds yet. A log that cannot be named safely is left as it was; nothing
 * here stops the boot. The ADT's owner nodes and their nubs repeat the same segments: the second
 * is already held.
 */
static void dt_reserve_rtbuddyseg_logs(void)
{
    u64 owner[2];
    int map = adt_path_offset(adt, "/chosen/memory-map");
    if (map < 0 || !adt_getprop(adt, map, "RTBuddySeg", NULL))
        return;
    u64 ram_start = cur_boot_args.phys_base, ram_size = cur_boot_args.mem_size;
    int mem = fdt_path_offset(dt, "/memory");
    int mlen = 0;
    const fdt64_t *mreg = mem < 0 ? NULL : fdt_getprop(dt, mem, "reg", &mlen);
    if (mreg && mlen >= 2 * (int)sizeof(*mreg)) {
        ram_start = fdt64_ld(&mreg[0]);
        ram_size = fdt64_ld(&mreg[1]);
    }
    if (!ram_size || ram_start > UINT64_MAX - ram_size)
        return;
    u64 ram_end = ram_start + ram_size;
    if (ADT_GETPROP_ARRAY(adt, map, "RTBuddySeg", owner) < 0 || !owner[1] ||
        owner[0] > UINT64_MAX - owner[1] || owner[0] >= ram_end ||
        owner[0] + owner[1] <= ram_start) {
        printf("FDT: RTBuddySeg is malformed or outside RAM: firmware logs left as they were\n");
        return;
    }
    int count[3] = {0}, dev = adt_path_offset(adt, "/arm-io");
    if (dev < 0)
        return;
    /* Every segment can add one node: the record of the added ones must hold all of them. */
    u64 segs = 0;
    ADT_FOREACH_CHILD(adt, dev)
    {
        segs += adt_count_fw_logs(dev);
        int nub = adt_first_child_offset(adt, dev);
        for (int k = adt_get_child_count(adt, dev); k--; nub = adt_next_sibling_offset(adt, nub))
            segs += adt_count_fw_logs(nub);
    }
    if (segs > ARRAY_SIZE(fw_log_named)) {
        printf("FDT: %lu firmware log segments exceed the record of %lu: left as they were\n", segs,
               (u64)ARRAY_SIZE(fw_log_named));
        return;
    }
    fw_log_named_count = 0;
    dev = adt_path_offset(adt, "/arm-io");
    ADT_FOREACH_CHILD(adt, dev)
    {
        dt_reserve_fw_logs_of(dev, owner[0], owner[1], ram_start, ram_end, count);
        int nub = adt_first_child_offset(adt, dev);
        for (int k = adt_get_child_count(adt, dev); k--; nub = adt_next_sibling_offset(adt, nub))
            dt_reserve_fw_logs_of(nub, owner[0], owner[1], ram_start, ram_end, count);
    }
    fw_log_named_count = 0;
    printf("FDT: RTBuddySeg firmware logs: %d named no-map, %d already reserved, %d left as they "
           "were\n",
           count[0], count[1], count[2]);
}

/* Withdraw native consumers and their mapper/mailbox suppliers together. */
static int dt_refuse_t8142_display(void)
{
    static const char *const compats[] = {
        "apple,t8142-dcp",
        "apple,t8142-dcpext",
        "apple,display-subsystem",
    };
    for (size_t i = 0; i < ARRAY_SIZE(compats); i++) {
        int node = -1;
        while ((node = fdt_node_offset_by_compatible(dt, node, compats[i])) >= 0) {
            char path[256];
            if (fdt_get_path(dt, node, path, sizeof(path)) ||
                dt_t8140_disable_refs(node, "iommus", "#iommu-cells"))
                return -1;
            node = fdt_path_offset(dt, path);
            if (node < 0 || dt_t8140_disable_refs(node, "mboxes", "#mbox-cells"))
                return -1;
            node = fdt_path_offset(dt, path);
            if (node < 0 || fdt_setprop_string(dt, node, "status", "disabled") ||
                dt_t8140_disable_typec_routes(path))
                return -1;
            node = fdt_path_offset(dt, path);
        }
    }
    /* The internal scanout/PIODMA mapper can otherwise reset a live stream. */
    static const char *const aliases[] = {"disp0", "disp0-piodma", "disp0_piodma"};
    for (size_t i = 0; i < ARRAY_SIZE(aliases); i++) {
        int node = fdt_path_offset(dt, aliases[i]);
        if (node < 0)
            continue;
        if (dt_t8140_disable_refs(node, "iommus", "#iommu-cells"))
            return -1;
        node = fdt_path_offset(dt, aliases[i]);
        if (node < 0 || fdt_setprop_string(dt, node, "status", "disabled"))
            return -1;
    }
    return 0;
}

static const char *t8142_dcp_result;

/* T8142: the internal DCP iBoot left running, with its carveouts, framebuffer and segments. */
static int dt_set_t8142_dcp(unsigned int unused)
{
    UNUSED(unused);

    const char *piodma = kboot_t8142_disp0_piodma_alias(dt);
    t8142_dcp_result = "carveout reservation failed";
    if (dt_carveout_reserved_regions("dcp", "disp0", piodma, disp_reserved_regions_t8142,
                                     ARRAY_SIZE(disp_reserved_regions_t8142)))
        return -1;
    t8142_dcp_result = "framebuffer reservation failed";
    if (dt_vram_reserved_region("dcp", "disp0"))
        return -1;
    t8142_dcp_result = "firmware segment reservation failed";
    if (dt_reserve_m5_display_segments("dcp", "/arm-io/dcp/iop-dcp-nub", false))
        return -1;
    t8142_dcp_result = "device tree update failed";
    if (kboot_t8142_display_enable(dt))
        return -1;
    t8142_dcp_result = "okay";
    return 0;
}

/* Keep a result visible after a boot without a serial console; never fatal. */
static void dt_t8142_handoff_result(const char *alias, const char *result)
{
    char property[40];
    printf("FDT: %s handoff: %s\n", alias, result);
    snprintf(property, sizeof(property), "aurora,%s-handoff", alias);
    int chosen = fdt_path_offset(dt, "/chosen");
    if (chosen < 0 || fdt_setprop_string(dt, chosen, property, result))
        printf("FDT: could not record the %s handoff result in /chosen\n", alias);
}

/* For the hardware row: the handoff's /memreserve/ entries and the FDT room left after it. */
static void dt_t8142_log_fdt_space(void)
{
    int used = fdt_off_dt_strings(dt) + fdt_size_dt_strings(dt);
    printf("FDT: T8142 display handoff: %d /memreserve/ entries, %d bytes of FDT space left\n",
           fdt_num_mem_rsv(dt), (int)fdt_totalsize(dt) - used);
}

/*
 * Every part of the T8142 display handoff is optional: a refused internal DCP
 * leaves the boot framebuffer to the OS, a refused external DCP stays disabled.
 * An external DCP scans out through disp0, so it is handed over only together
 * with the internal one. Only a tree whose display consumers cannot be
 * withdrawn again fails the boot.
 */
static int dt_set_display_t8142(void)
{
    if (!fdt_get_alias(dt, "dcp"))
        return 0;
#if defined(CHAINLOADING) && !defined(ESP_STAGE2)
    /*
     * A Stage 1 chains the Stage 2 that hands the display over, and has no room
     * for the handoff below the DCP log buffer. A kernel it boots itself keeps
     * the boot framebuffer, as after a refused handoff.
     */
    dt_t8142_handoff_result("dcp", "not in Stage 1");
    if (dt_refuse_t8142_display())
        bail("FDT: cannot withdraw the T8142 display nodes\n");
    return 0;
#endif
    /* A refused session may still DMA; its proven RAM/table reservations stay. */
    const char *result = "translation reservation failed";
    if (kboot_t8142_display_reserve(dt) == 0) {
        result = "refused";
        if (!dt_display_transaction(dt_set_t8142_dcp, 0))
            result = "okay";
        else if (t8142_dcp_result && strcmp(t8142_dcp_result, "okay"))
            result = t8142_dcp_result;
    }
    if (strcmp(result, "okay")) {
        dt_t8142_handoff_result("dcp", result);
        printf("FDT: T8142 display handoff refused; keeping the boot framebuffer\n");
        if (dt_refuse_t8142_display())
            bail("FDT: cannot withdraw the T8142 display nodes\n");
        dt_t8142_log_fdt_space();
        return 0;
    }
    dt_t8142_handoff_result("dcp", result);

    dt_set_t8142_dcpexts();
    if (kboot_t8142_display_prune(dt))
        printf("FDT: disp0: could not drop the external DARTs that stay disabled\n");
    dt_t8142_log_fdt_space();
    return 0;
}

static int dt_set_display(void)
{
    if (chip_id == T8140)
        return dt_set_display_t8140();

    /* lock dart-disp0 to prevent old software from resetting it */
    dart_lock_adt("/arm-io/dart-disp0", 0);
    const char *inh_alias = NULL, *loc_alias = NULL;
    const display_config_t *active_disp_cfg = display_get_config();
    bool t8103_dcp_live = false, t8103_dcpext_live = false;
    if (chip_id == T8103) {
        if (display_inherited_live_rtkit_state(&inh_alias) && inh_alias) {
            if (!strcmp(inh_alias, "dcp"))
                t8103_dcp_live = true;
            else if (!strcmp(inh_alias, "dcpext"))
                t8103_dcpext_live = true;
        }
        if (display_local_live_rtkit_state(&loc_alias) && loc_alias) {
            if (!strcmp(loc_alias, "dcp"))
                t8103_dcp_live = true;
            else if (!strcmp(loc_alias, "dcpext"))
                t8103_dcpext_live = true;
        }
        if (active_disp_cfg && !strcmp(active_disp_cfg->dcp_alias, "dcpext"))
            t8103_dcpext_live = true;
        if (t8103_dcpext_live)
            dart_lock_adt("/arm-io/dart-dispext0", 0);
    }
    const char compat_piodma_alias[] = "disp0_piodma";
    const char piodma_alias[] = "disp0-piodma";
    const char *disp0_piodma_alias = piodma_alias;

    /* Add "/reserved-memory" nodes with iommu mapping and link them to their
     * devices. The memory is already excluded from usable RAM so these nodes
     * are only required to inform the OS about the existing mappings.
     * Required for disp0, dcp and all dcpext.
     * Checks for dcp* / disp*_piodma / disp* aliases and fails silently if
     * they are missing. */

    int ret = 0;

    /* Use old style disp0_piodma alias with underscore if it exists. */
    if (!!fdt_get_alias(dt, compat_piodma_alias))
        disp0_piodma_alias = compat_piodma_alias;

    if (chip_id == T8132) {
        enum dcp_internal internal;
        int refused = dt_set_m4_dcp_handoff(&internal);
        if (refused && internal != DCP_INTERNAL_NO_PANEL)
            printf("FDT: M4 DCP handoff refused; keeping the boot framebuffer\n");
        /*
         * The external processors of firmware the OS gives clocks (firmware 27) are handed over
         * from the ADT by kboot_display_handoff.c in the ESP Stage 2, beside a complete internal
         * handoff or with no panel, and the ESP Stage 2 keeps the memory of those it does not
         * hand over (dt_keep_dcpext()). A Stage 1 has no such handoff (kboot.h) and no room for
         * the keep: it boots only if none may still run. Both withdraw what the input tree
         * promised of those not handed over. Those of older firmware keep the firmware-ready
         * path.
         */
        bool fw_clocks = dt_dcp_fw_clocks();
        int claimed = dt_set_dcpext_handoff(dt, internal, fw_clocks);
        if (!claimed && fw_clocks)
            claimed = dt_keep_dcpext(dt) ? -1 : 1;
        if (claimed < 0) {
            /*
             * Fail closed: a processor or pipe that may still run uses its firmware segments and
             * DART tables as iBoot left them, and the OS must not get that memory.
             */
            printf("FDT: external display memory that may still be in use could not all be kept "
                   "from the OS (reasons in the DCP: dcpext lines above): not booting\n");
            return -1;
        }
        if (!claimed && !refused)
            dt_reserve_j713_dcpext();
        return 0;
    }

    if (!fdt_node_check_compatible(dt, 0, "apple,t8103")) {
        ret = dt_carveout_reserved_regions("dcp", "disp0", disp0_piodma_alias,
                                           disp_reserved_regions_t8103,
                                           ARRAY_SIZE(disp_reserved_regions_t8103));
        if (ret)
            return ret;

        ret = dt_carveout_reserved_regions("dcpext", NULL, NULL, dcpext_reserved_regions_t8103,
                                           ARRAY_SIZE(dcpext_reserved_regions_t8103));
    } else if (!fdt_node_check_compatible(dt, 0, "apple,t8112")) {
        ret = dt_carveout_reserved_regions("dcp", "disp0", disp0_piodma_alias,
                                           disp_reserved_regions_t8112,
                                           ARRAY_SIZE(disp_reserved_regions_t8112));
        if (ret)
            return ret;
    } else if (!fdt_node_check_compatible(dt, 0, "apple,t6000") ||
               !fdt_node_check_compatible(dt, 0, "apple,t6001") ||
               !fdt_node_check_compatible(dt, 0, "apple,t6002")) {
        ret = dt_carveout_reserved_regions("dcp", "disp0", disp0_piodma_alias,
                                           disp_reserved_regions_t600x,
                                           ARRAY_SIZE(disp_reserved_regions_t600x));
        if (ret)
            return ret;

        if (os_firmware.version >= V13_5) {
            for (int n = 0; n < MAX_DCPEXT && ret == 0; n++) {
                char dcpext_alias[16];

                snprintf(dcpext_alias, sizeof(dcpext_alias), "dcpext%d", n);
                ret = dt_carveout_reserved_regions(dcpext_alias, NULL, NULL,
                                                   dcpext_reserved_regions_t600x[n],
                                                   ARRAY_SIZE(dcpext_reserved_regions_t600x[n]));
            }
        }
    } else if (!fdt_node_check_compatible(dt, 0, "apple,t6020") ||
               !fdt_node_check_compatible(dt, 0, "apple,t6021")) {
        ret = dt_carveout_reserved_regions("dcp", "disp0", disp0_piodma_alias,
                                           disp_reserved_regions_t602x,
                                           ARRAY_SIZE(disp_reserved_regions_t602x));
        if (ret)
            return ret;
    } else if (!fdt_node_check_compatible(dt, 0, "apple,t6022")) {
        /* noop */
    } else if (!fdt_node_check_compatible(dt, 0, "apple,t6030") &&
               !fdt_node_check_compatible(dt, 0, "apple,j514s")) {
        /* Keep unconditional live-log reservations and the legacy handoff.
         * Only the matched development DT asks for native consumer enablement. */
        dt_set_display_handoff(dt);
        int dcp = fdt_path_offset(dt, "dcp");
        if (dcp < 0 || !fdt_getprop(dt, dcp, "apple,j514s-native-piodma", NULL))
            return 0;
        dt_set_j514s_native();
        return 0;
    } else if (!fdt_node_check_compatible(dt, 0, "apple,t6030") ||
               !fdt_node_check_compatible(dt, 0, "apple,t8122") ||
               !fdt_node_check_compatible(dt, 0, "apple,t6031") || t6034_tree(dt)) {
        /*
         * Fail-soft handoff (kboot_display_handoff.c): it always returns 0, never uses the
         * helpers above (they bail out of kboot or enable nodes) and never enables a node.
         * On T8122 it does nothing unless chosen.aurora,t8122-dcp=1; the external DCP firmware is
         * reserved only after that handoff (dt_t8122_dcpext_armed()). On T6031 it does nothing
         * unless the board is a J514C or J516C, and reserves only __OS_LOG unless
         * chosen.aurora,t6031-dcp=1. dt_set_m3_defaults() supplies it on J514C and J516C;
         * an owner's explicit value always wins. Every T6034 tree (J514M, J516M) gets the T6034
         * profile, chosen.aurora,t6034-dcp, admitted by the ADT.
         */
        ret = dt_set_display_handoff(dt);
        /* An ADT without an internal DCP (dcpext only) has no handoff to share an image with. */
        if (adt_dcpext_only())
            dt_reserve_dcpext_only();
        else if (!fdt_node_check_compatible(dt, 0, "apple,t8122") ||
                 !fdt_node_check_compatible(dt, 0, "apple,t6031"))
            dt_reserve_dcpext_firmware(false);
        return ret;
    } else if (!fdt_node_check_compatible(dt, 0, "apple,t6040")) {
        /*
         * Fail-soft T6041 display block handoff (kboot_display_handoff.c): nothing unless the
         * board is a J616s whose device tree describes the display block; the display nodes stay
         * disabled.
         */
        return dt_set_display_handoff(dt);
    } else if (!fdt_node_check_compatible(dt, 0, "apple,t6041")) {
        /*
         * The same fail-soft handoff on the M4 Max: nothing unless the board is a J616C or
         * J614C whose device tree describes the display block; the display nodes stay disabled.
         */
        return dt_set_display_handoff(dt);
    } else if (!fdt_node_check_compatible(dt, 0, "apple,t6032")) {
        /*
         * T6032 (J575D): the ADT has no dcp/disp0 processor at all (the Studio's displays are
         * dcpext0..7), so there is no internal display handoff. The external processors take
         * the dcpext-only path (dt_reserve_dcpext_only(), keyed on that ADT shape): each one's
         * firmware is reserved for the kernel's gate from its own iop-dcpextN-nub. Nothing is
         * enabled here.
         */
        printf("FDT: T6032: no internal display handoff (the ADT has no dcp/disp0; displays are "
               "dcpext0..7)\n");
        dt_reserve_dcpext_only();
        return 0;
    } else if (!fdt_node_check_compatible(dt, 0, "apple,t6050")) {
        /* Fail-soft (kboot_display_handoff.c): __OS_LOG reservations and the internal panel,
         * or the external engine this stage scanned out on. */
        dt_set_display_scanout(display_scanout_dcp());
        return dt_set_display_handoff(dt);
    } else if (!fdt_node_check_compatible(dt, 0, "apple,t8142")) {
        /* Fail-soft: internal DCP, then each external DCP in its own transaction. */
        return dt_set_display_t8142();
    } else {
        printf("FDT: unknown compatible, skip display reserved-memory setup\n");
        return 0;
    }
    if (ret)
        return ret;

    /* Without them the firmware-27 DCP does not start, but the rest of the boot does. */
    dt_set_dcp_fw27_clocks_all();

    /*
     * Ignore errors for dcpext firmware reservation, nodes should be disabled
     * if the reservation fails allowing basic operation with just dcp.
     */
    if (!fdt_node_check_compatible(dt, 0, "apple,t8112") ||
        !fdt_node_check_compatible(dt, 0, "apple,t6020") ||
        !fdt_node_check_compatible(dt, 0, "apple,t6021") ||
        !fdt_node_check_compatible(dt, 0, "apple,t6022"))
        dt_reserve_dcpext_firmware(true);

    const display_config_t *disp_cfg = display_get_config();
    if (chip_id == T8103 && t8103_dcp_live && t8103_dcpext_live) {
        ret = dt_vram_reserved_region("dcp", "disp0");
        if (ret)
            return ret;
        return dt_vram_reserved_region("dcpext", NULL);
    }
    const char *vram_dcp = (chip_id == T8103 && t8103_dcpext_live)
                               ? "dcpext"
                               : (disp_cfg ? disp_cfg->dcp_alias : "dcp");
    return dt_vram_reserved_region(vram_dcp, "disp0");
}

/* PMP DEVICE DVFS START */

/*
 * PMP performance requests are described twice in the ADT:
 *
 *  - /arm-io/pmp/iop-pmp-nub/ptd-range names the SOC-DEV-DVFS range;
 *  - soc-device allocates one slot for each record whose selector at 0x2c
 *    is nonzero;
 *  - /arm-io/pmgr/devices names the virtual VNOM/VMAX sources and carries
 *    their device ID, level and request-class selector.
 *
 * Keep these wire records local. Unknown fields stay byte arrays and are
 * never interpreted as policy.
 */
/* ptd-range record: {u32 id, u32 base, u32 count, u32 reserved, char name[16]} */
#define ADT_PMP_PTD_RANGE_SIZE  32
#define ADT_PMP_PTD_RANGE_ID    0
#define ADT_PMP_PTD_RANGE_BASE  4
#define ADT_PMP_PTD_RANGE_COUNT 8
#define ADT_PMP_PTD_RANGE_NAME  16
#define ADT_PMP_SOC_DEV_DVFS_ID 12
/* soc-device record: u32 device ID at 0, u32 DVFS selector at 0x2c (nonzero: owns a slot) */
#define ADT_PMP_SOC_DEVICE_SIZE 0x7c
#define ADT_PMP_SOC_DEVICE_ID   0
#define ADT_PMP_SOC_DEVICE_DVFS 0x2c
/* pmgr devices record: u8 flags, u8 level, u8 perf domain, u8 device ID, ..., char name[16] at 32
 */
#define ADT_PMGR_DEVICE_SIZE     48
#define ADT_PMGR_DEVICE_FLAGS    0
#define ADT_PMGR_DEVICE_LEVEL    1
#define ADT_PMGR_DEVICE_DOMAIN   2
#define ADT_PMGR_DEVICE_TARGET   3
#define ADT_PMGR_DEVICE_NAME     32
#define ADT_PMGR_DEVICE_NAME_LEN 16
#define ADT_PMGR_PERF_VIRTUAL    0x12
/* Newer tables: request-class ordinal (1..5) in the flags' high nibble. */
#define ADT_PMGR_CLASS_ORDINAL_SHIFT 4
#define ADT_PMGR_CLASS_ORDINAL_MAX   5
/* Older tables: PMP performance domains 0x20..0x24 name request classes 0x21..0x25. */
#define ADT_PMGR_PERF_DOMAIN_FIRST 0x20
/* Linux request classes 0x21..0x25 are four-bit lanes; the default lane holds 0..0x1f. */
#define ADT_PMP_REQUEST_CLASS_FIRST 0x21
#define ADT_PMP_REQUEST_CLASS_LAST  0x25
#define PMP_DVFS_CLASS_LEVEL_MAX    0xf
#define PMP_DVFS_MAIN_LEVEL_MAX     0x1f
#define PMP_DVFS_CLASS_COUNT        (ADT_PMP_REQUEST_CLASS_LAST - ADT_PMP_REQUEST_CLASS_FIRST + 1)
/* Linux report entry indices are 8-bit; the PMP soc-device ID is the index plus one. */
#define PMP_REPORT_ENTRY_MAX 0xff

struct pmp_device_dvfs_policy {
    const char *label;
    const char *source;
    const char *alternate_source;
    /* A named source whose level is also required in the default lane. */
    const char *main_source;
};

struct pmp_device_dvfs {
    u32 entry;
    u32 main_level;
    u32 class_level[PMP_DVFS_CLASS_COUNT];
    bool class_present[PMP_DVFS_CLASS_COUNT];
};

/* Policy names, never numeric levels: all numeric data below comes from this boot's ADT. */
static const struct pmp_device_dvfs_policy pmp_device_dvfs_policies[] = {
    {"pmp-venc-sys", "VENC-SOC-VMAX", "VENC-AVE-VMAX", "VENC-SOC-VMAX"},
    {"pmp-avd-sys", "AVD-SOC-VMAX", NULL, NULL},
    {"pmp-jpg", "JPG-SOC-VNOM", "JPG1-SOC-VNOM", NULL},
    {"pmp-msr0", "MSR0-AVMSR-VMAX", NULL, NULL},
    {"pmp-scodec", "SCODEC-SOC-VMAX", NULL, NULL},
};

static u32 adt_pmp_u32(const u8 *p)
{
    u32 value;

    memcpy(&value, p, sizeof(value));
    return value;
}

static bool pmp_name_is(const u8 *record, const char *expected)
{
    char name[ADT_PMGR_DEVICE_NAME_LEN + 1];

    memcpy(name, record + ADT_PMGR_DEVICE_NAME, sizeof(name) - 1);
    name[sizeof(name) - 1] = 0;
    return !strcmp(name, expected);
}

/*
 * Older PMGR tables name the class by PMP performance domain. Newer tables
 * carry the class ordinal in the high nibble of the virtual-device flags.
 */
static int pmp_request_class(const u8 *record, u32 *request_class)
{
    u8 domain = record[ADT_PMGR_DEVICE_DOMAIN];
    u8 ordinal;

    if (domain >= ADT_PMGR_PERF_DOMAIN_FIRST &&
        domain < ADT_PMGR_PERF_DOMAIN_FIRST + PMP_DVFS_CLASS_COUNT) {
        *request_class = ADT_PMP_REQUEST_CLASS_FIRST + domain - ADT_PMGR_PERF_DOMAIN_FIRST;
        return 0;
    }
    ordinal = record[ADT_PMGR_DEVICE_FLAGS] >> ADT_PMGR_CLASS_ORDINAL_SHIFT;
    if (!ordinal || ordinal > ADT_PMGR_CLASS_ORDINAL_MAX)
        return -1;
    *request_class = ADT_PMP_REQUEST_CLASS_FIRST + ordinal - 1;
    return 0;
}

static int adt_pmp_dvfs_entry(u32 device_id, struct pmp_device_dvfs *dvfs)
{
    int nub = adt_path_offset(adt, "/arm-io/pmp/iop-pmp-nub");
    if (nub < 0)
        nub = adt_path_offset(adt, "/arm-io/pmp0/iop-pmp0-nub");
    const u8 *ranges, *devices;
    u32 ranges_len = 0, devices_len = 0, base = 0, count = 0, ordinal = 0;
    bool seen_range = false, found_range = false, found_device = false;

    if (nub < 0)
        return -1;
    ranges = adt_getprop(adt, nub, "ptd-range", &ranges_len);
    devices = adt_getprop(adt, nub, "soc-device", &devices_len);
    if (!ranges || !ranges_len || ranges_len % ADT_PMP_PTD_RANGE_SIZE || !devices || !devices_len ||
        devices_len % ADT_PMP_SOC_DEVICE_SIZE)
        return -1;

    for (u32 off = 0; off < ranges_len; off += ADT_PMP_PTD_RANGE_SIZE) {
        const u8 *record = ranges + off;

        if (adt_pmp_u32(record + ADT_PMP_PTD_RANGE_ID) != ADT_PMP_SOC_DEV_DVFS_ID)
            continue;
        if (seen_range ||
            memcmp(record + ADT_PMP_PTD_RANGE_NAME, "SOC-DEV-DVFS", sizeof("SOC-DEV-DVFS")))
            return -1;
        seen_range = true;
        base = adt_pmp_u32(record + ADT_PMP_PTD_RANGE_BASE);
        count = adt_pmp_u32(record + ADT_PMP_PTD_RANGE_COUNT);
        found_range = count != 0 && base + count >= base;
    }
    if (!found_range)
        return -1;

    for (u32 off = 0; off < devices_len; off += ADT_PMP_SOC_DEVICE_SIZE) {
        const u8 *record = devices + off;
        u32 id = adt_pmp_u32(record + ADT_PMP_SOC_DEVICE_ID);
        bool has_dvfs = adt_pmp_u32(record + ADT_PMP_SOC_DEVICE_DVFS) != 0;

        if (id == device_id) {
            if (found_device || !has_dvfs)
                return -1;
            found_device = true;
            dvfs->entry = base + ordinal;
        }
        if (has_dvfs)
            ordinal++;
    }
    if (!found_device || dvfs->entry < base || dvfs->entry >= base + count)
        return -1;
    return 0;
}

static int adt_pmp_dvfs_levels(u32 device_id, const struct pmp_device_dvfs_policy *policy,
                               struct pmp_device_dvfs *dvfs)
{
    int pmgr = adt_path_offset(adt, "/arm-io/pmgr");
    const u8 *devices;
    u32 len = 0, sources = 0;

    if (pmgr < 0)
        return -1;
    devices = adt_getprop(adt, pmgr, "devices", &len);
    if (!devices || !len || len % ADT_PMGR_DEVICE_SIZE)
        return -1;

    for (u32 off = 0; off < len; off += ADT_PMGR_DEVICE_SIZE) {
        const u8 *record = devices + off;
        u32 request_class, class_index;
        u8 level;

        if ((record[ADT_PMGR_DEVICE_FLAGS] & ADT_PMGR_PERF_VIRTUAL) != ADT_PMGR_PERF_VIRTUAL ||
            record[ADT_PMGR_DEVICE_TARGET] != device_id ||
            (!pmp_name_is(record, policy->source) &&
             (!policy->alternate_source || !pmp_name_is(record, policy->alternate_source))))
            continue;
        level = record[ADT_PMGR_DEVICE_LEVEL];
        if (!level || level > PMP_DVFS_CLASS_LEVEL_MAX ||
            pmp_request_class(record, &request_class) ||
            request_class < ADT_PMP_REQUEST_CLASS_FIRST ||
            request_class > ADT_PMP_REQUEST_CLASS_LAST)
            return -1;
        class_index = request_class - ADT_PMP_REQUEST_CLASS_FIRST;
        if (dvfs->class_present[class_index] && dvfs->class_level[class_index] != level)
            return -1;
        dvfs->class_present[class_index] = true;
        dvfs->class_level[class_index] = level;
        if (policy->main_source && pmp_name_is(record, policy->main_source))
            dvfs->main_level = level;
        sources++;
    }
    return sources ? 0 : -1;
}

static int dt_set_pmp_device_dvfs_one(int node, const struct pmp_device_dvfs_policy *policy)
{
    struct pmp_device_dvfs dvfs = {0};
    fdt32_t levels[2 * PMP_DVFS_CLASS_COUNT], value[2];
    const fdt32_t *reg;
    u32 device_id, cells = 0;
    int len, ret;

    /*
     * Only entries whose DT asks for ADT data are changed: an older kernel
     * cannot parse these properties on every SoC, and its DT keeps its own.
     */
    if (!fdt_getprop(dt, node, "apple,adt-dvfs", NULL))
        return 0;
    reg = fdt_getprop(dt, node, "reg", &len);
    if (!reg || len != sizeof(*reg) || fdt32_ld(reg) >= PMP_REPORT_ENTRY_MAX)
        return 0;
    device_id = fdt32_ld(reg) + 1;
    if (adt_pmp_dvfs_entry(device_id, &dvfs) || adt_pmp_dvfs_levels(device_id, policy, &dvfs))
        return 0;

    for (u32 i = 0; i < ARRAY_SIZE(dvfs.class_level); i++) {
        if (!dvfs.class_present[i])
            continue;
        levels[cells++] = cpu_to_fdt32(ADT_PMP_REQUEST_CLASS_FIRST + i);
        levels[cells++] = cpu_to_fdt32(dvfs.class_level[i]);
    }
    if (!cells || dvfs.main_level > PMP_DVFS_MAIN_LEVEL_MAX)
        return 0;
    value[0] = cpu_to_fdt32(dvfs.entry);
    value[1] = cpu_to_fdt32(dvfs.main_level);
    ret = fdt_setprop(dt, node, "apple,dvfs-request-levels", levels, cells * sizeof(*levels));
    if (!ret)
        ret = fdt_setprop(dt, node, "apple,dvfs", value, sizeof(value));
    if (!ret) {
        ret = fdt_delprop(dt, node, "apple,dvfs-request-class");
        if (ret == -FDT_ERR_NOTFOUND)
            ret = 0;
    }
    return ret;
}

static int dt_set_pmp_device_dvfs(void)
{
    for (u32 i = 0; i < ARRAY_SIZE(pmp_device_dvfs_policies); i++) {
        const struct pmp_device_dvfs_policy *policy = &pmp_device_dvfs_policies[i];
        int node = -1;

        while ((node = fdt_node_offset_by_prop_value(dt, node, "label", policy->label,
                                                     strlen(policy->label) + 1)) >= 0)
            if (dt_set_pmp_device_dvfs_one(node, policy))
                bail("FDT: failed to publish ADT PMP DVFS data for %s\n", policy->label);
    }
    return 0;
}

/* PMP DEVICE DVFS END */

static const char *excluded_pmp_props[] = {
    "compatible",    "AAPL,phandle",    "region-base", "region-size",
    "segment-names", "segment-ranges",  "pre-loaded",  "firmware-name",
    "dram-capacity", "coredump-enable", "name",        NULL,
};

static bool skip_pmp_prop(const char *prop_name)
{
    for (int i = 0; excluded_pmp_props[i]; i++)
        if (!strcmp(prop_name, excluded_pmp_props[i]))
            return true;
    return false;
}

/* The high bit of the ADT property size is a flag. */
static u32 pmp_prop_size(const struct adt_property *prop)
{
    return prop->size & 0x7fffffff;
}

static const char *const pmp_bootargs[] = {"dram-channel-disable", "pmc-msg-disabled",
                                           "soc-chip-variant"};

/* Count each property as new, including its name in the string table. */
static size_t pmp_fdt_prop_space(size_t name_len, size_t value_len)
{
    return sizeof(struct fdt_property) + ALIGN_UP(value_len, 4) + name_len + 1;
}

static size_t pmp_alias_space(int pmp_iop_anode)
{
    size_t need = pmp_fdt_prop_space(strlen("apple,board-id"), sizeof(u32)) +
                  pmp_fdt_prop_space(strlen("apple,dram-vendor-id"), sizeof(u32)) +
                  pmp_fdt_prop_space(strlen("apple,dram-capacity"), sizeof(u32)) +
                  pmp_fdt_prop_space(strlen("status"), sizeof("okay"));

    for (size_t i = 0; i < ARRAY_SIZE(pmp_bootargs); i++)
        need += pmp_fdt_prop_space(strlen("apple,") + strlen(pmp_bootargs[i]), sizeof(u32));

    ADT_FOREACH_PROPERTY(adt, pmp_iop_anode, prop)
    {
        if (skip_pmp_prop(prop->name))
            continue;
        need +=
            pmp_fdt_prop_space(strlen("apple,tunable-") + strlen(prop->name), pmp_prop_size(prop));
    }
    return need;
}

/* Reads a u32 ADT property only if it is exactly four bytes long. */
static int adt_get_u32_exact(int node, const char *name, u32 *val)
{
    u32 len = 0;
    const void *p = adt_getprop(adt, node, name, &len);

    if (!p || len != sizeof(*val))
        return -1;
    memcpy(val, p, sizeof(*val));
    return 0;
}

/*
 * Copies this Mac's PMP values from the ADT onto the FDT node @pmp_node: /chosen's board-id and
 * dram-vendor-id, and the properties of the PMP nub node @pmp_iop_anode. Scalar values must be
 * exactly a u32; calibration tables stay in their original byte order.
 */
static int dt_fill_pmp_from_node(int pmp_node, int pmp_iop_anode)
{
    int chosen_anode = adt_path_offset(adt, "/chosen");
    if (chosen_anode < 0)
        bail("ADT: /chosen not found \n");

    u32 board_id, dram_vendor_id, dram_capacity = 0xFFFFFFFF;
    if (adt_get_u32_exact(chosen_anode, "board-id", &board_id))
        bail("ADT: failed to get board id\n");
    if (adt_get_u32_exact(chosen_anode, "dram-vendor-id", &dram_vendor_id))
        bail("ADT: failed to get dram vendor id\n");
    if (adt_getprop(adt, pmp_iop_anode, "dram-capacity", NULL) &&
        adt_get_u32_exact(pmp_iop_anode, "dram-capacity", &dram_capacity))
        bail("ADT: dram-capacity is not a u32\n");

    if (fdt_setprop_u32(dt, pmp_node, "apple,board-id", board_id))
        bail("FDT: failed to set board id\n");
    if (fdt_setprop_u32(dt, pmp_node, "apple,dram-vendor-id", dram_vendor_id))
        bail("FDT: failed to set dram vendor id\n");
    if (dram_capacity != 0xFFFFFFFF &&
        fdt_setprop_u32(dt, pmp_node, "apple,dram-capacity", dram_capacity))
        bail("FDT: failed to set dram capacity\n");

    ADT_FOREACH_PROPERTY(adt, pmp_iop_anode, prop)
    {
        if (skip_pmp_prop(prop->name))
            continue;
        char prop_name[128];
        snprintf(prop_name, sizeof(prop_name), "apple,tunable-%s", prop->name);
        if (fdt_setprop(dt, pmp_node, prop_name, prop->value, pmp_prop_size(prop)))
            bail("FDT: failed to transfer pmp tunable\n");
    }
    return 0;
}

static int dt_fill_pmp_from(int pmp_node, const char *nub_path)
{
    int pmp_iop_anode = adt_path_offset(adt, nub_path);
    if (pmp_iop_anode < 0)
        bail("ADT: %s not found \n", nub_path);
    return dt_fill_pmp_from_node(pmp_node, pmp_iop_anode);
}

/* T6000/T8112: the ADT's one PMP */
static int dt_fill_pmp(int pmp_node)
{
    return dt_fill_pmp_from(pmp_node, "/arm-io/pmp/iop-pmp-nub");
}

/*
 * Copies each optional u32 @names[i] of the ADT node @anode onto @pmp_node as apple,<name>.
 * Absent properties are skipped. When @strict is set, a present property that is not a u32 fails
 * the copy; otherwise it is skipped so legacy alias-based boots keep their prior behavior.
 */
static int dt_copy_pmp_u32s(int pmp_node, int anode, const char *const *names, size_t count,
                            bool strict)
{
    for (size_t i = 0; i < count; i++) {
        u32 val;
        char prop_name[64];

        if (!adt_getprop(adt, anode, names[i], NULL))
            continue;
        if (adt_get_u32_exact(anode, names[i], &val)) {
            if (strict)
                bail("ADT: pmp %s is not a u32\n", names[i]);
            continue;
        }
        snprintf(prop_name, sizeof(prop_name), "apple,%s", names[i]);
        if (fdt_setprop_u32(dt, pmp_node, prop_name, val))
            bail("FDT: failed to set pmp %s\n", prop_name);
        printf("FDT: pmp %s = 0x%x\n", names[i], val);
    }
    return 0;
}

/*
 * The boot arguments the PMP driver patches into the firmware from an optional apple,<name>; the
 * firmware's default for each is 0.
 */
static int dt_set_pmp_bootargs(int pmp_node, int pmp_iop_anode, bool strict)
{
    return dt_copy_pmp_u32s(pmp_node, pmp_iop_anode, pmp_bootargs, ARRAY_SIZE(pmp_bootargs),
                            strict);
}

/*
 * Copies /arm-io/pmgr's optional pmc and pmc-pmgr u32s onto @pmp_node when
 * /arm-io/pmgr is present in the ADT. Pre-existing values are cleared up front
 * by dt_clear_pmp_props() so a missing /arm-io/pmgr never leaves stale PMC
 * properties behind. A present property that is not a u32 fails the copy.
 */
static int dt_set_pmp_pmgr(int pmp_node)
{
    static const char *const pmgr_props[] = {"pmc", "pmc-pmgr"};
    int pmgr_anode = adt_path_offset(adt, "/arm-io/pmgr");

    if (pmgr_anode < 0)
        return 0;
    return dt_copy_pmp_u32s(pmp_node, pmgr_anode, pmgr_props, ARRAY_SIZE(pmgr_props), true);
}

/*
 * Drops pre-existing per-unit tunables, PMC fields and optional boot arguments
 * from @pmp_node inside the atomic snapshot transaction so omitted ADT
 * properties (or an absent /arm-io/pmgr) never leave another unit's DT values
 * behind.
 */
static int dt_clear_pmp_props(int pmp_node)
{
    static const char *const optional_props[] = {
        "apple,dram-capacity", "apple,dram-channel-disable", "apple,pmc", "apple,pmc-msg-disabled",
        "apple,pmc-pmgr",      "apple,soc-chip-variant",
    };

    for (size_t i = 0; i < ARRAY_SIZE(optional_props); i++) {
        int err = fdt_delprop(dt, pmp_node, optional_props[i]);
        if (err && err != -FDT_ERR_NOTFOUND)
            return err;
    }

    for (;;) {
        int prop = fdt_first_property_offset(dt, pmp_node);
        char drop[128] = {0};

        while (prop >= 0) {
            const char *name = NULL;
            if (!fdt_getprop_by_offset(dt, prop, &name, NULL))
                return -FDT_ERR_BADSTRUCTURE;
            if (name && !strncmp(name, "apple,tunable-", sizeof("apple,tunable-") - 1)) {
                snprintf(drop, sizeof(drop), "%s", name);
                break;
            }
            prop = fdt_next_property_offset(dt, prop);
        }
        if (prop < 0 && prop != -FDT_ERR_NOTFOUND)
            return prop;
        if (!drop[0])
            return 0;
        int err = fdt_delprop(dt, pmp_node, drop);
        if (err)
            return err;
    }
}

/*
 * One PMP of a DT without the pmp alias, once kboot_pmp.c has paired it with its ADT node and
 * nub: drop the DT's per-unit values, then copy this Mac's, failing on any malformed value.
 * kboot_pmp.c restores the whole DT when this fails.
 */
static int dt_fill_pmp_unit(int pmp_node, int nub_anode)
{
    return dt_clear_pmp_props(pmp_node) || dt_fill_pmp_from_node(pmp_node, nub_anode) ||
           dt_set_pmp_bootargs(pmp_node, nub_anode, true) || dt_set_pmp_pmgr(pmp_node);
}

/* The device tree's pmp node (M1 Pro/Max/Ultra, M2, M2 Pro/Max/Ultra): as upstream has it */
static int dt_set_pmp(void)
{
    /* J613 25G83 static topology is enabled only by the kernel handoff gate. */
    if (chip_id == T8122)
        return 0;
    int pmp_node = fdt_path_offset(dt, "pmp");
    /*
     * T600x (T6000, T6001, T6002) and T8112 ship a disabled node without the
     * optional pmp alias. Populate that node too, and leave its status to the
     * DT: changing status alone must not leave Linux without BDID, DVID or
     * this boot's calibration. A tree with the alias (APPLE_USE_PMP) takes the
     * path below, which also enables the node, as before.
     */
    if ((chip_id == T6000 || chip_id == T6001 || chip_id == T6002 || chip_id == T8112) &&
        pmp_node < 0) {
        pmp_node = fdt_node_offset_by_compatible(
            dt, -1, chip_id == T8112 ? "apple,t8112-pmp-v2" : "apple,t6000-pmp-v2");
        if (pmp_node < 0)
            return 0;
        return dt_fill_pmp(pmp_node);
    }
    if (pmp_node < 0)
        return kboot_pmp_set_by_window(dt, dt_bufsize, dt_fill_pmp_unit);
    int chosen_anode = adt_path_offset(adt, "/chosen");
    if (chosen_anode < 0)
        bail("ADT: /chosen not found \n");
    int pmp_iop_anode = adt_path_offset(adt, "/arm-io/pmp/iop-pmp-nub");
    if (pmp_iop_anode < 0)
        bail("ADT: /arm-io/pmp/iop-pmp-nub not found \n");

    u32 board_id, dram_vendor_id, dram_capacity = 0xFFFFFFFF;
    if (ADT_GETPROP(adt, chosen_anode, "board-id", &board_id) < 0)
        bail("ADT: failed to get board id\n");
    if (ADT_GETPROP(adt, chosen_anode, "dram-vendor-id", &dram_vendor_id) < 0)
        bail("ADT: failed to get dram vendor id\n");
    ADT_GETPROP(adt, pmp_iop_anode, "dram-capacity", &dram_capacity);

    /* Check the whole alias handoff before writing any PMP data. */
    size_t total = fdt_totalsize(dt);
    size_t strings_offset = fdt_off_dt_strings(dt);
    size_t strings_size = fdt_size_dt_strings(dt);
    if (strings_offset > total || strings_size > total - strings_offset)
        bail("FDT: invalid strings block while checking the PMP handoff\n");

    size_t need = pmp_alias_space(pmp_iop_anode);
    size_t free_space = total - strings_offset - strings_size;
    if (need > free_space) {
        int status_len;
        const char *status = fdt_getprop(dt, pmp_node, "status", &status_len);

        /* An absent status also enables the node. */
        if ((!status || status_len != sizeof("disabled") ||
             memcmp(status, "disabled", sizeof("disabled"))) &&
            fdt_setprop_string(dt, pmp_node, "status", "disabled"))
            bail("FDT: cannot disable pmp after handoff shortfall\n");
        printf("FDT: pmp left disabled: handoff needs up to %zu bytes, %zu free\n", need,
               free_space);
        return 0;
    }

    if (fdt_setprop_u32(dt, pmp_node, "apple,board-id", board_id))
        bail("FDT: failed to set board id\n");
    if (fdt_setprop_u32(dt, pmp_node, "apple,dram-vendor-id", dram_vendor_id))
        bail("FDT: failed to set dram vendor id\n");
    if (dram_capacity != 0xFFFFFFFF &&
        fdt_setprop_u32(dt, pmp_node, "apple,dram-capacity", dram_capacity))
        bail("FDT: failed to set dram capacity\n");

    ADT_FOREACH_PROPERTY(adt, pmp_iop_anode, prop)
    {
        if (skip_pmp_prop(prop->name))
            continue;
        char prop_name[128];
        snprintf(prop_name, sizeof(prop_name), "apple,tunable-%s", prop->name);
        if (fdt_setprop(dt, pmp_node, prop_name, prop->value, pmp_prop_size(prop)))
            bail("FDT: failed to transfer pmp tunable");
    }

    if (dt_set_pmp_bootargs(fdt_path_offset(dt, "pmp"), pmp_iop_anode, false))
        return -1;

    pmp_node = fdt_path_offset(dt, "pmp");
    if (fdt_setprop_string(dt, pmp_node, "status", "okay"))
        bail("FDT: failed to enable pmp after handoff\n");
    return 0;
}

/*
 * T6030 and T8122: the kernel's display gate adds the PMP itself, halted until
 * the display needs it, so the device tree has no pmp node for dt_set_pmp().
 * The gate needs this Mac's PMP values for it: copy them as dt_set_pmp() does,
 * into /chosen/aurora,<soc>-pmp, and leave the PMP alone. Only when the PMP and
 * its DART are where the gate puts them. Fail-soft: without the node the gate
 * keeps the display on the boot framebuffer, except on a J516S, which has
 * built-in values.
 */
struct pmp_values_soc {
    const char *compat; /* SoC compatible of the FDT root */
    const char *node;   /* the /chosen subnode */
    const char *name;
    u32 irqs[4]; /* /arm-io/pmp interrupts, in ADT order */
    u64 dart_addr, dart_size;
};

static const struct pmp_values_soc pmp_values_t6030 = {
    "apple,t6030", "aurora,t6030-pmp", "T6030", {731, 730, 733, 732}, 0x350300000, 0x4000,
};

static const struct pmp_values_soc pmp_values_t8122 = {
    "apple,t8122", "aurora,t8122-pmp", "T8122", {622, 621, 624, 623}, 0x2d0300000, 0x4000,
};

static void dt_pass_pmp(const struct pmp_values_soc *soc)
{
    static const struct {
        const char *pmp, *nub, *dart;
    } pmp_paths[] = {
        {"/arm-io/pmp", "/arm-io/pmp/iop-pmp-nub", "/arm-io/dart-pmp"},
        {"/arm-io/pmp0", "/arm-io/pmp0/iop-pmp0-nub", "/arm-io/dart-pmp0"},
    };
    int dart_path[8];
    const void *irqs;
    const char *nub_path = NULL;
    u64 dart_addr = 0, dart_size = 0;
    u32 len = 0;
    int pmp_anode, chosen, node;
    bool where = false;
    char path[40];

    if (fdt_node_check_compatible(dt, 0, soc->compat) ||
        (fdt_path_offset(dt, "pmp") >= 0 && chip_id != T8122))
        return;

    chosen = fdt_path_offset(dt, "/chosen");
    if (chosen < 0)
        return;
    node = fdt_add_subnode(dt, chosen, soc->node);
    if (node < 0) {
        printf("FDT: %s PMP values not passed: %d\n", soc->name, node);
        return;
    }

    for (size_t i = 0; i < ARRAY_SIZE(pmp_paths); i++) {
        pmp_anode = adt_path_offset(adt, pmp_paths[i].pmp);
        if (pmp_anode < 0)
            continue;
        irqs = adt_getprop(adt, pmp_anode, "interrupts", &len);
        where = irqs && len == sizeof(soc->irqs) && !memcmp(irqs, soc->irqs, sizeof(soc->irqs)) &&
                adt_path_offset(adt, pmp_paths[i].nub) >= 0 &&
                adt_path_offset_trace(adt, pmp_paths[i].dart, dart_path) >= 0 &&
                !adt_get_reg(adt, dart_path, "reg", 0, &dart_addr, &dart_size) &&
                dart_addr == soc->dart_addr && dart_size == soc->dart_size;
        if (where) {
            nub_path = pmp_paths[i].nub;
            break;
        }
    }
    if (!where) {
        /* An empty node: the kernel refuses the PMP rather than using built-in values. */
        printf("FDT: %s PMP is not where the kernel expects it; no PMP values passed\n", soc->name);
        return;
    }
    snprintf(path, sizeof(path), "/chosen/%s", soc->node);
    if (dt_fill_pmp_from(node, nub_path)) {
        node = fdt_path_offset(dt, path);
        if (node >= 0)
            fdt_del_node(dt, node);
        printf("FDT: %s PMP values not passed\n", soc->name);
        return;
    }
    printf("FDT: %s PMP values passed in %s\n", soc->name, path);
}

static int dt_set_pmp_t6030(void)
{
    dt_pass_pmp(&pmp_values_t6030);
    return 0;
}

/* T6031: on every boot of a J514C or J516C; the PMP and its DART are where the kernel puts them.
 * There is no T6032 entry: the J575D 27.0.1 ADT has neither /arm-io/pmp nor /arm-io/dart-pmp,
 * so there are no PMP values to pass (dt_pass_pmp() would refuse them anyway).
 */
static const struct pmp_values_soc pmp_values_t6031 = {
    "apple,t6031", "aurora,t6031-pmp", "T6031", {1181, 1180, 1183, 1182}, 0x290300000, 0x4000,
};

static int dt_set_pmp_t6031(void)
{
    if (t6031_board(dt))
        dt_pass_pmp(&pmp_values_t6031);
    return 0;
}

/*
 * T6034 (every board: J514M, J516M): the PMP values in /chosen/aurora,t6034-pmp. No board list:
 * dt_pass_pmp() passes them only when the ADT's /arm-io/pmp interrupts and dart-pmp reg are where
 * the kernel puts the PMP (the T6031 layout, as on the J514M's ADT), and leaves an empty node
 * otherwise.
 */
static const struct pmp_values_soc pmp_values_t6034 = {
    "apple,t6034", "aurora,t6034-pmp", "T6034", {1181, 1180, 1183, 1182}, 0x290300000, 0x4000,
};

static int dt_set_pmp_t6034(void)
{
    if (t6034_tree(dt))
        dt_pass_pmp(&pmp_values_t6034);
    return 0;
}

/*
 * T8122: pass this Mac's PMP values with the display handoff switch, chosen.aurora,t8122-dcp=1,
 * on any T8122 board: dt_pass_pmp() checks the ADT's /arm-io/pmp interrupts and dart-pmp reg.
 */
static int dt_set_pmp_t8122(void)
{
    int chosen = fdt_path_offset(dt, "/chosen");
    int len = 0;
    const char *opt = chosen < 0 ? NULL : fdt_getprop(dt, chosen, "aurora,t8122-dcp", &len);

    if (!opt || len != 2 || opt[0] != '1' || opt[1] != '\0')
        return 0;
    dt_pass_pmp(&pmp_values_t8122);
    return 0;
}

/*
 * On some boots iBoot puts the RTKit buddy segment (the ADT's /chosen/memory-map RTBuddySeg, which
 * holds the DCP __OS_LOG buffers and other coprocessors' live firmware such as an AOP segment)
 * inside the SEP firmware range it reports (SEPFW), after it has booted the SEP from that range.
 * The kernel then sees sep-firmware overlap those no-map reservations. When the ADT shows both
 * (RTBuddySeg inside SEPFW, and /arm-io/sep sepfw-booted), retain the whole warm SEP range as
 * plain reservations around the no-map coprocessor reservations inside it (apple,asc-mem or a DCP
 * OS log, apple,dcp-os-log) and leave their nodes intact. Otherwise sep-firmware stays as
 * dt_set_sep made it: the SEP may still need its firmware there. No board or SoC list: this runs
 * on every tree, after the other firmware reservations have been published.
 */
struct sep_interval {
    u64 start, end;
};

static int dt_split_sep_reservations(void)
{
    struct sep_interval spans[64], tmp;
    u64 start, end, cursor, buddy[2];
    const fdt64_t *reg;
    const fdt32_t *ref;
    const char *name, *alias, *why;
    char sep_path[256];
    u32 phandle, booted = 0;
    int parent, sep, fw, node, len, count = 0, logs = 0, i, j, ret;

    parent = fdt_path_offset(dt, "/reserved-memory");
    fw = parent < 0 ? parent : fdt_subnode_offset(dt, parent, "sep-firmware");
    if (fw < 0)
        return 0;
    why = "unexpected sep-firmware reservation";
    if (fdt_address_cells(dt, parent) != 2 || fdt_size_cells(dt, parent) != 2)
        goto refuse;
    reg = fdt_getprop(dt, fw, "reg", &len);
    if (!reg || len != 16)
        goto refuse;
    start = fdt64_ld(reg);
    end = start + fdt64_ld(reg + 1);
    if (!start || end <= start)
        goto refuse;

    /* The ADT says whether the range is shared (RTBuddySeg inside it) and whether the SEP still
     * needs its firmware there (not booted): either way the reservation stays whole. */
    node = adt_path_offset(adt, "/chosen/memory-map");
    if (node < 0 || ADT_GETPROP_ARRAY(adt, node, "RTBuddySeg", buddy) != sizeof(buddy) ||
        !buddy[1] || buddy[0] > UINT64_MAX - buddy[1] || buddy[0] >= end ||
        buddy[0] + buddy[1] <= start) {
        printf("FDT: SEP reservation left whole (ADT RTBuddySeg not inside SEPFW)\n");
        return 0;
    }
    node = adt_path_offset(adt, "/arm-io/sep");
    if (node < 0 || ADT_GETPROP(adt, node, "sepfw-booted", &booted) != sizeof(booted) || !booted) {
        printf("FDT: SEP reservation left whole (ADT: SEP firmware not booted)\n");
        return 0;
    }

    /* A reservation this code cannot place, or one inside the SEP range that is not a no-map
     * coprocessor region, refuses the split. */
    why = NULL;
    fdt_for_each_subnode(node, dt, parent)
    {
        u64 a, b;
        if (node == fw)
            continue;
        reg = fdt_getprop(dt, node, "reg", &len);
        if (!reg)
            continue;
        if (len != 16) {
            why = "a reservation has an unexpected reg";
            continue;
        }
        a = fdt64_ld(reg);
        b = a + fdt64_ld(reg + 1);
        if (b < a) {
            why = "a reservation has an unexpected reg";
            continue;
        }
        /* Empty placeholders reserve no physical memory. */
        if (a == b)
            continue;
        if (a >= end || b <= start)
            continue;
        bool log = fdt_getprop(dt, node, "apple,dcp-os-log", NULL);
        logs += log;
        if (!fdt_getprop(dt, node, "no-map", NULL) ||
            (!log && fdt_node_check_compatible(dt, node, "apple,asc-mem")) || count == 64) {
            why = "a reservation inside the SEP range is not a no-map coprocessor reservation";
            continue;
        }
        spans[count++] = (struct sep_interval){a < start ? start : a, b > end ? end : b};
    }
    if (why)
        goto refuse;
    /* Nothing reserved inside the range: the kernel sees no overlap, and the SEP keeps it. */
    if (!count) {
        printf("FDT: SEP reservation left whole (nothing reserved inside it)\n");
        return 0;
    }
    /* The retained ranges must stay page-aligned. */
    why = "unexpected sep-firmware reservation";
    if ((start & 0x3fff) || (end & 0x3fff))
        goto refuse;

    /* The SEP node is the one the sep alias names, as in dt_set_sep. */
    why = "the SEP node does not reference sep-firmware as sepfw";
    node = fdt_path_offset(dt, "/aliases");
    alias = node < 0 ? NULL : fdt_getprop(dt, node, "sep", &len);
    if (!alias || len < 2 || len > (int)sizeof(sep_path) || alias[0] != '/' ||
        memchr(alias, '\0', len) != alias + len - 1)
        goto refuse;
    memcpy(sep_path, alias, len);
    sep = fdt_path_offset(dt, sep_path);
    if (sep < 0 || fdt_node_check_compatible(dt, sep, "apple,sep") ||
        fdt_node_check_compatible(dt, fw, "apple,asc-mem") || fdt_getprop(dt, fw, "no-map", NULL))
        goto refuse;
    phandle = fdt_get_phandle(dt, fw);
    ref = fdt_getprop(dt, sep, "memory-region", &len);
    if (!phandle || !ref || len != 4 || fdt32_ld(ref) != phandle)
        goto refuse;
    name = fdt_getprop(dt, sep, "memory-region-names", &len);
    if (!name || len != 6 || memcmp(name, "sepfw", 6))
        goto refuse;

    for (i = 1; i < count; i++)
        for (j = i; j > 0 && spans[j].start < spans[j - 1].start; j--) {
            tmp = spans[j];
            spans[j] = spans[j - 1];
            spans[j - 1] = tmp;
        }
    /* Existing reservations must themselves be disjoint. */
    why = "the reservations inside the SEP range overlap each other";
    for (i = 1; i < count; i++)
        if (spans[i].start < spans[i - 1].end)
            goto refuse;
    /* From here on the tree is being changed: a failure fails the handoff. */
    if (fdt_delprop(dt, sep, "memory-region"))
        return -1;
    sep = fdt_path_offset(dt, sep_path);
    if (fdt_delprop(dt, sep, "memory-region-names"))
        return -1;
    fw = fdt_path_offset(dt, "/reserved-memory/sep-firmware");
    if (fdt_del_node(dt, fw))
        return -1;
    cursor = start;
    for (i = 0; i <= count; i++) {
        u64 limit = i == count ? end : spans[i].start;
        if (cursor < limit) {
            char path[64];
            fdt64_t cells[2] = {cpu_to_fdt64(cursor), cpu_to_fdt64(limit - cursor)};
            parent = fdt_path_offset(dt, "/reserved-memory");
            snprintf(path, sizeof(path), "sep-retained@%llx", (unsigned long long)cursor);
            ret = fdt_add_subnode(dt, parent, path);
            if (ret < 0)
                return ret;
            if (fdt_setprop(dt, ret, "reg", cells, sizeof(cells)))
                return -1;
        }
        if (i < count)
            cursor = spans[i].end;
    }
    printf("FDT: retained warm SEP range around %d existing no-map regions (%d DCP OS logs)\n",
           count, logs);
    return 0;

refuse:
    /* Refused before any change, and the handoff fails: a tree this code does not expect is not
     * booted with its SEP reservation either split or whole. */
    bail("FDT: SEP reservation not split (%s)\n", why);
}

static int dt_set_sep(void)
{
    int aliases = fdt_path_offset(dt, "/aliases");
    int alias_len = 0;
    const char *alias = aliases < 0 ? NULL : fdt_getprop(dt, aliases, "sep", &alias_len);
    if (alias == NULL) {
        printf("FDT: sep alias not found in devtree\n");
        return 0;
    }

    /* FDT insertion moves properties. Copy the bounded alias before reserving memory. */
    char path[256];
    if (alias_len < 2 || alias_len > (int)sizeof(path) || alias[0] != '/' ||
        memchr(alias, '\0', alias_len) != alias + alias_len - 1)
        bail("FDT: invalid sep alias path\n");
    memcpy(path, alias, alias_len);

    /*
     * The SEP firmware and the boot-object manifests must lie in physical DRAM. The ADT's
     * /chosen dram-base and dram-size give it; where an ADT lacks them, the DRAM aura itself maps
     * (the boot arguments' base rounded down to 4 GiB, and the actual memory size) does.
     */
    u64 dram_base = ram_base, dram_size = mem_size_actual;
    int chosen = adt_path_offset(adt, "/chosen");
    if (chosen >= 0) {
        u64 value;
        if (ADT_GETPROP(adt, chosen, "dram-base", &value) == sizeof(value))
            dram_base = value;
        if (ADT_GETPROP(adt, chosen, "dram-size", &value) == sizeof(value))
            dram_size = value;
    }
    if (!dram_size || dram_base > UINT64_MAX - dram_size)
        bail("ADT: invalid DRAM extent for SEP\n");

    int anode_mmap = adt_path_offset(adt, "/chosen/memory-map");
    if (anode_mmap < 0)
        bail("ADT: /chosen/memory-map not found \n");

    u64 phys_map[2];
    int ret = ADT_GETPROP_ARRAY(adt, anode_mmap, "SEPFW", phys_map);
    if (ret != (int)sizeof(phys_map) || !phys_map[0] || !phys_map[1] ||
        phys_map[0] > UINT64_MAX - phys_map[1] || phys_map[0] < dram_base ||
        phys_map[0] > dram_base + dram_size || phys_map[1] > dram_base + dram_size - phys_map[0])
        bail("ADT: could not get sepfw memory\n");

    const char *node_name = "sep-firmware";
    int mem_node =
        dt_get_or_add_reserved_mem(node_name, "apple,asc-mem", false, phys_map[0], phys_map[1]);
    if (mem_node < 0)
        bail("FDT: failed to reserve sepfw");

    uint32_t mem_phandle = fdt_get_phandle(dt, mem_node);
    ret = dt_device_add_mem_region(path, mem_phandle, "sepfw");
    if (ret < 0)
        bail("FDT: failed to add sepfw region");

    int anode_manifest = adt_path_offset(adt, "/chosen/boot-object-manifests");
    if (anode_manifest < 0) {
        printf("ADT: no SEP boot-object manifests\n");
        return 0;
    }

    const char *adt_names[] = {"lpol", "ibot"};
    const char *dt_names[] = {"local-policy-manifest", "iboot-manifest"};
    for (size_t i = 0; i < ARRAY_SIZE(adt_names); i++) {
        ret = ADT_GETPROP_ARRAY(adt, anode_manifest, adt_names[i], phys_map);
        if (ret != (int)sizeof(phys_map) || !phys_map[0] || !phys_map[1] ||
            phys_map[1] > (u64)dt_bufsize || phys_map[0] > UINT64_MAX - phys_map[1] ||
            phys_map[0] < dram_base || phys_map[0] > dram_base + dram_size ||
            phys_map[1] > dram_base + dram_size - phys_map[0]) {
            printf("ADT: no usable SEP %s manifest\n", adt_names[i]);
            continue;
        }
        int node = fdt_path_offset(dt, path);
        if (node < 0 || fdt_setprop(dt, node, dt_names[i], (void *)phys_map[0], phys_map[1]))
            printf("FDT: could not publish SEP %s manifest\n", adt_names[i]);
    }

    return 0;
}

static int dt_set_sio_fwdata(const char *adt_path, const char *fdt_alias)
{
    int node = fdt_path_offset(dt, fdt_alias);
    if (node < 0) {
        printf("FDT: '%s' node not found\n", fdt_alias);
        return 0;
    }

    int phandle = fdt_get_phandle(dt, node);
    uint32_t max_phandle;
    int ret = fdt_find_max_phandle(dt, &max_phandle);
    if (ret)
        bail("FDT: failed to get max phandle: %d\n", ret);

    if (!phandle) {
        phandle = ++max_phandle;
        ret = fdt_setprop_u32(dt, node, "phandle", phandle);
        if (ret != 0)
            bail("FDT: couldn't set '%s.phandle' property: %d\n", fdt_alias, ret);
    }

    struct sio_data *siodata = sio_setup_fwdata(adt_path);
    if (!siodata)
        bail("FDT: failed to set up SIO(%s) firmware data\n", adt_path);

    for (int i = 0; i < siodata->num_fwdata; i++) {
        struct sio_mapping *mapping = &siodata->fwdata[i];

        char node_name[64];
        snprintf(node_name, sizeof(node_name), "sio-firmware-data@%lx", mapping->phys);

        int mem_node = dt_get_or_add_reserved_mem(node_name, "apple,asc-mem", true, mapping->phys,
                                                  mapping->size);
#ifdef ESP_STAGE2
        if (mem_node < 0) {
            ret = -1;
            goto err;
        }
        uint32_t mem_phandle = fdt_get_phandle(dt, mem_node);

        ret =
            dt_device_set_reserved_mem(mem_node, node_name, phandle, mapping->iova, mapping->size);
        if (ret < 0)
            goto err;

        ret = dt_device_add_mem_region(fdt_alias, mem_phandle, NULL);
        if (ret < 0)
            goto err;
#else
        if (mem_node < 0)
            return -1;
        uint32_t mem_phandle = fdt_get_phandle(dt, mem_node);

        int ret =
            dt_device_set_reserved_mem(mem_node, node_name, phandle, mapping->iova, mapping->size);
        if (ret < 0)
            return ret;

        ret = dt_device_add_mem_region(fdt_alias, mem_phandle, NULL);
        if (ret < 0)
            return ret;
#endif
    }

    node = fdt_path_offset(dt, fdt_alias);
    if (node < 0)
        bail_cleanup("FDT: '%s' not found\n", fdt_alias);

    for (int i = 0; i < siodata->num_fwparams; i++) {
        struct sio_fwparam *param = &siodata->fwparams[i];

        if (fdt_appendprop_u32(dt, node, "apple,sio-firmware-params", param->key))
            bail_cleanup("FDT: couldn't append to SIO parameters\n");

        if (fdt_appendprop_u32(dt, node, "apple,sio-firmware-params", param->value))
            bail_cleanup("FDT: couldn't append to SIO parameters\n");
    }

    /* The parameters for a firmware that reports protocol 10, where they differ */
    for (int i = 0; i < siodata->num_fwparams_v10; i++) {
        struct sio_fwparam *param = &siodata->fwparams_v10[i];

        if (fdt_appendprop_u32(dt, node, "apple,sio-firmware-params-v10", param->key))
            bail_cleanup("FDT: couldn't append to SIO parameters\n");

        if (fdt_appendprop_u32(dt, node, "apple,sio-firmware-params-v10", param->value))
            bail_cleanup("FDT: couldn't append to SIO parameters\n");
    }

#ifdef ESP_STAGE2
    ret = 0;
err:
    free(siodata);
    return ret;
#else
err:
    free(siodata);
    return 0;
#endif
}

static int dt_setup_sio(void)
{
    static const char *sio_names[2] = {"sio", "sio1"};

    for (size_t i = 0; i < ARRAY_SIZE(sio_names); i++) {

        int node = fdt_path_offset(dt, sio_names[i]);
        if (node < 0)
            continue;

        char adt_path[16];
        snprintf(adt_path, sizeof(adt_path), "/arm-io/%s", sio_names[i]);

        if (dt_reserve_asc_firmware(adt_path, NULL, sio_names[i], true, 0))
            continue;
        if (dt_set_sio_fwdata(adt_path, sio_names[i]))
            continue;

        node = fdt_path_offset(dt, sio_names[i]);
        fdt_setprop_string(dt, node, "status", "okay");
    }

    return 0;
}

/* The T8132 AOP DART's DAPF bank has 16 slices; their windows merge to fewer. */
#define T8132_AOP_DAPF_WINDOWS 16

/*
 * The T8132 AOP firmware reaches its DAPF windows (MMIO) through its DART at
 * their physical addresses: reserve them there, so that the OS maps them in
 * the AOP's DART before it starts the firmware.
 */
static int dt_reserve_t8132_aop_windows(const char *path)
{
    struct dapf_window windows[T8132_AOP_DAPF_WINDOWS];
    int count = dapf_t8132_windows("/arm-io/dart-aop", 1, windows, ARRAY_SIZE(windows));
    if (count <= 0) {
        printf("FDT: %s: no AOP DAPF windows\n", path);
        return -1;
    }

    int node = fdt_path_offset(dt, path);
    uint32_t dev_phandle = node < 0 ? 0 : fdt_get_phandle(dt, node);
    if (!dev_phandle)
        return -1;

    for (int i = 0; i < count; i++) {
        char node_name[64];
        u64 size = windows[i].end - windows[i].start;

        snprintf(node_name, sizeof(node_name), "asc-mmio@%lx", windows[i].start);
        int mem_node =
            dt_get_or_add_reserved_mem(node_name, "apple,asc-mmio", true, windows[i].start, size);
        if (mem_node < 0)
            return -1;
        uint32_t mem_phandle = fdt_get_phandle(dt, mem_node);
        if (dt_device_set_reserved_mem(mem_node, node_name, dev_phandle, windows[i].start, size) ||
            dt_device_add_mem_region(path, mem_phandle, NULL) < 0)
            return -1;
    }

    printf("FDT: %s: %d AOP DAPF windows reserved\n", path, count);
    return 0;
}

/* dt_display_transaction has an integer-only callback; the handoff is single-threaded. */
static const char *t8132_aop_path;

/*
 * Every FDT edit of the AOP handoff, then the one hardware write, last: the DAPF is programmed
 * only once the segments and windows are reserved, and dapf_init_t8132_halted() puts every
 * slice back if its own read-back fails. Run as a transaction, so a failure at any step leaves
 * neither the tree nor the DAPF half done.
 */
static int dt_set_t8132_aop_one(unsigned int unused)
{
    UNUSED(unused);
    if (dt_reserve_asc_segments("/arm-io/aop/iop-aop-nub", NULL, t8132_aop_path, true, 0, true))
        bail("FDT: %s: AOP firmware segments are not reserved\n", t8132_aop_path);
    if (dt_reserve_t8132_aop_windows(t8132_aop_path))
        bail("FDT: %s: AOP DAPF windows are not reserved\n", t8132_aop_path);
    if (dapf_init_t8132_halted("/arm-io/dart-aop", 1))
        bail("FDT: %s: AOP DAPF is not programmed\n", t8132_aop_path);
    return 0;
}

/*
 * T8132: iBoot leaves the AOP halted, its DART's DAPF empty, its external code
 * (__ETEXT) in DRAM at a fixed address and its log (__OS_LOG) at a new one
 * every boot; the 27.2 firmware adds its external data (__EDATA) after
 * __ETEXT. When the OS tree asks for the AOP's handoff, reserve the DRAM
 * segments at the IOVAs the firmware uses (their remap addresses: EC0p for
 * __ETEXT and the address after it for __EDATA, the physical address for
 * __OS_LOG) and the DAPF windows, then program the DAPF. The board does not
 * matter, only the tree's request, the halted AOP and the ADT's segments and
 * DAPF instance; the J713, J604 and J773g (whose headphone jack and speaker
 * run on the AOP) all state the same contract. Without all of it the firmware
 * cannot run, so on any failure the AOP is disabled, as it is when the tree
 * enables the AOP without asking for the handoff.
 */
static int dt_set_t8132_aop(const char *path)
{
    const char *why;
    int node;

    int chosen = fdt_path_offset(dt, "/chosen");
    if (chosen < 0 ||
        fdt_stringlist_search(dt, chosen, "linux-enablement-mac,dapf-handoff", "/arm-io/aop") < 0) {
        why = "its handoff was not requested";
        goto disable;
    }

    asc_dev_t *asc = asc_init("/arm-io/aop");
    if (!asc) {
        why = "its ASC is unavailable";
        goto disable;
    }
    bool running = asc_cpu_running(asc);
    asc_free(asc);
    if (running) {
        why = "its CPU is running";
        goto disable;
    }

    t8132_aop_path = path;
    int ret = dt_display_transaction(dt_set_t8132_aop_one, 0);
    t8132_aop_path = NULL;
    if (ret) {
        why = "its handoff is incomplete";
        goto disable;
    }

    printf("FDT: %s: AOP handed off with its DAPF and firmware segments\n", path);
    return 0;

disable:
    printf("FDT: %s: disabling the AOP: %s\n", path, why);
    node = fdt_path_offset(dt, path);
    if (node < 0 || fdt_setprop_string(dt, node, "status", "disabled"))
        bail("FDT: %s: cannot disable the AOP\n", path);
    return 0;
}

/*
 * The AOP's accelerometer and gyroscope report only once the OS has sent them
 * the machine's calibration. Copy it from the ADT services into the matching
 * children of the OS AOP node; a missing service or property is skipped.
 */
static void dt_set_aop_motion_cal(const char *path)
{
    static const char *const services[] = {"accel", "gyro"};
    static const char *const props[][2] = {
        {"range-intr-cal", "apple,range-intrinsic-cal"},
        {"nominal-extr-cal", "apple,nominal-extrinsic-cal"},
        {"range-extr-cal", "apple,range-extrinsic-cal"},
    };

    for (size_t i = 0; i < ARRAY_SIZE(services); i++) {
        char adt_path[64], name[32];

        snprintf(adt_path, sizeof(adt_path), "/arm-io/aop/iop-aop-nub/%s", services[i]);
        int anode = adt_path_offset(adt, adt_path);
        int aop = fdt_path_offset(dt, path);
        int node = aop < 0 ? aop : fdt_subnode_offset(dt, aop, services[i]);
        if (anode < 0 || node < 0)
            continue;

        int copied = 0;
        for (size_t j = 0; j < ARRAY_SIZE(props); j++) {
            u32 len = 0;

            snprintf(name, sizeof(name), "%s-%s", services[i], props[j][0]);
            const void *val = adt_getprop(adt, anode, name, &len);
            if (!val || !len)
                continue;
            if (fdt_setprop(dt, node, props[j][1], val, len)) {
                printf("FDT: %s/%s: cannot set %s\n", path, services[i], props[j][1]);
                continue;
            }
            copied++;
        }
        if (copied)
            printf("FDT: %s/%s: %d of %d calibration properties\n", path, services[i], copied,
                   (int)ARRAY_SIZE(props));
    }
}

/*
 * The OS AOP node: the enabled node with an "apple,<soc>-aop" compatible.
 * Every SoC has one AOP, so no table of SoCs is needed to find it.
 */
static int dt_find_aop(char *path, size_t size)
{
    for (int node = fdt_next_node(dt, -1, NULL); node >= 0; node = fdt_next_node(dt, node, NULL)) {
        int count = fdt_stringlist_count(dt, node, "compatible");
        bool aop = false;

        for (int i = 0; i < count && !aop; i++) {
            const char *compat = fdt_stringlist_get(dt, node, "compatible", i, NULL);
            size_t len = compat ? strlen(compat) : 0;

            aop = len > 10 && !strncmp(compat, "apple,", 6) && !strcmp(compat + len - 4, "-aop");
        }
        if (!aop)
            continue;

        const char *status = fdt_getprop(dt, node, "status", NULL);
        if (status && strcmp(status, "okay") && strcmp(status, "ok"))
            return -1;
        if (fdt_get_path(dt, node, path, size)) {
            printf("FDT: AOP node path too long\n");
            return -1;
        }
        return node;
    }
    return -1;
}

/*
 * Reserve [paddr, paddr + size) as a no-map RAM-only node under /reserved-memory without calling
 * bail() on error, so the caller can decide whether a failure disables a halted coprocessor or
 * stops the boot. Returns 1 when an existing no-map reservation already covers the range (leaving
 * it untouched), 0 when a new node was added, or -1 on a conflicting/overlapping reservation or an
 * FDT error (removing any half-built node with fdt_nop_node()).
 */
static int dt_try_reserve_ram_mem(const char *node_name, const char *compat, u64 paddr, u64 size)
{
    int resv_node = fdt_path_offset(dt, "/reserved-memory");
    if (resv_node < 0 || !size || paddr > UINT64_MAX - size)
        return -1;

    u64 end = paddr + size;
    bool covered = false;
    int sub;
    fdt_for_each_subnode(sub, dt, resv_node)
    {
        const char *sname = fdt_get_name(dt, sub, NULL);
        bool same_name = sname && !strcmp(sname, node_name);
        int rlen = 0;
        const fdt64_t *reg = fdt_getprop(dt, sub, "reg", &rlen);

        if (!reg || rlen != 16) {
            if (same_name) {
                printf("FDT: /reserved-memory/%s already exists without a valid reg\n", node_name);
                return -1;
            }
            continue;
        }
        u64 base = fdt64_ld(&reg[0]), count = fdt64_ld(&reg[1]);
        if (!count || base > UINT64_MAX - count) {
            if (same_name) {
                printf("FDT: /reserved-memory/%s has an invalid reg\n", node_name);
                return -1;
            }
            continue;
        }
        u64 send = base + count;
        if (paddr >= send || end <= base) {
            if (same_name) {
                printf("FDT: /reserved-memory/%s already exists for [0x%lx, +0x%lx)\n", node_name,
                       base, count);
                return -1;
            }
            continue;
        }
        if (fdt_getprop(dt, sub, "no-map", NULL) && paddr >= base && end <= send) {
            covered = true;
            continue;
        }
        printf("FDT: [0x%lx, +0x%lx) conflicts with /reserved-memory/%s [0x%lx, +0x%lx)\n", paddr,
               size, sname ? sname : "?", base, count);
        return -1;
    }
    if (covered)
        return 1;

    int node = fdt_add_subnode(dt, resv_node, node_name);
    if (node < 0)
        return -1;

    uint32_t phandle;
    u64 reg[2] = {cpu_to_fdt64(paddr), cpu_to_fdt64(size)};
    if (fdt_generate_phandle(dt, &phandle) || fdt_setprop_u32(dt, node, "phandle", phandle) ||
        fdt_setprop(dt, node, "reg", reg, sizeof(reg)) ||
        fdt_setprop_string(dt, node, "compatible", compat) ||
        fdt_setprop_empty(dt, node, "no-map")) {
        fdt_nop_node(dt, node);
        return -1;
    }
    return 0;
}

/*
 * Reserve, RAM only, every firmware segment of the ADT AOP @anode that lies in the OS's memory.
 * On a locked DART the OS keeps the firmware's own mappings, so the segments get no IOVA, but the
 * pages under them must not be reused while the AOP uses them (its log, which iBoot places in the
 * OS's memory at a new address every boot, and which the locked tables do not map at handoff, so
 * the ADT's phys field is its only description). The nodes are named as the segment reservation
 * names them. Segments are rounded out to 16K pages; a segment list longer than 64 entries, a
 * wrapping address/size, a segment in the OS's memory outside the ADT's DRAM, a conflicting
 * /reserved-memory node, or a full tree fails the reservation.
 */
static int dt_reserve_aop_os_ram(int anode, const char *path)
{
    u64 lo = kboot_ram_base(), ram_size = kboot_ram_size(), dram, dram_size;
    int chosen = adt_path_offset(adt, "/chosen");
    u32 len = 0;
    const struct adt_segment_ranges *seg = adt_getprop(adt, anode, "segment-ranges", &len);

    if (!seg || !len)
        return 0;
    if (!ram_size || lo > UINT64_MAX - ram_size || len % sizeof(*seg) || len / sizeof(*seg) > 64 ||
        chosen < 0 || ADT_GETPROP(adt, chosen, "dram-base", &dram) != sizeof(dram) ||
        ADT_GETPROP(adt, chosen, "dram-size", &dram_size) != sizeof(dram_size) || !dram_size ||
        dram > UINT64_MAX - dram_size) {
        printf("FDT: %s: the ADT's segment list or DRAM bounds are not usable\n", path);
        return -1;
    }
    u64 hi = lo + ram_size, dram_end = dram + dram_size;

    for (u32 i = 0; i < len / sizeof(*seg); i++) {
        struct adt_segment_ranges r;
        memcpy(&r, &seg[i], sizeof(r));
        if (!r.size)
            continue;
        if (r.phys > UINT64_MAX - (u64)r.size) {
            printf("FDT: %s: firmware segment [0x%lx, +0x%x) wraps\n", path, r.phys, r.size);
            return -1;
        }
        u64 raw_end = r.phys + (u64)r.size;
        if (raw_end > UINT64_MAX - (SZ_16K - 1)) {
            printf("FDT: %s: firmware segment [0x%lx, +0x%x) wraps on 16K rounding\n", path, r.phys,
                   r.size);
            return -1;
        }
        u64 start = ALIGN_DOWN(r.phys, SZ_16K);
        u64 end = ALIGN_UP(raw_end, SZ_16K);
        u64 size = end - start;
        if (start >= hi || end <= lo)
            continue;
        if (start < dram || end > dram_end) {
            printf("FDT: %s: firmware segment [0x%lx, +0x%lx) is outside DRAM\n", path, start,
                   size);
            return -1;
        }

        char name[64];
        snprintf(name, sizeof(name), "asc-firmware@%lx", start);
        int ret = dt_try_reserve_ram_mem(name, "apple,asc-mem", start, size);
        if (ret < 0)
            return -1;
        if (ret > 0)
            printf("FDT: %s: firmware segment [0x%lx, +0x%lx) is already reserved no-map\n", path,
                   start, size);
        else
            printf("FDT: %s: firmware segment [0x%lx, +0x%lx) is in the OS's memory: reserved, RAM "
                   "only\n",
                   path, start, size);
    }
    return 0;
}

static int dt_aop_locked_dart_handoff(int anode, const char *path)
{
    printf("FDT: %s: preserving firmware mappings in locked DART\n", path);
    if (!dt_reserve_aop_os_ram(anode, path))
        return 0;

    asc_dev_t *asc = asc_init("/arm-io/aop");
    bool running = !asc || asc_cpu_running(asc);
    if (asc)
        asc_free(asc);
    if (running)
        bail("FDT: %s: the AOP is running and its firmware RAM cannot be reserved\n", path);

    char found_path[64];
    int node = dt_find_aop(found_path, sizeof(found_path));
    /* fdt_disable_node() needs no space: this cannot fail on the node just found */
    if (node < 0 || fdt_disable_node(dt, node))
        bail("FDT: %s: cannot keep the AOP off\n", path);
    printf("FDT: %s: its firmware RAM could not be reserved: AOP kept off\n", path);
    return 0;
}

/*
 * The AOP's accelerometer and gyroscope services wait for their calibration, which the ADT
 * carries on every AOP. iBoot starts the AOP firmware and leaves the part that does not run
 * from the AOP's own SRAM in DRAM, where the ADT lists its segments: the external code
 * (__ETEXT) and the log (__OS_LOG) on the T6040/T6041, and the external code and data on
 * T8112 27.2 firmware. Reserve the DRAM segments with the IOVAs the firmware uses for them
 * (their remap addresses), so that the OS maps them in the AOP's DART before it touches the
 * firmware; SRAM segments are left alone (dram_only), so an AOP without DRAM segments gets
 * none.
 */
static int dt_set_aop_firmware(void)
{
    char path[64];
    int node = dt_find_aop(path, sizeof(path));
    if (node < 0)
        return 0;

    /*
     * The accelerometer and gyroscope services wait for the machine's
     * calibration wherever the ADT carries it (M1 Pro, M2, M4, M4 Pro, M5:
     * range-intr-cal, nominal-extr-cal and range-extr-cal in one container
     * format). Copy whatever this ADT has.
     */
    dt_set_aop_motion_cal(path);

    /* The T8132 AOP reaches DRAM through DAPF windows instead */
    if (!fdt_node_check_compatible(dt, node, "apple,t8132-aop"))
        return dt_set_t8132_aop(path);

    u32 len = 0;
    int anode = adt_path_offset(adt, "/arm-io/aop");
    if (anode < 0 || !adt_getprop(adt, anode, "segment-ranges", &len) || !len ||
        len % sizeof(struct adt_segment_ranges)) {
        printf("ADT: /arm-io/aop has no firmware segments, %s left without them\n", path);
        return 0;
    }

    /*
     * Linux keeps the firmware roots when this DART's TTBR/TCR lock is set. The RAM under any
     * segment in the OS's memory is still reserved; without that the firmware would write into
     * pages the OS reuses. If the reservation fails, a halted AOP is kept off, which needs no
     * space (fdt_disable_node()): the OS then never starts it, and its firmware never writes
     * those pages. A running AOP writes them whatever the tree says, so then no boot is safe.
     */
    u64 dart_base, dart_size;
    if (!dt_device_dart_mmio(node, anode, &dart_base, &dart_size) &&
        dart_t8110_is_locked(dart_base, dart_size))
        return dt_aop_locked_dart_handoff(anode, path);

    if (dt_reserve_asc_segments("/arm-io/aop", NULL, path, true, 0, true))
        printf("FDT: %s: reserving the AOP firmware segments failed\n", path);
    else
        printf("FDT: %s: AOP firmware segments reserved\n", path);

    return 0;
}

struct isp_segment_ranges {
    u64 phys;
    u64 iova;
    u64 remap;
    u32 size;
    u32 unk;
} PACKED;

/*
 * The firmware's main-memory IOVA window in /reserved-memory/isp-heap is at most 64 MiB
 * (32 MiB on T6040/T6041, 20 MiB on T8132); the kernel allocates shared DMA buffers right above
 * isp-heap, so __TEXT and __DATA must fit inside isp-heap's window rather than the old 64 MiB cap.
 */
#define ISP_FW_WINDOW_MAX (64 * SZ_1M)

static bool dt_isp_has_placeholders(void)
{
    int resv = fdt_path_offset(dt, "/reserved-memory");
    return resv >= 0 && fdt_subnode_offset(dt, resv, "isp-firmware-text") >= 0 &&
           fdt_subnode_offset(dt, resv, "isp-firmware-data") >= 0;
}

/*
 * The ISP node: the one the isp alias names or, on a tree with firmware placeholders but no isp
 * alias (the M4 Pro MacBooks' t604x-j614-j616.dtsi), the one node whose first memory region is
 * the isp-firmware-text placeholder.
 */
static int dt_isp_node(void)
{
    int node = fdt_path_offset(dt, "isp");
    if (node >= 0 || !dt_isp_has_placeholders())
        return node;
    int resv = fdt_path_offset(dt, "/reserved-memory");
    u32 text = fdt_get_phandle(dt, fdt_subnode_offset(dt, resv, "isp-firmware-text"));
    int found = -FDT_ERR_NOTFOUND;
    if (!text)
        return found;
    for (node = fdt_next_node(dt, -1, NULL); node >= 0; node = fdt_next_node(dt, node, NULL)) {
        int len;
        const fdt32_t *mr = fdt_getprop(dt, node, "memory-region", &len);
        if (!mr || len < (int)sizeof(*mr) || fdt32_ld(mr) != text)
            continue;
        if (found >= 0)
            return -FDT_ERR_NOTFOUND;
        found = node;
    }
    return found;
}

/*
 * Placeholder-driven ISP handoff (T6040/T6041 and any tree with /reserved-memory/isp-firmware-text
 * and isp-firmware-data): iBoot loads the firmware and Linux starts it as iBoot left it. Fill the
 * kernel DT's placeholders from this boot's ADT segment-ranges within dart-isp vm-base + isp-heap,
 * and when the first ISP DART carries apple,dapf-ranges, replace it from ADT dapf-instance-0 via
 * dapf_t8110_ranges() (failing closed if dapf-instance-0 is missing or malformed).
 */
static int dt_fill_isp_placeholders(int fdt_node, bool require_enabled)
{
    static const char expected_names[] = "text\0data\0heap";
    static const struct {
        const char *segment;
        const char *node;
    } wanted[] = {{"__TEXT", "isp-firmware-text"}, {"__DATA", "isp-firmware-data"}};

    if (require_enabled) {
        const char *status = fdt_getprop(dt, fdt_node, "status", NULL);
        if (status && strcmp(status, "okay") && strcmp(status, "ok"))
            return 0;
    }

    const char *adt_isp_path = "/arm-io/isp0";
    const char *adt_dart_path = "/arm-io/dart-isp0";
    int adt_node = adt_path_offset(adt, adt_isp_path);
    int dart_adt = adt_path_offset(adt, adt_dart_path);
    if (adt_node < 0 || dart_adt < 0) {
        adt_isp_path = "/arm-io/isp";
        adt_dart_path = "/arm-io/dart-isp";
        adt_node = adt_path_offset(adt, adt_isp_path);
        dart_adt = adt_path_offset(adt, adt_dart_path);
    }
    if (adt_node < 0 || dart_adt < 0)
        bail("ADT: ISP or ISP DART node not found\n");

    u64 vm_base = 0;
    if (ADT_GETPROP(adt, dart_adt, "vm-base", &vm_base) != sizeof(vm_base) || !vm_base ||
        (vm_base & (SZ_16K - 1)))
        bail("ADT: %s vm-base missing or unaligned\n", adt_dart_path);

    u32 names_len = 0, ranges_len = 0;
    const char *names = adt_getprop(adt, adt_node, "segment-names", &names_len);
    const struct adt_segment_ranges *seg =
        adt_getprop(adt, adt_node, "segment-ranges", &ranges_len);
    if (!names || !seg || !ranges_len || (ranges_len % sizeof(*seg)))
        bail("ADT: %s segment-names/segment-ranges missing\n", adt_isp_path);

    u64 ram = 0, ram_size = 0;
    int chosen = adt_path_offset(adt, "/chosen");
    if (chosen < 0 || ADT_GETPROP(adt, chosen, "dram-base", &ram) != sizeof(ram) ||
        ADT_GETPROP(adt, chosen, "dram-size", &ram_size) != sizeof(ram_size) || !ram_size ||
        ram > UINT64_MAX - ram_size)
        bail("ADT: DRAM bounds missing for ISP segment validation\n");

    uint32_t isp_phandle = fdt_get_phandle(dt, fdt_node);
    int resv = fdt_path_offset(dt, "/reserved-memory");
    if (!isp_phandle || resv < 0)
        bail("FDT: ISP phandle or /reserved-memory missing\n");

    int bytes = 0;
    const char *mr_names = fdt_getprop(dt, fdt_node, "memory-region-names", &bytes);
    const fdt32_t *mr_refs = fdt_getprop(dt, fdt_node, "memory-region", &bytes);
    if (!mr_names || bytes != 3 * (int)sizeof(*mr_refs))
        bail("FDT: ISP memory-region layout is not text, data and heap\n");
    int names_bytes = 0;
    mr_names = fdt_getprop(dt, fdt_node, "memory-region-names", &names_bytes);
    if (!mr_names || names_bytes != sizeof(expected_names) ||
        memcmp(mr_names, expected_names, sizeof(expected_names)))
        bail("FDT: ISP memory-region-names are not text, data and heap\n");

    int heap = fdt_subnode_offset(dt, resv, "isp-heap");
    for (size_t w = 0; w < ARRAY_SIZE(wanted); w++) {
        int sub = fdt_subnode_offset(dt, resv, wanted[w].node);
        if (sub < 0 || fdt_node_offset_by_phandle(dt, fdt32_ld(mr_refs + w)) != sub)
            bail("FDT: ISP region %zu does not match /reserved-memory/%s\n", w, wanted[w].node);
    }
    if (heap < 0 || fdt_node_offset_by_phandle(dt, fdt32_ld(mr_refs + 2)) != heap)
        bail("FDT: ISP heap region does not match /reserved-memory/isp-heap\n");

    const fdt32_t *map = fdt_getprop(dt, heap, "iommu-addresses", &bytes);
    if (!map || bytes != 5 * (int)sizeof(*map) || fdt32_ld(map) != isp_phandle)
        bail("FDT: /reserved-memory/isp-heap has no valid iommu-addresses window\n");
    u64 heap_base = ((u64)fdt32_ld(map + 1) << 32) | fdt32_ld(map + 2);
    u64 window_size = ((u64)fdt32_ld(map + 3) << 32) | fdt32_ld(map + 4);
    if (heap_base != vm_base || !window_size || (window_size & (SZ_16K - 1)) ||
        window_size > ISP_FW_WINDOW_MAX || vm_base > UINT64_MAX - window_size)
        bail("FDT: isp-heap window 0x%lx+0x%lx does not match %s vm-base 0x%lx\n", heap_base,
             window_size, adt_dart_path, vm_base);

    struct adt_segment_ranges found[ARRAY_SIZE(wanted)] = {0};
    unsigned int seen = 0;
    unsigned int count = ranges_len / sizeof(*seg);
    const char *name = names;
    for (unsigned int i = 0; i < count && name < names + names_len; i++) {
        const char *end = memchr(name, ';', names + names_len - name);
        size_t len = end ? (size_t)(end - name) : strnlen(name, names + names_len - name);

        for (size_t w = 0; w < ARRAY_SIZE(wanted); w++) {
            if (len != strlen(wanted[w].segment) || memcmp(name, wanted[w].segment, len))
                continue;
            if (seen & (1U << w))
                bail("ADT: duplicate ISP segment %s\n", wanted[w].segment);
            u64 aligned_size = ALIGN_UP((u64)seg[i].size, SZ_16K);
            if (!seg[i].size || aligned_size > window_size || (seg[i].phys & (SZ_16K - 1)) ||
                (seg[i].remap & (SZ_16K - 1)) || seg[i].remap < vm_base ||
                seg[i].remap - vm_base > window_size - aligned_size)
                bail("ADT: ISP segment %s outside firmware window 0x%lx+0x%lx\n", wanted[w].segment,
                     vm_base, window_size);
            if (seg[i].phys < ram || seg[i].phys - ram >= ram_size ||
                aligned_size > ram_size - (seg[i].phys - ram))
                bail("ADT: ISP segment %s outside DRAM\n", wanted[w].segment);

            found[w] = seg[i];
            found[w].size = aligned_size;
            seen |= 1U << w;
        }
        if (!end)
            break;
        name = end + 1;
    }

    if (seen != ((1U << ARRAY_SIZE(wanted)) - 1))
        bail("ADT: ISP __TEXT/__DATA segments incomplete\n");
    if ((found[0].phys < found[1].phys + found[1].size &&
         found[1].phys < found[0].phys + found[0].size) ||
        (found[0].remap < found[1].remap + found[1].size &&
         found[1].remap < found[0].remap + found[0].size))
        bail("ADT: ISP segments overlap\n");

    int iommus_len = 0;
    const fdt32_t *iommus = fdt_getprop(dt, fdt_node, "iommus", &iommus_len);
    uint32_t dart_ph = (iommus && iommus_len >= (int)sizeof(*iommus)) ? fdt32_ld(iommus) : 0;
    int dart_fdt = dart_ph ? fdt_node_offset_by_phandle(dt, dart_ph) : -1;
    bool sync_dapf = dart_fdt >= 0 && fdt_getprop(dt, dart_fdt, "apple,dapf-ranges", NULL) != NULL;
    struct dapf_window dapf[DAPF_T8110_MAX_SLICES];
    int dapf_count = 0;
    if (sync_dapf) {
        dapf_count = dapf_t8110_ranges(adt_dart_path, 0, dapf, ARRAY_SIZE(dapf));
        if (dapf_count < 0)
            bail("ADT: invalid %s dapf-instance-0; refusing stale apple,dapf-ranges\n",
                 adt_dart_path);
    }

    for (size_t w = 0; w < ARRAY_SIZE(wanted); w++) {
        int node = fdt_subnode_offset(dt, resv, wanted[w].node);
        if (node < 0)
            bail("FDT: missing /reserved-memory/%s\n", wanted[w].node);

        fdt64_t reg[2] = {cpu_to_fdt64(found[w].phys), cpu_to_fdt64(found[w].size)};
        fdt32_t iommu[5] = {cpu_to_fdt32(isp_phandle), cpu_to_fdt32(found[w].remap >> 32),
                            cpu_to_fdt32(found[w].remap), cpu_to_fdt32((u64)found[w].size >> 32),
                            cpu_to_fdt32(found[w].size)};
        if (fdt_setprop(dt, node, "reg", reg, sizeof(reg)) ||
            fdt_setprop_empty(dt, node, "no-map") ||
            fdt_setprop(dt, node, "iommu-addresses", iommu, sizeof(iommu)))
            bail("FDT: could not fill /reserved-memory/%s\n", wanted[w].node);
        /* the offsets moved: look the parent up again for the next segment */
        resv = fdt_path_offset(dt, "/reserved-memory");
        printf("FDT: ISP %s at 0x%lx (+0x%x), runs at 0x%lx\n", wanted[w].segment, found[w].phys,
               found[w].size, found[w].remap);
    }

    if (sync_dapf) {
        fdt64_t ranges[2 * DAPF_T8110_MAX_SLICES];
        for (int i = 0; i < dapf_count; i++) {
            ranges[2 * i] = cpu_to_fdt64(dapf[i].start);
            ranges[2 * i + 1] = cpu_to_fdt64(dapf[i].end);
        }
        dart_fdt = fdt_node_offset_by_phandle(dt, dart_ph);
        if (dart_fdt < 0 || fdt_setprop(dt, dart_fdt, "apple,dapf-ranges", ranges,
                                        2 * (size_t)dapf_count * sizeof(fdt64_t)))
            bail("FDT: could not set %s apple,dapf-ranges\n", adt_dart_path);
    }

    return 0;
}

static int dt_set_isp_fwdata(void)
{
    const char *fdt_path = "isp";
    int ret = 0;

    u64 phys, iova, size;

    int fdt_node = dt_isp_node();
    if (fdt_node < 0) {
        printf("FDT: '%s' not found\n", fdt_path);
        return 0;
    }

    if (firmware_set_fdt(dt, fdt_node, "apple,firmware-version", &os_firmware) < 0)
        bail("FDT: Could not set apple,firmware-version for %s\n", fdt_path);

    const struct fw_version_info *compat;

    switch (os_firmware.version) {
        case V13_6_1:
            compat = &fw_versions[V13_5];
            break;
        default:
            compat = &os_firmware;
            break;
    }

    if (firmware_set_fdt(dt, fdt_node, "apple,firmware-compat", compat) < 0)
        bail("FDT: Could not set apple,firmware-compat for %s\n", fdt_path);

    /* Trees with firmware placeholders take iBoot's segments instead of a loader heap. */
    if (dt_isp_has_placeholders())
        return dt_fill_isp_placeholders(fdt_node, true);

    if (isp_get_heap(&phys, &iova, &size)) {
        const char *status = fdt_getprop(dt, fdt_node, "status", NULL);

        if (!status || strcmp(status, "disabled")) {
            printf("FDT: ISP enabled but not initialized, disabling\n");
            if (fdt_setprop_string(dt, fdt_node, "status", "disabled") < 0)
                bail("FDT: failed to set status property of ISP\n");
        }

        return 0;
    }

    int adt_node = adt_path_offset(adt, "/arm-io/isp");
    if (adt_node < 0)
        adt_node = adt_path_offset(adt, "/arm-io/isp0");
    if (adt_node < 0)
        return 0;

    uint32_t dev_phandle = fdt_get_phandle(dt, fdt_node);
    if (!dev_phandle) {
        ret = fdt_generate_phandle(dt, &dev_phandle);
        if (!ret)
            ret = fdt_setprop_u32(dt, fdt_node, "phandle", dev_phandle);
        if (ret != 0)
            bail("FDT: couldn't set '%s.phandle' property: %d\n", fdt_path, ret);
    }

    int mem_node = dt_get_or_add_reserved_mem("isp-heap", "apple,asc-mem", true, phys, size);
    if (mem_node < 0)
        return -1;

    ret = dt_device_set_reserved_mem(mem_node, "isp-heap", dev_phandle, iova, size);
    if (ret < 0)
        return ret;

    return 0;
}

/* Camera handoff checks run once per boot: keep them out of .text. */
__attribute__((section(".init.t6050_isp"))) static bool
t6050_isp_segments_valid(const struct adt_segment_ranges *seg, u32 len, u64 ram, u64 ram_size)
{
    if (!seg || !len || len % sizeof(*seg) || len / sizeof(*seg) > 8 || !ram_size ||
        ram > UINT64_MAX - ram_size)
        return false;
    u64 total = 0;
    for (u32 i = 0; i < len / sizeof(*seg); i++) {
        u64 size = ALIGN_UP((u64)seg[i].size, SZ_16K);
        if (!size || (seg[i].phys & (SZ_16K - 1)) || seg[i].phys < ram ||
            seg[i].phys - ram >= ram_size || size > ram_size - (seg[i].phys - ram) ||
            seg[i].iova > UINT64_MAX - size || seg[i].remap > UINT64_MAX - size)
            return false;
        total += size;
        if (total > 64 * SZ_1M)
            return false;
        for (u32 j = 0; j < i; j++) {
            u64 prev_size = ALIGN_UP((u64)seg[j].size, SZ_16K);
            if (seg[i].phys < seg[j].phys + prev_size && seg[j].phys < seg[i].phys + size)
                return false;
        }
    }
    return true;
}

/*
 * T6050 firmware lives below Linux RAM. Publish current ADT ranges, not
 * snapshot physical addresses. The kernel allocates the small main-memory
 * tail and owns all power, DART and firmware-start operations. J716c (0x75)
 * and J714s (0x74) on 27.0, K114c (0xb9) on 27.2 and K116s (0xbc) on
 * 27.2 use the same two segment names.
 */
__attribute__((section(".init.t6050_isp"))) static int t6050_isp_add_mem_region(uint32_t phandle,
                                                                                const char *name)
{
    int node = kboot_fdt_path_exact(dt, "isp");
    if (node < 0 || fdt_appendprop_u32(dt, node, "memory-region", phandle))
        return -1;
    node = kboot_fdt_path_exact(dt, "isp");
    if (node < 0 || fdt_appendprop_string(dt, node, "memory-region-names", name))
        return -1;
    return 0;
}

static int dt_set_t6050_isp(const char **why)
{
    /* Exact paths: "/soc/isp@..." must not resolve "soc" to "soc@200000000". */
    int node = kboot_fdt_path_exact(dt, "isp");
    *why = NULL;
    if (node < 0)
        return 0;

    /*
     * Any board whose device tree describes the ISP. The camera module is the board's: the OS
     * passes the ADT isp0 sensor-type to the firmware as its platform id, as macOS does. The
     * firmware layout is checked below, segment by segment; the OS's driver selects its interface
     * by apple,firmware-version. An OS release newer than the loader knows (V_UNKNOWN) is taken
     * on that layout check alone, as the K114c's row did.
     */
    *why = "OS firmware older than 27.0";
    if (os_firmware.version != V_UNKNOWN && os_firmware.version < V27_0)
        return -1;

    int chosen = adt_path_offset(adt, "/chosen");
    int isp = adt_path_offset(adt, "/arm-io/isp0");
    u64 ram, ram_size;
    u32 len, platform, scheme = 0;
    *why = "ADT isp0, sensor type or firmware segments";
    if (chosen < 0 || isp < 0)
        return -1;
    const struct adt_segment_ranges *seg = adt_getprop(adt, isp, "segment-ranges", &len);
    if (ADT_GETPROP(adt, chosen, "dram-base", &ram) != sizeof(ram) ||
        ADT_GETPROP(adt, chosen, "dram-size", &ram_size) != sizeof(ram_size) ||
        ADT_GETPROP(adt, isp, "sensor-type", &platform) != sizeof(platform) || !platform ||
        !t6050_isp_segments_valid(seg, len, ram, ram_size) || len != 2 * sizeof(*seg) ||
        seg[0].iova != 0 || seg[0].size != 0xc1c000 || seg[1].iova != 0xc1c000 ||
        seg[1].size != 0x13d0000 || seg[0].remap != 0x10000000000 || seg[1].remap != 0x10000c1c000)
        return -1;
    ADT_GETPROP(adt, isp, "cam-connections-scheme", &scheme);

    *why = "device tree update";
    uint32_t owner = fdt_get_phandle(dt, node);
    if (!owner && (fdt_generate_phandle(dt, &owner) || fdt_setprop_u32(dt, node, "phandle", owner)))
        return -1;
    if (fdt_getprop(dt, node, "memory-region", NULL))
        return -1;
    const char *names[] = {"text", "data"};
    for (unsigned int i = 0; i < 2; i++) {
        char name[64];
        snprintf(name, sizeof(name), "isp-firmware-%s@%lx", names[i], seg[i].phys);
        int mem = dt_get_or_add_reserved_mem(name, "apple,asc-mem", true, seg[i].phys, seg[i].size);
        if (mem < 0 || dt_device_set_reserved_mem(mem, name, owner, seg[i].remap, seg[i].size))
            return -1;
        uint32_t phandle = fdt_get_phandle(dt, mem);
        if (!phandle || t6050_isp_add_mem_region(phandle, names[i]))
            return -1;
    }

    int reserved = fdt_path_offset(dt, "/reserved-memory");
    int mem = fdt_add_subnode(dt, reserved, "isp-main-memory");
    uint32_t phandle;
    if (mem < 0 || fdt_generate_phandle(dt, &phandle) ||
        fdt_setprop_u32(dt, mem, "phandle", phandle) ||
        dt_device_set_reserved_mem(mem, "isp-main-memory", owner, 0x10000000000, 0x2000000) ||
        t6050_isp_add_mem_region(phandle, "heap"))
        return -1;

    node = kboot_fdt_path_exact(dt, "isp");
    if (node < 0 || firmware_set_fdt(dt, node, "apple,firmware-version", &os_firmware) ||
        fdt_setprop_u32(dt, node, "apple,platform-id", platform) ||
        fdt_setprop_u32(dt, node, "apple,cam-connections-scheme", scheme))
        return -1;

    const char *aliases[] = {"isp-dart0", "isp-dart1", "isp-dart2", "isp"};
    for (unsigned int i = 0; i < ARRAY_SIZE(aliases); i++) {
        node = kboot_fdt_path_exact(dt, aliases[i]);
        if (node < 0 || fdt_setprop_string(dt, node, "status", "okay"))
            return -1;
    }
    printf("FDT: T6050 ISP: text at 0x%lx size 0x%x; data at 0x%lx size 0x%x; main memory 32 MiB; "
           "platform 0x%x scheme 0x%x\n",
           seg[0].phys, seg[0].size, seg[1].phys, seg[1].size, platform, scheme);
    return 0;
}

/* All or nothing: a refused or half-done hand-off leaves the device tree as it was. */
static int dt_t6050_isp_transaction(void)
{
    void *original = dt;
    size_t capacity = fdt_totalsize(original);
    void *scratch = malloc(capacity);
    const char *why;
    if (!scratch) {
        printf("FDT: no space for camera handoff; leaving it disabled\n");
        return 0;
    }
    memcpy(scratch, original, capacity);
    dt = scratch;
    if (!dt_set_t6050_isp(&why))
        memcpy(original, scratch, capacity);
    else
        printf("FDT: rejected T6050 ISP handoff (%s); leaving it disabled\n", why);
    dt = original;
    free(scratch);
    return 0;
}

#ifdef ESP_STAGE2
/*
 * Match the ISP's DART through both trees. The named filter bank lets Linux
 * replay the loader's filter after sleep, without changing existing tables.
 */
static int dt_set_isp_dapf(void)
{
    int isp = dt_isp_node();
    if (isp < 0 || fdt_getprop(dt, isp, "apple,dapf-ranges", NULL))
        return 0;
    const char *status = fdt_getprop(dt, isp, "status", NULL);
    if (status && strcmp(status, "okay") && strcmp(status, "ok"))
        return 0;

    int adt_isp = adt_path_offset(adt, "/arm-io/isp");
    if (adt_isp < 0)
        adt_isp = adt_path_offset(adt, "/arm-io/isp0");
    if (adt_isp < 0)
        return 0;
    struct dt_dart_match matched;
    u64 base, size;
    int dart = dt_match_device_dart(isp, adt_isp, &matched);
    if (dart < 0 || fdt_getprop(dt, dart, "apple,dapf-ranges", NULL) ||
        fdt_getprop(dt, dart, "apple,dapf-r0", NULL) ||
        fdt_getprop(dt, dart, "apple,dapf-ctrl", NULL) ||
        fdt_getprop(dt, dart, "apple,dapf-r20", NULL) ||
        dt_get_named_reg(dart, "dapf", &base, &size))
        return 0;
    status = fdt_getprop(dt, dart, "status", NULL);
    if (status && strcmp(status, "okay") && strcmp(status, "ok"))
        return 0;

    char path[64];
    snprintf(path, sizeof(path), "/arm-io/%s", adt_get_name(adt, matched.adt_node));
    struct dapf_window ranges[DAPF_T8110_MAX_SLICES];
    u32 ctrl[DAPF_T8110_MAX_SLICES], r20[DAPF_T8110_MAX_SLICES];
    int count = dapf_t8110_replay_ranges(path, base, size, ranges, ctrl, r20, ARRAY_SIZE(ranges));
    if (count < 0)
        return -1;

    fdt64_t fdt_ranges[2 * DAPF_T8110_MAX_SLICES];
    fdt32_t fdt_ctrl[DAPF_T8110_MAX_SLICES], fdt_r20[DAPF_T8110_MAX_SLICES];
    for (int i = 0; i < count; i++) {
        fdt_ranges[2 * i] = cpu_to_fdt64(ranges[i].start);
        fdt_ranges[2 * i + 1] = cpu_to_fdt64(ranges[i].end);
        fdt_ctrl[i] = cpu_to_fdt32(ctrl[i]);
        fdt_r20[i] = cpu_to_fdt32(r20[i]);
    }
    if (fdt_setprop(dt, dart, "apple,dapf-ranges", fdt_ranges, 2 * count * sizeof(*fdt_ranges)) ||
        fdt_setprop(dt, dart, "apple,dapf-ctrl", fdt_ctrl, count * sizeof(*fdt_ctrl)) ||
        fdt_setprop(dt, dart, "apple,dapf-r20", fdt_r20, count * sizeof(*fdt_r20))) {
        fdt_delprop(dt, dart, "apple,dapf-ranges");
        fdt_delprop(dt, dart, "apple,dapf-ctrl");
        fdt_delprop(dt, dart, "apple,dapf-r20");
        return -1;
    }
    printf("FDT: %s: %d address filter entries for sleep replay\n", path, count);
    return 0;
}
#endif

/*
 * The camera is optional. Without a valid ADT firmware description, or if its firmware or heap
 * reservation fails, disable the ISP and boot on without it instead of failing the whole handoff.
 */
static int dt_set_isp(void)
{
    u64 heap_phys, heap_iova, heap_size;

    if (chip_id == T6050)
        return dt_t6050_isp_transaction();

    /* J614s consumes the boot firmware's segments after DAPF setup. */
    if (chip_id == T6040 && board_id == 4 && adt_is_compatible(adt, 0, "J614sAP") &&
        !fdt_node_check_compatible(dt, 0, "apple,j614s"))
        return 0;

    /* Trees with firmware placeholders fill them in dt_set_isp_fwdata() without asc-firmware. */
    if (dt_isp_has_placeholders()) {
        if (!dt_set_isp_fwdata())
            goto replay;
        int resv = fdt_path_offset(dt, "/reserved-memory");
        static const char *const placeholders[] = {"isp-firmware-text", "isp-firmware-data"};
        for (unsigned int i = 0; resv >= 0 && i < ARRAY_SIZE(placeholders); i++) {
            int p = fdt_subnode_offset(dt, resv, placeholders[i]);
            if (p >= 0 && fdt_setprop_string(dt, p, "status", "disabled") < 0)
                return -1;
            resv = fdt_path_offset(dt, "/reserved-memory");
        }
    } else if (isp_is_isp17a() && isp_get_heap(&heap_phys, &heap_iova, &heap_size)) {
        /* An ISP17a that isp_init() did not bring up has no firmware to reserve. */
        if (!dt_set_isp_fwdata())
            goto replay;
    } else if (!dt_reserve_asc_firmware("/arm-io/isp", "/arm-io/isp0", "isp", false,
                                        isp_iova_base()) &&
               !dt_set_isp_fwdata()) {
        goto replay;
    }

    int node = dt_isp_node();
    if (node < 0)
        return -1;
    printf("FDT: ISP firmware or heap not reserved, disabling the ISP\n");
    if (fdt_setprop_string(dt, node, "status", "disabled") < 0)
        return -1;
    return 0;

replay:
#ifdef ESP_STAGE2
    if (dt_set_isp_dapf())
        printf("FDT: ISP DART address filter handoff failed\n");
#endif
    return 0;
}

/*
 * T8132: iBoot loads the camera firmware, and the kernel starts it as iBoot left it. The
 * segments move with the boot firmware, so the device tree describes the ISP disabled, with empty
 * placeholders isp-firmware-text and isp-firmware-data and an isp-heap window for the
 * firmware's main memory. Fill the placeholders from this boot's ADT isp segment-ranges: reg,
 * and iommu-addresses where the firmware runs them. Then set the platform ID from the ADT's
 * sensor-type, copy the ISP DART's address filter windows into apple,dapf-ranges, and enable the
 * ISP and its DARTs.
 */
#define J713_ISP_DAPF_SLICES 16

/*
 * The register words the ISP driver writes to every slice of its DART's address filter, at each
 * of the slice's offsets (DAPF_CTRL0_ISP, DAPF_CTRL1 and DAPF_CTRL2_ISP in the Linux driver): the
 * window control word at 0x00, of which only bits 7:0 read back; the second control word at 0x04;
 * and the stream ID mask at 0x20, stream 0 only. An ADT record with other words is not what the
 * driver would program, so it is refused.
 */
#define J713_ISP_DAPF_CTRL0   0x31
#define J713_ISP_DAPF_CTRL1   0
#define J713_ISP_DAPF_SIDMASK 0x1

static int dt_set_j713_isp_one(unsigned int unused)
{
    static const char dt_names[] = "text\0data\0heap";
    static const char adt_names[] = "__TEXT;__DATA";
    static const char *const paths[] = {"/reserved-memory/isp-firmware-text",
                                        "/reserved-memory/isp-firmware-data",
                                        "/reserved-memory/isp-heap"};
    const struct adt_segment_ranges *segments;
    const fdt32_t *refs, *map;
    const fdt64_t *reg;
    u64 phys[2], iova[2], size[2], heap_base, heap_size, dram_base, dram_size;
    u32 isp_phandle, sensor, darts[3], len;
    int isp, node, bytes;

    UNUSED(unused);
    isp = fdt_node_offset_by_compatible(dt, -1, "apple,t8132-isp");
    isp_phandle = fdt_get_phandle(dt, isp);
    const char *names = fdt_getprop(dt, isp, "memory-region-names", &bytes);
    if (!isp_phandle || !names || bytes != sizeof(dt_names) ||
        memcmp(names, dt_names, sizeof(dt_names)))
        bail("FDT: J713 ISP memory regions are not text, data and heap\n");
    refs = fdt_getprop(dt, isp, "memory-region", &bytes);
    if (!refs || bytes != 3 * sizeof(*refs))
        bail("FDT: J713 ISP has no three memory regions\n");
    for (int i = 0; i < 3; i++) {
        node = fdt_path_offset(dt, paths[i]);
        if (node < 0 || fdt_node_offset_by_phandle(dt, fdt32_ld(refs + i)) != node)
            bail("FDT: J713 ISP region %d is not %s\n", i, paths[i]);
        if (i < 2) {
            reg = fdt_getprop(dt, node, "reg", &bytes);
            if (reg && (bytes != 2 * sizeof(*reg) || fdt64_ld(reg) || fdt64_ld(reg + 1)))
                bail("FDT: %s is not an empty placeholder\n", paths[i]);
        }
    }
    map = fdt_getprop(dt, fdt_path_offset(dt, paths[2]), "iommu-addresses", &bytes);
    if (!map || bytes != 5 * sizeof(*map) || fdt32_ld(map) != isp_phandle)
        bail("FDT: J713 ISP heap has no window\n");
    heap_base = ((u64)fdt32_ld(map + 1) << 32) | fdt32_ld(map + 2);
    heap_size = ((u64)fdt32_ld(map + 3) << 32) | fdt32_ld(map + 4);
    if (heap_base != 0x10000000000ULL || !heap_size || heap_size > 64 * SZ_1M)
        bail("FDT: J713 ISP heap window 0x%lx+0x%lx unexpected\n", heap_base, heap_size);
    refs = fdt_getprop(dt, isp, "iommus", &bytes);
    if (!refs || bytes != 6 * sizeof(*refs))
        bail("FDT: J713 ISP has no three DARTs\n");
    for (int i = 0; i < 3; i++)
        darts[i] = fdt32_ld(refs + 2 * i);

    int chosen = adt_path_offset(adt, "/chosen");
    int adt_isp = adt_path_offset(adt, "/arm-io/isp");
    if (chosen < 0 || adt_isp < 0 ||
        ADT_GETPROP(adt, chosen, "dram-base", &dram_base) != sizeof(dram_base) ||
        ADT_GETPROP(adt, chosen, "dram-size", &dram_size) != sizeof(dram_size) || !dram_size ||
        dram_base > UINT64_MAX - dram_size)
        bail("ADT: J713 ISP or DRAM bounds missing\n");
    const char *segment_names = adt_getprop(adt, adt_isp, "segment-names", &len);
    if (!segment_names || len != sizeof(adt_names) || memcmp(segment_names, adt_names, len))
        bail("ADT: J713 ISP segments are not __TEXT;__DATA\n");
    segments = adt_getprop(adt, adt_isp, "segment-ranges", &len);
    if (!segments || len != 2 * sizeof(*segments))
        bail("ADT: J713 ISP has no two segment ranges\n");
    if (ADT_GETPROP(adt, adt_isp, "sensor-type", &sensor) != sizeof(sensor) || !sensor)
        bail("ADT: J713 ISP has no sensor-type\n");
    for (int i = 0; i < 2; i++) {
        phys[i] = segments[i].phys;
        iova[i] = segments[i].remap;
        size[i] = ALIGN_UP((u64)segments[i].size, SZ_16K);
        if (!size[i] || size[i] > heap_size || (phys[i] & (SZ_16K - 1)) ||
            (iova[i] & (SZ_16K - 1)) || phys[i] < dram_base || size[i] > dram_size ||
            phys[i] - dram_base > dram_size - size[i])
            bail("ADT: J713 ISP segment %d 0x%lx+0x%lx outside DRAM\n", i, phys[i], size[i]);
    }
    /*
     * The firmware's memory ends at the first 2 MiB boundary above DATA (0x13ec000 -> 20 MiB on
     * 26.6.2). A firmware whose DATA ends past the tree's window (27.2: 0x1aec000) gets the
     * window grown to that boundary, within the 64 MiB the window may span; it never shrinks.
     */
    u64 heap_grow = 0;
    if (iova[1] >= heap_base && iova[1] - heap_base < 64 * SZ_1M && size[1] <= 64 * SZ_1M &&
        iova[1] + size[1] > heap_base + heap_size) {
        u64 top = ALIGN_UP(iova[1] + size[1], 2 * SZ_1M);
        if (top - heap_base > 64 * SZ_1M)
            bail("ADT: J713 ISP DATA ends at 0x%lx, past a 64 MiB firmware window\n",
                 iova[1] + size[1]);
        printf("FDT: J713 ISP DATA ends at 0x%lx; firmware window 0x%lx -> 0x%lx\n",
               iova[1] + size[1], heap_size, top - heap_base);
        heap_grow = top - heap_base;
        heap_size = heap_grow;
    }
    /* TEXT at the start of the firmware's memory, DATA right above it, both below the heap top. */
    if (iova[0] != heap_base || iova[1] != iova[0] + size[0] ||
        size[1] > heap_base + heap_size - iova[1] ||
        (phys[0] < phys[1] + size[1] && phys[1] < phys[0] + size[0]))
        bail("ADT: J713 ISP segments at 0x%lx and 0x%lx do not fit the firmware window\n", iova[0],
             iova[1]);

    /*
     * The ISP DART's address filter, which the ISP loses at each power-down: the kernel
     * programs it before every firmware start, writing the same register words to every
     * slice, so only records with those words are accepted. Without a usable filter the ISP is
     * still handed over, without apple,dapf-ranges: a kernel with its own table keeps working,
     * and one that needs the property leaves the camera off and says why.
     */
    u64 ranges[2 * J713_ISP_DAPF_SLICES];
    fdt64_t dapf[2 * J713_ISP_DAPF_SLICES];
    int dapf_count = dapf_t8132_ranges("/arm-io/dart-isp", J713_ISP_DAPF_CTRL0, J713_ISP_DAPF_CTRL1,
                                       J713_ISP_DAPF_SIDMASK, ranges, J713_ISP_DAPF_SLICES);
    if (dapf_count <= 0) {
        printf("ADT: J713 ISP DART has no usable address filter; handing over without "
               "apple,dapf-ranges\n");
        dapf_count = 0;
    }
    for (int i = 0; i < 2 * dapf_count; i++)
        dapf[i] = cpu_to_fdt64(ranges[i]);

    for (int i = 0; i < 2; i++) {
        fdt64_t range[2] = {cpu_to_fdt64(phys[i]), cpu_to_fdt64(size[i])};
        int ret;

        node = fdt_path_offset(dt, paths[i]);
        if (node < 0 || fdt_setprop(dt, node, "reg", range, sizeof(range)))
            return -1;
        node = fdt_path_offset(dt, paths[i]);
        if (node < 0 || fdt_setprop_empty(dt, node, "no-map"))
            return -1;
        node = fdt_path_offset(dt, paths[i]);
        if (node < 0 || fdt_setprop_string(dt, node, "status", "okay"))
            return -1;
        node = fdt_path_offset(dt, paths[i]);
        ret = node < 0 ? node : fdt_delprop(dt, node, "iommu-addresses");
        if (ret && ret != -FDT_ERR_NOTFOUND)
            return -1;
        node = fdt_path_offset(dt, paths[i]);
        if (node < 0 || dt_device_set_reserved_mem(node, paths[i], isp_phandle, iova[i], size[i]))
            return -1;
        printf("FDT: J713 ISP %s at 0x%lx (+0x%lx), runs at 0x%lx\n", i ? "DATA" : "TEXT", phys[i],
               size[i], iova[i]);
    }
    if (heap_grow) {
        fdt32_t window[5] = {cpu_to_fdt32(isp_phandle), cpu_to_fdt32(heap_base >> 32),
                             cpu_to_fdt32((u32)heap_base), cpu_to_fdt32(heap_grow >> 32),
                             cpu_to_fdt32((u32)heap_grow)};
        node = fdt_path_offset(dt, paths[2]);
        if (node < 0 || fdt_setprop(dt, node, "iommu-addresses", window, sizeof(window)))
            return -1;
    }
    isp = fdt_node_offset_by_phandle(dt, isp_phandle);
    if (isp < 0 || fdt_setprop_u32(dt, isp, "apple,platform-id", sensor))
        return -1;
    isp = fdt_node_offset_by_phandle(dt, isp_phandle);
    if (isp < 0)
        return -1;
    if (dapf_count) {
        if (fdt_setprop(dt, isp, "apple,dapf-ranges", dapf, 2 * dapf_count * sizeof(*dapf)))
            return -1;
    } else {
        /* A filter already in the tree is not this boot's: drop it. */
        int ret = fdt_delprop(dt, isp, "apple,dapf-ranges");
        if (ret && ret != -FDT_ERR_NOTFOUND)
            return -1;
    }
    isp = fdt_node_offset_by_phandle(dt, isp_phandle);
    if (isp < 0 || fdt_setprop_string(dt, isp, "status", "okay"))
        return -1;
    for (int i = 0; i < 3; i++) {
        int dart = fdt_node_offset_by_phandle(dt, darts[i]);
        if (dart < 0 || fdt_setprop_string(dt, dart, "status", "okay"))
            return -1;
    }
    printf("FDT: J713 ISP handed over, platform ID 0x%x, %d address filter windows\n", sensor,
           dapf_count);
    return 0;
}

/*
 * Only a disabled ISP with the placeholders is a handoff target, on any T8132 machine: the tree
 * asks for the handoff by describing the ISP disabled with isp-firmware-text, isp-firmware-data
 * and the isp-heap window, as t8132-isp.dtsi does for every T8132 laptop. A tree without them (no
 * camera, or a kernel that reserves the firmware itself and enables the ISP) is left as it is. A
 * refused handoff leaves the camera disabled; the boot goes on.
 */
static void dt_set_j713_isp(void)
{
    if (chip_id != T8132)
        return;
    int isp = fdt_node_offset_by_compatible(dt, -1, "apple,t8132-isp");
    const char *status = isp < 0 ? NULL : fdt_getprop(dt, isp, "status", NULL);
    if (!status || strcmp(status, "disabled") ||
        fdt_path_offset(dt, "/reserved-memory/isp-firmware-text") < 0 ||
        fdt_path_offset(dt, "/reserved-memory/isp-firmware-data") < 0 ||
        fdt_path_offset(dt, "/reserved-memory/isp-heap") < 0)
        return;
    if (dt_display_transaction(dt_set_j713_isp_one, 0))
        printf("FDT: J713 ISP handoff refused; keeping the camera disabled\n");
}

/*
 * T8152 camera: keep the firmware iBoot preloaded and tell the kernel where it is. Nothing is
 * powered, mapped or started here; the ISP node and its DARTs keep the status the device tree
 * gave them (disabled until the kernel has an RTKit transport for this coprocessor).
 *
 * The tree asks for it the way the J614s and the other placeholder trees do: an apple,t8152-isp
 * node whose text, data and heap memory regions are /reserved-memory/isp-firmware-text,
 * isp-firmware-data and the isp-heap window. dt_fill_isp_placeholders(), shared with them, fills
 * the two placeholders from this boot's ADT (reg, no-map, and iommu-addresses at each segment's
 * remap address inside the dart-isp vm-base window). Around it, what is particular to this
 * firmware: the ADT must describe it preloaded (iop-isp-nub pre-loaded = 1, the nub's
 * segment-ranges the same as the ISP's, exactly __TEXT;__DATA) and in DRAM below the memory the
 * OS is given; and the CRC-32 of each reserved range (aurora,isp-text-crc32 and
 * aurora,isp-data-crc32 in /chosen, as the AVE ones), the ADT sensor-type as apple,platform-id and
 * the nub's firmware UUID as apple,firmware-uuid are published with it.
 */
static const char *t8152_isp_why;

static int dt_set_t8152_isp_one(unsigned int unused)
{
    static const char adt_names[] = "__TEXT;__DATA";
    static const char *const paths[] = {"/reserved-memory/isp-firmware-text",
                                        "/reserved-memory/isp-firmware-data"};
    static const char *const crc_props[] = {"aurora,isp-text-crc32", "aurora,isp-data-crc32"};
    const struct adt_segment_ranges *segments, *nub_segments;
    u32 isp_phandle, sensor, preloaded, len, nub_len;
    int isp, node, bytes;

    UNUSED(unused);

    /* The boot firmware's side: a preloaded RTKit image of exactly __TEXT and __DATA. */
    t8152_isp_why = "the ADT does not describe a preloaded __TEXT;__DATA ISP firmware";
    int adt_isp = adt_path_offset(adt, "/arm-io/isp");
    int adt_nub = adt_path_offset(adt, "/arm-io/isp/iop-isp-nub");
    if (adt_isp < 0 || adt_nub < 0 || adt_path_offset(adt, "/arm-io/isp0") >= 0)
        return -1;
    if (ADT_GETPROP(adt, adt_nub, "pre-loaded", &preloaded) != sizeof(preloaded) || preloaded != 1)
        return -1;
    const char *segment_names = adt_getprop(adt, adt_isp, "segment-names", &len);
    if (!segment_names || len != sizeof(adt_names) || memcmp(segment_names, adt_names, len))
        return -1;
    segments = adt_getprop(adt, adt_isp, "segment-ranges", &len);
    nub_segments = adt_getprop(adt, adt_nub, "segment-ranges", &nub_len);
    if (!segments || len != 2 * sizeof(*segments) || !nub_segments || nub_len != len ||
        memcmp(segments, nub_segments, len))
        return -1;
    if (ADT_GETPROP(adt, adt_isp, "sensor-type", &sensor) != sizeof(sensor) || !sensor)
        return -1;
    /* The firmware's identity is published when the nub carries it; it is not required. */
    const char *uuid = adt_getprop(adt, adt_nub, "uuid", &len);
    if (uuid && (len != 37 || uuid[len - 1]))
        uuid = NULL;

    /* Below the memory the OS is given: iBoot's own area, nothing aura or the kernel allocates. */
    t8152_isp_why = "a firmware segment is not below the OS memory";
    for (int i = 0; i < 2; i++) {
        u64 size = ALIGN_UP((u64)segments[i].size, SZ_16K);
        if (segments[i].phys > UINT64_MAX - size ||
            segments[i].phys + size > cur_boot_args.phys_base)
            return -1;
    }

    /* The shared placeholder fill; it logs its own reason when it refuses. */
    t8152_isp_why = "the placeholder handoff refused it";
    isp = fdt_node_offset_by_compatible(dt, -1, "apple,t8152-isp");
    isp_phandle = isp < 0 ? 0 : fdt_get_phandle(dt, isp);
    if (!isp_phandle || dt_fill_isp_placeholders(isp, false))
        return -1;

    t8152_isp_why = "the device tree could not be updated";
    for (int i = 0; i < 2; i++) {
        char value[9];

        /* The CRC covers exactly the bytes of the node's reg, as filled above. */
        node = fdt_path_offset(dt, paths[i]);
        const fdt64_t *reg = node < 0 ? NULL : fdt_getprop(dt, node, "reg", &bytes);
        if (!reg || bytes != 2 * sizeof(*reg))
            return -1;
        u64 phys = fdt64_ld(reg), size = fdt64_ld(reg + 1);
        snprintf(value, sizeof(value), "%08x", tinf_crc32((void *)phys, size));
        node = fdt_path_offset(dt, "/chosen");
        if (node < 0 || fdt_setprop_string(dt, node, crc_props[i], value))
            return -1;
        printf("FDT: T8152 ISP %s at 0x%lx (+0x%lx), CRC-32 %s\n", i ? "DATA" : "TEXT", phys, size,
               value);
    }
    isp = fdt_node_offset_by_phandle(dt, isp_phandle);
    if (isp < 0 || fdt_setprop_u32(dt, isp, "apple,platform-id", sensor))
        return -1;
    isp = fdt_node_offset_by_phandle(dt, isp_phandle);
    if (isp < 0 || (uuid && fdt_setprop_string(dt, isp, "apple,firmware-uuid", uuid)))
        return -1;
    printf("FDT: T8152 ISP firmware %s kept, platform ID 0x%x; the ISP is not started\n",
           uuid ? uuid : "(no UUID)", sensor);
    return 0;
}

/*
 * Any T8152 tree with an apple,t8152-isp node and the placeholders is a target; any other tree is
 * left as it is. A refused handoff leaves the placeholders empty and makes sure the ISP node is
 * disabled: a kernel must not start a camera coprocessor whose firmware was not kept.
 */
static void dt_set_t8152_isp(void)
{
    if (fdt_node_offset_by_compatible(dt, -1, "apple,t8152-isp") < 0 || !dt_isp_has_placeholders())
        return;
    t8152_isp_why = "out of memory";
    if (!dt_display_transaction(dt_set_t8152_isp_one, 0))
        return;
    printf("FDT: T8152 ISP firmware not handed over: %s\n", t8152_isp_why);
    int isp = fdt_node_offset_by_compatible(dt, -1, "apple,t8152-isp");
    const char *status = isp < 0 ? NULL : fdt_getprop(dt, isp, "status", NULL);
    if (isp >= 0 && (!status || strcmp(status, "disabled")) &&
        fdt_setprop_string(dt, isp, "status", "disabled"))
        printf("FDT: T8152 ISP could not be disabled\n");
}

/* J700 is sold both with and without a built-in Touch ID sensor.  A paired
 * external keyboard is not evidence of the SPI sensor: iBoot omits spi2 from
 * the ADT on the sensorless variant.  Leave every other machine unchanged. */
static int dt_disable_missing_j700_touch_id(void)
{
    if (fdt_node_check_compatible(dt, 0, "apple,j700") != 0)
        return 0;
    if (adt_path_offset(adt, "/arm-io") < 0)
        return -1;
    if (adt_path_offset(adt, "/arm-io/spi2") >= 0)
        return 0;

    int sensor = fdt_node_offset_by_compatible(dt, -1, "apple,mesa-fingerprint");
    if (sensor == -FDT_ERR_NOTFOUND)
        return 0;
    if (sensor < 0)
        return -1;
    int controller = fdt_parent_offset(dt, sensor);
    if (controller < 0 || fdt_node_check_compatible(dt, controller, "apple,t8140-spi") != 0)
        return -1;

    /* The parent gate prevents probing either the absent controller or child. */
    if (fdt_setprop_string(dt, controller, "status", "disabled") < 0)
        return -1;
    printf("FDT: disabled J700 Touch ID controller absent from ADT\n");
    return 0;
}

static int dt_disable_missing_devs(const char *adt_prefix, const char *dt_prefix, int max_devs,
                                   int regnum)
{
    int ret = -1;
    int adt_prefix_len = strlen(adt_prefix);
    int dt_prefix_len = strlen(dt_prefix);

    int acnt = 0, phcnt = 0;
    u64 *addrs = calloc(max_devs, sizeof(u64));
    int max_phandles = max_devs * 5; // Allow up to 5 extra nodes per device
    u32 *phandles = calloc(max_phandles, sizeof(u32));
    if (!addrs || !phandles)
        bail_cleanup("FDT: out of memory\n");

    int path[8];
    int node = adt_path_offset_trace(adt, "/arm-io", path);
    if (node < 0)
        bail_cleanup("ADT: /arm-io not found\n");

    int pp = 0;
    while (path[pp])
        pp++;
    path[pp + 1] = 0;

    u32 die_count;
    if (ADT_GETPROP(adt, node, "die-count", &die_count) < 0) {
        die_count = 1;
    }
    if (die_count > 8) {
        printf("ADT: limiting die-count from %u to 8\n", die_count);
        die_count = 8;
    }

    /* Find ADT registers */
    ADT_FOREACH_CHILD(adt, node)
    {
        const char *name = adt_get_name(adt, node);
        if (!name || strncmp(name, adt_prefix, adt_prefix_len))
            continue;

        if (name[adt_prefix_len] && (name[adt_prefix_len] < '0' || name[adt_prefix_len] > '9'))
            continue;

        if (acnt >= max_devs)
            bail_cleanup("ADT: too many /arm-io/%s devices\n", adt_prefix);

        path[pp] = node;
        if (adt_get_reg(adt, path, "reg", regnum, &addrs[acnt++], NULL) < 0)
            bail_cleanup("Error getting /arm-io/%s regs\n", name);
    }

    for (u32 die = 0; die < die_count; ++die) {
        char path[32] = "/soc";

        if (die_count > 1) {
            // pre-linux submission multi-die path
            // can probably removed the next time someone read this comment.
            snprintf(path, sizeof(path), "/soc/die%u", die);
            int die_node = fdt_path_offset(dt, path);
            if (die_node < 0) {
                /* this should use aliases for the soc nodes */
                u64 die_unit_addr = die * pmgr_die_stride() + 0x200000000;
                snprintf(path, sizeof(path), "/soc@%lx", die_unit_addr);
            }
        }

        int soc = fdt_path_offset(dt, path);
        if (soc < 0 && die_count == 1) {
            /* Newer trees (e.g. T6040) place their devices at the root. */
            soc = fdt_path_offset(dt, "/");
            snprintf(path, sizeof(path), "/");
        }
        if (soc < 0)
            bail("FDT: %s node not found in devtree\n", path);

        // parse ranges for address translation
        struct dt_ranges_tbl ranges[DT_MAX_RANGES] = {0};
        dt_parse_ranges(dt, soc, ranges);

        /* Disable primary devices */
        fdt_for_each_subnode(node, dt, soc)
        {
            const char *name = fdt_get_name(dt, node, NULL);
            if (strncmp(name, dt_prefix, dt_prefix_len))
                continue;

            /* Disabled descriptions may share live PHYs/DARTs with a DRD. */
            const char *status = fdt_getprop(dt, node, "status", NULL);
            if (status && !strcmp(status, "disabled"))
                continue;

            u64 addr;
            if (!dt_reg_address(dt, soc, node, &addr))
                bail_cleanup("FDT: failed to get reg property of %s\n", name);
            addr = dt_translate_address(ranges, addr);

            int i;
            for (i = 0; i < acnt; i++)
                if (addrs[i] == addr)
                    break;
            if (i < acnt)
                continue;

            /*
             * Its DARTs and PHYs, once each: devices share them, and the payload's tree decides
             * how many missing devices there are, so the list must not outgrow its allocation.
             */
            static const char *const supplier_props[] = {"iommus", "phys"};
            for (size_t p = 0; p < ARRAY_SIZE(supplier_props); p++) {
                int refs_size;
                const fdt32_t *refs = fdt_getprop(dt, node, supplier_props[p], &refs_size);
                if (!refs)
                    continue;
                if (refs_size & 7 || refs_size > 4 * 8) {
                    printf("FDT: bad %s property for %s/%s\n", supplier_props[p], path, name);
                    continue;
                }
                for (int i = 0; i < refs_size / 8; i++) {
                    u32 supplier = fdt32_ld(&refs[i * 2]);
                    int j = 0;
                    while (j < phcnt && phandles[j] != supplier)
                        j++;
                    if (j < phcnt)
                        continue;
                    if (phcnt >= max_phandles)
                        bail_cleanup("FDT: too many suppliers of missing %s/%s* devices\n", path,
                                     dt_prefix);
                    phandles[phcnt++] = supplier;
                }
            }

            status = fdt_getprop(dt, node, "status", NULL);
            if (!status || strcmp(status, "disabled")) {
                printf("FDT: Disabling missing device %s/%s\n", path, name);

                if (fdt_setprop_string(dt, node, "status", "disabled") < 0)
                    bail_cleanup("FDT: failed to set status property of %s/%s\n", path, name);
            }

            // disable child devices
            int child;
            fdt_for_each_subnode(child, dt, node)
            {
                if (fdt_setprop_string(dt, child, "status", "disabled") < 0) {
                    const char *child_name = fdt_get_name(dt, child, NULL);
                    bail_cleanup("FDT: failed to set status property of %s/%s/%s\n", path, name,
                                 child_name);
                }
            }
        }

        /* Disable secondary devices */
        fdt_for_each_subnode(node, dt, soc)
        {
            const char *name = fdt_get_name(dt, node, NULL);
            u32 phandle = fdt_get_phandle(dt, node);
            if (!phandle)
                continue;

            for (int i = 0; i < phcnt; i++) {
                if (phandles[i] != phandle)
                    continue;

                phandles[i] = 0;

                const char *status = fdt_getprop(dt, node, "status", NULL);
                if (status && !strcmp(status, "disabled"))
                    continue;

                printf("FDT: Disabling secondary device %s/%s (%d)\n", path, name, phandle);

                if (fdt_setprop_string(dt, node, "status", "disabled") < 0)
                    bail_cleanup("FDT: failed to set status property of %s/%s\n", path, name);
            }
        }
    }

    for (int i = 0; i < phcnt; i++) {
        if (!phandles[i])
            continue;

        int node = fdt_node_offset_by_phandle(dt, phandles[i]);
        if (node < 0)
            bail_cleanup("FDT: failed to find secondary phandle %d\n", phandles[i]);

        const char *name = fdt_get_name(dt, node, NULL);

        // Should be usb-pd/connector/ports/port/endpoint
        if (!strcmp(name, "endpoint")) {
            for (int i = 0; i < 4; i++)
                if (node >= 0)
                    node = fdt_parent_offset(dt, node);
            if (node < 0) {
                printf("FDT: failed to walk up from endpoint phandle %d\n", phandles[i]);
                continue;
            }
            name = fdt_get_name(dt, node, NULL);
            if (strncmp(name, "usb-pd", 6)) {
                printf("FDT: unexpected secondary device %s walking up from endpoint\n", name);
                continue;
            }
        } else {
            printf("FDT: unexpected secondary device %s (%d)\n", name, phandles[i]);
            continue;
        }

        const char *status = fdt_getprop(dt, node, "status", NULL);
        if (status && !strcmp(status, "disabled"))
            continue;

        printf("FDT: Disabling secondary device %s\n", name);

        if (fdt_setprop_string(dt, node, "status", "disabled") < 0)
            bail_cleanup("FDT: failed to set status property of %s\n", name);
        break;
    }

    ret = 0;
err:
    free(phandles);
    free(addrs);

    return ret;
}

__attribute__((unused)) static int dt_transfer_virtios(void)
{
    int path[3];
    path[0] = adt_path_offset(adt, "/arm-io/");
    if (path[0] < 0)
        bail("ADT: /arm-io not found\n");

    int aic = fdt_node_offset_by_compatible(dt, -1, "apple,aic");
    if (aic == -FDT_ERR_NOTFOUND)
        aic = fdt_node_offset_by_compatible(dt, -1, "apple,aic2");
    if (aic == -FDT_ERR_NOTFOUND)
        aic = fdt_node_offset_by_compatible(dt, -1, "apple,t8122-aic3");
    if (aic < 0)
        bail("FDT: failed to find AIC node\n");

    u32 aic_phandle = fdt_get_phandle(dt, aic);
    const fdt32_t *ic_prop = fdt_getprop(dt, aic, "#interrupt-cells", NULL);
    u32 intcells = 0;
    if (ic_prop)
        intcells = fdt32_ld(ic_prop);
    if (intcells < 3 || intcells > 4)
        bail("FDT: bad '#interrupt-cells' on AIC node (%d)\n", intcells);

    for (u32 i = 0; i < 16; i++) {
        char name[16], fullname[32];
        snprintf(name, sizeof(name) - 1, "virtio%d", i);

        path[1] = adt_subnode_offset(adt, path[0], name);
        if (path[1] < 0)
            break;
        path[2] = 0;

        u64 addr, size;
        if (adt_get_reg(adt, path, "reg", 0, &addr, &size) < 0)
            bail("ADT: error getting /arm-io/%s regs\n", name);

        u32 irq;
        ADT_GETPROP(adt, path[1], "interrupts", &irq);

        snprintf(fullname, sizeof(fullname) - 1, "virtio@%lx", addr);
        printf("FDT: Adding %s found in ADT\n", name);

        int fnode = fdt_add_subnode(dt, 0, fullname);
        if (fnode < 0)
            bail("FDT: failed to create %s\n", fullname);

        if (fdt_setprop_string(dt, fnode, "compatible", "virtio,mmio"))
            bail("FDT: couldn't set %s.compatible\n", fullname);

        fdt64_t reg[2];
        fdt64_st(reg + 0, addr);
        fdt64_st(reg + 1, size);
        if (fdt_setprop(dt, fnode, "reg", reg, sizeof(reg)))
            bail("FDT: couldn't set %s.reg\n", fullname);

        if (fdt_setprop_u32(dt, fnode, "interrupt-parent", aic_phandle))
            bail("FDT: couldn't set %s.interrupt-parent\n", fullname);

        fdt32_t intprop[4];
        fdt32_st(intprop + 0, 0); // AIC_IRQ
        fdt32_st(intprop + 1, 0);
        fdt32_st(intprop + intcells - 2, irq);
        fdt32_st(intprop + intcells - 1, 4); // IRQ_TYPE_LEVEL_HIGH
        if (fdt_setprop(dt, fnode, "interrupts", intprop, 4 * intcells))
            bail("FDT: couldn't set %s.interrupts\n", fullname);
    }

    return 0;
}

/*
 * macOS's Low Power mode CPU ceiling: the ADT has it as pmgr/clpc
 * cpu-low-power-frequency-max, in MHz. Pass it to the OS on the enabled
 * performance-controller node ("apple,<soc>-clpc") as
 * apple,low-power-frequency-max-mhz, in the same unit. Without either,
 * nothing is done.
 *
 * With the ceiling, the package power target of Low Power mode
 * (pkg-lpm-power-target, watts in 8.24 fixed point; 255.0 means none) goes
 * to the same node as apple,low-power-mw, in milliwatts, where the node names
 * the SMC power reading the OS holds at it (apple,power-key-id). Other nodes
 * keep their own target, if any.
 */
static int dt_set_clpc_low_power(void)
{
    int anode = adt_path_offset(adt, "/arm-io/pmgr/clpc");
    if (anode < 0)
        return 0;

    u32 mhz;
    if (ADT_GETPROP(adt, anode, "cpu-low-power-frequency-max", &mhz) < 0 || !mhz)
        return 0;

    u32 target, mw = 0;
    if (ADT_GETPROP(adt, anode, "pkg-lpm-power-target", &target) >= 0 && target &&
        target < (255U << 24))
        mw = (u32)(((u64)target * 1000) >> 24);

    for (int node = fdt_next_node(dt, -1, NULL); node >= 0; node = fdt_next_node(dt, node, NULL)) {
        int count = fdt_stringlist_count(dt, node, "compatible");
        bool clpc = false;

        for (int i = 0; i < count && !clpc; i++) {
            const char *compat = fdt_stringlist_get(dt, node, "compatible", i, NULL);
            size_t len = compat ? strlen(compat) : 0;

            clpc = len > 11 && !strncmp(compat, "apple,", 6) && !strcmp(compat + len - 5, "-clpc");
        }
        if (!clpc)
            continue;

        const char *status = fdt_getprop(dt, node, "status", NULL);
        if (status && strcmp(status, "okay") && strcmp(status, "ok"))
            continue;

        if (fdt_setprop_u32(dt, node, "apple,low-power-frequency-max-mhz", mhz))
            bail("FDT: CLPC: cannot set apple,low-power-frequency-max-mhz\n");
        printf("FDT: CLPC: Low Power mode CPU ceiling %u MHz\n", mhz);
        if (mw && fdt_getprop(dt, node, "apple,power-key-id", NULL)) {
            if (fdt_setprop_u32(dt, node, "apple,low-power-mw", mw))
                bail("FDT: CLPC: cannot set apple,low-power-mw\n");
            printf("FDT: CLPC: Low Power mode power target %u mW\n", mw);
        }
        return 0;
    }

    return 0;
}

/*
 * Remove unneeded apple,always-on from unused memory channels on T8012.
 * This is needed because the amount of memory and the amount of used
 * memory channels depends on the storage configuration of the host Mac
 * and can only be determined at runtime.
 */
static int dt_set_pmgr(void)
{
    if (chip_id != T8012)
        return 0;

    if (mem_size_actual > 0x40000000)
        return 0;

    int pmgr_node = fdt_path_offset(dt, "/soc/power-management@20e000000");
    if (pmgr_node < 0) {
        printf("FDT: Failed to find pmgr node\n");
        return 0;
    }

    int dcs2_node = fdt_path_offset(dt, "/soc/power-management@20e000000/power-controller@80258");
    if (dcs2_node < 0)
        bail("FDT: failed to find ps_dcs2 node\n");

    /* Allow failure */
    fdt_delprop(dt, dcs2_node, "apple,always-on");

    int dcs3_node = fdt_path_offset(dt, "/soc/power-management@20e000000/power-controller@80260");
    if (dcs3_node < 0)
        bail("FDT: failed to find ps_dcs3 node\n");

    /* Allow failure */
    fdt_delprop(dt, dcs3_node, "apple,always-on");

    return 0;
}

static int dt_set_adt_regs(const char *alias, const u64 *addrs, const u64 *sizes, size_t count)
{
    const char *path = fdt_get_alias(dt, alias);
    if (!path)
        return -FDT_ERR_NOTFOUND;

    int node = fdt_path_offset(dt, path);
    if (node < 0)
        return node;

    fdt64_t regs[6];
    if (count > ARRAY_SIZE(regs) / 2)
        return -FDT_ERR_BADVALUE;

    for (size_t i = 0; i < count; ++i) {
#ifdef ESP_STAGE2
        if (!sizes[i])
            return -FDT_ERR_BADVALUE;
#endif
        fdt64_st(&regs[2 * i], addrs[i]);
        fdt64_st(&regs[2 * i + 1], sizes[i]);
    }

    return fdt_setprop(dt, node, "reg", regs, count * 2 * sizeof(*regs));
}

static int dt_set_adt_irqs(const char *alias, const u32 *irqs, size_t count)
{
    const char *path = fdt_get_alias(dt, alias);
    if (!path)
        return -FDT_ERR_NOTFOUND;

    int node = fdt_path_offset(dt, path);
    if (node < 0)
        return node;

    fdt32_t cells[12];
    if (count > ARRAY_SIZE(cells) / 3)
        return -FDT_ERR_BADVALUE;

    for (size_t i = 0; i < count; ++i) {
        fdt32_st(&cells[3 * i], 0); /* AIC_IRQ */
        fdt32_st(&cells[3 * i + 1], irqs[i]);
        fdt32_st(&cells[3 * i + 2], 4); /* IRQ_TYPE_LEVEL_HIGH */
    }

    return fdt_setprop(dt, node, "interrupts", cells, count * 3 * sizeof(*cells));
}

/*
 * M4 and T8140 expose a separate NVMMU window. Its physical layout is supplied by
 * iBoot's live ADT, so transfer it instead of encoding machine-specific
 * addresses in the Linux devicetree.
 */
static int dt_set_ans_nvme(bool polled)
{
    if (!fdt_get_alias(dt, "ans"))
        return 0;

    int ans_path[8];
    int ans = adt_path_offset_trace(adt, "/arm-io/ans", ans_path);
    if (ans < 0)
        bail("ADT: /arm-io/ans not found\n");
    if (!adt_get_property(adt, ans, "nvme-secure-bar"))
        bail("ADT: ANS is missing the separate NVMe register layout\n");

    u64 ans_addr, ans_size, nvmmu_addr, nvmmu_size, nvme_addr, nvme_size;
    if (adt_get_reg(adt, ans_path, "reg", 0, &ans_addr, &ans_size) < 0 ||
        adt_get_reg(adt, ans_path, "reg", 3, &nvmmu_addr, &nvmmu_size) < 0 ||
        adt_get_reg(adt, ans_path, "reg", 9, &nvme_addr, &nvme_size) < 0)
        bail("ADT: failed to resolve ANS register ranges\n");

    /*
     * T8132/T8140's secure NVMe BAR is described as 64 KiB in the ADT, but its
     * linear submission registers extend through offset 0x24910.  Linux
     * needs that complete aperture while the child ANS control resource must
     * stop before the independently-owned mailbox at ANS + 0x8000.
     */
    if (ans_size < 0x4000)
        bail("ADT: ANS control aperture is too small\n");
#ifdef ESP_STAGE2
    /* Extend a real BAR only. The minimum below would hide an empty one. */
    if (!nvme_size)
        bail("ADT: empty NVMe register range\n");
#endif

    const u64 nvme_addrs[] = {nvme_addr, nvmmu_addr, ans_addr};
    const u64 nvme_sizes[] = {nvme_size < 0x40000 ? 0x40000 : nvme_size, nvmmu_size, 0x4000};
    int ret = dt_set_adt_regs("ans", nvme_addrs, nvme_sizes, ARRAY_SIZE(nvme_addrs));
    if (ret < 0)
        bail("FDT: failed to set ANS register ranges: %d\n", ret);

    const u64 mbox_addrs[] = {ans_addr + 0x8000};
    const u64 mbox_sizes[] = {0x4000};
    ret = dt_set_adt_regs("ans-mbox", mbox_addrs, mbox_sizes, 1);
    if (ret < 0)
        bail("FDT: failed to set ANS mailbox range: %d\n", ret);

    int sart_path[8];
    if (adt_path_offset_trace(adt, "/arm-io/sart-ans", sart_path) < 0)
        bail("ADT: /arm-io/sart-ans not found\n");
    u64 sart_addr, sart_size;
    if (adt_get_reg(adt, sart_path, "reg", 0, &sart_addr, &sart_size) < 0)
        bail("ADT: failed to resolve ANS SART range\n");
    ret = dt_set_adt_regs("sart-ans", &sart_addr, &sart_size, 1);
    if (ret < 0)
        bail("FDT: failed to set ANS SART range: %d\n", ret);

    /* The minimal J700 U-Boot console polls; IRQ semantics are not yet validated. */
    if (polled) {
        printf("FDT: Transferred polled ANS/NVMMU/SART resources from ADT\n");
    } else {
        u32 irq_len;
        const u32 *irqs = adt_getprop(adt, ans, "interrupts", &irq_len);
        if (!irqs || irq_len < 5 * sizeof(*irqs) || irq_len % sizeof(*irqs))
            bail("ADT: invalid ANS interrupt list\n");

        /*
         * The ANS ADT lists each FIFO pair as not-empty, empty. Linux's ASC
         * mailbox binding uses empty, not-empty for both directions. Copying
         * positionally enables the permanently asserted receive-empty IRQ
         * as receive-not-empty and locks the CPU in an interrupt storm.
         */
        const u32 mbox_irqs[] = {irqs[1], irqs[0], irqs[3], irqs[2]};
        ret = dt_set_adt_irqs("ans-mbox", mbox_irqs, ARRAY_SIZE(mbox_irqs));
        if (ret < 0)
            bail("FDT: failed to set ANS mailbox interrupts: %d\n", ret);

        /* The controller interrupt follows the four ASC mailbox interrupts. */
        ret = dt_set_adt_irqs("ans", &irqs[4], 1);
        if (ret < 0)
            bail("FDT: failed to set NVMe interrupt: %d\n", ret);
        printf("FDT: Transferred T8132 ANS/NVMMU/SART resources from ADT\n");
    }

    /* Common DT placeholders stay disabled until all resources are valid.
     * Resolve aliases again after each mutation: offsets and property pointers
     * into the FDT are not stable while the blob grows. Enable ANS last. */
    const char *aliases[] = {"sart-ans", "ans-mbox", "ans"};
    for (unsigned i = 0; i < ARRAY_SIZE(aliases); i++) {
        int node = fdt_path_offset(dt, aliases[i]);
        if (node < 0 || fdt_setprop_string(dt, node, "status", "okay"))
            bail("FDT: failed to enable %s\n", aliases[i]);
    }
    return 0;
}

/*
 * The primary PMU moves between Apple SoCs and firmware revisions.  Locate
 * the primary SPMI child in the live ADT and transfer only the controller
 * range and slave ID required by Linux's fixed Abbey NVMEM description.
 */
static int dt_set_t8132_lifecycle(void)
{
    if (!fdt_get_alias(dt, "spmi-primary"))
        return 0;

    int arm_io = adt_path_offset(adt, "/arm-io");
    if (arm_io < 0)
        bail("ADT: /arm-io not found\n");

    int spmi = -1;
    int pmu = -1;
    int bus = arm_io;
    ADT_FOREACH_CHILD(adt, bus)
    {
        const char *name = adt_get_name(adt, bus);
        if (!name || (strncmp(name, "nub-spmi", 8) && strncmp(name, "spmi", 4)))
            continue;

        int dev = bus;
        ADT_FOREACH_CHILD(adt, dev)
        {
            if (!adt_is_compatible(adt, dev, "pmu,spmi") &&
                !adt_is_compatible(adt, dev, "pmu,d2422") &&
                !adt_is_compatible(adt, dev, "pmu,d2449"))
                continue;

            u32 primary;
            if (ADT_GETPROP(adt, dev, "is-primary", &primary) != sizeof(primary) || primary != 1)
                continue;

            spmi = bus;
            pmu = dev;
            break;
        }

        if (pmu >= 0)
            break;
    }

    if (spmi < 0 || pmu < 0)
        bail("ADT: primary SPMI PMU not found\n");

    char spmi_path[64];
    int ret = snprintf(spmi_path, sizeof(spmi_path), "/arm-io/%s", adt_get_name(adt, spmi));
    if (ret < 0 || (size_t)ret >= sizeof(spmi_path))
        bail("ADT: primary SPMI path is too long\n");

    int path[8];
    if (adt_path_offset_trace(adt, spmi_path, path) < 0)
        bail("ADT: failed to resolve primary SPMI path\n");

    u64 addr, size;
    if (adt_get_reg(adt, path, "reg", 0, &addr, &size) < 0)
        bail("ADT: failed to resolve primary SPMI register range\n");

    ret = dt_set_adt_regs("spmi-primary", &addr, &size, 1);
    if (ret < 0)
        bail("FDT: failed to set primary SPMI register range: %d\n", ret);

    u32 reg_len;
    const u32 *pmu_reg = adt_getprop(adt, pmu, "reg", &reg_len);
    if (!pmu_reg || reg_len < sizeof(*pmu_reg) || pmu_reg[0] > 0xf)
        bail("ADT: primary SPMI PMU has an invalid slave ID\n");

    const char *pmu_path = fdt_get_alias(dt, "pmu-primary");
    if (!pmu_path)
        bail("FDT: primary PMU alias not found\n");
    int pmu_node = fdt_path_offset(dt, pmu_path);
    if (pmu_node < 0)
        bail("FDT: primary PMU node not found\n");

    fdt32_t pmu_fdt_reg[2];
    fdt32_st(&pmu_fdt_reg[0], pmu_reg[0]);
    fdt32_st(&pmu_fdt_reg[1], 0); /* SPMI_USID */
    ret = fdt_setprop(dt, pmu_node, "reg", pmu_fdt_reg, sizeof(pmu_fdt_reg));
    if (ret < 0)
        bail("FDT: failed to set primary PMU slave ID: %d\n", ret);

    printf("FDT: Transferred primary T8132 SPMI/PMU resources from ADT\n");
    return 0;
}

/*
 * T6040 ANS (NVMe) rides the internal PCIe host's shared PHY block (domain
 * APCIE_PHY_SW), which a real system sleep lowers and raises again through the
 * sleep controller. The kernel's t6040-sleep driver, mirroring aurora #1208's
 * single-lane t8140 path, reaches that block through an "apple,apcie" phandle
 * to the PCIe host and consumes these reg-names + loader-published tunables:
 *
 *   axi2af    + apple,tunable-axi2af
 *   cio3pll   + apple,tunable-cio3pll
 *   clkgen    + apple,tunable-clkgen
 *   phy-block + apple,tunable-phy
 *   rc        (already present on the host node; no tunable)
 *   phy-ip    + apple,tunable-phy-ip-pll AND apple,tunable-phy-ip-auspma
 *
 * The windows and tunables all live in the ADT under /arm-io/apcie0 (the GP
 * host carries the shared PHY/PLL/clkgen/axi2af that ANS's storage lane uses).
 * Our DT ships the host with config, rc, ports and phys only, so publish the five
 * shared windows + six tunables here and point the sleep controller at the
 * host. Refusal-safe: if any window or tunable is absent/malformed, publish
 * nothing and leave apple,apcie unset, so the driver keeps s2idle the default
 * and refuses a real sleep with ANS stopped rather than driving a bogus block.
 */
struct apcie_st_window {
    int adt_reg_idx;      /* index into ADT /arm-io/apcie0 "reg" */
    const char *reg_name; /* FDT reg-name to append to the PCIe host */
    u64 size;             /* expected window size, a sanity check vs the ADT */
};
static const struct apcie_st_window t6040_apcie_st_windows[] = {
    {4, "axi2af", 0x1000000},  {5, "cio3pll", 0x4000}, {6, "clkgen", 0x4000},
    {2, "phy-block", 0x40000}, {3, "phy-ip", 0x28000},
};
static const struct adt_tunable_info t6040_apcie_st_tunables[] = {
    {"apcie-axi2af-tunables", "apple,tunable-axi2af", 0, 0x1000000, true},
    {"apcie-cio3pllcore-tunables", "apple,tunable-cio3pll", 0, 0x4000, true},
    {"apcie-pcieclkgen-tunables", "apple,tunable-clkgen", 0, 0x4000, true},
    {"apcie-phy-tunables", "apple,tunable-phy", 0, 0x40000, true},
    {"apcie-phy-ip-pll-tunables", "apple,tunable-phy-ip-pll", 0, 0x28000, true},
    {"apcie-phy-ip-auspma-tunables", "apple,tunable-phy-ip-auspma", 0, 0x28000, true},
};

/* Read-only pre-check, mirroring dt_append_acio_tunable's validation, so the
 * write pass cannot append a partial property the kernel would then reject. */
static bool t6040_apcie_st_tunable_ok(int adt_node, const struct adt_tunable_info *info)
{
    u32 len;
    const struct acio_tunable *t = adt_getprop(adt, adt_node, info->adt_name, &len);

    if (!t || !len || len % sizeof(*t))
        return false;
    for (u32 i = 0; i < len / sizeof(*t); i++) {
        if (t[i].size != 4 || t[i].offset % 4)
            return false;
        if (info->reg_size < 4 || t[i].offset > info->reg_size - 4)
            return false;
        if (t[i].mask > UINT32_MAX || t[i].value > UINT32_MAX)
            return false;
    }
    return true;
}

static int dt_set_t6040_sleep_apcie(void)
{
    /* Self-gating: only platforms with the t6040 sleep controller need this. */
    int sleep_node = fdt_node_offset_by_compatible(dt, -1, "apple,t6040-sleep");
    if (sleep_node < 0)
        return 0;
    /* Idempotent: do nothing if the contract is already wired. */
    if (fdt_getprop(dt, sleep_node, "apple,apcie", NULL))
        return 0;

    int apcie_path[8];
    int anode = adt_path_offset_trace(adt, "/arm-io/apcie0", apcie_path);
    if (anode < 0)
        return 0;
    if (!adt_is_compatible(adt, anode, "apcie,t6040") &&
        !adt_is_compatible(adt, anode, "apcie,t6041"))
        return 0;

    int pcie = fdt_node_offset_by_compatible(dt, -1, "apple,t6020-pcie");
    if (pcie < 0)
        return 0;
    /* The shared block hangs off the host that owns "rc"; a stray match without
     * it is not the internal host. */
    if (fdt_stringlist_search(dt, pcie, "reg-names", "rc") < 0)
        return 0;

    /* ---- validate pass: touch no DT until everything is present ---------- */
    u64 win_addr[ARRAY_SIZE(t6040_apcie_st_windows)];
    for (size_t i = 0; i < ARRAY_SIZE(t6040_apcie_st_windows); i++) {
        const struct apcie_st_window *w = &t6040_apcie_st_windows[i];
        u64 addr, size;
        if (adt_get_reg(adt, apcie_path, "reg", w->adt_reg_idx, &addr, &size) < 0) {
            printf("FDT: ANS apcie: /arm-io/apcie0 reg[%d] (%s) missing; skipping\n",
                   w->adt_reg_idx, w->reg_name);
            return 0;
        }
        if (size != w->size) {
            printf("FDT: ANS apcie: reg[%d] (%s) size 0x%lx != 0x%lx; skipping\n", w->adt_reg_idx,
                   w->reg_name, size, w->size);
            return 0;
        }
        /* Do not duplicate a window the DT already names. */
        if (fdt_stringlist_search(dt, pcie, "reg-names", w->reg_name) >= 0) {
            printf("FDT: ANS apcie: host already has reg-name %s; skipping\n", w->reg_name);
            return 0;
        }
        win_addr[i] = addr;
    }
    for (size_t i = 0; i < ARRAY_SIZE(t6040_apcie_st_tunables); i++) {
        if (!t6040_apcie_st_tunable_ok(anode, &t6040_apcie_st_tunables[i])) {
            printf("FDT: ANS apcie: tunable %s absent/malformed; skipping\n",
                   t6040_apcie_st_tunables[i].adt_name);
            return 0;
        }
    }

    /* ---- write pass: validated, so a failure here is FDT space only ------ */
    /* Append the five shared windows to the host's reg + reg-names in lockstep. */
    for (size_t i = 0; i < ARRAY_SIZE(t6040_apcie_st_windows); i++) {
        const struct apcie_st_window *w = &t6040_apcie_st_windows[i];
        fdt64_t cells[2];
        fdt64_st(&cells[0], win_addr[i]);
        fdt64_st(&cells[1], w->size);
        if (fdt_appendprop(dt, pcie, "reg", cells, sizeof(cells)) < 0 ||
            fdt_appendprop_string(dt, pcie, "reg-names", w->reg_name) < 0) {
            printf("FDT: ANS apcie: no room to append window %s; leaving s2idle default\n",
                   w->reg_name);
            goto undo;
        }
    }
    /* Append the six tunables onto the host node, bounded by each window size. */
    for (size_t i = 0; i < ARRAY_SIZE(t6040_apcie_st_tunables); i++) {
        if (dt_append_acio_tunable(anode, pcie, &t6040_apcie_st_tunables[i]) < 0) {
            printf("FDT: ANS apcie: failed to publish %s; leaving s2idle default\n",
                   t6040_apcie_st_tunables[i].adt_name);
            goto undo;
        }
    }
    /* Point the sleep controller at the host so the driver can find the block. */
    uint32_t phandle = fdt_get_phandle(dt, pcie);
    if (!phandle) {
        if (fdt_generate_phandle(dt, &phandle) || fdt_setprop_u32(dt, pcie, "phandle", phandle))
            goto undo;
    }
    /*
     * Appending to the host above can grow the blob and move any node that
     * follows it, so re-resolve the sleep controller before writing into it.
     */
    sleep_node = fdt_node_offset_by_compatible(dt, -1, "apple,t6040-sleep");
    if (sleep_node < 0)
        goto undo;
    if (fdt_setprop_u32(dt, sleep_node, "apple,apcie", phandle))
        goto undo;

    printf("FDT: Published ANS apcie shared block (5 windows + 6 tunables) from ADT\n");
    return 0;

undo:
    /* Refusal-safe: drop the tunables and leave apple,apcie unset. The extra
     * reg/reg-names are looked up only by name, so an unmatched window is inert
     * and the driver, finding no apple,apcie, keeps s2idle the default. */
    for (size_t i = 0; i < ARRAY_SIZE(t6040_apcie_st_tunables); i++)
        fdt_delprop(dt, pcie, t6040_apcie_st_tunables[i].fdt_name);
    return 0;
}

/*
 * T8142 (M5 MacBook Air) suspend-to-RAM: the kernel's sleep controller (apple,t8142-sleep)
 * brings ANS's half of the shared APCIe block back after a real sleep, and trains the radio's
 * port 0 again, through the windows of its "apple,apcie" node (pcie-shared in the DT). The
 * tables for both are iBoot's, on /arm-io/apcie and its pci-bridge0, the same ones j813_n1.c
 * applies at boot. Publish them on that node, bounded by its windows. Refusal-safe: with any
 * table absent or malformed nothing is published, and the driver refuses a real sleep with
 * ANS stopped (and one with the radio's host bound) instead of driving the block blind.
 */
static const struct adt_tunable_info t8142_apcie_tunables[] = {
    {"apcie-axi2af-tunables", "apple,tunable-axi2af", 0, 0x24000, true},
    {"apcie-phy-tunables", "apple,tunable-phy", 0, 0x40000, true},
    {"apcie-phy-ip-pll-tunables", "apple,tunable-phy-ip-pll", 0, 0x20000, true},
    {"apcie-phy-ip-auspma-tunables", "apple,tunable-phy-ip-auspma", 0, 0x20000, true},
};
static const struct adt_tunable_info t8142_radio_tunables[] = {
    {"apcie-config-tunables", "apple,tunable-radio-port", 0, 0x8000, true},
    {"pcie-rc-tunables", "apple,tunable-radio-rc", 0, 0x1000, true},
    {"pcie-rc-gen3-shadow-tunables", "apple,tunable-radio-rc-gen3", 0, 0x1000, true},
    {"pcie-rc-gen4-shadow-tunables", "apple,tunable-radio-rc-gen4", 0, 0x1000, true},
};

static int t8142_sleep_apcie_node(void)
{
    int sleep_node = fdt_node_offset_by_compatible(dt, -1, "apple,t8142-sleep");
    if (sleep_node < 0)
        return -1;
    const fdt32_t *ph = fdt_getprop(dt, sleep_node, "apple,apcie", NULL);
    return ph ? fdt_node_offset_by_phandle(dt, fdt32_ld(ph)) : -1;
}

static int dt_set_t8142_sleep_apcie(void)
{
    int node = t8142_sleep_apcie_node();
    if (node < 0)
        return 0;
    /* Idempotent: a loader before this one may have published them. */
    if (fdt_getprop(dt, node, t8142_apcie_tunables[0].fdt_name, NULL))
        return 0;

    int anode = adt_path_offset(adt, "/arm-io/apcie");
    int bnode = adt_path_offset(adt, "/arm-io/apcie/pci-bridge0");
    if (anode < 0 || bnode < 0 || !adt_is_compatible(adt, anode, "apcie,t8142"))
        return 0;

    for (size_t i = 0; i < ARRAY_SIZE(t8142_apcie_tunables); i++)
        if (!t6040_apcie_st_tunable_ok(anode, &t8142_apcie_tunables[i])) {
            printf("FDT: T8142 sleep: %s absent or malformed; not published\n",
                   t8142_apcie_tunables[i].adt_name);
            return 0;
        }
    for (size_t i = 0; i < ARRAY_SIZE(t8142_radio_tunables); i++)
        if (!t6040_apcie_st_tunable_ok(bnode, &t8142_radio_tunables[i])) {
            printf("FDT: T8142 sleep: pci-bridge0 %s absent or malformed; not published\n",
                   t8142_radio_tunables[i].adt_name);
            return 0;
        }

    /* Each append may move the node: look it up again every time. */
    for (size_t i = 0; i < ARRAY_SIZE(t8142_apcie_tunables); i++)
        if ((node = t8142_sleep_apcie_node()) < 0 ||
            dt_append_acio_tunable(anode, node, &t8142_apcie_tunables[i]) < 0)
            goto undo;
    for (size_t i = 0; i < ARRAY_SIZE(t8142_radio_tunables); i++)
        if ((node = t8142_sleep_apcie_node()) < 0 ||
            dt_append_acio_tunable(bnode, node, &t8142_radio_tunables[i]) < 0)
            goto undo;

    printf("FDT: T8142 sleep: published ANS's APCIe and the radio port's tables (8)\n");
    return 0;

undo:
    printf("FDT: T8142 sleep: could not publish the APCIe tables; ANS's sleep stays refused\n");
    if ((node = t8142_sleep_apcie_node()) >= 0) {
        for (size_t i = 0; i < ARRAY_SIZE(t8142_apcie_tunables); i++)
            fdt_delprop(dt, node, t8142_apcie_tunables[i].fdt_name);
        for (size_t i = 0; i < ARRAY_SIZE(t8142_radio_tunables); i++)
            fdt_delprop(dt, node, t8142_radio_tunables[i].fdt_name);
    }
    return 0;
}

/*
 * T6040 display (DCP) across a real suspend-to-RAM that loses power (U5). On that
 * path the in-tree apple-dcp driver lowers the internal panel's display power
 * domains after it stops the firmware, and raises them again on wake, itself. It
 * reaches those registers through an "apple,display-power" phandle on the DCP
 * node (dcp_t6041_display_power(), drm/apple/dcp.c), consuming two windows by
 * reg-name, mirroring aurora #1208's t8140 "dcp_power" node
 * (t8140-j700-dcpext.dtsi):
 *
 *   ps       the display power-state block. On T6040 this is SOC-East
 *            (/arm-io/pmgr reg[2], 0x502280000): the internal panel's
 *            DISP_SYS at +0x258, DISP_FE at +0x368, DISP_CPU at +0x10000
 *            (the pmgr_disp sub-block 0x502290000).
 *   pmc-dcp  the shared PMS DCP-power voter counter: /arm-io/disp0 reg[4]
 *            (0x504800000) + 0xa9c14 = 0x5048a9c14, as the g19/run12 macOS
 *            entry trace recorded (pms-pmc 0x5048a9c14/c18).
 *
 * Our static T6040 DT ships no such node (and must NOT ship a static one, or it
 * would block this publish), so build it here from the ADT and point the
 * internal DCP (apple,t6041-dcp = dcp@402e00000, the eDP panel) at it. The two
 * apple,t6041-dcpext controllers (HDMI 3a2e00000, USB-C DP 602e00000) use the
 * west SOC-PS block instead and are deferred, so they get no node here.
 *
 * Refusal-safe: if a window is absent or does not validate, publish nothing and
 * leave apple,display-power unset, so dcp_t6041_display_power() returns -ENODEV
 * and the S2R display lower/raise is skipped (the panel stays off until reboot,
 * exactly as today) rather than driving a bogus block.
 */
#define T6040_DISP_PS_ADT_IDX  2 /* /arm-io/pmgr reg index (SOC-East) */
#define T6040_DISP_PS_BASE     0x502280000UL
#define T6040_DISP_PS_SIZE     0x14000UL /* covers DISP_SYS/FE + DISP_CPU @ +0x10000 */
#define T6040_DISP_PMP_ADT_IDX 4         /* /arm-io/disp0 reg index (shared PMP block) */
#define T6040_DISP_PMC_OFF     0xa9c14UL /* + disp0 reg[4] base = the pmc-dcp voter */
#define T6040_DISP_PMC_SIZE    0x8UL     /* the c14/c18 voter pair */

static int dt_set_t6040_sleep_display(void)
{
    /* Self-gating: only the T6041 internal DCP (eDP panel) needs this. */
    int dcp = fdt_node_offset_by_compatible(dt, -1, "apple,t6041-dcp");
    if (dcp < 0)
        return 0;
    /* Idempotent: do nothing if the contract is already wired. A static DT node
     * here would stop at this check and block the publish, so the DT ships none. */
    if (fdt_getprop(dt, dcp, "apple,display-power", NULL))
        return 0;

    /* ---- validate pass: read both windows from the ADT, touch no DT yet ---- */
    int pmgr_path[8];
    int pmgr = adt_path_offset_trace(adt, "/arm-io/pmgr", pmgr_path);
    if (pmgr < 0)
        return 0;
    u64 ps_addr, ps_size;
    if (adt_get_reg(adt, pmgr_path, "reg", T6040_DISP_PS_ADT_IDX, &ps_addr, &ps_size) < 0) {
        printf("FDT: DCP display-power: /arm-io/pmgr reg[%d] (ps) missing; skipping\n",
               T6040_DISP_PS_ADT_IDX);
        return 0;
    }
    if (ps_addr != T6040_DISP_PS_BASE || ps_size < T6040_DISP_PS_SIZE) {
        printf("FDT: DCP display-power: ps window 0x%lx/0x%lx unexpected; skipping\n", ps_addr,
               ps_size);
        return 0;
    }

    int disp_path[8];
    int disp = adt_path_offset_trace(adt, "/arm-io/disp0", disp_path);
    if (disp < 0)
        return 0;
    u64 pmp_addr, pmp_size;
    if (adt_get_reg(adt, disp_path, "reg", T6040_DISP_PMP_ADT_IDX, &pmp_addr, &pmp_size) < 0) {
        printf("FDT: DCP display-power: /arm-io/disp0 reg[%d] (pmc-dcp) missing; skipping\n",
               T6040_DISP_PMP_ADT_IDX);
        return 0;
    }
    if (pmp_size < T6040_DISP_PMC_OFF + T6040_DISP_PMC_SIZE) {
        printf("FDT: DCP display-power: disp0 reg[%d] too small (0x%lx); skipping\n",
               T6040_DISP_PMP_ADT_IDX, pmp_size);
        return 0;
    }
    u64 pmc_addr = pmp_addr + T6040_DISP_PMC_OFF;

    /* ---- write pass: validated, so a failure here is FDT space only -------- */
    int soc = fdt_parent_offset(dt, dcp);
    if (soc < 0)
        return 0;

    int node = fdt_add_subnode(dt, soc, "display-power@5048a9c14");
    if (node < 0) {
        printf("FDT: DCP display-power: no room for the node; leaving S2R display off\n");
        return 0;
    }

    /* reg = <pmc-dcp>, <ps> under /soc (#address/#size-cells = 2). reg-names in
     * the same order; the driver looks each up by name so the order is cosmetic. */
    fdt64_t reg[4];
    fdt64_st(&reg[0], pmc_addr);
    fdt64_st(&reg[1], T6040_DISP_PMC_SIZE);
    fdt64_st(&reg[2], ps_addr);
    fdt64_st(&reg[3], T6040_DISP_PS_SIZE);
    if (fdt_setprop(dt, node, "reg", reg, sizeof(reg)) < 0 ||
        fdt_setprop_string(dt, node, "reg-names", "pmc-dcp") < 0 ||
        fdt_appendprop_string(dt, node, "reg-names", "ps") < 0 ||
        fdt_setprop_string(dt, node, "compatible", "apple,t6041-display-power") < 0)
        goto undo;

    uint32_t phandle;
    if (fdt_generate_phandle(dt, &phandle) || fdt_setprop_u32(dt, node, "phandle", phandle))
        goto undo;

    /* Adding the subnode above can grow the blob and move the DCP node, so
     * re-resolve it before writing into it. */
    dcp = fdt_node_offset_by_compatible(dt, -1, "apple,t6041-dcp");
    if (dcp < 0)
        goto undo;
    if (fdt_setprop_u32(dt, dcp, "apple,display-power", phandle))
        goto undo;

    printf("FDT: Published DCP apple,display-power (ps 0x%lx/0x%lx, pmc-dcp 0x%lx) from ADT\n",
           ps_addr, (u64)T6040_DISP_PS_SIZE, pmc_addr);
    return 0;

undo:
    /* Refusal-safe: drop the orphan node and leave apple,display-power unset. An
     * "apple,t6041-display-power" node nothing points at binds no driver, and the
     * DCP, finding no phandle, skips the S2R display path. Re-resolve by name,
     * since the writes above may have moved offsets. */
    dcp = fdt_node_offset_by_compatible(dt, -1, "apple,t6041-dcp");
    soc = dcp < 0 ? -1 : fdt_parent_offset(dt, dcp);
    node = soc < 0 ? -1 : fdt_subnode_offset(dt, soc, "display-power@5048a9c14");
    if (node >= 0)
        fdt_del_node(dt, node);
    return 0;
}

/*
 * The two external display coprocessors (DCPEXT) of the J616s across a T6040
 * S2R: HDMI (dcp@3a2e00000 -> DISPEXT0) and USB-C DisplayPort (dcp@602e00000 ->
 * DISPEXT1). Like the internal panel, each lowers its display power domains
 * after the firmware stop and raises them on wake, through an
 * "apple,display-power" phandle (dcp_t6041_display_power(), drm/apple/dcp.c),
 * but their power-state words live in the WEST SOC-PS block, not the internal
 * panel's SOC-East one:
 *
 *   ps       the west SOC-PS power block: /arm-io/pmgr reg[0] (0x502800000,
 *            pmgr_aux). The driver reaches each DISPEXT's SYS/FE/CPU words at
 *            their own offsets within it -- DISPEXT0 (HDMI) +0x340/0x348/0x350,
 *            DISPEXT1 (USB-C DP) +0x490/0x498/0x4a0, from the g19/run12 ADT
 *            /arm-io/pmgr power-state devices (group 0) and this tree's
 *            t6040-pmgr.dtsi ps_dispext{0,1}_* nodes.
 *   pmc-dcp  the SAME shared PMS DCP-power voter as the internal panel,
 *            /arm-io/disp0 reg[4] + 0xa9c14 = 0x5048a9c14 (the driver counts
 *            every powered DCP in it, 0..n).
 *
 * One node is published over the SOC-PS block + the shared voter and BOTH
 * external DCPs point at it, mirroring aurora #1208's t8140, where the single
 * dcp_power node is shared between the internal DCP and its DISPEXT0; the
 * driver picks each DISPEXT's own offsets by the coprocessor's reg base.
 *
 * Refusal-safe: if a window is absent or does not validate, publish nothing and
 * leave apple,display-power unset, so dcp_t6041_display_power() returns -ENODEV,
 * each external output is left off until reboot (as today) and the sleep is
 * unaffected. Windows are RE'd in G30-DCPEXT-S2R.md.
 */
#define T6040_DCPEXT_PS_ADT_IDX 0 /* /arm-io/pmgr reg index (SOC-PS west) */
#define T6040_DCPEXT_PS_BASE    0x502800000UL
#define T6040_DCPEXT_PS_SIZE    0x14000UL /* covers DISPEXT0/1 SYS/FE/CPU (<= 0x4a4) */
/* pmc-dcp reuses the internal voter: disp0 reg[4] + 0xa9c14 = 0x5048a9c14. */

static int dt_set_t6040_sleep_dcpext(void)
{
    /* Self-gating: only the external DCPs (HDMI + USB-C DP) need this. */
    int dcp = fdt_node_offset_by_compatible(dt, -1, "apple,t6041-dcpext");
    if (dcp < 0)
        return 0;

    /* ---- validate pass: read both windows from the ADT, touch no DT yet ---- */
    int pmgr_path[8];
    int pmgr = adt_path_offset_trace(adt, "/arm-io/pmgr", pmgr_path);
    if (pmgr < 0)
        return 0;
    u64 ps_addr, ps_size;
    if (adt_get_reg(adt, pmgr_path, "reg", T6040_DCPEXT_PS_ADT_IDX, &ps_addr, &ps_size) < 0) {
        printf("FDT: DCPEXT display-power: /arm-io/pmgr reg[%d] (ps) missing; skipping\n",
               T6040_DCPEXT_PS_ADT_IDX);
        return 0;
    }
    if (ps_addr != T6040_DCPEXT_PS_BASE || ps_size < T6040_DCPEXT_PS_SIZE) {
        printf("FDT: DCPEXT display-power: ps window 0x%lx/0x%lx unexpected; skipping\n", ps_addr,
               ps_size);
        return 0;
    }

    int disp_path[8];
    int disp = adt_path_offset_trace(adt, "/arm-io/disp0", disp_path);
    if (disp < 0)
        return 0;
    u64 pmp_addr, pmp_size;
    if (adt_get_reg(adt, disp_path, "reg", T6040_DISP_PMP_ADT_IDX, &pmp_addr, &pmp_size) < 0) {
        printf("FDT: DCPEXT display-power: /arm-io/disp0 reg[%d] (pmc-dcp) missing; skipping\n",
               T6040_DISP_PMP_ADT_IDX);
        return 0;
    }
    if (pmp_size < T6040_DISP_PMC_OFF + T6040_DISP_PMC_SIZE) {
        printf("FDT: DCPEXT display-power: disp0 reg[%d] too small (0x%lx); skipping\n",
               T6040_DISP_PMP_ADT_IDX, pmp_size);
        return 0;
    }
    u64 pmc_addr = pmp_addr + T6040_DISP_PMC_OFF;

    /* ---- write pass: validated, so a failure here is FDT space only -------- */
    int soc = fdt_parent_offset(dt, dcp);
    if (soc < 0)
        return 0;

    /* One shared node over the west SOC-PS block + the internal panel's pmc-dcp
     * voter; both external DCPs point at it, as t8140 shares dcp_power. Reuse an
     * existing node (idempotent) or build it under the DCPs' parent, whose cells
     * match the DCP reg (physical, #address/#size-cells = 2). */
    bool created = false;
    int node = fdt_subnode_offset(dt, soc, "display-power@502800000");
    if (node < 0) {
        node = fdt_add_subnode(dt, soc, "display-power@502800000");
        if (node < 0) {
            printf("FDT: DCPEXT display-power: no room for the node; leaving S2R external off\n");
            return 0;
        }
        created = true;
        /* reg = <ps>, <pmc-dcp>; reg-names in the same order. The driver looks
         * each up by name so the order is cosmetic; ps first matches the unit
         * address. */
        fdt64_t reg[4];
        fdt64_st(&reg[0], ps_addr);
        fdt64_st(&reg[1], T6040_DCPEXT_PS_SIZE);
        fdt64_st(&reg[2], pmc_addr);
        fdt64_st(&reg[3], T6040_DISP_PMC_SIZE);
        if (fdt_setprop(dt, node, "reg", reg, sizeof(reg)) < 0 ||
            fdt_setprop_string(dt, node, "reg-names", "ps") < 0 ||
            fdt_appendprop_string(dt, node, "reg-names", "pmc-dcp") < 0 ||
            fdt_setprop_string(dt, node, "compatible", "apple,t6041-display-power") < 0)
            goto undo;

        uint32_t ph;
        if (fdt_generate_phandle(dt, &ph) || fdt_setprop_u32(dt, node, "phandle", ph))
            goto undo;
    }

    uint32_t phandle = fdt_get_phandle(dt, node);
    if (!phandle)
        goto undo;

    /* Point every external DCP that lacks it at the shared node. Each setprop
     * can move nodes, so re-scan from the top until all are wired (only two
     * exist; bound the loop regardless). */
    for (int guard = 0; guard < 8; guard++) {
        int target = -1, d = -1;
        while ((d = fdt_node_offset_by_compatible(dt, d, "apple,t6041-dcpext")) >= 0) {
            if (!fdt_getprop(dt, d, "apple,display-power", NULL)) {
                target = d;
                break;
            }
        }
        if (target < 0)
            break;
        if (fdt_setprop_u32(dt, target, "apple,display-power", phandle))
            goto undo;
    }

    printf("FDT: Published DCPEXT apple,display-power (ps 0x%lx/0x%lx, pmc-dcp 0x%lx) from ADT\n",
           ps_addr, (u64)T6040_DCPEXT_PS_SIZE, pmc_addr);
    return 0;

undo:
    /* Refusal-safe: strip the phandle from every external DCP and drop the node
     * if we created it. An unreferenced node binds no driver, and a DCPEXT with
     * no phandle gets -ENODEV in dcp_t6041_display_power() and stays off across
     * the sleep -- the output dark, but the sleep unaffected. */
    for (int guard = 0; guard < 8; guard++) {
        int target = -1, d = -1;
        while ((d = fdt_node_offset_by_compatible(dt, d, "apple,t6041-dcpext")) >= 0) {
            if (fdt_getprop(dt, d, "apple,display-power", NULL)) {
                target = d;
                break;
            }
        }
        if (target < 0)
            break;
        fdt_delprop(dt, target, "apple,display-power");
    }
    if (created) {
        dcp = fdt_node_offset_by_compatible(dt, -1, "apple,t6041-dcpext");
        soc = dcp < 0 ? -1 : fdt_parent_offset(dt, dcp);
        node = soc < 0 ? -1 : fdt_subnode_offset(dt, soc, "display-power@502800000");
        if (node >= 0)
            fdt_del_node(dt, node);
    }
    return 0;
}

/*
 * T6050 deep sleep: the sleep controller's (apple,t6050-sleep) wake sources and the pins it
 * leaves alone, from the ADT. Each pmgr ap-wake-sources entry is an index and a 32-byte name;
 * those inside the AP die's ten wake words go to apple,wake-enable, the GFX die's (after them)
 * to apple,wake-enable-gfx. gpio0's no-restore-gpio-pins go to apple,pinctrl-skip-pins, sorted.
 * A property that does not decode is left out whole: the driver then leaves the wake masks or
 * the pins as they are.
 */
#define T6050_SLEEP_INIT      __attribute__((minsize, noinline, section(".init.t6050")))
#define T6050_WAKE_AP_SOURCES (10 * 32)

struct adt_wake_source {
    u32 index;
    char name[32];
} PACKED;

T6050_SLEEP_INIT static void dt_set_t6050_sleep_prop(int node, const char *name, u32 *v, int n)
{
    if (n <= 0)
        return;
    for (int i = 0; i < n; i++)
        v[i] = cpu_to_fdt32(v[i]);
    if (fdt_setprop(dt, node, name, v, n * sizeof(*v)))
        printf("kboot: couldn't set %s\n", name);
    else
        printf("kboot: t6050 sleep: %s, %d from the ADT\n", name, n);
}

T6050_SLEEP_INIT static void dt_set_t6050_sleep(void)
{
    u32 ap[64], gfx[32], pins[32], len, npins_hw = 0;
    int nap = 0, ngfx = 0, npins = 0;

    int node = fdt_node_offset_by_compatible(dt, -1, "apple,t6050-sleep");
    if (node < 0)
        return;

    int pmgr = adt_path_offset(adt, "/arm-io/pmgr");
    const struct adt_wake_source *ws =
        pmgr < 0 ? NULL : adt_getprop(adt, pmgr, "ap-wake-sources", &len);
    if (!ws || !len || len % sizeof(*ws))
        nap = ngfx = -1;
    for (u32 i = 0; nap >= 0 && i < len / sizeof(*ws); i++) {
        u32 id = ws[i].index;
        if (id < T6050_WAKE_AP_SOURCES && nap < (int)ARRAY_SIZE(ap))
            ap[nap++] = id;
        else if (id >= T6050_WAKE_AP_SOURCES && id - T6050_WAKE_AP_SOURCES < 32 &&
                 ngfx < (int)ARRAY_SIZE(gfx))
            gfx[ngfx++] = id - T6050_WAKE_AP_SOURCES;
        else
            nap = ngfx = -1;
    }
    if (nap < 0)
        printf("kboot: t6050 sleep: no usable ap-wake-sources\n");

    int gpio = adt_path_offset(adt, "/arm-io/gpio0");
    const u32 *np = gpio < 0 ? NULL : adt_getprop(adt, gpio, "no-restore-gpio-pins", &len);
    if (gpio < 0 || ADT_GETPROP(adt, gpio, "#gpio-pins", &npins_hw) < 0 || !np || !len || len % 4 ||
        len / 4 > ARRAY_SIZE(pins))
        npins = -1;
    for (u32 i = 0; npins >= 0 && i < len / 4; i++) {
        u32 pin = np[i];
        int j = npins++;

        if (pin >= npins_hw) {
            npins = -1;
            break;
        }
        for (; j > 0 && pins[j - 1] > pin; j--)
            pins[j] = pins[j - 1];
        pins[j] = pin;
    }
    if (npins < 0)
        printf("kboot: t6050 sleep: no usable no-restore-gpio-pins\n");

    dt_set_t6050_sleep_prop(node, "apple,wake-enable", ap, nap);
    dt_set_t6050_sleep_prop(node, "apple,wake-enable-gfx", gfx, ngfx);
    dt_set_t6050_sleep_prop(node, "apple,pinctrl-skip-pins", pins, npins);
}

#ifdef ESP_STAGE2
/*
 * Single-die T6050 system cache handoff (apple,t6050-mcc).
 *
 * Single-die T6050 boards (M5 Pro and both 460 GB/s and 614 GB/s M5 Max SKUs) share a disabled
 * apple,t6050-mcc node because fused-off AMCC apertures cannot be probed safely from Linux.
 * Populate reg with one 16 KiB aperture per plane of every enabled AMCC from the live ADT
 * (/arm-io/mcc and /chosen/lock-regs/amcc), verified against the parent bus ranges, and set
 * status = "okay". Already-enabled nodes (such as two-die M5 Ultra) are left alone; any missing
 * or inconsistent ADT or DT property leaves the node disabled with its original reg intact.
 *
 * Built into the ESP Stage 2 only: Stage 1 has no room for it (#511). A direct Stage 1 boot
 * leaves the node disabled, so the system level cache stays off there.
 */
#define T6050_MCC_PLANE_SIZE 0x4000ULL
#define T6050_MCC_MAX_PLANES 64U

/* Return 1 if present and decoded (4 or 8 bytes), 0 if absent, -1 on wrong width. */
static int dt_adt_get_u64(int node, const char *name, u64 *out)
{
    u32 len = 0;
    const void *p = adt_getprop(adt, node, name, &len);

    if (!p)
        return 0;
    if (len == sizeof(u32)) {
        u32 v;
        memcpy(&v, p, sizeof(v));
        *out = v;
        return 1;
    }
    if (len == sizeof(u64)) {
        memcpy(out, p, sizeof(*out));
        return 1;
    }
    return -1;
}

static u64 dt_fdt_read_cells(const fdt32_t *cells, int count)
{
    u64 v = 0;

    while (count--)
        v = (v << 32) | fdt32_ld(cells++);
    return v;
}

static int dt_explicit_cells(const void *fdt, int node, const char *name)
{
    int len = 0;
    const fdt32_t *prop = fdt_getprop(fdt, node, name, &len);

    if (!prop || len != (int)sizeof(*prop))
        return -1;
    u32 val = fdt32_ld(prop);
    if (val < 1 || val > 2)
        return -1;
    return (int)val;
}

static int dt_ranges_step(const void *fdt, int bus, int parent, u64 *addr, u64 size, bool forward)
{
    int len = 0;
    const fdt32_t *ranges = fdt_getprop(fdt, bus, "ranges", &len);
    int child_ac = dt_explicit_cells(fdt, bus, "#address-cells");
    int child_sc = dt_explicit_cells(fdt, bus, "#size-cells");
    int parent_ac = dt_explicit_cells(fdt, parent, "#address-cells");

    if (!ranges || child_ac < 0 || child_sc < 0 || parent_ac < 0)
        return -1;
    int src_ac = forward ? child_ac : parent_ac;
    int dst_ac = forward ? parent_ac : child_ac;
    if (src_ac == 1 && (*addr > UINT32_MAX || size - 1 > UINT32_MAX - *addr))
        return -1;
    if (!len) {
        if (dst_ac == 1 && (*addr > UINT32_MAX || size - 1 > UINT32_MAX - *addr))
            return -1;
        return 0;
    }

    int stride = child_ac + parent_ac + child_sc;
    if (len % (int)(stride * sizeof(*ranges)))
        return -1;

    int entries = len / (int)(stride * sizeof(*ranges));
    for (int i = 0; i < entries; i++, ranges += stride) {
        u64 rchild = dt_fdt_read_cells(ranges, child_ac);
        u64 rparent = dt_fdt_read_cells(ranges + child_ac, parent_ac);
        u64 rsize = dt_fdt_read_cells(ranges + child_ac + parent_ac, child_sc);

        if (!rsize || rchild > UINT64_MAX - rsize || rparent > UINT64_MAX - rsize)
            return -1;
        u64 rsrc = forward ? rchild : rparent;
        u64 rdst = forward ? rparent : rchild;
        if (*addr < rsrc || *addr - rsrc >= rsize)
            continue;
        u64 off = *addr - rsrc;
        if (size > rsize - off) {
            if (forward)
                return -1;
            continue;
        }
        u64 mapped = rdst + off;
        if (dst_ac == 1 && (mapped > UINT32_MAX || size - 1 > UINT32_MAX - mapped))
            return -1;
        *addr = mapped;
        return 0;
    }
    return -1;
}

static int dt_untranslate_range(const void *fdt, int bus, u64 phys, u64 size, u64 *out)
{
    int chain[8];
    int depth = 0;

    if (!size || phys > UINT64_MAX - size)
        return -1;

    for (int cur = bus; cur > 0;) {
        if (depth >= (int)ARRAY_SIZE(chain))
            return -1;
        chain[depth++] = cur;
        cur = fdt_parent_offset(fdt, cur);
        if (cur < 0)
            return -1;
    }

    u64 addr = phys;
    for (int d = depth - 1; d >= 0; d--) {
        int p = d + 1 < depth ? chain[d + 1] : 0;
        if (dt_ranges_step(fdt, chain[d], p, &addr, size, false))
            return -1;
    }

    /* Confirm Linux's forward child-first ranges walk maps addr back to phys. */
    u64 roundtrip = addr;
    for (int d = 0; d < depth; d++) {
        int p = d + 1 < depth ? chain[d + 1] : 0;
        if (dt_ranges_step(fdt, chain[d], p, &roundtrip, size, true))
            return -1;
    }
    if (roundtrip != phys)
        return -1;

    *out = addr;
    return 0;
}

static void dt_set_t6050_mcc(void)
{
    int node = fdt_node_offset_by_compatible(dt, -1, "apple,t6050-mcc");
    if (node < 0)
        return;

    const char *why = "DT";
    u64 *buf = NULL;

    if (fdt_node_offset_by_compatible(dt, node, "apple,t6050-mcc") >= 0)
        goto err;

    int slen = 0;
    const char *status = fdt_getprop(dt, node, "status", &slen);
    if (!status || slen != (int)sizeof("disabled") ||
        memcmp(status, "disabled", sizeof("disabled")))
        return;

    int parent = fdt_parent_offset(dt, node);
    if (parent < 0 || dt_explicit_cells(dt, parent, "#address-cells") != 2 ||
        dt_explicit_cells(dt, parent, "#size-cells") != 2)
        goto err;

    why = "ADT";
    int armio = adt_path_offset(adt, "/arm-io");
    u64 dies = 0, die_mask = 0;
    int r_dies = armio >= 0 ? dt_adt_get_u64(armio, "die-count", &dies) : 0;
    int path[8];
    int anode = adt_path_offset_trace(adt, "/arm-io/mcc", path);
    if (r_dies < 0 || (r_dies > 0 && dies != 1) || anode < 0 ||
        !adt_is_compatible(adt, anode, "mcc,t6050"))
        goto err;

    int r_dmask = dt_adt_get_u64(anode, "die-enable-mask", &die_mask);
    if (r_dmask < 0 || (r_dmask > 0 && die_mask != 1) || (!r_dies && !r_dmask))
        goto err;

    u64 reg_idx = 0, amcc_count = 0, amcc_mask = 0;
    if (dt_adt_get_u64(anode, "amcc-reg-idx", &reg_idx) <= 0 || reg_idx > INT32_MAX ||
        dt_adt_get_u64(anode, "amcc-count", &amcc_count) <= 0 || !amcc_count || amcc_count > 64 ||
        dt_adt_get_u64(anode, "amcc-enable-mask", &amcc_mask) <= 0)
        goto err;

    u64 all_amccs = amcc_count == 64 ? ~0ULL : (1ULL << amcc_count) - 1;
    if (!amcc_mask || (amcc_mask & ~all_amccs))
        goto err;

    u64 ch_mask = 0, channels = 0;
    int r = dt_adt_get_u64(anode, "dcs-channel-enable-mask", &ch_mask);
    if (r < 0)
        goto err;
    if (r > 0) {
        if (dt_adt_get_u64(anode, "dcs-count-per-amcc", &channels) <= 0 || !channels ||
            channels > 64 / amcc_count)
            goto err;
        u64 all_ch = amcc_count * channels == 64 ? ~0ULL : (1ULL << (amcc_count * channels)) - 1;
        if (!ch_mask || (ch_mask & ~all_ch))
            goto err;
        for (u64 b = 0; b < amcc_count * channels; b++) {
            if ((ch_mask & (1ULL << b)) && !(amcc_mask & (1ULL << (b / channels))))
                goto err;
        }
    }

    why = "lock-regs";
    int lnode = adt_path_offset(adt, "/chosen/lock-regs/amcc");
    u64 planes = 0, stride = 0;
    if (lnode < 0 || dt_adt_get_u64(lnode, "plane-count", &planes) <= 0 || !planes ||
        planes > T6050_MCC_MAX_PLANES || dt_adt_get_u64(lnode, "plane-stride", &stride) <= 0 ||
        stride < T6050_MCC_PLANE_SIZE || (stride & (T6050_MCC_PLANE_SIZE - 1)))
        goto err;

    u64 pmask = 0;
    u64 expect = planes == 64 ? ~0ULL : (1ULL << planes) - 1;
    r = dt_adt_get_u64(anode, "amcc-plane-enable-mask", &pmask);
    if (r < 0 || (r > 0 && pmask != expect))
        goto err;

    unsigned int enabled_amccs = __builtin_popcountll(amcc_mask);
    if (planes > T6050_MCC_MAX_PLANES / enabled_amccs ||
        (planes - 1) > (UINT64_MAX - T6050_MCC_PLANE_SIZE) / stride)
        goto err;
    unsigned int total_planes = enabled_amccs * (unsigned int)planes;
    u64 reach = (planes - 1) * stride + T6050_MCC_PLANE_SIZE;

    u32 ap_len = 0;
    const u8 *apertures = adt_getprop(adt, lnode, "aperture-phys-addr", &ap_len);
    if (!apertures || !ap_len || (ap_len % sizeof(u64)))
        goto err;
    u32 ap_count = ap_len / sizeof(u64);
    u64 listed_aps = 0, aperture_size = 0;
    r = dt_adt_get_u64(lnode, "aperture-count", &listed_aps);
    if (r < 0 || (r > 0 && listed_aps != ap_count))
        goto err;
    r = dt_adt_get_u64(lnode, "aperture-size", &aperture_size);
    if (r < 0 || (r > 0 && aperture_size < reach))
        goto err;

    buf = malloc(total_planes * 3 * sizeof(*buf));
    if (!buf) {
        why = "OOM";
        goto err;
    }
    fdt64_t *reg = (fdt64_t *)buf;
    u64 *seen = buf + total_planes * 2;

    why = "ranges";
    unsigned int out_idx = 0;
    for (u64 i = 0; i < amcc_count; i++) {
        if (!(amcc_mask & (1ULL << i)))
            continue;
        u64 base = 0, size = 0;
        if (reg_idx > (u64)INT32_MAX - i ||
            adt_get_reg(adt, path, "reg", (int)(reg_idx + i), &base, &size) < 0 || !base ||
            (base & (T6050_MCC_PLANE_SIZE - 1)) || size < reach || base > UINT64_MAX - size)
            goto err;
        bool listed = false;
        for (u32 j = 0; j < ap_count && !listed; j++) {
            u64 ap;
            memcpy(&ap, apertures + j * sizeof(u64), sizeof(ap));
            listed = ap == base;
        }
        if (!listed || (aperture_size && size != aperture_size))
            goto err;
        for (u64 p = 0; p < planes; p++) {
            u64 phys = base + p * stride;
            for (unsigned int k = 0; k < out_idx; k++)
                if (phys < seen[k] + T6050_MCC_PLANE_SIZE && seen[k] < phys + T6050_MCC_PLANE_SIZE)
                    goto err;
            u64 bus_addr = 0;
            if (dt_untranslate_range(dt, parent, phys, T6050_MCC_PLANE_SIZE, &bus_addr))
                goto err;
            seen[out_idx] = phys;
            reg[out_idx * 2] = cpu_to_fdt64(bus_addr);
            reg[out_idx * 2 + 1] = cpu_to_fdt64(T6050_MCC_PLANE_SIZE);
            out_idx++;
        }
    }

    why = "FDT write";
    if (fdt_setprop(dt, node, "reg", reg, total_planes * 2 * sizeof(*reg)) ||
        fdt_setprop_string(dt, node, "status", "okay"))
        goto err;

    free(buf);
    printf("FDT: T6050 MCC: enabled (%u AMCCs, %u planes)\n", enabled_amccs, total_planes);
    return;

err:
    free(buf);
    printf("FDT: T6050 MCC: %s; leaving disabled\n", why);
}
#endif /* ESP_STAGE2 */

void kboot_set_initrd(void *start, size_t size)
{
    initrd_start = start;
    initrd_size = size;
}

int kboot_set_chosen(const char *name, const char *value)
{
    int i = 0;
    char *copy = NULL;
    char renamed[128];

    if (!name) {
        chosen_lost = true;
        return -1;
    }
    /*
     * LEGACY-ASAHI(2027-02-28): normalize only known renamed asahi,* properties/families to
     * aurora,* (with m1n1-stage{1,2}-version read as aura-stage{1,2}-version); the device tree
     * also gets the old name back from aurora_legacy_chosen_aliases(). Any explicit custom
     * asahi,* property outside the rename inventory is preserved under its configured name.
     */
    if (!strncmp(name, "asahi,", 6)) {
        static const char *const known_props[] = {
            "os-fw-version",        "system-fw-version",
            "iboot1-version",       "iboot2-version",
            "m1n1-stage1-version",  "m1n1-stage2-version",
            "efi-system-partition", "speaker-id",
            "show-notch",           "m3-defaults",
            "wifi-mac-address",     "kblang-code",
            "aura-oslog-overlap",   NULL,
        };
        static const char *const known_families[] = {
            "t6030-", "t6031-", "t6034-", "t6041-", "t6050-",
            "t8122-", "j613-",  "j615-",  "j713-",  NULL,
        };
        const char *rest = name + 6;
        bool known = false;
        for (int k = 0; known_props[k] && !known; k++)
            if (!strcmp(rest, known_props[k]))
                known = true;
        for (int k = 0; known_families[k] && !known; k++)
            if (!strncmp(rest, known_families[k], strlen(known_families[k])))
                known = true;
        if (known) {
            int n;
            if (!strcmp(rest, "m1n1-stage1-version") || !strcmp(rest, "m1n1-stage2-version"))
                n = snprintf(renamed, sizeof(renamed), "aurora,aura-%s", rest + 5);
            else
                n = snprintf(renamed, sizeof(renamed), "aurora,%s", rest);
            if (n < 0 || n >= (int)sizeof(renamed)) {
                chosen_lost = true;
                return -1;
            }
            name = renamed;
        }
    }
    /* The new value first: a failure leaves an existing entry (an owner's =0) as it was */
    if (value) {
        copy = calloc(strlen(value) + 1, 1);
        if (!copy) {
            chosen_lost = true;
            return -1;
        }
        strcpy(copy, value);
    }

    for (i = 0; i < MAX_CHOSEN_PARAMS; i++) {
        if (!chosen_params[i][0]) {
            chosen_params[i][0] = calloc(strlen(name) + 1, 1);
            if (!chosen_params[i][0]) {
                free(copy);
                chosen_lost = true;
                return -1;
            }
            strcpy(chosen_params[i][0], name);
            break;
        }

        if (!strcmp(name, chosen_params[i][0]))
            break;
    }

    if (i >= MAX_CHOSEN_PARAMS) {
        free(copy);
        chosen_lost = true;
        return -1;
    }

    free(chosen_params[i][1]);
    chosen_params[i][1] = copy;
    chosen_is_default[i] = false;
    return i;
}

void kboot_set_config_lost(void)
{
    chosen_lost = true;
}

bool kboot_config_lost(void)
{
    return chosen_lost;
}

void kboot_delete_chosen(const char *name)
{
    if (!name)
        return;

    for (int i = 0; i < MAX_CHOSEN_PARAMS && chosen_params[i][0]; i++) {
        if (strcmp(name, chosen_params[i][0]))
            continue;
        free(chosen_params[i][0]);
        free(chosen_params[i][1]);
        memmove(&chosen_params[i], &chosen_params[i + 1],
                (MAX_CHOSEN_PARAMS - i - 1) * sizeof(chosen_params[0]));
        memset(&chosen_params[MAX_CHOSEN_PARAMS - 1], 0, sizeof(chosen_params[0]));
        memmove(&chosen_is_default[i], &chosen_is_default[i + 1],
                (MAX_CHOSEN_PARAMS - i - 1) * sizeof(chosen_is_default[0]));
        chosen_is_default[MAX_CHOSEN_PARAMS - 1] = false;
        return;
    }
}

int kboot_set_uboot(const char *name, const char *value)
{
    int i = 0;

    if (!name)
        return -1;

    for (i = 0; i < MAX_UBOOT_CONFIGS; i++) {
        if (!uboot_config[i][0]) {
            uboot_config[i][0] = calloc(strlen(name) + 1, 1);
            strcpy(uboot_config[i][0], name);
            break;
        }

        if (!strcmp(name, uboot_config[i][0])) {
            free(uboot_config[i][1]);
            uboot_config[i][1] = NULL;
            break;
        }
    }

    if (i >= MAX_UBOOT_CONFIGS)
        return -1;

    if (value) {
        uboot_config[i][1] = calloc(strlen(value) + 1, 1);
        strcpy(uboot_config[i][1], value);
    }

    return i;
}

#define LOGBUF_SIZE SZ_16K

struct {
    void *buffer;
    size_t wp;
} logbuf;

static bool log_console_iodev_can_write(void *opaque)
{
    UNUSED(opaque);
    return !!logbuf.buffer;
}

static ssize_t log_console_iodev_write(void *opaque, const void *buf, size_t len)
{
    UNUSED(opaque);

    if (!logbuf.buffer)
        return 0;

    ssize_t wrote = 0;
    size_t remain = LOGBUF_SIZE - logbuf.wp;
    while (remain < len) {
        memcpy(logbuf.buffer + logbuf.wp, buf, remain);
        logbuf.wp = 0;
        wrote += remain;
        buf += remain;
        len -= remain;
        remain = LOGBUF_SIZE;
    }
    memcpy(logbuf.buffer + logbuf.wp, buf, len);
    wrote += len;
    logbuf.wp = (logbuf.wp + len) % LOGBUF_SIZE;

    return wrote;
}

const struct iodev_ops iodev_log_ops = {
    .can_write = log_console_iodev_can_write,
    .write = log_console_iodev_write,
};

struct iodev iodev_log = {
    .ops = &iodev_log_ops,
    .usage = USAGE_CONSOLE,
    .lock = SPINLOCK_INIT,
};

/* "0x..." to a number; 0 for anything else. */
static u64 parse_hex_u64(const char *s)
{
    u64 v = 0;
    if (!s || s[0] != '0' || (s[1] != 'x' && s[1] != 'X') || !s[2])
        return 0;
    for (s += 2; *s; s++) {
        int d = (*s >= '0' && *s <= '9')   ? *s - '0'
                : (*s >= 'a' && *s <= 'f') ? *s - 'a' + 10
                : (*s >= 'A' && *s <= 'F') ? *s - 'A' + 10
                                           : -1;
        if (d < 0 || v >> 60)
            return 0;
        v = (v << 4) | d;
    }
    return v;
}

static int dt_setup_mtd_phram(void)
{
    char node_name[64];
    snprintf(node_name, sizeof(node_name), "flash@%lx", (u64)adt);

    int node = dt_get_or_add_reserved_mem(node_name, "phram", false, (u64)adt,
                                          ALIGN_UP(cur_boot_args.devtree_size, SZ_16K));

    if (node > 0) {
        int ret = fdt_setprop_string(dt, node, "label", "adt");
        if (ret)
            bail("FDT: failed to setup ADT MTD phram label\n");
    }

    // init memory backed iodev for console log
    logbuf.buffer = (void *)top_of_memory_alloc(LOGBUF_SIZE);
    if (!logbuf.buffer)
        bail("FDT: failed to allocate aura log buffer\n");

    snprintf(node_name, sizeof(node_name), "flash@%lx", (u64)logbuf.buffer);
    node = dt_get_or_add_reserved_mem(node_name, "phram", false, (u64)logbuf.buffer, SZ_16K);

    if (node > 0) {
        int ret = fdt_setprop_string(dt, node, "label", "aura_stage2.log");
        if (ret)
            bail("FDT: failed to setup aura log MTD phram label\n");
    }

    /* Stage 1 left its console in a page it took off the top of RAM. */
    for (int i = 0; i < MAX_CHOSEN_PARAMS && chosen_params[i][0]; i++) {
        if (strcmp(chosen_params[i][0], "aurora,stage1-log") || !chosen_params[i][1])
            continue;
        u64 pa = parse_hex_u64(chosen_params[i][1]);
        if (!pa || pa & (SZ_16K - 1))
            break;
        snprintf(node_name, sizeof(node_name), "flash@%lx", pa);
        node = dt_get_or_add_reserved_mem(node_name, "phram", false, pa, SZ_16K);
        if (node > 0 && fdt_setprop_string(dt, node, "label", "aura_stage1.log"))
            bail("FDT: failed to setup aura stage 1 log label\n");
        break;
    }

    return 0;
}

/*
 * The second display (J873g HDMI on DCPEXT0 next to USB-C) becomes a second
 * simple-framebuffer at the root: Linux creates a device only for the first
 * simple-framebuffer child of /chosen.
 */
static int dt_set_fb2_t8152(void)
{
    const struct boot_video *v = &display_second_video;

    if (!v->base)
        return 0;
    if ((v->depth & 0xff) != 32) {
        printf("FDT: second framebuffer depth %lu unsupported, not adding it\n", v->depth);
        return 0;
    }

    char name[32];
    snprintf(name, sizeof(name), "framebuffer@%lx", v->base);
    int node = fdt_add_subnode(dt, 0, name);
    if (node < 0)
        bail("FDT: couldn't add %s\n", name);

    fdt64_t reg[2] = {cpu_to_fdt64(v->base), cpu_to_fdt64(v->stride * v->height)};
    if (fdt_setprop_string(dt, node, "compatible", "simple-framebuffer") ||
        fdt_setprop(dt, node, "reg", reg, sizeof(reg)) ||
        fdt_setprop_u32(dt, node, "width", v->width) ||
        fdt_setprop_u32(dt, node, "height", v->height) ||
        fdt_setprop_u32(dt, node, "stride", v->stride) ||
        fdt_setprop_string(dt, node, "format", "x8r8g8b8"))
        bail("FDT: couldn't describe %s\n", name);

    printf("FDT: %s %lux%lu\n", name, v->width, v->height);
    return 0;
}

static int dt_t8152_dram(u64 *dram, u64 *size)
{
    int chosen = adt_path_offset(adt, "/chosen");
    if (chosen < 0 || ADT_GETPROP(adt, chosen, "dram-base", dram) != 8 ||
        ADT_GETPROP(adt, chosen, "dram-size", size) != 8 || !*size || *dram > UINT64_MAX - *size)
        bail("FDT: invalid T8152 display DRAM bounds\n");
    return 0;
}

/* Reserve both physical views of every firmware segment of a DCP or its nub,
 * including the nub-only buffers. The firmware's remap field may differ from phys. */
static int dt_reserve_t8152_dcp_segments(const char *path, u64 dram, u64 size)
{
    int node = adt_path_offset(adt, path);
    u32 len;
    const struct adt_segment_ranges *seg =
        node < 0 ? NULL : adt_getprop(adt, node, "segment-ranges", &len);
    if (!seg || !len || len % sizeof(*seg))
        bail("FDT: missing T8152 display segments: %s\n", path);
    for (u32 s = 0; s < len / sizeof(*seg); s++) {
        u64 addresses[] = {seg[s].phys, seg[s].remap};
        for (size_t a = 0; a < ARRAY_SIZE(addresses); a++) {
            u64 base = addresses[a], count = seg[s].size;
            if (!count || base < dram || base > dram + size || count > dram + size - base)
                bail("FDT: invalid T8152 DCP segment %u\n", s);
            u64 start = ALIGN_DOWN(base, SZ_16K);
            u64 end = ALIGN_UP(base + count, SZ_16K);
            if (fdt_add_mem_rsv(dt, start, end - start))
                bail("FDT: couldn't reserve T8152 DCP segment\n");
        }
    }
    return 0;
}

/*
 * The J873g (T8152) device trees come with their own loader contract (Linux
 * tools/aurora/j873/loader): the machine is brought up in j873g_run_proxy(),
 * and beyond /chosen only the CPUs, MAC addresses, the second framebuffer and
 * the memory map are filled in here.
 */
/* The apple,t8152-dcp-iboot node whose coprocessor registers start at @coproc. */
static int dt_t8152_dcp_node(u64 coproc)
{
    int node = -1;

    while ((node = fdt_node_offset_by_compatible(dt, node, "apple,t8152-dcp-iboot")) >= 0) {
        int len, parent = fdt_parent_offset(dt, node);
        const fdt64_t *reg = fdt_getprop(dt, node, "reg", &len);
        if (reg && len >= 16 && parent >= 0 && fdt_address_cells(dt, parent) == 2 &&
            fdt_size_cells(dt, parent) == 2 && fdt64_ld(reg) == coproc)
            return node;
    }
    return -1;
}

static int dt_set_display_t8152(void)
{
    u64 dram, size;
    if (dt_t8152_dram(&dram, &size) || dt_reserve_t8152_dcp_segments("/arm-io/dcp", dram, size) ||
        dt_reserve_t8152_dcp_segments("/arm-io/dcp/iop-dcp-nub", dram, size))
        return -1;
    int trace[8];
    u64 base, count;
    if (adt_path_offset_trace(adt, "/vram", trace) < 0 ||
        adt_get_reg(adt, trace, "reg", 0, &base, &count) || !count || base < dram ||
        base > dram + size || count > dram + size - base || fdt_add_mem_rsv(dt, base, count))
        bail("FDT: invalid T8152 VRAM reservation\n");
    u64 fb = cur_boot_args.video.base, stride = cur_boot_args.video.stride;
    u64 height = cur_boot_args.video.height;
    if (!fb || !stride || !height || height > UINT64_MAX / stride || fb < dram ||
        fb > dram + size || stride * height > dram + size - fb ||
        fdt_add_mem_rsv(dt, ALIGN_DOWN(fb, SZ_16K),
                        ALIGN_UP(fb + stride * height, SZ_16K) - ALIGN_DOWN(fb, SZ_16K)))
        bail("FDT: invalid T8152 framebuffer reservation\n");

    /*
     * Publish apple,afk-active-endpoints = <0> on the main DCP (and on dcpext0
     * when aura drove a second display) so apple_dcpib knows this loader ran
     * the T8152 AFK hand-off; dt_set_live_afk_t8152() overwrites it if any
     * endpoint stayed running.
     */
    static const char *const handoff_paths[] = {"/arm-io/dcp", "/arm-io/dcpext0"};
    for (size_t i = 0; i < ARRAY_SIZE(handoff_paths); i++) {
        if (i == 1 && !display_second_attempted())
            continue;
        u64 coproc;
        if (adt_path_offset_trace(adt, handoff_paths[i], trace) < 0 ||
            adt_get_reg(adt, trace, "reg", 0, &coproc, NULL) < 0)
            continue;
        int node = dt_t8152_dcp_node(coproc);
        if (node >= 0 && fdt_setprop_u32(dt, node, "apple,afk-active-endpoints", 0))
            bail("FDT: couldn't report %s's AFK endpoint handoff\n", handoff_paths[i]);
    }

    printf("FDT: retained live T8152 DCP firmware, VRAM and framebuffer\n");
    return 0;
}

/*
 * Report in apple,afk-active-endpoints the AFK endpoints of a controller aura brought a display
 * up on that are still running at the hand-off, in this stage or in an earlier one whose
 * framebuffer this stage adopted (dcp.afk-live=), so that apple_dcpib stops each before it
 * starts it again. display_shutdown(DCP_HANDOFF) stops them on T8152 before this runs, so only
 * an endpoint that did not stop is left to report. An aura-started dcpext0's report is left to
 * this hand-off by dt_set_dcpext_t8152().
 */
static int dt_set_live_afk_t8152(void)
{
    static const char *const paths[] = {"/arm-io/dcp", "/arm-io/dcpext0"};

    for (size_t i = 0; i < ARRAY_SIZE(paths); i++) {
        u32 live = display_live_endpoints(paths[i]);
        u64 coproc;
        int trace[8];

        if (!live)
            continue;
        /* Advisory: a controller this Mac or its device tree lacks is skipped, not fatal. */
        if (adt_path_offset_trace(adt, paths[i], trace) < 0 ||
            adt_get_reg(adt, trace, "reg", 0, &coproc, NULL) < 0) {
            printf("FDT: no %s in the ADT; its AFK endpoints 0x%x are not reported\n", paths[i],
                   live);
            continue;
        }
        int node = dt_t8152_dcp_node(coproc);
        if (node < 0) {
            printf("FDT: no node for %s; its AFK endpoints 0x%x are not reported\n", paths[i],
                   live);
            continue;
        }
        if (fdt_setprop_u32(dt, node, "apple,afk-active-endpoints", live))
            bail("FDT: couldn't report %s's live AFK endpoints\n", paths[i]);
        printf("FDT: %s hands AFK endpoints 0x%x to Linux running\n", paths[i], live);
    }
    return 0;
}

/*
 * J804 (T8152) internal display handoff for Linux's DCP driver. Opt-in with the kernel argument
 * j804.dcp=1; without it, or if any check or later step fails, nothing is published (the tree is
 * edited in a dt_display_transaction()) and the display nodes stay disabled (the panel keeps the
 * simple-framebuffer).
 *
 * iBoot leaves the DCP running with its firmware mapped through locked DART tables. The ADT
 * iop-dcp-nub segment-ranges give each segment's physical address and, in "remap", its DVA in the
 * DARTs' 1 TiB window, except __OS_LOG (flags 0xa), whose remap repeats the physical address. Every
 * dart-dcp SID 23 page and every dart-disp0 SID 0 / SID 16 page is checked against those segments
 * before anything is published: dcp gets one reserved region per segment, display (SID 0) and
 * disp0_piodma (SID 16) get the flags-2 segments their tables map, with iommu-addresses.
 */
#define J804_DCP_COPROC 0x286e00000UL
#define J804_DART_DCP   0x286340000UL
#define J804_DART_DISP0 0x286300000UL
#define J804_DCP_SID    23

static int j804_dcp_page(u64 iova, u64 physical, void *opaque)
{
    struct j713_display_maps *maps = opaque;
    for (u32 i = 0; i < maps->count; i++) {
        const struct adt_segment_ranges *seg = &maps->segments[i];
        u64 start = seg->remap & ((1ULL << 36) - 1);
        u64 size = ALIGN_UP((u64)seg->size, SZ_16K);
        if (seg->unk == 0xa || iova < start || iova - start >= size)
            continue;
        if ((seg->remap >> 36) != 0x10 || physical != seg->phys + iova - start)
            return -1;
        maps->bytes[i] += SZ_16K;
        return 0;
    }
    return -1;
}

/* One DCPEXT's handoff, in a display transaction: all of it or nothing. */
static int dt_set_dcpext_t8152_one(unsigned int n)
{
    char path[24], nub[48];
    u64 dram, size, coproc;
    int trace[8];

    snprintf(path, sizeof(path), "/arm-io/dcpext%u", n);
    snprintf(nub, sizeof(nub), "%s/iop-dcpext%u-nub", path, n);
    if (adt_path_offset_trace(adt, path, trace) < 0 ||
        adt_get_reg(adt, trace, "reg", 0, &coproc, NULL) < 0 || dt_t8152_dram(&dram, &size) ||
        dt_reserve_t8152_dcp_segments(path, dram, size) ||
        dt_reserve_t8152_dcp_segments(nub, dram, size))
        return -1;
    int node = dt_t8152_dcp_node(coproc);
    if (node < 0 || fdt_setprop_u32(dt, node, "apple,afk-active-endpoints", 0) ||
        fdt_setprop_empty(dt, node, "apple,rtkit-wake"))
        return -1;
    return 0;
}

static bool dt_bootargs_have(const char *token)
{
    int node = fdt_path_offset(dt, "/chosen"), len = 0;
    const char *args = node < 0 ? NULL : fdt_getprop(dt, node, "bootargs", &len);
    size_t n = strlen(token);

    if (!args || len <= 0)
        return false;
    for (const char *p = args; (p = strstr(p, token)); p += n)
        if ((p == args || dt_bootarg_space(p[-1])) && (!p[n] || dt_bootarg_space(p[n])))
            return true;
    return false;
}

static int dt_set_status_okay_iommu(const char *alias)
{
    int node = fdt_path_offset(dt, alias);
    int dart = node < 0 ? -1 : dt_get_iommu_node(node, 0);
    if (dart < 0 || fdt_setprop_string(dt, dart, "status", "okay"))
        return -1;
    node = fdt_path_offset(dt, alias);
    if (node < 0 || fdt_setprop_string(dt, node, "status", "okay"))
        return -1;
    return 0;
}

/*
 * J873g DCPEXT0 and DCPEXT1 that aura did not start: iBoot loaded their firmware
 * and left the coprocessor running, waiting for the RTKit wake, with no AFK
 * endpoint started. apple_dcpib wakes such a controller for a USB-C display
 * once its firmware is reserved and the node carries apple,rtkit-wake and
 * apple,afk-active-endpoints. Only a controller found in that state gets them;
 * a promise left in the tree is withdrawn first. Read only: the coprocessor is
 * read only after its PSD service reads powered, as a read while gated hangs.
 */
static void dt_set_dcpext_t8152(void)
{
    for (unsigned int n = 0; n < 2; n++) {
        char path[24];
        u64 coproc;
        u32 gate;
        int trace[8];

        snprintf(path, sizeof(path), "/arm-io/dcpext%u", n);
        int adt_node = adt_path_offset_trace(adt, path, trace);
        if (adt_node < 0 || adt_get_reg(adt, trace, "reg", 0, &coproc, NULL) < 0 ||
            ADT_GETPROP(adt, adt_node, "power-gates", &gate) != sizeof(gate))
            continue;
        int node = dt_t8152_dcp_node(coproc);
        if (node < 0)
            continue;
        int ret = fdt_delprop(dt, node, "apple,rtkit-wake");
        if (ret && ret != -FDT_ERR_NOTFOUND) {
            printf("FDT: cannot clear the dcpext%u wake handoff\n", n);
            continue;
        }
        /*
         * An HDMI session aura started is a running one, not one to wake. Its
         * apple,afk-active-endpoints would describe that session's live
         * endpoints. Publishing or withdrawing it is the display hand-off's
         * job (dt_set_display_t8152() runs first), so it is not touched here.
         */
        if (n == 0 && display_second_attempted()) {
            printf("FDT: dcpext0 was started by aura; no RTKit wake handoff\n");
            continue;
        }
        node = dt_t8152_dcp_node(coproc);
        ret = node < 0 ? node : fdt_delprop(dt, node, "apple,afk-active-endpoints");
        if (ret && ret != -FDT_ERR_NOTFOUND) {
            printf("FDT: cannot clear the dcpext%u AFK report\n", n);
            continue;
        }
        u32 state = t8152_psd_state(gate);
        asc_dev_t *asc = state ? NULL : asc_init(path);
        bool running = asc && asc_cpu_running(asc);
        asc_free(asc);
        if (!running) {
            printf("FDT: dcpext%u is not waiting for a wake (PSD state %u); kernel gate remains "
                   "closed\n",
                   n, state);
            continue;
        }
        if (dt_display_transaction(dt_set_dcpext_t8152_one, n))
            printf("FDT: dcpext%u firmware not reserved; kernel gate remains closed\n", n);
        else
            printf("FDT: dcpext%u firmware reserved, left to the kernel to wake\n", n);
    }
}

/*
 * The internal DCP's RTKit state at the hand-off, for apple_dcpib: 1 when it runs, 0 when
 * aura quiesced it after a failed display setup. Omitted when aura never started it.
 */
static int dt_set_dcp_state_t8152(void)
{
    int state = display_dcp_handoff_state();
    if (state < 0)
        return 0;
    int chosen = fdt_path_offset(dt, "/chosen");
    if (chosen < 0 || fdt_setprop_u32(dt, chosen, "apple,dcp-rtkit-running", state))
        bail("FDT: couldn't set apple,dcp-rtkit-running\n");
    printf("FDT: internal DCP %s at the hand-off\n", state ? "running" : "stopped");
    return 0;
}

/*
 * T8152 PMP: this Mac's PMP values (board-id, dram-vendor-id, dram-capacity and every
 * iop-pmp-nub tunable), copied from the ADT by dt_fill_pmp() onto the tree's pmp node, found by
 * its apple,t8152-pmp-v2 compatible, as dt_pass_pmp() does for T6030 and T8122. Values only: the
 * node's status is the tree's (or its overlay's) to set, never this loader's. All or nothing: a
 * refused copy leaves the node exactly as the tree gave it, logs why, and the boot goes on.
 */
#define T8152_PMP_COMPAT "apple,t8152-pmp-v2"

static int dt_set_pmp_t8152_one(unsigned int unused)
{
    int node = fdt_node_offset_by_compatible(dt, -1, T8152_PMP_COMPAT);

    UNUSED(unused);
    if (node < 0)
        return -1;
    return dt_fill_pmp(node);
}

static void dt_set_pmp_t8152(void)
{
    int node = fdt_node_offset_by_compatible(dt, -1, T8152_PMP_COMPAT);
    char path[64];

    if (node < 0)
        return;
    if (fdt_get_path(dt, node, path, sizeof(path)))
        strcpy(path, T8152_PMP_COMPAT);
    if (dt_display_transaction(dt_set_pmp_t8152_one, 0))
        printf("FDT: T8152 PMP values not copied from the ADT; %s left as it was\n", path);
    else
        printf("FDT: T8152 PMP values copied from the ADT to %s\n", path);
}

/*
 * T8152 camera: two ADT values the kernel's ISP driver reads from its node, on any tree with an
 * apple,t8152-isp node; the ADT properties below are the other half of the selector.
 *
 *   apple,lpdprx-cfg-fuses = <fuse76 fuse532 fuse549>   /arm-io/isp lpdprx_cfg_fuse76,
 *                                                       lpdprx_cfg_fuse532, lpdprx_cfg_fuse549
 *   apple,cil-config = <u32>                            /arm-io/eic cil-gpio-config
 *
 * Each ADT value must be exactly a u32; the three receiver words are written together or not at
 * all. A missing or odd value leaves that DT property as the tree gave it and is logged. Never
 * fatal, and the node's status is not touched.
 */
static void dt_set_isp_adt_t8152(void)
{
    static const char *const fuses[] = {"lpdprx_cfg_fuse76", "lpdprx_cfg_fuse532",
                                        "lpdprx_cfg_fuse549"};
    fdt32_t cells[ARRAY_SIZE(fuses)];
    u32 value;
    int isp, anode;

    isp = fdt_node_offset_by_compatible(dt, -1, "apple,t8152-isp");
    if (isp < 0)
        return;

    anode = adt_path_offset(adt, "/arm-io/isp");
    for (size_t i = 0; i < ARRAY_SIZE(fuses); i++) {
        if (anode < 0 || adt_get_u32_exact(anode, fuses[i], &value)) {
            printf("FDT: T8152 ISP: ADT %s is missing or not a u32; "
                   "apple,lpdprx-cfg-fuses not copied\n",
                   fuses[i]);
            anode = -1;
            break;
        }
        cells[i] = cpu_to_fdt32(value);
    }
    if (anode >= 0) {
        if (fdt_setprop(dt, isp, "apple,lpdprx-cfg-fuses", cells, sizeof(cells)))
            printf("FDT: T8152 ISP: apple,lpdprx-cfg-fuses could not be set\n");
        else
            printf("FDT: T8152 ISP: receiver calibration copied from the ADT\n");
    }

    anode = adt_path_offset(adt, "/arm-io/eic");
    if (anode < 0 || adt_get_u32_exact(anode, "cil-gpio-config", &value)) {
        printf("FDT: T8152 ISP: ADT eic cil-gpio-config is missing or not a u32; "
               "apple,cil-config not copied\n");
        return;
    }
    isp = fdt_node_offset_by_compatible(dt, -1, "apple,t8152-isp");
    if (isp < 0 || fdt_setprop_u32(dt, isp, "apple,cil-config", value))
        printf("FDT: T8152 ISP: apple,cil-config could not be set\n");
    else
        printf("FDT: T8152 ISP: CIL configuration copied from the ADT\n");
}

/* Runs in dt_display_transaction(): a failure at any step discards every edit it made. */
static int dt_set_j804_dcp_handoff_one(unsigned int unused)
{
    (void)unused;
    int nub = adt_path_offset(adt, "/arm-io/dcp/iop-dcp-nub");
    int chosen = adt_path_offset(adt, "/chosen");
    u64 dram_start, dram_size;
    u32 len;
    if (nub < 0 || chosen < 0 || ADT_GETPROP(adt, chosen, "dram-base", &dram_start) < 0 ||
        ADT_GETPROP(adt, chosen, "dram-size", &dram_size) < 0 || !dram_size)
        bail("FDT: J804 DCP: missing ADT nub or DRAM bounds\n");
    const struct adt_segment_ranges *segments = adt_getprop(adt, nub, "segment-ranges", &len);
    if (!segments || !len || len % sizeof(*segments) || len / sizeof(*segments) > 32)
        bail("FDT: J804 DCP: invalid segment-ranges\n");
    u32 count = len / sizeof(*segments);
    for (u32 i = 0; i < count; i++) {
        u64 size = ALIGN_UP((u64)segments[i].size, SZ_16K);
        if (!size || (segments[i].phys | segments[i].remap) & (SZ_16K - 1) ||
            segments[i].phys < dram_start || segments[i].phys + size > dram_start + dram_size)
            bail("FDT: J804 DCP: invalid segment %u\n", i);
    }

    u32 cpu = read32(J804_DCP_COPROC + 0x44);
    if (!(cpu & BIT(4)))
        bail("FDT: J804 DCP: coprocessor is not running (CPU_CONTROL 0x%x)\n", cpu);

    /* Every page the running firmware maps must belong to a segment. */
    struct j713_display_maps dcpmap = {.segments = segments, .count = count};
    if (dart_walk_locked_t8110(J804_DART_DCP, 0x20000, J804_DCP_SID, dram_start, dram_size,
                               j804_dcp_page, &dcpmap))
        bail("FDT: J804 DCP: dart-dcp SID %u maps outside the firmware segments\n", J804_DCP_SID);

    const char *aliases[] = {"disp0", "disp0_piodma"};
    const u8 streams[] = {0, 16};
    struct j713_display_maps maps[2] = {
        {.segments = segments, .count = count},
        {.segments = segments, .count = count},
    };
    for (u32 n = 0; n < 2; n++) {
        if (dart_walk_locked_t8110(J804_DART_DISP0, 0xc000, streams[n], dram_start, dram_size,
                                   j713_display_page, &maps[n]))
            bail("FDT: J804 DCP: dart-disp0 SID %u maps outside the firmware segments\n",
                 streams[n]);
        for (u32 i = 0; i < count; i++)
            if (maps[n].bytes[i] && maps[n].bytes[i] != ALIGN_UP((u64)segments[i].size, SZ_16K))
                bail("FDT: J804 DCP: SID %u maps segment %u partially\n", streams[n], i);
    }

    const char *uuid = adt_getprop(adt, nub, "uuid", &len);
    if (!uuid || len != 37 || uuid[len - 1] ||
        fdt_setprop_string(dt, fdt_path_offset(dt, "dcp"), "apple,firmware-uuid", uuid))
        bail("FDT: J804 DCP: cannot publish the firmware UUID\n");

    if (dt_reserve_asc_firmware("/arm-io/dcp/iop-dcp-nub", NULL, "dcp", true, 0))
        bail("FDT: J804 DCP: firmware reservation failed\n");

    u32 phandles[2];
    for (u32 n = 0; n < 2; n++) {
        int node = fdt_path_offset(dt, aliases[n]);
        if (node < 0)
            bail("FDT: J804 DCP: no %s alias\n", aliases[n]);
        phandles[n] = fdt_get_phandle(dt, node);
        if (!phandles[n] && (fdt_generate_phandle(dt, &phandles[n]) ||
                             fdt_setprop_u32(dt, node, "phandle", phandles[n])))
            bail("FDT: J804 DCP: no phandle for %s\n", aliases[n]);
    }
    for (u32 i = 0; i < count; i++) {
        if (!maps[0].bytes[i] && !maps[1].bytes[i])
            continue;
        char name[64];
        snprintf(name, sizeof(name), "asc-firmware@%lx", segments[i].phys);
        u64 size = ALIGN_UP((u64)segments[i].size, SZ_16K);
        int node = dt_get_or_add_reserved_mem(name, "apple,asc-mem", true, segments[i].phys, size);
        if (node < 0)
            return -1;
        u32 phandle = fdt_get_phandle(dt, node);
        for (u32 n = 0; n < 2; n++) {
            if (!maps[n].bytes[i])
                continue;
            node = fdt_subnode_offset(dt, fdt_path_offset(dt, "/reserved-memory"), name);
            if (node < 0 ||
                dt_device_set_reserved_mem(node, name, phandles[n], segments[i].remap, size) ||
                dt_device_add_mem_region(aliases[n], phandle, NULL))
                return -1;
        }
    }

    if (dt_set_status_okay_iommu("dcp") || dt_set_status_okay_iommu("disp0") ||
        dt_set_status_okay_iommu("disp0_piodma"))
        bail("FDT: J804 DCP: could not enable the display nodes\n");
    printf("FDT: J804 DCP handoff published (%u segments, firmware %s)\n", count, uuid);
    return 0;
}

static int dt_set_j804_dcp_handoff(void)
{
    int dcp = fdt_path_offset(dt, "dcp");
    if (board_id != 0x22 || dcp < 0 || fdt_node_check_compatible(dt, dcp, "apple,t8152-dcp"))
        return 0;
    if (!dt_bootargs_have("j804.dcp=1")) {
        printf("FDT: J804 DCP handoff not requested (j804.dcp=1)\n");
        return 0;
    }
    return dt_display_transaction(dt_set_j804_dcp_handoff_one, 0);
}

/*
 * J804 (T8152) audio coprocessor (AOP) hand-off for the apple,t8152-aop kernel driver. Opt-in with
 * the kernel argument apple_aop.t8152_stage=N, N = 1, 2 or 3: the argument the kernel's driver
 * reads as well. Without it nothing below is read and the AOP nodes keep the status the device
 * tree gave them (disabled).
 *
 * Unlike T6040/T6041/T8132 (dt_set_aop_firmware) there is nothing to reserve or to fill in. As on
 * T8140, the firmware is started with what iBoot left: its boot arguments are not patched, and the
 * DRAM segments iBoot mapped for it (__EDATA, __SHARED, __EDATA_S) lie below the memory the OS is
 * given. What the kernel needs from the loader is the proof that this boot is in the state its
 * driver starts from. It is made with reads only:
 *
 *   - the device tree names the wrapper, the SRAM, both mailbox windows, the IOMMU and its
 *     streams, and (stage 3) the microphone DMA controller where this boot's ADT has them;
 *   - the AOP is halted (CPU control without the run bit): the kernel starts it, once per boot;
 *   - both mailboxes are idle (nothing waiting, every send slot free);
 *   - dart-sbr translates every stream the stage uses (0 AOP, 1 setup arena, and for stage 3
 *     39, the microphone DMA) through a valid root in DRAM. Its lock word is reported, not
 *     required: the kernel adopts this DART (apple,adopt-only) and never resets it.
 *
 * Then the nodes of the requested stage are enabled: the IOMMU, the two mailboxes and the AOP for
 * stages 1 and 2 (the kernel argument alone decides whether the audio device is created), and for
 * stage 3 also the DMA controller and the power-domain leaves the audio node names. Nothing is
 * started, powered, mapped or written to hardware here. A check that fails leaves every node
 * disabled and says why; the boot goes on without the microphones.
 */
#define J804_AOP_CPU_CONTROL 0x44
#define J804_AOP_CPU_RUN     BIT(4)
#define J804_MBOX_STATUS     0x20
#define J804_MBOX_WAITING    GENMASK(3, 0)
#define J804_MBOX_FREE       GENMASK(11, 8)
#define J804_MBOX_SLOTS      8
#define J804_DART_PROTECT    0x200
#define J804_DART_ENABLE     0xc00
#define J804_DART_TCR        0x1000
#define J804_DART_TTBR       0x1400
/* The secure-assigned image of an /arm-io block: its direct address + this (ADT pmap-io-ranges). */
#define J804_SECURE_IMAGE 0x40000000UL

static const char *j804_aop_why;
static char j804_aop_paths[8][96];
static unsigned int j804_aop_npaths;

static int j804_aop_reg(int node, int idx, u64 *base, u64 *size)
{
    int len;
    const fdt64_t *reg = node < 0 ? NULL : fdt_getprop(dt, node, "reg", &len);

    if (!reg || len < (int)((idx + 1) * 2 * sizeof(*reg)))
        return -1;
    *base = fdt64_ld(reg + 2 * idx);
    *size = fdt64_ld(reg + 2 * idx + 1);
    return 0;
}

/* The node a one-cell-argument phandle list entry points at, and its argument. */
static int j804_aop_ref(int node, const char *prop, int idx, int cells, u32 *arg)
{
    int len;
    const fdt32_t *list = node < 0 ? NULL : fdt_getprop(dt, node, prop, &len);

    if (!list || len < (int)((idx + 1) * cells * sizeof(*list)))
        return -1;
    if (arg)
        *arg = cells > 1 ? fdt32_ld(list + idx * cells + 1) : 0;
    return fdt_node_offset_by_phandle(dt, fdt32_ld(list + idx * cells));
}

static int j804_aop_enable(int node)
{
    if (node < 0 || j804_aop_npaths >= ARRAY_SIZE(j804_aop_paths) ||
        fdt_get_path(dt, node, j804_aop_paths[j804_aop_npaths], sizeof(j804_aop_paths[0])))
        return -1;
    j804_aop_npaths++;
    return 0;
}

/* Every mailbox interrupt the device tree names must be one of the ADT node's. */
static int j804_aop_irqs(int node, int adt_node)
{
    u32 adt_irqs[3];
    int len;
    const fdt32_t *irqs = fdt_getprop(dt, node, "interrupts", &len);

    if (!irqs || len <= 0 || len % (3 * sizeof(*irqs)) ||
        ADT_GETPROP_ARRAY(adt, adt_node, "interrupts", adt_irqs) != sizeof(adt_irqs))
        return -1;
    for (int i = 0; i < len / (int)(3 * sizeof(*irqs)); i++) {
        u32 irq = fdt32_ld(irqs + 3 * i + 1);

        if (irq != adt_irqs[0] && irq != adt_irqs[1] && irq != adt_irqs[2])
            return -1;
    }
    return 0;
}

static int j804_aop_commit(unsigned int unused)
{
    UNUSED(unused);
    for (unsigned int i = 0; i < j804_aop_npaths; i++) {
        int node = fdt_path_offset(dt, j804_aop_paths[i]);

        if (node < 0 || fdt_setprop_string(dt, node, "status", "okay"))
            return -1;
    }
    return 0;
}

static int dt_set_j804_aop_check(unsigned int stage)
{
    static const char *const mappers[] = {"/arm-io/dart-sbr/mapper-aop",
                                          "/arm-io/dart-sbr/mapper-exclave-aop",
                                          "/arm-io/dart-sbr/mapper-admac-leap-s"};
    int trace[8];
    u64 base, size, adt_base, adt_size, bank, bank_size, dram_base, dram_size, raw[2];
    u32 sid[3], num, arg, postoffice, alias, words[9];
    unsigned int nsid = stage >= 3 ? 3 : 2;

    j804_aop_npaths = 0;

    j804_aop_why = "the device tree does not have the AOP, its two mailboxes and its IOMMU";
    int aop = fdt_node_offset_by_compatible(dt, -1, "apple,t8152-aop");
    int mbox = j804_aop_ref(aop, "mboxes", 0, 1, NULL);
    int setup = j804_aop_ref(aop, "mboxes", 1, 1, NULL);
    int dart = j804_aop_ref(aop, "iommus", 0, 2, &sid[0]);
    if (aop < 0 || mbox < 0 || setup < 0 || dart < 0 ||
        fdt_node_check_compatible(dt, mbox, "apple,t8152-aop-mailbox") ||
        fdt_node_check_compatible(dt, setup, "apple,t8152-aop-setup-mailbox") ||
        fdt_node_check_compatible(dt, dart, "apple,t8152-dart") ||
        !fdt_getprop(dt, dart, "apple,adopt-only", NULL) ||
        j804_aop_ref(setup, "iommus", 0, 2, &sid[1]) != dart)
        return -1;

    j804_aop_why = "the ADT has no DRAM bounds";
    int chosen = adt_path_offset(adt, "/chosen");
    if (chosen < 0 || ADT_GETPROP(adt, chosen, "dram-base", &dram_base) != sizeof(dram_base) ||
        ADT_GETPROP(adt, chosen, "dram-size", &dram_size) != sizeof(dram_size) ||
        dram_size < SZ_16K || dram_base > UINT64_MAX - dram_size)
        return -1;

    /* The AOP: "mmio" is the SRAM (ADT reg[3]), "asc" the wrapper (ADT reg[0]). */
    j804_aop_why = "the AOP node does not match the ADT /arm-io/aop windows";
    int adt_aop = adt_path_offset_trace(adt, "/arm-io/aop", trace);
    if (adt_aop < 0 || !adt_is_compatible(adt, adt_aop, "iop,ascwrap-v8") ||
        adt_get_reg(adt, trace, "reg", 3, &adt_base, &adt_size) ||
        j804_aop_reg(aop, 0, &base, &size) || base != adt_base || !size || size > adt_size)
        return -1;
    u64 wrapper;
    if (adt_get_reg(adt, trace, "reg", 0, &adt_base, &adt_size) ||
        j804_aop_reg(aop, 1, &wrapper, &size) || wrapper != adt_base ||
        size < J804_AOP_CPU_CONTROL + 4 || size > adt_size)
        return -1;

    /*
     * The ordinary mailbox: window (2 * msgbox-mailbox-num + 1) * 0x80 of the bank at ADT reg[2]
     * (not on the post office, first register bank: the rule of asc.c).
     */
    j804_aop_why = "the AOP mailbox node does not match the ADT";
    u64 mbox_base, setup_base;
    if (adt_get_reg(adt, trace, "reg", 2, &bank, &bank_size) ||
        ADT_GETPROP(adt, adt_aop, "msgbox-mailbox-num", &num) != sizeof(num) ||
        ADT_GETPROP(adt, adt_aop, "msgbox-using-postoffice", &postoffice) != sizeof(postoffice) ||
        ADT_GETPROP(adt, adt_aop, "msgbox-using-alias", &alias) != sizeof(alias) || !alias ||
        j804_aop_reg(mbox, 0, &mbox_base, &size) || size != 0x80 ||
        mbox_base != bank + (2 * (u64)num + !postoffice) * 0x80 ||
        mbox_base + size > bank + bank_size || j804_aop_irqs(mbox, adt_aop))
        return -1;

    /*
     * The second mailbox: the ADT gives its window as an absolute address (the secure-assigned
     * image of the page after the ordinary bank), so its reg is used as it stands, without the
     * /arm-io translation.
     */
    j804_aop_why = "the AOP setup mailbox node does not match the ADT aop-exclave-mailbox";
    int adt_setup = adt_path_offset(adt, "/arm-io/aop-exclave-mailbox");
    if (adt_setup < 0 || ADT_GETPROP_ARRAY(adt, adt_setup, "reg", raw) != sizeof(raw) ||
        ADT_GETPROP(adt, adt_setup, "msgbox-mailbox-num", &num) != sizeof(num) ||
        ADT_GETPROP(adt, adt_setup, "msgbox-using-postoffice", &postoffice) != sizeof(postoffice) ||
        j804_aop_reg(setup, 0, &setup_base, &size) || size != 0x80 ||
        setup_base != raw[0] + (2 * (u64)num + !postoffice) * 0x80 ||
        setup_base + size > raw[0] + raw[1] || raw[0] != bank + bank_size + J804_SECURE_IMAGE ||
        j804_aop_irqs(setup, adt_setup))
        return -1;

    /* The IOMMU and the streams, by the ADT's mapper nodes. */
    j804_aop_why = "the IOMMU node or a stream number does not match the ADT dart-sbr";
    u64 dart_base, dart_size;
    if (adt_path_offset_trace(adt, "/arm-io/dart-sbr", trace) < 0 ||
        adt_get_reg(adt, trace, "reg", 0, &adt_base, &adt_size) ||
        j804_aop_reg(dart, 0, &dart_base, &dart_size) || dart_base != adt_base ||
        dart_size > adt_size || dart_size < J804_DART_TTBR + 4 * 64)
        return -1;

    int admac = -1;
    if (stage >= 3) {
        /*
         * The microphone DMA controller, through its secure-assigned image: the ADT's proxy node
         * gives that window and the receive channel (Linux channel 2 * n + 1).
         */
        j804_aop_why = "the audio node's DMA controller does not match the ADT (admac-leap-s)";
        int audio = fdt_subnode_offset(dt, aop, "audio");
        int adt_proxy = adt_path_offset(adt, "/arm-io/admac-hp-mic-ec-proxy");
        admac = j804_aop_ref(audio, "dmas", 0, 2, &arg);
        if (audio < 0 || admac < 0 || adt_proxy < 0 ||
            fdt_node_check_compatible(dt, admac, "apple,t8152-admac") ||
            adt_path_offset_trace(adt, "/arm-io/admac-leap-s", trace) < 0 ||
            adt_get_reg(adt, trace, "reg", 0, &adt_base, &adt_size) ||
            ADT_GETPROP_ARRAY(adt, adt_proxy, "reg", raw) != sizeof(raw) ||
            ADT_GETPROP(adt, adt_proxy, "dma-channel", &num) != sizeof(num) ||
            j804_aop_reg(admac, 0, &base, &size) || base != raw[0] || size != raw[1] ||
            raw[0] != adt_base + J804_SECURE_IMAGE || raw[1] != adt_size || arg != 2 * num + 1 ||
            j804_aop_ref(admac, "iommus", 0, 2, &sid[2]) != dart)
            return -1;
    }
    j804_aop_why = "the IOMMU node or a stream number does not match the ADT dart-sbr";
    for (unsigned int i = 0; i < nsid; i++) {
        int mapper = adt_path_offset(adt, mappers[i]);

        if (mapper < 0 || ADT_GETPROP(adt, mapper, "reg", &num) != sizeof(num) || num != sid[i] ||
            num >= 64)
            return -1;
    }

    /*
     * Reads only, with synchronous aborts and SErrors trapped: the CPU control word, the two
     * mailbox status words, and the DART's lock, enable, control and root words of the streams.
     */
    j804_aop_why = "a register read faulted";
    int exc_before = exc_count;
    exc_guard = GUARD_MARK | GUARD_SILENT;
    u32 cpu = read32(wrapper + J804_AOP_CPU_CONTROL);
    u32 mbox_status = read32(mbox_base + J804_MBOX_STATUS);
    u32 setup_status = read32(setup_base + J804_MBOX_STATUS);
    u32 protect = read32(dart_base + J804_DART_PROTECT);
    for (unsigned int i = 0; i < nsid; i++) {
        words[3 * i] = read32(dart_base + J804_DART_ENABLE + 4 * (sid[i] >> 5));
        words[3 * i + 1] = read32(dart_base + J804_DART_TCR + 4 * sid[i]);
        words[3 * i + 2] = read32(dart_base + J804_DART_TTBR + 4 * sid[i]);
    }
    sysop("dsb sy");
    sysop("isb");
    exc_guard = GUARD_OFF;
    if (exc_count != exc_before)
        return -1;
    printf("FDT: J804 AOP: CPU control 0x%x, mailbox status 0x%x / 0x%x, dart-sbr lock word 0x%x "
           "(%s)\n",
           cpu, mbox_status, setup_status, protect, protect & BIT(0) ? "locked" : "NOT locked");

    j804_aop_why = "the AOP is not halted (it was started in this boot)";
    if (cpu & J804_AOP_CPU_RUN)
        return -1;
    j804_aop_why = "a mailbox is not idle";
    if ((mbox_status & J804_MBOX_WAITING) || (setup_status & J804_MBOX_WAITING) ||
        FIELD_GET(J804_MBOX_FREE, mbox_status) != J804_MBOX_SLOTS ||
        FIELD_GET(J804_MBOX_FREE, setup_status) != J804_MBOX_SLOTS)
        return -1;
    j804_aop_why = "a dart-sbr stream is not translating through a valid root in DRAM";
    for (unsigned int i = 0; i < nsid; i++) {
        /* TCR: translate (bit 0) without bypass (bit 1); TTBR: valid (bit 0), root page. */
        u64 root = (u64)(words[3 * i + 2] & ~1U) << 12;

        printf("FDT: J804 AOP: stream %u control 0x%x root 0x%lx\n", sid[i], words[3 * i + 1],
               root);
        if (!(words[3 * i] & BIT(sid[i] & 31)) || (words[3 * i + 1] & 3) != 1 ||
            !(words[3 * i + 2] & 1) || root < dram_base || root - dram_base > dram_size - SZ_16K)
            return -1;
    }

    /* Suppliers first; the list is committed as one transaction. */
    j804_aop_why = "the device tree could not be updated";
    if (j804_aop_enable(dart) || j804_aop_enable(mbox) || j804_aop_enable(setup))
        return -1;
    if (stage >= 3) {
        int audio = fdt_subnode_offset(dt, aop, "audio");

        /* The power-domain leaves the audio node names; their driver only reads at probe. */
        for (int i = 0; i < 4; i++) {
            int leaf = j804_aop_ref(audio, "power-domains", i, 1, NULL);

            if (leaf < 0)
                break;
            if (j804_aop_enable(leaf))
                return -1;
        }
        if (j804_aop_enable(admac))
            return -1;
    }
    if (j804_aop_enable(aop))
        return -1;
    return 0;
}

static void dt_set_j804_aop(void)
{
    unsigned int stage = 0;

    if (fdt_node_check_compatible(dt, 0, "apple,j804"))
        return;
    int aop = fdt_node_offset_by_compatible(dt, -1, "apple,t8152-aop");
    if (aop < 0)
        return;
    if (dt_bootargs_have("apple_aop.t8152_stage=3"))
        stage = 3;
    else if (dt_bootargs_have("apple_aop.t8152_stage=2"))
        stage = 2;
    else if (dt_bootargs_have("apple_aop.t8152_stage=1"))
        stage = 1;

    if (!stage) {
        j804_aop_why = "not requested (apple_aop.t8152_stage=1, 2 or 3)";
    } else if (!dt_set_j804_aop_check(stage)) {
        j804_aop_why = "the device tree could not be updated";
        if (!dt_display_transaction(j804_aop_commit, 0)) {
            printf("FDT: J804 AOP stage %u: %u nodes enabled; the AOP is left halted for the "
                   "kernel to start\n",
                   stage, j804_aop_npaths);
            return;
        }
    }
    printf("FDT: J804 AOP not handed over: %s\n", j804_aop_why);
    /* A kernel must not start a coprocessor this loader did not check. */
    aop = fdt_node_offset_by_compatible(dt, -1, "apple,t8152-aop");
    const char *status = aop < 0 ? NULL : fdt_getprop(dt, aop, "status", NULL);
    if (aop >= 0 && (!status || strcmp(status, "disabled")) &&
        fdt_setprop_string(dt, aop, "status", "disabled"))
        printf("FDT: J804 AOP could not be disabled\n");
}

int kboot_t8152_gpu_session_check(void); /* kboot_gpu_t8152.c */

static int dt_prepare_t8152(void)
{
    /* After a Windows-carrier GPU session in this boot: no kernel until the M6 reboots. */
    if (kboot_t8152_gpu_session_check())
        return -1;
    if (dt_set_speaker_safety())
        return -1;
    kboot_audio_amp_config(dt, adt);
    kboot_audio_speaker_id(dt, adt);
    if (fdt_getprop(dt, 0, "aurora,minimal-boot", NULL)) {
        int aic = fdt_path_offset(dt, "/soc/interrupt-controller@301000000");
        if (aic < 0 || fdt_node_check_compatible(dt, aic, "apple,t8152-aic3") ||
            fdt_node_check_compatible(dt, aic, "apple,t8122-aic3"))
            bail("FDT: T8152 requires the t8122 AIC3 fallback\n");
        if (dt_set_serial_number() || dt_set_display_t8152() || dt_set_live_afk_t8152() ||
            dt_set_gpu(dt))
            return -1;
        /* Fail-soft: a refused handoff leaves the display nodes disabled. */
        if (dt_set_t8152_dcp_handoff())
            printf("FDT: T8152 DCP handoff not published\n");
        dt_set_dcpext_t8152();
        /* The camera's preloaded firmware: keep it and export its CRCs; never fatal. */
        dt_set_t8152_isp();
        /* The video encoder's preloaded firmware: reserve it and export its CRCs. */
        if (dt_set_ave())
            return -1;
        /* Fail-soft: a refused handoff leaves the display nodes disabled. */
        if (dt_set_j804_dcp_handoff())
            printf("FDT: J804 DCP handoff not published\n");
        /* The audio coprocessor: checked with reads and enabled by stage; never fatal. */
        dt_set_j804_aop();
    }
    if (dt_set_dcp_state_t8152())
        return -1;
    /*
     * This Mac's own values for what the kernel reads from the DT, ADT to FDT only, on every
     * T8152 boot path. Each one fails soft and is logged: a missing or odd ADT value leaves
     * the tree's property as it was. The amp values are copied at the top of this function, as
     * on every other chip. No node's status changes.
     */
    dt_set_pmp_t8152();
    dt_set_isp_adt_t8152();
    dt_set_gpu_perf_states_t8152(dt);
    if (dt_set_clpc_low_power())
        return -1;
    if (dt_set_cpus())
        return -1;
    if (dt_set_mac_addresses())
        return -1;
    /*
     * USB-C: the ATC PHYs', USB4 routers', PCIe-C and their DARTs' tunables and the routers'
     * DROMs, from this Mac's ADT, for the nodes the device tree links by alias (atcphyN,
     * usb4-N-*: ADT acioN/apciecN/atc-phyN). Fail-soft: a port without them stays off in Linux.
     */
    if (kboot_setup_atc(dt))
        printf("FDT: T8152 ATC tunables not set\n");
    if (dt_set_acio_tunables())
        printf("FDT: T8152 USB4 router tunables not set\n");
    if (dt_set_pcie_tunables())
        printf("FDT: T8152 PCIe-C tunables not set\n");
    /*
     * Only the USB4 routers' and PCIe-C DARTs: the other T8152 DARTs are locked or
     * firmware-owned, and their device tree describes them without a table.
     */
    static const char *const usb4_darts[] = {"dart-acio", "dart-apciec", NULL};
    dt_copy_dart_tunables(usb4_darts);
    if (dt_set_fb2_t8152())
        return -1;
    if (dart_reserve_legacy_tables(dt, cur_boot_args.phys_base, cur_boot_args.mem_size))
        bail("FDT: couldn't reserve inherited display translation tables\n");
    /*
     * The SEP carve-out and boot manifests, as on every other chip: a tree without a sep alias is
     * left as it is, and a refusal once the alias resolves stops the boot, because the SEP node
     * would otherwise stay enabled without its no-map sep-firmware reservation.
     */
    if (dt_set_sep())
        return -1;
#ifdef ESP_STAGE2
    if (dt_set_ane_firmware())
        return -1;
#endif
    /*
     * SIO preloaded firmware segments and high-window parameter tables, before dt_set_memory() so
     * top_of_memory_alloc() carves the table pages out of /memory. Fail-soft: a tree without an
     * sio alias, or an ADT without SIO firmware segments, leaves the node disabled.
     */
    if (dt_setup_sio())
        return -1;
    /*
     * After dt_set_memory() so MTE tag storage has been carved out and /memory carries the
     * resulting RAM bounds. No-map log nodes do not alter /memory.
     */
    if (dt_set_memory())
        return -1;
    dt_reserve_rtbuddyseg_logs();
    if (fdt_pack(dt))
        bail("FDT: fdt_pack() failed\n");

    dt_ready = true;
    printf("FDT prepared at %p\n", dt);
    return 0;
}

/*
 * On a confined machine a secondary executes only inside the armed window, and
 * spin-table releases it into the kernel's own text. The kernel has to be there:
 * move it from the heap, above the window. Where kboot_prepare_dt() keeps the heap
 * reserved for firmware buffers, the copy left there stays reserved with it.
 */
static int kboot_move_to_exec_window(void **kernel)
{
    struct kernel_header *hdr = *kernel;
    u64 base, size;

    if (!ctxr_exec_window(&base, &size))
        return 0;

    if (hdr->magic != KERNEL_HEADER_MAGIC)
        bail("kboot: the image at %p is not an arm64 kernel: can't place it in the window\n", hdr);

    u64 image_size = hdr->image_size, text_offset = hdr->text_offset;
    if (!image_size || image_size > size || text_offset > size - image_size)
        bail("kboot: kernel (offset 0x%lx size 0x%lx) does not fit the CTXR exec window\n",
             text_offset, image_size);

    /* These stay where they are, and the kernel and its pool take the whole window. */
    if (initrd_start && initrd_size && in_exec_window((u64)initrd_start, initrd_size))
        bail("kboot: the initrd at %p overlaps the CTXR exec window\n", initrd_start);
    if (in_exec_window((u64)dt, dt_bufsize))
        bail("kboot: the device tree at %p overlaps the CTXR exec window\n", dt);

    void *dest = (void *)(base + text_offset);
    memmove(dest, hdr, image_size);
    dc_cvac_range(dest, image_size);
    sysop("dsb sy");
    ic_ivau_range(dest, image_size);
    sysop("dsb sy");
    sysop("isb");
    *kernel = dest;
    return 0;
}

/*
 * LEGACY-ASAHI(2027-02-28): released kernels and U-Boot read the "asahi," names. Fail-soft:
 * without room the "aurora," names still go to the kernel.
 */
static void dt_add_legacy_aliases(void)
{
    if (fdt_open_into(dt, dt, dt_bufsize)) {
        printf("FDT: legacy aliases skipped: could not reopen the tree\n");
        return;
    }
    int n = aurora_legacy_chosen_aliases(dt);
    if (n < 0)
        printf("FDT: legacy aliases incomplete: device tree full\n");
    else
        printf("FDT: %d legacy aliases\n", n);
    if (fdt_pack(dt))
        printf("FDT: fdt_pack() after the legacy aliases failed\n");
}

/* T8152 has no clock, USB, PCIe or DAPF setup here: j873g_run_proxy() did
 * what the device tree expects, and Linux owns the rest. */
static int kboot_boot_t8152(void *kernel)
{
    if (!dt_ready)
        bail("kboot: no successfully prepared device tree\n");
    if (smp_has_pending_calls()) {
        next_stage.entry = NULL;
        bail("kboot: refusing handoff while secondary callbacks are pending\n");
    }
    dt_add_legacy_aliases();
    printf("Setting SMP mode to WFE...\n");
    smp_set_wfe_mode(true);
    if (fdt_getprop(dt, 0, "aurora,minimal-boot", NULL) && smp_park_for_kernel()) {
        next_stage.entry = NULL;
        dt_ready = false;
        bail("kboot: secondary kernel park failed\n");
    }
    if (kboot_move_to_exec_window(&kernel))
        return -1;
    j873_usb_prep_host0();
    printf("Preparing to boot kernel at %p with fdt at %p\n", kernel, dt);
    next_stage.entry = kernel;
    next_stage.args[0] = (u64)dt;
    next_stage.args[1] = 0;
    next_stage.args[2] = 0;
    next_stage.args[3] = 0;
    next_stage.args[4] = 0;
    next_stage.restore_logo = false;
    return 0;
}

/* The ANS NVMe node: an apple,sart phandle and an "...-nvme-ans2" compatible. */
static int dt_ans_nvme_node(void)
{
    for (int node = fdt_next_node(dt, -1, NULL); node >= 0; node = fdt_next_node(dt, node, NULL)) {
        int len;
        const char *c = fdt_getprop(dt, node, "compatible", &len);

        if (!c || !fdt_getprop(dt, node, "apple,sart", NULL))
            continue;
        for (const char *s = c; s < c + len; s += strlen(s) + 1)
            if (strlen(s) >= 9 && !strcmp(s + strlen(s) - 9, "nvme-ans2"))
                return node;
    }
    return -1;
}

int kboot_prepare_dt(void *fdt)
{
    dt_ready = false; /* until this preparation succeeds */
    if (smp_has_pending_calls()) {
        next_stage.entry = NULL;
        bail("FDT: refusing preparation while secondary callbacks are pending\n");
    }
    if (dt) {
        free(dt);
        dt = NULL;
    }

    dt_retained_live_dcp = false;
    retained_rsv_count = 0;

    if (!ctxr_exec_os_may_start())
        return -1;

    /* Finalize display ownership before measuring the heap that the DCP can still use. */
    if (display_prepare_live_handoff() < 0)
        bail("FDT: display handoff failed\n");

    bool local_dcp = display_handed_on_live();
    u64 display_heap_end = heapblock_high_water();
    /* The range kept for a live DCP's buffers, see dt_publish_live_rtkit() */
    u64 live_rtkit_lo = 0, live_rtkit_hi = 0;

    /* Before the tree and anything kboot reserves are allocated */
    kboot_decide_hibernate_layout(fdt);

    /* Need to init ISP early to carve out heap when the kernel tree asks for one */
    isp_reset();
    if (chip_id != T8152 && isp_fdt_needs_init(fdt))
        isp_init();

    dt_bufsize = fdt_totalsize(fdt);
    assert(dt_bufsize);

    /*
     * Room for what kboot adds to the tree. One margin on every Mac, sized for the largest
     * addition kboot makes on any SoC today: 96K of general edits, about 6K of SMBIOS description
     * U-Boot builds its tables from, and up to 160K of handoff data (a T8122's PMP values, GPU and
     * PMP facts and display clock description; a T6030's PMP values and display ADT facts, at
     * most 46K; a T6031's or T6040's PMP values and firmware handoffs; a T6032's firmware UUID
     * list).
     */
    dt_bufsize += DT_EDIT_MARGIN;
    dt = memalign(DT_ALIGN, dt_bufsize);

    if (fdt_open_into(fdt, dt, dt_bufsize) < 0)
        bail("FDT: fdt_open_into() failed\n");

    /*
     * First in the map: U-Boot drops a reservation that overlaps one it has already recorded, and
     * what kboot reserves after this inside the layout's range then goes instead.
     */
    if (dt_reserve_hibernate_layout())
        return -1;

    if (fdt_add_mem_rsv(dt, (u64)dt, dt_bufsize))
        bail("FDT: couldn't add reservation for the devtree\n");

    u64 image_start = (u64)_base, image_end = (u64)_end;
    u64 inherited_dcp_heap;
    bool inherited_dcp = display_inherited_live_heap(&inherited_dcp_heap);
    if (inherited_dcp) {
        u64 top = cur_boot_args.top_of_kernel_data;
        if (inherited_dcp_heap < cur_boot_args.phys_base || inherited_dcp_heap >= top)
            bail("FDT: invalid inherited display heap\n");
        image_start = min(image_start, ALIGN_DOWN(inherited_dcp_heap, SZ_16K));
        if (image_start < cur_boot_args.phys_base)
            bail("FDT: inherited display heap overlaps the start of RAM\n");
    }
    if (inherited_dcp || display_dart_tables_inherited()) {
        /* chainload_image carries the previous stage's live heap in this
         * high-water mark. Tables that stage published into a locked display
         * DART's inherited roots have no local record here, so keep the
         * inherited prefix as well as our own image. This excludes
         * allocations made by the current stage. A mark below our own base
         * covers nothing of this image, which then keeps only itself. */
        u64 inherited = cur_boot_args.top_of_kernel_data;
        if (!cur_boot_args.mem_size ||
            cur_boot_args.phys_base > UINT64_MAX - cur_boot_args.mem_size)
            bail("FDT: invalid inherited RAM extent\n");
        u64 ram_end = cur_boot_args.phys_base + cur_boot_args.mem_size;
        if ((u64)_base < cur_boot_args.phys_base || image_end > ram_end || inherited > ram_end)
            bail("FDT: invalid inherited memory extent\n");
        if (inherited >= (u64)_base)
            image_end = max(image_end, inherited);
    }
    /*
     * A post-M4 ANS keeps the firmware buffers an aura stage gave it in that stage's heap, running
     * or powered off: they must stay out of Linux's allocator (J616C: ANS syslog lines in
     * page-cache pages at the SART-allowed heap addresses).
     */
    /* A DCP handed on running keeps its RTKit buffers in this stage's heap too. */
    if (nvme_post_m4() || local_dcp) {
        u64 ram_end, inherited = cur_boot_args.top_of_kernel_data;
        u64 high_water = nvme_post_m4() ? heapblock_high_water() : display_heap_end;

        if (!cur_boot_args.mem_size ||
            cur_boot_args.phys_base > UINT64_MAX - cur_boot_args.mem_size)
            bail("FDT: invalid inherited RAM extent\n");
        ram_end = cur_boot_args.phys_base + cur_boot_args.mem_size;
        if ((u64)_base < cur_boot_args.phys_base || image_end < (u64)_base || image_end > ram_end ||
            inherited > ram_end || high_water > ram_end)
            bail("FDT: invalid retained memory extent\n");

        u64 heap_top = max(inherited, high_water);
        if (heap_top > (u64)_end) {
            if (heap_top > UINT64_MAX - (SZ_16K - 1))
                bail("FDT: retained heap extent overflows\n");
            u64 heap_start = ALIGN_DOWN(image_end, SZ_16K);
            u64 heap_end = ALIGN_UP(heap_top, SZ_16K);
            int heap_rsv = fdt_num_mem_rsv(dt);
            if (heap_end > ram_end || dt_reserve_retained_span(heap_start, heap_end))
                bail("FDT: couldn't reserve retained heap\n");
            if (heap_rsv >= 0)
                dt_record_retained_rsv(heap_rsv);
            image_end = heap_start;
            live_rtkit_hi = heap_end;
            printf("FDT: retained heap [0x%lx, 0x%lx)\n", heap_start, heap_end);
        }
    }
    /* The loader-allocated buffers of a DCP handed on running must lie in what is kept. */
    live_rtkit_lo = image_start;
    live_rtkit_hi = max(live_rtkit_hi, image_end);
    int img_rsv = fdt_num_mem_rsv(dt);
    if (dt_reserve_retained_span(image_start, image_end))
        bail("FDT: couldn't add reservation for aura and inherited high-water\n");
    if (img_rsv >= 0)
        dt_record_retained_rsv(img_rsv);

    /*
     * T8152: keep everything below this image as well (the earlier stage and
     * what iBoot placed there), as the host loader did. With that range free,
     * Linux took write permission faults there from secondary cores; the boot
     * CPU's CTRR registers do not describe it.
     */
    if (chip_id == T8152 && (u64)_base > cur_boot_args.phys_base) {
        if (fdt_add_mem_rsv(dt, cur_boot_args.phys_base, (u64)_base - cur_boot_args.phys_base))
            bail("FDT: couldn't reserve the memory below this stage\n");
        printf("FDT: reserved [0x%lx, 0x%lx) below this stage\n", cur_boot_args.phys_base,
               (u64)_base);
    }

    /*
     * A post-M4 ANS keeps every buffer an earlier stage gave it (on a normal boot Stage 1 read
     * the ESP, so the buffers are in Stage 1's heap, not this one's), running or powered off.
     * Reserve each SART-allowed range inside RAM. If ANS will be off when the payload starts,
     * the SART has lost the entries, and its next start writes them back from the nvme node's
     * apple,sart-entries: per entry, (index << 8 | flags), address and size, 64 bits each.
     */
    struct sart_entry sart[16];
    bool ans_off;
    int sart_cnt = nvme_sart_entries(sart, ARRAY_SIZE(sart), &ans_off);
    fdt64_t sart_cells[3 * ARRAY_SIZE(sart)];
    for (int i = 0; i < sart_cnt; i++) {
        u64 ram_start = cur_boot_args.phys_base;
        u64 ram_end = ram_start + cur_boot_args.mem_size;

        sart_cells[3 * i] = cpu_to_fdt64((u64)sart[i].index << 8 | sart[i].flags);
        sart_cells[3 * i + 1] = cpu_to_fdt64(sart[i].paddr);
        sart_cells[3 * i + 2] = cpu_to_fdt64(sart[i].size);
        if (sart[i].paddr < ram_start || sart[i].paddr >= ram_end)
            continue;
        u64 start = ALIGN_DOWN(sart[i].paddr, SZ_16K);
        u64 end = ALIGN_UP(min(sart[i].paddr + sart[i].size, ram_end), SZ_16K);
        if (fdt_add_mem_rsv(dt, start, end - start))
            bail("FDT: couldn't reserve ANS buffer\n");
        printf("FDT: ANS buffer [0x%lx, 0x%lx) reserved\n", start, end);
    }
    if (sart_cnt && ans_off) {
        int node = dt_ans_nvme_node();
        if (node < 0 ||
            fdt_setprop(dt, node, "apple,sart-entries", sart_cells, sart_cnt * 3 * sizeof(fdt64_t)))
            bail("FDT: couldn't pass the ANS SART entries on\n");
        printf("FDT: ANS will be off; %d SART entries passed on\n", sart_cnt);
    }

    // aura moved itself (start.S). On M3 it moved above the chainloaded image,
    // and cores with a locked RVBAR still reset into the forwarding vector at
    // the old base. On T8140 it moved down to the run base stage 1 gave it;
    // the old base is the staged copy, already inside the extent above.
    if (relocated_from && fdt_add_mem_rsv(dt, relocated_from, SZ_16K))
        bail("FDT: couldn't add reservation for aura's old reset vector\n");

    /*
     * The OS owns its window in CTXR_D. Keep the rest of the windows out of its
     * allocator, because EL0 cannot execute in them on a confined core.
     */
    if (ctxr_exec_confined()) {
        u64 start, end;

        if (!ctxr_range(CTXR_RANGE_D, &start, &end))
            bail("FDT: couldn't reserve CTXR_D\n");
        start = ALIGN_DOWN(start, SZ_16K);
        end = ALIGN_UP(end, SZ_16K);
        if (dt_reserve_outside_exec_window(start, end - start))
            bail("FDT: couldn't reserve CTXR_D\n");
        printf("FDT: reserved CTXR_D [0x%lx, 0x%lx) less the OS window\n", start, end);
        if (dt_reserve_ctxr_low_windows())
            bail("FDT: couldn't reserve CTXR windows A to C\n");
    }

    if (dt_reserve_secondary_ro())
        return -1;

    /* The T8142 secondaries' stacks and spin table, in use until the OS takes them (smp.c) */
    u64 smp_base, smp_size;
    if (smp_secondary_block(&smp_base, &smp_size)) {
        if (fdt_add_mem_rsv(dt, smp_base, smp_size))
            bail("FDT: couldn't reserve the secondary CPU block\n");
        printf("FDT: reserved secondary CPU block [0x%lx, 0x%lx)\n", smp_base, smp_base + smp_size);
    }

    if (chip_id == T8132) {
        if (dt_reserve_bootloader_handoff())
            return -1;
        u64 start = min(ALIGN_UP((u64)adt + cur_boot_args.devtree_size, SZ_16K), (u64)_base);
        u64 end = cur_boot_args.top_of_kernel_data;
        if (end > start && dt_reserve_outside_exec_window(start, end - start))
            bail("FDT: couldn't reserve the T8132 chainload high-water interval\n");
    }

    /* setup console log buffer early to capture as much log as possible */
    dt_setup_mtd_phram();

    if (dt_set_m3_defaults())
        return -1;
    if (dt_set_chosen())
        return -1;
#if !defined(CHAINLOADING) || defined(ESP_STAGE2)
    /*
     * smp.c rewrote the locked reset vector below this image to reach it. A core that resets
     * later (power-down, sleep) runs that relay again, so the OS must not take its page. After
     * dt_set_chosen(): with the secondaries left off, its S2R mailbox is what installs the relay.
     */
    u64 rvbar_relay = smp_rvbar_relay();
    if (rvbar_relay && fdt_add_mem_rsv(dt, ALIGN_DOWN(rvbar_relay, SZ_16K), SZ_16K))
        bail("FDT: couldn't add reservation for the reset vector relay\n");
#endif
    dt_set_trial_watchdog();
    dt_set_wdt_reconfig();
    if (dt_check_trial_esp())
        return -1;
    secboot_export_fdt(dt);
    if (chip_id == T8152)
        return dt_prepare_t8152();
    if (dt_set_speaker_safety())
        return -1;
    kboot_audio_amp_config(dt, adt);
    kboot_audio_speaker_id(dt, adt);
    if (dt_set_uboot_config())
        return -1;
    if (dt_set_serial_number())
        return -1;
    if (dt_set_cpus())
        return -1;
    if (dt_set_smbios())
        return -1;
    if (dt_set_mac_addresses())
        return -1;
    if (dt_set_wifi())
        return -1;
    if (dt_set_bluetooth())
        return -1;
    if (dt_set_uboot())
        return -1;
    if (kboot_setup_atc(dt))
        return -1;
    if (dt_set_acio_tunables())
        return -1;
    dt_set_admac_control_tunables();
    if (dt_set_pcie_tunables())
        return -1;
    if (dt_set_ave())
        return -1;
    if (dt_set_ane_firmware())
        return -1;
    if (dt_set_display())
        return -1;
    if (chip_id == T6040 && board_id == 4 && adt_is_compatible(adt, 0, "J614sAP") &&
        !fdt_node_check_compatible(dt, 0, "apple,j614s") && !kboot_j614s_hdmi_ready()) {
        /* Without ATC3 tuning neither HDMI processor (dcpext0 or J614s's dcpext2) is usable. */
        static const char *const hdmi_dcps[] = {"/dcp@3a2e00000", "/dcp@606e00000"};
        for (size_t i = 0; i < ARRAY_SIZE(hdmi_dcps); i++) {
            int node = fdt_path_offset(dt, hdmi_dcps[i]);
            int ret = node < 0 ? -FDT_ERR_NOTFOUND : fdt_delprop(dt, node, "memory-region");
            if (ret && ret != -FDT_ERR_NOTFOUND)
                return -1;
        }
    }
    /* After dt_set_display(): see dt_publish_live_rtkit() */
    if ((local_dcp || inherited_dcp) && dt_publish_live_rtkit(live_rtkit_lo, live_rtkit_hi))
        bail("FDT: couldn't describe the live DCP RTKit session\n");
    /*
     * The first core of a cluster has a power-gate slot here, and iBoot leaves the boot core's
     * clear, so that core and its cluster never power off. macOS sets it at every boot. T6040
     * has the same slots at the same address.
     */
    if (chip_id == T6040 || chip_id == T6041)
        set32(0x50282c040, BIT(31));

    /*
     * A config line lost before the defaults run also covers the T6034: dt_set_m3_defaults()
     * dropped its graphics lines, so dt_set_gpu_t6034() finds no opt-in and disables the GPU
     * node before any measurement.
     */
    if (dt_set_gpu(dt))
        return -1;
    if (dt_set_multitouch())
        return -1;
    if (dt_set_sep())
        return -1;
    if (dt_set_pmp())
        return -1;
    if (dt_set_pmp_device_dvfs())
        return -1;
    if (dt_set_nvram())
        return -1;
    if (dt_set_ipd())
        return -1;
    if (dt_disable_missing_devs("usb-drd", "usb@", 8, 0))
        return -1;
    if (dt_disable_missing_devs("acio", "cio@", 8, adt_acio_rc_regnum()))
        return -1;
    if (dt_disable_missing_devs("i2c", "i2c@", 16, 0)) /* T6050 has nine */
        return -1;
    if (dt_disable_missing_j700_touch_id())
        return -1;
    if (dt_setup_sio())
        return -1;
    if (dt_set_aop_firmware())
        return -1;
    if (dt_set_mtp_dma_window())
        return -1;
    /*
     * Before dt_set_isp(): on a Mac with no ISP in its ADT that disables the ISP but not its
     * DARTs, and this rule leaves an ISP that is already disabled as it is.
     */
    if (dt_disable_t8132_absent_isp(dt))
        printf("FDT: T8132 absent-ISP rule failed; the ISP nodes stay as the tree has them\n");
    if (dt_set_isp())
        return -1;
    dt_set_j713_isp();
    if (dt_set_pmgr())
        return -1;
    if (dt_set_clpc_low_power())
        return -1;
    if (chip_id == T8132 && (dt_set_ans_nvme(false) || dt_set_t8132_lifecycle()))
        return -1;
    if (dt_set_t8142_sleep_apcie())
        return -1;
    if (dt_set_t6040_sleep_apcie())
        return -1;
    if (dt_set_t6040_sleep_display())
        return -1;
    if (dt_set_t6040_sleep_dcpext())
        return -1;
    dt_set_t6050_sleep();
#ifdef ESP_STAGE2
    dt_set_t6050_mcc();
#endif
#ifndef RELEASE
    if (dt_transfer_virtios())
        return 1;
#endif

    /*
     * Append generic "apple,*" not carried in the upstream Linux DT for t602x
     * devices.
     * DO NOT remove before 2027-07-01
     */
    if (fdt_node_check_compatible(dt, 0, "apple,t6020") == 0 ||
        fdt_node_check_compatible(dt, 0, "apple,t6021") == 0 ||
        fdt_node_check_compatible(dt, 0, "apple,t6022") == 0)
        dt_fixup_t6020_compat(dt);

    /*
     * Emit reservations for any heap L2 tables kept in locked DARTs after all
     * dt_set_*() handoffs have released or retained their display DARTs.
     */
    if (dart_reserve_legacy_tables(dt, cur_boot_args.phys_base, cur_boot_args.mem_size))
        bail("FDT: couldn't reserve inherited display translation tables\n");

    /*
     * Set the /memory node late since we might be allocating from the top of memory
     * in one of the above devicetree prep functions, and we want an up-to-date value
     * for the usable memory span to make it into the devicetree.
     */
    if (dt_set_memory())
        return -1;
    /*
     * After the display, sleep, firmware and MTE reservations above, so that it checks logs
     * against the resulting RAM bounds and never trips kboot_mte_reserve(). No-map log nodes do
     * not alter /memory. The J614s SEP split below only cuts sep-firmware around the no-map nodes
     * inside it; a log inside sep-firmware is held by it and one that only partly lies in it is
     * refused, so no node named here is cut. The J614s ISP finish in kboot_boot() reserves
     * nothing.
     */
    dt_reserve_rtbuddyseg_logs();
    if (dt_set_smbios_firmware())
        return -1;

    /* Last, so that its 15K never takes room the steps above need. */
    if (dt_set_pmp_t6030())
        return -1;

    /* Optional export goes last so it cannot consume space needed by fixups. */
    if (chip_id == T8122)
        dt_gpu_t8122_diagnostics(dt);

    /* After the GPU export, so that one stays as before. */
    if (chip_id == T8122) {
        dt_set_pmp_t8122();
        dt_pmp_t8122_facts(dt);
    }

    /* Read-only ADT export, last, in its own buffer room. */
    if (chip_id == T6030)
        dt_display_facts_t6030(dt);

    /* T6031 (J514C/J516C): this Mac's PMP values and firmware image UUIDs, in their own room.
     * T6032 (J575D): the UUID list only (its 27.0.1 ADT has no PMP and no disp0 clock facts).
     */
    if (chip_id == T6031) {
        dt_set_pmp_t6031();
        dt_t6031_fw_uuids(dt);
        dt_t6031_facts(dt);
    } else if (chip_id == T6034) {
        dt_set_pmp_t6034();
        dt_t6031_fw_uuids(dt);
        dt_t6031_facts(dt);
    } else if (chip_id == T6032) {
        dt_t6031_fw_uuids(dt);
    }

    if (dt_split_sep_reservations())
        bail("FDT: could not split the warm SEP reservation\n");

    /* J813: train the N1 Wi-Fi/Bluetooth link, or disable its ECAM host. */
    if (j813_n1_prepare(dt))
        bail("FDT: J813 N1 preparation failed\n");

    /* Fail-soft: one malformed or unmatched ADT table must not stop boot. */
    dt_copy_dart_tunables(NULL);

    /* T8140 PCIe status is known only after pcie_init() in kboot_boot(). */
    if (chip_id != T8140 && fdt_pack(dt))
        bail("FDT: fdt_pack() failed\n");

    if (chip_id != T8140) {
        u32 dt_remain = dt_bufsize - fdt_totalsize(dt);
        if (dt_remain < SZ_16K)
            printf("FDT: free dt buffer space low, %u bytes left\n", dt_remain);
    }

    if (hib_heap_end && heapblock_high_water() > hib_heap_end - HIB_HEAP_MARGIN &&
        kboot_withdraw_hibernate_layout("the heap came within 8 MiB of the fixed end"))
        return -1;

    dt_retained_live_dcp = local_dcp || inherited_dcp;
    dt_ready = true;
    printf("FDT prepared at %p\n", dt);

    return 0;
}

static int dt_disable_j713_pcie(void)
{
    /* prepare_dt packed the tree. Restore its already reserved spare capacity
     * before adding status, then pack again for downstream source-size bounds. */
    if (fdt_open_into(dt, dt, dt_bufsize) || pcie_disable_j713_fdt(dt) || fdt_pack(dt))
        return -1;
    return 0;
}

/* J614s ISP handoff. Run only after the DAPF result is known. */
static int dt_finish_j614s_isp(bool ready)
{
    const fdt32_t *refs;
    u32 darts[3];
    int bytes, isp;

    if (!ready || firmware_os_components() != V26_6_2)
        return -1;
    isp = fdt_node_offset_by_compatible(dt, -1, "apple,t6041-isp");
    if (isp < 0)
        return -1;
    refs = fdt_getprop(dt, isp, "iommus", &bytes);
    if (!refs || bytes != 6 * (int)sizeof(*refs))
        return -1;
    for (int i = 0; i < 3; i++)
        darts[i] = fdt32_ld(refs + i * 2);

    if (dt_fill_isp_placeholders(isp, false))
        return -1;

    isp = fdt_node_offset_by_compatible(dt, -1, "apple,t6041-isp");
    if (isp < 0 || firmware_set_fdt(dt, isp, "apple,firmware-version", &os_firmware) < 0)
        return -1;
    isp = fdt_node_offset_by_compatible(dt, -1, "apple,t6041-isp");
    if (isp < 0 || fdt_setprop_string(dt, isp, "status", "okay"))
        return -1;
    for (int i = 0; i < 3; i++) {
        int dart = fdt_node_offset_by_phandle(dt, darts[i]);
        if (dart < 0 || fdt_setprop_string(dt, dart, "status", "okay"))
            return -1;
    }
    return 0;
}

/* J614s AOP handoff. Run only after the DAPF result is known. */
static int dt_finish_j614s_aop(void *tree, bool ready)
{
    fdt32_t keep[2];
    u32 remove[8], handles[8];
    int len, count, code = 0, log = 0, nkeep = 0, nremove = 0;
    int aop = fdt_node_offset_by_compatible(tree, -1, "apple,t6041-aop");
    const fdt32_t *refs;

    if (!ready || aop < 0)
        return -1;
    refs = fdt_getprop(tree, aop, "memory-region", &len);
    if (!refs || len <= 0 || len > (int)sizeof(handles) || len % 4)
        return -1;
    count = len / 4;
    for (int i = 0; i < count; i++)
        handles[i] = fdt32_ld(refs + i);
    for (int i = 0; i < count; i++) {
        int node = fdt_node_offset_by_phandle(tree, handles[i]), bytes;
        const fdt64_t *reg;
        const fdt32_t *maps;
        u64 phys, size, iova, span;
        if (node < 0)
            return -1;
        reg = fdt_getprop(tree, node, "reg", &bytes);
        if (!reg || bytes != 16 || !fdt_getprop(tree, node, "no-map", NULL))
            return -1;
        phys = fdt64_ld(reg);
        size = fdt64_ld(reg + 1);
        maps = fdt_getprop(tree, node, "iommu-addresses", &bytes);
        if (!maps || bytes != 20 || fdt32_ld(maps) != fdt_get_phandle(tree, aop))
            return -1;
        iova = (u64)fdt32_ld(maps + 1) << 32 | fdt32_ld(maps + 2);
        span = (u64)fdt32_ld(maps + 3) << 32 | fdt32_ld(maps + 4);
        if (!size || size != span || (phys & 0x3fff) || (size & 0x3fff) || (iova & 0x3fff) ||
            phys > UINT64_MAX - size || iova > UINT64_MAX - size)
            return -1;
        if (iova != 0x10000000000ULL && iova != phys) {
            remove[nremove++] = handles[i];
            continue;
        }
        if (nkeep == 2)
            return -1;
        code += iova == 0x10000000000ULL;
        log += iova == phys;
        keep[nkeep++] = cpu_to_fdt32(handles[i]);
    }
    if (code != 1 || log != 1 || nkeep != 2)
        return -1;
    for (int i = 0; i < nremove; i++) {
        int node = fdt_node_offset_by_phandle(tree, remove[i]);
        if (node < 0 || fdt_delprop(tree, node, "iommu-addresses"))
            return -1;
    }
    aop = fdt_node_offset_by_compatible(tree, -1, "apple,t6041-aop");
    if (aop < 0 || fdt_setprop(tree, aop, "memory-region", keep, sizeof(keep)))
        return -1;
    aop = fdt_node_offset_by_compatible(tree, -1, "apple,t6041-aop");
    refs = fdt_getprop(tree, aop, "iommus", &len);
    if (!refs || len < 8)
        return -1;
    int dart = fdt_node_offset_by_phandle(tree, fdt32_ld(refs));
    if (dart < 0 || fdt_setprop_string(tree, dart, "status", "okay"))
        return -1;
    return 0;
}

int kboot_boot(void *kernel)
{
    if (!ctxr_exec_os_may_start()) {
        next_stage.entry = NULL;
        return -1;
    }
    if (chip_id == T8152)
        return kboot_boot_t8152(kernel);

    /*
     * Only a tree kboot_prepare_dt() finished: one it gave up on part way (a refused display
     * handoff, say) is incomplete, and booting it would undo the refusal.
     */
    if (!dt_ready) {
        next_stage.entry = NULL;
        bail("kboot: no successfully prepared device tree: prepare it again\n");
    }
    if (smp_has_pending_calls()) {
        next_stage.entry = NULL;
        bail("kboot: refusing handoff while secondary callbacks are pending\n");
    }
    /* The proxy can configure a display between preparing and booting the tree. */
    if (display_prepare_live_handoff() < 0 ||
        (display_needs_live_receiver() && !dt_retained_live_dcp)) {
        next_stage.entry = NULL;
        bail("kboot: display handoff changed; prepare the device tree again\n");
    }

    int ret = mcc_enable_cache();
    if (ret && chip_id == T8140) {
        printf("kboot: refusing T8140 handoff after MCC cache failure\n");
        return -1;
    }
    tunables_apply_static();
    clk_init();

    if (chip_id == T8140)
        printf("kboot: normal USB init skipped on T8140\n");
    else
        usb_init();
    int described = chip_id == T8132 ? pcie_prepare_fdt(dt) : 0;
    bool radio = chip_id == T8132 && pcie_radio_board_fdt(dt);
    if (described < 0) {
        if (!radio || dt_disable_j713_pcie())
            return -1;
        /* Do not train an optional port whose rail could not be prepared. */
        ret = 0;
    } else {
        ret = pcie_init();
        if (chip_id == T8132 && ((ret && described) || pcie_handoff_fdt(dt) < 0)) {
            if (!radio || dt_disable_j713_pcie())
                return -1;
        }
    }
    if (chip_id == T6050 && ret < 0) {
        /* A stop in shared state or a storage change: storage may have moved under nvme-apple */
        printf("kboot: refusing T6050 handoff after the apcie0 bring-up stopped\n");
        return -1;
    }
    /* prepare_dt packed the tree: reopen it into its spare capacity for the status edits */
    if (chip_id == T6050 &&
        (fdt_open_into(dt, dt, dt_bufsize) || pcie_t6050_handoff_fdt(dt) || fdt_pack(dt))) {
        printf("kboot: refusing T6050 handoff: could not mark the down PCIe ports\n");
        return -1;
    }
    /* Linux's deep sleep needs them to bring ANS's APCIe block back. */
    int apcie_tables = ret ? 0 : pcie_apcie_tables_fdt(dt, dt_bufsize);
    if (apcie_tables < 0)
        printf("kboot: APCIe tables not published; deep sleep stays refused\n");
    pcie_set_os_restores_apcie(apcie_tables > 0);
    pcie_set_os_restores_hosts(dt);
    if (chip_id == T8140) {
        if (ret < 0) {
            printf("kboot: refusing T8140 handoff after partial PCIe setup\n");
            return -1;
        }
        if (ret > 0) {
            printf("kboot: T8140 APCIe unavailable; disabling PCIe consumers\n");
            if (dt_disable_t8140_pcie())
                return -1;
        } else {
            printf("kboot: T8140 APCIe initialized; retaining PCIe consumers\n");
        }
        if (fdt_pack(dt))
            bail("FDT: fdt_pack() failed\n");
        u32 dt_remain = dt_bufsize - fdt_totalsize(dt);
        if (dt_remain < SZ_16K)
            printf("FDT: free dt buffer space low, %u bytes left\n", dt_remain);
    }
    ret = (chip_id == T8142 || chip_id == T6041 || chip_id == T8132) ? dapf_init_fdt(dt)
                                                                     : dapf_init_all_but_encoders();
    int ave_off = dt_set_ave_dapf();
    if (ave_off < 0) {
        printf("kboot: refusing handoff: a video encoder whose DART filter failed could not be "
               "disabled\n");
        return -1;
    }
    if (ave_off > 0)
        printf("kboot: %d video encoder(s) left off: DART filter failed\n", ave_off);
    if (ret < 0 && chip_id == T8140) {
        printf("kboot: refusing T8140 handoff after DAPF failure\n");
        pcie_shutdown();
        return -1;
    }

    if (chip_id == T6040 && board_id == 4 && adt_is_compatible(adt, 0, "J614sAP") &&
        !fdt_node_check_compatible(dt, 0, "apple,j614s")) {
        if (fdt_open_into(dt, dt, dt_bufsize))
            return -1;
        void *aop_tree = malloc(dt_bufsize);
        if (!aop_tree)
            return -1;
        int aop_ret = fdt_open_into(dt, aop_tree, dt_bufsize);
        if (!aop_ret)
            aop_ret = dt_finish_j614s_aop(aop_tree, dapf_j614s_aop_ready());
        if (!aop_ret) {
            memcpy(dt, aop_tree, dt_bufsize);
        } else {
            int aop = fdt_node_offset_by_compatible(dt, -1, "apple,t6041-aop");
            if (aop >= 0 && fdt_setprop_string(dt, aop, "status", "disabled")) {
                free(aop_tree);
                return -1;
            }
            printf("FDT: J614s AOP handoff failed, keeping AOP disabled\n");
        }
        int isp_ret = fdt_open_into(dt, aop_tree, dt_bufsize);
        if (!isp_ret) {
            void *original = dt;
            dt = aop_tree;
            isp_ret = dt_finish_j614s_isp(dapf_j614s_isp_ready());
            dt = original;
        }
        if (!isp_ret) {
            memcpy(dt, aop_tree, dt_bufsize);
        } else {
            int isp = fdt_node_offset_by_compatible(dt, -1, "apple,t6041-isp");
            if (isp >= 0 && fdt_setprop_string(dt, isp, "status", "disabled")) {
                free(aop_tree);
                return -1;
            }
            printf("FDT: J614s ISP handoff failed, keeping ISP disabled\n");
        }
        free(aop_tree);
        if (fdt_pack(dt))
            return -1;
    }
    dt_add_legacy_aliases();
    printf("Setting SMP mode to WFE...\n");
    smp_set_wfe_mode(true);
    if (chip_id == T8140 && dt_t8140_recheck_display())
        return -1;
    if (kboot_move_to_exec_window(&kernel))
        return -1;
    printf("Preparing to boot kernel at %p with fdt at %p\n", kernel, dt);

    if (smp_has_pending_calls()) {
        next_stage.entry = NULL;
        bail("kboot: secondary callback became pending before kernel entry\n");
    }
    void *handoff_dt = kboot_hibernate_handoff_dt();
    if (!handoff_dt) {
        next_stage.entry = NULL;
        return -1;
    }
    next_stage.entry = kernel;
    next_stage.args[0] = (u64)handoff_dt;
    next_stage.args[1] = 0;
    next_stage.args[2] = 0;
    next_stage.args[3] = 0;
    next_stage.args[4] = 0;
    next_stage.restore_logo = false;

    return 0;
}

/*
 * Reserve, no-map, memory a DWC3 that could not be stopped may still write
 * (usb_dwc3_shutdown()): its buffers and its DART's tables, rounded out to
 * pages. The handoff tree is final by then: reopen it into its buffer, add
 * the nodes and pack it again.
 */
static int dt_reserve_retained_dma(void *fdt, int bufsize, const struct usb_dwc3_dma_range *ranges,
                                   size_t count)
{
    if (fdt_open_into(fdt, fdt, bufsize))
        return -1;

    int resv = fdt_path_offset(fdt, "/reserved-memory");
    if (resv < 0) {
        resv = fdt_add_subnode(fdt, 0, "reserved-memory");
        if (resv < 0 || fdt_setprop_u32(fdt, resv, "#address-cells", 2) ||
            fdt_setprop_u32(fdt, resv, "#size-cells", 2) || fdt_setprop_empty(fdt, resv, "ranges"))
            return -1;
    }
    for (size_t i = 0; i < count; i++) {
        u64 start = ALIGN_DOWN(ranges[i].base, SZ_16K);
        u64 end = ALIGN_UP(ranges[i].base + ranges[i].size, SZ_16K);
        char name[40];

        snprintf(name, sizeof(name), "aura-usb-dma@%lx", start);
        if (fdt_subnode_offset(fdt, resv, name) >= 0)
            continue;
        int node = fdt_add_subnode(fdt, resv, name);
        fdt64_t reg[] = {cpu_to_fdt64(start), cpu_to_fdt64(end - start)};
        if (node < 0 || fdt_setprop(fdt, node, "reg", reg, sizeof(reg)) ||
            fdt_setprop_empty(fdt, node, "no-map"))
            return -1;
    }
    return fdt_pack(fdt);
}

int kboot_reserve_usb_dma(void)
{
    const struct usb_dwc3_dma_range *ranges;
    bool overflow;
    size_t count = usb_dwc3_retained(&ranges, &overflow);

    if (!count && !overflow)
        return 0;
    /* kboot_boot() handed the kernel dt, or its copy in the hibernation slot. */
    void *fdt = (void *)next_stage.args[0];
    int size = dt && fdt == dt ? dt_bufsize : kboot_hibernate_handoff_size(fdt);
    if (!next_stage.entry || !size) {
        printf("USB: DMA retained, but the next stage is no kernel handoff to reserve it in\n");
        return -1;
    }
    if (dt_reserve_retained_dma(fdt, size, ranges, count)) {
        printf("USB: DMA retained, but the handoff tree could not reserve it\n");
        return -1;
    }
    dc_cvac_range(fdt, fdt_totalsize(fdt));
    sysop("dsb sy");
    printf("kboot: USB DMA retained: %zu range(s) reserved no-map in the handoff tree\n", count);
    for (size_t i = 0; i < count; i++)
        printf("kboot:   0x%lx + 0x%lx\n", ranges[i].base, ranges[i].size);
    if (overflow) {
        printf("kboot: USB DMA retained: more ranges than could be recorded\n");
        return -1;
    }
    return 0;
}
